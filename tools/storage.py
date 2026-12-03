"""PC·파이·NAS가 쓰는 자리를 보고, 분석이 끝난 카메라 기록을 줄인다 (docs/decisions/0022의 줄이고 지우기).

    uv run tools/storage.py report                        PC·파이·NAS가 쓰는 자리와 아직 줄이지 않은 카메라 기록
    uv run tools/storage.py thin <폴더 이름> ... [--yes]   카메라 기록에서 팔이 버티던 때 밖에 찍힌 장을 지운다
    uv run tools/storage.py thin --older 7 [--yes]        이름의 날짜가 7일 넘게 지난, 아직 줄이지 않은 폴더 모두

줄이기: NAS의 records/camera/<폴더>에서 장(파일 이름 앞 13자리가 찍은 때 [ms])마다, 그때 돈 실행 기록
(PC의 records/run/*: meta.json의 t0_unix_s와 순서, samples.csv의 step 칸)의 버티기 단계(hold_s) 안이면(앞뒤
1초) 남기고 밖이면 지운다. 카메라 캘리브레이션과 다이얼 눈금 읽기는 버티는 동안의 장만 쓴다. 장이 아닌
파일(frames.csv, meta.json, 모은 그림)은 둔다. 다 줄인 폴더에는 thinned.json을 남겨 다시 보지 않는다. PC에
같은 폴더가 있으면 PC 것은 지운다 (다시 필요하면 sync.py pull). --yes가 없으면 지울 것만 보인다.

- 실행 기록은 PC에 있어야 버티기 때를 안다: 카메라 폴더의 때와 겹치는 실행 기록이 NAS에만 있으면 멈추고 받으라고 한다.
- PC의 같은 폴더에 NAS에 없는 파일이 있으면 PC 것은 지우지 않는다 (sync.py push가 먼저다).
- NAS의 공유 폴더에는 휴지통이 있어, 지운 장은 NAS 관리자가 휴지통을 비워야 자리가 난다.
"""

import argparse
import csv
import json
import re
import shutil
import subprocess
import sys
import tempfile
import time
from collections.abc import Sequence
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:  # uv run tools/storage.py로 돌 때 tools 패키지를 찾게 한다
    sys.path.insert(0, str(ROOT))

from tools import sync  # noqa: E402

RUNS = ROOT / "records" / "run"
CAMERA = "records/camera"  # 레포 기준 카메라 기록 자리 (NAS에도 같은 경로)
MARGIN_S = 1.0  # 버티기 앞뒤로 더 남기는 시간 [s]
MARKER = "thinned.json"  # 줄인 폴더의 표시
# 장 이름: D405 화면 보기는 <ms>_color.jpg와 <ms>_depth.png, 셀 카메라는 <ms>.jpg
FRAME = re.compile(r"^(\d{13})(?:_color\.jpg|_depth\.png|\.jpg|\.png)$")
FOLDER_TIME = re.compile(r"^(\d{4}-\d{2}-\d{2}_\d{6})")
PIS = ("hori1", "hori2")  # ssh 이름: 컨트롤러 파이, 손목 카메라 파이
PI_RECORDS = "/var/lib/horilab/records"
RUN_LOOKBACK_S = (
    12 * 3600
)  # 카메라 폴더의 첫 장보다 이만큼 먼저 시작한 실행 기록까지 겹칠 수 있다고 본다


@dataclass(frozen=True)
class Plan:
    """폴더 하나를 줄이는 셈: 남길 것과 지울 것의 이름과 크기, 버티기를 준 실행 기록."""

    keep: list[str]
    drop: list[str]
    keep_bytes: int
    drop_bytes: int
    runs: list[str]


def hold_steps(script: str) -> set[int]:
    """순서 파일에서 hold_s가 든 단계의 번호 (1부터, 실행 기록 step 칸의 앞 숫자와 같다)."""
    steps: set[int] = set()
    n = 0
    for line in script.splitlines():
        text = line.strip()
        if text == "[[steps]]":
            n += 1
        elif n and text.startswith("hold_s"):
            steps.add(n)
    return steps


def hold_windows(run: Path, margin_s: float = MARGIN_S) -> list[tuple[float, float]]:
    """실행 기록 하나의 버티기 단계마다 [시작, 끝] (유닉스 s, 앞뒤 margin_s를 더한다). 시각이 없는 기록은 빈 목록."""
    meta_path, samples = run / "meta.json", run / "samples.csv"
    if not (meta_path.exists() and samples.exists()):
        return []
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    t0 = meta.get("t0_unix_s")
    holds = hold_steps(meta.get("script", ""))
    if t0 is None or not holds:
        return []
    spans: dict[int, list[float]] = {}
    with samples.open(encoding="utf-8", newline="") as f:
        reader = csv.reader(f)
        header = next(reader, [])
        if "t_s" not in header or "step" not in header:
            return []
        ti, si = header.index("t_s"), header.index("step")
        for row in reader:
            if len(row) != len(header):
                continue
            head = row[si].split("-", 1)[0]
            if not head.isdigit() or int(head) not in holds:
                continue
            t = float(row[ti])
            span = spans.setdefault(int(head), [t, t])
            span[0], span[1] = min(span[0], t), max(span[1], t)
    return [(float(t0) + a - margin_s, float(t0) + b + margin_s) for a, b in spans.values()]


def frame_time(name: str) -> float | None:
    """장 이름의 찍은 때 [유닉스 s]. 장이 아니면 None."""
    m = FRAME.match(name)
    return int(m.group(1)) / 1000.0 if m else None


def folder_time(name: str) -> float | None:
    """기록 폴더 이름 앞의 날짜와 시각 (이 PC의 시간대) → 유닉스 s."""
    m = FOLDER_TIME.match(name)
    return datetime.strptime(m.group(1), "%Y-%m-%d_%H%M%S").timestamp() if m else None


def plan(files: Sequence[tuple[str, int]], windows: dict[str, list[tuple[float, float]]]) -> Plan:
    """파일(이름, 크기)마다 남길지 지울지: 장이 아니면 남기고, 장은 어느 버티기 안이면 남긴다."""
    keep: list[str] = []
    drop: list[str] = []
    keep_bytes = drop_bytes = 0
    runs: set[str] = set()
    for name, size in files:
        t = frame_time(name)
        hit = (
            None
            if t is None
            else next(
                (run for run, spans in windows.items() for a, b in spans if a <= t <= b), None
            )
        )
        if t is None or hit is not None:
            keep.append(name)
            keep_bytes += size
            if hit is not None:
                runs.add(hit)
        else:
            drop.append(name)
            drop_bytes += size
    return Plan(keep, drop, keep_bytes, drop_bytes, sorted(runs))


def human(size: float) -> str:
    for unit in ("B", "KB", "MB", "GB"):
        if size < 1000 or unit == "GB":
            return f"{size:.1f} {unit}" if unit != "B" else f"{size:.0f} B"
        size /= 1000
    return f"{size:.1f} GB"


def local_size(path: Path) -> int:
    total = 0
    for p in path.rglob("*") if path.is_dir() else []:
        try:
            if p.is_file():
                total += p.stat().st_size
        except OSError:
            continue
    return total


def remote(rclone: sync.Rclone, *args: str) -> list[dict]:
    """rclone lsjson의 결과. 없으면 빈 목록."""
    out = rclone.output("lsjson", *args)
    if out.returncode in sync.NOT_FOUND_CODES:
        return []
    if out.returncode != 0:
        raise SystemExit(f"rclone lsjson이 실패했다: {out.stderr.strip()}")
    return json.loads(out.stdout or "[]")


def open_rclone() -> sync.Rclone:
    if not sync.CONFIG.exists():
        raise SystemExit("NAS 연결이 없다: 먼저 uv run tools/sync.py login")
    return sync.Rclone(sync.ensure_rclone(), sync.CONFIG, sync.CACHE)


def camera_folders(rclone: sync.Rclone) -> dict[str, dict[str, int | bool]]:
    """NAS의 카메라 기록 폴더마다 크기, 파일 수, 줄였는지."""
    folders: dict[str, dict[str, int | bool]] = {}
    for item in remote(rclone, "-R", "--files-only", f"{sync.REMOTE_ROOT}/{CAMERA}"):
        folder, _, name = item["Path"].partition("/")
        entry = folders.setdefault(folder, {"bytes": 0, "files": 0, "thinned": False})
        entry["bytes"] = int(entry["bytes"]) + int(item["Size"])
        entry["files"] = int(entry["files"]) + 1
        entry["thinned"] = bool(entry["thinned"]) or name == MARKER
    return folders


def report() -> int:
    print("== PC")
    usage = shutil.disk_usage(ROOT)
    print(f"  레포 드라이브: 빈 자리 {human(usage.free)} / {human(usage.total)}")
    for rel in ("target", "build", "records", "videos"):
        print(f"  {rel}/: {human(local_size(ROOT / rel))}")
        if rel == "records" and (ROOT / rel).is_dir():
            for kind in sorted(p for p in (ROOT / rel).iterdir() if p.is_dir()):
                print(f"    {kind.name}: {human(local_size(kind))}")
    temp = Path(tempfile.gettempdir())
    print(f"  임시 폴더 {temp}: {human(local_size(temp))}")

    print("== 파이")
    for pi in PIS:
        command = (
            f'df -h / | tail -1 | awk \'{{print "    디스크 " $3 " / " $2 " (" $5 ")"}}\'; '
            f"sudo -n du -sh {PI_RECORDS} 2>/dev/null | awk '{{print \"    기록 \" $1}}'"
        )
        try:
            out = subprocess.run(
                ["ssh", "-o", "ConnectTimeout=5", "-o", "BatchMode=yes", pi, command],
                capture_output=True,
                text=True,
                encoding="utf-8",
                timeout=30,
                check=False,
            )
            text = out.stdout.rstrip() or "    닿지 않음"
        except (OSError, subprocess.TimeoutExpired):
            text = "    닿지 않음"
        print(f"  {pi}\n{text}")

    print("== NAS (horilab/horibot)")
    rclone = open_rclone()
    for rel in ("records", "videos"):
        for item in remote(rclone, "--dirs-only", f"{sync.REMOTE_ROOT}/{rel}"):
            out = rclone.output("size", "--json", f"{sync.REMOTE_ROOT}/{rel}/{item['Path']}")
            size = json.loads(out.stdout or "{}").get("bytes", 0) if out.returncode == 0 else 0
            print(f"  {rel}/{item['Path']}: {human(size)}")
    left = {k: v for k, v in camera_folders(rclone).items() if not v["thinned"]}
    print(f"== 아직 줄이지 않은 카메라 기록 {len(left)}개 (thin으로 줄인다)")
    for name, entry in sorted(left.items()):
        print(f"  {name}: {human(int(entry['bytes']))}, 파일 {entry['files']}개")
    print("NAS의 휴지통은 NAS 관리자만 본다: 지운 뒤에는 관리자가 비워야 자리가 난다.")
    return 0


def thin(names: Sequence[str], older_days: float | None, yes: bool) -> int:
    rclone = open_rclone()
    folders = camera_folders(rclone)
    if older_days is not None:
        cut = time.time() - older_days * 86400
        names = [
            n
            for n, e in sorted(folders.items())
            if not e["thinned"] and (folder_time(n) or time.time()) < cut
        ]
    missing = [n for n in names if n not in folders]
    if missing:
        raise SystemExit(f"NAS에 없는 카메라 기록: {', '.join(missing)}")
    if not names:
        print("줄일 폴더가 없다")
        return 0
    windows = {run.name: hold_windows(run) for run in sorted(RUNS.iterdir()) if run.is_dir()}
    nas_runs = [
        item["Path"] for item in remote(rclone, "--dirs-only", f"{sync.REMOTE_ROOT}/records/run")
    ]
    total_drop = 0
    for name in names:
        if folders[name]["thinned"]:
            print(f"{name}: 이미 줄였다")
            continue
        items = remote(rclone, "--files-only", f"{sync.REMOTE_ROOT}/{CAMERA}/{name}")
        files = [(item["Path"], int(item["Size"])) for item in items]
        times = [t for t in (frame_time(n) for n, _ in files) if t is not None]
        if times:
            first, last = min(times), max(times)
            # 이 폴더와 때가 겹칠 수 있는 실행 기록이 PC에 다 있어야 버티기를 빠뜨리지 않는다
            absent = [
                run
                for run in nas_runs
                if (start := folder_time(run)) is not None
                and first - RUN_LOOKBACK_S <= start <= last
                and not (RUNS / run / "samples.csv").exists()
            ]
            if absent:
                pulls = " ".join(f"records/run/{run}" for run in absent)
                raise SystemExit(
                    f"{name}: 실행 기록을 먼저 받는다: uv run tools/sync.py pull {pulls}"
                )
        p = plan(files, windows)
        total_drop += p.drop_bytes
        print(
            f"{name}: 남김 {len(p.keep)}개 {human(p.keep_bytes)}, 지움 {len(p.drop)}개 {human(p.drop_bytes)}"
            f" (버티기를 준 실행 기록: {', '.join(p.runs) or '없음'})"
        )
        if not yes:
            continue
        base = f"{sync.REMOTE_ROOT}/{CAMERA}/{name}"
        with tempfile.TemporaryDirectory() as tmp:
            if p.drop:
                listing = Path(tmp) / "drop.txt"
                listing.write_text("\n".join(p.drop) + "\n", encoding="utf-8")
                rclone.run(
                    "delete",
                    base,
                    "--files-from-raw",
                    str(listing),
                    "--transfers",
                    "16",
                    "--checkers",
                    "16",
                )
            marker = Path(tmp) / MARKER
            marker.write_text(
                json.dumps(
                    {
                        "thinned_at": datetime.now().astimezone().isoformat(timespec="seconds"),
                        "rule": f"실행 기록의 hold_s 단계 안(앞뒤 {MARGIN_S:g} s)에 찍힌 장만 남겼다 (tools/storage.py)",
                        "runs": p.runs,
                        "kept_files": len(p.keep),
                        "kept_bytes": p.keep_bytes,
                        "dropped_files": len(p.drop),
                        "dropped_bytes": p.drop_bytes,
                    },
                    ensure_ascii=False,
                    indent=1,
                )
                + "\n",
                encoding="utf-8",
            )
            rclone.run("copyto", str(marker), f"{base}/{MARKER}")
        local = ROOT / CAMERA / name
        if local.is_dir():
            on_nas = {n for n, _ in files}
            only_here = [
                p_.name for p_ in local.iterdir() if p_.is_file() and p_.name not in on_nas
            ]
            if only_here:
                print(
                    f"  PC의 {local}에 NAS에 없는 파일이 {len(only_here)}개 있어 두었다 (sync.py push가 먼저다)"
                )
            else:
                shutil.rmtree(local)
                print(f"  PC의 사본을 지웠다: {local}")
    if yes:
        print(f"지웠다: {human(total_drop)}. NAS 관리자가 휴지통을 비워야 자리가 난다.")
    else:
        print(f"지울 것: {human(total_drop)} (--yes로 지운다)")
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="PC·파이·NAS가 쓰는 자리를 보고 카메라 기록을 줄인다"
    )
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("report", help="PC·파이·NAS가 쓰는 자리")
    p_thin = sub.add_parser("thin", help="카메라 기록에서 버티기 밖의 장을 지운다")
    p_thin.add_argument("folders", nargs="*", help="records/camera 아래 폴더 이름")
    p_thin.add_argument(
        "--older", type=float, help="이름의 날짜가 이 날수보다 오래된, 줄이지 않은 폴더 모두"
    )
    p_thin.add_argument("--yes", action="store_true", help="지운다 (없으면 지울 것만 보인다)")
    args = parser.parse_args(argv)
    if args.command == "report":
        return report()
    if not args.folders and args.older is None:
        parser.error("thin에는 폴더 이름이나 --older를 준다")
    return thin(args.folders, args.older, args.yes)


if __name__ == "__main__":
    sys.exit(main())
