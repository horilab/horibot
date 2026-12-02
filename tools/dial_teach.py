"""다이얼 게이지 가르치기 (docs/decisions/0012의 높이 반복 정밀도): 바늘을 누르는 자세를 계산 대신 실물에서 찾는다.

2026-12-02 첫 다이얼 판은 누르는 높이를 영점 전 모형으로 계산해, 팔 끝이 8 mm쯤 낮아 바늘에 닿지도 못했다. 그래서
팔을 바늘 밑까지 미리 검사한 길로 보낸 뒤, 조금씩 올리며 셀 카메라로 바늘이 움직이기 시작하는 자리를 찾는다.

    uv run tools/dial_teach.py --camera <셀 카메라 기록 폴더> [--url ws://hori1.local:5700/api] [--shapes ①②]
        [--out data/scripts/precision/taught.json] [--no-wake] [--no-rest]
    uv run tools/dial_teach.py --fake-contact 9 --url ws://127.0.0.1:5700/api   # 시뮬레이션에서 움직임만 본다

- 팔은 컨트롤러 서비스의 API 손님(도구)으로 움직인다: 명령 줄 클라이언트(`horibot-remote`)를 한 번 만들어 부르고,
  움직이는 명령은 끝날 때까지 기다린다. 자세는 `state --json`으로 읽는다 (관절 각을 자르지 않는다).
- 차례: 일어나기(설치 설정의 준비 자세 = 다이얼의 대기 자세여야 한다, 아니면 멈춘다) → 팔 모양마다 paths.json의 경유
  자세 그대로 대기 → 먼 자세 → 들어옴 → 밑 (관절 이동, 느리게) → 밑에서 바늘을 읽어 둔다 → 위로 STEP_MM씩 곧게
  올리며 걸음마다 새 사진으로 바늘을 읽는다 → 바늘이 누르는 쪽으로 움직였으면 그 걸음이 닿은 자리다 (그 걸음에
  바늘이 움직인 만큼 아래가 닿기 시작한 높이) → 닿기 시작한 높이에서 PRESS_MM 위까지 STEP_MM씩 더 올려 그 자세를
  읽는다 → 읽어 둔 밑의 자세로 관절 이동해 내려와 같은 길로 대기 자세로 → 쉬러 간다.
- 잘게 찾기는 하지 않는다: 서보 한 칸이 팔 끝에서 0.3 ~ 0.5 mm라 0.1 mm 걸음은 몇 번에 한 번만 움직인다.
- 바늘은 닿는 자리를 찾는 데만 쓴다. 누른 깊이는 바늘 바퀴를 세지 않고 팔의 실제 높이(서보가 읽은 각으로 계산한
  끝점)로 잰다: 걸음마다 읽은 바늘은 바퀴(1 mm)를 놓친다 (2026-12-02 넷째 가르치기는 5 mm 누른 것을 1.5 mm로 셌다).
- 막는 것: 닿기 전에는 밑에서 곧게 위로 MAX_UP_MM까지만, 닿은 뒤에는 닿기 시작한 높이에서 PRESS_MM까지만
  올린다 (그 안에 안 닿으면 내려와 알린다). 걸음마다 새 사진이
  PHOTO_WAIT_S 안에 오지 않거나, 바늘이 밑에서보다 크게 흐려지거나(놓침), 닿기 전에 바늘이 거꾸로 돌거나, 누르는
  팔의 실제 높이가 명령보다 LAG_MM 넘게 늦으면(막힘) 더 올리지 않고 내려온다. 일어난 자세나 밑의
  자세가 길과 다르면 멈춘다. 서비스는 받침과 게이지를 모르니, 미리 검사한 경유 자세와 밑에서의 곧은 위아래만
  보낸다. 내려올 때는 몇 mm 올렸는지 센 값을 믿지 않고 읽어 둔 밑의 자세로 간다 (어디서 섰든 밑으로 온다).
- 사진 고르기는 PC 시계로 한다: 셀 카메라 기록의 frames.csv에서 PC가 받은 때가 움직임이 끝난 뒤인 장 (파일 이름의
  찍은 때는 카메라 파이 시계라 PC와 견주지 않는다).
- 셀 카메라 기록(tools/cell_capture.py, 초당 5장)을 먼저 띄운다. 바늘은 tools/dial_read.py로 읽는다.
- 결과: 팔 모양마다 밑, 닿은 자세, 누른 자세의 관절 각과 밑에서 닿기까지의 높이를 `taught.json`에 쓴다. 다이얼
  순서(studies/precision.py)가 이 값으로 재기 자세를 쓴다. `--fake-contact`(시험)는 따로 build/dial/에 쓴다.
"""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

import dial_read
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PATHS = ROOT / "data" / "scripts" / "precision" / "paths.json"
OUT = ROOT / "data" / "scripts" / "precision" / "taught.json"
OUT_FAKE = ROOT / "build" / "dial" / "taught-fake.json"
CLIENT = (
    ROOT
    / "target"
    / "debug"
    / ("horibot-remote.exe" if sys.platform == "win32" else "horibot-remote")
)
URL = "ws://hori1.local:5700/api"
STEP_MM = 0.5  # 닿을 때까지 올리는 걸음 [mm]
# 밑에서 이만큼까지만 올린다 [mm]: 닿는 높이 + PRESS_MM + 여유. 2026-12-02 첫 가르치기(팔 모양 ①)는 밑에서 16 mm에서
# 닿았다 (계획은 3 mm: 팔이 모형보다 13 mm쯤 낮다. 같은 날 캘리브레이션의 J2 영점 어긋남 +3.4°와 맞는 크기다).
# 바늘이 닿지 않은 채 끝까지 올라도 게이지 행정(10 mm) 안에서 누른다
MAX_UP_MM = 23.0
# 닿기 시작한 높이에서 더 누르는 깊이 [mm] (팔의 실제 높이로 센다. 다이얼 순서와 같다)
PRESS_MM = 5.0
# 누르는 동안 팔의 실제 높이가 명령보다 이만큼 넘게 늦으면 막힌 것으로 보고 멈춘다 [mm] (2026-12-02 넷째 가르치기: 0.3 mm
# 안으로 따라왔다)
LAG_MM = 1.5
MOVED_MM = 0.02  # 바늘이 이만큼 넘게 움직이면 닿은 것이다 (가만히 있는 바늘의 흔들림은 6 µm 안, 2026-12-02)
BACK_MM = 0.05  # 닿기 전에 바늘이 이만큼 넘게 거꾸로 돌면 멈춘다
# 줄기를 누르면 긴 바늘이 시계 방향으로 돌아 읽은 값이 는다 (2026-12-02 첫 닿음이 +379 µm). 닿은 걸음에서 내려와
# 바늘이 돌아오는지 보는 확인은 두지 않는다: 방향을 바꾸면 서보가 첫 한 칸(팔 끝에서 0.4 mm쯤)을 안 움직여, 그날
# 0.5 mm 내려와도 바늘이 그대로였다
PRESS_SIGN = 1.0
CLEAR_RATIO = 0.5  # 바늘의 또렷함이 밑에서 읽은 값의 이 몫 밑으로 떨어지면 놓친 것이다
LINE_SPEED = 2.0  # 곧은 위아래의 빠르기 [mm/s]
JOINT_SPEED = 25.0  # 경유 자세로 가는 빠르기 [%] (다이얼 순서의 다가가는 구간과 같다)
RETURN_SPEED = 5.0  # 밑의 자세로 내려오는 관절 이동의 빠르기 [%] (바늘에서 천천히 떨어진다)
SETTLE_S = 0.5  # 움직임이 끝나고 이만큼 뒤에 받은 사진부터 읽는다
PHOTOS = 3  # 걸음마다 읽는 사진 수 (가운데 값)
PHOTO_WAIT_S = 5.0
POSE_TOL_DEG = 0.5  # 일어난 자세와 밑의 자세가 길의 끝과 이만큼 안에서 같아야 한다
POSE_TRIES = 4  # 자세가 아직 다르면 0.5초씩 기다려 다시 읽는다 (J4가 늦게 자리 잡는다, 0042)
SHAPES = "①②"


class Stop(Exception):
    """가르치기를 멈출 까닭."""


def build_client() -> None:
    """명령 줄 클라이언트를 한 번 만든다 (부를 때마다 cargo를 거치지 않게)."""
    done = subprocess.run(["cargo", "build", "-q", "-p", "horibot-client"], cwd=ROOT, check=False)
    if done.returncode != 0 or not CLIENT.exists():
        raise Stop("명령 줄 클라이언트(horibot-remote)를 만들지 못했다")


def remote(url: str, *words: str) -> str:
    """명령 줄 클라이언트를 부른다 (움직이는 명령은 끝날 때까지 기다린다). 실패하면 Stop."""
    command = [str(CLIENT), "--url", url, "--name", "dial-teach"]
    done = subprocess.run(
        [*command, *words], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", check=False
    )
    if done.returncode != 0:
        why = (done.stderr.strip() or done.stdout.strip()).splitlines()
        raise Stop(f"{' '.join(words)}: {why[-1] if why else '까닭 없이 실패했다'}")
    return done.stdout


def state(url: str) -> dict[str, Any]:
    """컨트롤러 상태 (state --json의 마지막 줄)."""
    lines = [line for line in remote(url, "state", "--json").splitlines() if line.startswith("{")]
    if not lines:
        raise Stop("상태를 읽지 못했다")
    return json.loads(lines[-1])


def arm_z(url: str) -> float:
    """끝점의 실제 높이 [mm]: 서보가 읽은 관절 각으로 계산한 끝점 (베이스 좌표, 컨트롤러 상태의 tcp)."""
    tcp = state(url).get("tcp")
    if not tcp or len(tcp.get("xyz_mm") or []) != 3:
        raise Stop(f"끝점 자리가 비었다: {tcp}")
    return float(tcp["xyz_mm"][2])


def joints(url: str) -> list[float]:
    """지금 관절 각 [°] (J1 ~ J6)."""
    q = state(url).get("q_deg")
    if not q or len(q) < 6 or any(v is None for v in q[:6]):
        raise Stop(f"관절 각이 비었다: {q}")
    return [float(v) for v in q[:6]]


def near(a: list[float], b: list[float]) -> bool:
    return max(abs(x - y) for x, y in zip(a, b, strict=True)) <= POSE_TOL_DEG


def settled(url: str, want: list[float]) -> tuple[bool, list[float]]:
    """want 자세에 와 있는지: 아니면 조금 기다려 다시 읽는다 (움직임이 끝난 바로 뒤에는 늦게 자리 잡는 관절이 있다)."""
    here = joints(url)
    for _ in range(POSE_TRIES - 1):
        if near(here, want):
            return True, here
        time.sleep(0.5)
        here = joints(url)
    return near(here, want), here


def fresh(folder: Path, after_s: float) -> list[Path]:
    """PC가 after_s [s, PC 시계] 뒤에 받은 사진 (받은 차례). frames.csv는 장마다 바로 쓰인다 (cell_capture)."""
    out = []
    with (folder / "frames.csv").open(encoding="utf-8", newline="") as rows:
        for row in csv.DictReader(rows):
            try:
                if float(row["received_ms"]) / 1000.0 >= after_s:
                    out.append(folder / row["file"])
            except (KeyError, TypeError, ValueError):  # 쓰는 중인 마지막 줄
                continue
    return out


def moved(now: float, base: float) -> float:
    """바늘이 base에서 움직인 양 [mm] (반 바퀴 안으로 편다)."""
    return (now - base + 0.5) % 1.0 - 0.5


def advance(now: float, prev: float, sign: float) -> float:
    """누르는 쪽(sign)으로 바늘이 나아간 양 [mm]: 한 걸음은 −0.25 ~ +0.75 mm 안으로 편다 (누르는 걸음에 서보 한 칸이
    더해져 반 바퀴를 넘어도 거꾸로 읽지 않는다)."""
    a = (sign * (now - prev)) % 1.0
    return a - 1.0 if a > 0.75 else a


@dataclass
class Needle:
    """바늘 읽기: 셀 카메라 기록 폴더의 새 사진, 또는 시험용 가짜 (fake_contact [mm] 위에서 닿는다)."""

    folder: Path | None
    fake_contact: float | None = None
    dial: tuple[float, float, float] | None = None
    up: float = 0.0  # 밑에서 올라가라고 보낸 높이 [mm] (가짜 바늘과 한도에 쓴다)
    log: list[dict[str, Any]] = field(default_factory=list)

    def start(self) -> None:
        if self.folder is None:
            return
        shots = dial_read.photos(self.folder)
        if len(shots) < PHOTOS or not (self.folder / "frames.csv").exists():
            raise Stop(
                f"셀 카메라 사진이 없다: {self.folder} (tools/cell_capture.py를 먼저 띄운다)"
            )
        # 눈금판 원은 기록 첫 장들에서 찾는다: 셀 카메라 기록은 팔이 쉬는 자세일 때 띄운다. 대기 자세에서는 팔과 D405
        # 선이 카메라 앞을 가려, 2026-12-02 둘째 가르치기는 다른 원을 눈금판으로 잡아 바늘을 엉뚱하게 읽었다
        self.dial = dial_read.reference_dial(shots[:9])
        print(
            f"눈금판: 가운데 ({self.dial[0]:.0f}, {self.dial[1]:.0f}), 반지름 {self.dial[2]:.0f}화소",
            flush=True,
        )

    def read(self) -> tuple[float, float]:
        """움직임이 끝난 뒤 받은 사진 PHOTOS장의 바늘 [mm, 한 바퀴 안]과 또렷함 (가운데 값)."""
        if self.folder is None:
            contact = 1e9 if self.fake_contact is None else self.fake_contact
            return (0.2 + max(0.0, self.up - contact)) % 1.0, 1.0
        after = time.time() + SETTLE_S
        deadline = after + PHOTO_WAIT_S
        while time.time() < deadline:
            shots = fresh(self.folder, after)
            if len(shots) >= PHOTOS:
                assert self.dial is not None
                found = [
                    dial_read.needle_angle(dial_read.gray(p), self.dial) for p in shots[:PHOTOS]
                ]
                values = dial_read.unwrap([dial_read.to_mm(angle) for angle, _ in found])
                return float(np.median(values) % 1.0), float(np.median([c for _, c in found]))
            time.sleep(0.1)
        raise Stop(f"새 사진이 {PHOTO_WAIT_S:g}초 안에 오지 않는다 (셀 카메라 기록을 본다)")


def line(url: str, needle: Needle, dz: float) -> None:
    """곧게 위(+)나 아래(−)로 dz [mm] (베이스 좌표계)."""
    remote(url, "move-line", "0", "0", f"{dz:.3f}", "--speed", f"{LINE_SPEED:g}")
    needle.up += dz


def follow(url: str, way: list[list[float]], back: bool = False) -> None:
    """찾은 길의 경유 자세를 차례로 간다 (back이면 거꾸로). 시작 자세는 빼고 간다."""
    points = way[::-1] if back else way
    for q in points[1:]:
        remote(url, "move-joint", *(f"{v:.4f}" for v in q), "--speed", f"{JOINT_SPEED:g}")


def teach_shape(
    url: str, paths: dict[str, list[list[float]]], tag: str, needle: Needle
) -> dict[str, Any]:
    """팔 모양 하나: 밑까지 가서 닿는 자리와 누른 자세를 찾고 대기 자세로 돌아온다."""
    legs = [f"{tag} 대기 → 먼 자세", f"{tag} 먼 자세 → 들어옴", f"{tag} 들어옴 → 밑"]
    for name in legs:
        print(f"[{tag}] 간다: {name}", flush=True)
        follow(url, paths[name])
    ok, bottom = settled(url, paths[legs[-1]][-1])
    if not ok:
        raise Stop(f"[{tag}] 밑의 자세가 길과 다르다: {bottom}")
    needle.up = 0.0
    base, clear0 = needle.read()
    print(
        f"[{tag}] 밑: 바늘 {base:.4f} mm (또렷함 {clear0:.2f}). {STEP_MM:g} mm씩 올린다 (최대 {MAX_UP_MM:g} mm)",
        flush=True,
    )

    def look() -> float:
        value, clear = needle.read()
        if clear < CLEAR_RATIO * clear0:
            raise Stop(f"[{tag}] 바늘을 놓쳤다 (또렷함 {clear:.2f}, 밑에서 {clear0:.2f})")
        return value

    def climb(dz: float) -> None:
        if needle.up + dz > MAX_UP_MM + 1e-9:
            raise Stop(f"[{tag}] 밑에서 {MAX_UP_MM:g} mm까지 올라 더 올리지 않는다")
        line(url, needle, dz)

    result: dict[str, Any] = {"bottom_deg": bottom}
    try:
        # 굵은 걸음으로 바늘이 움직일 때까지 (누르는 쪽으로 MOVED_MM 넘게)
        pressed = 0.0
        while True:
            if needle.up + STEP_MM > MAX_UP_MM + 1e-9:
                raise Stop(f"[{tag}] 밑에서 {MAX_UP_MM:g} mm 올려도 바늘이 움직이지 않았다")
            climb(STEP_MM)
            prev = look()
            pressed = advance(prev, base, PRESS_SIGN)
            print(f"[{tag}]   +{needle.up:.2f} mm: 바늘 {pressed * 1000:+.0f} µm", flush=True)
            if pressed > MOVED_MM:
                break
            if pressed < -BACK_MM:
                raise Stop(f"[{tag}] 닿기 전에 바늘이 거꾸로 돌았다 ({pressed * 1000:+.0f} µm)")
        touch_up = needle.up
        touched = pressed
        z_touch = arm_z(url)
        result.update(touch_deg=joints(url), touch_above_bottom_mm=round(touch_up, 3))
        print(
            f"[{tag}] 닿았다: 밑에서 {touch_up:.2f} mm (그 걸음에 {pressed:.2f} mm 눌렀다)",
            flush=True,
        )
        # 누르기: 닿기 시작한 높이(닿은 걸음에서 바늘이 움직인 만큼 아래)에서 PRESS_MM 위까지 STEP_MM씩 곧게 올린다.
        # 바늘 바퀴는 세지 않고 팔의 실제 높이(서보가 읽은 각)로 잰다: 2026-12-02 넷째 가르치기는 걸음마다 읽은 바늘이
        # 바퀴를 놓쳐, 작은 바늘이 반 바퀴(5 mm쯤) 돈 것을 1.5 mm로 셌다. 그 판에서 게이지는 움직이지 않았고(사진의
        # 눈금판 가운데가 0.5 mm 안) 팔은 명령을 0.3 mm 안으로 따라왔다
        contact_up = touch_up - touched
        goal = contact_up + PRESS_MM
        while needle.up < goal - 1e-6:
            line(url, needle, min(STEP_MM, goal - needle.up))
            z_now = arm_z(url)
            behind = (needle.up - touch_up) - (z_now - z_touch)
            print(
                f"[{tag}]   +{needle.up:.2f} mm: 팔이 닿은 뒤 실제로 오른 높이 {z_now - z_touch:+.2f} mm",
                flush=True,
            )
            if behind > LAG_MM:
                raise Stop(f"[{tag}] 팔이 명령보다 {behind:.2f} mm 늦다 (어딘가에 막혔다)")
        time.sleep(SETTLE_S)
        pressed = touched + arm_z(url) - z_touch
        now = look()  # 바늘을 놓치지 않았는지 (한 바퀴 안의 값은 남겨만 둔다)
        result.update(
            press_deg=joints(url),
            press_mm=round(pressed, 3),
            press_above_bottom_mm=round(needle.up, 3),
            press_needle_mm=round(now, 4),
        )
        print(
            f"[{tag}] {pressed:.2f} mm 눌렀다 (밑에서 {needle.up:.2f} mm = 닿기 시작한 {contact_up:.2f} mm + "
            f"{PRESS_MM:g} mm, 깊이는 팔의 실제 높이로 셌다)",
            flush=True,
        )
    finally:
        # 읽어 둔 밑의 자세로 내려와(어디서 섰든) 같은 길로 대기 자세에 돌아간다 (멈출 까닭이 생겼어도 한다)
        try:
            remote(url, "move-joint", *(f"{v:.4f}" for v in bottom), "--speed", f"{RETURN_SPEED:g}")
            needle.up = 0.0
            ok, here = settled(url, bottom)
            if not ok:
                raise Stop(f"밑의 자세로 내려오지 못했다: {here}")
            for name in reversed(legs):
                follow(url, paths[name], back=True)
        except Stop as why:
            print(
                f"[{tag}] 대기 자세로 돌아가지 못했다: {why} (팔은 그 자리에서 버틴다)", flush=True
            )
            raise
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="다이얼 게이지 가르치기 (누르는 자세를 실물에서 찾는다)"
    )
    parser.add_argument(
        "--camera", type=Path, help="셀 카메라 기록 폴더 (tools/cell_capture.py가 저장하는 곳)"
    )
    parser.add_argument(
        "--fake-contact",
        type=float,
        help="카메라 없이 밑에서 이 높이 [mm]에서 닿는다고 친다 (시뮬레이션)",
    )
    parser.add_argument("--url", default=URL)
    parser.add_argument("--shapes", default=SHAPES, help="가르칠 팔 모양 (기본 ①②)")
    parser.add_argument("--paths", type=Path, default=PATHS)
    parser.add_argument(
        "--out", type=Path, help=f"결과 파일 (기본 {OUT.name}, 시험은 build/dial/{OUT_FAKE.name})"
    )
    parser.add_argument("--no-wake", action="store_true", help="이미 일어나 대기 자세에 있다")
    parser.add_argument("--no-rest", action="store_true", help="끝나고 쉬러 가지 않는다")
    args = parser.parse_args(argv)
    if (args.camera is None) == (args.fake_contact is None):
        parser.error("--camera와 --fake-contact 가운데 하나를 준다")
    out: Path = args.out or (OUT if args.fake_contact is None else OUT_FAKE)
    data = json.loads(args.paths.read_text(encoding="utf-8"))
    paths = {a["name"]: a["waypoints_deg"] for a in data["answers"] if a["ok"]}
    standby = paths["쉬는 자세 → 대기"][-1]
    needle = Needle(args.camera, args.fake_contact)
    taught: dict[str, Any] = {
        "taught_at": datetime.now().isoformat(timespec="seconds"),
        "scene": data.get("scene"),
        "camera": str(args.camera) if args.camera else None,
        "fake_contact_mm": args.fake_contact,
        "shapes": {},
    }
    try:
        build_client()
        needle.start()
        if not args.no_wake:
            print("일어난다 (설치 설정의 준비 자세 = 대기 자세로)", flush=True)
            remote(args.url, "wake")
        ok, here = settled(args.url, standby)
        if not ok:
            raise Stop(
                f"지금 자세가 대기 자세가 아니다: {here} (설치 설정의 준비 자세를 본다: {standby})"
            )
        for tag in args.shapes:
            taught["shapes"][tag] = teach_shape(args.url, paths, tag, needle)
    except Stop as why:
        print(f"멈췄다: {why}", flush=True)
        taught["stopped"] = str(why)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(taught, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print(f"썼다: {out}", flush=True)
    if "stopped" not in taught and not args.no_rest:
        ok, here = settled(args.url, standby)
        if not ok:
            print(f"대기 자세가 아니라 쉬러 가지 않는다: {here}", flush=True)
            return 1
        print("쉬러 간다", flush=True)
        remote(args.url, "rest")
    return 1 if "stopped" in taught else 0


if __name__ == "__main__":
    sys.exit(main())
