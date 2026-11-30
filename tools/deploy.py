"""컨트롤러 파이의 처음 설정과 배포 (docs/decisions/0026-pi-runtime-deploy-records.md의 4, 5, 0047의 8).

    uv run tools/deploy.py setup <파이> [--yes]     처음 설정: 지금 상태를 보고, --yes면 빠진 것을 넣는다
    uv run tools/deploy.py login <파이>             업로드 사용자의 드라이브 로그인 (브라우저로, 파이마다 한 번)
    uv run tools/deploy.py deploy <파이> [--yes]    컨트롤러를 빌드해 새 판으로 올린다
    uv run tools/deploy.py rollback <파이> [--yes]  바로 앞 판으로 되돌린다
    uv run tools/deploy.py status <파이>            지금 판, 남은 판, 컨트롤러 서비스, 자가 점검, 기록 올리기
    uv run tools/deploy.py stop <파이>              컨트롤러 서비스를 멈춘다 (팔이 꺼짐일 때만)
    uv run tools/deploy.py start <파이>             컨트롤러 서비스를 띄운다

- <파이>는 ssh에 주는 이름이다 (예: hori1, 사용자@192.168.0.101). SSH 키로 들어가고 sudo는 비밀번호 없이 된다.
- 처음 설정은 pi/controller/setup.sh를 파이에서 root로 돌린다. 업로드 유닛 둘(타이머, 끄기 때)의 rclone 인자는
  tools/sync.py에서 가져온다. 파이용 rclone은 PC가 공식 배포를 받아 해시를 맞춰 올린다. 설치 설정의 처음 값도
  올려, 파이에 없을 때 한 번만 깐다 (0047의 7).
- 판마다 /opt/horilab/releases/<날짜시각>-<커밋>/에 실행 파일과 로봇 설정(data/robot.toml), 설치 설정의 처음
  값(data/installation.toml, 0047의 7), 부딪힘 검사의 형상(data/collision/, 0041), 시험 순서(data/scripts/)를 둔다.
  컨트롤러는 파이에 깔린 설치 설정(/var/lib/horilab/settings/)이 있으면 그것을 읽고, 배포는 그것을 덮지 않는다.
  임시 폴더에 올려 권한(폴더와 실행 파일 755, 파일 644)과 SHA-256을 맞춘 뒤 판 폴더로 옮기고, current 링크는
  한 번에 바꾼다.
  새 판이 자가 점검(selfcheck)을 답하지 않거나 서비스로 뜨지 않으면 앞 판으로 되돌린다. 최근 KEEP개 판만 남긴다.
- 컨트롤러 서비스(horilab-controller, 0047의 8)에 물어 꺼짐일 때만 판을 바꾸고 서비스를 멈춘다. 서비스가
  알린 상태 글(systemctl의 StatusText) 앞의 흐름 이름이 off여야 한다. 명령으로 돌리는 컨트롤러(run 등)가 있으면
  바꾸지 않는다. 판을 바꿀 때 돌던 서비스는 멈췄다가 새 판으로 다시 띄운다. --yes가 없으면 할 일만 보여 준다.
- 파이에서 명령을 돌릴 때는 서비스를 먼저 멈춘다 (stop): cd /opt/horilab/current && ./horibot-controller <명령>
  --records /var/lib/horilab/records ... 끝나면 start로 다시 띄운다.
"""

from __future__ import annotations

import argparse
import base64
import datetime as dt
import hashlib
import json
import re
import shlex
import shutil
import subprocess
import sys
import time
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:  # uv run tools/deploy.py로 돌 때 tools 패키지를 찾게 한다
    sys.path.insert(0, str(ROOT))

from tools import pi_build, sync  # noqa: E402

PI_SETUP = ROOT / "pi" / "controller"
STAGE = ROOT / "build" / "deploy"
BINARY = "horibot-controller"
PROCESS = BINARY[:15]  # 리눅스가 보이는 프로세스 이름은 15자에서 잘린다
OPT = "/opt/horilab"
RELEASES = f"{OPT}/releases"
CURRENT = f"{OPT}/current"
RECORDS = sync.PI_RECORDS
UPLOAD_HOME = "/var/lib/horilab-upload"
UPLOAD_CONFIG = f"{UPLOAD_HOME}/rclone.conf"
# 컨트롤러 서비스의 유닛 (0047의 8, crates/controller/src/system.rs의 SERVICE_UNIT)
SERVICE = "horilab-controller.service"
# 서비스의 상태 글에서 꺼짐을 뜻하는 흐름 이름 (API의 phase, crates/controller/src/service.rs의 status_text)
OFF = "off"
KEEP = 5  # 남길 판 수
RELEASE_NAME = re.compile(r"^\d{8}-\d{6}-[0-9a-f]{7,}(-dirty)?$")
# rclone authorize가 토큰을 감싸는 줄
PASTE_START = "Paste the following into your remote machine --->"
PASTE_END = "<---End paste"


@dataclass(frozen=True)
class Remote:
    """ssh로 닿는 파이."""

    host: str

    def run(
        self, command: str, *, input_text: str | None = None, check: bool = True
    ) -> subprocess.CompletedProcess[str]:
        """파이에서 sh 명령을 돌리고 출력을 받는다."""
        result = subprocess.run(
            ["ssh", "-o", "BatchMode=yes", self.host, command],
            input=input_text,
            capture_output=True,
            text=True,
            encoding="utf-8",
            check=False,
        )
        if check and result.returncode != 0:
            raise SystemExit(
                f"{self.host}에서 실패했다 (끝 코드 {result.returncode}): {command}\n"
                f"{result.stdout}{result.stderr}"
            )
        return result

    def copy(self, sources: Sequence[Path], dest: str) -> None:
        """PC의 파일이나 폴더를 파이의 dest로 올린다."""
        command = [
            "scp",
            "-q",
            "-r",
            "-o",
            "BatchMode=yes",
            *map(str, sources),
            f"{self.host}:{dest}",
        ]
        if subprocess.run(command, check=False).returncode != 0:
            raise SystemExit(f"{self.host}로 올리지 못했다: {dest}")


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git(*args: str) -> str:
    return subprocess.run(
        ["git", *args], cwd=ROOT, check=True, capture_output=True, text=True
    ).stdout.strip()


def release_name(now: dt.datetime, commit: str, dirty: bool) -> str:
    """판 이름: <날짜시각>-<커밋 7자리>, 커밋하지 않은 변경이 있으면 -dirty."""
    return f"{now:%Y%m%d-%H%M%S}-{commit[:7]}" + ("-dirty" if dirty else "")


def releases_to_prune(names: Sequence[str], current: str | None, keep: int = KEEP) -> list[str]:
    """지울 판: 이름 순(시각 순)으로 최근 keep개와 지금 판을 남긴다. 판 이름 꼴이 아닌 것은 건드리지 않는다."""
    ordered = sorted(n for n in names if RELEASE_NAME.match(n))
    old = ordered[:-keep] if keep > 0 else ordered
    return [n for n in old if n != current]


def previous_release(names: Sequence[str], current: str | None) -> str | None:
    """되돌릴 판: 지금 판 바로 앞(시각 순)의 판."""
    ordered = sorted(n for n in names if RELEASE_NAME.match(n))
    if current not in ordered:
        return ordered[-1] if ordered else None
    i = ordered.index(current)
    return ordered[i - 1] if i > 0 else None


def upload_unit(template: str, args: Sequence[str]) -> str:
    """업로드 유닛: 틀의 @RCLONE_ARGS@를 tools/sync.py의 인자로 채운다."""
    if "@RCLONE_ARGS@" not in template:
        raise SystemExit("업로드 유닛 틀에 @RCLONE_ARGS@가 없다")
    return template.replace("@RCLONE_ARGS@", " ".join(shlex.quote(a) for a in args))


def parse_authorize(output: str) -> str:
    """rclone authorize의 출력에서 토큰(JSON 글)을 꺼낸다. 옛 판은 토큰 JSON을, 새 판은 그것을 감싼 base64를
    붙여 넣을 줄 사이에 준다."""
    match = re.search(re.escape(PASTE_START) + r"\s*(.*?)\s*" + re.escape(PASTE_END), output, re.S)
    if match is None:
        raise SystemExit("rclone authorize의 출력에서 토큰을 찾지 못했다")
    blob = match.group(1).strip()
    data: object
    try:
        data = json.loads(blob)
    except ValueError:
        try:
            data = json.loads(base64.b64decode(blob + "=" * (-len(blob) % 4)))
        except (ValueError, TypeError):
            raise SystemExit("rclone authorize의 토큰을 읽지 못했다") from None
    if isinstance(data, dict) and isinstance(data.get("token"), str):
        data = json.loads(data["token"])
    if isinstance(data, dict) and ("access_token" in data or "refresh_token" in data):
        return json.dumps(data, separators=(",", ":"))
    raise SystemExit("rclone authorize의 토큰 꼴이 다르다")


def pi_config(client_id: str, client_secret: str, token: str) -> str:
    """파이의 업로드 사용자가 쓰는 rclone 설정 (PC의 연결과 같은 앱, 파이마다 따로 받은 토큰)."""
    return (
        f"[{sync.REMOTE}]\ntype = drive\nscope = drive\n"
        f"client_id = {client_id}\nclient_secret = {client_secret}\ntoken = {token}\n"
    )


# --- 처음 설정 -------------------------------------------------------------------------------------


def setup(remote: Remote, yes: bool) -> int:
    rclone = sync.ensure_rclone(sync.PI_PLATFORM)
    stage = STAGE / "setup"
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True)
    for name in (
        "setup.sh",
        "horilab-cpu.service",
        "horilab-upload.timer",
        "horilab-controller.service",
    ):
        shutil.copy2(PI_SETUP / name, stage / name)
    # 업로드 유닛 둘: 타이머(2분 넘게 안 바뀐 파일만)와 끄기 때(막 닫은 파일도, 0047의 2)
    for name, args in (
        ("horilab-upload.service", sync.pi_upload_args()),
        ("horilab-upload-now.service", sync.pi_upload_now_args()),
    ):
        template = (PI_SETUP / f"{name}.in").read_text(encoding="utf-8")
        (stage / name).write_text(upload_unit(template, args), encoding="utf-8", newline="\n")
    # 설치 설정의 처음 값: 파이에 없을 때 한 번만 깐다 (0047의 7)
    shutil.copy2(ROOT / "data" / "installation.toml", stage / "installation.toml")
    shutil.copy2(rclone, stage / "rclone")
    user = remote.run("id -un").stdout.strip()
    folder = remote.run("mktemp -d /tmp/horilab-setup.XXXXXX").stdout.strip()
    try:
        remote.copy(sorted(stage.iterdir()), folder)
        mode = "apply" if yes else "check"
        result = remote.run(
            f"sudo -n sh {shlex.quote(folder)}/setup.sh {mode} {shlex.quote(user)}", check=False
        )
        print(result.stdout, end="")
        print(result.stderr, end="", file=sys.stderr)
    finally:
        remote.run(f"rm -rf {shlex.quote(folder)}", check=False)
    if not yes:
        print("--yes를 붙이면 '할 것'을 넣는다 (드라이브 로그인과 다시 켜기는 따로 한다)")
    elif result.returncode == 0:
        print("그룹은 다시 로그인해야, 부팅 인자는 다시 켜야 걸린다. 다 하면 setup으로 다시 본다")
    return result.returncode


# --- 드라이브 로그인 ---------------------------------------------------------------------------------


def authorize(rclone: sync.Rclone, client_id: str, client_secret: str) -> str:
    """PC의 브라우저로 구글 로그인을 하고 토큰을 받는다. 안내 줄은 보이고 토큰은 화면에 내지 않는다."""
    command = rclone.command("authorize", "drive", client_id, client_secret)
    lines: list[str] = []
    with subprocess.Popen(command, stdout=subprocess.PIPE, text=True, encoding="utf-8") as proc:
        assert proc.stdout is not None
        hiding = False
        for line in proc.stdout:
            lines.append(line)
            if PASTE_START in line:
                hiding = True
            if not hiding:
                print(line, end="")
            if PASTE_END in line:
                hiding = False
    if proc.returncode != 0:
        raise SystemExit(f"구글 로그인을 하지 못했다 (끝 코드 {proc.returncode})")
    return parse_authorize("".join(lines))


def login(remote: Remote) -> int:
    rclone = sync.Rclone(sync.ensure_rclone(), sync.CONFIG, sync.CACHE)
    settings = sync.remote_settings(rclone)
    if not settings or not settings.get("client_id") or not settings.get("client_secret"):
        raise SystemExit("이 PC에서 먼저 로그인한다: uv run tools/sync.py login --client <앱 파일>")
    print(
        "브라우저가 열리면, 데이터를 둘 구글 계정으로 로그인해 허용한다 (이 파이의 업로드 사용자 몫)."
    )
    token = authorize(rclone, settings["client_id"], settings["client_secret"])
    config = pi_config(settings["client_id"], settings["client_secret"], token)
    write = "sudo -n sh -c " + shlex.quote(
        f"umask 077 && cat > {UPLOAD_CONFIG}.new && "
        f"chown horilab-upload:horilab-upload {UPLOAD_CONFIG}.new && "
        f"mv {UPLOAD_CONFIG}.new {UPLOAD_CONFIG}"
    )
    remote.run(write, input_text=config)
    folder = sync.REMOTE_ROOT
    probe = remote.run(
        f"sudo -n -u horilab-upload /usr/local/bin/rclone --config {UPLOAD_CONFIG} "
        f"--cache-dir {UPLOAD_HOME}/cache lsjson --stat {shlex.quote(folder)}",
        check=False,
    )
    if probe.returncode == 0:
        print(f"드라이브의 {folder}에 닿았다. 기록 올리기를 한 번 돌린다")
        remote.run("sudo -n systemctl start --no-block horilab-upload.service", check=False)
        return 0
    print(f"드라이브에 닿지 못했다 (끝 코드 {probe.returncode}):\n{probe.stderr}")
    return 1


# --- 배포 ------------------------------------------------------------------------------------------


def build_release(name: str, commit: str, dirty: bool) -> Path:
    """판 폴더를 PC에 만든다: 실행 파일, 로봇 설정, 설치 설정의 처음 값, 부딪힘 검사의 형상, 시험 순서,
    SHA256SUMS, RELEASE.json."""
    if pi_build.main(["-p", BINARY, "--bin", BINARY]) != 0:
        raise SystemExit("파이용 빌드가 실패했다")
    binary = ROOT / "target" / pi_build.MUSL / "release" / BINARY
    stage = STAGE / name
    if stage.exists():
        shutil.rmtree(stage)
    (stage / "data").mkdir(parents=True)
    shutil.copy2(binary, stage / BINARY)
    shutil.copy2(ROOT / "data" / "robot.toml", stage / "data" / "robot.toml")
    # 파이에 깔린 설치 설정이 없을 때 컨트롤러가 읽는 처음 값 (0047의 7)
    shutil.copy2(ROOT / "data" / "installation.toml", stage / "data" / "installation.toml")
    # run은 움직이기 전에 이 형상으로 부딪힘을 검사한다 (없으면 시작하지 않는다)
    shutil.copytree(ROOT / "data" / "collision", stage / "data" / "collision")
    scripts = ROOT / "data" / "scripts"
    if scripts.is_dir():
        shutil.copytree(scripts, stage / "data" / "scripts")
    files = sorted(p for p in stage.rglob("*") if p.is_file())
    sums = "".join(f"{sha256(p)}  {p.relative_to(stage).as_posix()}\n" for p in files)
    (stage / "SHA256SUMS").write_text(sums, encoding="utf-8", newline="\n")
    info = {
        "name": name,
        "commit": commit,
        "uncommitted_changes": dirty,
        "built": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "files": [p.relative_to(stage).as_posix() for p in files],
    }
    (stage / "RELEASE.json").write_text(
        json.dumps(info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n"
    )
    return stage


def remote_state(remote: Remote) -> tuple[str | None, list[str]]:
    """파이의 지금 판과 판 목록."""
    out = remote.run(
        f"readlink {CURRENT} || true; echo ---; ls -1 {RELEASES} 2>/dev/null || true"
    ).stdout
    head, _, tail = out.partition("---")
    current = Path(head.strip()).name if head.strip() else None
    return current, [n for n in tail.split() if n]


@dataclass(frozen=True)
class ServiceState:
    """컨트롤러 서비스의 지금 (systemctl show)."""

    loaded: bool  # 유닛이 깔려 있다 (처음 설정을 했다)
    active: str  # ActiveState: active, activating, deactivating, inactive, failed
    pid: int  # MainPID (돌지 않으면 0)
    status: str  # StatusText: 서비스가 알린 상태 글 (예: "off: 꺼짐, 정상")

    @property
    def up(self) -> bool:
        """돌고 있거나 뜨는 중이다 (다시 띄우는 사이를 기다리는 것도 뜨는 중이다)."""
        return self.active in ("active", "activating", "reloading")

    @property
    def phase(self) -> str | None:
        """상태 글 앞의 흐름 이름 (API의 phase). 아직 알리지 않았으면 없다."""
        head, sep, _ = self.status.partition(":")
        return head.strip() if sep else None

    def describe(self) -> str:
        if not self.loaded:
            return "유닛이 없다 (처음 설정 전)"
        if self.active != "active":
            return f"돌지 않는다 ({self.active})"
        return f"{self.status or '상태를 아직 알리지 않았다'} (프로세스 {self.pid})"


def parse_service(text: str) -> ServiceState:
    """`systemctl show -p LoadState -p ActiveState -p MainPID -p StatusText`의 출력 (이름=값 줄)."""
    values: dict[str, str] = {}
    for line in text.splitlines():
        key, sep, value = line.partition("=")
        if sep:
            values[key.strip()] = value.strip()
    pid = values.get("MainPID", "0")
    return ServiceState(
        loaded=values.get("LoadState") == "loaded",
        active=values.get("ActiveState", "unknown"),
        pid=int(pid) if pid.isdigit() else 0,
        status=values.get("StatusText", ""),
    )


def service_state(remote: Remote) -> ServiceState:
    out = remote.run(
        f"systemctl show {SERVICE} -p LoadState -p ActiveState -p MainPID -p StatusText",
        check=False,
    )
    return parse_service(out.stdout)


def other_controllers(pgrep: str, service_pid: int) -> list[str]:
    """서비스가 아닌 컨트롤러 프로세스 (pgrep의 출력에서 서비스의 프로세스를 뺀다)."""
    return [pid for pid in pgrep.split() if pid != str(service_pid)]


def blocker(state: ServiceState, others: Sequence[str]) -> str | None:
    """판을 바꾸거나 서비스를 멈추면 안 되는 까닭 (0047의 8): 명령으로 돌리는 컨트롤러가 있거나, 떠 있는 서비스가
    꺼짐이 아니다. 뜨는 중이거나 멈춰 있는 서비스는 서보를 쥐고 움직이지 않아 막지 않는다."""
    if others:
        return f"컨트롤러 명령이 돌고 있다 (프로세스 {', '.join(others)}). 끝난 뒤에 한다"
    if state.active == "active" and state.phase != OFF:
        return (
            f"컨트롤러 서비스가 꺼짐이 아니다: {state.describe()}. 쉬러 가서(쉬는 자세, 토크 꺼짐) "
            "한다 (게임패드 +나 horibot-remote rest)"
        )
    return None


def ensure_off(remote: Remote) -> ServiceState:
    """서비스에 물어 꺼짐일 때만 지나간다 (0047의 8)."""
    state = service_state(remote)
    others = other_controllers(remote.run(f"pgrep -x {PROCESS} || true").stdout, state.pid)
    why = blocker(state, others)
    if why:
        raise SystemExit(why)
    return state


def stop_service(remote: Remote) -> None:
    remote.run(f"sudo -n systemctl stop {SERVICE}")


def start_service(remote: Remote) -> ServiceState:
    """서비스를 띄운다. systemd는 서비스가 떴다고 알릴 때까지 기다린다. 상태 글을 알릴 틈을 두고 지금을 읽는다."""
    remote.run(f"sudo -n systemctl start {SERVICE}", check=False)
    time.sleep(1.0)
    state = service_state(remote)
    if state.active != "active":
        log = remote.run(
            f"sudo -n journalctl -u {SERVICE} -n 20 --no-pager -o cat || true", check=False
        )
        print(f"컨트롤러 서비스가 뜨지 않았다 ({state.active}). 마지막 로그:\n{log.stdout}", end="")
    return state


def switch(remote: Remote, name: str) -> None:
    """current 링크를 한 번에 바꾼다 (새 링크를 만들어 이름을 바꾼다)."""
    remote.run(
        f"ln -sfn releases/{shlex.quote(name)} {CURRENT}.new && mv -T {CURRENT}.new {CURRENT}"
    )


def self_check(remote: Remote, commit: str | None) -> bool:
    """지금 판의 자가 점검: 판(커밋)을 답하고 로봇 설정을 읽어야 통과다."""
    result = remote.run(
        f"cd {CURRENT} && ./{BINARY} selfcheck --settings data/robot.toml", check=False
    )
    print(result.stdout, end="")
    if result.returncode != 0:
        print(result.stderr, end="")
        return False
    first = result.stdout.splitlines()[0] if result.stdout else ""
    return commit is None or commit[:7] in first


def change_release(remote: Remote, target: str, current: str | None, commit: str | None) -> bool:
    """current를 target으로 바꾼다 (0047의 8): 꺼짐을 확인하고, 돌던 서비스는 멈췄다가 새 판으로 다시 띄운다. 새
    판이 자가 점검을 통과하지 못하거나 서비스로 뜨지 않으면 앞 판으로 되돌리고 False다."""
    state = ensure_off(remote)
    was_up = state.loaded and state.up
    if was_up:
        stop_service(remote)
        print("컨트롤러 서비스를 멈췄다 (꺼짐)")
    switch(remote, target)
    why = None
    if not self_check(remote, commit):
        why = "새 판이 자가 점검을 통과하지 못했다"
    elif was_up:
        started = start_service(remote)
        if started.active == "active":
            print(f"컨트롤러 서비스를 새 판으로 띄웠다: {started.describe()}")
        else:
            why = "새 판의 컨트롤러 서비스가 뜨지 않았다"
    elif state.loaded:
        print(
            f"컨트롤러 서비스는 멈춰 둔 채다 (띄우기: uv run tools/deploy.py start {remote.host})"
        )
    if why is None:
        return True
    if current:
        switch(remote, current)
        print(f"{why}: {current}로 되돌렸다")
        if was_up:
            print(f"컨트롤러 서비스: {start_service(remote).describe()}")
    else:
        print(f"{why} (되돌릴 판이 없다)")
    return False


def deploy(remote: Remote, yes: bool) -> int:
    commit = git("rev-parse", "HEAD")
    dirty = bool(git("--no-optional-locks", "status", "--porcelain"))
    name = release_name(dt.datetime.now(), commit, dirty)
    current, names = remote_state(remote)
    print(f"{remote.host}: 지금 판 {current or '없음'}, 남은 판 {len(names)}개")
    print(f"컨트롤러 서비스: {service_state(remote).describe()}")
    print(f"새 판 {name}" + (" (커밋하지 않은 변경이 들어간다)" if dirty else ""))
    if not yes:
        print(
            "--yes를 붙이면 빌드해 올리고 current를 바꾼다 (서비스는 꺼짐일 때만 멈췄다가 다시 띄운다)"
        )
        return 0
    ensure_off(remote)
    stage = build_release(name, commit, dirty)
    incoming = f"{RELEASES}/.incoming-{name}"
    remote.run(f"rm -rf {incoming}")
    remote.copy([stage], incoming)
    # scp는 PC의 권한 값을 옮겨 온다. 윈도우 PC에서는 폴더가 0707처럼 되어, 서비스 사용자(horilab 그룹)는 들어가지
    # 못하고 다른 사용자는 쓸 수 있었다 (2026-11-30). 판은 폴더 755, 파일 644, 실행 파일 755로 맞춘다
    remote.run(
        f"cd {incoming} && find . -type d -exec chmod 755 {{}} + && "
        f"find . -type f -exec chmod 644 {{}} + && chmod 755 {BINARY} && "
        f"sha256sum -c --quiet SHA256SUMS && mv {incoming} {RELEASES}/{name}"
    )
    if not change_release(remote, name, current, commit):
        return 1
    for old in releases_to_prune([*names, name], name):
        remote.run(f"rm -rf {RELEASES}/{shlex.quote(old)}")
        print(f"옛 판을 지웠다: {old}")
    print(f"{remote.host}: 지금 판 {name}")
    return 0


def rollback(remote: Remote, yes: bool) -> int:
    current, names = remote_state(remote)
    target = previous_release(names, current)
    print(f"{remote.host}: 지금 판 {current or '없음'}, 되돌릴 판 {target or '없음'}")
    if target is None:
        return 1
    if not yes:
        print("--yes를 붙이면 되돌린다 (서비스는 꺼짐일 때만 멈췄다가 다시 띄운다)")
        return 0
    return 0 if change_release(remote, target, current, None) else 1


def stop(remote: Remote) -> int:
    """컨트롤러 서비스를 멈춘다: 꺼짐일 때만 (0047의 8). 파이에서 명령(run, zero 등)을 돌리기 전에 한다."""
    state = service_state(remote)
    print(f"{remote.host}: 컨트롤러 서비스 {state.describe()}")
    if not state.loaded or not state.up:
        return 0
    ensure_off(remote)
    stop_service(remote)
    print(f"멈췄다. 다시 띄우기: uv run tools/deploy.py start {remote.host}")
    return 0


def start(remote: Remote) -> int:
    """컨트롤러 서비스를 띄운다 (꺼짐에서 시작해 서보를 읽기만 한다, 0047의 2)."""
    state = service_state(remote)
    if not state.loaded:
        print(f"{remote.host}: 컨트롤러 서비스의 유닛이 없다. 먼저 처음 설정을 한다 (setup --yes)")
        return 1
    others = other_controllers(remote.run(f"pgrep -x {PROCESS} || true").stdout, state.pid)
    if others:
        print(
            f"{remote.host}: 컨트롤러 명령이 돌고 있다 (프로세스 {', '.join(others)}). 끝난 뒤에 띄운다"
        )
        return 1
    started = start_service(remote)
    print(f"{remote.host}: 컨트롤러 서비스 {started.describe()}")
    return 0 if started.active == "active" else 1


def status(remote: Remote) -> int:
    current, names = remote_state(remote)
    print(f"{remote.host}: 지금 판 {current or '없음'}")
    for n in sorted(names):
        print(f"  {'*' if n == current else ' '} {n}")
    print(f"컨트롤러 서비스: {service_state(remote).describe()}")
    if current:
        self_check(remote, None)
    out = remote.run(
        "systemctl is-active horilab-upload.timer || true; "
        "systemctl show horilab-upload.service -p Result -p ExecMainExitTimestamp --value || true; "
        f"df -h --output=avail {RECORDS} 2>/dev/null | tail -n 1 || true; "
        f"if sudo -n test -f {UPLOAD_CONFIG}; then echo 드라이브 로그인함; else echo 드라이브 로그인 전; fi",
        check=False,
    ).stdout.split("\n")
    lines = [line.strip() for line in out if line.strip()]
    print("기록 올리기: " + " | ".join(lines))
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="uv run tools/deploy.py",
        description="컨트롤러 파이의 처음 설정과 배포 (0026의 4, 5).",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    for name, text, takes_yes in (
        ("setup", "처음 설정: 지금 상태를 보고, --yes면 빠진 것을 넣는다", True),
        ("login", "업로드 사용자의 드라이브 로그인 (브라우저, 파이마다 한 번)", False),
        ("deploy", "컨트롤러를 빌드해 새 판으로 올린다", True),
        ("rollback", "바로 앞 판으로 되돌린다", True),
        ("status", "지금 판, 남은 판, 컨트롤러 서비스, 자가 점검, 기록 올리기", False),
        ("stop", "컨트롤러 서비스를 멈춘다 (팔이 꺼짐일 때만)", False),
        ("start", "컨트롤러 서비스를 띄운다", False),
    ):
        command = commands.add_parser(name, help=text)
        command.add_argument("host", metavar="파이", help="ssh에 주는 이름 (예: hori1)")
        if takes_yes:
            command.add_argument("--yes", action="store_true", help="보여 준 대로 바꾼다")
    args = parser.parse_args(argv)
    remote = Remote(args.host)
    if args.command == "setup":
        return setup(remote, args.yes)
    if args.command == "login":
        return login(remote)
    if args.command == "deploy":
        return deploy(remote, args.yes)
    if args.command == "rollback":
        return rollback(remote, args.yes)
    if args.command == "stop":
        return stop(remote)
    if args.command == "start":
        return start(remote)
    return status(remote)


if __name__ == "__main__":
    sys.exit(main())
