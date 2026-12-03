"""컨트롤러 파이의 처음 설정과 배포 (docs/decisions/0026-pi-runtime-deploy-records.md의 4, 5, 7, 0047의 8).

    uv run tools/deploy.py setup <파이> [--yes]     처음 설정: 지금 상태를 보고, --yes면 빠진 것을 넣는다
    uv run tools/deploy.py login <파이>             업로드 사용자의 NAS 연결 (파이마다 한 번, 공개 키는 NAS 관리자가 넣는다)
    uv run tools/deploy.py camera <카메라 파이> --controller <파이> [--yes]
                                                    카메라 파이의 처음 설정: 카메라 서비스, 인증서 받기, 끄기 때
                                                    컨트롤러 파이가 이 파이를 끄게 한다
    uv run tools/deploy.py camera-deploy <카메라 파이> [--yes]
                                                    카메라 파이 서비스(pi/camera)를 새 판으로 올리고 다시 띄운다
    uv run tools/deploy.py camera-mode <카메라 파이> <1280x720@5|default> [--yes]
                                                    D405 모드를 그날만 바꾼다 (파이를 다시 켜면 기본 모드)
    uv run tools/deploy.py deploy <파이> [--yes]    컨트롤러를 빌드해 새 판으로 올린다
    uv run tools/deploy.py rollback <파이> [--yes]  바로 앞 판으로 되돌린다
    uv run tools/deploy.py status <파이>            지금 판, 남은 판, 컨트롤러 서비스, 자가 점검, 기록 올리기
    uv run tools/deploy.py stop <파이>              컨트롤러 서비스를 멈춘다 (팔이 꺼짐일 때만)
    uv run tools/deploy.py start <파이>             컨트롤러 서비스를 띄운다

- <파이>는 ssh에 주는 이름이다 (예: hori1). SSH 키로 들어가고 sudo는 비밀번호 없이 된다.
- 처음 설정은 pi/controller/setup.sh를 파이에서 root로 돌린다. 업로드 유닛 둘(타이머, 끄기 때)의 rclone 인자는
  tools/sync.py에서 가져온다. 인증서를 받아 오는 유닛(0048의 7)의 인자는 여기서 채운다. 파이용 rclone은 PC가 공식
  배포를 받아 해시를 맞춰 올린다. 설치 설정의 처음 값도 올려, 파이에 없을 때 한 번만 깐다 (0047의 7).
- NAS 연결(login)은 이 PC의 NAS 설정(uv run tools/sync.py login)에서 주소와 박아 둔 호스트 키를 가져온다. 파이의
  열쇠는 파이에서 만들어 파이 밖으로 나가지 않는다.
- 판마다 /opt/horilab/releases/<날짜시각>-<커밋>/에 실행 파일과 로봇 설정(data/robot.toml), 설치 설정의 처음
  값(data/installation.toml, 0047의 7), 보정 결과의 처음 값과 무게 모형(data/calibration.toml, data/masses.json,
  0049의 5), 부딪힘 검사의 형상(data/collision/, 0041), 시험 순서(data/scripts/), 펜던트 화면 파일(pendant/,
  0048의 9: 배포할 때 corepack pnpm build로 만든다)을 둔다.
  컨트롤러는 파이에 깔린 설치 설정(/var/lib/horilab/settings/)이 있으면 그것을 읽고, 배포는 그것을 덮지 않는다.
  임시 폴더에 올려 권한(폴더와 실행 파일 755, 파일 644)과 SHA-256을 맞춘 뒤 판 폴더로 옮기고, current 링크는
  한 번에 바꾼다.
  새 판이 자가 점검(selfcheck)을 답하지 않거나 서비스로 뜨지 않으면 앞 판으로 되돌린다. 최근 KEEP개 판만 남긴다.
- 컨트롤러 서비스(horilab-controller, 0047의 8)에 물어 꺼짐일 때만 판을 바꾸고 서비스를 멈춘다. 서비스가
  알린 상태 글(systemctl의 StatusText) 앞의 흐름 이름이 off여야 한다. 명령으로 돌리는 컨트롤러(run 등)가 있으면
  바꾸지 않는다. 판을 바꿀 때 돌던 서비스는 멈췄다가 새 판으로 다시 띄운다. --yes가 없으면 할 일만 보여 준다.
- 파이에서 명령을 돌릴 때는 서비스를 먼저 멈춘다 (stop): cd /opt/horilab/current && ./horibot-controller <명령>
  --records /var/lib/horilab/records ... 끝나면 start로 다시 띄운다.
- 카메라 파이 (0048의 5): 처음 설정(camera)이 pi/camera/setup.sh를 돌린다. 판(camera-deploy)은
  /opt/horilab/camera/releases/<날짜시각>-<커밋>/에 pi/camera와 그것이 쓰는 꾸러미(packages/camera, packages/bus)를
  레포와 같은 상대 자리로 풀고, 로그인 사용자의 uv로 환경을 만든다 (Python은 /opt/horilab/camera/python에 받는다:
  서비스 사용자가 읽는다). current를 바꾸고 서비스를 다시 띄운다. 카메라를 보는 쪽이 있어도 판을 바꾼다 (보기만
  하는 영상이라 화면은 다시 붙는다). 최근 CAMERA_KEEP개 판만 남긴다.
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import tarfile
import time
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:  # uv run tools/deploy.py로 돌 때 tools 패키지를 찾게 한다
    sys.path.insert(0, str(ROOT))

from tools import pi_build, sync  # noqa: E402

PI_SETUP = ROOT / "pi" / "controller"
CAMERA_SETUP = ROOT / "pi" / "camera" / "setup.sh"
CAMERA_UNIT = ROOT / "pi" / "camera" / "horilab-camera.service"
PENDANT = ROOT / "pendant"  # 펜던트 화면의 pnpm 워크스페이스. 만든 파일은 app/dist/
STAGE = ROOT / "build" / "deploy"
BINARY = "horibot-controller"
PROCESS = BINARY[:15]  # 리눅스가 보이는 프로세스 이름은 15자에서 잘린다
OPT = "/opt/horilab"
RELEASES = f"{OPT}/releases"
CURRENT = f"{OPT}/current"
RECORDS = sync.PI_RECORDS
UPLOAD_HOME = "/var/lib/horilab-upload"
UPLOAD_CONFIG = f"{UPLOAD_HOME}/rclone.conf"
UPLOAD_KEY = f"{UPLOAD_HOME}/nas_ed25519"  # 업로드 사용자가 NAS에 붙는 열쇠 (파이에서 만든다)
# 올리기를 마친 때 (업로드 유닛이 쓰고 컨트롤러가 --upload-status로 읽는다)
LAST_OK = "/var/lib/horilab/upload/last-ok"
# 끄기 때 카메라 파이를 끄는 열쇠와 카메라 파이의 호스트 키 (setup.sh, 컨트롤러 유닛의 플래그와 같은 자리)
KEYS = "/var/lib/horilab/keys"
CAMERA_KEY = f"{KEYS}/camera-pi-poweroff"
CAMERA_KNOWN_HOSTS = f"{KEYS}/known_hosts"
CAMERA_USER = "horilab-poweroff"  # 카메라 파이에서 끄기만 하는 사용자 (pi/camera/setup.sh)
# 카메라 파이의 판 폴더와 서비스 (pi/camera/setup.sh, horilab-camera.service)
CAMERA_DIR = f"{OPT}/camera"
CAMERA_RELEASES = f"{CAMERA_DIR}/releases"
CAMERA_CURRENT = f"{CAMERA_DIR}/current"
CAMERA_SERVICE = "horilab-camera.service"
CAMERA_KEEP = 3
# 카메라 모드를 그날만 바꾸는 유닛 덮개 (camera-mode): /run은 파이를 다시 켜면 비워진다
CAMERA_MODE_DROPIN = f"/run/systemd/system/{CAMERA_SERVICE}.d/mode.conf"
CAMERA_MODE = re.compile(r"^(\d+)x(\d+)@(\d+)$")
# 판에 넣는 레포 폴더: 카메라 파이 프로그램과 그것이 경로로 쓰는 꾸러미 (pi/camera/pyproject.toml)
CAMERA_TREES = ("pi/camera", "packages/camera", "packages/bus")
CAMERA_SKIP = {"__pycache__", ".venv", ".pytest_cache", ".ruff_cache", "tests"}
# 집 안 이름의 인증서 (0048의 7): NAS가 파이의 NAS 사용자 홈에 두고(tools/nas/tls-renew.sh) 파이가 받아 온다.
# 컨트롤러 유닛의 --tls와 같은 자리다. 파이의 NAS 사용자가 SFTP로 보는 자기 홈은 home/이다 (DSM)
TLS_FILE = "/var/lib/horilab/tls/home.pem"
TLS_SOURCE = f"{sync.REMOTE}:home/tls/home.pem"
# 컨트롤러 서비스의 유닛 (0047의 8, crates/controller/src/system.rs의 SERVICE_UNIT)
SERVICE = "horilab-controller.service"
# 서비스의 상태 글에서 꺼짐을 뜻하는 흐름 이름 (API의 phase, crates/controller/src/service.rs의 status_text)
OFF = "off"
KEEP = 5  # 남길 판 수
RELEASE_NAME = re.compile(r"^\d{8}-\d{6}-[0-9a-f]{7,}(-dirty)?$")


@dataclass(frozen=True)
class Remote:
    """ssh로 닿는 파이."""

    host: str

    def run(
        self, command: str, *, input_text: str | None = None, check: bool = True
    ) -> subprocess.CompletedProcess[str]:
        """파이에서 sh 명령을 돌리고 출력을 받는다. 넘기는 글은 바이트로 보낸다: 글자로 넘기면 윈도우가 줄 끝을
        CRLF로 바꿔 파이의 설정 파일(rclone 설정, known_hosts)에 들어간다 (2026-12-01)."""
        raw = subprocess.run(
            ["ssh", "-o", "BatchMode=yes", self.host, command],
            input=None if input_text is None else input_text.encode("utf-8"),
            capture_output=True,
            check=False,
        )
        result = subprocess.CompletedProcess(
            raw.args,
            raw.returncode,
            raw.stdout.decode("utf-8", "replace"),
            raw.stderr.decode("utf-8", "replace"),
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


def tls_args() -> list[str]:
    """인증서를 받아 오는 rclone 인자 (0048의 7): 바뀌었을 때만 받는다. NAS에 닿지 않으면 곧 그만두고 갖고 있던
    것을 쓴다."""
    return [
        "copyto",
        TLS_SOURCE,
        TLS_FILE,
        "--contimeout",
        "10s",
        "--timeout",
        "30s",
        "--retries",
        "3",
        "--low-level-retries",
        "3",
    ]


def upload_unit(template: str, args: Sequence[str], cleanup: Sequence[str] | None = None) -> str:
    """rclone을 쓰는 유닛(기록 올리기, 인증서 받기): 틀의 @RCLONE_ARGS@와 @RCLONE_CLEANUP_ARGS@(오래된 기록
    지우기)를 인자로 채운다."""
    if "@RCLONE_ARGS@" not in template:
        raise SystemExit("업로드 유닛 틀에 @RCLONE_ARGS@가 없다")
    if (cleanup is None) != ("@RCLONE_CLEANUP_ARGS@" not in template):
        raise SystemExit("업로드 유닛 틀의 @RCLONE_CLEANUP_ARGS@와 지우기 인자가 맞지 않는다")
    unit = template.replace("@RCLONE_ARGS@", " ".join(shlex.quote(a) for a in args))
    if cleanup is not None:
        unit = unit.replace("@RCLONE_CLEANUP_ARGS@", " ".join(shlex.quote(a) for a in cleanup))
    return unit


def pi_config(host: str, host_keys: str) -> str:
    """파이의 업로드 사용자가 쓰는 rclone 설정: PC와 같은 NAS 주소와 박아 둔 호스트 키, 파이의 NAS 사용자(지우지
    못한다)와 파이에서 만든 열쇠."""
    return sync.config_section(
        sync.REMOTE, sync.sftp_options(host, sync.PI_USER, UPLOAD_KEY, host_keys)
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
        "horilab-tls.timer",
        "horilab-controller.service",
    ):
        shutil.copy2(PI_SETUP / name, stage / name)
    # 업로드 유닛 둘(타이머: 2분 넘게 안 바뀐 파일만, 오래된 기록 지우기. 끄기 때: 막 닫은 파일도, 0047의 2)과
    # 인증서를 받아 오는 유닛 (0048의 7)
    for name, args, cleanup in (
        ("horilab-upload.service", sync.pi_upload_args(), sync.pi_cleanup_args()),
        ("horilab-upload-now.service", sync.pi_upload_now_args(), None),
        ("horilab-tls.service", tls_args(), None),
    ):
        template = (PI_SETUP / f"{name}.in").read_text(encoding="utf-8")
        unit = upload_unit(template, args, cleanup)
        (stage / name).write_text(unit, encoding="utf-8", newline="\n")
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
        print("--yes를 붙이면 '할 것'을 넣는다 (NAS 연결, 카메라 파이, 다시 켜기는 따로 한다)")
    elif result.returncode == 0:
        print("그룹은 다시 로그인해야, 부팅 인자는 다시 켜야 걸린다. 다 하면 setup으로 다시 본다")
    return result.returncode


# --- NAS 연결 --------------------------------------------------------------------------------------


def login(remote: Remote, nas_host: str | None) -> int:
    """업로드 사용자의 NAS 연결 (0026의 5): 파이에서 열쇠를 만들고(없을 때), 이 PC의 NAS 설정에서 주소와 박아 둔
    호스트 키를 가져와 설정을 쓴 뒤, 업로드 사용자로 NAS에 닿는지 본다. 닿지 않으면 NAS 관리자가 넣을 공개 키를
    보인다. 주소는 파이에서 닿는 것이어야 한다 (밖의 PC에서 돌리면 --nas-host로 집 랜 주소를 준다)."""
    rclone = sync.Rclone(sync.ensure_rclone(), sync.CONFIG, sync.CACHE)
    settings = sync.remote_settings(rclone) or {}
    host_keys = settings.get("host_keys")
    if not settings.get("host") or not host_keys:
        raise SystemExit("이 PC의 NAS 설정이 먼저다: uv run tools/sync.py login --host <주소>")
    host = nas_host or settings["host"]
    name = remote.run("hostname").stdout.strip() or remote.host
    make_key = (
        f"test -f {UPLOAD_KEY} || ssh-keygen -q -t ed25519 -N '' "
        f"-C {shlex.quote('horibot-' + name)} -f {UPLOAD_KEY}"
    )
    remote.run(f"sudo -n -u horilab-upload sh -c {shlex.quote(make_key)}")
    public = remote.run(f"sudo -n cat {UPLOAD_KEY}.pub").stdout.strip()
    write = "sudo -n sh -c " + shlex.quote(
        f"umask 077 && cat > {UPLOAD_CONFIG}.new && "
        f"chown horilab-upload:horilab-upload {UPLOAD_CONFIG}.new && "
        f"mv {UPLOAD_CONFIG}.new {UPLOAD_CONFIG}"
    )
    remote.run(write, input_text=pi_config(host, host_keys))
    folder = f"{sync.REMOTE_ROOT}/records"
    probe = remote.run(
        f"sudo -n -u horilab-upload /usr/local/bin/rclone --config {UPLOAD_CONFIG} "
        f"--cache-dir {UPLOAD_HOME}/cache lsjson --stat {shlex.quote(folder)}",
        check=False,
    )
    if probe.returncode == 0:
        print(f"NAS의 {folder}에 닿았다 ({sync.PI_USER}). 기록 올리기와 인증서 받기를 한 번 돌린다")
        for unit in ("horilab-upload.service", "horilab-tls.service"):
            remote.run(f"sudo -n systemctl start --no-block {unit}", check=False)
        return 0
    print(f"NAS에 닿지 못했다 (끝 코드 {probe.returncode}):\n{probe.stderr}", end="")
    print(
        f"공개 키가 NAS에 없으면, NAS 관리자가 아래 줄을 {sync.PI_USER}의 홈 .ssh/authorized_keys에 넣은 뒤 "
        "login을 다시 돌린다 (docs/setup.md의 NAS):"
    )
    print(f"restrict {public}")
    return 1


# --- 카메라 파이 ----------------------------------------------------------------------------------


def camera_line(host: str, public_key: str) -> str:
    """known_hosts 한 줄: 컨트롤러가 붙는 이름(<카메라 파이>.local)과 카메라 파이의 호스트 키."""
    algorithm, blob = public_key.split()[:2]
    return f"{host} {algorithm} {blob}\n"


def merged_known_hosts(text: str, line: str) -> str:
    """카메라 파이 호스트 키 파일: 이 카메라 파이의 줄은 새 줄로 바꾸고 다른 카메라 파이의 줄은 그대로 둔다."""
    host = line.split()[0]
    kept = [row for row in text.splitlines() if row.strip() and row.split()[0] != host]
    return "".join(f"{row}\n" for row in kept) + line


def camera(camera_pi: Remote, controller: Remote, yes: bool) -> int:
    """카메라 파이의 처음 설정 (0048의 5, 0026의 7): 카메라 서비스와 인증서 받기, 이름 알리기, 끄기만 하는 사용자를
    둔다(pi/camera/setup.sh). 컨트롤러 파이에는 카메라 파이의 호스트 키를 박는다 (다른 카메라 파이의 줄은 둔다).
    호스트 키는 이 PC가 이미 믿고 붙는 ssh로 카메라 파이에서 읽어 온다. 켜 둔 카메라 파이가 실제로 꺼지는지는
    + 3초로 끌 때 본다."""
    public = controller.run(f"sudo -n cat {CAMERA_KEY}.pub", check=False).stdout.strip()
    if not public.startswith("ssh-ed25519 "):
        raise SystemExit(
            f"{controller.host}에 카메라 파이 열쇠가 없다. 먼저: uv run tools/deploy.py setup {controller.host} --yes"
        )
    rclone = sync.ensure_rclone(sync.PI_PLATFORM)
    stage = STAGE / "camera-setup"
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True)
    shutil.copy2(CAMERA_SETUP, stage / "setup.sh")
    shutil.copy2(CAMERA_UNIT, stage / CAMERA_UNIT.name)
    shutil.copy2(PI_SETUP / "horilab-tls.timer", stage / "horilab-tls.timer")
    template = (PI_SETUP / "horilab-tls.service.in").read_text(encoding="utf-8")
    (stage / "horilab-tls.service").write_text(
        upload_unit(template, tls_args()), encoding="utf-8", newline="\n"
    )
    shutil.copy2(rclone, stage / "rclone")
    name = camera_pi.run("hostname").stdout.strip()
    user = camera_pi.run("id -un").stdout.strip()
    host_key = camera_pi.run("cat /etc/ssh/ssh_host_ed25519_key.pub").stdout.strip()
    folder = camera_pi.run("mktemp -d /tmp/horilab-camera.XXXXXX").stdout.strip()
    try:
        camera_pi.copy(sorted(stage.iterdir()), folder)
        camera_pi.run(f"cat > {shlex.quote(folder)}/controller.pub", input_text=public + "\n")
        mode = "apply" if yes else "check"
        result = camera_pi.run(
            f"sudo -n sh {shlex.quote(folder)}/setup.sh {mode} {shlex.quote(user)} "
            f"{shlex.quote(folder)}/controller.pub",
            check=False,
        )
        print(result.stdout, end="")
        print(result.stderr, end="", file=sys.stderr)
    finally:
        camera_pi.run(f"rm -rf {shlex.quote(folder)}", check=False)
    line = camera_line(f"{name}.local", host_key)
    have = controller.run(f"sudo -n cat {CAMERA_KNOWN_HOSTS} 2>/dev/null || true", check=False)
    if line in have.stdout.splitlines(keepends=True):
        print(f"통과 카메라 파이 호스트 키: {controller.host}의 {CAMERA_KNOWN_HOSTS}")
    elif not yes:
        print(
            f"할 것 카메라 파이 호스트 키: {controller.host}의 {CAMERA_KNOWN_HOSTS}에 {name}.local"
        )
    else:
        write = "sudo -n sh -c " + shlex.quote(
            f"umask 077 && cat > {CAMERA_KNOWN_HOSTS}.new && "
            f"chown horilab-controller:horilab {CAMERA_KNOWN_HOSTS}.new && "
            f"mv {CAMERA_KNOWN_HOSTS}.new {CAMERA_KNOWN_HOSTS}"
        )
        controller.run(write, input_text=merged_known_hosts(have.stdout, line))
        print(
            f"바꿈 카메라 파이 호스트 키: {controller.host}의 {CAMERA_KNOWN_HOSTS}에 {name}.local"
        )
    if not yes:
        print("--yes를 붙이면 '할 것'을 넣는다 (NAS 연결은 login, 판은 camera-deploy로 따로 한다)")
    return result.returncode


def camera_files() -> list[Path]:
    """카메라 파이의 판에 넣는 레포 파일 (환경, 캐시, 시험은 뺀다)."""
    files: list[Path] = []
    for tree in CAMERA_TREES:
        for path in sorted((ROOT / tree).rglob("*")):
            relative = path.relative_to(ROOT)
            if path.is_file() and not CAMERA_SKIP & set(relative.parts) and path.suffix != ".pyc":
                files.append(relative)
    return files


def camera_archive(name: str) -> Path:
    """카메라 파이에 올릴 판: 레포와 같은 상대 자리의 tar (권한은 파일 644, 폴더 755)."""
    stage = STAGE / "camera-release"
    if stage.exists():
        shutil.rmtree(stage)
    stage.mkdir(parents=True)
    archive = stage / f"{name}.tar"

    def plain(info: tarfile.TarInfo) -> tarfile.TarInfo:
        info.uid = info.gid = 0
        info.uname = info.gname = ""
        info.mode = 0o755 if info.isdir() else 0o644
        return info

    with tarfile.open(archive, "w") as tar:
        for relative in camera_files():
            tar.add(ROOT / relative, arcname=relative.as_posix(), filter=plain)
    return archive


def camera_deploy(remote: Remote, yes: bool) -> int:
    """카메라 파이 서비스를 새 판으로 올리고 다시 띄운다 (0048의 5)."""
    commit = git("rev-parse", "HEAD")
    dirty = bool(git("--no-optional-locks", "status", "--porcelain"))
    name = release_name(dt.datetime.now(), commit, dirty)
    current = remote.run(f"readlink {CAMERA_CURRENT} || true", check=False).stdout.strip()
    print(f"{remote.host}: 지금 판 {current.rsplit('/', 1)[-1] or '없음'}")
    print(f"새 판 {name}" + (" (커밋하지 않은 변경이 들어간다)" if dirty else ""))
    if not yes:
        print("--yes를 붙이면 올리고 current를 바꾼 뒤 카메라 서비스를 다시 띄운다")
        return 0
    archive = camera_archive(name)
    folder = f"{CAMERA_RELEASES}/{name}"
    upload = remote.run("mktemp /tmp/horilab-camera-release.XXXXXX.tar").stdout.strip()
    try:
        remote.copy([archive], upload)
        remote.run(f"mkdir -p {shlex.quote(folder)} && tar -xf {upload} -C {shlex.quote(folder)}")
    finally:
        remote.run(f"rm -f {upload}", check=False)
    # Python과 꾸러미는 판 폴더 곁에 받아 둔다: 서비스 사용자는 로그인 사용자의 홈을 읽지 못한다
    env = f"UV_PYTHON_INSTALL_DIR={CAMERA_DIR}/python UV_CACHE_DIR={CAMERA_DIR}/cache"
    remote.run(
        f"cd {shlex.quote(folder)}/pi/camera && {env} $HOME/.local/bin/uv sync -q --frozen --no-dev"
    )
    remote.run(
        f"ln -sfn releases/{shlex.quote(name)} {CAMERA_DIR}/current.new && "
        f"mv -T {CAMERA_DIR}/current.new {CAMERA_CURRENT}"
    )
    since = remote.run("date '+%F %T'").stdout.strip()
    remote.run(f"sudo -n systemctl restart {CAMERA_SERVICE}")
    log = ""
    for _ in range(30):
        time.sleep(1)
        log = remote.run(
            f"journalctl -u {CAMERA_SERVICE} --since {shlex.quote(since)} -o cat --no-pager || true",
            check=False,
        ).stdout
        if "미리보기:" in log or "인증서를 기다린다" in log:
            break
    state = remote.run(f"systemctl is-active {CAMERA_SERVICE} || true", check=False).stdout.strip()
    print(f"카메라 서비스: {state}")
    print("".join(f"  {line}\n" for line in log.strip().splitlines()[-4:]), end="")
    names = remote.run(f"ls -1 {CAMERA_RELEASES}", check=False).stdout.split()
    for old in releases_to_prune(names, name, keep=CAMERA_KEEP):
        remote.run(f"rm -rf {CAMERA_RELEASES}/{shlex.quote(old)}", check=False)
    return 0 if state == "active" else 1


def camera_exec(extra: Sequence[str]) -> str:
    """카메라 유닛(레포의 pi/camera/horilab-camera.service)의 ExecStart 줄에 인자를 더한 것."""
    for line in CAMERA_UNIT.read_text(encoding="utf-8").splitlines():
        if line.startswith("ExecStart="):
            return line + "".join(f" {shlex.quote(a)}" for a in extra)
    raise SystemExit(f"{CAMERA_UNIT.name}에 ExecStart 줄이 없다")


def camera_mode_body(mode: str) -> str | None:
    """camera-mode의 덮개 내용: 1280x720@5처럼 준 모드로 serve.py를 띄우는 ExecStart. default면 None(덮개를 지운다)."""
    if mode == "default":
        return None
    found = CAMERA_MODE.match(mode)
    if found is None:
        raise SystemExit(f"모드는 1280x720@5처럼 쓰거나 default다: {mode}")
    width, height, fps = found.groups()
    line = camera_exec(["--width", width, "--height", height, "--fps", fps])
    return f"[Service]\nExecStart=\n{line}\n"


def camera_mode(remote: Remote, mode: str, yes: bool) -> int:
    """카메라 파이 서비스의 D405 모드를 그날만 바꾼다 (0049: 캘리브레이션 날은 1280x720@5). 덮개는 /run에 두어 파이를
    다시 켜면 지워진다: 끄기 때 컨트롤러가 카메라 파이를 끄므로, 다음 날은 늘 기본 모드(0039, 640×480 30장)로 뜬다."""
    body = camera_mode_body(mode)
    now = remote.run(f"cat {CAMERA_MODE_DROPIN} 2>/dev/null || true", check=False).stdout
    current = next((ln for ln in now.splitlines() if ln.startswith("ExecStart=/")), "")
    print(
        f"{remote.host}: 지금 "
        + (current.split("serve.py", 1)[-1].strip() if current else "기본 모드 (덮개 없음)")
    )
    print(
        "바꿀 것: "
        + ("덮개를 지워 기본 모드로" if body is None else f"{mode} (파이를 다시 켜면 지워진다)")
    )
    if not yes:
        print("--yes를 붙이면 바꾸고 카메라 서비스를 다시 띄운다 (보던 화면은 다시 붙는다)")
        return 0
    folder = CAMERA_MODE_DROPIN.rsplit("/", 1)[0]
    if body is None:
        remote.run(f"sudo -n rm -f {CAMERA_MODE_DROPIN}")
    else:
        remote.run(
            "sudo -n sh -c " + shlex.quote(f"mkdir -p {folder} && cat > {CAMERA_MODE_DROPIN}"),
            input_text=body,
        )
    since = remote.run("date '+%F %T'").stdout.strip()
    remote.run(f"sudo -n systemctl daemon-reload && sudo -n systemctl restart {CAMERA_SERVICE}")
    log = ""
    for _ in range(30):
        time.sleep(1)
        log = remote.run(
            f"journalctl -u {CAMERA_SERVICE} --since {shlex.quote(since)} -o cat --no-pager || true",
            check=False,
        ).stdout
        if "미리보기:" in log or "인증서를 기다린다" in log:
            break
    state = remote.run(f"systemctl is-active {CAMERA_SERVICE} || true", check=False).stdout.strip()
    print(f"카메라 서비스: {state}")
    print("".join(f"  {line}\n" for line in log.strip().splitlines()[-4:]), end="")
    return 0 if state == "active" else 1


# --- 배포 ------------------------------------------------------------------------------------------


def build_pendant() -> Path:
    """펜던트 화면 파일을 만든다 (0048의 9, pendant에서 corepack pnpm build). 만든 폴더를 돌려준다."""
    corepack = shutil.which("corepack")
    if corepack is None:
        raise SystemExit("corepack이 없다: Node를 깐다 (docs/setup.md의 레포 받기)")
    env = {**os.environ, "COREPACK_ENABLE_DOWNLOAD_PROMPT": "0"}
    if subprocess.run([corepack, "pnpm", "build"], cwd=PENDANT, env=env, check=False).returncode:
        raise SystemExit("펜던트 화면을 만들지 못했다 (pendant에서 corepack pnpm build)")
    dist = PENDANT / "app" / "dist"
    if not (dist / "index.html").is_file():
        raise SystemExit(f"펜던트 화면 파일이 없다: {dist / 'index.html'}")
    return dist


def build_release(name: str, commit: str, dirty: bool) -> Path:
    """판 폴더를 PC에 만든다: 실행 파일, 로봇 설정, 설치 설정의 처음 값, 부딪힘 검사의 형상, 시험 순서, 펜던트
    화면 파일, SHA256SUMS, RELEASE.json."""
    if pi_build.main(["-p", BINARY, "--bin", BINARY]) != 0:
        raise SystemExit("파이용 빌드가 실패했다")
    pendant = build_pendant()
    binary = ROOT / "target" / pi_build.MUSL / "release" / BINARY
    stage = STAGE / name
    if stage.exists():
        shutil.rmtree(stage)
    (stage / "data").mkdir(parents=True)
    shutil.copy2(binary, stage / BINARY)
    shutil.copy2(ROOT / "data" / "robot.toml", stage / "data" / "robot.toml")
    # 파이에 깔린 설치 설정이 없을 때 컨트롤러가 읽는 처음 값 (0047의 7)
    shutil.copy2(ROOT / "data" / "installation.toml", stage / "data" / "installation.toml")
    # 관절 각 보정 (0049의 5): 파이에 깔린 보정 결과가 없을 때 읽는 처음 값과, 버팀 토크를 셈할 무게 모형
    shutil.copy2(ROOT / "data" / "calibration.toml", stage / "data" / "calibration.toml")
    shutil.copy2(ROOT / "data" / "masses.json", stage / "data" / "masses.json")
    # run은 움직이기 전에 이 형상으로 부딪힘을 검사한다 (없으면 시작하지 않는다)
    shutil.copytree(ROOT / "data" / "collision", stage / "data" / "collision")
    scripts = ROOT / "data" / "scripts"
    if scripts.is_dir():
        shutil.copytree(scripts, stage / "data" / "scripts")
    # 컨트롤러는 실행 파일 옆의 pendant/를 낸다 (serve --pendant가 없을 때)
    shutil.copytree(pendant, stage / "pendant")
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
        f"if sudo -n test -f {UPLOAD_CONFIG}; then echo NAS 연결함; else echo NAS 연결 전; fi; "
        f"if test -f {LAST_OK}; then echo 마지막으로 올린 때 $(date -d @$(cat {LAST_OK}) '+%F %T'); "
        "else echo 아직 올린 적 없음; fi",
        check=False,
    ).stdout.split("\n")
    lines = [line.strip() for line in out if line.strip()]
    print("기록 올리기: " + " | ".join(lines))
    # 인증서의 끝 (이름은 찍지 않는다)
    cert = remote.run(
        f"if test -r {TLS_FILE}; then openssl x509 -noout -enddate -in {TLS_FILE}; "
        "else echo 없음; fi; "
        "systemctl show horilab-tls.service -p Result -p ExecMainExitTimestamp --value || true",
        check=False,
    ).stdout.split("\n")
    print("인증서: " + " | ".join(line.strip() for line in cert if line.strip()))
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="uv run tools/deploy.py",
        description="컨트롤러 파이의 처음 설정과 배포 (0026의 4, 5).",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    for name, text, takes_yes in (
        ("setup", "처음 설정: 지금 상태를 보고, --yes면 빠진 것을 넣는다", True),
        ("login", "업로드 사용자의 NAS 연결 (파이마다 한 번)", False),
        ("camera", "카메라 파이의 처음 설정 (카메라 서비스, 인증서, 끄기)", True),
        ("camera-deploy", "카메라 파이 서비스를 새 판으로 올린다", True),
        ("camera-mode", "카메라 파이의 D405 모드를 그날만 바꾼다 (1280x720@5, default)", True),
        ("deploy", "컨트롤러를 빌드해 새 판으로 올린다", True),
        ("rollback", "바로 앞 판으로 되돌린다", True),
        ("status", "지금 판, 남은 판, 컨트롤러 서비스, 자가 점검, 기록 올리기", False),
        ("stop", "컨트롤러 서비스를 멈춘다 (팔이 꺼짐일 때만)", False),
        ("start", "컨트롤러 서비스를 띄운다", False),
    ):
        command = commands.add_parser(name, help=text)
        if name in ("camera", "camera-deploy", "camera-mode"):
            command.add_argument("host", metavar="카메라 파이", help="ssh에 주는 이름 (예: hori2)")
        if name == "camera":
            command.add_argument(
                "--controller", required=True, metavar="파이", help="컨트롤러 파이 (예: hori1)"
            )
        elif name == "camera-mode":
            command.add_argument(
                "mode", metavar="모드", help="<폭>x<높이>@<초당 장> (예: 1280x720@5) 또는 default"
            )
        elif name != "camera-deploy":
            command.add_argument("host", metavar="파이", help="ssh에 주는 이름 (예: hori1)")
        if name == "login":
            command.add_argument(
                "--nas-host",
                metavar="주소",
                help="파이에서 닿는 NAS 주소 (없으면 이 PC의 NAS 설정에 있는 주소)",
            )
        if takes_yes:
            command.add_argument("--yes", action="store_true", help="보여 준 대로 바꾼다")
    args = parser.parse_args(argv)
    remote = Remote(args.host)
    if args.command == "setup":
        return setup(remote, args.yes)
    if args.command == "login":
        return login(remote, args.nas_host)
    if args.command == "camera":
        return camera(remote, Remote(args.controller), args.yes)
    if args.command == "camera-deploy":
        return camera_deploy(remote, args.yes)
    if args.command == "camera-mode":
        return camera_mode(remote, args.mode, args.yes)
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
