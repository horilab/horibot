"""git에서 뺀 데이터 폴더를 NAS에 레포와 같은 경로로 올리고 받는다.

결정과 이유는 docs/decisions/0022-records-and-sync.md, NAS에 붙는 법은 0026의 5, 6에 있다.

    uv run tools/sync.py login [--host <NAS 주소>]       PC마다 처음 한 번: SSH 키를 만들고 NAS 연결을 설정한다
    uv run tools/sync.py push [경로 ...]                 새로 생기거나 바뀐 파일을 올린다
    uv run tools/sync.py pull [경로 ...] [--max-age 3d]  받는다

- 옮기는 것은 SYNC_DIRS의 폴더뿐이다. 경로를 주면 그 아래만 옮긴다.
- 어느 쪽에서도 지우지 않는다. 받는 쪽 파일이 더 새것이면 덮어쓰지 않는다.
- --dry-run을 주면 옮기지 않고 옮길 파일만 보여 준다.
- rclone 실행 파일, 연결 설정, SSH 키, 캐시는 tools/local/(git 제외)에 둔다. PC에 설치하지 않는다.
- NAS에는 SFTP로 붙는다. 기기마다 자기 SSH 키를 쓰고 비밀번호는 쓰지 않는다. 공개 키는 NAS 관리자가 그
  사용자의 홈에 넣는다 (docs/setup.md의 NAS). NAS 주소와 호스트 키는 레포에 적지 않고 이 PC의 설정에만 둔다.
  호스트 키는 처음 붙을 때(집 랜이나 Tailscale로) 설정에 박고, 그 뒤로는 다른 키를 내는 서버를 거절한다.
"""

import argparse
import base64
import hashlib
import io
import json
import platform
import shutil
import socket
import subprocess
import sys
import urllib.request
import zipfile
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOCAL = ROOT / "tools" / "local"
CONFIG = LOCAL / "rclone.conf"  # NAS 주소와 호스트 키가 들어 있다. git에 넣지 않는다
KEY = LOCAL / "nas_ed25519"  # 이 PC가 NAS에 붙는 SSH 키 (공개 키는 .pub). git에 넣지 않는다
CACHE = LOCAL / "cache"

# 동기화할 데이터 폴더 (레포 기준 경로). 표준 경로를 정할 때마다 여기와 .gitignore에 같이 넣는다.
# 목록이 맞는지는 tests/test_sync.py가 확인한다.
SYNC_DIRS: tuple[str, ...] = ("records", "videos")

REMOTE = "nas"  # rclone 설정 안의 이름 (윈도우 드라이브 글자와 겹치지 않게 두 글자 넘게)
REMOTE_ROOT = (
    f"{REMOTE}:horilab/horibot"  # NAS의 공유 폴더 horilab에서 레포 루트에 해당하는 폴더 (0040)
)
PC_USER = "horilab-pc"  # PC가 붙는 NAS 사용자 (올리고 받는다)
PI_USER = "horilab-pi"  # 파이가 붙는 NAS 사용자 (기록 폴더에 쓰기만 하고 지우지 못한다)
# 호스트 키는 ed25519 하나로 받아 박는다 (NAS는 여럿을 내고, 고르지 않으면 rclone이 ecdsa를 박는다)
HOST_KEY_ALGORITHM = "ssh-ed25519"

RCLONE_VERSION = "v1.76.0"
# https://downloads.rclone.org/<버전>/SHA256SUMS 의 값. 버전을 올리면 같이 바꾼다.
RCLONE_SHA256 = {
    "windows-amd64": "8b4fd2737ade4e70c057ef4a49deb7cffe94b0fb9d7587c189d149823f21a1dc",
    "linux-arm64": "ee169016675e23a69d77240565133ff7dbc9b33d16fa8f7053d4af39f1eaeb78",  # 컨트롤러 파이
}

# rclone 종료 코드 3, 4: 폴더나 파일이 없다
NOT_FOUND_CODES = (3, 4)

# 컨트롤러 파이의 기록 올리기 (0026의 5). 파이의 업로드 유닛은 이 인자로 만든다 (tools/deploy.py)
PI_RECORDS = "/var/lib/horilab/records"  # 파이의 기록 폴더 (레포의 records/와 같은 상대 경로)
PI_PLATFORM = "linux-arm64"
PI_UPLOAD_MIN_AGE = "2m"  # 2분 넘게 안 바뀐 파일만: 쓰는 중인 세션은 다음 번에 올린다
PI_UPLOAD_BWLIMIT = "2M"  # 초당 바이트 상한. 집 업로드 대역을 다 쓰지 않게 둔 어림 값이다
PI_KEEP = "30d"  # 파이에 남겨 두는 기간. 이보다 오래된 파일은 NAS에 같은 파일이 있게 한 뒤 파이에서 지운다
# 파이의 NAS 사용자는 지우는 권한이 없다. rclone은 보통 임시 이름으로 올린 뒤 이름을 바꾸는데, 이름 바꾸기와
# 덮어쓰기는 NAS의 ACL에서 지우기 권한이 든다. 그래서 파이는 받는 파일에 바로 쓴다 (--inplace)
PI_INPLACE = "--inplace"


@dataclass(frozen=True)
class Rclone:
    """레포 안의 rclone. PC의 rclone 설정(%APPDATA%)은 쓰지 않는다."""

    exe: Path
    config: Path
    cache: Path

    def command(self, *args: str) -> list[str]:
        return [str(self.exe), *args, "--config", str(self.config), "--cache-dir", str(self.cache)]

    def run(self, *args: str) -> None:
        """출력을 그대로 보여 주며 돌리고, 실패하면 멈춘다."""
        code = subprocess.run(self.command(*args), check=False).returncode
        if code != 0:
            raise SystemExit(f"rclone이 실패했다 (종료 코드 {code})")

    def output(self, *args: str) -> subprocess.CompletedProcess[str]:
        """출력을 화면에 보이지 않고 받아 온다."""
        return subprocess.run(
            self.command(*args), check=False, capture_output=True, text=True, encoding="utf-8"
        )


def rclone_path(platform_name_: str | None = None) -> Path:
    """레포 안의 rclone 실행 파일. 플랫폼(예: linux-arm64)을 주면 그 플랫폼 것이다 (파이에 올릴 때)."""
    if platform_name_ is None or platform_name_ == platform_name():
        name = "rclone.exe" if sys.platform == "win32" else "rclone"
        return LOCAL / f"rclone-{RCLONE_VERSION}" / name
    name = "rclone.exe" if platform_name_.startswith("windows") else "rclone"
    return LOCAL / f"rclone-{RCLONE_VERSION}-{platform_name_}" / name


def platform_name() -> str:
    """rclone 배포 파일 이름의 플랫폼 부분 (예: windows-amd64)."""
    system = {"win32": "windows", "linux": "linux", "darwin": "osx"}.get(sys.platform, sys.platform)
    machine = platform.machine().lower()
    arch = {"x86_64": "amd64", "aarch64": "arm64"}.get(machine, machine)
    return f"{system}-{arch}"


def ensure_rclone(platform_name_: str | None = None) -> Path:
    """rclone이 없으면 공식 배포 파일을 받아 해시를 확인하고 실행 파일만 꺼낸다.

    플랫폼을 주면 그 플랫폼 것을 받는다 (파이에 올릴 linux-arm64)."""
    path = rclone_path(platform_name_)
    if path.exists():
        return path
    name = platform_name_ or platform_name()
    expected = RCLONE_SHA256.get(name)
    if expected is None:
        raise SystemExit(f"{name}용 rclone 해시가 없다. tools/sync.py의 RCLONE_SHA256에 더한다")
    stem = f"rclone-{RCLONE_VERSION}-{name}"
    url = f"https://downloads.rclone.org/{RCLONE_VERSION}/{stem}.zip"
    print(f"rclone을 받는다: {url}")
    # 배포 서버가 Python 기본 User-Agent(Python-urllib)를 403으로 막는다.
    request = urllib.request.Request(url, headers={"User-Agent": "rclone-download"})
    try:
        with urllib.request.urlopen(request, timeout=120) as response:
            data: bytes = response.read()
    except OSError as error:
        raise SystemExit(f"rclone을 받지 못했다: {error}") from None
    actual = hashlib.sha256(data).hexdigest()
    if actual != expected:
        raise SystemExit(f"받은 rclone의 해시가 다르다: {actual}")
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        binary = archive.read(f"{stem}/{path.name}")
    path.parent.mkdir(parents=True, exist_ok=True)
    partial = path.with_name(path.name + ".part")
    partial.write_bytes(binary)
    partial.chmod(0o755)
    partial.replace(path)
    return path


def to_repo_path(raw: str, root: Path) -> str:
    """명령줄의 경로를 레포 기준 '/' 경로로 바꾼다. 레포 밖이나 '..'은 받지 않는다."""
    path = Path(raw)
    if path.is_absolute():
        try:
            path = path.resolve().relative_to(root.resolve())
        except ValueError:
            raise SystemExit(f"레포 밖의 경로다: {raw}") from None
    elif path.anchor:
        raise SystemExit(f"레포 기준 경로로 준다: {raw}")
    parts = [part for part in path.parts if part != "."]
    if not parts or ".." in parts:
        raise SystemExit(f"쓸 수 없는 경로다: {raw}")
    return "/".join(parts)


def select(
    paths: Sequence[str], sync_dirs: Sequence[str], root: Path
) -> dict[str, tuple[str, ...]]:
    """옮길 것을 동기화 목록의 폴더별로 묶는다.

    값은 그 폴더 안에서 고른 경로이고, 빈 튜플이면 폴더 전체다. 경로를 주지 않으면 목록 전체다.
    """
    if not paths:
        return dict.fromkeys(sync_dirs, ())
    whole: set[str] = set()
    parts: dict[str, set[str]] = {}
    for raw in paths:
        rel = to_repo_path(raw, root)
        base = next((d for d in sync_dirs if rel == d or rel.startswith(d + "/")), None)
        if base is None:
            listed = ", ".join(sync_dirs) or "비어 있음"
            raise SystemExit(f"동기화 목록 밖의 경로다: {raw} (목록: {listed})")
        sub = rel[len(base) + 1 :]
        if sub:
            parts.setdefault(base, set()).add(sub)
        else:
            whole.add(base)
    return {
        d: () if d in whole else tuple(sorted(parts[d]))
        for d in sync_dirs
        if d in whole or d in parts
    }


def _escape_glob(path: str) -> str:
    """rclone 필터에서 글롭 문자를 글자 그대로 읽게 한다."""
    return "".join("\\" + ch if ch in "\\*?[]{}" else ch for ch in path)


def copy_args(
    source: str,
    dest: str,
    subpaths: Sequence[str],
    *,
    max_age: str | None = None,
    dry_run: bool = False,
) -> list[str]:
    """rclone copy 인자. copy는 지우지 않고, --update는 받는 쪽 파일이 더 새것이면 건너뛴다."""
    args = ["copy", source, dest, "--update", "--verbose"]
    for sub in subpaths:
        pattern = "/" + _escape_glob(sub)
        # 고른 경로가 파일이어도 폴더여도 맞게 둘 다 넣는다.
        args += ["--include", pattern, "--include", pattern + "/**"]
    if max_age is not None:
        args += ["--max-age", max_age]
    if dry_run:
        args.append("--dry-run")
    return args


def pi_upload_args(remote_root: str = REMOTE_ROOT) -> list[str]:
    """컨트롤러 파이의 업로드 타이머가 쓰는 rclone 인자 (0026의 5). PC의 push와 같은 copy 인자(지우지 않고,
    NAS 쪽이 더 새것이면 건너뛴다)에, 2분 넘게 안 바뀐 파일만 올리고 속도 상한을 둔다."""
    args = copy_args(PI_RECORDS, f"{remote_root}/records", ())
    return [*args, "--min-age", PI_UPLOAD_MIN_AGE, "--bwlimit", PI_UPLOAD_BWLIMIT, PI_INPLACE]


def pi_upload_now_args(remote_root: str = REMOTE_ROOT) -> list[str]:
    """끄기 때 남은 기록을 올리는 rclone 인자 (0047의 2): 타이머와 같되, 컨트롤러가 기록을 닫은 뒤라 막 닫은 파일도
    올린다 (2분 넘게 안 바뀐 파일만 고르지 않는다)."""
    args = copy_args(PI_RECORDS, f"{remote_root}/records", ())
    return [*args, "--bwlimit", PI_UPLOAD_BWLIMIT, PI_INPLACE]


def pi_cleanup_args(remote_root: str = REMOTE_ROOT, source: str = PI_RECORDS) -> list[str]:
    """파이의 오래된 기록 지우기 (0026의 5): PI_KEEP보다 오래된 파일만 NAS로 옮긴다. rclone move는 NAS에 같은
    파일(크기와 바뀐 때)이 있으면 올리지 않고, 없거나 다르면 올린 뒤에만 파이의 파일을 지운다. 그래서 NAS에 같은
    파일이 없는 기록은 지우지 않는다. 비는 폴더는 지우지 않는다: 컨트롤러가 막 만든 세션 폴더를 지울 수 있어서,
    업로드 유닛이 오래 빈 폴더만 따로 지운다."""
    return [
        "move",
        source,
        f"{remote_root}/records",
        "--min-age",
        PI_KEEP,
        "--verbose",
        "--bwlimit",
        PI_UPLOAD_BWLIMIT,
        PI_INPLACE,
    ]


def sftp_options(
    host: str, user: str, key_file: str, host_keys: str | None = None
) -> dict[str, str]:
    """NAS에 붙는 rclone SFTP 설정 (PC와 파이가 같이 쓴다). 비밀번호 없이 키로만 붙고, NAS 사용자는 셸이 없다
    (SFTP만). host_keys가 없으면 처음 붙을 때 박는다 (login)."""
    options = {
        "type": "sftp",
        "host": host,
        "user": user,
        "key_file": key_file,
        "shell_type": "none",
        "host_key_algorithms": HOST_KEY_ALGORITHM,
    }
    if host_keys:
        options["host_keys"] = host_keys
    return options


def config_section(name: str, options: Mapping[str, str]) -> str:
    """rclone 설정 파일의 한 칸 (파이에 쓸 때)."""
    return f"[{name}]\n" + "".join(f"{key} = {value}\n" for key, value in options.items())


def host_key_fingerprint(host_keys: str) -> str:
    """박은 호스트 키("ssh-ed25519 <base64>")의 SHA256 지문 (ssh-keygen -l과 같은 꼴)."""
    algorithm, _, blob = host_keys.split(",")[0].strip().partition(" ")
    digest = hashlib.sha256(base64.b64decode(blob.strip())).digest()
    return f"{algorithm} SHA256:" + base64.b64encode(digest).decode().rstrip("=")


def exists(rclone: Rclone, path: str) -> bool:
    result = rclone.output("lsjson", "--stat", path)
    if result.returncode == 0:
        return True
    if result.returncode in NOT_FOUND_CODES:
        return False
    raise SystemExit(f"rclone이 실패했다: {result.stderr.strip()}")


def push(
    rclone: Rclone,
    selection: Mapping[str, Sequence[str]],
    *,
    root: Path = ROOT,
    remote_root: str = REMOTE_ROOT,
    dry_run: bool = False,
) -> None:
    for base, subpaths in selection.items():
        local = root / base
        if not local.is_dir():
            print(f"{base}: 이 PC에 없어서 건너뛴다")
            continue
        print(f"{base} → NAS")
        rclone.run(*copy_args(str(local), f"{remote_root}/{base}", subpaths, dry_run=dry_run))


def pull(
    rclone: Rclone,
    selection: Mapping[str, Sequence[str]],
    *,
    root: Path = ROOT,
    remote_root: str = REMOTE_ROOT,
    max_age: str | None = None,
    dry_run: bool = False,
) -> None:
    for base, subpaths in selection.items():
        remote = f"{remote_root}/{base}"
        if not exists(rclone, remote):
            print(f"{base}: NAS에 없어서 건너뛴다")
            continue
        print(f"NAS → {base}")
        args = copy_args(remote, str(root / base), subpaths, max_age=max_age, dry_run=dry_run)
        rclone.run(*args)


def remote_settings(rclone: Rclone) -> dict[str, str] | None:
    """이 PC의 NAS 연결 설정. 아직 설정하지 않았으면 None."""
    if not rclone.config.exists():
        return None
    result = rclone.output("config", "dump")
    if result.returncode != 0:
        raise SystemExit(f"rclone 설정을 읽지 못했다: {result.stderr.strip()}")
    return json.loads(result.stdout).get(REMOTE)


def ensure_key(path: Path, comment: str) -> str:
    """SSH 키가 없으면 만들고(ed25519, 암호 없음), 공개 키 줄을 돌려준다."""
    if not path.exists():
        keygen = shutil.which("ssh-keygen")
        if keygen is None:
            raise SystemExit("ssh-keygen이 없다 (윈도우의 OpenSSH 클라이언트나 Git Bash)")
        path.parent.mkdir(parents=True, exist_ok=True)
        command = [keygen, "-q", "-t", "ed25519", "-N", "", "-C", comment, "-f", str(path)]
        if subprocess.run(command, check=False).returncode != 0:
            raise SystemExit(f"SSH 키를 만들지 못했다: {path}")
        print(f"SSH 키를 만들었다: {path}")
    return path.with_name(path.name + ".pub").read_text(encoding="utf-8").strip()


def login(rclone: Rclone, host: str | None, key: Path = KEY) -> int:
    """이 PC의 NAS 연결을 설정한다: SSH 키를 만들고(없을 때), 키로 붙는 설정을 쓰고, 처음 붙을 때 호스트 키를
    박는다. 주소를 바꾸지 않았으면 박아 둔 호스트 키를 그대로 쓴다. 공개 키가 NAS에 없으면 넣는 법을 알린다."""
    settings = remote_settings(rclone) or {}
    host = host or settings.get("host")
    if not host:
        raise SystemExit(
            "NAS 주소를 준다: login --host <주소> (집은 집 랜 주소, 밖은 Tailscale 이름)"
        )
    public = ensure_key(key, f"horibot-{socket.gethostname()}")
    pinned = settings.get("host_keys") if settings.get("host") == host else None
    rclone.config.parent.mkdir(parents=True, exist_ok=True)
    if settings:
        rclone.run("config", "delete", REMOTE)
    options = sftp_options(host, PC_USER, key.as_posix(), pinned)
    created = rclone.output(
        "config",
        "create",
        REMOTE,
        options.pop("type"),
        *(f"{k}={v}" for k, v in options.items()),
        "--non-interactive",
    )
    if created.returncode != 0:
        raise SystemExit(f"rclone 설정을 쓰지 못했다: {created.stderr.strip()}")
    # 처음 붙을 때 서버의 호스트 키를 설정에 박는다 (집 랜이나 Tailscale로 붙으므로 믿는다)
    probe = rclone.output(
        "lsjson", "--stat", REMOTE_ROOT, *([] if pinned else ["--sftp-pin-host-key"])
    )
    host_keys = (remote_settings(rclone) or {}).get("host_keys")
    if probe.returncode == 0 and host_keys:
        print(f"NAS에 닿았다 ({REMOTE_ROOT}). 박아 둔 호스트 키: {host_key_fingerprint(host_keys)}")
        return 0
    print(f"NAS에 닿지 못했다: {probe.stderr.strip()}")
    print(
        f"공개 키가 NAS에 없으면, NAS 관리자가 아래 줄을 {PC_USER}의 홈 .ssh/authorized_keys에 넣은 뒤 "
        "login을 다시 돌린다 (docs/setup.md의 NAS):"
    )
    print(f"restrict {public}")
    return 1


def main(argv: Sequence[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        prog="uv run tools/sync.py",
        description="git에서 뺀 데이터 폴더를 NAS에 레포와 같은 경로로 올리고 받는다 (0022).",
    )
    commands = parser.add_subparsers(dest="command", required=True)
    login_parser = commands.add_parser(
        "login", help="PC마다 처음 한 번: SSH 키를 만들고 NAS 연결을 설정한다"
    )
    login_parser.add_argument(
        "--host",
        metavar="주소",
        help="NAS 주소 (집은 집 랜 주소, 밖은 Tailscale 이름). 없으면 설정에 있는 주소",
    )
    for name, text in (("push", "새로 생기거나 바뀐 파일을 올린다"), ("pull", "받는다")):
        command = commands.add_parser(name, help=text)
        command.add_argument(
            "paths", nargs="*", metavar="경로", help="이 경로 아래만 옮긴다. 없으면 목록 전체"
        )
        command.add_argument(
            "--dry-run", action="store_true", help="옮기지 않고 옮길 파일만 보여 준다"
        )
        if name == "pull":
            command.add_argument(
                "--max-age",
                metavar="기간",
                help="이 기간 안에 바뀐 파일만 받는다 (예: 3d, 12h, 2026-11-01)",
            )
    args = parser.parse_args(argv)
    # 출력을 파일로 받을 때도 이 스크립트의 안내가 rclone 출력보다 먼저 보이게 한다.
    if isinstance(sys.stdout, io.TextIOWrapper):
        sys.stdout.reconfigure(line_buffering=True)

    rclone = Rclone(ensure_rclone(), CONFIG, CACHE)
    if args.command == "login":
        raise SystemExit(login(rclone, args.host))
    if remote_settings(rclone) is None:
        raise SystemExit(
            "이 PC는 아직 NAS 연결을 설정하지 않았다: uv run tools/sync.py login --host <주소>"
        )
    if not SYNC_DIRS:
        print("동기화 목록(tools/sync.py의 SYNC_DIRS)이 비어 있다. 표준 경로를 정하면 넣는다.")
        return
    selection = select(args.paths, SYNC_DIRS, ROOT)
    if args.command == "push":
        push(rclone, selection, dry_run=args.dry_run)
    else:
        pull(rclone, selection, max_age=args.max_age, dry_run=args.dry_run)


if __name__ == "__main__":
    main()
