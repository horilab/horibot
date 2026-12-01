"""tools/deploy.py와 pi/controller/, pi/camera/setup.sh 검사 (docs/decisions/0026-pi-runtime-deploy-records.md의 2,
4, 5, 7, 0047의 8).

파이에 닿는 일(ssh, scp)은 실물이 있는 PC에서 hori1에 올려 본다. 여기서는 판 이름과 지울 판 고르기, 업로드
유닛(올리기, 올린 때, 오래된 기록 지우기), 파이의 NAS 설정, 처음 설정 스크립트와 컨트롤러 자가 점검이 같은 값을
쓰는지, 컨트롤러 유닛과 sudo 규칙이 컨트롤러가 부르는 것과 같은지, 서비스가 꺼짐일 때만 판을 바꾸는지를 본다.
"""

import datetime as dt
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from tools import deploy, sync

ROOT = Path(__file__).resolve().parents[1]
PI = ROOT / "pi" / "controller"
SETUP = PI / "setup.sh"
CAMERA_SETUP = ROOT / "pi" / "camera" / "setup.sh"
SYSTEM_RS = ROOT / "crates" / "controller" / "src" / "system.rs"
SERVICE_RS = ROOT / "crates" / "controller" / "src" / "service.rs"


def test_release_names_sort_by_time_and_mark_uncommitted_changes() -> None:
    now = dt.datetime(2026, 11, 26, 21, 5, 9)
    name = deploy.release_name(now, "e500b0c35dbcf4b15322638148aeb404ed77066b", False)
    assert name == "20261126-210509-e500b0c"
    assert deploy.RELEASE_NAME.match(name)
    dirty = deploy.release_name(now, "e500b0c35dbcf4b", True)
    assert dirty.endswith("-dirty") and deploy.RELEASE_NAME.match(dirty)


def test_pruning_keeps_recent_releases_and_the_current_one() -> None:
    names = [f"202611{day:02d}-120000-abcdef0" for day in range(20, 28)]
    current = names[0]  # 되돌려 둔 옛 판
    old = deploy.releases_to_prune([*names, "손으로 둔 폴더"], current, keep=3)
    assert old == names[1:5]  # 최근 셋(25, 26, 27일)과 지금 판(20일)을 남긴다
    assert deploy.releases_to_prune(names[:2], names[1], keep=5) == []


def test_rollback_goes_to_the_release_just_before_the_current_one() -> None:
    names = ["20261125-100000-aaaaaaa", "20261126-100000-bbbbbbb", "20261127-100000-ccccccc"]
    assert deploy.previous_release(names, names[2]) == names[1]
    assert deploy.previous_release(names, names[0]) is None
    assert deploy.previous_release(names, None) == names[2]
    assert deploy.previous_release([], None) is None


def _exec_lines(unit: str, key: str = "ExecStart") -> list[str]:
    return [line.split("=", 1)[1] for line in unit.splitlines() if line.startswith(key + "=")]


def test_upload_unit_takes_its_rclone_flags_from_the_sync_tool() -> None:
    template = (PI / "horilab-upload.service.in").read_text(encoding="utf-8")
    unit = deploy.upload_unit(template, sync.pi_upload_args(), sync.pi_cleanup_args())
    copy, stamp, cleanup, empty = _exec_lines(unit)
    assert "@RCLONE_ARGS@" not in unit and "@RCLONE_CLEANUP_ARGS@" not in unit
    assert f"copy {sync.PI_RECORDS} {sync.REMOTE_ROOT}/records --update" in copy
    assert f"--min-age {sync.PI_UPLOAD_MIN_AGE}" in copy
    assert f"--bwlimit {sync.PI_UPLOAD_BWLIMIT}" in copy
    assert f"--config {deploy.UPLOAD_CONFIG}" in copy
    # 올리기가 끝나면 시작한 때를 컨트롤러가 읽는 자리에 둔다. 올리기가 실패하면 그 뒤 줄은 돌지 않는다
    (pre,) = _exec_lines(unit, "ExecStartPre")
    started = re.search(r"> (\S+)'$", pre)
    assert started and "date +%%s" in pre
    assert stamp == f"/bin/mv {started.group(1)} {deploy.LAST_OK}"
    # 오래된 기록 지우기는 올리기 뒤에, 비는 폴더는 10분 넘게 빈 것만 지운다
    assert f"move {sync.PI_RECORDS} {sync.REMOTE_ROOT}/records --min-age {sync.PI_KEEP}" in cleanup
    assert f"--config {deploy.UPLOAD_CONFIG}" in cleanup
    assert empty.startswith(f"/usr/bin/find {sync.PI_RECORDS} -mindepth 1 -type d -empty -mmin +")
    # 업로드 사용자는 서보 장치와 판 폴더를 쓰지 못한다 (setup.sh가 그룹을 뺀다). 기록 폴더와 올린 때만 쓴다
    values = _values(unit)
    assert values["User"] == "horilab-upload"
    assert values["ReadWritePaths"].split() == [
        deploy.UPLOAD_HOME,
        deploy.LAST_OK.rsplit("/", 1)[0],
        deploy.RECORDS,
    ]
    with pytest.raises(SystemExit):
        deploy.upload_unit("[Service]\n", ["copy"])
    with pytest.raises(SystemExit):  # 지우기 자리가 있는데 인자가 없다
        deploy.upload_unit(template, sync.pi_upload_args())


def test_pi_config_names_the_same_remote_as_the_sync_tool() -> None:
    text = deploy.pi_config("nas.example", "ssh-ed25519 AAAA")
    assert text.startswith(f"[{sync.REMOTE}]\ntype = sftp\n")
    assert f"user = {sync.PI_USER}\n" in text
    assert f"key_file = {deploy.UPLOAD_KEY}\n" in text
    assert "host_keys = ssh-ed25519 AAAA\n" in text
    assert deploy.UPLOAD_KEY.startswith(deploy.UPLOAD_HOME + "/")  # 업로드 사용자만 읽는다


def _rust_const(name: str, source: Path = SYSTEM_RS) -> str:
    match = re.search(rf"pub const {name}: [^=]+= (.+?);", source.read_text(encoding="utf-8"), re.S)
    assert match, name
    return match.group(1)


def _rust_str(name: str) -> str:
    return _rust_const(name).strip().strip('"')


def _values(unit: str) -> dict[str, str]:
    """유닛 글의 이름=값 (같은 이름이 여럿이면 마지막)."""
    values: dict[str, str] = {}
    for line in unit.splitlines():
        if "=" in line and not line.startswith("#"):
            key, value = line.split("=", 1)
            values[key] = value
    return values


def _unit(name: str) -> dict[str, str]:
    return _values((PI / name).read_text(encoding="utf-8"))


def _seconds(text: str) -> float:
    """systemd 시간 값 (초, 분)."""
    match = re.fullmatch(r"(\d+)\s*(min|s)?", text.strip())
    assert match, text
    return float(match.group(1)) * (60 if match.group(2) == "min" else 1)


def test_upload_at_shutdown_takes_just_closed_files_for_two_minutes_at_most() -> None:
    template = (PI / "horilab-upload-now.service.in").read_text(encoding="utf-8")
    unit = deploy.upload_unit(template, sync.pi_upload_now_args())
    copy, stamp = _exec_lines(unit)
    assert f"copy {sync.PI_RECORDS} {sync.REMOTE_ROOT}/records --update" in copy
    # 컨트롤러가 기록을 닫은 뒤라 막 닫은 파일도 올린다. 속도 상한은 타이머와 같다. 지우지는 않는다
    assert "--min-age" not in copy
    assert f"--bwlimit {sync.PI_UPLOAD_BWLIMIT}" in copy
    assert stamp.endswith(f" {deploy.LAST_OK}")
    values = _values(unit)
    assert values["User"] == "horilab-upload"
    assert sync.PI_RECORDS not in values["ReadWritePaths"]
    # 타이머의 업로드와 같이 돌지 않는다 (두 업로드가 같은 파일에 같이 쓰지 않게)
    assert values["Conflicts"] == "horilab-upload.service"
    # 컨트롤러가 기다리는 상한(2분)과 같다
    limit = re.search(r"from_secs\((\d+)\)", _rust_const("UPLOAD_LIMIT", SERVICE_RS))
    assert limit
    assert _seconds(values["TimeoutStartSec"]) == float(limit.group(1))
    assert _rust_str("UPLOAD_NOW_UNIT") == "horilab-upload-now.service"


def test_the_controller_unit_runs_the_service_of_the_current_release() -> None:
    unit = _unit("horilab-controller.service")
    assert _rust_str("SERVICE_UNIT") == deploy.SERVICE == "horilab-controller.service"
    assert unit["Type"] == "notify"  # 떴다와 살아 있다는 신호를 받는다
    assert float(unit["WatchdogSec"]) > 0
    assert unit["Restart"] == "on-failure"
    assert unit["User"] == "horilab-controller" and unit["Group"] == "horilab"
    command = unit["ExecStart"].split()
    assert command[0] == f"{deploy.CURRENT}/{deploy.BINARY}"
    assert unit["WorkingDirectory"] == deploy.CURRENT
    # 서보 어댑터는 찾는다(--port 없음), API는 집 랜에 IPv6와 IPv4로 열고 443에서 HTTPS로도 연다 (인증서는
    # 타이머가 받아 오는 자리), 끄기를 마치면 파이를 끈다. 기록 올리기가 끊겼는지는 업로드 유닛의 last-ok로 보고,
    # 끄기의 끝에 카메라 파이를 끄기만 되는 열쇠로 끈다 (열쇠와 known_hosts는 setup과 camera 명령이 넣는 자리)
    assert command[1:] == [
        "serve",
        "--listen",
        "[::]:5700",
        "--https",
        "[::]:443",
        "--tls",
        deploy.TLS_FILE,
        "--records",
        deploy.RECORDS,
        "--power-off",
        "--upload-status",
        deploy.LAST_OK,
        "--camera-off",
        f"{deploy.CAMERA_USER}@hori2.local",
        "--camera-off",
        f"{deploy.CAMERA_USER}@hori3.local",
        "--camera-off-key",
        deploy.CAMERA_KEY,
        "--camera-off-known-hosts",
        deploy.CAMERA_KNOWN_HOSTS,
    ]
    # 443을 여는 권한만 따로 준다
    assert unit["AmbientCapabilities"] == "CAP_NET_BIND_SERVICE"
    # 로그인 세션의 한도(limits.d)는 서비스에 걸리지 않는다: 실행 루프의 우선순위와 메모리 잠금
    assert int(unit["LimitRTPRIO"]) >= int(_rust_const("LOOP_PRIORITY"))
    assert unit["LimitMEMLOCK"] == "infinity"
    # 끄기의 기록 올리기(2분)와 카메라 파이 끄기를 마칠 틈이 있다: 컨트롤러가 둘을 STOP_LIMIT 안에서 끝내야
    # systemd가 끝내는 중의 서비스를 죽이지 않는다 (죽이면 다시 떠서 파이가 꺼지지 않는다)
    limit = re.search(r"from_secs\((\d+)\)", _rust_const("UPLOAD_LIMIT", SERVICE_RS))
    stop = re.search(r"from_secs\((\d+)\)", _rust_const("STOP_LIMIT", SERVICE_RS))
    assert limit and stop
    assert float(limit.group(1)) < float(stop.group(1)) < _seconds(unit["TimeoutStopSec"])


def test_the_certificate_comes_from_the_nas_without_holding_up_the_controller() -> None:
    template = (PI / "horilab-tls.service.in").read_text(encoding="utf-8")
    unit = deploy.upload_unit(template, deploy.tls_args())
    (fetch,) = _exec_lines(unit)
    # NAS가 파이의 NAS 사용자 홈에 둔 한 파일(tools/nas/tls-renew.sh)을 컨트롤러가 읽는 자리로 받는다
    folder = deploy.TLS_FILE.rsplit("/", 1)[0]
    assert fetch.startswith(
        f"/usr/local/bin/rclone copyto {sync.REMOTE}:home/tls/home.pem {deploy.TLS_FILE} "
    )
    assert f"--config {deploy.UPLOAD_CONFIG}" in fetch
    nas_script = (ROOT / "tools" / "nas" / "tls-renew.sh").read_text(encoding="utf-8")
    assert "OUT=/var/services/homes/horilab-pi/tls" in nas_script and sync.PI_USER == "horilab-pi"
    assert '"$OUT/home.pem"' in nas_script
    # 기록 올리기와 같은 사용자와 열쇠로, 인증서 폴더에만 쓴다. 받은 파일은 horilab 그룹(컨트롤러)만 읽는다
    values = _values(unit)
    assert values["User"] == "horilab-upload"
    assert values["UMask"] == "0027"
    assert values["ReadWritePaths"].split() == [deploy.UPLOAD_HOME, folder]
    script = SETUP.read_text(encoding="utf-8")
    assert f"TLS_DIR={folder}" in script
    assert 'want_dir "$TLS_DIR" 2750 "$UPLOADER:$GROUP"' in script
    assert "horilab-tls.timer" in script
    # 컨트롤러는 받아 오기를 기다려 뜨지 않는다 (파일이 바뀌면 다시 읽는다): 켤 때와 그 뒤로 몇 시간마다 받는다
    controller = (PI / "horilab-controller.service").read_text(encoding="utf-8")
    assert not re.search(r"^(After|Wants|Requires)=.*horilab-tls", controller, re.M)
    timer = _unit("horilab-tls.timer")
    assert timer["OnBootSec"] and timer["OnUnitActiveSec"]


def test_the_sudo_rule_allows_what_the_controller_calls() -> None:
    script = SETUP.read_text(encoding="utf-8")
    rule = next(line for line in script.splitlines() if "NOPASSWD:" in line)
    allowed = [c.strip() for c in rule.split("NOPASSWD:", 1)[1].split(",")]
    systemctl = _rust_str("SYSTEMCTL")
    assert allowed == [
        f"{systemctl} start horilab-upload.service",
        f"{systemctl} start {_rust_str('UPLOAD_NOW_UNIT')}",
        f"{systemctl} poweroff",
    ]
    # 서비스 사용자와 설치 설정 자리
    assert "CONTROLLER=horilab-controller" in script
    assert "SETTINGS=/var/lib/horilab/settings" in script


def _state(active: str, status: str = "", loaded: str = "loaded") -> deploy.ServiceState:
    return deploy.parse_service(
        f"LoadState={loaded}\nActiveState={active}\nMainPID=812\nStatusText={status}\n"
    )


def test_the_service_is_asked_before_a_release_changes() -> None:
    off = _state("active", "off: 꺼짐, 정상")
    assert (off.loaded, off.active, off.pid, off.phase) == (True, "active", 812, "off")
    assert deploy.blocker(off, []) is None
    # 꺼짐이 아니면(준비, 보호 정지로 버팀) 바꾸지 않는다
    ready = _state("active", "ready: 준비, 정상")
    why = deploy.blocker(ready, [])
    assert why and "꺼짐이 아니다" in why and "ready: 준비" in why
    assert deploy.blocker(_state("active", "off: 꺼짐, 보호 정지"), []) is None
    # 아직 알리지 않았으면 꺼짐인지 모른다
    assert deploy.blocker(_state("active", ""), [])
    # 멈춰 있거나 다시 뜨기를 기다리는 서비스는 서보를 쥐고 움직이지 않는다
    for active in ("inactive", "failed", "activating"):
        assert deploy.blocker(_state(active), []) is None, active
    # 명령으로 돌리는 컨트롤러가 있으면 바꾸지 않는다 (서비스의 프로세스는 뺀다)
    assert deploy.other_controllers("812\n901\n", 812) == ["901"]
    assert deploy.other_controllers("812\n", 812) == []
    assert deploy.blocker(off, ["901"])
    # 처음 설정 전(유닛이 없다)
    none = _state("inactive", loaded="not-found")
    assert not none.loaded and not none.up and deploy.blocker(none, []) is None
    assert "처음 설정 전" in none.describe()


def test_setup_and_the_controller_self_check_agree() -> None:
    script = SETUP.read_text(encoding="utf-8")
    boot = re.search(r'^BOOT_ARGS="(.+)"', script, re.M)
    assert boot
    rust_args = re.findall(r'"([^"]+)"', _rust_const("BOOT_ARGS"))
    assert boot.group(1).split() == rust_args
    # 실행 루프의 우선순위가 한도 안이다
    rtprio = re.search(r"rtprio (\d+)", script)
    assert rtprio and int(rtprio.group(1)) >= int(_rust_const("LOOP_PRIORITY"))
    assert "memlock unlimited" in script
    # 배포 명령과 같은 자리를 쓴다
    for path in (deploy.UPLOAD_HOME, "/opt/horilab/releases", deploy.RECORDS):
        assert path in script, path
    assert deploy.RECORDS == "/var/lib/horilab/records"
    assert f"UPLOAD_STATUS={deploy.LAST_OK.rsplit('/', 1)[0]}" in script
    assert f"KEYS={deploy.KEYS}" in script and "CAMERA_KEY=$KEYS/camera-pi-poweroff" in script
    assert deploy.CAMERA_KEY == f"{deploy.KEYS}/camera-pi-poweroff"


def test_the_camera_pi_lets_the_controller_key_only_power_off() -> None:
    script = CAMERA_SETUP.read_text(encoding="utf-8")
    assert f"POWEROFF={deploy.CAMERA_USER}" in script
    assert "COMMAND='sudo -n /usr/bin/systemctl poweroff'" in script
    assert 'restrict,command="%s"' in script
    assert "NOPASSWD: /usr/bin/systemctl poweroff\n" in script
    line = deploy.camera_line("hori2.local", "ssh-ed25519 AAAA root@hori2")
    assert line == "hori2.local ssh-ed25519 AAAA\n"


def test_each_camera_pi_keeps_its_own_host_key_line_on_the_controller() -> None:
    have = "hori2.local ssh-ed25519 AAAA\nhori3.local ssh-ed25519 OLD\n"
    # 다시 깐 hori3의 새 키로 그 줄만 바꾸고 hori2의 줄은 둔다
    assert deploy.merged_known_hosts(have, "hori3.local ssh-ed25519 NEW\n") == (
        "hori2.local ssh-ed25519 AAAA\nhori3.local ssh-ed25519 NEW\n"
    )
    assert deploy.merged_known_hosts("", "hori3.local ssh-ed25519 NEW\n") == (
        "hori3.local ssh-ed25519 NEW\n"
    )


def test_the_camera_service_runs_the_current_release_with_the_home_certificate() -> None:
    unit = _values(deploy.CAMERA_UNIT.read_text(encoding="utf-8"))
    script = CAMERA_SETUP.read_text(encoding="utf-8")
    assert unit["User"] == "horilab-camera" and unit["Group"] == "horilab"
    assert "CAMERA=horilab-camera" in script and f"CAMERA_DIR={deploy.CAMERA_DIR}" in script
    assert set(unit["SupplementaryGroups"].split()) == {"video", "plugdev"}
    assert unit["WorkingDirectory"] == f"{deploy.CAMERA_CURRENT}/pi/camera"
    command = unit["ExecStart"].split()
    assert command[0] == f"{deploy.CAMERA_CURRENT}/pi/camera/.venv/bin/python"
    assert command[1:] == ["serve.py", "--tls", deploy.TLS_FILE]
    # 443을 여는 권한만 받고, 늘 다시 띄운다
    assert unit["AmbientCapabilities"] == "CAP_NET_BIND_SERVICE"
    assert unit["Restart"] == "always"
    # 홈을 못 읽으므로 Python과 꾸러미는 판 폴더 곁에 받는다 (camera-deploy)
    assert unit["ProtectHome"] == "yes"
    assert "UV_PYTHON_INSTALL_DIR={CAMERA_DIR}/python" in Path(deploy.__file__).read_text(
        encoding="utf-8"
    )


def test_a_camera_release_carries_the_program_and_the_packages_it_uses() -> None:
    files = {f.as_posix() for f in deploy.camera_files()}
    for wanted in (
        "pi/camera/serve.py",
        "pi/camera/pyproject.toml",
        "pi/camera/uv.lock",
        "packages/camera/src/horibot_camera/preview.py",
        "packages/bus/src/horibot_bus/api.py",
    ):
        assert wanted in files, wanted
    assert not any("__pycache__" in f or "/tests/" in f or "/.venv/" in f for f in files)
    # 판의 pyproject가 경로로 쓰는 꾸러미가 판 안의 같은 상대 자리에 있다
    project = (ROOT / "pi" / "camera" / "pyproject.toml").read_text(encoding="utf-8")
    for tree in deploy.CAMERA_TREES[1:]:
        assert f'path = "../../{tree}"' in project, tree


@pytest.mark.skipif(shutil.which("sh") is None, reason="sh가 없다")
@pytest.mark.parametrize("script", [SETUP, CAMERA_SETUP], ids=["controller", "camera"])
def test_setup_script_parses(script: Path) -> None:
    sh = shutil.which("sh")
    assert sh
    assert subprocess.run([sh, "-n", str(script)], check=False).returncode == 0


def test_pi_files_use_lf_line_endings() -> None:
    camera = [p for p in (ROOT / "pi" / "camera").iterdir() if p.is_file()]
    for path in [*(ROOT / "pi" / "controller").iterdir(), *camera]:
        assert b"\r\n" not in path.read_bytes(), path.name
