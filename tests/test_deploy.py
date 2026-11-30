"""tools/deploy.py와 pi/controller/ 검사 (docs/decisions/0026-pi-runtime-deploy-records.md의 2, 4, 5, 0047의 8).

파이에 닿는 일(ssh, scp)은 실물이 있는 PC에서 hori1에 올려 본다. 여기서는 판 이름과 지울 판 고르기, 업로드
유닛, 드라이브 토큰 꺼내기, 처음 설정 스크립트와 컨트롤러 자가 점검이 같은 값을 쓰는지, 컨트롤러 유닛과 sudo
규칙이 컨트롤러가 부르는 것과 같은지, 서비스가 꺼짐일 때만 판을 바꾸는지를 본다.
"""

import base64
import datetime as dt
import json
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from tools import deploy, sync

ROOT = Path(__file__).resolve().parents[1]
PI = ROOT / "pi" / "controller"
SETUP = PI / "setup.sh"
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


def test_upload_unit_takes_its_rclone_flags_from_the_sync_tool() -> None:
    template = (ROOT / "pi" / "controller" / "horilab-upload.service.in").read_text(
        encoding="utf-8"
    )
    unit = deploy.upload_unit(template, sync.pi_upload_args())
    exec_line = next(line for line in unit.splitlines() if line.startswith("ExecStart="))
    assert "@RCLONE_ARGS@" not in unit
    assert f"copy {sync.PI_RECORDS} {sync.REMOTE_ROOT}/records --update" in exec_line
    assert f"--min-age {sync.PI_UPLOAD_MIN_AGE}" in exec_line
    assert f"--bwlimit {sync.PI_UPLOAD_BWLIMIT}" in exec_line
    assert f"--config {deploy.UPLOAD_CONFIG}" in exec_line
    # 업로드 사용자는 서보 장치와 판 폴더를 쓰지 못한다 (setup.sh가 그룹을 뺀다)
    assert "User=horilab-upload" in unit
    assert f"ReadWritePaths={deploy.UPLOAD_HOME}" in unit
    with pytest.raises(SystemExit):
        deploy.upload_unit("[Service]\n", ["copy"])


def _authorize_output(blob: str) -> str:
    return (
        "If your browser doesn't open automatically go to the following link: http://127.0.0.1:53682/auth\n"
        "Log in and authorize rclone for access\nWaiting for code...\nGot code\n"
        f"{deploy.PASTE_START}\n{blob}\n{deploy.PASTE_END}\n"
    )


def test_drive_token_is_read_from_old_and_new_authorize_output() -> None:
    token = {
        "access_token": "a",
        "token_type": "Bearer",
        "refresh_token": "r",
        "expiry": "2026-11-26",
    }
    raw = json.dumps(token)
    assert json.loads(deploy.parse_authorize(_authorize_output(raw))) == token
    wrapped = base64.b64encode(json.dumps({"token": raw}).encode()).decode().rstrip("=")
    assert json.loads(deploy.parse_authorize(_authorize_output(wrapped))) == token
    with pytest.raises(SystemExit):
        deploy.parse_authorize("Waiting for code...\n")
    with pytest.raises(SystemExit):
        deploy.parse_authorize(_authorize_output('{"something": 1}'))


def test_pi_config_names_the_same_remote_as_the_sync_tool() -> None:
    text = deploy.pi_config("id", "secret", '{"access_token":"a"}')
    assert text.startswith(f"[{sync.REMOTE}]\ntype = drive\n")
    assert 'token = {"access_token":"a"}' in text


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
    exec_line = next(line for line in unit.splitlines() if line.startswith("ExecStart="))
    assert f"copy {sync.PI_RECORDS} {sync.REMOTE_ROOT}/records --update" in exec_line
    # 컨트롤러가 기록을 닫은 뒤라 막 닫은 파일도 올린다. 속도 상한은 타이머와 같다
    assert "--min-age" not in exec_line
    assert f"--bwlimit {sync.PI_UPLOAD_BWLIMIT}" in exec_line
    values = _values(unit)
    assert values["User"] == "horilab-upload"
    # 타이머의 업로드와 같이 돌지 않는다 (같은 파일이 드라이브에 둘 생기지 않게)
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
    # 서보 어댑터는 찾는다(--port 없음), API는 집 랜에 IPv6와 IPv4로 연다, 끄기를 마치면 파이를 끈다
    assert command[1:] == [
        "serve",
        "--listen",
        "[::]:5700",
        "--records",
        deploy.RECORDS,
        "--power-off",
    ]
    # 로그인 세션의 한도(limits.d)는 서비스에 걸리지 않는다: 실행 루프의 우선순위와 메모리 잠금
    assert int(unit["LimitRTPRIO"]) >= int(_rust_const("LOOP_PRIORITY"))
    assert unit["LimitMEMLOCK"] == "infinity"
    # 끄기의 기록 올리기(2분)를 마칠 틈이 있다
    limit = re.search(r"from_secs\((\d+)\)", _rust_const("UPLOAD_LIMIT", SERVICE_RS))
    assert limit and _seconds(unit["TimeoutStopSec"]) > float(limit.group(1))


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


@pytest.mark.skipif(shutil.which("sh") is None, reason="sh가 없다")
def test_setup_script_parses() -> None:
    sh = shutil.which("sh")
    assert sh
    assert subprocess.run([sh, "-n", str(SETUP)], check=False).returncode == 0


def test_pi_files_use_lf_line_endings() -> None:
    for path in (ROOT / "pi" / "controller").iterdir():
        assert b"\r\n" not in path.read_bytes(), path.name
