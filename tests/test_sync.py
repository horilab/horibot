"""tools/sync.py 검사 (docs/decisions/0022-records-and-sync.md, 0026의 5).

rclone으로 실제로 올리고 받는 테스트는 NAS 대신 임시 폴더를 쓴다.
rclone은 tools/local/에 처음 쓸 때 받으므로, 받기 전에는 건너뛴다.
"""

import base64
import hashlib
import os
import subprocess
import time
from pathlib import Path

import pytest

from tools import sync

ROOT = Path(__file__).resolve().parents[1]
DIRS = ("logs", "records/joint")  # 테스트용 동기화 목록


def _ignored(path: str) -> bool:
    result = subprocess.run(["git", "check-ignore", "-q", path], cwd=ROOT, check=False)
    return result.returncode == 0


def test_login_settings_stay_out_of_git() -> None:
    # 설정 파일에는 NAS 주소와 호스트 키가, 키 파일에는 이 PC의 비밀 열쇠가 들어 있다.
    assert _ignored(sync.CONFIG.relative_to(ROOT).as_posix())
    assert _ignored(sync.KEY.relative_to(ROOT).as_posix())
    assert _ignored(sync.rclone_path().relative_to(ROOT).as_posix())


def test_remote_name_is_not_a_windows_drive_letter() -> None:
    # 한 글자 이름("t:")은 윈도우에서 드라이브(T:)로 읽힌다
    assert len(sync.REMOTE) > 1
    assert sync.REMOTE_ROOT.startswith(sync.REMOTE + ":")


def test_sync_dirs_are_repo_paths_and_git_ignored() -> None:
    assert len(set(sync.SYNC_DIRS)) == len(sync.SYNC_DIRS)
    for d in sync.SYNC_DIRS:
        assert sync.to_repo_path(d, ROOT) == d, f"{d}: 레포 기준 '/' 경로로 쓴다"
        assert not any(d.startswith(o + "/") for o in sync.SYNC_DIRS), f"{d}: 다른 목록 폴더 안이다"
        assert _ignored(f"{d}/probe"), f"{d}: .gitignore에도 넣는다"


def test_select_everything_without_paths(tmp_path: Path) -> None:
    assert sync.select([], DIRS, tmp_path) == {"logs": (), "records/joint": ()}


def test_select_groups_paths_by_listed_dir(tmp_path: Path) -> None:
    got = sync.select(["records/joint/b", "records\\joint\\a", "logs"], DIRS, tmp_path)
    assert got == {"logs": (), "records/joint": ("a", "b")}


def test_select_whole_dir_wins_over_its_paths(tmp_path: Path) -> None:
    assert sync.select(["logs/x", "logs/"], DIRS, tmp_path) == {"logs": ()}


def test_select_accepts_absolute_path_inside_repo(tmp_path: Path) -> None:
    assert sync.select([str(tmp_path / "logs" / "x")], DIRS, tmp_path) == {"logs": ("x",)}


@pytest.mark.parametrize(
    "raw", ["records", "data/measured.toml", "../logs", "logs/../data", "/logs"]
)
def test_select_rejects_paths_outside_list(tmp_path: Path, raw: str) -> None:
    with pytest.raises(SystemExit):
        sync.select([raw], DIRS, tmp_path)


def test_select_rejects_absolute_path_outside_repo(tmp_path: Path) -> None:
    with pytest.raises(SystemExit):
        sync.select([str(tmp_path.parent / "logs")], DIRS, tmp_path)


needs_rclone = pytest.mark.skipif(
    not sync.rclone_path().exists(), reason="rclone을 아직 받지 않았다 (uv run tools/sync.py login)"
)


@pytest.fixture
def rclone(tmp_path: Path) -> sync.Rclone:
    config = tmp_path / "rclone.conf"
    config.write_text("", encoding="utf-8")
    return sync.Rclone(sync.rclone_path(), config, tmp_path / "cache")


def _write(path: Path, text: str, *, days_ago: float = 0) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    if days_ago:
        stamp = time.time() - days_ago * 86400
        os.utime(path, (stamp, stamp))


def _files(root: Path) -> set[str]:
    return {p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file()}


@needs_rclone
def test_push_then_pull_mirrors_listed_dirs_without_deleting(
    rclone: sync.Rclone, tmp_path: Path
) -> None:
    home, office, drive = tmp_path / "home", tmp_path / "office", tmp_path / "drive"
    _write(home / "logs/run1/a.csv", "1")
    _write(home / "records/joint/run1/b.csv", "2")
    _write(home / "build/c.txt", "목록에 없다")
    sync.push(rclone, sync.select([], DIRS, home), root=home, remote_root=drive.as_posix())
    sync.pull(rclone, sync.select([], DIRS, office), root=office, remote_root=drive.as_posix())
    assert _files(office) == {"logs/run1/a.csv", "records/joint/run1/b.csv"}

    (home / "logs/run1/a.csv").unlink()
    sync.push(rclone, sync.select([], DIRS, home), root=home, remote_root=drive.as_posix())
    assert (drive / "logs/run1/a.csv").exists()


@needs_rclone
def test_pull_picks_by_path_and_age(rclone: sync.Rclone, tmp_path: Path) -> None:
    home, office, drive = tmp_path / "home", tmp_path / "office", tmp_path / "drive"
    _write(home / "logs/run[1]/a.csv", "1")  # 글롭 문자도 글자 그대로 고른다
    _write(home / "logs/run2/old.csv", "2", days_ago=10)
    _write(home / "logs/run2/new.csv", "3")
    sync.push(rclone, sync.select([], DIRS, home), root=home, remote_root=drive.as_posix())

    picked = sync.select(["logs/run[1]"], DIRS, office)
    sync.pull(rclone, picked, root=office, remote_root=drive.as_posix())
    assert _files(office) == {"logs/run[1]/a.csv"}

    recent = sync.select(["logs/run2"], DIRS, office)
    sync.pull(rclone, recent, root=office, remote_root=drive.as_posix(), max_age="1d")
    assert _files(office) == {"logs/run[1]/a.csv", "logs/run2/new.csv"}


@needs_rclone
def test_pull_keeps_newer_local_file(rclone: sync.Rclone, tmp_path: Path) -> None:
    home, office, drive = tmp_path / "home", tmp_path / "office", tmp_path / "drive"
    _write(home / "logs/a.csv", "home", days_ago=1)
    sync.push(rclone, sync.select([], DIRS, home), root=home, remote_root=drive.as_posix())
    _write(office / "logs/a.csv", "office")  # 받는 쪽에서 고친 더 새 파일
    sync.pull(rclone, sync.select([], DIRS, office), root=office, remote_root=drive.as_posix())
    assert (office / "logs/a.csv").read_text(encoding="utf-8") == "office"


@needs_rclone
def test_missing_dirs_are_skipped(
    rclone: sync.Rclone, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    drive = (tmp_path / "drive").as_posix()
    selection = sync.select([], DIRS, tmp_path)
    sync.push(rclone, selection, root=tmp_path / "home", remote_root=drive)
    sync.pull(rclone, selection, root=tmp_path / "office", remote_root=drive)
    assert capsys.readouterr().out.count("건너뛴다") == 2 * len(DIRS)


@needs_rclone
def test_old_records_leave_the_pi_only_when_the_nas_has_them(
    rclone: sync.Rclone, tmp_path: Path
) -> None:
    # 파이의 지우기(0026의 5): 30일 지난 파일은 NAS에 같은 것이 있게 한 뒤에만 파이에서 지운다
    pi, nas = tmp_path / "pi", tmp_path / "nas"
    _write(pi / "run/a/old-uploaded.mcap", "1", days_ago=40)
    _write(nas / "records/run/a/old-uploaded.mcap", "1", days_ago=40)
    os.utime(
        nas / "records/run/a/old-uploaded.mcap",
        (0, (pi / "run/a/old-uploaded.mcap").stat().st_mtime),
    )
    _write(pi / "run/b/old-missing.mcap", "2", days_ago=40)  # NAS에 없다 (올리기가 빠뜨렸다)
    _write(pi / "run/c/recent.mcap", "3", days_ago=3)
    rclone.run(*sync.pi_cleanup_args(nas.as_posix(), pi.as_posix()))
    assert _files(pi) == {"run/c/recent.mcap"}
    assert _files(nas) == {"records/run/a/old-uploaded.mcap", "records/run/b/old-missing.mcap"}
    assert (nas / "records/run/b/old-missing.mcap").read_text(encoding="utf-8") == "2"
    # 비는 세션 폴더는 남긴다 (업로드 유닛이 오래 빈 폴더만 따로 지운다)
    assert (pi / "run/a").is_dir()


def test_pi_uploads_write_in_place_because_the_pi_user_cannot_delete() -> None:
    # 파이의 NAS 사용자는 지우는 권한이 없어 임시 이름에서 이름 바꾸기와 덮어쓰기를 하지 못한다
    for args in (sync.pi_upload_args(), sync.pi_upload_now_args(), sync.pi_cleanup_args()):
        assert sync.PI_INPLACE in args
        assert f"{sync.REMOTE_ROOT}/records" in args
    assert sync.pi_cleanup_args()[:2] == ["move", sync.PI_RECORDS]
    assert "--delete-empty-src-dirs" not in sync.pi_cleanup_args()


def test_sftp_options_use_a_key_and_a_pinned_host_key() -> None:
    options = sync.sftp_options("nas.example", sync.PI_USER, "/k/nas_ed25519", "ssh-ed25519 AAAA")
    assert options["type"] == "sftp" and options["user"] == sync.PI_USER
    assert options["key_file"] == "/k/nas_ed25519" and options["shell_type"] == "none"
    assert options["host_keys"] == "ssh-ed25519 AAAA"
    assert options["host_key_algorithms"] == sync.HOST_KEY_ALGORITHM
    assert not any(key in options for key in ("pass", "key_use_agent"))
    # 처음에는 호스트 키 없이 쓰고, 처음 붙을 때 박는다
    assert "host_keys" not in sync.sftp_options("nas.example", sync.PC_USER, "/k")
    text = sync.config_section(sync.REMOTE, options)
    assert text.startswith(f"[{sync.REMOTE}]\ntype = sftp\n") and text.endswith("\n")


def test_host_key_fingerprint_matches_ssh_keygen() -> None:
    blob = base64.b64encode(b"\x00\x00\x00\x0bssh-ed25519" + bytes(range(36))).decode()
    digest = base64.b64encode(hashlib.sha256(base64.b64decode(blob)).digest()).decode().rstrip("=")
    assert sync.host_key_fingerprint(f"ssh-ed25519 {blob}") == f"ssh-ed25519 SHA256:{digest}"


@needs_rclone
def test_remote_settings_reads_the_nas_connection(rclone: sync.Rclone) -> None:
    assert sync.remote_settings(rclone) is None
    options = sync.sftp_options("nas.example", sync.PC_USER, "/k/nas_ed25519", "ssh-ed25519 AAAA")
    rclone.config.write_text(sync.config_section(sync.REMOTE, options), encoding="utf-8")
    settings = sync.remote_settings(rclone)
    assert settings is not None
    assert (settings["host"], settings["host_keys"]) == ("nas.example", "ssh-ed25519 AAAA")
