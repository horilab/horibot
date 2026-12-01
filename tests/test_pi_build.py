"""tools/pi_build.py 검사 (docs/decisions/0026-pi-runtime-deploy-records.md의 3)."""

from tools import pi_build


def test_zig_is_in_repo_environment() -> None:
    # uv sync가 레포 환경에 zig를 깐다. PC에 따로 설치하지 않는다.
    assert pi_build.zig_path().is_file()


def test_musl_static_binary_is_default() -> None:
    command = pi_build.command(["-p", "horibot-bench"])
    assert command[:5] == ["cargo", "zigbuild", "--release", "--target", pi_build.MUSL]
    assert command[7:] == ["-p", "horibot-bench"]


def test_debug_sections_are_compressed_for_the_target() -> None:
    # 줄 정보(Cargo.toml의 [profile.release])는 실행 파일에 눌러 담는다. 대상 이름에는 glibc 판이 붙지 않는다
    command = pi_build.command(["-p", "horibot-controller"])
    assert command[5] == "--config"
    assert command[6] == (
        f'target.{pi_build.MUSL}.rustflags=["-C", "link-arg={pi_build.COMPRESS_DEBUG}"]'
    )
    gnu = pi_build.command(["--gnu", "-p", "horibot-controller"])
    assert gnu[6].startswith("target.aarch64-unknown-linux-gnu.rustflags=")


def test_gnu_flag_selects_glibc_target() -> None:
    command = pi_build.command(["--gnu", "-p", "horibot-bench"])
    assert pi_build.GNU in command
    assert "--gnu" not in command
