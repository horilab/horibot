"""파이용 실행 파일을 PC에서 교차 빌드한다.

결정과 이유는 docs/decisions/0026-pi-runtime-deploy-records.md의 3에 있다.

    uv run tools/pi_build.py -p horibot-bench --bin smoke         musl 정적 실행 파일 (기본)
    uv run tools/pi_build.py --gnu -p horibot-bench --bin smoke   glibc 2.35판 (비교용)

- cargo-zigbuild와 zig는 uv 개발 의존성으로 레포 환경에 있다. PC에 따로 설치하지 않는다.
- cargo-zigbuild가 레포 환경의 zig를 스스로 찾지 못해서(Windows), 깔린 zig의 자리를 알려 준다.
- 나머지 인자는 cargo에 그대로 넘긴다. 실행 파일은 target/<대상>/release/에 생긴다.
- release 프로필은 소스 줄 정보를 남긴다 (Cargo.toml의 [profile.release]: 죽을 때 역추적에 파일과 줄이 나온다).
  그 디버그 섹션은 링커가 zlib으로 눌러 담는다: horibot-controller가 56 MB에서 20 MB가 된다 (2026-12-01, 줄 정보
  없이는 5.7 MB). 메모리에 올리는 섹션은 그대로이고, 표준 라이브러리가 죽을 때 풀어 읽는다 (x86_64 musl 정적
  실행 파일로 WSL에서 확인했다).
"""

import os
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path

import ziglang

ROOT = Path(__file__).resolve().parents[1]
MUSL = "aarch64-unknown-linux-musl"
GNU = "aarch64-unknown-linux-gnu.2.35"  # Ubuntu 22.04의 glibc. 이보다 새 glibc에서도 돈다
# 디버그 섹션(줄 정보)을 눌러 담는 링커 인자 (zig가 넘기는 lld)
COMPRESS_DEBUG = "-Wl,--compress-debug-sections=zlib"


def zig_path() -> Path:
    folder = Path(ziglang.__file__).parent
    for name in ("zig.exe", "zig"):
        if (folder / name).is_file():
            return folder / name
    raise FileNotFoundError(f"zig가 없다: {folder}. uv sync를 다시 한다")


def command(args: Sequence[str]) -> list[str]:
    rest = list(args)
    target = MUSL
    if "--gnu" in rest:
        rest.remove("--gnu")
        target = GNU
    # cargo의 대상 이름에는 glibc 판(.2.35)이 붙지 않는다. 링커 인자는 명령 줄 설정으로 준다: 설정 파일의 값은
    # 환경 변수가 덮을 수 있다
    triple = target.split(".")[0]
    rustflags = f'target.{triple}.rustflags=["-C", "link-arg={COMPRESS_DEBUG}"]'
    return ["cargo", "zigbuild", "--release", "--target", target, "--config", rustflags, *rest]


def main(argv: Sequence[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    env = os.environ | {"CARGO_ZIGBUILD_ZIG_PATH": str(zig_path())}
    return subprocess.call(command(args), cwd=ROOT, env=env)


if __name__ == "__main__":
    sys.exit(main())
