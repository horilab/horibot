"""API 타입 다시 만들기 (docs/decisions/0044-controller-structure.md의 2, 쓰는 설정은 0046의 11 재기 5 결과).

    uv run tools/api_types.py            정의 파일과 Python, TypeScript 타입을 다시 쓴다
    uv run tools/api_types.py --check    지금 파일이 원본과 같은지만 본다 (다르면 1로 끝난다)

- 원본은 crates/api(Rust)다. 정의 파일(schema/horibot-api.json)은 cargo로 뽑고, Python 타입
  (packages/bus/src/horibot_bus/api.py)은 그 정의 파일에서 datamodel-code-generator로, 펜던트 화면의 TypeScript
  타입(pendant/packages/contract/src/api.ts)은 json-schema-to-typescript로 뽑는다 (0048의 9). TypeScript를 뽑으려면
  Node와 펜던트의 꾸러미가 있어야 한다 (`pendant`에서 `corepack pnpm install`).
- 버스 메시지(0050)는 정의 파일을 따로 뽑고(schema/horibot-bus.json), Python 타입은 horibot_bus/bus.py다. 펜던트는
  버스를 쓰지 않아 TypeScript는 뽑지 않는다. Python 파일 끝에 판, 정의 지문, 키 표, 임대와 셀 시계의 시간 값을 붙인다.
- 정의가 지난 커밋과 다른데 판(crates/api의 API_VERSION)이 같으면 쓰지 않고 판을 올리라고 한다. 더하기만 했으면
  뒷자리, 지우거나 이름을 바꿨으면 앞자리를 올린다. 앞자리가 0인 동안은 뒷자리만 올린다 (0046의 9).
- 시험이 같은지 본다: 정의 파일은 crates/api/tests/schema.rs, Python 타입은 packages/bus/tests/test_api.py와
  test_bus.py, TypeScript 타입은 pendant/packages/contract의 vitest.
"""

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCHEMA = ROOT / "schema" / "horibot-api.json"
PYTHON = ROOT / "packages" / "bus" / "src" / "horibot_bus" / "api.py"
BUS_SCHEMA = ROOT / "schema" / "horibot-bus.json"
BUS_PYTHON = ROOT / "packages" / "bus" / "src" / "horibot_bus" / "bus.py"
CONTRACT = ROOT / "pendant" / "packages" / "contract"
TYPESCRIPT = CONTRACT / "src" / "api.ts"

# datamodel-code-generator 설정 (0046의 11 재기 5 결과)
CODEGEN_OPTIONS = [
    "--input-file-type",
    "jsonschema",
    "--output-model-type",
    "pydantic_v2.BaseModel",
    "--target-python-version",
    "3.12",
    "--use-title-as-name",
    "--use-type-alias",
    "--collapse-root-models",
    "--use-default",
    "--use-annotated",
    "--use-standard-collections",
    "--use-union-operator",
    "--use-schema-description",
    "--use-field-description",
    "--formatters",
    "ruff-format",
    "--disable-timestamp",
]
HEADER = (
    "# 뽑은 파일이다. 고치지 않는다: 원본은 crates/api이고, `uv run tools/api_types.py`로 다시 만든다.\n"
    "# 봉투는 타입 별칭이라 pydantic.TypeAdapter로 읽고 쓴다. 쓸 때는 exclude_none=True로 없는 칸을 뺀다."
)
BUS_HEADER = (
    "# 뽑은 파일이다. 고치지 않는다: 원본은 crates/api의 bus(버스 메시지, 0050)이고, `uv run tools/api_types.py`로\n"
    "# 다시 만든다. 봉투는 타입 별칭이라 pydantic.TypeAdapter로 읽고 쓴다. 쓸 때는 exclude_none=True로 없는 칸을\n"
    "# 뺀다. 판, 정의 지문, 키 표, 시간 값은 맨 아래에 있다."
)


def rust_schema(bus: bool = False) -> str:
    """crates/api의 타입에서 뽑은 정의 파일 (bus면 버스 정의 파일)."""
    command = ["cargo", "run", "-q", "-p", "horibot-api", "--bin", "horibot-api-schema"]
    if bus:
        command += ["--", "--bus"]
    result = subprocess.run(
        command,
        cwd=ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )
    if result.returncode != 0:
        sys.exit(f"정의 파일을 뽑지 못했다:\n{result.stderr}")
    return result.stdout


def schema_hash(schema_text: str) -> str:
    """정의 파일의 지문: 글(UTF-8, 줄바꿈 LF)의 SHA-256 앞 8자리. 로봇 모듈이 로봇 정보에 같은 값을 싣는다."""
    return hashlib.sha256(schema_text.encode("utf-8")).hexdigest()[:8]


def _bus_constants(schema_text: str) -> str:
    """버스 Python 타입 끝에 붙일 상수: 판, 정의 지문, 키 표, 시간 값 (정의 파일의 x- 칸에서)."""
    schema = json.loads(schema_text)
    keys = ", ".join(f'"{name}": "{pattern}"' for name, pattern in schema["x-bus-keys"].items())
    return (
        f'\n\nAPI_VERSION = "{schema["x-api-version"]}"\n'
        '"""이 타입을 뽑은 API 판 (crates/api의 API_VERSION)"""\n'
        f'SCHEMA_HASH = "{schema_hash(schema_text)}"\n'
        '"""버스 정의 파일의 지문: 로봇 정보의 schema_hash와 견준다"""\n'
        f"KEYS: dict[str, str] = {{{keys}}}\n"
        '"""버스 키의 꼴: {robot}에 로봇 이름, {camera}에 카메라 이름을 넣는다 (crates/api의 bus::keys)"""\n'
        f"LEASE_PERIOD_MS = {schema['x-lease-period-ms']}\n"
        '"""임대 신호의 간격 [ms]"""\n'
        f"LEASE_TIMEOUT_MS = {schema['x-lease-timeout-ms']}\n"
        '"""이만큼 [ms] 임대 신호가 오지 않으면 로봇 모듈이 팔을 세우고 조종권을 놓는다"""\n'
        f"CLOCK_PERIOD_MS = {schema['x-clock-period-ms']}\n"
        '"""셀 시계를 내는 간격 [ms]"""\n'
        f"CAMERA_HEALTH_PERIOD_MS = {schema['x-camera-health-period-ms']}\n"
        '"""카메라 건강을 내는 간격 [ms]"""\n'
        f"CAMERA_BUFFER_MS = {schema['x-camera-buffer-ms']}\n"
        '"""카메라 모듈이 들고 있는 최근 장의 길이 [ms]"""\n'
        f"CAMERA_MAX_FRAMES = {schema['x-camera-max-frames']}\n"
        '"""한 번에 묻는 장 수의 상한"""\n'
        f"SAME_POSE_DEG = {schema['x-same-pose-deg']}\n"
        '"""같은 보기 자세: 관절마다 이 각 [°] 안 (남은 어긋남 표와 바탕 값을 고를 때)"""\n'
        f"TABLE_FIX_MAX_TILT_DEG = {schema['x-table-fix-max-tilt-deg']}\n"
        '"""사진마다 책상 평면으로 고친 기울기의 한계 [°]"""\n'
        f"TABLE_FIX_MAX_DZ_MM = {schema['x-table-fix-max-dz-mm']}\n"
        '"""사진마다 책상 평면으로 고친 높이의 한계 [mm]"""\n'
    )


def _ruff(args: list[str], text: str) -> str:
    """레포 설정으로 ruff를 표준 입력에 돌린다 (설정은 파일 자리에서 찾는다)."""
    stdin_name = str(PYTHON.relative_to(ROOT))
    result = subprocess.run(
        [sys.executable, "-m", "ruff", *args, "--stdin-filename", stdin_name, "-"],
        cwd=ROOT,
        input=text,
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )
    if result.returncode != 0:
        sys.exit(f"ruff {args[0]}가 실패했다:\n{result.stderr}{result.stdout}")
    return result.stdout


def python_types(schema_text: str, bus: bool = False) -> str:
    """정의 파일에서 뽑은 Python 타입 (레포의 ruff 규칙으로 정리하고 판을 붙인다). bus면 버스 정의 파일이다."""
    version = json.loads(schema_text)["x-api-version"]
    with tempfile.TemporaryDirectory() as folder:
        source = Path(folder) / ("horibot-bus.json" if bus else "horibot-api.json")
        output = Path(folder) / ("bus.py" if bus else "api.py")
        source.write_text(schema_text, encoding="utf-8")
        result = subprocess.run(
            [
                sys.executable,
                "-m",
                "datamodel_code_generator",
                "--input",
                str(source),
                "--output",
                str(output),
                *CODEGEN_OPTIONS,
                "--custom-file-header",
                BUS_HEADER if bus else HEADER,
            ],
            capture_output=True,
            text=True,
            encoding="utf-8",
            check=False,
        )
        if result.returncode != 0:
            sys.exit(f"Python 타입을 뽑지 못했다:\n{result.stderr}")
        text = output.read_text(encoding="utf-8")
    if bus:
        text += _bus_constants(schema_text)
    else:
        text += (
            f'\n\nAPI_VERSION = "{version}"\n'
            '"""이 타입을 뽑은 API 판 (crates/api의 API_VERSION)"""\n'
        )
    text = _ruff(["check", "--fix", "--quiet", "--exit-zero"], text)
    return _ruff(["format", "--quiet"], text)


def typescript_types(schema_text: str) -> str:
    """정의 파일에서 뽑은 TypeScript 타입 (펜던트의 contract 꾸러미가 가진 스크립트로)."""
    node = shutil.which("node")
    if node is None:
        sys.exit("Node가 없어 TypeScript 타입을 뽑지 못한다: docs/setup.md대로 Node를 깐다")
    if not (CONTRACT / "node_modules" / "json-schema-to-typescript").exists():
        sys.exit("펜던트의 꾸러미가 없다: pendant 폴더에서 `corepack pnpm install`을 먼저 돌린다")
    with tempfile.TemporaryDirectory() as folder:
        source = Path(folder) / "horibot-api.json"
        source.write_text(schema_text, encoding="utf-8")
        result = subprocess.run(
            [node, "scripts/api-types.mjs", str(source)],
            cwd=CONTRACT,
            capture_output=True,
            text=True,
            encoding="utf-8",
            check=False,
        )
    if result.returncode != 0:
        sys.exit(f"TypeScript 타입을 뽑지 못했다:\n{result.stderr}")
    return result.stdout


def _committed_schema(path: Path) -> dict | None:
    """지난 커밋의 정의 파일. 없으면 None."""
    result = subprocess.run(
        ["git", "show", f"HEAD:{path.relative_to(ROOT).as_posix()}"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )
    return json.loads(result.stdout) if result.returncode == 0 else None


def check_version(schema_text: str, path: Path = SCHEMA) -> str | None:
    """정의가 지난 커밋과 다른데 판이 같으면 그 까닭을 돌려준다."""
    before = _committed_schema(path)
    if before is None:
        return None
    after = json.loads(schema_text)
    version = after.get("x-api-version")
    if before.get("x-api-version") != version:
        return None
    if {k: v for k, v in before.items() if k != "x-api-version"} == {
        k: v for k, v in after.items() if k != "x-api-version"
    }:
        return None
    return (
        f"{path.name}의 정의가 지난 커밋과 다른데 판이 그대로 {version}이다. crates/api/src/lib.rs의 API_VERSION을 "
        "올린다: 더하기만 했으면 뒷자리, 지우거나 이름을 바꿨으면 앞자리 (앞자리가 0인 동안은 뒷자리만)"
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="API 타입 다시 만들기 (원본: crates/api)")
    parser.add_argument("--check", action="store_true", help="쓰지 않고 같은지만 본다")
    args = parser.parse_args(argv)

    schema_text = rust_schema()
    bus_text = rust_schema(bus=True)
    files = [
        (SCHEMA, schema_text),
        (PYTHON, python_types(schema_text)),
        (TYPESCRIPT, typescript_types(schema_text)),
        (BUS_SCHEMA, bus_text),
        (BUS_PYTHON, python_types(bus_text, bus=True)),
    ]
    if args.check:
        stale = [
            path.relative_to(ROOT).as_posix()
            for path, text in files
            if not path.exists() or path.read_text(encoding="utf-8") != text
        ]
        for name in stale:
            print(f"원본과 다르다: {name}")
        if stale:
            print("uv run tools/api_types.py로 다시 만든다")
            return 1
        print("같다")
        return 0
    for text, path in ((schema_text, SCHEMA), (bus_text, BUS_SCHEMA)):
        problem = check_version(text, path)
        if problem:
            print(problem)
            return 1
    for path, text in files:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8", newline="\n")
        print(f"썼다: {path.relative_to(ROOT).as_posix()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
