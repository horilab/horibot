"""레포 구조 검사: Python 패키지와 Rust 크레이트의 경계, 의존 방향 (docs/decisions/0007-repo-structure.md).

uv 워크스페이스에서는 모든 패키지가 한 가상환경에 깔려서, 경계를 어기는 import도
PC에서는 그냥 돈다. 그래서 소스를 읽어 import를 확인한다. 경계 규칙의 원본은 이 파일이다.
"""

import ast
import functools
import importlib
import importlib.metadata
import json
import re
import shutil
import subprocess
import sys
import tomllib
from pathlib import Path
from typing import Any

import pytest

from tools import sync

ROOT = Path(__file__).resolve().parents[1]

# 패키지마다 불러와도 되는 다른 horibot 패키지. 아직 없는 패키지(camera-calibration)도 미리 적어 둔다
# (0046). 새 패키지는 여기에 규칙을 먼저 넣어야 테스트가 통과한다. 응용은 응용 레포에 있고, 그 레포의 구조
# 검사가 응용의 import를 본다 (0040).
ALLOWED_INTERNAL: dict[str, set[str]] = {
    "horibot_design": set(),
    "horibot_servo": set(),
    # 카메라 파이의 미리보기 메시지는 crates/api에서 뽑은 bus의 타입이다 (0048의 5)
    "horibot_camera": {"horibot_bus"},
    "horibot_bus": set(),
    "horibot_sim": {"horibot_camera"},
    "horibot_camera_calibration": {"horibot_bus", "horibot_camera"},
    # 카메라 모듈 (0053): PC에서만 돈다. 파이에서 받는 원본과 시계는 horibot_camera, 버스는 horibot_bus다
    "horibot_camera_module": {"horibot_bus", "horibot_camera"},
}

# 서보에 직접 닿는 모듈. servo 패키지 밖에서 부르면 안전 검사를 건너뛰는 길이 생긴다 (0009).
SERVO_ACCESS = {"horibot_servo", "serial", "scservo_sdk"}

# 따로 설치되는 패키지(파이, 응용 레포, 별도 환경)와, 그 패키지가 불러오면 안 되는 무거운 라이브러리
LIGHT_PACKAGES = (
    "horibot_servo",
    "horibot_camera",
    "horibot_bus",
    "horibot_camera_calibration",
    "horibot_camera_module",
)
HEAVY_LIBRARIES = {"build123d", "OCP", "bd_warehouse", "ocp_vscode", "mujoco", "mink", "eaik"}

# Rust 크레이트마다 부를 수 있는 다른 horibot 크레이트. 아직 없는 크레이트(0046)도 미리 적어 둔다. 로봇 모듈은
# 컨트롤러를 부르지 않고 떼어 낸 기구학과 부딪힘 검사만 쓴다. 새 크레이트는 여기에 규칙을 먼저 넣어야 테스트가 통과한다.
CRATE_ALLOWED_INTERNAL: dict[str, set[str]] = {
    "horibot-servo": set(),
    "horibot-api": set(),
    "horibot-kinematics": set(),
    "horibot-collision": {"horibot-kinematics"},
    # 얼린 옛 부딪힘 검사: 새 셈과 견주는 시험과 예제만 쓴다 (build/optimization-2026-12-07/plan.md의 C0)
    "horibot-collision-reference": {"horibot-kinematics"},
    "horibot-client": {"horibot-api"},
    "horibot-controller": {
        "horibot-servo",
        "horibot-api",
        "horibot-kinematics",
        "horibot-collision",
    },
    "horibot-robot-module": {
        "horibot-api",
        "horibot-client",
        "horibot-kinematics",
        "horibot-collision",
    },
    "horibot-bench": {"horibot-servo", "horibot-controller"},
}

# 시험에서만(dev-dependencies) 더 부를 수 있는 크레이트. 컨트롤러 서비스의 통합 시험은 로봇 모듈과 같은 클라이언트로
# 붙는다 (0023의 4). 로봇 모듈의 버스 통합 시험은 컨트롤러 서비스를 시뮬레이션 서보로 프로세스 안에 띄운다 (0050).
# 제품 코드의 방향(위)은 그대로다.
CRATE_ALLOWED_DEV: dict[str, set[str]] = {
    "horibot-controller": {"horibot-client"},
    "horibot-robot-module": {
        "horibot-controller",
        "horibot-servo",
        "horibot-collision-reference",
    },
}

# 시리얼 포트를 여는 크레이트. 서보에 닿는 길이라 horibot-servo만 쓴다.
SERIAL_CRATES = {"serialport", "serial2", "tokio-serial", "mio-serial", "rustypot"}

# 펜던트 화면(pendant/)의 꾸러미마다 기대어도 되는 것 (docs/decisions/0048-pendant-screen.md의 9). 앱만 연결과 상태
# 저장(zustand)을 갖고, 3D 조각(scene)과 보여 주기 조각(panels)은 데이터만 받아 그린다. 아직 없는 꾸러미(scene)도
# 미리 적어 둔다. 새 꾸러미는 여기에 규칙을 먼저 넣어야 시험이 통과한다. 소스의 import가 package.json에 적힌 것만
# 쓰는지는 ESLint(import-x의 no-extraneous-dependencies)가 본다. 개발용(devDependencies)은 시험과 타입이라 보지 않는다.
PENDANT_ALLOWED: dict[str, set[str]] = {
    "@horibot/contract": set(),
    "@horibot/panels": {"react", "@horibot/contract"},
    "@horibot/scene": {"react", "three", "@react-three/fiber", "@horibot/contract"},
    "@horibot/pendant-app": {
        "react",
        "react-dom",
        "zustand",
        "three",
        "@react-three/fiber",
        "@react-three/drei",
        "@horibot/contract",
        "@horibot/panels",
        "@horibot/scene",
    },
}

# 검사하지 않는 폴더 (생성물, 받은 도구, 가상환경). git에서 뺀 데이터 폴더(tools/sync.py의 SYNC_DIRS)도
# 보지 않는다: 시험 기록에 같이 남긴 스크립트 사본은 레포 코드가 아니다.
SKIP_DIRS = {".venv", ".git", "build", "target", "node_modules", "__pycache__"}


def _projects(folder: str) -> dict[str, Path]:
    """folder 아래 pyproject.toml이 있는 폴더를 import 이름으로 찾는다."""
    base = ROOT / folder
    if not base.is_dir():
        return {}
    return {
        "horibot_" + path.name.replace("-", "_"): path
        for path in sorted(base.iterdir())
        if (path / "pyproject.toml").exists()
    }


PACKAGES = _projects("packages")
PROJECTS = PACKAGES
INDEPENDENT = sorted(p for p in LIGHT_PACKAGES if p in PACKAGES)


def _top_level_imports(path: Path) -> set[str]:
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    names: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            names.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            names.add(node.module.split(".")[0])
    return names


def _source_files(name: str) -> list[Path]:
    return sorted((PROJECTS[name] / "src" / name).rglob("*.py"))


def _repo_python_files() -> list[Path]:
    files: list[Path] = []
    for path in ROOT.rglob("*.py"):
        parts = path.relative_to(ROOT).parts
        if SKIP_DIRS.intersection(parts) or parts[:2] == ("tools", "local"):
            continue
        if parts[0] in sync.SYNC_DIRS:
            continue
        files.append(path)
    return sorted(files)


def _normalize(name: str) -> str:
    return re.sub(r"[-_.]+", "-", name).lower()


def _declared(project: Path) -> set[str]:
    data = tomllib.loads((project / "pyproject.toml").read_text(encoding="utf-8"))
    names: set[str] = set()
    for requirement in data["project"].get("dependencies", []):
        match = re.match(r"[A-Za-z0-9._-]+", requirement)
        assert match, f"{project.name}/pyproject.toml: {requirement}"
        names.add(_normalize(match.group(0)))
    return names


_DISTRIBUTIONS = importlib.metadata.packages_distributions()


def _distributions_of(module: str) -> set[str]:
    if module.startswith("horibot_"):
        return {_normalize(module)}  # 워크스페이스 패키지: horibot_servo → horibot-servo
    return {_normalize(name) for name in _DISTRIBUTIONS.get(module, [])}


@functools.cache
def _crates() -> list[dict[str, Any]]:
    """워크스페이스의 크레이트와 그 크레이트가 Cargo.toml에 적은 의존성."""
    if not (ROOT / "Cargo.toml").exists():
        return []
    cargo = shutil.which("cargo")
    assert cargo, "cargo가 없다. docs/setup.md#8-rust대로 Rust를 깐다"
    result = subprocess.run(
        [cargo, "metadata", "--format-version", "1", "--no-deps", "--offline"],
        cwd=ROOT,
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=True,
    )
    return json.loads(result.stdout)["packages"]


def test_every_crate_has_rules() -> None:
    missing = {crate["name"] for crate in _crates()} - set(CRATE_ALLOWED_INTERNAL)
    assert not missing, f"규칙이 없는 크레이트: {sorted(missing)}. 0007과 이 파일에 먼저 넣는다"


def test_crate_dependencies_follow_direction() -> None:
    for crate in _crates():
        name = crate["name"]
        dependencies = {dependency["name"] for dependency in crate["dependencies"]}
        allowed = CRATE_ALLOWED_INTERNAL.get(name, set())
        for dependency in crate["dependencies"]:
            other = dependency["name"]
            if not other.startswith("horibot-"):
                continue
            test_only = dependency["kind"] == "dev"
            ok = other in allowed or (test_only and other in CRATE_ALLOWED_DEV.get(name, set()))
            assert ok, f"{name}: {other}" + (" (시험에서)" if test_only else "")
        serial = dependencies & SERIAL_CRATES
        assert not serial or name == "horibot-servo", (
            f"{name}: {sorted(serial)}. 시리얼 포트는 horibot-servo만 연다"
        )


def _pendant_packages() -> dict[str, dict[str, Any]]:
    """펜던트 워크스페이스의 꾸러미 (이름 → package.json). 워크스페이스 뿌리는 빼고 본다."""
    base = ROOT / "pendant"
    found: dict[str, dict[str, Any]] = {}
    for path in sorted(base.glob("*/package.json")) + sorted(base.glob("packages/*/package.json")):
        if SKIP_DIRS.intersection(path.relative_to(ROOT).parts):
            continue
        data = json.loads(path.read_text(encoding="utf-8"))
        found[data["name"]] = data
    return found


def test_every_pendant_package_has_rules() -> None:
    missing = set(_pendant_packages()) - set(PENDANT_ALLOWED)
    assert not missing, (
        f"규칙이 없는 펜던트 꾸러미: {sorted(missing)}. 0048의 9와 이 파일에 먼저 넣는다"
    )


@pytest.mark.parametrize("name", sorted(_pendant_packages()))
def test_pendant_dependencies_stay_inside_their_role(name: str) -> None:
    data = _pendant_packages()[name]
    used = set(data.get("dependencies", {})) | set(data.get("peerDependencies", {}))
    extra = used - PENDANT_ALLOWED.get(name, set())
    assert not extra, f"{name}: {sorted(extra)}. 조각은 데이터만 받아 그린다 (0048의 9)"


def test_every_package_has_rules() -> None:
    missing = set(PACKAGES) - set(ALLOWED_INTERNAL)
    assert not missing, f"규칙이 없는 패키지: {sorted(missing)}. 0007과 이 파일에 먼저 넣는다"


@pytest.mark.parametrize("name", sorted(PROJECTS))
def test_project_imports(name: str) -> None:
    importlib.import_module(name)


@pytest.mark.parametrize("name", sorted(PROJECTS))
def test_internal_imports_follow_dependency_direction(name: str) -> None:
    allowed = ALLOWED_INTERNAL[name] | {name}
    for path in _source_files(name):
        internal = {n for n in _top_level_imports(path) if n.startswith("horibot_")}
        assert internal <= allowed, f"{path.relative_to(ROOT)}: {sorted(internal - allowed)}"


def test_only_servo_package_reaches_servos() -> None:
    servo = ROOT / "packages" / "servo"
    for path in _repo_python_files():
        if path.is_relative_to(servo):
            continue
        found = _top_level_imports(path) & SERVO_ACCESS
        assert not found, f"{path.relative_to(ROOT)}: {sorted(found)}. 컨트롤러를 거친다"


@pytest.mark.parametrize("name", [p for p in LIGHT_PACKAGES if p in PACKAGES])
def test_light_packages_avoid_heavy_libraries(name: str) -> None:
    for path in _source_files(name):
        heavy = _top_level_imports(path) & HEAVY_LIBRARIES
        assert not heavy, f"{path.relative_to(ROOT)}: {sorted(heavy)}"


@pytest.mark.parametrize("name", INDEPENDENT)
def test_independent_installs_declare_their_imports(name: str) -> None:
    """따로 설치되는 곳에서는 한 환경에 다 깔린 PC와 달리 적지 않은 의존성이 빠진다."""
    project = PROJECTS[name]
    declared = _declared(project)
    for path in _source_files(name):
        for module in _top_level_imports(path) - set(sys.stdlib_module_names) - {name}:
            distributions = _distributions_of(module)
            where = f"{path.relative_to(ROOT)}: {module}"
            assert distributions, f"{where}을 내는 배포판을 찾지 못했다"
            assert distributions & declared, (
                f"{where}({', '.join(sorted(distributions))})이 "
                f"{project.name}/pyproject.toml의 dependencies에 없다"
            )
