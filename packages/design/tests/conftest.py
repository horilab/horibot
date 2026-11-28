"""design 테스트가 같이 쓰는 로봇: 테스트용 두 대(구형 손목, UR형)와 레포의 값 파일로 만든 지금 설계."""

from __future__ import annotations

import ast
import functools
import hashlib
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest

from horibot_design.robot import Joint, Mat, Robot, Vec3, rotation
from horibot_design.urdf import matrix_from_rpy
from horibot_design.values import load_robot

X: Vec3 = (1.0, 0.0, 0.0)
Y: Vec3 = (0.0, 1.0, 0.0)
Z: Vec3 = (0.0, 0.0, 1.0)
MINUS_Z: Vec3 = (0.0, 0.0, -1.0)


def _joint(name: str, origin: Vec3, axis: Vec3, limit: float) -> Joint:
    return Joint(name, origin, axis, -limit, limit, effort=1.0, velocity=4.0)


def transform(R: Mat, p: Vec3) -> Mat:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def spherical_wrist_robot() -> Robot:
    joints = (
        _joint("j1", (0.0, 0.0, 0.06), Z, 3.0),
        _joint("j2", (0.0, 0.0, 0.06), Y, 1.9),
        _joint("j3", (0.0, 0.0, 0.20), Y, 2.6),
        _joint("j4", (0.0, 0.0, 0.18), Z, 3.0),
        _joint("j5", (0.0, 0.0, 0.0), Y, 2.0),
        _joint("j6", (0.0, 0.0, 0.04), Z, 3.0),
    )
    # 세 rpy 각이 모두 0이 아닌 플랜지: URDF rpy의 순서가 틀리면 URDF 대조 테스트가 잡는다.
    flange = transform(matrix_from_rpy((0.3, -0.5, 0.7)), (0.01, -0.02, 0.03))
    return Robot("spherical_wrist_test", joints, flange)


def ur_type_robot() -> Robot:
    joints = (
        _joint("j1", (0.0, 0.0, 0.16), Z, np.pi),
        _joint("j2", (0.0, 0.14, 0.0), Y, np.pi),
        _joint("j3", (0.42, -0.12, 0.0), Y, np.pi),
        _joint("j4", (0.39, 0.0, 0.0), Y, np.pi),
        _joint("j5", (0.0, 0.10, 0.0), MINUS_Z, np.pi),
        _joint("j6", (0.0, 0.0, -0.10), Y, np.pi),
    )
    # 플랜지 z가 마지막 축(y) 방향을 보도록 x축으로 -90° 돌린다.
    return Robot("ur_type_test", joints, transform(rotation(X, -np.pi / 2), (0.0, 0.10, 0.0)))


ROBOTS = {
    "spherical_wrist": spherical_wrist_robot(),
    "ur_type": ur_type_robot(),
    "horibot": load_robot(),
}


@pytest.fixture(params=sorted(ROBOTS))
def robot(request: pytest.FixtureRequest) -> Robot:
    return ROBOTS[request.param]


def random_configs(robot: Robot, n: int = 20, seed: int = 0) -> list[Mat]:
    """영점과, 관절 한계 안의 무작위 자세들."""
    rng = np.random.default_rng(seed)
    span = robot.upper - robot.lower
    randoms = [robot.lower + span * (0.05 + 0.9 * rng.random(len(robot.joints))) for _ in range(n)]
    return [np.zeros(len(robot.joints)), *randoms]


@pytest.fixture
def configs(robot: Robot) -> list[Mat]:
    return random_configs(robot)


# 설계 시험은 그 시험이 쓰는 입력과 시험 이름이 지난번 통과 때와 같으면 건너뛴다. --rerun-design으로 다 돌린다.
# 입력은 시험 파일이 import로 닿는 horibot_design 모듈 파일(따라가서 모은다)과, 모든 시험이 같이 쓰는 값 파일이다.
# 2026-11-28: 전체 pytest의 대부분이 설계를 고치지 않은 커밋에도 같은 형상을 다시 계산했고, 다음으로 설계 파일
# 하나만 고쳐도 설계 시험을 다 다시 돌렸다.
REPO = Path(__file__).resolve().parents[3]
SOURCE = REPO / "packages" / "design" / "src"
# 코드 말고 설계가 읽는 것: 값(params), 데이터(data, 컨트롤러가 돌리는 순서 파일은 빼고), 부품표(bom.py가 읽는다),
# 라이브러리 판, 이 파일
SHARED_INPUTS = ("params", "data", "docs/bom.md", "uv.lock", "packages/design/tests/conftest.py")
NOT_INPUTS = ("data/scripts/",)
PASSED = REPO / "build" / "test-cache" / "passed"


def _files(base: Path) -> list[Path]:
    if base.is_file():
        return [base]
    return sorted(p for p in base.rglob("*") if p.is_file() and "__pycache__" not in p.parts)


def _update(update: Callable[[bytes], None], files: list[Path]) -> None:
    for p in files:
        rel = p.relative_to(REPO).as_posix()
        if not rel.startswith(NOT_INPUTS):
            update(rel.encode())
            update(p.read_bytes())


@functools.cache
def _shared_hash() -> str:
    h = hashlib.sha256()
    for name in SHARED_INPUTS:
        _update(h.update, _files(REPO / name))
    # 패키지 안의 코드 아닌 파일 (사이트 틀, 그림 같은 것)
    _update(h.update, [p for p in _files(SOURCE) if p.suffix != ".py"])
    return h.hexdigest()


@functools.cache
def _modules() -> dict[str, Path]:
    """horibot_design의 모듈 이름 → 파일."""
    out: dict[str, Path] = {}
    for p in (SOURCE / "horibot_design").rglob("*.py"):
        parts = p.relative_to(SOURCE).with_suffix("").parts
        out[".".join(parts[:-1] if parts[-1] == "__init__" else parts)] = p
    return out


def _called(node: ast.Call) -> str:
    func = node.func
    if isinstance(func, ast.Attribute):
        return func.attr
    return func.id if isinstance(func, ast.Name) else ""


@functools.cache
def _imports(path: Path) -> frozenset[str]:
    """파일이 import하는 horibot_design 모듈 (함수 안의 import도).

    이름 글자로 부르면(import_module) 부품 모듈(`horibot_design.parts.`) 전부, 그 밖의 이름이면 패키지 전부다.
    """
    modules = _modules()
    found: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Call) and _called(node) == "import_module":
            arg = node.args[0] if node.args else None
            head = ""
            if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
                head = arg.value
            elif isinstance(arg, ast.JoinedStr) and arg.values:
                first = arg.values[0]
                head = str(first.value) if isinstance(first, ast.Constant) else ""
            if not head.startswith("horibot_design.parts."):
                return frozenset(modules)
            found |= {m for m in modules if m.startswith("horibot_design.parts")}
            continue
        if isinstance(node, ast.Import):
            names = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            names = [node.module, *(f"{node.module}.{a.name}" for a in node.names)]
        else:
            continue
        for name in names:
            while name:  # 모듈과 그 위의 패키지(__init__)
                if name in modules:
                    found.add(name)
                name = name.rpartition(".")[0]
    return frozenset(found)


@functools.cache
def _test_file_hash(test_file: Path) -> str:
    modules = _modules()
    seen: set[str] = set()
    # 이 파일의 고정물(robot 같은 것)이 부르는 모듈도 시험이 쓴다
    todo = list(_imports(test_file) | _imports(Path(__file__).resolve()))
    while todo:
        name = todo.pop()
        if name not in seen:
            seen.add(name)
            todo.extend(_imports(modules[name]))
    h = hashlib.sha256(_shared_hash().encode())
    _update(h.update, sorted({test_file, *(modules[n] for n in seen)}))
    return h.hexdigest()


def _passed_mark(item: pytest.Item) -> Path:
    key = hashlib.sha256(f"{_test_file_hash(item.path)} {item.nodeid}".encode()).hexdigest()[:32]
    return PASSED / key


def pytest_runtest_setup(item: pytest.Item) -> None:
    if not item.config.getoption("--rerun-design") and _passed_mark(item).exists():
        pytest.skip("설계 입력과 시험이 지난 통과 때와 같다 (--rerun-design으로 다시 돌린다)")


def pytest_runtest_makereport(item: pytest.Item, call: pytest.CallInfo[None]) -> None:
    if call.when == "call" and call.excinfo is None:
        mark = _passed_mark(item)
        mark.parent.mkdir(parents=True, exist_ok=True)
        mark.touch()
