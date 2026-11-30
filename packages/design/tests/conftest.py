"""design 테스트가 같이 쓰는 로봇: 테스트용 두 대(구형 손목, UR형)와 레포의 값 파일로 만든 지금 설계."""

from __future__ import annotations

import ast
import functools
import hashlib
import platform
import re
from importlib import metadata
from pathlib import Path

import numpy as np
import pytest
from packaging.requirements import Requirement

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
# 입력은 시험 파일이 import로 닿는 horibot_design 모듈 파일(따라가서 모은다), 그 모듈과 시험 파일이 코드에 적은 레포
# 값 파일(`"data" / "robot.toml"` 같은 경로), 모듈 옆의 코드 아닌 파일(페이지 틀, 사이트 틀), 설계 패키지가 쓰는
# 라이브러리의 판, 이 파일이다.
# 2026-11-28: 전체 pytest의 대부분이 설계를 고치지 않은 커밋에도 같은 형상을 다시 계산했고, 다음으로 설계 파일
# 하나만 고쳐도 설계 시험을 다 다시 돌렸다. 2026-11-30: 입력을 params/, data/, 부품표, uv.lock, 패키지의 코드 아닌
# 파일 전체로 두어, 컨트롤러 설정이나 다른 패키지의 라이브러리, 페이지 틀 하나만 바꿔도 설계 시험이 다 다시 돌았다.
REPO = Path(__file__).resolve().parents[3]
SOURCE = REPO / "packages" / "design" / "src"
PACKAGE = SOURCE / "horibot_design"
PASSED = REPO / "build" / "test-cache" / "passed"
# 코드에 적힌 레포 값 파일의 경로 (`REPO_ROOT / "params" / "arm.toml"`). 첫 마디까지 본다: 폴더면 그 안 전부다
DATA_PATH = re.compile(r'"(data|params|docs)"\s*/\s*"([^"]+)"')
# 평소에는 돌리지 않는 시험 묶음: 표시 → 옵션 (루트 conftest.py)
GROUPS = {"shapes": "부품 형상 시험", "pages": "페이지를 만드는 시험"}
# 입력이 지난 통과 뒤에 바뀌었는데 묶음이라 돌리지 않은 시험의 건너뛴 까닭에 붙는 말. 루트 conftest.py가 세어 알린다
STALE = "입력이 바뀌었다"


def _files(base: Path) -> list[Path]:
    if base.is_file():
        return [base]
    if not base.is_dir():
        return []
    return sorted(p for p in base.rglob("*") if p.is_file() and "__pycache__" not in p.parts)


@functools.cache
def _digest(path: Path) -> bytes:
    return hashlib.sha256(path.relative_to(REPO).as_posix().encode() + path.read_bytes()).digest()


@functools.cache
def _data_inputs(path: Path) -> frozenset[Path]:
    """파일(모듈이나 시험)이 코드에 적은 레포 값 파일과 폴더."""
    return frozenset(
        REPO / d / name for d, name in DATA_PATH.findall(path.read_text(encoding="utf-8"))
    )


@functools.cache
def _side_files() -> dict[Path, tuple[Path, ...]]:
    """패키지 안의 코드 아닌 파일(페이지 틀, 사이트 틀, 참고 형상)을 읽는 모듈의 폴더별로 묶는다.

    파일에서 위로 올라가 .py가 있는 첫 폴더의 모듈이 읽는 것으로 본다 (guide/web/ → guide/).
    """
    out: dict[Path, list[Path]] = {}
    for p in _files(PACKAGE):
        if p.suffix == ".py" or p.name == "py.typed":
            continue
        d = p.parent
        while d != PACKAGE and not any(d.glob("*.py")):
            d = d.parent
        out.setdefault(d, []).append(p)
    return {d: tuple(v) for d, v in out.items()}


def _name(name: str) -> str:
    return re.sub(r"[-_.]+", "-", name).lower()


@functools.cache
def _library_versions() -> str:
    """Python과 설계 패키지가 쓰는 라이브러리(의존성을 따라간 것)의 판.

    uv.lock 전체를 보지 않는다: 다른 패키지에 라이브러리를 더해도 설계 시험이 다시 돌지 않게 한다.
    """
    seen: dict[str, str] = {}
    todo = ["horibot-design"]
    while todo:
        name = _name(todo.pop())
        if name in seen:
            continue
        try:
            dist = metadata.distribution(name)
        except metadata.PackageNotFoundError:
            continue
        seen[name] = dist.version
        for line in dist.requires or []:
            req = Requirement(line)
            if req.marker is None or req.marker.evaluate({"extra": ""}):
                todo.append(req.name)
    return platform.python_version() + "".join(f" {k}=={v}" for k, v in sorted(seen.items()))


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
    here = Path(__file__).resolve()
    todo = list(_imports(test_file) | _imports(here))
    while todo:
        name = todo.pop()
        if name not in seen:
            seen.add(name)
            todo.extend(_imports(modules[name]))
    sources = {test_file, here, *(modules[n] for n in seen)}
    inputs = set(sources)
    for src in sources:
        for base in _data_inputs(src):
            inputs.update(_files(base))
        inputs.update(_side_files().get(src.parent, ()))
    h = hashlib.sha256(_library_versions().encode())
    for p in sorted(inputs):
        h.update(_digest(p))
    return h.hexdigest()


def _passed_mark(item: pytest.Item) -> Path:
    key = hashlib.sha256(f"{_test_file_hash(item.path)} {item.nodeid}".encode()).hexdigest()[:32]
    return PASSED / key


def pytest_runtest_setup(item: pytest.Item) -> None:
    for mark, what in GROUPS.items():
        if item.get_closest_marker(mark) and not item.config.getoption(f"--{mark}"):
            stale = "" if _passed_mark(item).exists() else f", {STALE}"
            pytest.skip(f"{what}이라 --{mark}를 줘야 돈다{stale}")
    if not item.config.getoption("--rerun-design") and _passed_mark(item).exists():
        pytest.skip("설계 입력과 시험이 지난 통과 때와 같다 (--rerun-design으로 다시 돌린다)")


def pytest_runtest_makereport(item: pytest.Item, call: pytest.CallInfo[None]) -> None:
    if call.when == "call" and call.excinfo is None:
        mark = _passed_mark(item)
        mark.parent.mkdir(parents=True, exist_ok=True)
        mark.touch()
