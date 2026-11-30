"""pytest 공통 설정. 실물 서보·카메라를 쓰는 테스트(hardware)는 --hardware를, 부품 형상 시험(shapes)은 --shapes를,
작업 안내 사이트와 3D 페이지를 만드는 시험(pages)은 --pages를 줘야 돈다 (평소 pytest를 짧게 두려는 것이다, 2026-11-30).
"""

from collections import Counter

import pytest

# 묶음이라 돌리지 않은 시험 가운데 입력이 지난 통과 뒤에 바뀐 것의 건너뛴 까닭에 붙는 말 (packages/design/tests/conftest.py)
STALE = "입력이 바뀌었다"


def pytest_addoption(parser: pytest.Parser) -> None:
    parser.addoption(
        "--hardware",
        action="store_true",
        default=False,
        help="실물 서보·카메라를 쓰는 테스트도 돌린다. 실물이 움직이므로 확인을 받은 뒤에만 쓴다",
    )
    parser.addoption(
        "--rerun-design",
        action="store_true",
        default=False,
        help="설계 시험을 지난 통과와 상관없이 다 돌린다 (뽑기 전이나 결과가 의심될 때)",
    )
    parser.addoption(
        "--shapes",
        action="store_true",
        default=False,
        help="부품 형상 시험(뽑을 수 있는지, 겹침, 끼움, 나사, 멈춤, 쉬는 자세 둘레 틈)도 돌린다. 부품 형상을 "
        "고쳤거나 뽑기 전에 쓴다",
    )
    parser.addoption(
        "--pages",
        action="store_true",
        default=False,
        help="작업 안내 사이트와 3D 페이지를 만드는 시험도 돌린다. 사이트나 페이지를 다시 올리기 전에 쓴다",
    )


@pytest.hookimpl(tryfirst=True)
def pytest_cmdline_main(config: pytest.Config) -> None:
    """-n을 주지 않으면 프로세스 수를 고른다: 평소 넷, 형상·페이지 시험과 다 다시 돌리기는 CPU 수만큼, 실물은 하나.

    프로세스마다 시작할 때 설계 라이브러리를 불러오는 데 몇 초씩 들어, 건너뛰는 시험이 많은 평소 판은 프로세스가 적을수록
    빠르다 (2026-11-30, 568개 가운데 228개를 도는 판: 0 ~ 4개 16 ~ 17초, 8개 22초, 20개 31초). 형상 시험은 하나가
    1 ~ 3분이라 CPU를 다 쓴다. pytest-xdist가 프로세스 수를 읽기 전에 돈다 (같은 tryfirst면 뒤에 붙은 conftest가 먼저다).
    """
    if hasattr(config, "workerinput") or getattr(config.option, "numprocesses", None) is not None:
        return  # 나눠 받은 프로세스 안이거나 -n을 줬다
    if config.getoption("--hardware"):
        config.option.numprocesses = 0
    elif any(config.getoption(name) for name in ("--shapes", "--pages", "--rerun-design")):
        config.option.numprocesses = "auto"
    else:
        config.option.numprocesses = 4


def pytest_configure(config: pytest.Config) -> None:
    # 실물 테스트는 한 프로세스에서만 돈다. 여러 프로세스가 같은 포트를 열어 서보를 같이 움직이지 않게 한다
    workers = getattr(config.option, "numprocesses", None)
    if config.getoption("--hardware") and workers not in (None, 0):
        raise pytest.UsageError(
            "--hardware는 -n 0과 같이 준다 (실물 테스트는 한 프로세스에서만 돈다)"
        )


def pytest_collection_modifyitems(config: pytest.Config, items: list[pytest.Item]) -> None:
    if config.getoption("--hardware"):
        return
    skip = pytest.mark.skip(reason="실물 테스트는 --hardware를 줘야 돈다")
    for item in items:
        if "hardware" in item.keywords:
            item.add_marker(skip)


def pytest_terminal_summary(terminalreporter: pytest.TerminalReporter) -> None:
    """입력이 바뀌었는데 묶음이라 돌리지 않은 시험이 있으면 한 줄로 알린다."""
    stale: Counter[str] = Counter()
    for report in terminalreporter.stats.get("skipped", []):
        longrepr = report.longrepr
        reason = longrepr[2] if isinstance(longrepr, tuple) else str(longrepr)
        if STALE in reason:
            stale["--shapes" if "--shapes" in reason else "--pages"] += 1
    if stale:
        counts = ", ".join(f"{option} {n}개" for option, n in sorted(stale.items()))
        terminalreporter.write_line(
            f"입력이 바뀌었는데 돌리지 않은 시험: {counts}. 부품 형상을 고쳤거나 뽑기 전이면 --shapes, 사이트나 "
            "페이지를 다시 올리기 전이면 --pages로 돌린다",
            yellow=True,
        )
