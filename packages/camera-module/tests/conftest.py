"""카메라 모듈 시험의 임시 라우터 (버스 시나리오와 같은 손님 설정)."""

import socket
from collections.abc import Iterator

import pytest
import zenoh
from horibot_bus.session import config


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def port() -> int:
    """비어 있는 TCP 포트."""
    return free_port()


@pytest.fixture
def router() -> Iterator[str]:
    endpoint = f"tcp/127.0.0.1:{free_port()}"
    with zenoh.open(config(mode="router", listen=endpoint)):
        yield endpoint


@pytest.fixture
def client(router: str) -> Iterator[zenoh.Session]:
    with zenoh.open(config(connect=router)) as session:
        yield session
