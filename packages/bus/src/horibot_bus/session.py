"""Zenoh 세션 (docs/decisions/0046-software-foundation.md의 2): PC의 라우터 하나에 정한 주소로 손님으로 붙고, 같은 랜의
다른 셀에 붙지 않게 자동 찾기는 끈다. 여러 벌을 같이 돌릴 때(시뮬레이션)는 이름 공간으로 가른다 (0050의 2).
"""

import json

import zenoh

DEFAULT_ROUTER = "tcp/127.0.0.1:7447"
"""PC의 라우터 (jenga의 묶음이 띄우는 zenohd와 같은 주소)"""


def config(
    *,
    mode: str = "client",
    connect: str | None = None,
    listen: str | None = None,
    namespace: str | None = None,
) -> zenoh.Config:
    """세션 설정."""
    c = zenoh.Config()
    c.insert_json5("mode", json.dumps(mode))
    c.insert_json5("scouting/multicast/enabled", "false")
    if connect is not None:
        c.insert_json5("connect/endpoints", json.dumps([connect]))
    if listen is not None:
        c.insert_json5("listen/endpoints", json.dumps([listen]))
    if namespace:
        c.insert_json5("namespace", json.dumps(namespace))
    return c


def open_session(router: str = DEFAULT_ROUTER, *, namespace: str | None = None) -> zenoh.Session:
    """라우터에 손님으로 붙는다. 라우터가 없으면 실패한다."""
    return zenoh.open(config(connect=router, namespace=namespace))
