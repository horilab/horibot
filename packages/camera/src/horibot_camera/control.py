"""카메라 파이 서비스의 조작 통로 (pi/camera/serve.py, docs/decisions/0039-camera-stream.md): 원본 포트 + 2의 zmq REP에
JSON 명령 하나를 보내고 답 하나를 받는다. 원본 포트처럼 집 랜 안에서만 열린다.

명령 (답은 {"ok": true, …지금 상태} 또는 {"ok": false, "error": …}):
- {"cmd": "state"}: 모드, 노출 설정, 마지막 장의 노출, 흐름 사이 외부 값, 카메라가 켜졌으면 센서 옵션 값.
- {"cmd": "exposure", "auto": true}: 자동 노출과 자동 화이트밸런스로 돌린다.
- {"cmd": "exposure", "lock": true}: 마지막 장의 노출·게인·화이트밸런스로 고정한다 (카메라가 켜져 있어야 한다).
- {"cmd": "exposure", "exposure_us": …, "gain": …, "white_balance": …}: 준 값으로 고정한다 (화이트밸런스는 빼도 된다).
- {"cmd": "mode", "width": …, "height": …, "fps": …, "infrared": bool}: 그 모드로 카메라를 다시 연다. 켜져 있으면 새
  모드의 첫 장이 온 뒤에 답하고(switch_s), 열지 못하면 앞 모드로 돌아가 오류로 답한다.
- {"cmd": "disparity", "shift": …}: 두 눈의 시차를 찾는 범위를 이만큼 옮긴다 (0 ~ 127, 0이 처음 값). 옮기면 더 가까운
  것이 읽히는 대신 먼 것은 읽히지 않거나 가까운 깊이로 잘못 나온다. 모드처럼 카메라를 다시 열고 새 값의 첫 장이 온
  뒤에 답한다(switch_s). 카메라가 켜진 동안만 이어지고(꺼지면 0), 장마다 그 값이 머리에 실린다.
고정한 노출과 바꾼 모드는 카메라를 다시 열어도 이어지고, 서비스를 다시 띄우면 서비스의 처음 값으로 돌아간다.
D405는 센서가 하나라 노출·게인·화이트밸런스가 컬러, 깊이, 왼쪽 눈 영상에 같이 걸린다.
"""

from __future__ import annotations

import json
import re
from typing import Any

import zmq

CONTROL_OFFSET = 2  # 조작 통로의 포트 = 원본 포트 + 2 (원본 포트 + 1은 시계 재기)
TIMEOUT_S = 20.0  # 모드 바꾸기는 카메라를 다시 열고 첫 장을 받기까지 기다린다
COMMANDS = ("state", "exposure", "mode", "disparity")


def parse_mode(text: str) -> dict[str, Any]:
    """'1280x720@5'나 '640x480@30+ir' → mode 명령의 값 (+ir는 왼쪽 눈 영상(라이브러리 이름 infrared)을 같이 받는다)."""
    m = re.fullmatch(r"(\d+)x(\d+)@(\d+)(\+ir)?", text.strip())
    if m is None:
        raise ValueError(f"모드는 1280x720@5나 640x480@30+ir처럼 쓴다: {text}")
    return {
        "width": int(m[1]),
        "height": int(m[2]),
        "fps": int(m[3]),
        "infrared": m[4] is not None,
    }


def mode_name(width: int, height: int, fps: int | None, infrared: bool = False) -> str:
    return f"{width}x{height}@{fps}" + ("+ir" if infrared else "")


def request(
    host: str, command: dict[str, Any], *, port: int, timeout_s: float = TIMEOUT_S
) -> dict[str, Any]:
    """명령 하나를 보내고 답을 받는다. port는 원본 포트다 (receiver.PORT)."""
    ctx = zmq.Context.instance()
    req = ctx.socket(zmq.REQ)
    req.setsockopt(zmq.LINGER, 0)
    try:
        req.connect(f"tcp://{host}:{port + CONTROL_OFFSET}")
        req.send(json.dumps(command).encode())
        if not req.poll(int(timeout_s * 1000)):
            raise TimeoutError(f"카메라 파이({host})가 {timeout_s:g} s 안에 답하지 않았다")
        answer = json.loads(req.recv())
        if not isinstance(answer, dict):
            raise ValueError(f"답이 JSON 객체가 아니다: {answer!r}")
        return answer
    finally:
        req.close(0)
