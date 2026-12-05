"""카메라 파이 서비스의 조작 통로 (horibot_camera.control)."""

import json
import threading

import pytest
import zmq

from horibot_camera.control import CONTROL_OFFSET, mode_name, parse_mode, request


def test_parse_mode() -> None:
    assert parse_mode("1280x720@5") == {"width": 1280, "height": 720, "fps": 5, "infrared": False}
    assert parse_mode(" 640x480@30+ir ")["infrared"] is True
    assert mode_name(848, 480, 10) == "848x480@10"
    assert mode_name(1280, 720, 5, True) == "1280x720@5+ir"
    with pytest.raises(ValueError, match="1280x720@5"):
        parse_mode("1280x720")


def test_request_sends_one_json_command_and_reads_the_answer() -> None:
    """명령 하나에 답 하나 (원본 포트 + 2의 REP)."""
    ctx = zmq.Context.instance()
    rep = ctx.socket(zmq.REP)
    port = rep.bind_to_random_port("tcp://127.0.0.1", min_port=20000, max_port=40000)
    seen: list[dict] = []

    def serve() -> None:
        seen.append(json.loads(rep.recv()))
        rep.send(json.dumps({"ok": True, "mode": {"width": 640}}).encode())

    thread = threading.Thread(target=serve)
    thread.start()
    try:
        answer = request("127.0.0.1", {"cmd": "state"}, port=port - CONTROL_OFFSET, timeout_s=5)
    finally:
        thread.join(5)
        rep.close(0)
    assert seen == [{"cmd": "state"}]
    assert answer == {"ok": True, "mode": {"width": 640}}


def test_request_times_out_when_nobody_answers() -> None:
    with pytest.raises(TimeoutError):
        request("127.0.0.1", {"cmd": "state"}, port=1, timeout_s=0.2)
