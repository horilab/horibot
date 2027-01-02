"""D405 조작: 카메라 파이 서비스의 조작 통로(horibot_camera.control, docs/decisions/0039-camera-stream.md)에 명령을 보낸다.

uv run tools/d405_control.py [--host hori2.local] [--port 5555] state
uv run tools/d405_control.py lock                         # 지금 장의 노출·게인·화이트밸런스로 고정
uv run tools/d405_control.py auto                         # 자동 노출·화이트밸런스로
uv run tools/d405_control.py exposure <µs> <게인> [--white-balance <K>]
uv run tools/d405_control.py mode <폭>x<높이>@<초당 장>[+ir]   # 예: 1280x720@5, 640x480@30, 1280x720@5+ir
uv run tools/d405_control.py near <칸>                    # 가까이 재기: 시차 옮기기 (640x480에서 30 ~ 50이면 60 mm부터), 0이면 처음 값

- lock은 영상을 받는 쪽(tools/d405_view.py 등)이 붙어 카메라가 켜져 있어야 한다. 고정한 노출과 바꾼 모드는 서비스를
  다시 띄우면(파이를 다시 켜면) 처음 값으로 돌아간다.
- near도 카메라가 켜져 있어야 한다. 카메라를 다시 여느라 2 ~ 3초 끊기고, 켜진 동안만 이어진다 (받는 쪽이 다 떨어져
  카메라가 꺼지면 처음 값이다). 먼 것은 읽히지 않으므로 다 보면 near 0으로 돌려놓는다.
- 답(JSON)을 찍는다. 카메라 파이가 오류로 답하면 끝 값이 1이다.
"""

from __future__ import annotations

import argparse
import json
import sys
from typing import Any

from horibot_camera.control import parse_mode, request
from horibot_camera.receiver import PORT


def command_of(args: argparse.Namespace) -> dict[str, Any]:
    if args.action == "state":
        return {"cmd": "state"}
    if args.action == "lock":
        return {"cmd": "exposure", "lock": True}
    if args.action == "auto":
        return {"cmd": "exposure", "auto": True}
    if args.action == "exposure":
        out: dict[str, Any] = {"cmd": "exposure", "exposure_us": args.us, "gain": args.gain}
        if args.white_balance is not None:
            out["white_balance"] = args.white_balance
        return out
    if args.action == "near":
        return {"cmd": "disparity", "shift": args.shift}
    return {"cmd": "mode", **parse_mode(args.mode)}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="D405 조작 (카메라 파이 서비스의 조작 통로)")
    parser.add_argument("--host", default="hori2.local", help="카메라 파이")
    parser.add_argument("--port", type=int, default=PORT, help="원본 포트 (조작 통로는 + 2)")
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("state", help="모드, 노출, 외부 값, 옵션")
    sub.add_parser("lock", help="지금 장의 노출로 고정")
    sub.add_parser("auto", help="자동 노출로")
    p = sub.add_parser("exposure", help="준 값으로 노출 고정")
    p.add_argument("us", type=float, help="노출 [µs]")
    p.add_argument("gain", type=float, help="게인 (16 ~ 248)")
    p.add_argument("--white-balance", type=float, default=None, help="화이트밸런스 [K]")
    p = sub.add_parser("mode", help="카메라를 그 모드로 다시 연다")
    p.add_argument(
        "mode",
        help="1280x720@5, 848x480@10, 640x480@30, 끝에 +ir이면 왼쪽 눈 영상(라이브러리 이름 infrared)도",
    )
    p = sub.add_parser("near", help="가까이 재기: 시차 옮기기 (먼 것의 깊이는 틀려진다)")
    p.add_argument("shift", type=int, help="0 ~ 127 (0이 처음 값)")
    args = parser.parse_args(argv)
    try:
        command = command_of(args)
    except ValueError as error:
        parser.error(str(error))
    answer = request(args.host, command, port=args.port)
    print(json.dumps(answer, ensure_ascii=False, indent=1))
    return 0 if answer.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
