"""카메라 캘리브레이션 모듈 띄우기 (docs/decisions/0054-camera-calibration-in-operation.md).

    python -m horibot_camera_calibration --store <보관함> [--robot horibot] [--router tcp/127.0.0.1:7447]
        [--namespace <이름 공간>] [--record <판 폴더의 settings/calibration>] [--cameras wrist,cell]

- 보관함은 PC의 폴더다 (git 밖이고 레포를 다시 받아도 남는 자리). 열 때 레포의 처음 값(data/wrist-camera.json)을
  손목 카메라의 묶음으로 넣는다 (이미 있으면 그대로). 묶음은 지우지 않는다.
- `--record`를 주면 그 판에 낸 묶음을 그 폴더에 쓴다. 판 폴더는 띄우개가 넘긴다.
- Ctrl+C나 SIGTERM(윈도에서는 Ctrl+Break도)으로 멈춘다.
"""

from __future__ import annotations

import argparse
import signal
import sys
import threading
from pathlib import Path

from horibot_bus.session import DEFAULT_ROUTER, open_session

from horibot_camera_calibration.module import CAMERAS, CalibrationModule
from horibot_camera_calibration.store import Store


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="카메라 캘리브레이션 모듈 (0054)")
    parser.add_argument("--store", type=Path, required=True, help="값 묶음 보관함 (PC의 폴더)")
    parser.add_argument("--robot", default="horibot", help="짝을 볼 로봇 이름")
    parser.add_argument("--router", default=DEFAULT_ROUTER)
    parser.add_argument("--namespace", default=None)
    parser.add_argument("--record", type=Path, default=None, help="그 판에 낸 묶음을 쓸 폴더")
    parser.add_argument("--cameras", default=",".join(CAMERAS), help="맡는 카메라 (쉼표로)")
    args = parser.parse_args(argv)
    stop = threading.Event()

    def on_signal(*_: object) -> None:
        stop.set()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    if sys.platform == "win32":
        signal.signal(signal.SIGBREAK, on_signal)  # 띄운 쪽이 곱게 끄는 길 (카메라 모듈과 같다)
    store = Store(args.store, robot=args.robot)
    cameras = [c.strip() for c in args.cameras.split(",") if c.strip()]
    with open_session(args.router, namespace=args.namespace) as session:
        with CalibrationModule(
            session, store, robot=args.robot, cameras=cameras, record=args.record
        ) as module:
            for use in module.info().cameras:
                state = "쓸 수 있다" if use.usable else f"쓸 수 없다 ({use.reason})"
                print(
                    f"캘리브레이션 모듈: {use.camera} 묶음 {use.values or '-'}, {state}", flush=True
                )
            while not stop.wait(0.5):
                pass
    print("캘리브레이션 모듈: 멈췄다", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
