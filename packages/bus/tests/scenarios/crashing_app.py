"""버스 시나리오 control.py가 띄우는 죽는 응용 (docs/decisions/0050-application-path.md의 12): 조종권을 받고,
`Robot`과 세션을 닫지 않은 채 주 스레드가 예외로 끝난다. 프로세스는 Zenoh의 콜백 스레드(데몬이 아니다)를 기다리며
끝나지 않으니 띄운 쪽이 끈다.
"""

import argparse

from horibot_bus.robot import Robot
from horibot_bus.session import open_session


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--router", required=True)
    parser.add_argument("--robot", required=True)
    parser.add_argument("--sender", required=True)
    args = parser.parse_args()
    session = open_session(args.router)
    robot = Robot(session, sender=args.sender, robot=args.robot)
    robot.take_control("scenario")
    robot.wait_state(lambda s: s.lease is not None and s.lease.module == args.sender, timeout=30)
    print("죽는다", flush=True)
    raise RuntimeError("일부러 죽는다 (Robot과 세션을 닫지 않는다)")


if __name__ == "__main__":
    main()
