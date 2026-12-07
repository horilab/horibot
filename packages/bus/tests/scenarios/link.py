"""버스 시나리오: 바탕 (docs/decisions/0050-application-path.md의 2, 11).

로봇 모듈 통합 시험(`crates/robot-module/tests/bus.rs`)이 시뮬레이션 컨트롤러, 라우터, 로봇 모듈을 띄운 뒤 돌린다.
응용처럼 버스로만 말한다: 판 맞추기, 로봇 정보, 셀 좌표계의 상태, 시뮬레이션 시각의 셀 시계, 컨트롤러가 끊겼다 다시
뜨면 끊김과 다시 붙음 이벤트, 끊긴 동안 누른 정지 키는 다시 붙으면 잠금으로 건다. `부탁 <할 일>`을 쓰면 시험이 그
일을 하고 `됨`을 보낸다.
"""

import argparse
import sys
import time

from horibot_bus import bus
from horibot_bus.robot import Robot
from horibot_bus.session import open_session


def ask(what: str) -> None:
    """시험에 부탁하고 끝나기를 기다린다."""
    print(f"부탁 {what}", flush=True)
    answer = sys.stdin.readline().strip()
    assert answer == "됨", answer


def is_link(connected: bool):
    def match(message: bus.RobotEventMsg) -> bool:
        event = message.body
        return isinstance(event, bus.ControllerLinkEvent) and event.connected == connected

    return match


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--router", required=True)
    parser.add_argument("--robot", required=True)
    args = parser.parse_args()
    session = open_session(args.router)
    with Robot(session, sender="scenario-link", robot=args.robot) as robot:
        # 판 맞추기: 로봇 모듈이 이 패키지와 같은 판이다
        info = robot.check(timeout=10)
        assert info.robot == args.robot, info
        print("단계 판을 맞췄다", flush=True)

        # 컨트롤러에 붙으면 상태가 온다: 셀 좌표계의 끝점이 있다
        state = robot.wait_state(lambda s: s.connected and s.controller is not None, timeout=60)
        assert state.controller is not None and state.controller.tcp is not None
        assert state.lease is None
        assert len(state.scene) == 8
        info = robot.info()
        assert info.connected and info.controller is not None, info
        assert info.controller.backend == bus.Backend.sim
        assert {"rest", "rest_above", "home"} <= set(info.controller.poses)
        print(f"단계 붙었다: {info.controller.controller}", flush=True)

        # 셀 시계는 시뮬레이션 시각으로 간다 (상태마다)
        deadline = time.monotonic() + 30
        while robot.clock_ms is None:
            assert time.monotonic() < deadline, "셀 시계가 오지 않는다"
            time.sleep(0.05)
        first = robot.clock_ms
        while robot.clock_ms is not None and robot.clock_ms < first + 200:
            assert time.monotonic() < deadline, "셀 시계가 가지 않는다"
            time.sleep(0.05)
        print(f"단계 셀 시계 {first} → {robot.clock_ms} ms", flush=True)

        # 컨트롤러가 끊기면 이벤트, 상태와 정보에 보인다
        mark = robot.event_count()
        ask("컨트롤러 끊기")
        robot.wait_event(is_link(False), timeout=20, since=mark)
        robot.wait_state(lambda s: not s.connected, timeout=10)
        assert not robot.info().connected
        print("단계 끊김을 봤다", flush=True)

        # 끊긴 동안 정지 키를 누른다: 컨트롤러에 닿지 못해 적어 둔다
        robot.stop()

        # 다시 뜨면 다시 붙고, 끊긴 동안 누른 정지 키로 잠금부터 건다
        ask("컨트롤러 띄우기")
        robot.wait_event(is_link(True), timeout=60, since=mark)
        robot.wait_state(lambda s: s.connected, timeout=20)
        assert robot.info().connected
        locked = robot.wait_state(
            lambda s: s.controller is not None and s.controller.lock is not None, timeout=20
        )
        assert locked.controller is not None and locked.controller.lock is not None
        assert "정지 키" in locked.controller.lock.reason, locked.controller.lock
        print("단계 다시 붙었고, 끊긴 동안 누른 정지 키로 잠갔다", flush=True)
    session.close()
    print("끝", flush=True)


if __name__ == "__main__":
    main()
