"""버스 시나리오: 일어나기와 쉬러 보내기 (docs/decisions/0050-application-path.md의 10).

로봇 모듈 통합 시험(`crates/robot-module/tests/bus.rs`)이 돌린다. 젠가의 13층 탑이 있는 장면에서 응용이 버스로만
팔을 깨우고 쉬게 한다:
- 홈 자세는 탑에 막힌다 (손목 카메라가 탑 자리에 든다, 0050의 배경): 갈 곳을 주지 않은 일어나기는 깨우지 않고
  막혔다고 답한다 (시험의 설치 설정에는 준비 자세가 없어 홈 자세로 간다).
- 준비 자세로 일어나면 쉬는 자세 위에서 장면을 피하는 길로 간다. 쉬러 보내면 쉬는 자세 위까지 장면을 피해 간 뒤
  앉아 토크를 끈다. 이미 쉬고 있으면 바로 끝난다.
"""

import argparse

from horibot_bus import bus
from horibot_bus.robot import Refused, Robot
from horibot_bus.session import open_session

TOWER_XY = [170.0, 180.0]
"""젠가 탑 자리 [mm] (설계 코드 `studies/jenga.py`의 `TOWER`, 셀 좌표계 = 베이스)"""
TOWER_SIZE = [75.0, 75.0, 13 * 18.0]
"""13층 탑을 덮는 상자 [mm]: 블록(75 × 25 × 18 mm) 셋을 층마다 엇갈려 쌓는다"""
READY = [-35.0, 20.0, 140.0, 329.0, 0.0, 0.0]
"""젠가 날의 준비 자세 (0050의 10)"""
DONE = 120.0
"""끝을 기다리는 상한 [s] (벽시계)"""


def step(text: str) -> None:
    print(f"단계 {text}", flush=True)


def phase_is(phase: bus.Phase):
    def match(state: bus.RobotState) -> bool:
        return state.controller is not None and state.controller.phase == phase

    return match


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--router", required=True)
    parser.add_argument("--robot", required=True)
    args = parser.parse_args()
    session = open_session(args.router)
    with Robot(session, sender="scenario-rest", robot=args.robot) as robot:
        robot.check(timeout=10)
        robot.wait_state(phase_is(bus.Phase.off), timeout=60)
        robot.take_control("scenario")
        tower = bus.SceneObject(
            name="탑",
            group="탑",
            margin_mm=5.0,
            pose=bus.Pose(xyz_mm=[*TOWER_XY, TOWER_SIZE[2] / 2], quat_xyzw=[0.0, 0.0, 0.0, 1.0]),
            shape=bus.BoxShape(size_mm=TOWER_SIZE),
        )
        robot.scene_add([tower])

        # 홈 자세는 탑에 막힌다: 갈 곳 없는 일어나기는 깨우지 않는다
        home, why = robot.path(bus.NamedGoal(name="home"), start=bus.NamedGoal(name="rest_above"))
        assert not home.found, home
        try:
            robot.wake()
        except Refused as error:
            assert error.reply.code == bus.ReplyCode.blocked, error.reply
        else:
            raise AssertionError("홈 자세가 탑에 막혀 깨우지 않아야 한다")
        state = robot.state
        assert state is not None and state.controller is not None
        assert state.controller.phase == bus.Phase.off, state.controller.phase
        step(f"홈 자세는 탑에 막혀 깨우지 않았다: {why}")

        # 준비 자세로 일어난다: 쉬는 자세 위에서 장면을 피하는 길로
        robot.wait_done(robot.wake(bus.JointsGoal(q_deg=READY)), DONE)
        awake = robot.wait_state(
            lambda s: (
                s.controller is not None
                and s.controller.motion == bus.Motion.still
                and s.controller.target_deg is not None
                and all(
                    abs(a - b) < 0.01 for a, b in zip(s.controller.target_deg, READY, strict=True)
                )
            ),
            timeout=DONE,
        )
        assert awake.controller is not None and awake.controller.phase == bus.Phase.ready
        step("준비 자세로 일어났다")

        # 쉬러 보낸다: 쉬는 자세 위까지 장면을 피해 간 뒤 앉아 토크를 끈다
        robot.wait_done(robot.rest(), DONE)
        robot.wait_state(phase_is(bus.Phase.off), timeout=10)
        step("쉬는 자세에 앉아 토크를 껐다")

        # 이미 쉬고 있으면 바로 끝난다
        robot.wait_done(robot.rest(), 10)
        robot.release_control()
        step("쉬고 있을 때 쉬러 보내면 바로 끝났다")
    session.close()
    print("끝", flush=True)


if __name__ == "__main__":
    main()
