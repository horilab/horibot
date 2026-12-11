"""버스 시나리오: 이동과 길, 그리퍼, 응용 자세 (docs/decisions/0050-application-path.md의 4, 6, 8, 9).

로봇 모듈 통합 시험(`crates/robot-module/tests/bus.rs`)이 돌린다. 응용처럼 버스로만 말한다. 팔을 깨우는 것만 시험의
사람 쪽 손님에게 부탁한다 (버스의 일어나기는 아직 없다).

- 기준 자세로 푸는 IK (0055): IK 물음의 해는 기준에 가까운 차례이고 첫 해는 지금 자세다. 다른 해를 기준으로 주면 그
  해 하나다. 직선 이동은 기준을 받지 않고, 관절 이동은 기준에 가장 가까운 해로 간다.
- 든 물체의 방향 조건 (0055의 2): 도구 축을 홈의 방향에서 5° 안에 두면 J1만 도는 이동은 지나며 계획에 가장 기운 곳을
  싣고, J4를 20° 돌리는 이동은 그 각과 길의 어디로 막힌다. 길 보기·찾기와 사슬도 막히고, 정밀하게 서기와 같이 주거나
  붙이지 않은 물체를 좌표계로 주면 받지 않는다.
- 장면의 물체에 막힌 관절 이동은 무엇과 몇 mm, 길의 어디로 거절되고, 곧은 길 보기도 막혔다고 답한다. 길 찾기의 경유
  자세로 보내면 끝난다.
- 지킴이 있는 직선은 걸린 까닭을 끝 이벤트에 싣는다 (시뮬레이션 서보의 엔코더 한 칸은 0.088°라, 뒤처짐 기준
  0.001°는 직선을 시작하자마자 걸린다).
- 그리퍼: 연 폭이 끝 이벤트에 오고, 빈손으로 닫으면 못 잡았다고 끝난다. 줄에 이동이 있는 동안은 바로(`queued:
  false`) 움직이지 않고, 줄이 비면 받는다.
- 응용 자세: 제 이름 공간만 넣고 지우고, 길 물음이 그 이름으로 간다.
- 2026-12-06 R1의 두 거절: tower-16 → 준비 자세의 곧은 길은 길 보기도 막혔다고 답하고(로봇 자신은 컨트롤러와 같은
  쓸고 간 손가락으로 본다), 쉬는 자세 선반 쪽으로 내려가는 직선은 버스로 보내도 막힌다.
- 사슬 물음(움직이지 않고 걸음마다 앞 걸음의 끝에서 계획만 받아 장면과 견줌): 상자에 막힌 이동은 같은 짝·거리·자리로
  막히고, 경유 자세 이동은 실제로 돈 계획과 시간·끝 자세가 같고, 직선 둘(위 10 mm, 아래 10 mm)은 시작으로 돌아오고,
  팔이 다른 데 있어도 위 자세에서 시작한 선반 쪽 직선은 컨트롤러의 같은 까닭으로 거절된다.
"""

import argparse
import sys

from horibot_bus import bus
from horibot_bus.robot import NotDone, Refused, Robot
from horibot_bus.session import open_session

HOME = [0.0, 15.0, 110.0, 145.0, 90.0, 0.0]
"""홈 자세 (로봇 설정): 일어나면 여기다 (시험의 설치 설정에는 준비 자세가 없다)"""
MIDDLE = [25.0, 15.0, 110.0, 145.0, 90.0, 0.0]
AWAY = [50.0, 15.0, 110.0, 145.0, 90.0, 0.0]
"""홈에서 J1만 50° 돈 자세: 그 사이 가운데(`MIDDLE`)의 끝점에 상자를 둔다"""
TOP = [21.541, 30.54, 156.029, 263.431, -90.0, -25.459]
"""R1의 위 자세: 2026-12-06 15:41 여기서 30 mm 내려가는 직선을 컨트롤러가 선반 3 mm로 거절했다"""
TOWER16 = [31.864, 73.519, 15.088, 200.91, 94.458, 0.0]
"""R1의 tower-16 보기 자세: 여기서 준비 자세로 곧게 가는 길을 컨트롤러가 거절했다"""
READY = [-35.0, 20.0, 140.0, 329.0, 0.0, 0.0]
"""젠가 날의 준비 자세 (0050의 10)"""
DONE = 60.0
"""끝을 기다리는 상한 [s] (벽시계)"""


def step(text: str) -> None:
    print(f"단계 {text}", flush=True)


def ask(what: str) -> None:
    """시험에 부탁하고 끝나기를 기다린다."""
    print(f"부탁 {what}", flush=True)
    answer = sys.stdin.readline().strip()
    assert answer == "됨", answer


def joints(q: list[float]) -> bus.JointsGoal:
    return bus.JointsGoal(q_deg=q)


def settle(robot: Robot, q: list[float]) -> bus.RobotState:
    """팔이 `q` [°]를 목표로 서 있을 때까지 기다린다."""

    def match(state: bus.RobotState) -> bool:
        arm = state.controller
        return (
            arm is not None
            and arm.motion == bus.Motion.still
            and arm.target_deg is not None
            and all(abs(a - b) < 0.01 for a, b in zip(arm.target_deg, q, strict=True))
        )

    return robot.wait_state(match, timeout=DONE)


def go(robot: Robot, motion: bus.JointMove | bus.LineMove | bus.WaypointsMove) -> bus.MovePlan:
    """이동을 보내고 끝까지 기다린다."""
    request, plan = robot.move(motion)
    robot.wait_done(request, DONE)
    return plan


def chain_move(motion: bus.JointMove | bus.LineMove | bus.WaypointsMove) -> bus.ChainMoveStep:
    """사슬의 이동 걸음 (닿아도 되는 짝과 바꾼 여유 없이)."""
    return bus.ChainMoveStep(motion=motion, touch=[], margins=[], precise=False)


def close(a: list[float], b: list[float]) -> bool:
    """관절 각 [°]이 0.01° 안에서 같다."""
    return all(abs(x - y) < 0.01 for x, y in zip(a, b, strict=True))


def refused(call, code: bus.ReplyCode = bus.ReplyCode.blocked) -> bus.BusReply:
    """받지 않아야 하는 명령 (기본은 막힘): 그 답."""
    try:
        call()
    except Refused as error:
        assert error.reply.code == code, error.reply
        return error.reply
    raise AssertionError(f"{code}여야 한다")


def tool_axis(quat_xyzw: list[float]) -> list[float]:
    """끝점 자세의 사원수 (x, y, z, w) → 도구 축(끝점 z)의 셀 좌표계 방향."""
    x, y, z, w = quat_xyzw
    return [2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--router", required=True)
    parser.add_argument("--robot", required=True)
    args = parser.parse_args()
    session = open_session(args.router)
    with Robot(session, sender="scenario-moves", robot=args.robot) as robot:
        robot.check(timeout=10)
        robot.wait_state(lambda s: s.connected and s.controller is not None, timeout=60)
        ask("팔 깨우기")
        robot.wait_state(
            lambda s: (
                s.controller is not None
                and s.controller.phase == bus.Phase.ready
                and s.controller.control is None
            ),
            timeout=DONE,
        )
        robot.take_control("scenario")
        home = settle(robot, HOME).controller
        assert home is not None and home.tcp is not None
        step("깨웠다")

        # 기준 자세로 푸는 IK (0055, UR의 qnear): 해는 기준에 가까운 차례이고 첫 해는 지금 자세다 (상태의 끝점 자세는
        # 읽은 관절 각으로 셈한 것이라 목표인 홈과는 처진 만큼 다르다). 다른 해를 기준으로 주면 그 해 하나다
        home_xyz, home_quat = home.tcp.xyz_mm, home.tcp.quat_xyzw
        read = [v for v in home.q_deg if v is not None]
        assert len(read) == 6, home.q_deg
        solutions = robot.ik(bus.Pose(xyz_mm=home_xyz, quat_xyzw=home_quat), every=True)
        assert len(solutions) >= 2 and close(solutions[0], read), (solutions, read)
        other = solutions[1]
        only = robot.ik(bus.Pose(xyz_mm=home_xyz, quat_xyzw=home_quat), near_deg=other)
        assert len(only) == 1 and close(only[0], other), only
        step(
            f"IK 해 {len(solutions)}개, 둘째 해를 기준으로 주면 그 해: {[round(v, 1) for v in other]}"
        )
        # FK는 IK와 같은 기구학이다: 해마다 물은 끝점 자세로 돌아온다 (jenga가 표의 자세를 탑을 따라 옮길 때 쓴다)
        for q in solutions:
            back = robot.fk(q)
            assert max(abs(a - b) for a, b in zip(back.xyz_mm, home_xyz, strict=True)) < 1e-3, back
            dot = abs(sum(a * b for a, b in zip(back.quat_xyzw, home_quat, strict=True)))
            assert dot > 1.0 - 1e-9, (back, home_quat)
        step(f"FK: IK 해 {len(solutions)}개가 다 물은 끝점 자세로 돌아온다")

        # 상자: 홈과 AWAY 사이 가운데 자세의 끝점 (셀 좌표계)
        go(robot, bus.JointMove(to=joints(MIDDLE)))
        tcp = settle(robot, MIDDLE).controller
        assert tcp is not None and tcp.tcp is not None
        center = tcp.tcp.xyz_mm
        # 직선 이동은 기준 자세를 받지 않는다 (출발한 꼴을 지키며 푼다)
        try:
            robot.move(
                bus.LineMove(to=bus.PoseGoal(xyz_mm=home_xyz, quat_xyzw=home_quat, near_deg=HOME))
            )
        except Refused as error:
            assert error.reply.code == bus.ReplyCode.bad_value, error.reply
        else:
            raise AssertionError("직선 이동은 기준 자세를 받지 않는다")
        # 관절 이동은 기준 자세에 가장 가까운 해로 간다: 홈에서 읽은 끝점 자세에 홈을 기준으로 주면 그 첫 해다
        go(
            robot,
            bus.JointMove(to=bus.PoseGoal(xyz_mm=home_xyz, quat_xyzw=home_quat, near_deg=HOME)),
        )
        settle(robot, solutions[0])
        go(robot, bus.JointMove(to=joints(HOME)))
        settle(robot, HOME)

        # 든 물체의 방향 조건 (0055의 2): 도구 축을 홈에서 읽은 방향에서 5° 안에 둔다. 홈은 도구가 아래를 보는 자세라
        # J1만 돌면 지키고, J4를 20° 돌리면 도구 축이 그만큼 기운다
        keep = bus.Keep(axis=[0.0, 0.0, 1.0], toward=tool_axis(home_quat), max_deg=5.0)
        turned = [HOME[0] + 30.0, *HOME[1:]]
        tipped = [*HOME[:3], HOME[3] + 20.0, *HOME[4:]]
        request, kept = robot.move(bus.JointMove(to=joints(turned)), keep=keep)
        robot.wait_done(request, DONE)
        settle(robot, turned)
        assert kept.tilt is not None and kept.tilt.angle_deg <= keep.max_deg, kept
        go(robot, bus.JointMove(to=joints(HOME)))
        settle(robot, HOME)
        reply = refused(lambda: robot.move(bus.JointMove(to=joints(tipped)), keep=keep))
        tilt = reply.tilt
        assert reply.blocked is None and tilt is not None, reply
        assert tilt.angle_deg > keep.max_deg and tilt.along > 0.99, tilt
        view, why = robot.path(joints(tipped), search=False, keep=keep)
        assert not view.found and view.tilt is not None and why is not None, view
        sought, why = robot.path(joints(tipped), keep=keep)
        assert not sought.found and why is not None and "방향 조건" in why, (sought, why)
        step_keep = bus.ChainMoveStep(
            motion=bus.JointMove(to=joints(tipped)), touch=[], margins=[], precise=False, keep=keep
        )
        ahead = robot.chain([step_keep])
        assert not ahead.passed and ahead.steps[0].tilt is not None, ahead
        assert ahead.steps[0].tilt.angle_deg == tilt.angle_deg, (ahead, tilt)
        both = refused(
            lambda: robot.move(bus.JointMove(to=joints(turned)), precise=True, keep=keep),
            bus.ReplyCode.bad_value,
        )
        assert both.detail is not None and "같이 받지 않는다" in both.detail, both
        loose = keep.model_copy(update={"frame": "없는 물체"})
        refused(
            lambda: robot.move(bus.JointMove(to=joints(turned)), keep=loose),
            bus.ReplyCode.bad_value,
        )
        step(
            f"방향 조건: J1 30°는 {kept.tilt.angle_deg:.2f}°로 지났고, J4 20°는 {tilt.angle_deg:.1f}°"
            f"(길의 {tilt.along:.0%})로 막혔다. 길 물음·사슬도 막혔다"
        )

        box = bus.SceneObject(
            name="상자",
            margin_mm=5.0,
            pose=bus.Pose(xyz_mm=center, quat_xyzw=[0.0, 0.0, 0.0, 1.0]),
            shape=bus.BoxShape(size_mm=[40.0, 40.0, 40.0]),
        )
        robot.scene_add([box])

        # 곧은 관절 이동은 상자에 막힌다: 무엇과 몇 mm, 길의 어디
        reply = refused(lambda: robot.move(bus.JointMove(to=joints(AWAY))))
        blocked = reply.blocked
        assert blocked is not None and blocked.other == "상자", reply
        assert 0.0 < blocked.along < 0.5 and blocked.distance_mm < blocked.margin_mm, blocked
        assert 0.0 < blocked.q_deg[0] < MIDDLE[0], blocked
        step(
            f"상자에 막혔다: {blocked.arm} ↔ {blocked.other} {blocked.distance_mm:.1f} mm "
            f"(여유 {blocked.margin_mm:.0f}), 길의 {blocked.along:.0%}"
        )
        view, why = robot.path(joints(AWAY), search=False)
        assert not view.found and view.blocked is not None and view.blocked.other == "상자", view
        assert why is not None
        step(f"곧은 길 보기도 막혔다: {why}")

        # 사슬 물음: 같은 이동을 움직이지 않고 물으면 같은 짝과 거리, 같은 자리에서 막힌다
        chain = robot.chain([chain_move(bus.JointMove(to=joints(AWAY)))])
        assert not chain.passed and len(chain.steps) == 1, chain
        seen = chain.steps[0].blocked
        assert seen is not None and (seen.arm, seen.other) == (blocked.arm, blocked.other), chain
        assert seen.distance_mm == blocked.distance_mm and seen.along == blocked.along, (
            seen,
            blocked,
        )
        assert seen.q_deg == blocked.q_deg, (seen, blocked)
        step(f"사슬 물음도 같은 곳에서 막혔다: {seen.arm} ↔ {seen.other} {seen.distance_mm:.2f} mm")

        # 길 찾기의 경유 자세로 가면 끝난다. 사슬로 먼저 물은 답(시간, 끝 자세)이 실제로 돈 계획과 같다
        found, _ = robot.path(joints(AWAY))
        assert found.found and not found.direct, found
        assert all(abs(a - b) < 1e-3 for a, b in zip(found.waypoints_deg[-1], AWAY, strict=True))
        ahead = robot.chain([chain_move(bus.WaypointsMove(q_deg=found.waypoints_deg))])
        assert ahead.passed and ahead.steps[0].end_deg is not None, ahead
        plan = go(robot, bus.WaypointsMove(q_deg=found.waypoints_deg))
        settle(robot, AWAY)
        assert ahead.steps[0].duration_s == plan.duration_s, (ahead, plan)
        assert all(abs(a - b) < 1e-3 for a, b in zip(ahead.steps[0].end_deg, AWAY, strict=True))
        assert plan.nearest is not None
        step(
            f"경유 자세 {len(found.waypoints_deg) - 1}개로 비켜 갔다 "
            f"(가장 빠듯: {plan.nearest.arm} ↔ {plan.nearest.other} {plan.nearest.slack_mm:.1f} mm)"
        )
        robot.scene_remove(["상자"])

        # 지킴이 있는 직선: 걸린 까닭이 끝 이벤트에 온다
        guard = bus.Guard(lag_deg=0.001, then=bus.GuardHold())
        up = bus.OffsetGoal(frame=bus.OffsetFrame.cell, offset_mm=[0.0, 0.0, 10.0])
        request, _ = robot.move(bus.LineMove(to=up, speed_mm_s=10.0, guard=guard))
        done = robot.wait_done(request, DONE)
        assert done.guard is not None and done.guard.cause == bus.GuardCause.lag, done
        step(f"지킴이에 걸렸다: J{done.guard.joint} 뒤처짐 {done.guard.value:.3f}°")

        # 그리퍼: 연 폭이 끝에 오고, 빈손으로 닫으면 못 잡는다
        opened = robot.wait_done(
            robot.gripper(bus.GripperOpenCmd(width_mm=30.0, queued=True)), DONE
        )
        assert opened.grip is not None and not opened.grip.grasped, opened
        assert abs(opened.grip.width_mm - 30.0) < 2.0, opened
        grasp = robot.gripper(bus.GripperGraspCmd(width_mm=2.0, outward=False, queued=True))
        try:
            robot.wait_done(grasp, DONE)
        except NotDone as error:
            assert isinstance(error.event, bus.RequestFailedEvent), error.event
            assert "못 잡았다" in error.event.detail, error.event
        else:
            raise AssertionError("빈손으로 닫으면 못 잡아야 한다")
        step(f"그리퍼: {opened.grip.width_mm:.1f} mm로 열었고, 빈손으로 닫으니 못 잡았다")

        # 줄에 이동이 있는 동안은 그리퍼를 바로 움직이지 않는다 (그 이동은 지금 폭으로 검사했다). 줄이 비면 받는다
        request, _ = robot.move(bus.JointMove(to=bus.NamedGoal(name="home")))
        try:
            robot.gripper(bus.GripperOpenCmd(width_mm=20.0, queued=False))
        except Refused as error:
            assert error.reply.code == bus.ReplyCode.bad_state, error.reply
        else:
            raise AssertionError("줄에 이동이 있으면 바로 움직이는 그리퍼는 받지 않아야 한다")
        robot.wait_done(request, DONE)
        settle(robot, HOME)
        now = robot.wait_done(robot.gripper(bus.GripperOpenCmd(width_mm=20.0, queued=False)), DONE)
        assert now.grip is not None and abs(now.grip.width_mm - 20.0) < 2.0, now
        step("줄에 이동이 있는 동안 바로 움직이는 그리퍼는 거절했고, 줄이 비자 받았다")

        # 응용 자세: 제 이름 공간만
        kept = robot.pose_set("scenario/대기")
        assert kept.name == "scenario/대기" and not kept.common, kept
        try:
            robot.pose_set("jenga/남의 것")
        except Refused as error:
            assert error.reply.code == bus.ReplyCode.bad_value, error.reply
        else:
            raise AssertionError("다른 응용의 이름 공간은 받지 않아야 한다")
        assert [p.name for p in robot.poses("scenario")] == ["scenario/대기"]
        back, _ = robot.path(bus.NamedGoal(name="scenario/대기"), start=bus.NamedGoal(name="home"))
        assert back.found, back
        robot.pose_delete("scenario/대기")
        assert robot.poses("scenario") == []
        step("응용 자세를 넣고 길을 물은 뒤 지웠다")

        # R1의 거절 1: tower-16 → 준비 자세의 곧은 길은 막히고, 찾으면 비켜 간다 (`found`는 `direct`가 아니다)
        straight, why = robot.path(joints(READY), start=joints(TOWER16), search=False)
        assert not straight.found and straight.blocked is not None, straight
        around, _ = robot.path(joints(READY), start=joints(TOWER16))
        assert around.found and not around.direct, around
        step(
            f"tower-16 → 준비 자세: 곧은 길은 {straight.blocked.arm} ↔ {straight.blocked.other} "
            f"{straight.blocked.distance_mm:.1f} mm에 막히고, 찾은 길은 경유 자세 {len(around.waypoints_deg) - 1}개"
        )

        # 사슬: 직선 둘(위 10 mm → 아래 10 mm)은 앞 걸음의 끝에서 옮겨 시작으로 돌아온다 (팔은 홈 자세에 서 있다)
        up10 = bus.OffsetGoal(frame=bus.OffsetFrame.cell, offset_mm=[0.0, 0.0, 10.0])
        down10 = bus.OffsetGoal(frame=bus.OffsetFrame.cell, offset_mm=[0.0, 0.0, -10.0])
        there_and_back = robot.chain(
            [chain_move(bus.LineMove(to=up10)), chain_move(bus.LineMove(to=down10))],
            start=joints(HOME),
        )
        assert there_and_back.passed and len(there_and_back.steps) == 2, there_and_back
        back_deg = there_and_back.steps[1].end_deg
        assert back_deg is not None and all(
            abs(a - b) < 0.05 for a, b in zip(back_deg, HOME, strict=True)
        )
        step("사슬: 위 10 mm, 아래 10 mm 직선이 시작으로 돌아왔다")

        # R1의 거절 2: 위 자세에서 선반 쪽으로 30 mm 내려가는 직선은 버스로 보내도 막힌다. 사슬은 팔이 다른 데(홈 자세)
        # 있어도 위 자세에서 시작해 컨트롤러의 같은 까닭으로 거절한다
        down = bus.OffsetGoal(frame=bus.OffsetFrame.cell, offset_mm=[0.0, 0.0, -30.0])
        early = robot.chain([chain_move(bus.LineMove(to=down))], start=joints(TOP))
        assert not early.passed and early.steps[0].refused is not None, early
        to_top, _ = robot.path(joints(TOP))
        assert to_top.found, to_top
        go(robot, bus.WaypointsMove(q_deg=to_top.waypoints_deg))
        settle(robot, TOP)
        reply = refused(lambda: robot.move(bus.LineMove(to=down)))
        assert reply.detail is not None and reply.detail in early.steps[0].refused, (reply, early)
        step(f"선반 쪽 직선은 막혔다 (사슬도 같은 까닭): {reply.detail}")

        robot.release_control()
    session.close()
    print("끝", flush=True)


if __name__ == "__main__":
    main()
