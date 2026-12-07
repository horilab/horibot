"""버스 시나리오: 조종권과 임대, 정지, 잠금, 사람 확인 (docs/decisions/0050-application-path.md의 7, 12).

로봇 모듈 통합 시험(`crates/robot-module/tests/bus.rs`)이 돌린다. 응용처럼 버스로만 말한다. `부탁 <할 일>`을 쓰면
시험이 그 일(사람 쪽 손님이 조종권을 가져가기 등)을 하고 `됨`을 보낸다.
"""

import argparse
import subprocess
import sys
import time
from pathlib import Path

import zenoh

from horibot_bus import bus
from horibot_bus.robot import Refused, Robot
from horibot_bus.session import open_session


def ask(what: str) -> None:
    print(f"부탁 {what}", flush=True)
    answer = sys.stdin.readline().strip()
    assert answer == "됨", answer


def step(text: str) -> None:
    print(f"단계 {text}", flush=True)


def refused(code: bus.ReplyCode, call) -> bus.BusReply:
    """`call`이 `code`로 거절되어야 한다."""
    try:
        call()
    except Refused as error:
        assert error.reply.code == code, error.reply
        return error.reply
    raise AssertionError(f"{code}로 거절되어야 한다")


def controller(robot: Robot) -> bus.State:
    state = robot.state
    assert state is not None and state.controller is not None
    return state.controller


def unlockable(robot: Robot) -> None:
    """잠금이 걸린 지 1초(버스 시각)가 지날 때까지 기다린다 (컨트롤러가 푸는 조건)."""
    lock = controller(robot).lock
    assert lock is not None
    deadline = time.monotonic() + 30
    while (robot.clock_ms or 0) < lock.since_ms + 1100:
        assert time.monotonic() < deadline, "버스 시각이 가지 않는다"
        time.sleep(0.02)


def unlock(robot: Robot) -> None:
    """잠금이 걸린 지 1초(버스 시각)가 지난 뒤 사람 확인을 넘겨 푼다."""
    unlockable(robot)
    robot.confirm("시나리오 화면")
    robot.wait_state(lambda s: s.controller is not None and s.controller.lock is None, timeout=10)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--router", required=True)
    parser.add_argument("--robot", required=True)
    args = parser.parse_args()
    # 실패해도 세션을 닫는다: 구독을 연 채 끝나면 Zenoh의 콜백 스레드(데몬이 아니다)를 기다리며 끝나지 않는다
    with open_session(args.router) as session:
        run(session, args)
    print("끝", flush=True)


def crash(router: str, robot: Robot, robot_name: str) -> float:
    """닫지 않고 죽은 응용: 주 스레드가 끝나면 신호가 멈춰 1초 뒤 선다. 죽은 뒤 임대가 끊기기까지 [s]."""
    name = "scenario-crash"
    mark = robot.event_count()
    app = Path(__file__).with_name("crashing_app.py")
    command = [sys.executable, "-X", "utf8", str(app), "--router", router, "--robot", robot_name]
    child = subprocess.Popen(
        [*command, "--sender", name],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
    )
    assert child.stdout is not None
    ok = False
    try:
        line = child.stdout.readline().strip()
        assert line == "죽는다", f"죽는 응용이 조종권을 받기 전에 끝났다: {line!r}"
        died = time.monotonic()
        robot.wait_event(
            lambda m: isinstance(m.body, bus.LeaseLostEvent) and m.body.module == name,
            timeout=10,
            since=mark,
        )
        waited = time.monotonic() - died
        ok = True
        return waited
    finally:
        child.kill()  # 프로세스는 끝나지 않고 기다린다 (crashing_app.py)
        _, err = child.communicate()
        if not ok:
            print(err, file=sys.stderr, flush=True)


def run(session: zenoh.Session, args: argparse.Namespace) -> None:
    records: list[bus.RecordMsg] = []

    def on_record(sample) -> None:
        message = bus.RecordMsg.model_validate_json(sample.payload.to_bytes())
        records.append(message)

    recorder = session.declare_subscriber(f"robot/{args.robot}/record", on_record)
    me = "scenario-control"
    with Robot(session, sender=me, robot=args.robot) as robot:
        robot.check(timeout=10)
        robot.wait_state(lambda s: s.connected and s.controller is not None, timeout=60)

        # 조종권 받기: 임대와 컨트롤러의 조종권이 상태에 보인다. 로봇 모듈은 받자마자 임대를 넣어 상태를 내지만, 그
        # 상태에 든 컨트롤러 상태는 컨트롤러가 다음에 낼 때까지 앞의 것이라 둘을 같이 기다린다
        robot.take_control("scenario")
        robot.wait_state(
            lambda s: (
                s.lease is not None
                and s.lease.module == me
                and s.controller is not None
                and s.controller.control is not None
            ),
            timeout=10,
        )
        step("조종권을 받았다")

        # 다른 모듈은 조종권을 받지 못하고, 조종권이 드는 명령도 거절된다
        with Robot(session, sender="scenario-other", robot=args.robot) as other:
            refused(bus.ReplyCode.no_control, lambda: other.take_control("other"))
            refused(
                bus.ReplyCode.no_control,
                lambda: other.command(bus.SetSpeedMsg, bus.SetSpeed(percent=50)),
            )
        robot.command(bus.SetSpeedMsg, bus.SetSpeed(percent=80))
        robot.wait_state(
            lambda s: s.controller is not None and s.controller.speed_percent == 80, 10
        )
        robot.command(bus.SetSpeedMsg, bus.SetSpeed(percent=100))
        step("다른 모듈의 명령은 거절됐다")

        # 돌려주기
        robot.release_control()
        robot.wait_state(lambda s: s.lease is None, timeout=10)
        step("조종권을 돌려줬다")

        # 죽은 응용: 임대 신호가 끊기면 1초 뒤 로봇 모듈이 세우고 놓는다
        dying_name = "scenario-dying"
        dying = Robot(session, sender=dying_name, robot=args.robot)
        dying.take_control("scenario")
        robot.wait_state(lambda s: s.lease is not None and s.lease.module == dying_name, 10)
        time.sleep(0.5)  # 신호가 몇 번 간다
        mark = robot.event_count()
        cut = time.monotonic()
        dying.close()  # 조종권을 돌려주지 않고 신호만 끊긴다
        robot.wait_event(
            lambda m: isinstance(m.body, bus.LeaseLostEvent) and m.body.module == dying_name,
            timeout=10,
            since=mark,
        )
        waited = time.monotonic() - cut
        # 끊김은 마지막 신호부터 1초다: 마지막 신호는 끊기 전 0.2초 안에 갔다
        assert 0.75 <= waited <= 2.5, f"임대가 끊긴 뒤 {waited:.2f} s에 섰다"
        robot.wait_state(
            lambda s: s.lease is None and s.controller is not None and s.controller.control is None,
            timeout=10,
        )
        step(f"임대가 끊긴 뒤 {waited:.2f} s에 세우고 놓았다")

        # 닫지 않고 죽은 응용: 프로세스는 남아도 주 스레드가 끝나면 신호가 멈춘다
        waited = crash(args.router, robot, args.robot)
        assert 0.75 <= waited <= 2.5, f"닫지 않고 죽은 응용의 임대가 {waited:.2f} s에 끊겼다"
        robot.wait_state(
            lambda s: s.lease is None and s.controller is not None and s.controller.control is None,
            timeout=10,
        )
        step(f"닫지 않고 죽은 응용도 {waited:.2f} s에 세우고 놓았다")

        # 정지 키: 잠금을 걸고 세우며 임대가 풀린다. 사람 확인 키로 푼다
        robot.take_control("scenario")
        robot.stop()
        robot.wait_state(
            lambda s: (
                s.lease is None and s.controller is not None and s.controller.lock is not None
            ),
            timeout=10,
        )
        refused(
            bus.ReplyCode.no_control,
            lambda: robot.command(bus.SetSpeedMsg, bus.SetSpeed(percent=90)),
        )
        # 정지 키로 보낸 사람 확인은 넘기지 않는다: 사람 확인은 라우터가 백엔드에만 연 사람 확인 키로만 받는다
        unlockable(robot)
        sneaky = bus.ConfirmMsg.model_validate(
            {"sender": me, "seq": 0, "t": robot.clock_ms or 0, "body": {"by": "응용"}}
        )
        session.put(
            f"robot/{args.robot}/stop", sneaky.model_dump_json(by_alias=True, exclude_none=True)
        )
        time.sleep(1.0)
        assert controller(robot).lock is not None, "정지 키로 온 사람 확인이 잠금을 풀었다"
        unlock(robot)
        step("정지 키로 잠기고, 정지 키로 온 사람 확인은 버리고, 사람 확인으로 풀렸다")

        # 잠금 명령 (조종권 없이)
        robot.lock("시나리오 잠금")
        robot.wait_state(lambda s: s.controller is not None and s.controller.lock is not None, 10)
        unlock(robot)
        step("잠금 명령과 풀기")

        # 사람 쪽이 조종권을 가져가면 임대가 풀리고 잠금이 걸린다
        robot.take_control("scenario")
        robot.wait_state(lambda s: s.lease is not None, timeout=10)
        ask("사람이 조종권 가져가기")
        robot.wait_state(
            lambda s: (
                s.lease is None
                and s.controller is not None
                and s.controller.control is not None
                and s.controller.control.kind == bus.ClientKind.tool
                and s.controller.lock is not None
            ),
            timeout=10,
        )
        ask("사람이 조종권 놓기")
        unlock(robot)
        step("사람 쪽이 가져가자 임대가 풀리고 잠겼다")

        # 묻고 답한 것이 기록 키로 나왔다
        mine = [r for r in records if r.body.request.sender == me]
        kinds = {r.body.request.type for r in mine}
        assert {"take_control", "release_control", "set_speed", "lock"} <= kinds, kinds
        assert all(r.body.key == f"robot/{args.robot}/request" for r in mine)
        others = [r for r in records if r.body.request.sender == "scenario-other"]
        assert others and all(r.body.reply.code == bus.ReplyCode.no_control for r in others)
        step(f"기록 {len(records)}개")
    recorder.undeclare()


if __name__ == "__main__":
    main()
