"""버스 시나리오: 장면 (docs/decisions/0050-application-path.md의 5).

로봇 모듈 통합 시험(`crates/robot-module/tests/bus.rs`)이 돌린다. 응용처럼 버스로만 말한다: 넣기·바꾸기·옮기기·
묶음 바꾸기·빼기, 틀린 물체와 임대 없는 모듈은 거절, 붙이기(컨트롤러의 든 짐)와 떼기, 비우기, 장면 키와 상태의 지문.
"""

import argparse

import zenoh

from horibot_bus import bus
from horibot_bus.robot import Refused, Robot
from horibot_bus.session import open_session


def step(text: str) -> None:
    print(f"단계 {text}", flush=True)


def block(name: str, x: float, group: str | None = "탑", margin: float = 2.0) -> bus.SceneObject:
    """셀 좌표계 (x, 400, 9) mm에 누운 블록."""
    return bus.SceneObject(
        name=name,
        group=group,
        margin_mm=margin,
        pose=bus.Pose(xyz_mm=[x, 400.0, 9.0], quat_xyzw=[0.0, 0.0, 0.0, 1.0]),
        shape=bus.BoxShape(size_mm=[75.0, 25.0, 18.0]),
    )


def refused(code: bus.ReplyCode, call) -> None:
    try:
        call()
    except Refused as error:
        assert error.reply.code == code, error.reply
        return
    raise AssertionError(f"{code}로 거절되어야 한다")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--router", required=True)
    parser.add_argument("--robot", required=True)
    args = parser.parse_args()
    # 실패해도 세션을 닫는다: 구독을 연 채 끝나면 Zenoh의 콜백 스레드(데몬이 아니다)를 기다리며 끝나지 않는다
    with open_session(args.router) as session:
        run(session, args)
    print("끝", flush=True)


def run(session: zenoh.Session, args: argparse.Namespace) -> None:
    published: list[bus.SceneState] = []

    def on_scene(sample) -> None:
        published.append(bus.SceneMsg.model_validate_json(sample.payload.to_bytes()).body)

    watcher = session.declare_subscriber("cell/scene/state", on_scene)
    with Robot(session, sender="scenario-scene", robot=args.robot) as robot:
        robot.check(timeout=10)
        robot.wait_state(lambda s: s.connected and s.controller is not None, timeout=60)
        empty = robot.scene()
        assert empty.objects == [] and empty.attached == []

        # 임대가 없으면 바꾸지 못한다
        refused(bus.ReplyCode.no_control, lambda: robot.scene_add([block("a", 0.0)]))
        robot.take_control("scenario")

        # 넣기: 지문이 바뀌고 장면 키와 상태에 보인다
        first = robot.scene_add([block("a", 0.0), block("b", 100.0), block("c", 300.0, group=None)])
        assert first != empty.fingerprint
        robot.wait_state(lambda s: s.scene == first, timeout=10)
        scene = robot.scene()
        assert [o.name for o in scene.objects] == ["a", "b", "c"] and scene.fingerprint == first
        assert published and published[-1].fingerprint == first
        step("넣었다")

        # 틀린 물체는 아무것도 바꾸지 않는다
        refused(bus.ReplyCode.bad_value, lambda: robot.scene_add([block("책상", 0.0)]))
        refused(bus.ReplyCode.bad_value, lambda: robot.scene_add([block("d", 0.0, margin=-1.0)]))
        refused(bus.ReplyCode.bad_value, lambda: robot.scene_remove(["없는 것"]))
        assert robot.scene().fingerprint == first
        step("틀린 것은 거절했다")

        # 옮기기, 묶음 바꾸기, 묶음으로 빼기
        # (아래에서 손에 붙인다: 쉬는 팔의 손에서 500 mm 안이어야 한다)
        moved = bus.Pose(xyz_mm=[50.0, 200.0, 9.0], quat_xyzw=[0.0, 0.0, 0.0, 1.0])
        robot.scene_move("c", moved)
        robot.scene_group("탑", [block("t1", 0.0, group=None), block("t2", 25.0, group=None)])
        names = sorted(o.name for o in robot.scene().objects)
        assert names == ["c", "t1", "t2"], names
        robot.scene_remove(["탑"])
        assert [o.name for o in robot.scene().objects] == ["c"]
        step("옮기고 묶음을 바꾸고 뺐다")

        # 붙이기: 무게가 컨트롤러의 든 짐으로 간다. 떼면 지워진다
        robot.scene_attach("c", 12.0)
        robot.wait_state(
            lambda s: (
                s.controller is not None
                and s.controller.payload is not None
                and abs(s.controller.payload.mass_g - 12.0) < 1e-6
            ),
            timeout=10,
        )
        held = robot.scene()
        assert [a.name for a in held.attached] == ["c"]
        refused(bus.ReplyCode.bad_value, lambda: robot.scene_move("c", moved))
        refused(bus.ReplyCode.bad_value, lambda: robot.scene_attach("c", 12.0))
        robot.scene_detach("c")
        robot.wait_state(
            lambda s: s.controller is not None and s.controller.payload is None, timeout=10
        )
        after = robot.scene()
        assert after.attached == [] and [o.name for o in after.objects] == ["c"]
        step("붙였다 뗐다")

        # 비우기
        cleared = robot.scene_clear()
        assert cleared == empty.fingerprint
        assert robot.scene().objects == []
        robot.release_control()
        step(f"비웠다 (장면 키로 {len(published)}번 냈다)")
    watcher.undeclare()


if __name__ == "__main__":
    main()
