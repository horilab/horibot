"""젠가 블록과 젠가 자세 검토: 블록이 뽑히는 형상인지, 홈이 손가락 끝에 맞는지, 미는 자세의 기하가 맞는지."""

from __future__ import annotations

import numpy as np
import pytest

from horibot_design.parts import gauge_stand as gs
from horibot_design.parts import gripper as gp
from horibot_design.parts import jenga as jb
from horibot_design.printcheck import air_walls, mid_layer_levels, overhangs, wall_settings
from horibot_design.statics import frame_poses
from horibot_design.studies import jenga as jg
from horibot_design.studies.packaging import DEG, MM


@pytest.mark.slow
def test_blocks_print_flat_without_support() -> None:
    printed = jb.printed()
    assert set(jb.LABELS) == set(printed)
    for name, (shape, up, color, preset, _n) in printed.items():
        assert shape.is_valid and len(shape.solids()) == 1, name
        over = overhangs(shape, up)
        assert over.flat < 1.0, (name, over.flat)  # 수평으로 걸치는 면이 없다
        assert not mid_layer_levels(shape, up), name
        assert not [a for a in air_walls(shape, up, wall_settings(preset)) if a.blocking], name
        assert color == "white" and preset in ("strength", "standard")
    # 시험 블록 첫 출력분: 두 프리셋 여섯 개씩, 얇은 것과 세로 홈 하나씩. 검정 조각 구멍 블록은 뽑지 않는다
    assert {name: v[3:] for name, v in printed.items()} == {
        "jenga_block_strength": ("strength", 6),
        "jenga_block_standard": ("standard", 6),
        "jenga_block_thin": ("strength", 1),
        "jenga_block_grooves": ("strength", 1),
    }
    assert set(jb.candidates()) == {"jenga_block_holes"}


def test_block_outline_and_thin_block() -> None:
    bb = jb.block().bounding_box()
    assert (bb.size.X, bb.size.Y, bb.size.Z) == pytest.approx((75.0, 25.0, 18.0), abs=1e-6)
    assert jb.block(jb.THIN).bounding_box().size.Z == pytest.approx(17.8, abs=1e-6)
    # 한 층 얇은 블록도 수평면이 층 경계에 있다
    assert round(jb.THIN / 0.2) * 0.2 == pytest.approx(jb.THIN)


@pytest.mark.slow
def test_groove_fits_the_finger_tips() -> None:
    fit = jb.fit()
    assert fit["닫은 손가락 끝과 홈 사이"] > 2.0
    assert fit["잡았을 때 손가락 끝과 블록 사이 (닿는다)"] < 0.02
    assert fit["0.3 mm 더 벌리면 겹치는 부피 [mm³]"] > 0.1  # 턱이 경사에 걸린다
    assert fit["잡았을 때 손가락 목과 입구 사이"] > 0.05
    assert fit["홈 옆벽"] >= 5.0 and fit["홈 밑의 살"] >= 6.0
    assert 2 * jb.grasp_x() < gp.OPEN_MAX
    room = jb.insert_room()
    assert room["길이 쪽 [mm]"] >= 2.0 and room["폭 쪽 [mm]"] >= 2.0


def test_push_pose_puts_the_finger_in_the_block_slot() -> None:
    """미는 자세: 미는 손가락의 줄기 가운데가 블록의 가운데 선 위에 있고, 손가락의 폭 13 mm가 세로로 선다."""
    t = jg.TOWER
    h = jg.arm(jg.OPEN_PUSH, 0.0)
    for layer, i, sign, side in ((4, 0, 1, 1), (9, 1, -1, -1), (14, -1, 1, -1)):
        d = sign * t.axis(layer)
        for depth, T in zip(
            (-jg.STANDOFF, 0.0, jg.PUSH_DEPTH / 2, jg.PUSH_DEPTH),
            jg.push_poses(t, layer, i, sign, side),
            strict=True,
        ):
            rot, origin = T[:3, :3], T[:3, 3] / MM
            tip = origin + rot @ np.array([jg.OPEN_PUSH / 2 + gp.SHANK_U / 2, 0.0, gp.H_TIP])
            want = t.block(layer, i) - d * jg.BLOCK_L / 2 + d * depth
            assert tip == pytest.approx(want, abs=1e-6)
            assert rot[:, 2] == pytest.approx(d, abs=1e-9)  # 도구 축이 미는 방향
            assert abs(rot[2, 1]) == pytest.approx(1.0, abs=1e-9)  # 손가락의 폭 방향이 세로
            # 다른 손가락은 탑 밖에 있다
            other = origin + rot @ np.array([-(jg.OPEN_PUSH / 2 + gp.SHANK_U / 2), 0.0, gp.H_TIP])
            across = abs(float((other - t.center) @ t.across(layer)))
            assert across - gp.SHANK_U / 2 > jg.BLOCK_L / 2 + 2.0
    assert h.robot.lower[3] == pytest.approx(20 * DEG)


def test_flange_pose_matches_the_arm_model_tool_frame() -> None:
    """flange_pose의 도구 좌표가 팔 모델의 도구 좌표(ur_arm.TOOL_ROT)와 같다: 도구 끝점이 준 자리에 온다."""
    h = jg.arm(jg.OPEN_GROOVE, 0.0)
    T = jg.pick_pose(200.0, -100.0, 30 * DEG)
    sols = h.ik.solve(T)
    assert len(sols) > 0
    flange = frame_poses(h.robot, sols[0])[-1]
    tcp = flange[:3, 3] + flange[:3, 2] * gp.H_TCP * MM
    assert tcp / MM == pytest.approx((200.0, -100.0, jg.BLOCK_T - jg.GROOVE_DEPTH), abs=1e-4)
    assert flange[:3, 2] == pytest.approx((0.0, 0.0, -1.0), abs=1e-6)


def test_blocked_rules() -> None:
    from horibot_design.studies.packaging import Hit

    assert jg.blocked([Hit("도구", "탑", 0.0005)]) is not None  # 탑과 2 mm 안
    assert jg.blocked([Hit("도구", "탑", 0.0005)], ("도구",)) is None  # 미는 손가락은 닿기 전까지
    assert jg.blocked([Hit("도구", "탑", -0.001)], ("도구",)) is not None
    assert jg.blocked([Hit("아래팔", "책상 여유", 0.001)]) is not None
    assert jg.blocked([Hit("J4 집", "J5 집", 0.001)]) is None  # 팔의 부품끼리는 겹칠 때만


@pytest.mark.slow
def test_chosen_tower_spot_removes_a_middle_block_and_stacks() -> None:
    """고른 탑 자리에서 가운데 층의 블록 하나를 밀고 잡아 빼는 줄과, 맨 위 층을 쌓는 줄이 있다."""
    sc = jg.Scenes(jg.TOWER)
    assert jg.removable(" ".join(jg.remove_ways(sc, 9, 0)))
    assert jg.stack_ok(sc, jg.LAYERS, 0) is not None
    assert jg.on_desk(jg.TOWER) and jg.rest_clear(jg.TOWER)


def test_layer_three_is_skipped_because_the_gripper_body_meets_the_desk() -> None:
    """3층을 옆에서 물면 그리퍼 몸통 끝이 책상에서 기준(3 mm) 안이고, 4층은 넉넉하다."""
    assert jg.SKIP_LAYERS == 3
    assert jg.BLOCK_T * 2.5 - gp.HOUSE_HL < jg.DESK_GAP
    assert jg.BLOCK_T * 3.5 - gp.HOUSE_HL > jg.DESK_GAP + 10.0


@pytest.mark.slow
def test_gauge_stand_prints_and_holds_the_gauge() -> None:
    printed = gs.printed()
    assert set(gs.LABELS) == set(printed)
    shape, up, _color, preset, _n = printed["gauge_stand"]
    assert shape.is_valid and len(shape.solids()) == 1
    over = overhangs(shape, up)
    assert over.total < 30.0 and over.largest < 10.0  # 줄기 구멍의 지붕과 누름 나사 구멍뿐이다
    assert not mid_layer_levels(shape, up)
    assert not [a for a in air_walls(shape, up, wall_settings(preset)) if a.blocking]
    bb = shape.bounding_box()
    assert max(bb.size.X, bb.size.Z) < 250.0  # 눕혀 뽑는 판 안
    # 게이지: 목이 팔 윗면에 닿으면 바늘이 움직임의 가운데쯤 눌리고, 줄기를 올려 0까지 줄일 수 있다
    lo, hi = gs.preload_range()
    assert lo <= 0.0 < hi <= gs.STROKE / 2
    assert gs.UNDER - gs.PRELOAD >= 3.0  # 낮게 들어올 때 바늘 끝이 랙 집 위로 뜬다
    assert gs.ARM_Z[0] - gs.TOP > 10.0  # 팔이 랙 집 윗면 위로 뜬다
    screw = gs.set_screw()
    assert screw["나사가 플라스틱에 물리는 길이"] > 6.0
    assert 0.5 < screw["다 조였을 때 나사 머리와 팔 끝 면 사이"] < 3.0
    fit = gs.clamp_fit()
    assert fit["책상과 밑판을 문 두께 (다 벌린 틈 약 60)"] <= gs.CLAMP_OPEN - 10.0
    assert fit["앞 변: 위 턱 끝(변에서 50)과 기둥 밑의 살 사이"] > 5.0


@pytest.mark.slow
def test_gauge_spots_match_the_stand_and_clear_the_arm() -> None:
    """두 재는 자리: 책상 변까지의 거리가 받침의 값과 같고, 설계 형상의 팔이 받침과 게이지에서 5 mm 넘게 떨어진다."""
    t = jg.TOWER
    edges = {}
    for _name, i, sign, edge in jg.GAUGE_SPOTS:
        spot = jg.gauge_spot(t, i, sign)
        assert spot is not None
        assert spot.face_up == pytest.approx(
            (0.0, 0.0, 1.0), abs=1e-9
        )  # 재는 면이 수평이라 게이지 방향과 맞는다
        edges[edge] = (jg.DESK_X[1] - spot.origin[0], jg.DESK_Y[1] - spot.origin[1])
        stand = spot.place(gs.stand())
        for pose, q in spot.poses.items():
            pressed = gs.PRELOAD if "재기" in pose else 0.0
            parts = {k: spot.place(v) for k, v in gs.gauge(pressed=pressed).items()}
            needle = parts.pop("바늘")
            near, _, _ = jg.real_gaps(q, jg.OPEN_PUSH, [stand, *parts.values()])
            assert near[0] > 5.0, (edge, pose, near)
            touch, _, _ = jg.real_gaps(q, jg.OPEN_PUSH, [needle])
            want = 0.0 if "재기" in pose else (gs.UNDER - gs.PRELOAD if "밑" in pose else None)
            if want is not None:
                assert touch[0] == pytest.approx(want, abs=0.05), (edge, pose, touch)
                assert ("손가락" in touch[1]) == ("손가락" in pose), (edge, pose, touch)
    assert edges["front"][0] == pytest.approx(gs.EDGE_FRONT, abs=0.2)
    assert edges["left"][1] == pytest.approx(gs.EDGE_LEFT, abs=0.2)
