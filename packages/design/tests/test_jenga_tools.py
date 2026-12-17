"""젠가 도구의 형상 (parts/jenga_tools, jenga 갈래 007): 단단함과 멈춤턱, 끼우는 곳, 손가락 맞춤, 거치대, 눈금 접시, 출력."""

from __future__ import annotations

import itertools
import math

import pytest
from build123d import Compound, Pos, Rot

from horibot_design.pages import jenga_tools_page as page
from horibot_design.parts import gripper as gp
from horibot_design.parts import jenga as jb
from horibot_design.parts import jenga_tools as jt
from horibot_design.parts.shapes import box, cyl_x, solid
from horibot_design.printcheck import (
    air_walls,
    mid_layer_levels,
    overhangs,
    printed_mass_g,
    wall_settings,
)
from horibot_design.studies import jenga_tool_view as tv

# 부품 형상 시험: 평소에는 돌리지 않고, 부품 형상을 고쳤거나 뽑기 전에 --shapes로 돌린다 (루트 conftest.py)
shapes = pytest.mark.shapes


def test_four_stiffnesses_span_the_range_with_one_outline() -> None:
    """판 길이 후보 넷(도구를 하나 더 뽑을 때 고른다)이 셈으로 0.2 ~ 0.6 N/mm를 고르게 덮는다 (이웃끼리 1.3 ~ 1.6배).
    멈춤턱에서 판 겉의 늘어남은 0.6 %를 넘지 않는다. 판 길이는 기둥 안쪽 면만 바꿔, 바깥 꼴과 높이 자리와 표식이 모두
    같다. 처음 뽑는 도구(LEAF)는 멈춤턱에 닿는 힘이 탑 전체가 판에서 밀리기 시작하는 힘(셈 약 0.9 N) 둘레다."""
    assert len(jt.VARIANTS) >= 4 and jt.LEAF in jt.VARIANTS
    assert 0.8 <= jt.stiffness(jt.LEAF) * jt.STOP <= 0.95
    ks = [jt.stiffness(leaf) for leaf in jt.VARIANTS]
    assert 0.19 <= ks[0] <= 0.21 and 0.55 <= ks[-1] <= 0.60
    assert all(1.3 <= b / a <= 1.6 for a, b in itertools.pairwise(ks))
    assert all(0.5 <= k * jt.STOP <= 1.8 for k in ks)  # 멈춤턱에 닿는 힘 [N]
    assert all(jt.strain_at_stop(leaf) <= 0.006 for leaf in jt.VARIANTS)
    first = jt.layout(jt.VARIANTS[0])
    for leaf in jt.VARIANTS:
        p = jt.layout(leaf)
        assert {k: v for k, v in p.items() if k != "x_in"} == {
            k: v for k, v in first.items() if k != "x_in"
        }
        assert p["plate_bot"] - p["mover_top"] == pytest.approx(jt.STOP)
        assert p["rail_bot"] - p["foot_top"] == pytest.approx(jt.STOP)
        assert jt.FRAME_X[2] - p["x_in"] >= 5.0  # 틀 기둥의 폭
    # 판은 눕혀 뽑는다: 폭이 출력 높이(몸 두께)와 같고 두께는 벽 두 줄이다
    assert jt.LEAF_W == 2 * jt.BODY_HW and jt.LEAF_T == pytest.approx(0.8)


def _frame_and_mover(leaf: float) -> tuple[Compound, Compound]:
    """힘 재는 부분에서 판 둘의 가운데를 잘라낸 틀과 덩이."""
    p = jt.layout(leaf)
    cut = Compound([])
    for z in (p["leaf1"], p["leaf2"]):
        cut += box(-p["x_in"] + 1.5, p["x_in"] - 1.5, -5.0, 5.0, z - jt.LEAF_T - 0.5, z + 0.5)
    parts = solid(jt.cartridge(leaf) - cut).solids()
    assert len(parts) == 2, len(parts)  # 틀과 덩이는 판으로만 이어진다
    frame, mover = sorted(parts, key=lambda s: s.bounding_box().min.Z, reverse=True)
    return Compound([frame]), Compound([mover])


@shapes
@pytest.mark.parametrize("leaf", [jt.VARIANTS[0], jt.VARIANTS[-1]])
def test_mover_travels_to_two_stops_on_both_sides_of_the_push_line(leaf: float) -> None:
    """틀과 덩이는 판 두 장으로만 이어진다. 덩이가 도구 축으로 STOP만큼 가면 미는 줄(x = 0)의 양쪽에서 멈춤턱 둘에 같이
    닿고, 그 전에는 어디에도 닿지 않는다 (판이 호를 그리며 틀 쪽으로 0.2 mm 끌려가는 것까지)."""
    frame, mover = _frame_and_mover(leaf)
    assert frame.distance_to(mover) == pytest.approx(jt.MOVER_X[0] - jt.FRAME_X[2], abs=0.01)
    pull = 0.6 * jt.STOP**2 / leaf  # 판 끝이 호를 그리며 끌려가는 양
    assert pull < 0.2
    almost = Pos(-pull, 0.0, jt.STOP - 0.1) * mover
    assert frame.distance_to(almost) == pytest.approx(0.1, abs=0.01)
    past = solid(frame & (Pos(-pull, 0.0, jt.STOP + 0.1) * mover))
    bb = past.bounding_box()
    assert bb.min.X < -leaf / 2 and bb.max.X > leaf / 2  # 양쪽 멈춤턱이 같이 닿는다
    assert past.volume == pytest.approx(0.1 * 2 * jt.BODY_HW * (2 * jt.FRAME_X[2] - leaf), rel=0.05)


@shapes
def test_force_part_slides_into_the_head_and_one_bolt_clamps_it() -> None:
    """힘 재는 부분은 +y 쪽에서 밀려 들어와 막힌 끝에서 멈추고, 앉은 자리에서 머리와 겹치지 않는다. 제비꼬리가 걸려
    아래로는 빠지지 않는다. M3 × 8 볼트는 머리가 끝면에 닿기 전에 제비꼬리 옆면에 닿는다. 너트 홈 둘레에 살이 남는다."""
    head, part, bolt = jt.head(), jt.cartridge(jt.LEAF), jt.clamp_bolt()
    assert solid(head & part).volume < 0.01
    assert head.distance_to(part) < 0.01  # 고정 옆면과 앉는 면이 맞닿는다
    for dy in (20.0, 10.0, 3.0):  # 밀어 넣는 길 (틈의 가운데로)
        moving = Pos(jt.GROOVE_PLAY / 2, dy, 0.0) * part
        assert solid(head & moving).volume < 0.01, dy
    assert solid(head & (Pos(0.0, -0.5, 0.0) * part)).volume > 1.0  # 막힌 끝
    assert solid(head & (Pos(0.0, 0.0, -1.0) * part)).volume > 1.0  # 아래로는 걸린다
    assert (
        solid(head & (Pos(jt.GROOVE_PLAY, 0.0, -1.0) * part)).volume > 1.0
    )  # 틈만큼 밀려도 걸린다
    # 볼트: 조였을 때 머리 밑이 머리 끝면에서 1 mm 넘게 떠 있고, 볼트 끝의 평면이 제비꼬리 옆면 안에 든다
    stand = jt.bolt_tip_x() + jt.BOLT_LEN - jt.HEAD[0] / 2
    assert 1.0 < stand < 2.0
    assert jt.BOLT_UP + jt.BOLT_TIP_R < jt.RAIL_H - 0.5 and jt.BOLT_UP - jt.BOLT_TIP_R > 0.5
    assert solid(head & bolt).volume < 0.01
    assert solid(part & bolt).volume < 0.3  # 끝의 위 모서리만 옆면에 닿는다
    # 너트 홈: 제비꼬리 홈과의 사이, 머리 끝면과의 사이, 홈 천장과 손가락 홈 바닥 사이
    t = math.tan(math.radians(jt.RAIL_LEAN))
    corner = jt.RAIL_ROOT + jt.GROOVE_PLAY + (jt.RAIL_H + jt.GROOVE_TOP) * t
    assert jt.NUT_X - jt.NUT_SLOT[1] / 2 - corner >= 1.2
    assert jt.HEAD[0] / 2 - (jt.NUT_X + jt.NUT_SLOT[1] / 2) >= 1.5
    assert (jt.HEAD[2] - jb.DEPTH) - (jt.RAIL_H + jt.GROOVE_TOP) >= 2.9
    # 볼트 머리와 렌치가 표식 턱 위로 지나간다
    key = cyl_x(
        1.45, jt.HEAD[0] / 2, 60.0, 0.0, jt.SEAT_Z + jt.BOLT_UP
    )  # 2.5 mm 육각렌치 (모서리 2.9)
    assert key.distance_to(part) >= 1.0
    assert bolt.distance_to(part) < 0.01 and solid(bolt & part).volume < 0.3


@shapes
def test_head_is_held_like_a_block() -> None:
    """머리의 홈은 블록의 홈과 같다: 오므린 손가락 끝이 2 mm 넘는 틈으로 들어가고, 벌리면 같은 열림 폭에서 턱이 원뿔에
    닿는다. 손가락 어깨가 얹히는 곳(x ±13)이 깎지 않은 윗면 안이다. 쥔 손가락은 힘 재는 부분과 볼트에 닿지 않는다."""
    in_grip = jb.in_gripper(solid(Pos(0.0, 0.0, jt.HEAD[2]) * jt.head()), jt.HEAD[2])
    assert gp.tip(0.0).distance_to(in_grip) > 2.0
    assert gp.tip(jb.grasp_x()).distance_to(in_grip) < 0.02
    assert solid(gp.tip(jb.grasp_x() + 0.3) & in_grip).volume > 0.1
    assert jt.HEAD[0] / 2 - jb.EDGE - (jb.grasp_x() + gp.SHANK_U) >= 1.0
    rest = jb.in_gripper(
        solid(Pos(0.0, 0.0, jt.HEAD[2]) * Compound([jt.cartridge(jt.LEAF), jt.clamp_bolt()])),
        jt.HEAD[2],
    )
    assert gp.finger(jb.grasp_x()).distance_to(rest) > 5.0


@shapes
def test_parts_are_single_solids_that_print_without_support() -> None:
    made = jt.printed()
    assert set(made) == set(jt.LABELS)
    for name, (shape, up, color, preset, count) in made.items():
        assert shape.is_valid and len(shape.solids()) == 1, name
        assert color == "white" and count >= 1, name  # 표식은 흰 몸의 홈에 어두운 펜
        assert mid_layer_levels(shape, up) == [], name
        found = [a for a in air_walls(shape, up, wall_settings(preset)) if a.blocking]
        assert found == [], (name, [a.describe() for a in found])
        size = shape.bounding_box().size
        assert max(size.X, size.Y, size.Z) < 250.0, name
        over = overhangs(shape, up)
        if name == "jenga_tool_head":
            # 수평으로 걸치는 면은 제비꼬리 홈의 천장(다리로 뽑힌다. 제비꼬리 위로 0.6 mm 뜬다)뿐이다. 나머지는 블록과
            # 같은 손가락 홈의 원뿔, 너트 홈의 뾰족한 위 끝, 가로 볼트 구멍의 윗부분이다
            t = math.tan(math.radians(jt.RAIL_LEAN))
            width = 2 * jt.RAIL_ROOT + jt.GROOVE_PLAY + 2 * (jt.RAIL_H + jt.GROOVE_TOP) * t
            ceiling = width * (jt.HEAD[1] / 2 + jt.BODY_HW + jt.GROOVE_END)
            assert over.flat == pytest.approx(ceiling, rel=0.08), (over.flat, ceiling)
            assert over.total - over.flat < 90.0, over.total - over.flat
        else:
            assert over.total < 1.0, (name, over.total)
    # 도구 하나: 머리 하나와 힘 재는 부분(판 LEAF) 하나 (2026-12-15 사용자 "도구 교체말고 도구 하나로")
    force = [name for name in made if name.startswith("jenga_tool_force_")]
    assert force == [f"jenga_tool_force_{jt.LEAF:.0f}"] and made["jenga_tool_head"][4] == 1
    # 힘 재는 부분은 −y 면을 바닥에 놓는다: 판의 단면(두께 × 길이)이 층마다 벽 줄로 그려진다
    shape, up, _color, preset, n = made[force[0]]
    assert up == (0.0, 1.0, 0.0) and preset == "strength" and n == 1
    assert shape.bounding_box().size.Y == pytest.approx(2 * jt.BODY_HW)
    # 머리가 두께 방향(y)으로 몸보다 넓어, 한 덩어리로 눕혀 뽑을 수 없다 (두 조각을 볼트 하나로 묶는 까닭)
    assert made["jenga_tool_head"][0].bounding_box().size.Y > 2 * jt.BODY_HW + 10.0


@shapes
def test_tool_rests_on_the_holder_and_clears_the_slot() -> None:
    """도구는 머리 밑면으로 선반에 얹히고, 힘 재는 부분과 볼트는 칸의 틈에서 1.5 mm 넘게 뜬다. 위로 들어 올리는 길과
    조금 들어 앞으로 빼는 길 모두 걸리지 않는다. 가는 끝은 책상에서 10 mm 넘게 뜬다."""
    hold = jt.holder()
    head, part, bolt = jt.head(), jt.cartridge(jt.VARIANTS[-1]), jt.clamp_bolt()
    for slot in (0, 1):
        x, y, z = jt.tool_on_holder(slot)
        seat = Pos(x, y, z) * Rot(0, 0, 90)  # 도구 x가 거치대 y
        assert z - jt.length() > 10.0
        assert solid(hold & (seat * head)).volume < 0.01
        assert hold.distance_to(seat * head) < 0.01
        hang = Compound([part, bolt])
        assert hold.distance_to(seat * hang) >= 1.5
        for lift in (20.0, 60.0, 100.0):
            assert hold.distance_to(Pos(0.0, 0.0, lift) * seat * hang) >= 1.5, lift
        for back in (30.0, 80.0):
            moved = Pos(0.0, -back, 5.0) * seat
            assert hold.distance_to(moved * hang) >= 1.5, back
            assert hold.distance_to(moved * head) >= 1.5, back
    # 다른 칸의 도구와 30 mm 넘게 떨어져, 그리퍼 몸통(반폭 18.3)이 옆 도구 위로 지나간다
    assert jt.SLOT_X[1] - jt.SLOT_X[0] - jt.HEAD[1] > 25.0


@shapes
def test_dish_hangs_from_the_tip_and_holds_five_blocks() -> None:
    """접시의 구멍 판과 위 가로대 사이로 가는 끝(8 × 8)이 0.4 mm 넘는 틈으로 들어가고, M3 × 12 볼트가 가는 끝의 가로
    구멍을 지나 구멍 판에 3 mm 물린다. 블록 다섯을 쌓아도 가는 끝과 구멍 판에 닿지 않는다."""
    dish = jt.dish()
    half = jt.TIP[1] / 2
    tip = box(-half, half, -jt.TIP[0] / 2, jt.TIP[0] / 2, -jt.HANG_HOLE[1], 30.0)  # 접시 x = 도구 y
    assert dish.distance_to(tip) >= 0.4
    dx = jt.DISH[1] / 2
    head_x = -dx + jt.HANG_BOLT
    assert head_x - half == pytest.approx(0.5)  # 볼트 머리와 가는 끝 사이가 논다
    bolt_head = cyl_x(jt.BOLT_HEAD[0] / 2, head_x, head_x + jt.BOLT_HEAD[1])
    assert dish.distance_to(bolt_head) >= 0.2
    assert jt.HANG_TAP < 3.0 < jt.HANG_HOLE[0]  # 구멍 판에는 물리고 가는 끝에서는 논다
    blocks = box(-jb.WIDTH / 2, jb.WIDTH / 2, -jb.LENGTH / 2, jb.LENGTH / 2, 0.0, 5 * jb.THICK)
    stack = Pos(0.0, 0.0, -jt.HANGER[2]) * blocks
    assert solid(dish & stack).volume < 0.01 and dish.distance_to(stack) < 0.01
    assert -jt.HANGER[2] + 5 * jb.THICK <= -jt.HANG_HOLE[1] - 2.0  # 가는 끝 밑
    assert printed_mass_g(dish, (1.0, 0.0, 0.0), "standard") < 12.0  # 블록 하나(11.9 g)보다 가볍다


@shapes
def test_top_centre_push_and_calibration_poses_read_the_marks() -> None:
    """이 도구 길이로 목표 시험 1의 밀기 길(돌림판 위 탑의 맨 위층 가운데: 끝면 앞 15 mm, 닿음, 30 mm 민 자리)과 눈금
    자세가 풀리고, 푼 자세의 J6가 검사의 필요 범위(0° ± 20°나 180° ± 20°) 안이며, 그 J6에서 표식 한 벌이 읽힌다."""
    for qs in (page.push_path()[0], page.calib_path()[0]):
        for q in qs:
            j6 = math.degrees(q[5])
            turned = abs((j6 + 180.0) % 360.0 - 180.0)
            assert turned <= 20.0 or turned >= 160.0, j6
            assert tv.readable(jt.LEAF, j6) is not None, j6
