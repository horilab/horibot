"""젠가 돌림판 한 벌 (jenga 갈래 006): 뽑히는 형상인지, 겹치지 않고 도는지, 바꿔 끼우는 상판, OpenRB-150이 든 받침대,
아래층 물기와 넘어짐 여유, 고정 카메라가 설 자리의 셈."""

from __future__ import annotations

import math

import numpy as np
import pytest
from build123d import Pos, Rot

from horibot_design.parts import gripper as gp
from horibot_design.parts import turntable as tt
from horibot_design.parts.shapes import solid
from horibot_design.printcheck import (
    LAYER,
    air_walls,
    mid_layer_levels,
    overhangs,
    printed_mass_g,
    wall_settings,
)
from horibot_design.studies import jenga as jg
from horibot_design.studies import turntable as st

# 부품 형상 시험: 평소에는 돌리지 않고, 부품 형상을 고쳤거나 뽑기 전에 --shapes로 돌린다 (루트 conftest.py)
shapes = pytest.mark.shapes


@shapes
def test_parts_are_single_solids_that_print_without_support() -> None:
    made = tt.printed()
    assert set(made) == set(tt.LABELS)
    for name, (shape, up, color, preset, count) in made.items():
        assert shape.is_valid and len(shape.solids()) == 1, name
        # 검정이 모자라 젠가 상판만 검정이다 (2026-12-13 사용자)
        assert color == ("black" if name == "turntable_top" else "white") and count >= 1, name
        assert preset == "strength", name  # 흰 부품이 판 하나에 같이 놓이게 프리셋을 맞춘다
        assert mid_layer_levels(shape, up) == [], name
        found = [a for a in air_walls(shape, up, wall_settings(preset)) if a.blocking]
        assert found == [], (name, [a.describe() for a in found])
        over = overhangs(shape, up)
        # 수평이 아닌 걸침은 가로로 난 작은 나사 구멍(지름 2.8)의 윗부분뿐이다
        assert over.total - over.flat < 50.0, (name, over.total, over.flat)
        size = shape.bounding_box().size
        assert max(size.X, size.Y) < 250.0 and size.Z < 250.0, name
    # 수평으로 걸치는 면: 받침은 잠금 너트 홈과 가로 나사 구멍, 테는 눈금 홈의 끝이다. 가장 넓은 한 자리가
    # 15 mm²를 넘지 않는다. 받침대는 USB-C 창이 위까지 트여 걸치는 면이 없다
    for name in ("turntable_base", "turntable_ring"):
        shape, up, *_ = made[name]
        assert overhangs(shape, up).largest < 15.0, name
    for name in (
        "turntable_top",
        "turntable_drum",
        "turntable_sleeve",
        "turntable_clip",
        "turntable_knob",
        "turntable_pedestal",
    ):
        shape, up, *_ = made[name]
        assert overhangs(shape, up).total < 1.0, name


@shapes
def test_assembly_does_not_overlap_and_the_plate_turns_free() -> None:
    for az in (0.0, 37.0):
        parts = tt.assembly(az)
        assert tt.overlaps(parts) == {}, az
        gap, a, b = tt.spin_gap(parts)
        # 가장 좁은 곳은 치마의 턱과 누름쇠 사이다 (들리는 높이 0.4의 비탈 쪽 거리)
        assert gap == pytest.approx(0.4 / math.sqrt(2), abs=0.02), (az, a, b)
        assert a == "테" and b.startswith("누름쇠"), (az, a, b)


@shapes
def test_pedestal_holds_the_board_under_the_base() -> None:
    ped, base = tt.pedestal(), tt.base()
    # 받침은 받침대 옆벽 위에 얹혀 깃 안에 든다 (받침 바닥 윗면과 깃 윗면이 같은 높이)
    assert ped.bounding_box().max.Z == pytest.approx(tt.BASE_Z + tt.COLLAR_T)
    assert base.bounding_box().min.Z == pytest.approx(tt.BASE_Z)
    assert solid(ped & base).volume < 0.01
    assert solid(Pos(0.0, 0.0, -0.2) * base & ped).volume > 1.0  # 내려앉지 않는다
    # 보드는 기둥 넷에 얹히고, 나사 구멍이 기둥 가운데다
    board = tt.openrb()
    assert board.bounding_box().min.Z == pytest.approx(tt.ORB_BOARD_Z)
    for x, y in tt.orb_holes():
        assert ped.is_inside((x + tt.STANDOFF_R - 0.3, y, tt.ORB_BOARD_Z - 0.1)), (x, y)
        assert not ped.is_inside((x, y, tt.ORB_BOARD_Z - 1.0)), (x, y)  # M2 구멍
    # 서보 -x 쪽 플러그 밑의 구멍이 받침 바닥을 뚫고, 그 밑에는 보드가 없다 (플러그 길이와 상관없이 내려간다)
    sx, sy, _ = tt.servo_plug()
    assert not base.is_inside((sx, sy, tt.BASE_Z + 0.5))
    assert board.bounding_box().max.Y < sy - 5.0
    # 다이나믹셀 단자가 그 구멍 바로 옆이다 (18 cm 선의 남는 길이는 칸에 감는다)
    c = tt.checks()
    assert c["받침대: 서보 커넥터와 다이나믹셀 단자 사이 (곧게)"] < 30.0
    # USB-C 창이 책상 뒤쪽 옆벽에 트여 있다
    usb_mid = tt.ORB_BOARD_Z + tt.ORB[2] + tt.ORB_USB[1] / 2

    def wall_x(y: float) -> float:  # 옆벽 두께의 가운데
        return -(math.sqrt(tt.PED_IN**2 - y**2) + math.sqrt(tt.PED_R**2 - y**2)) / 2

    y_beside = tt.ORB_AT[1] + tt.USB_GAP + 2.0
    assert not ped.is_inside((wall_x(tt.ORB_AT[1]), tt.ORB_AT[1], usb_mid))
    assert ped.is_inside((wall_x(y_beside), y_beside, usb_mid))
    # 0°·90° 누름쇠의 긴 볼트는 받침의 기둥을 지나 받침대 기둥에 들고, 205°는 받침의 기둥에만 든다
    for az in tt.CLIP_AZ:
        ca, sa = math.cos(math.radians(az)), math.sin(math.radians(az))
        x, y = tt.CLIP_BOLT_R * ca, tt.CLIP_BOLT_R * sa
        through = az in tt.CLIP_THROUGH
        assert base.is_inside((x, y, tt.BASE_Z + 0.2)) != through, az
        if through:  # 받침대 기둥의 볼트 구멍과 그 둘레 살
            assert not ped.is_inside((x, y, tt.BASE_Z - 5.0)), az
            assert ped.is_inside((x + 2.5 * ca, y + 2.5 * sa, tt.BASE_Z - 5.0)), az
    assert c["받침대: M2 × 6이 기둥에 든 길이"] > 4.0
    assert c["받침대: M2 끝과 구멍 바닥 사이"] >= 0.5
    assert c["받침대: 가장 높은 부품과 받침 바닥 사이"] >= 0.5
    assert c["받침대: 보드 모서리와 옆벽 사이"] >= 1.0
    assert c["받침대: 받침 바닥이 옆벽 위에 얹힌 폭"] >= 1.0
    assert c["긴 누름쇠 볼트가 받침대에 물린 길이"] > 6.0
    assert c["긴 누름쇠 볼트 끝과 구멍 바닥 사이"] >= 0.5


@shapes
def test_top_lifts_off_the_ring_and_sits_one_way() -> None:
    top, ring = tt.top(), tt.ring()
    b = top.bounding_box()
    assert (b.size.X, b.size.Y) == pytest.approx((2 * tt.PLATE_R, 2 * tt.PLATE_R), abs=0.01)
    assert (b.min.Z, b.max.Z) == pytest.approx((tt.CENTER_UNDER, tt.PLATE_TOP))
    assert ring.bounding_box().max.Z == pytest.approx(tt.RING_TOP)
    # 상판은 위로 곧게 들려 빠지고, 테 위에 얹힌 자리에서는 테와 겹치지 않는다
    assert solid(top & ring).volume < 0.01
    lifted = top.moved(Pos(0.0, 0.0, 3.0))
    assert lifted.distance_to(ring) > 0.0
    # 혀가 한 방향으로만 들어간다: 반 바퀴 돌려 얹으면 혀가 테에 걸린다
    turned = solid(Rot(0, 0, 180) * top)
    assert solid(turned & ring).volume > 1.0
    # 핀 구멍이 상판을 뚫는다 (M3 볼트를 위에서 돌려 넣어 핀을 뺀다)
    assert not top.is_inside((tt.PIN_R, 0.0, tt.PLATE_TOP - 0.1))
    assert not top.is_inside((tt.PIN_R, 0.0, tt.CENTER_UNDER + 0.1))
    # 검정이 모자라 상판 하나를 가볍게 둔다 (뽑는 무게 어림)
    assert printed_mass_g(top, tt.DOWN, "strength") < 15.0


def test_plate_leaves_the_low_layers_to_the_gripper() -> None:
    # 값의 뿌리: 옆에서 물 때 탑 면에서 무는 가운데까지, 랙 집의 반폭, 몸통 끝
    assert tt.GRIP_FROM_FACE == jg.GRIP_FROM_FACE
    assert tt.BODY_GAP == pytest.approx(5.69, abs=0.01) and tt.BODY_REACH == gp.END_OUT
    assert tt.BLOCK_T == jg.BLOCK_T and tt.TOWER_HALF == jg.TOWER.half
    # 판이 탑 면 안쪽이다. 탑을 가운데에 놓으면 1층부터 물 수 있다 (몸통 아래 끝이 판 밖으로 나온 받침 바닥 윗면에서
    # 3 mm 넘게 뜬다)
    assert tt.PLATE_R < tt.TOWER_HALF
    for layer in (1, 2, 3, 4):
        g = tt.grip_access(layer)
        assert g["몸통 아래 끝과 밑면 사이"] > tt.ROBOT_MARGIN, layer
        assert g["몸통과 판 가장자리 사이 (옆으로)"] > tt.ROBOT_MARGIN, layer
    # 놓는 틀림: 2층부터는 5 mm, 1층은 치마 아래 턱 때문에 3 mm까지
    assert tt.off_center_limit(1) == pytest.approx(3.0, abs=0.05)
    assert tt.off_center_limit(2) == pytest.approx(5.2, abs=0.05)
    # 판 윗면이 받침 밑면에서 36 mm(블록 두 층)면 1층은 몸통이 받침 바닥에 걸린다. 그래서 42 mm다
    assert tt.off_center_limit(1, top=tt.BASE_Z + 36.0) < 0
    assert tt.off_center_limit(2, top=tt.BASE_Z + 36.0) > 5.0
    # 책상 위(판 없음)에서는 3층도 못 문다 (jenga 0001과 같은 셈: 몸통 끝이 책상에서 0.7 mm. 귀 끝으로는 -0.9 mm)
    assert tt.grip_access(3, top=0.0, floor=0.0)["몸통 아래 끝과 밑면 사이"] < tt.ROBOT_MARGIN


def test_tower_stays_up_on_the_small_plate() -> None:
    s = tt.stability()
    # 5 mm 벗어나게 놓아도 1층 바깥 블록의 무게 가운데가 판 안쪽 5 mm다
    assert s["1층 바깥 블록의 무게 가운데가 판 가장자리 안쪽 (가운데에 놓았을 때)"] - 5.0 >= 5.0
    # 굴림대가 판 안쪽이라 기우는 팔이 짧다. 누름쇠가 0.4 mm에서 잡는다
    assert s["판이 굴림대 위에서 기우는 팔 (굴림대 사이 쪽)"] == pytest.approx(19.1, abs=0.1)
    assert s["누름쇠에 닿기까지 판이 들리는 높이"] == pytest.approx(0.4)
    # 누름쇠 셋이 판 축을 둘러싼다 (이웃한 둘 사이가 180°보다 작다)
    az = sorted(tt.CLIP_AZ)
    gaps = [(b - a) % 360 for a, b in zip(az, az[1:] + az[:1], strict=True)]
    assert max(gaps) < 180.0


def test_clearances_and_bolts() -> None:
    c = tt.checks()
    for name in (
        "굴림대 볼트 머리와 치마 사이",
        "통 원판과 굴림대 기둥 사이",
        "통 원판과 굴림대 사이 (반지름)",
        "통과 상판 턱 밑면 사이",
        "통과 테 밑면 사이",
        "치마 밑과 받침 귀 사이",
        "핀 밑과 굴림대 기둥 사이 (구멍이 0.15 크게 뽑혔을 때)",
        "핀 윗면이 상판 윗면보다 낮은 깊이 (구멍이 0.15 작게 뽑혔을 때)",
    ):
        assert c[name] >= 0.6 - 1e-9, (name, c[name])
    assert c["굴림대와 서보 먼 끝 모서리 사이 (접선 쪽)"] > 2.0
    assert c["굴림대 볼트가 기둥에 물린 길이"] > 6.0 and c["누름쇠 볼트가 기둥에 물린 길이"] > 5.0
    assert c["긴 누름쇠 볼트가 받침대에 물린 길이"] > 6.0
    # 굴림대 홈 위는 테 살 1.4 위에 상판 1.6이 얹혀, 나누기 전 판의 3.0과 같다
    assert c["상판 가운데의 남은 살"] >= 2.0 and c["굴림대 홈 위의 테 살"] >= 1.4 - 1e-9
    assert c["굴림대 홈 위의 테 살"] + c["상판 두께"] == pytest.approx(3.0)
    assert c["M2 머리(높이 2.0) 위의 빈자리"] > 0.5
    assert c["핀이 상판에 든 길이"] > 2.5 and c["핀이 통에 든 길이"] > 2.0
    # 상판 자리: 턱이 테에 2.4 들고, 턱·혀와 테 사이는 0.2다. 핀 구멍 둘레와 통의 구멍 사이 벽은 1.2 mm를 넘는다
    assert c["상판 턱이 테 구멍에 든 길이"] >= 2.4 - 1e-9
    assert c["상판 턱과 테 구멍 사이 (반지름)"] == pytest.approx(0.2)
    assert c["혀와 테 홈 사이 (옆과 끝)"] == pytest.approx(0.2)
    for name in (
        "테 홈 끝과 굴림대 홈 사이 (테 살)",
        "핀 구멍과 상판 턱 가장자리 사이",
        "핀 구멍과 M2 머리 자리 사이",
        "통의 핀 구멍 사이 벽",
        "통의 핀 구멍과 허브 사이 (반지름)",
    ):
        assert c[name] > 1.2, (name, c[name])
    assert c["잠갔을 때 손잡이와 잠금 기둥 사이"] > 2.0
    # 로봇 쪽 판 밖의 받침 바닥 위로 1층을 무는 그리퍼 몸통이 3 mm 넘게 뜬다
    assert c["1층을 물 때 몸통 아래 끝과 판 밖 받침 바닥 윗면 사이"] > tt.ROBOT_MARGIN
    # 높이의 쌓임: 받침대 16.2 + 플러그 자리 7 + 서보와 혼 26 + 통 4 + 틈 0.6 + 상판 4.4(턱 2.8과 판 1.6) = 58.2
    assert tt.BASE_Z + 7.0 == pytest.approx(tt.SERVO_SEAT)
    assert tt.SERVO_SEAT + tt.X330_HORN_TOP + 4.0 + 0.6 + 4.4 == pytest.approx(tt.PLATE_TOP)
    assert tt.PLATE_TOP == pytest.approx(58.2)
    assert tt.PLATE_TOP - tt.CENTER_UNDER == pytest.approx(4.4)
    # 테이퍼가 스스로 버틴다 (반각의 탄젠트 0.125가 PLA끼리의 마찰보다 작다)
    assert tt.PIN_TAPER / 2 < 0.2
    # 층 경계에 오는 높이들 (돌림판 부품은 z가 뽑는 쪽이다. 상판과 테는 윗면을 바닥에 두고 뽑는다)
    for value in (
        tt.PLATE_T,
        tt.TRACK_DEPTH,
        tt.NECK_T,
        tt.PLATE_TOP - tt.RING_TOP,
        tt.PLATE_TOP - tt.HEAD_POCKET[1],
        tt.PLATE_TOP - tt.CENTER_UNDER,
        tt.RING_TOP - tt.TRACK_Z,
        tt.RING_TOP - tt.PLATE_UNDER,
        tt.RING_TOP - tt.TICK_TOP,
    ):
        assert value / LAYER == pytest.approx(round(value / LAYER), abs=1e-6), value
    # 받침과 받침대의 높이들도 층 경계다 (둘 다 바닥을 판에 두고 뽑는다. 받침의 높이는 받침 밑면에서 센다)
    for value in (
        tt.BASE_Z,
        tt.FLOOR_T,
        tt.SERVO_SEAT - tt.BASE_Z,
        tt.PED_FLOOR,
        tt.ORB_BOARD_Z,
        tt.TAP_FLOOR,
        tt.CLIP_TAP_Z,
        tt.BASE_Z + tt.COLLAR_T,
    ):
        assert value / LAYER == pytest.approx(round(value / LAYER), abs=1e-6), value


@shapes
def test_fixed_parts_stay_off_the_robot_side() -> None:
    clear = st.robot_side_clear()
    # 판 밖 로봇 쪽에는 받침 바닥과 받침대 깃뿐이다 (받침 밑면 위 1.2). 1층을 물 때 그리퍼 몸통이 그 위 3 mm를 넘게 뜬다
    assert clear["판 밖 로봇 쪽(-y)에서 가장 높은 곳"] == pytest.approx(tt.UNDER_BODY)
    assert clear["1층을 물 때 몸통 아래 끝이 그보다 높은 만큼"] > tt.ROBOT_MARGIN
    assert clear["판 윗면이 그보다 높은 만큼"] > 15.0
    # 판 둘레 밖으로 높이 선 것(귀, 잠금)은 +x, +y, -x 쪽에만 있다
    for p in tt.assembly():
        if p.spins or p.name in ("받침", "받침대"):
            continue
        assert p.shape.bounding_box().min.Y > -tt.PLATE_R, p.name


def test_layout_and_the_fixed_camera_spot() -> None:
    lay = st.Layout()
    assert lay.edge == 230.0  # 판 축에서 책상 뒤 가장자리까지 (탑 자리에서 나온다)
    (x0, x1), (y0, y1) = lay.desk
    assert (x0, x1, y1) == (-230.0, 110.0, 95.0) and y0 == -455.0
    # 잰 화각 (2026-12-13): 셀 카메라 긴 변 74°, HBVCAM 54°. 화각이 좁으면 멀리서 봐야 탑 전체가 든다
    assert (st.CELL.fov, st.CELL.image) == (74.0, (1280.0, 720.0))
    assert (st.HBV.fov, st.HBV.image) == (54.0, (1280.0, 800.0))
    near, far = st.view_distance(st.CELL), st.view_distance(st.HBV)
    assert near == pytest.approx(236.4, abs=0.5) and far == pytest.approx(349.5, abs=0.5)
    # 세워 달면 눕힐 때보다 장의 가로세로 비만큼 가깝다
    assert st.view_distance(st.CELL, portrait=False) / near == pytest.approx(1280 / 720, rel=1e-6)

    # 고정 카메라가 설 자리 (받침은 아직 없다): 셀 카메라가 뒷면을 정면으로, 책상에서 16층 꼭대기까지 본다.
    # 렌즈는 책상 뒤 가장자리 밖으로 44 mm다 (판 윗면 58.2)
    one = st.back_cam()
    assert one.lens is st.CELL and st.overhang(one, lay) == pytest.approx(43.9, abs=0.5)
    assert -one.pos[0] - tt.TOWER_HALF == pytest.approx(near)  # 탑 전체가 드는 가장 가까운 거리
    v = st.face_view(one, "-x")
    assert v["보이는 가장 낮은 높이"] == st.SEE_Z[0]
    assert v["보이는 가장 높은 높이"] >= st.SEE_Z[1] - 2.0
    for y in (-st.SEE_HALF, st.SEE_HALF):  # 밀려 나온 블록까지 좌우로 든다
        assert one.sees((-tt.TOWER_HALF, y, st._mid()))
    corners = one.frustum(100.0)  # 뿔의 모서리는 렌즈에서 같은 거리 앞에 있다
    assert np.allclose((corners[1:] - corners[0]) @ one.axes()[0], 100.0)
    b = st.exit_view(one)  # 뒤 카메라는 끝면은 못 보지만 나온 끝의 옆모습은 본다
    assert b["끝면이 보이는 층 수"] == 0.0 and b["1 mm 나올 때 [화소]"] > 3.0
    assert min(st.neighbor_view(one).values()) > 2.5
    # HBVCAM은 화각이 좁아 같은 장을 담으려면 책상 뒤 가장자리 밖으로 100 mm 넘게 나가야 한다
    assert st.overhang(st.back_cam(st.HBV), lay) > 100.0


@shapes
def test_scene_objects_cover_the_parts() -> None:
    lay = st.Layout()
    shapes_ = st.scene_shapes()
    assert {"받침대", "돌림판", "잠금"} | {f"누름쇠 귀 {az:.0f}" for az in tt.CLIP_AZ} == set(
        shapes_
    )

    # 덩어리가 부품을 감싼다: 부품의 바깥 상자가 덩어리들의 바깥 상자 안이다
    bs = [s.bounding_box() for s in shapes_.values()]
    lo = np.min([[b.min.X, b.min.Y, b.min.Z] for b in bs], axis=0)
    hi = np.max([[b.max.X, b.max.Y, b.max.Z] for b in bs], axis=0)
    for p in tt.assembly():
        b = p.shape.bounding_box()
        assert np.all(np.array([b.min.X, b.min.Y, b.min.Z]) >= lo - 0.5), p.name
        assert np.all(np.array([b.max.X, b.max.Y, b.max.Z]) <= hi + 0.5), p.name
    # 장면의 물체는 로봇 베이스 좌표로 옮겨 쓴다
    objs = st.scene_objects(lay)
    assert all(o.offset == (jg.TOWER.x, jg.TOWER.y, 0.0) and o.margin_mm == 3.0 for o in objs)


def test_tower_on_the_plate_is_raised_in_the_jenga_study() -> None:
    lay = st.Layout()
    for layer in (1, 2):
        t = st.raised_tower(layer)
        assert (t.x, t.y, t.base, t.pedestal) == (lay.x, lay.y, tt.PLATE_TOP, tt.PLATE_R)
        # 그 층 블록의 길이 방향이 로봇 면(-y)에서 탑 속(+y)으로 간다
        assert np.allclose(np.abs(t.axis(layer)), [0.0, 1.0, 0.0], atol=1e-9)
        assert t.block(layer, 0)[2] == pytest.approx(tt.PLATE_TOP + jg.BLOCK_T * (layer - 0.5))
    assert np.allclose(st.raised_tower(1, "-x").axis(1), [1.0, 0.0, 0.0], atol=1e-9)
    # 탑 형상: 판은 탑 면 안쪽의 받침으로 들어가고, 탑은 그 위에서 시작한다
    prims = {p.name: p for p in jg.tower_prims(st.raised_tower(2), 13)}
    assert "tower_pedestal" in prims and "tower" in prims
    # 높이를 주지 않은 탑은 전과 같다 (책상 위)
    assert jg.TOWER.base == 0.0 and jg.TOWER.block(1, 0)[2] == pytest.approx(jg.BLOCK_T / 2)
    assert "tower_pedestal" not in {p.name for p in jg.tower_prims(jg.TOWER, 13)}


def test_blocks_come_out_by_turning_the_plate() -> None:
    # 판을 돌려 블록을 밀리는 자리에 두고 민 뒤, 180° 돌려 반대 자리에서 문다
    found = {
        (5, -1): "밀기 옆",
        (5, 0): "밀기 옆",
        (5, 1): "옆",
        (2, -1): "옆",
        (2, 0): "옆",
        (2, 1): "옆",
    }
    assert all(
        st.removable(found, 5, i) for i in (-1, 0, 1)
    )  # +1 자리의 블록은 180° 돌려 -1 자리에서 민다
    assert not any(st.removable(found, 2, i) for i in (-1, 0, 1))  # 밀지 못하면 못 뺀다


@shapes
def test_page_parts_are_in_robot_base_coordinates() -> None:
    lay = st.Layout()
    parts = {name: shape for name, shape, _printed in st.placed()}
    plate = parts["상판"].bounding_box()
    assert plate.center().X == pytest.approx(lay.x, abs=0.01)
    assert plate.center().Y == pytest.approx(lay.y, abs=0.01)
    assert plate.max.Z == pytest.approx(tt.PLATE_TOP)
    ring = parts["테"].bounding_box()
    assert ring.center().X == pytest.approx(lay.x, abs=1.2)  # 눈금 홈만큼만 치우친다
    assert ring.max.Z == pytest.approx(tt.RING_TOP)
    # 고정 카메라 받침은 이 한 벌에서 뺐다
    assert not any(n.startswith(("카메라", "클램프")) for n in parts)
