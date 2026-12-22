"""젠가 돌림판 길 1 (parts/turntable_wide.py, jenga 갈래 006): 낮고 넓은 쌓임, 굴림대 여섯의 받침 폭, 1층 쟁반의
누름 힘과 받는 범위, 혼에 무는 휘는 팔, 틈과 볼트, 뽑히는 형상인지, 겹치지 않고 도는지, 맞춤 시험편."""

from __future__ import annotations

import itertools
import math

import pytest
from build123d import Compound, Pos

from horibot_design.parts import jenga as jb
from horibot_design.parts import turntable as tt
from horibot_design.parts import turntable_wide as tw
from horibot_design.parts.shapes import box, solid
from horibot_design.printcheck import (
    LAYER,
    air_walls,
    mid_layer_levels,
    overhangs,
    wall_settings,
)

# 부품 형상 시험: 평소에는 돌리지 않고, 부품 형상을 고쳤거나 뽑기 전에 --shapes로 돌린다 (루트 conftest.py)
shapes = pytest.mark.shapes

TOWER_N = 39 * 11.93e-3 * 9.81  # 13층 탑의 무게 [N] (블록 11.93 g, jenga 갈래 006 spec)
PUSH_MAX = 1.7  # 밀 때 탑 아래로 전해지는 가장 큰 힘 [N] (휘는 손끝의 멈춤턱, 12-15 검토)


def test_stack_is_low_and_wide() -> None:
    # 쌓임: 바닥 살 + 플러그 자리 + 서보와 혼 + 통 + 당김 + 상판 = 탑 밑면
    stack = tw.SKIN + tw.PLUG_ROOM + tt.X330_HORN_TOP + tw.HUB_T + tw.PULL + tw.TOP_T
    assert stack == pytest.approx(tw.TOWER_Z) and tw.TOWER_Z == pytest.approx(42.4)
    assert tw.PLUG_ROOM >= 7.0  # 12-13 설계가 서보 뒷면 밑에 둔 자리 (잰 값이 아니다)
    # 받침 바닥 130 ~ 150, 도는 판 약 120, 판이 탑의 대각선(106)보다 크다
    assert 130.0 <= 2 * tw.BASE_R <= 150.0
    assert 2 * tw.PLATE_R == pytest.approx(120.0, abs=3.0)
    assert 2 * tw.TOP_R > math.hypot(jb.LENGTH, jb.LENGTH) + 10.0
    assert 2 * tw.BASE_R / tw.TOWER_Z > 3.0
    # 3D 페이지가 쓰는 이름과 색
    assert tw.TRAY_IN == jb.LENGTH and tw.TRACK_Z == pytest.approx(tw.PLATE_UNDER + 1.0)
    # 층 경계에 오는 높이들 (받침과 상판은 바닥을, 판은 윗면을 바닥에 두고 뽑는다)
    for value in (
        tw.FLOOR_T,
        tw.SKIN,
        tw.SERVO_SEAT,
        tw.POCKET_TOP,
        tw.RING_TOP,
        tw.RIM[1],
        tw.STRAP_BOSS[4],
        tw.SET_BOSS[2],
        tw.PLATE_T,
        tw.HUB_T,
        tw.ARM_T,
        tw.RELIEF,
        tw.TRACK_DEPTH,
        tw.HUB_T + tw.HORN_LIP[2],
        tw.STOP_LIP[2],
        tw.PLATE_T + tw.TOP_BOSS[1],
        tw.PLATE_TOP - tw.SKIRT[2],
        tw.TOP_T,
        tw.TOP_T + tw.TRAY_H,
        tw.TOP_T + tw.BEAM_H,
        tw.TOP_T + tw.PAD_FACE + tw.PAD_RAMP[1],
        tw.BOX_FLOOR,
        tw.BOARD_Z,
        tw.BOX[2],
    ):
        assert value / LAYER == pytest.approx(round(value / LAYER), abs=1e-6), value


def test_six_rollers_carry_the_first_layer_inside() -> None:
    assert len(tw.ROLLER_AZ) == 6
    # 굴림대가 받치는 여섯모의 가장 좁은 폭이 가장 넓은 1층(78)의 반보다 넓다. 넷이면 75 mm 1층도 밖으로 나간다
    assert tw.support_width() == pytest.approx(41.57, abs=0.01)
    assert tw.support_width() > tw.TRAY_MAX / 2 + 2.0
    assert tw.support_width(4) < jb.LENGTH / 2
    # 탑 전체가 받침 폭 안이라, 판이 굴림대 위에서 기울기 전에 탑이 제 밑변에서 먼저 기운다
    assert tw.support_width() > jb.LENGTH / 2


def test_tray_holds_75_to_78_both_ways() -> None:
    p = tw.PRESSER
    assert p is tw.MID and len(tw.NUBS) == 3
    for q in tw.PRESSERS:
        # 블록이 0.4 작게 뽑혀도 닿고, 78 mm까지 뒤 벽에 닿기 전에 받는다
        assert q.free <= jb.LENGTH - 0.5 and q.stop >= tw.TRAY_MAX, q.name
        assert q.force(jb.LENGTH - 0.4) > 0.0, q.name
        # 벽 두께는 벽 줄 수에 맞는다 (두 줄 0.84, 세 줄 1.2)
        assert q.t in (0.84, 1.2), q.name
        # 늘 쓰는 너비(75 ~ 76)에서는 뿌리의 늘어남이 1 %를 넘지 않고, 78에서도 2 % 아래다 (PLA가 꺾이기 전)
        assert q.strain(76.0) < 0.010 and q.strain(tw.TRAY_MAX) < 0.020, q.name
    # 고른 값: 75 mm에서 한 쪽 셋이 1.4 N. 탑 무게의 마찰(0.2로 잡아도)과 더하면 미는 가장 큰 힘을 넘는다
    assert p.k == pytest.approx(0.48, abs=0.01)
    assert tw.tray_force(75.0) == pytest.approx(1.44, abs=0.02)
    assert tw.tray_force(75.0) + 0.2 * TOWER_N > PUSH_MAX
    assert p.strain(75.0) < 0.0035 and p.strain(tw.TRAY_MAX) < 0.0135
    assert tw.tray_force(tw.TRAY_MAX) < 6.0
    # 시험 테의 네 값은 75 mm에서 한 쪽 0.7, 1.4, 2.2, 2.1 N이다 (약, 중, 센, 두꺼운)
    side = [tw.tray_force(75.0, q) for q in tw.PRESSERS]
    assert side[0] < 0.8 < side[1] < 2.0 < min(side[2:]) and max(side) < 2.5
    # 센은 두꺼운보다 무른 채로 더 눌려 있어, 너비가 1 mm 달라질 때 힘이 덜 변한다
    assert tw.FIRM.k < tw.THICK.k / 2
    # 닿는 곳 셋은 블록마다 하나씩이다 (블록이 기준 벽에 붙어 25 mm씩일 때, 그리고 1 mm씩 떠 78일 때도)
    for gap in (0.0, 1.0):
        for i, nub in enumerate(tw.NUBS):
            lo = tw.DATUM + i * (jb.WIDTH + gap)
            assert lo + 3.0 < nub - tw.PAD_HL and nub + tw.PAD_HL < lo + jb.WIDTH - 2.0, (gap, i)
    # 누름판은 서로 뿌리와 끝이 겹치지 않는다
    for a, b in zip(tw.NUBS, tw.NUBS[1:], strict=False):
        assert (b - tw.BEAM_L - tw.RIB_W) - (a + tw.PAD_HL + 0.8) > 0.3
    # 위에서 내려놓는 길: 기준 벽의 비탈 2와 누름판의 비탈 3이 75 mm 블록에 양쪽 2 mm씩의 놓는 틀림을 받는다
    funnel = (tw.DATUM + p.free + tw.PAD_RAMP[0]) - (tw.DATUM - 2.0)
    assert funnel >= jb.LENGTH + 4.0
    # 쟁반은 2층 밑(18)보다 낮다: 미는 도구와 무는 손가락이 2층부터 걸리지 않는다
    assert tw.PAD_FACE + tw.PAD_RAMP[1] < jb.THICK - 8.0


def test_hub_flexure_holds_angle_and_spares_the_servo() -> None:
    f = tw.hub_flex()
    # 위아래로 무르다: 높이가 0.4 틀려 0.8을 당겨도 혼을 당기는 힘이 3 N 아래다
    assert 1.0 < f["위아래 단단함 [N/mm]"] < 4.0
    assert 0.5 < f["당김 0.4에서 혼을 당기는 힘 [N]"] < 2.0
    assert f["당김 0.8에서 혼을 당기는 힘 [N]"] < 3.0
    # 도는 쪽과 옆으로는 단단하다: 밀 때 걸리는 토크(셈 0.04 N·m)에 탑 면이 0.01 mm도 안 돈다
    assert f["도는 쪽 단단함 [N·m/rad]"] > 100.0 and f["옆 단단함 [N/mm]"] > 100.0
    assert f["미는 토크 0.04 N·m에 탑 면이 도는 양 [mm]"] < 0.01
    # 걸림턱까지 들리거나 서보가 멈춤 토크를 내도 팔의 늘어남이 1 % 아래다
    assert f["걸림턱까지(1.2) 들렸을 때 팔의 늘어남 [%]"] < 1.0
    assert f["멈춤 토크 0.52 N·m에서 팔의 늘어남 [%]"] < 1.0
    # 당김은 높이 오차 ±0.4를 받아도 늘 0보다 크고(판이 굴림대에 눌린다) 걸림턱에 닿지 않는다
    assert tw.PULL - 0.4 >= 0.0 and tw.PULL + 0.4 < tw.STOP_GAP
    # 팔 셋과 귀 셋이 판 가운데 구멍 안에서 서로 떨어져 있다 (팔 끝과 다음 귀 사이가 3 mm 넘는다)
    assert tw.ARM_SWEEP < 120.0 and tw.ARM_R[1] < tw.RING_IN - 2.0 and tw.HUB_R < tw.ARM_R[0] - 2.0
    half = math.degrees(tw.EAR[1] / tw.ARM_R[0])
    assert math.radians(tw.EAR_AZ - half - tw.ARM_SWEEP) * tw.ARM_R[0] > 3.0


def test_clearances_and_bolts() -> None:
    c = tw.checks()
    # 도는 것과 안 도는 것 사이 (판 높이는 굴림대가 정해 ±0.4 움직인다)
    for name in (
        "서보 몸통 윗면과 판 밑면 사이",
        "혼 테 밑과 서보 몸통 윗면 사이 (가장 많이 당겨졌을 때)",
        "누름쇠 볼트 머리와 판 밑면 사이",
        "굴림대 볼트 머리와 상판 나사 돋움 사이 (위아래)",
        "고리 벽 윗면과 판 밑면 사이",
        "치마 밑과 바닥 사이",
    ):
        assert c[name] >= 1.0 - 1e-9, (name, c[name])
    assert c["누름쇠 윗면과 통·귀 밑면 사이 (가장 많이 당겨졌을 때)"] >= 0.6 - 1e-9
    assert c["누름쇠 모서리와 걸림턱 사이 (반지름)"] > 0.5
    assert c["굴림대 볼트 머리와 치마 사이"] > 3.0 and c["굴림대와 바닥 사이"] > 5.0
    # 나사가 물린 길이
    assert c["굴림대 볼트가 고리 벽에 물린 길이"] > 6.0
    assert c["누름쇠 볼트가 기둥에 물린 길이"] > 6.0 and c["서보 밀기 나사가 물린 길이"] > 6.0
    assert c["상판 나사가 판에 물린 길이"] >= 5.0 and c["상판 나사 끝과 돋움 밑 사이"] >= 1.0
    # XL330 공식 도면(ROBOTIS X330, 2020-05-28): 혼 구멍은 지름 1.6, 깊이 3.0까지, M2 태핑이다. 통을 지난 나사가 이보다
    # 깊이 들면 서보 앞면에 닿는다. 당기기 전(통이 0.4 떠 있을 때)에도 다섯 바퀴쯤은 물린다
    into = c["혼 나사 M2가 혼에 드는 길이"]
    assert into <= tw.HORN_HOLE and into - tw.PULL > 2.0
    assert c["상자: M2 × 6이 기둥에 든 길이"] > 4.0
    # 서보 밀기 나사는 판을 얹기 전에 옆에서 조인다: ㄱ자 렌치의 짧은 쪽(18 mm)이 고리 벽 안에 든다
    assert c["서보 밀기 나사 머리와 고리 벽 사이 (렌치 자리)"] > 18.0
    # 판 살과 걸림
    assert c["굴림대 길 위의 판 살"] >= 2.4 - 1e-9
    assert c["귀와 걸림턱이 겹친 길이 (반지름)"] >= 0.6 - 1e-9
    assert c["판이 들릴 수 있는 높이 (당김 0.4일 때)"] == pytest.approx(0.8)
    # 혼 나사 머리는 쟁반 바닥 밑에 있고, 상판 나사 머리는 뒤 벽 밖에 있다
    assert c["혼 나사 머리(높이 2.0)가 쟁반 바닥보다 낮은 만큼"] > 1.0
    assert c["상판 나사 머리와 뒤 벽 사이"] > 3.0
    # 그리퍼: 1층을 위에서 놓을 때(손가락은 블록 홈 안)와 2층을 앞에서 양옆으로 물 때 쟁반 위로 9 mm 넘게 뜬다
    assert c["위에서 놓을 때 손가락 어깨(블록 윗면)와 쟁반 꼭대기 사이"] > 9.0
    assert c["앞에서 양옆으로 2층을 물 때 손가락 밑과 쟁반 꼭대기 사이"] > 9.0
    # 보드 밑 핀(잰 값 10, 검은 소켓 11 mm)이 바닥에 닿지 않는다 (12-14에 닿았다)
    assert c["보드 밑과 상자 바닥 사이 (핀 10, 소켓 11)"] >= 11.0 + 1.0
    # 상판 나사 넷은 한 방향으로만 맞는다
    az = set(tw.TOP_AZ)
    for turn in (90.0, 180.0, 270.0):
        assert {(a + turn) % 360.0 for a in az} != az, turn
    # 볼트 목록
    count: dict[str, int] = {}
    for size, n, _use in tw.BOLTS:
        count[size] = count.get(size, 0) + n
    assert count == {"M3 × 12": 6, "M3 × 10": 2, "M3 × 8": 5, "M2 × 5": 4, "M2 × 6": 4}
    assert len(tw.ROLLER_AZ) == 6 and tw.ROLLER_BOLT == 12.0 and tw.STRAP_BOLT == 10.0
    assert tw.TOP_BOLT == 8.0 and tw.SET_BOLT == 8.0 and tt.ORB_SCREW == 6.0


def test_wires_reach() -> None:
    c = tw.checks()
    # 서보에 딸려 온 18 cm 선이 벽의 따낸 자리를 넘고 선 홈을 지나 상자의 단자에 닿고 3 cm쯤 남는다
    assert c["서보 선이 쓰는 길이"] < tw.CABLE - 25.0
    # 고리 벽 밑의 굴은 플러그의 가장 작은 면보다 작다: 굴의 가장 긴 대각선이 그 면의 긴 변에 못 미친다 (12-22에 뽑은 뒤 알았다).
    # 그래서 선은 벽 꼭대기의 따낸 자리로 넘기고, 플러그는 어느 구멍도 지나지 않는다 (위가 트인 것은 아래 형상 시험)
    face = sorted(tw.PLUG)[:2]
    gw = tw.GROOVE[0] / 2
    eave, peak = tw.PASS_TOP - tw.SKIN, tw.PASS_TOP + gw - tw.SKIN
    assert max(math.hypot(2 * gw, eave), math.hypot(gw, peak)) < face[1]
    # 따낸 자리에는 가장 굵은 선 세 가닥이 나란히 눕고, 벽에 바짝 접혀도 벽 꼭대기보다 낮아 도는 판과 3 mm 넘게 뜬다
    n_az, n_width, n_depth = tw.NOTCH
    assert n_width >= 3 * tw.WIRE_OD + 1.0
    assert c["벽을 넘는 선과 도는 판 밑면 사이"] > tw.PLATE_UNDER - tw.RING_TOP
    assert max(z for *_xy, z in tw.notch_arc()) + tw.WIRE_OD / 2 < tw.RING_TOP
    # 굴림대 둘의 가운데라 양쪽으로 8 mm 넘게 떨어지고, 축 자리 돋움을 건드리지 않는다
    for az in tw.ROLLER_AZ:
        off = math.radians(abs((n_az - az + 180.0) % 360.0 - 180.0)) * tw.RING_FACE
        assert off - n_width / 2 - tw.BRG_OD / 2 > 8.0, az
    assert tw.RING_TOP - n_depth > tw.PASS_TOP + gw + 10.0  # 굴과 이어지지 않는다
    # 선 홈은 굴림대 축 자리 사이로 접시 테를 나간다
    ex = tw.groove_exit()
    assert math.hypot(ex[0], ex[1]) == pytest.approx(tw.BASE_R)
    az = math.degrees(math.atan2(ex[1], ex[0])) % 360.0
    assert min(abs(az - a) for a in tw.ROLLER_AZ) > 8.0
    # 나중 집게 상판: 판이 ±180° 돌 때 받침 안에서 쓰는 선 (셈)과 판 위로 남는 길이
    assert c["나중 집게 선이 받침 안에서 쓰는 길이 (±180°)"] < 135.0
    assert c["그 선이 판 위로 남는 길이"] > 45.0
    # 선 구멍은 휘는 팔 밖, 굴림대 고리 벽 안이다 (선이 서보 자리와 고리 벽 사이 고리 길에 논다)
    r, hw, _hl, _az = tw.WIRE_HOLE
    assert tw.RING_IN + 2.0 < r - hw and r + hw < tw.RING_BOSS[0]


@shapes
def test_parts_print_without_support() -> None:
    made = tw.printed()
    assert set(made) == set(tw.LABELS)
    fits = tw.coupons()
    assert set(fits) == set(tw.COUPON_LABELS)
    for name, (shape, up, color, preset, count) in {**made, **fits}.items():
        assert shape.is_valid and len(shape.solids()) == 1, name
        black = name in ("ttw_top_jenga", "ttw_fit_tray_a", "ttw_fit_tray_b")
        assert color == ("black" if black else "white") and count >= 1, name
        assert preset == "strength", name
        assert mid_layer_levels(shape, up) == [], name
        found = [a for a in air_walls(shape, up, wall_settings(preset)) if a.blocking]
        assert found == [], (name, [a.describe() for a in found])
        size = shape.bounding_box().size
        assert max(size.X, size.Y) < 250.0 and size.Z < 250.0, name
    # 걸치는 면: 받침은 가로 나사 구멍 일곱과 고리 벽 밑 선 길의 지붕뿐이다 (한 자리가 15 mm²를 넘지 않는다)
    for name in ("ttw_base", "ttw_fit_seat", "ttw_fit_axle", "ttw_strap"):
        shape, up, *_ = {**made, **fits}[name]
        over = overhangs(shape, up)
        assert over.total < 130.0 and over.largest < 15.0, (name, over.total, over.largest)
    # 판은 누름판 밑을 낮춘 두 띠(깊이 0.6, 폭 12)만 다리로 건넌다. 휘는 팔, 귀, 걸림턱은 걸치지 않는다
    shape, up, *_ = made["ttw_plate"]
    over = overhangs(shape, up)
    assert over.total == pytest.approx(over.flat) and 1500.0 < over.flat < 1900.0
    assert all(spot[1] == pytest.approx(1.0) for spot in over.spots)  # 높이 0.6 (반올림)
    for name in ("ttw_top_jenga", "ttw_sleeve", "ttw_fit_box", "ttw_fit_hub", "ttw_fit_tray_a"):
        shape, up, *_ = {**made, **fits}[name]
        assert overhangs(shape, up).total < 1.0, name


@shapes
def test_assembly_does_not_overlap_and_the_plate_turns_free() -> None:
    for az in (0.0, 37.0):
        parts = tw.assembly(az)
        assert tw.overlaps(parts) == {}, az
        gap, a, b = tw.spin_gap(parts)
        assert gap >= 1.0 - 1e-6, (az, gap, a, b)
    # 3D 페이지가 쓰는 이름과 색
    names = {name: color for name, _shape, color in tw.placed()}
    assert {
        "받침",
        "굴림대",
        "서보",
        "도는 판",
        "젠가 상판",
        "OpenRB-150",
        "서보 선",
    } <= set(names)
    assert set(names.values()) <= {"white", "steel", "servo", "cap", "camera"}


@shapes
def test_plate_hub_arms_ears_and_stops() -> None:
    plate = tw.plate()
    pt = tw.PLATE_TOP
    b = plate.bounding_box()
    assert (b.min.Z, b.max.Z) == pytest.approx((tw.SKIRT[2], pt))
    # 통은 혼 위에 당김만큼 떠서 뽑힌다 (조이면 내려와 판을 굴림대에 누른다)
    assert plate.is_inside((4.5, 0.0, pt - tw.HUB_T + 0.1))
    assert not plate.is_inside((4.5, 0.0, pt - tw.HUB_T - 0.1))
    assert pt - tw.HUB_T - tw.HORN_TOP == pytest.approx(tw.PULL)
    # 혼 나사 구멍 넷과 가운데 구멍
    for k in range(4):
        a = math.radians(45.0 + 90.0 * k)
        x, y = tw.X330_HORN_PCD * math.cos(a), tw.X330_HORN_PCD * math.sin(a)
        assert not plate.is_inside((x, y, pt - 1.0)), k
    assert not plate.is_inside((0.0, 0.0, pt - 1.0))
    rho = (tw.ARM_R[0] + tw.ARM_R[1]) / 2
    for az in tw.ARM_AZ:
        # 팔은 판 윗면 쪽 1 mm뿐이고 그 밑은 비었다
        a = math.radians(az + tw.ARM_SWEEP / 2)
        x, y = rho * math.cos(a), rho * math.sin(a)
        assert plate.is_inside((x, y, pt - tw.ARM_T + 0.1)), az
        assert not plate.is_inside((x, y, pt - tw.ARM_T - 0.2)), az
        # 팔의 안팎은 틈이다
        for r in (tw.ARM_R[0] - 1.5, tw.ARM_R[1] + 1.2):
            assert not plate.is_inside((r * math.cos(a), r * math.sin(a), pt - 0.5)), (az, r)
        # 귀 끝 밑에 걸림턱이 있고 그 사이가 STOP_GAP이다
        e = math.radians(az + tw.EAR_AZ)
        r = tw.EAR[0] - 0.3
        ear_under = pt - (tw.RING_IN - r) * tw.STOP_SLOPE
        at = (r * math.cos(e), r * math.sin(e))
        assert plate.is_inside((*at, ear_under + 0.1)), az
        assert not plate.is_inside((*at, ear_under - 0.1)), az
        assert not plate.is_inside((*at, ear_under - tw.STOP_GAP + 0.1)), az
        assert plate.is_inside((*at, ear_under - tw.STOP_GAP - 0.1)), az
    # 굴림대 길 홈, 선 구멍, 상판 나사 구멍과 돋움
    assert not plate.is_inside((tw.ROLLER_R, 0.0, tw.TRACK_Z - 0.2))
    assert plate.is_inside((tw.ROLLER_R, 0.0, tw.TRACK_Z + 0.2))
    assert not plate.is_inside((-tw.WIRE_HOLE[0], 0.0, pt - 2.0))
    for x, y in tw.top_bolts():
        assert not plate.is_inside((x, y, pt - 2.0))
        k = (tw.TOP_BOLT_R - 2.4) / tw.TOP_BOLT_R  # 구멍에서 판 축 쪽으로 2.4: 돋움의 살
        assert plate.is_inside((k * x, k * y, tw.PLATE_UNDER - tw.TOP_BOSS[1] + 0.3))
        assert not plate.is_inside((k * x, k * y, tw.PLATE_UNDER - tw.TOP_BOSS[1] - 0.3))


@shapes
def test_tray_grips_a_first_layer_and_lifts_off() -> None:
    top, plate = tw.top(), tw.plate()
    z = tw.TOWER_Z
    assert top.bounding_box().min.Z == pytest.approx(tw.PLATE_TOP)
    # 상판은 판 위에 얹혀 겹치지 않고, 위로 곧게 들려 빠진다
    assert solid(top & plate).volume < 0.01
    assert top.moved(Pos(0.0, 0.0, 2.0)).distance_to(plate) > 0.0
    # 기준 벽은 −x와 −y, 누름판과 뒤 벽은 +x와 +y
    assert top.is_inside((tw.DATUM - 1.5, 0.0, z + 2.0)) and top.is_inside(
        (0.0, tw.DATUM - 1.5, z + 2.0)
    )
    assert not top.is_inside((-tw.DATUM + 1.5, 0.0, z + 2.0))
    assert top.is_inside((0.0, tw.GUARD_IN + 1.5, z + 2.0)) and top.is_inside(
        (tw.GUARD_IN + 1.5, 0.0, z + 2.0)
    )
    free = tw.DATUM + tw.PRESSER.free
    for nub in tw.NUBS:
        for at in ((nub, free + 0.3), (free + 0.3, nub)):  # +y 쪽과 +x 쪽
            assert top.is_inside((*at, z + 2.0)), at  # 닿는 덩이
            assert top.is_inside((*at, tw.PLATE_TOP + 0.2)), at  # 바닥을 뚫고 판 윗면 높이에서 선다
        assert not top.is_inside((nub, free - 0.3, z + 2.0))
        # 누름판 벽과 그 뒤의 휘는 자리 (바닥이 뚫려 있다)
        mid_x = nub - tw.BEAM_L / 2
        assert top.is_inside((mid_x, tw.BEAM_IN + tw.PRESSER.t / 2, z + 2.0))
        assert not top.is_inside((mid_x, tw.BEAM_IN + tw.PRESSER.t + 1.0, z - 1.0))
        assert not top.is_inside((mid_x, tw.BEAM_IN - 0.3, z - 1.0))
        # 그 밑의 판 윗면은 낮춰져 있어 누름판이 끌리지 않는다
        for at in ((mid_x, tw.BEAM_IN + 0.4), (tw.BEAM_IN + 0.4, mid_x), (nub, free + 1.0)):
            assert not plate.is_inside((*at, tw.PLATE_TOP - tw.RELIEF / 2)), at
            assert plate.is_inside((*at, tw.PLATE_TOP - tw.RELIEF - 0.3)), at

    # 75 × 75 1층을 기준 벽에 붙여 놓으면 누름판 여섯에만 걸린다 (누름판이 그만큼 벌어진다). 74 mm는 걸리지 않는다
    def layer(width: float) -> float:
        lo = tw.DATUM + 0.001
        return solid(top & box(lo, lo + width, lo, lo + width, z + 0.9, z + 4.0)).volume

    press = jb.LENGTH - tw.PRESSER.free
    expect = 6 * press * 2 * tw.PAD_HL * 3.1
    assert layer(jb.LENGTH) == pytest.approx(expect, rel=0.03)
    assert layer(tw.PRESSER.free - 0.05) < 0.01
    # 가운데 구멍으로 혼 나사가 보이고, 상판 나사 구멍 넷이 판의 구멍 위에 온다
    assert not top.is_inside((tw.X330_HORN_PCD, 0.0, z - 1.0))
    for x, y in tw.top_bolts():
        k = (tw.TOP_BOLT_R - 2.5) / tw.TOP_BOLT_R
        assert not top.is_inside((x, y, z - 1.0)) and top.is_inside((k * x, k * y, z - 1.0))
        assert not plate.is_inside((x, y, tw.PLATE_TOP - 1.0))


@shapes
def test_base_seats_the_servo_and_routes_the_wire() -> None:
    base = tw.base()
    b = base.bounding_box()
    assert b.min.Z == pytest.approx(0.0) and b.size.Y == pytest.approx(2 * tw.BASE_R, abs=0.05)
    # x는 붙은 보드 상자의 바깥 벽(−x)에서 받침 테(+x)까지
    assert b.min.X == pytest.approx(tw.BOX_AT[0] - tw.BOX[1] / 2, abs=0.05)
    assert b.max.X == pytest.approx(tw.BASE_R, abs=0.05)
    # 서보는 자리에 앉고, 양옆 벽은 플러그 자리에서 위까지 트인다
    assert solid(base & tw.servo()).volume < 0.01
    assert base.is_inside((0.0, 5.0, tw.SERVO_SEAT - 0.3))
    (px0, px1), (py0, py1) = tw.X330_PLUG
    plug = ((px0 + px1) / 2, (py0 + py1) / 2)
    for s in (1.0, -1.0):
        assert not base.is_inside((s * plug[0], plug[1], tw.SKIN + 0.3)), s  # 플러그 자리
        assert base.is_inside((s * plug[0], plug[1], tw.SKIN - 0.3)), s  # 그 밑의 바닥 살
        assert not base.is_inside((s * (tw.POCKET_HX - 1.0), plug[1], tw.SERVO_SEAT + 5.0)), s
        assert base.is_inside((s * (tw.POCKET_HX - 1.0), -5.0, tw.SERVO_SEAT + 5.0)), s
        assert base.is_inside((s * (tw.POCKET_HX - 1.0), 20.0, tw.SERVO_SEAT + 5.0)), s
    # 선 홈이 −x 쪽 플러그 틈에서 접시 테 밖, 바닥판을 지나 상자 벽 앞까지 이어진다 (바닥 살이 남는다)
    for s_along in (2.0, 20.0, 31.0, 45.0, 55.0, 60.0, tw.channel_end() - 0.5):
        x, y, _ = tw._groove_frame(s_along)
        assert not base.is_inside((x, y, tw.SKIN + 0.5)), s_along
        assert base.is_inside((x, y, tw.SKIN - 0.3)), s_along
    # 선은 위에서 눕힌다: 서보의 왼쪽 틈에서 상자 앞까지 선 위를 막는 것이 없어, 플러그가 어느 구멍도 지나지 않는다.
    # 12-22에 뽑은 그대로(벽을 따내기 전)는 고리 벽이 길을 막는다
    printed = tw.base(notched=False)

    def blocked(shape: Compound) -> list[tuple[float, float, float]]:
        route = tw.cable_points()[2:-3]
        found = []
        for p, q in itertools.pairwise(route):
            for x, y, z in (p, tuple((u + w) / 2 for u, w in zip(p, q, strict=True))):
                lo = z + tw.WIRE_OD / 2 + 0.1
                if any(shape.is_inside((x, y, lo + 1.5 * k)) for k in range(24)):
                    found.append((x, y, z))
        return found

    assert blocked(base) == []
    assert blocked(printed) != []
    # 뽑은 받침에서 그 조각만 따내면 새 받침과 같다
    piece = tw.wire_notch()
    assert piece.volume == pytest.approx(7.0 * 5.0 * 2.5, rel=0.02)
    assert printed.volume - base.volume == pytest.approx(piece.volume, abs=0.1)
    assert solid(base & piece).volume < 0.01
    # 굴림대 축 구멍 여섯이 고리 벽을 뚫고, 통의 턱이 닿는 면이 평평하다
    for az in tw.ROLLER_AZ:
        a = math.radians(az)
        r = tw.RING_FACE - 3.0
        assert not base.is_inside((r * math.cos(a), r * math.sin(a), tw.ROLLER_Z)), az
        assert base.is_inside((r * math.cos(a), r * math.sin(a), tw.ROLLER_Z + 3.0)), az
    # 누름쇠는 서보 윗면에 닿고, 조이기 전에는 기둥에서 STRAP_PRELOAD만큼 뜬다
    strap = tw.strap()
    assert strap.bounding_box().min.Z == pytest.approx(tw.STRAP_BOSS[4] + tw.STRAP_PRELOAD)
    assert solid(strap & base).volume < 0.01 and solid(strap & tw.servo()).volume < 0.01
    assert strap.is_inside((0.0, 14.0, tw.BODY_TOP + 0.3))
    # 통: 굴림대 구멍에 드는 길이가 굴림대 폭보다 0.2 짧다 (볼트 머리가 안쪽 링을 누른다)
    assert tw.sleeve().bounding_box().size.Z == pytest.approx(tw.BRG_W - 0.2 + tw.SLEEVE_FLANGE[1])


@shapes
def test_board_box_takes_the_pins() -> None:
    bx = tw.board_box()
    assert bx.bounding_box().size.Z == pytest.approx(tw.BOX[2])
    for x, y in tw._board_holes():
        assert bx.is_inside((x + tw.STANDOFF_R - 0.4, y, tw.BOARD_Z - 0.2)), (x, y)
        assert not bx.is_inside((x, y, tw.BOARD_Z - 1.0)), (x, y)  # M2 구멍
    # 보드 밑은 핀 자리로 비어 있다
    assert not bx.is_inside((tw.BOARD_DX, 0.0, tw.BOX_FLOOR + 0.3))
    assert not bx.is_inside((tw.BOARD_DX, 0.0, tw.BOARD_Z - 0.3))
    # 보드가 상자와 겹치지 않고 기둥 위에 앉는다. 위가 트여 높은 부품이 벽 위로 보인다
    board = tw.board()
    placed_box = tw._box_place(bx)
    assert solid(board & placed_box).volume < 0.01
    assert board.bounding_box().min.Z == pytest.approx(tw.BOARD_Z)
    assert board.bounding_box().max.Z > tw.BOX[2]
    # 다이나믹셀 단자 앞의 벽이 트여 있다
    port = tw.dxl_port()
    assert not placed_box.is_inside((port[0] + 2.5, port[1], port[2]))


@shapes
def test_board_box_is_part_of_the_base() -> None:
    """보드 상자는 받침과 한 부품이다 (2026-12-15 사용자): 받침이 상자의 기둥을 품고, 바닥판이 받침 테와 상자를 잇는다.
    보드는 받침과 겹치지 않고, 선 홈 끝은 상자 벽에 닿지 않는다."""
    base = tw.base()
    a = math.radians(tw.BOX_TURN)

    def placed(x: float, y: float) -> tuple[float, float]:
        return (
            tw.BOX_AT[0] + x * math.cos(a) - y * math.sin(a),
            tw.BOX_AT[1] + x * math.sin(a) + y * math.cos(a),
        )

    for x, y in tw._board_holes():
        assert base.is_inside((*placed(x + tw.STANDOFF_R - 0.4, y), tw.BOARD_Z - 0.2)), (x, y)
        assert not base.is_inside((*placed(x, y), tw.BOARD_Z - 1.0)), (x, y)  # M2 구멍
    # 바닥판: 받침 테와 상자 벽 사이 (선 홈 밖)
    rim_x = -math.sqrt(tw.BASE_R**2 - tw.BOX_AT[1] ** 2)
    mid = ((rim_x + tw._box_wall_x()) / 2, tw.BOX_AT[1])
    assert base.is_inside((*mid, tw.FLOOR_T / 2))
    assert not base.is_inside((*mid, tw.FLOOR_T + 0.3))  # 바닥판 위는 비었다
    # 상자가 받침 둘레의 테 밖에 있어 도는 판(반지름 PLATE_R)과 멀다
    assert -tw._box_wall_x() > tw.BASE_R + 5.0
    assert solid(tw.board() & base).volume < 0.01
    # 상자 시험편은 받침에 붙는 상자와 같은 형상이다
    fit = tw._box_place(tw.coupons()["ttw_fit_box"][0])
    assert solid(fit & base).volume == pytest.approx(fit.volume, rel=1e-3)


@shapes
def test_coupons_are_cut_from_the_parts() -> None:
    # 통 시험편과 서보 자리 시험편, 축 시험편은 본 부품을 잘라낸 것이라 치수가 같다
    hub = tw.coupon_hub()
    assert hub.is_inside((4.5, 0.0, tw.PLATE_TOP - 0.3)) and hub.is_inside(
        (27.0, 0.0, tw.PLATE_TOP - 2.0)
    )
    assert hub.bounding_box().size.X == pytest.approx(58.0, abs=0.1)
    seat = tw.coupon_seat()
    assert solid(seat & tw.servo()).volume < 0.01
    assert seat.is_inside((tw.STRAP_BOLT_X + 2.2, 14.0, tw.STRAP_BOSS[4] - 1.0))
    axle = tw.coupon_axle()
    assert not axle.is_inside((tw.RING_FACE - 3.0, 0.0, tw.ROLLER_Z))
    # 통 셋은 지름만 다르다
    for od in (4.95, 5.0, 5.05):
        assert tw.sleeve(od).bounding_box().size.Z == pytest.approx(5.4)
    # 쟁반 시험 테: 가는 +y 약 · +x 중, 나는 +y 센 · +x 두꺼운. 블록 끝이 얹힐 턱이 남는다
    a, b = tw.coupon_tray(True), tw.coupon_tray(False)
    z = tw.TOWER_Z
    for tray, py, px in ((a, tw.SOFT, tw.MID), (b, tw.FIRM, tw.THICK)):
        assert tray.is_inside((0.0, tw.DATUM + 1.5, z - 1.0))
        assert not tray.is_inside((0.0, 0.0, z - 1.0))
        nub = tw.NUBS[1]
        assert tray.is_inside((nub, tw.DATUM + py.free + 0.2, z + 2.0))
        assert not tray.is_inside((nub, tw.DATUM + py.free - 0.2, z + 2.0))
        assert tray.is_inside((tw.DATUM + px.free + 0.2, nub, z + 2.0))
        assert not tray.is_inside((tw.DATUM + px.free - 0.2, nub, z + 2.0))
        mid = nub - tw.BEAM_L / 2
        assert tray.is_inside((tw.BEAM_IN + px.t - 0.1, mid, z + 2.0))
        assert not tray.is_inside((tw.BEAM_IN + px.t + 0.1, mid, z + 2.0))
