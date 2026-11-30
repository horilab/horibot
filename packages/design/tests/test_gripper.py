"""평행 그리퍼: 뽑을 수 있는 형상인지, 겹치지 않는지, 이가 물리는지, 박스 구멍에 맞는지, 무게와 나사."""

from __future__ import annotations

import math

import pytest
from build123d import Compound

from horibot_design.parts import flange
from horibot_design.parts import gripper as g
from horibot_design.parts import joint as j
from horibot_design.parts.shapes import COMB_PITCH, box, solid
from horibot_design.printcheck import LAYER, air_walls, mid_layer_levels, overhangs, wall_settings

# 부품 형상 시험: 평소에는 돌리지 않고, 부품 형상을 고쳤거나 뽑기 전에 --shapes로 돌린다 (루트 conftest.py)
pytestmark = pytest.mark.shapes


@pytest.mark.slow
def test_printed_parts_are_single_valid_solids_without_steep_overhang() -> None:
    printed = g.printed()
    assert set(g.LABELS) == set(printed)  # 출력 안내의 한글 이름
    for name, (shape, up, _color, _preset, _n) in printed.items():
        assert shape.is_valid, name
        assert len(shape.solids()) == 1, name
        over = overhangs(shape, up)
        # 걸치는 면은 양쪽이 붙은 짧은 다리뿐이다 (나사 머리 자리, 너트 홈과 창의 윗변)
        assert over.total - over.flat < 15.0, (name, over.total, over.flat)
        assert over.largest < 40.0, (name, over.largest)


@pytest.mark.slow
@pytest.mark.parametrize("opening", [0.0, 2 * g.grasp_x(), 30.0, g.OPEN_MAX])
def test_nothing_overlaps_at_any_opening(opening: float) -> None:
    # 플랜지 원판과 손목 몸통까지 넣고 본다. 이가 서로 파고들면 여기서 걸린다
    assert g.overlaps(g.assembly(opening)) == {}


@pytest.mark.slow
@pytest.mark.parametrize("opening", [0.0, 17.0, g.OPEN_MAX])
def test_sliders_run_free_and_teeth_mesh(opening: float) -> None:
    gaps = g.slide_gaps(opening)
    # 받침은 통로의 위아래와 옆벽에서 0.1 mm씩 뜬다
    assert gaps[("손가락 받침 1", "랙 집")] == pytest.approx(g.SLIDE_GAP, abs=0.02)
    assert gaps[("손가락 받침 1", "바닥판")] == pytest.approx(g.SLIDE_GAP, abs=0.02)
    # 이와 이 사이에 틈이 남되(파고들지 않고) 떨어져 있지 않다
    for k in (1, 2):
        assert 0.03 < gaps[(f"손가락 받침 {k}", "피니언")] < 0.15, gaps
    # 통로 속 나사 머리, 서보 앞면, 바닥판 구멍과 닿지 않는다
    assert gaps[("손가락 받침 1", "바닥판 나사 M3x8 1")] > 0.8
    assert gaps[("손가락 받침 2", "바닥판 나사 M3x8 2")] > 0.8
    assert gaps[("피니언", "바닥판")] > 0.25
    assert gaps[("피니언", "그리퍼 서보")] > 0.5
    assert gaps[("피니언", "바닥판 나사 M3x8 1")] > 1.5
    assert gaps[("손가락 1", "랙 집")] == pytest.approx(g.SHOULDER_GAP, abs=0.05)
    assert gaps[("그리퍼 플러그", "그리퍼 몸통")] > 0.8


@pytest.mark.slow
def test_servo_is_clamped_between_frame_and_floor() -> None:
    by = {p.name: p.shape for p in g.gripper_parts(0.0)}
    assert by["그리퍼 서보"].distance_to(by["그리퍼 몸통"]) < 0.01
    assert by["그리퍼 서보"].distance_to(by["바닥판"]) < 0.01
    # 닫으면 손가락 안쪽 면끼리, 받침끼리 닿는다 (닫힘 쪽 멈춤)
    assert by["손가락 1"].distance_to(by["손가락 2"]) < 0.01
    assert by["손가락 받침 1"].distance_to(by["손가락 받침 2"]) < 0.01


@pytest.mark.slow
def test_frame_sits_on_the_flange_pins_and_leaves_room_for_the_knobs() -> None:
    by = {p.name: p.shape for p in g.assembly(0.0)}
    for k in (1, 2):
        # 도구 핀은 몸통 윗판의 구멍 속에 있고(틈 0.15 ~ 0.18), 손나사 머리는 윗판에 앉는다
        assert 0.1 < by[f"도구 핀 MSH3-20 {k}"].distance_to(by["그리퍼 몸통"]) < 0.25
        assert by[f"손나사 M3x10 {k}"].distance_to(by["그리퍼 몸통"]) < 0.01
        # 손잡이는 옆벽의 창에 들어 몸통과 서보에 닿지 않는다
        assert by[f"손잡이 {k}"].distance_to(by["그리퍼 몸통"]) >= 0.25
        assert by[f"손잡이 {k}"].distance_to(by["그리퍼 서보"]) >= 0.8


@pytest.mark.slow
def test_gripper_clears_the_wrist_and_camera_when_j6_turns() -> None:
    gaps = g.sweep_gaps()
    near = {k: d for k, d in gaps.items() if "앞 관절" in k}
    assert min(d for k, d in gaps.items() if k not in near) >= 5.0, gaps
    # 앞 관절(J5) 출력 원판의 멈춤 귀 끝은 플랜지 면 높이까지 온다. 몸통의 밑을 깎아 그 위를 2 mm 넘게 띄운다
    assert near and min(near.values()) >= 2.0, near
    assert near["그리퍼 몸통 ↔ 앞 관절의 출력 원판"] < 5.0  # 귀가 검사에 들어 있다


@pytest.mark.slow
def test_fingertips_enter_the_box_hole_and_seat_on_the_cone() -> None:
    top = g.box_top()
    gx = g.grasp_x()
    # 닫은 손가락 끝은 구멍에 1.5 mm 넘는 틈을 두고 들어간다
    assert g.tip(0.0).distance_to(top) > 1.5
    # 벌리면 턱의 끝 모서리가 원뿔에 닿는다. 그 직전에는 떠 있고, 그때 목은 구멍 입구에 닿지 않는다
    assert 0.03 < g.tip(gx - 0.1).distance_to(top) < 0.1
    assert g.tip(gx).distance_to(top) < 0.01
    assert g.BOX_LIP_R - math.hypot(gx + g.NECK_U, g.NECK_HW) > 0.15
    # 손가락 끝은 구멍 바닥에 닿지 않는다
    assert g.BOX_HOLE_DEPTH - g.TIP_LEN >= 2.0


def test_pinion_fits_the_horn_and_the_travel_fits_the_servo() -> None:
    # 혼 볼트 머리 자리(반지름 3.1)가 이뿌리 원 안에 있다
    assert (g.RP - g.DED) - (7.0 + 3.1) > 0.8
    # 이끝이 뾰족해지지 않는다 (이끝 두께가 압출 두 줄 넘는다)
    rb = g.RP * math.cos(g.PA)
    tip_half = math.pi / (2 * g.TEETH) + g._inv(g.PA) - g._inv(math.acos(rb / (g.RP + g.ADD)))
    assert 2 * tip_half * (g.RP + g.ADD) > 0.8
    # 다 벌릴 때 서보가 도는 각이 한 바퀴의 절반보다 작다 (0/4095 경계에서 멀다)
    assert g.travel()["피니언이 도는 각 [°]"] < 180.0
    # 랙 팔은 어느 열림에서도 피니언 양옆으로 이 하나 넘게 남는다
    assert g.ARM_U[0] + g.OPEN_MAX / 2 < -g.PITCH and g.ARM_U[1] > g.PITCH


def test_screws_engage_and_do_not_bottom() -> None:
    c = g.screw_checks()
    length, bite = g.pinion_screw()
    assert length in g.PINION_SCREWS and 2.0 <= bite <= 3.4
    assert c["피니언 나사 끝과 서보 앞면 사이"] >= 0.5
    assert c["피니언 나사 머리 밑의 살"] >= 3.0
    assert c["바닥판 나사가 너트(2.4)를 지나간 길이"] >= 0.3
    assert c["귀 나사가 끝벽에 물린 길이"] >= 5.0
    assert c["끝벽 나사가 끝벽에 물린 길이"] >= 5.0
    assert c["끝벽 나사 끝과 구멍 바닥 사이"] >= 1.0
    assert c["손가락 나사가 너트(2.4)를 지나간 길이"] >= 0.5
    assert c["손가락 나사 머리 밑의 판 살"] >= 2.0


def test_geometry_keeps_the_camera_view_and_the_weight_cap() -> None:
    # D405가 랙 집의 밑 모서리 너머로 본다: 밑면의 반폭이 17 mm 안이고, 가장 넓은 곳도 18.5 mm 안이다
    assert g.HOUSE_HW - g.TUB_CHAMFER <= 17.0
    assert g.HOUSE_HW <= 18.5
    # 서보 뒷면 보스(4.1 mm)가 판 속 자리에 들고, 판에 1 mm 넘는 살이 남는다
    assert g.BACK_GAP + g.BOSS_REC[1] > (j.L1 - j.BOSS_TIP) + 0.3
    assert flange.ADAPTER_T - g.BOSS_REC[1] - flange.HEAD_POCKET[1] > 1.0
    # 선을 꽂는 틈이 도구 핀과 손나사 구멍에서 떨어져 있다
    for x, z in (*flange.TOOL_PINS, *flange.TOOL_SCREWS):
        dx = max(0.0, x - g.NOTCH_X)
        dz = max(0.0, abs(z) - g.NOTCH_HW)
        assert math.hypot(dx, dz) > 4.0, (x, z)


@pytest.mark.slow
def test_camera_sees_the_work_ahead_of_the_fingers() -> None:
    # 잡기 전 높이(도구 끝점보다 6 cm 앞)에서 D405가 도구 끝점 둘레의 80% 넘게 본다 (0017, 0029).
    # 이 높이에서는 랙 집만 화면을 가려서 손가락을 닫아도 같다 (카메라가 플러그만큼 밖에 있다, 0029)
    assert g.view_share(40.0) >= 0.80
    assert g.view_share(g.OPEN_MAX) >= 0.80
    assert g.view_share(0.0) >= 0.80


@pytest.mark.slow
def test_weight_stays_under_the_cap() -> None:
    m = g.mass_g()
    # 그리퍼 전체(플랜지에 앉는 판, 서보, 나사, 손나사, 선까지)가 140 g 안이다 (0017의 가정)
    assert sum(m.values()) < 140.0, m
    assert m["서보와 혼"] == pytest.approx(58.65, abs=0.01)
    # 무게 중심은 서보 쪽(플랜지에서 3 cm 남짓)에 있다. 손가락 끝(9.5 cm)까지 뻗은 길이에 견주어 손목에 가깝다
    lumps = g.mass_centers()
    total = sum(grams for grams, _ in lumps.values())
    assert total == pytest.approx(sum(m.values()), abs=0.01)
    assert sum(grams * at[1] for grams, at in lumps.values()) / total < 35.0


@pytest.mark.slow
def test_no_air_walls_or_mid_layer_faces_block_the_printed_parts() -> None:
    # 구멍이 뚫린 천장(귀와 피니언의 나사 머리 자리, 돋움의 너트 홈)은 첫 층을 구멍까지 덮는 막으로 했다. 귀와
    # 피니언은 막 그대로이고(벽 선이 살 위에서 꺾인다), 좁은 돋움은 막을 틈 셋으로 갈랐다. 수평면은 층 경계에 있다
    for name, (shape, up, _color, preset, _n) in g.printed().items():
        found = air_walls(shape, up, wall_settings(preset))
        assert [a.describe() for a in found if a.blocking] == [], name
        assert mid_layer_levels(shape, up) == [], name


def test_ceilings_keep_their_walls_and_seats() -> None:
    # 귀: 머리 자리 바깥 옆의 살이 벽 띠(Strength 6겹 2.45)보다 넓어 벽 선이 살 위에서 꺾인다
    assert g.LUG_HW - (g.TS[1] + g.LUG_POCKET_R) >= 2.6
    # 돋움: 너트 홈 옆 벽이 1.5 넘고(손목 몸통 돋움과 같은 기준), 천장의 틈이 벽 속에서 끝난 뒤로 벽 선 둘이 남는다
    wall = g.BOSS_HW - g.SLOT_NUT[0] / 2
    assert wall >= 1.5 and wall - 0.5 >= 0.85
    # 너트(꼭짓점 3.18)가 홈 입구 안에 있고, 맨 앞 빗살의 폭이 다른 빗살과 같다
    assert g.BOSS_X1 - g.FS[0] > 5.5 / math.sqrt(3)
    assert g.BOSS_X1 - g.FS[0] == pytest.approx(2 * COMB_PITCH)
    # 홈의 바닥과 천장, 나사 끝이 드는 구멍의 바닥, 머리 자리가 층 경계에 온다
    for h in (
        g.BOSS_NUT_H - g.SLOT_NUT[1] / 2,
        g.BOSS_NUT_H + g.SLOT_NUT[1] / 2,
        g.BOSS_NUT_H - 2.6,
        g.LUG_H0,
        g.HEAD_REC,
    ):
        assert abs(h / LAYER - round(h / LAYER)) < 1e-6, h
    c = g.screw_checks()
    assert c["바닥판 나사 끝과 구멍 바닥 사이"] >= 0.5
    assert c["바닥판 나사의 너트 위 살 (돋움)"] >= 2.0
    # 손가락의 너트 홈 폭은 검정 시험편이 가둔 범위 안이다: 육각 홈에서 저절로 드는 5.6 이상, 선 홈에서 안 도는 5.8 이하
    assert j.K_NUT_AF + 0.1 - 1e-9 <= g.FINGER_NUT_W <= j.K_NUT_SLOT[0] + 1e-9


@pytest.mark.slow
def test_end_wall_screws_have_walls_around_them() -> None:
    # 끝벽 나사는 통로 안쪽 면에서 2.6 mm에 있고, 그 둘레에 반지름 3.0의 돋움이 끝 면 밖으로 1.6 나온다
    x = g.TS[0]
    assert x == pytest.approx(g.IN_HL + 2.6) and g.END_OUT == pytest.approx(g.HOUSE_HL + 1.6)
    tap, free = j.M3_TAP / 2, j.K_M3_FREE / 2
    assert x - tap - g.IN_HL == pytest.approx(1.2)  # 조여 넣는 구멍과 통로 사이
    assert g.END_OUT - x - tap == pytest.approx(
        1.6
    )  # 조여 넣는 구멍과 돋움 끝 사이 (나사 지름의 절반 넘게)
    assert g.END_OUT - x - free == pytest.approx(1.3)  # 귀와 바닥판의 지나가는 구멍에서 끝까지
    assert g.END_OUT - x - 2.85 > 0.1  # 나사 머리가 귀 끝 안에 얹힌다
    # 랙 집의 끝 면은 그대로다 (돋움 사이와 바깥은 88.6 mm)
    tub, floor, frame = g.tub(), g.floor(), g.frame()
    for part in (tub, floor):
        bb = part.bounding_box()
        assert bb.size.X == pytest.approx(2 * g.END_OUT, abs=0.05)
        for sx in (1, -1):
            xa, xb = sorted((sx * (g.HOUSE_HL + 0.2), sx * (g.END_OUT + 1.0)))
            for z0, z1 in ((-1.0, 1.0), (g.TS[1] + g.END_BOSS_R + 0.5, g.HOUSE_HW)):
                probe = box(xa, xb, bb.min.Y - 1, bb.max.Y + 1, z0, z1)
                assert solid(part & probe).volume < 0.01
    # 조여 넣는 구멍 둘레의 살이 실제로 차 있다 (끝 쪽과 통로 쪽, 구멍 가운데 높이)
    ym = g._y((g.H_FLOOR + g.H_ARM1 - 1.5) / 2)
    for sx in (1, -1):
        for sz in (1, -1):
            for x0, x1 in ((x + tap + 0.1, g.END_OUT - 0.25), (g.IN_HL + 0.1, x - tap - 0.1)):
                xa, xb = sorted((sx * x0, sx * x1))
                probe = box(xa, xb, ym - 1, ym + 1, sz * g.TS[1] - 0.4, sz * g.TS[1] + 0.4)
                assert solid(tub & probe).volume == pytest.approx(probe.volume, rel=0.02)
    # 몸통의 귀는 돋움 끝까지 곧게 나오고, 나사 머리 자리는 귀 끝까지 같은 폭으로 터 있다
    assert frame.bounding_box().min.X == pytest.approx(-g.END_OUT, abs=0.01)
    y = g._y(g.LUG_H0 - 0.8)
    for sz in (1, -1):
        slot = box(-g.END_OUT - 0.5, -x, y - 0.5, y + 0.5, sz * g.TS[1] - 2.9, sz * g.TS[1] + 2.9)
        assert solid(frame & slot).volume < 0.01


@pytest.mark.slow
def test_wire_pocket_is_open_and_keeps_the_wire_up() -> None:
    frame = g.frame()
    (x0, zc), start, h = g.wire_exit()
    assert x0 == pytest.approx(g.CRADLE_X[0] - g.WALL) and start[0] == pytest.approx(x0 - 6.0)
    assert h == pytest.approx(g.EXIT_H[0] + j.WIRE_T / 2)
    ya = j.ATOP
    h0, h1 = g.EXIT_H

    def filled(probe: Compound) -> float:
        return solid(frame & probe).volume

    # 주머니는 끝벽 바깥에서 서보 밑 빈자리까지 뚫려 있다 (선 두께와 폭만큼)
    pocket = box(x0 - 0.5, -28.5, ya + h0 + 0.1, ya + h1 - 0.1, zc - 2.5, zc + 2.5)
    assert filled(pocket) < 0.01
    # 그 밑의 틈은 플랜지 면에서 주머니까지 뚫려 있고, 틈 양옆의 턱은 차 있다 (눕힌 선이 얹힌다)
    assert filled(box(x0 - 0.5, -28.5, ya + 0.1, ya + h0, zc - 0.8, zc + 0.8)) < 0.01
    for s in (1, -1):
        za, zb = sorted((zc + s * 1.3, zc + s * 2.6))
        chin = box(-29.6, -28.4, ya + 0.6, ya + h0 - 0.2, za, zb)
        assert filled(chin) == pytest.approx(chin.volume, rel=0.02)
    # 턱의 둥근 면은 반지름 3이고, 꼭대기가 턱을 받치는 살 안에 있다
    crest = -g.RELIEF_X - h0 + g.EXIT_CHIN_R / math.tan(math.radians(22.5))
    x_in = -(g.RELIEF_X - g.WALL * math.sqrt(2))
    assert g.EXIT_CHIN_R >= 3.0 and x_in - h0 < crest < x_in
    # 주머니의 턱은 서보 뒷면의 볼록한 판(플랜지 면 위 6.3)보다 낮아 서보와 겹치지 않는다
    assert h0 + j.WIRE_T < g.H_BACK - 1.9
    # 몸통 속의 선은 주머니에서 플러그까지 높이가 1 mm 안에서 바뀐다 (꺾이지 않는다)
    tail = g.wire_tail()
    assert tail[0][0] == pytest.approx(x0) and tail[-1][1] == pytest.approx(g.H_PLUG)
    assert max(p[1] for p in tail[:-1]) - min(p[1] for p in tail[:-1]) < 1.0
