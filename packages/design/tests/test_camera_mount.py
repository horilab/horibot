"""손목 D405 받침과 손목 몸통의 돋움: 뽑을 수 있는 형상인지, 겹치지 않는지, J6를 돌릴 때 닿지 않는지, 선 받이."""

from __future__ import annotations

import pytest

from horibot_design.parts import camera_mount as cm
from horibot_design.parts import joint as j
from horibot_design.parts import wrist
from horibot_design.printcheck import (
    air_walls,
    mid_layer_levels,
    overhangs,
    wall_settings,
)
from horibot_design.studies import ur_arm

# 부품 형상 시험: 평소에는 돌리지 않고, 부품 형상을 고쳤거나 뽑기 전에 --shapes로 돌린다 (루트 conftest.py)
pytestmark = pytest.mark.shapes


@pytest.fixture(scope="module")
def parts() -> list[j.Part]:
    return cm.assembly("STS3215")


@pytest.mark.slow
def test_mount_is_a_single_valid_solid_printed_standing_on_its_foot() -> None:
    printed = cm.printed()
    assert set(cm.LABELS) == set(printed)  # 출력 안내의 한글 이름
    shape, up, _color, preset = printed["d405_mount"]
    assert shape.is_valid
    assert len(shape.solids()) == 1
    # 발의 안쪽 면(돋움에 닿는 면)이 바닥이다
    assert up == (0.0, 0.0, -1.0)
    assert shape.bounding_box().max.Z == pytest.approx(-wrist.MOUNT_Z, abs=0.01)
    # 걸치는 면: 비스듬한 면은 나사 구멍 둘레와 판의 옆 띠뿐이고(선 받이가 더하지 않는다), 수평인 면은 선 받이의 홈 밑
    # (타이 창의 위)이 기둥 둘 사이에 다리로 걸친 것뿐이다
    over, bare = overhangs(shape, up), overhangs(cm.body(), up)
    assert over.total - over.flat < 80.0, (over.total, over.flat)
    assert over.total - over.flat == pytest.approx(bare.total - bare.flat, abs=3.0)
    assert bare.flat < 1.0
    bridge = cm.rest_checks()["홈 밑이 다리로 건너는 길이 (10보다 작아야 한다, 0035)"]
    assert bridge < 10.0
    assert over.flat < bridge * (cm.GROOVE_D + 2 * cm.REST_SIDE) + 8.0
    # 막는 공중 벽 선과 층 가운데의 수평면이 없다
    assert [a for a in air_walls(shape, up, wall_settings(preset)) if a.blocking] == []
    assert mid_layer_levels(shape, up) == []


@pytest.mark.slow
def test_camera_and_mount_do_not_overlap_the_wrist(parts: list[j.Part]) -> None:
    solids = [p for p in parts if "핀" not in p.name and "손잡이" not in p.name]
    assert j.overlaps(solids) == {}
    cam = next(p for p in parts if p.name == "D405")
    body = next(p for p in parts if p.name == "손목 몸통")
    # 카메라는 그리퍼가 화면을 덜 가리게 앞·바깥으로 나와 있다: 원통과 30 mm 넘게 떨어진다
    assert cam.shape.distance_to(body.shape) > 30.0
    assert cm.LENS[1] - j.ATOP == pytest.approx(cm.LENS_AHEAD) and -cm.LENS[2] == pytest.approx(
        cm.LENS_R
    )
    # 받침의 발은 돋움 면에 앉는다 (틈 없이 닿는다)
    mount = next(p for p in parts if p.name == "D405 받침")
    assert mount.shape.distance_to(body.shape) < 0.01


@pytest.mark.slow
def test_plug_sits_on_the_inner_side_and_the_wire_runs_straight_to_the_rest(
    parts: list[j.Part],
) -> None:
    # 커넥터가 있는 옆면이 J6 축 쪽을 본다: ㄱ자 플러그가 카메라의 안쪽 옆면에 붙고 둘레와 PLUG_GAP 넘게 뜬다
    plug = next(p for p in parts if p.name == "D405 플러그")
    cam = next(p for p in parts if p.name == "D405")
    assert plug.shape.distance_to(cam.shape) < 0.01
    near = cm.plug_clearance(parts)
    assert min(near.values()) >= cm.PLUG_GAP, near
    # 선은 플러그의 J5 쪽(-x) 끝에서 나온 방향 그대로 곧게 선 받이의 끝까지 간다 (굽는 곳이 없다)
    run = cm.wire_run()
    assert len(run) == 2 and run[0] == pytest.approx(cm.to_servo(cm.wire_exit()))
    assert run[1] == pytest.approx(cm.hold_point())
    assert run[1][0] < run[0][0] and run[1][1:] == pytest.approx(run[0][1:])
    # 잡는 자리는 손목 2의 발 바닥보다 위이고, J5의 이음매 둘레(반지름 33.4 mm)보다 20 mm 넘게 밖이다
    assert cm.HOLD_H == pytest.approx(cm.hold_point()[0] - wrist.X_FOOT) and cm.HOLD_H > 3.0
    assert cm.HOLD_R > 33.4 + 20.0
    # 층으로 넘기는 길(안 될 때의 길)은 받침의 발 밑으로 돌아 뒷덮개 가운데에서 끝난다
    layer = cm.wire_run_layer()
    assert all(p[0] <= -cm.MOUNT_W / 2 - cm.WIRE_D / 2 - 1.0 for p in layer[2:])
    assert layer[-1][2] == 0.0 and layer[-1][1] == pytest.approx(j.BACK_OUT - cm.WIRE_D / 2)


@pytest.mark.slow
def test_turning_parts_clear_the_camera_by_2mm(parts: list[j.Part]) -> None:
    # J6를 멈춤 각까지 돌려도 플랜지 원판, 멈춤 기둥의 나사와 너트, 도구 어댑터가 카메라와 받침(선 받이 포함)에서 2 mm
    # 넘게 뜬다
    gaps = cm.sweep_gaps(parts)
    assert min(gaps.values()) >= 2.0, gaps
    # 그리퍼로 가는 서보 선이 나오는 자리도 카메라·플러그·받침과 5 mm 넘게 뜬다
    assert cm.gripper_cable_gap() > 5.0


def test_screws_engage_and_do_not_bottom() -> None:
    c = cm.screw_checks()
    # 카메라 뒷면 구멍은 나사가 4.0까지만 들어간다
    assert 2.5 <= c["카메라 나사가 카메라에 들어간 길이"] <= cm.CAM_HOLE_DEPTH - 0.5
    assert c["받침 나사가 너트(2.4)에 물린 길이"] == pytest.approx(j.NUT_T)
    assert c["받침 나사 끝과 나사 구멍 바닥 사이"] >= 0.5
    # 돋움의 나사 구멍은 원통 벽에 닿지 않는다
    assert c["돋움 나사 구멍 바닥과 원통 옆면 사이"] >= 1.0
    # 판은 바깥으로 얇아져도 바깥 나사의 머리 밑에 살이 남는다 (머리 자리의 바닥은 두 나사가 같은 높이다)
    assert cm.PLATE_T - cm.HEAD_REC >= 3.0 - 1e-9
    assert cm.PLATE_T_END > cm.PLATE_T - cm.HEAD_REC
    assert cm.PLATE_KNEE > -cm.CAM_HOLE_X + 3.1 + 1.0 and cm.PLATE_END > cm.CAM_HOLE_X + 3.1 + 1.5


def test_plate_keeps_the_camera_within_half_a_pixel() -> None:
    # 카메라 무게에 받침이 휘어 기우는 각이, 탄성 계수가 낮은 쪽(2.0 GPa)이어도 화소 반 칸보다 작다
    assert cm.tilt_under_weight(2.0) < cm.PIXEL_DEG / 2
    # 무게가 옆(J5 축 방향)으로 걸릴 때도 같다: 도구가 옆을 보는 자세(젠가의 밀기)에서 걸리는 방향이다
    assert cm.tilt_sideways(2.0)["합"] < cm.PIXEL_DEG / 2


def test_wire_pull_does_not_move_the_camera_or_yield_the_rest() -> None:
    pull = cm.pull_checks()
    # 평소 힘(0.2 N쯤)에 카메라가 기우는 각은 화소 반 칸의 1/5도 안 된다. 선이 당기는 힘은 팔의 뿌리로 들어간다
    assert pull["평소 힘에 기우는 각 [°]"] < cm.PIXEL_DEG / 2 / 5
    # 기준 힘(2 N)으로 당기는 동안에도 화소 반 칸 안이다 (놓으면 돌아온다)
    assert pull["카메라가 기우는 각, 평면 안 [°]"] < cm.PIXEL_DEG / 2
    assert pull["카메라가 기우는 각, 옆(x)으로 당길 때 [°]"] < cm.PIXEL_DEG / 2
    # 선 받이는 영구로 휘지 않고(테만 힘을 받는다고 본 위쪽 값), 발 나사는 손으로 조인 힘으로도 들뜨지 않는다
    assert pull["선 받이의 가장 큰 응력 [MPa]"] < cm.PLA_ALLOW_MPA
    assert pull["홈 가운데가 밀리는 거리 [mm]"] < 1.0
    assert pull["발 나사 하나에 필요한 누름 [N]"] < cm.SCREW_PRELOAD_N / 2


@pytest.mark.slow
def test_keys_reach_all_four_screws() -> None:
    # 가진 2.5 mm ㄱ자 렌치의 짧은 쪽(20 mm)이 나사 넷의 머리 위로 들어간다: 받침, 카메라, 플러그와 1 mm 넘게 뜬다
    assert cm.KEY_REACH == pytest.approx(20.0)
    gaps = cm.key_gaps()
    assert len(gaps) == 4 and min(gaps.values()) > 1.0, gaps


def test_bosses_stay_clear_of_the_cover_rim_and_the_lock_screw() -> None:
    # 돋움은 뒷덮개 테(원통 뒤 끝을 2.5 겹친다)보다 앞에 있다
    assert wrist.MOUNT_Y[0] > j.BACK_END + j.COVER_SKIRT + 0.5
    # 서보를 잠그는 벽 나사(x = 0, 머리 반지름 2.85)와 옆으로 1 mm 넘게 떨어져 있다
    assert wrist.MOUNT_X - wrist.MOUNT_HW > 2.85 + 1.0
    # 너트 홈이 돋움 안에 있다: 양옆 벽 1.5 넘게, 바닥 1.0 넘게
    w, _t, _roof = wrist.MOUNT_NUT
    assert wrist.MOUNT_HW - w / 2 >= 1.5
    assert wrist.MOUNT_Y[1] - (wrist.MOUNT_SCREW_Y + w / 2 / 0.866) >= 1.0
    # 받침의 발 나사 머리가 팔에 걸리지 않는다: 팔은 두 머리 사이에 있다
    assert wrist.MOUNT_X - 2.75 - cm.ARM_W / 2 >= 1.25
    shape = cm.mount()
    for x, y in wrist.mount_xy():
        head_edge = (x, y + 2.85 + 0.2, -(wrist.MOUNT_Z + cm.FOOT_T) - 0.5)
        assert not shape.solids()[0].is_inside(head_edge)


@pytest.mark.slow
def test_arm_model_uses_the_mount_masses() -> None:
    total = cm.mass_g() + sum(p.mass_g for p in cm.hardware())
    assert total == pytest.approx(ur_arm.D405_PLATE_MASS * 1000, abs=0.5)
    # 받침은 처음 그린 것(14.5 g)보다 무겁지 않다: 주 작업 영역 끝 칸의 어깨가 한계에 닿아 있다 (0031)
    assert cm.mass_g() <= 14.5


@pytest.mark.slow
def test_rest_holds_the_wire_just_below_the_plug(parts: list[j.Part]) -> None:
    x0, x1 = cm.rest_span()
    plug_end = cm.CAM_H / 2 - cm.PLUG_TOP - cm.PLUG_LEN
    c = cm.rest_checks()
    # 홈은 고무 끝 1.5 mm 밑에서 시작해 15 mm 안에서 끝나고, 손목 2의 발 바닥보다 위다
    assert plug_end - x1 == pytest.approx(cm.REST_GAP) and plug_end - x0 <= 15.0
    assert c["선 받이 끝에서 손목 2의 발 바닥까지"] > 3.0
    # 찍찍이 타이(폭 10, 한 겹 0.93)가 창을 지난다
    assert cm.TIE_SLOT[0] >= 10.0 + 0.5 and c["타이 창의 높이 (타이 두께 0.93)"] >= 3 * 0.93
    # 홈의 바닥은 선보다 넓어 선을 누르지 않고, 입구만 선보다 좁다. 놓인 선은 입구의 턱에 닿지 않는다
    assert cm.GROOVE_D > cm.WIRE_D > cm.GROOVE_MOUTH >= cm.WIRE_D - 0.3
    assert c["턱의 높이에서 놓인 선의 반폭과 입구 반폭의 차 (0보다 커야 선을 누르지 않는다)"] > 0.0
    assert c["홈 밑의 살"] >= 1.2
    # 벽의 밑 가장자리가 45°로 솟아도 끝에서 테가 온전하다
    assert c["벽의 끝에서 45° 선과 테 밑 사이 (0보다 커야 테가 온전하다)"] > 0.3
    low, path = cm.rest_low(), cm.rest_path()
    assert low[:2] == [0.0, 0.0] and low[2] < low[3]
    # 바닥에 닿는 벽은 돋움의 J5 쪽 옆면보다 J5 쪽으로 가지 않는다 (그 밑은 J5 서보 선이 도는 높이다)
    assert min(p[0] for p in path[:2]) >= -(wrist.MOUNT_X + wrist.MOUNT_HW) - 1e-9
    # 선 받이는 카메라, 플러그, 손목 몸통, 벽 나사와 떨어져 있다
    around = cm.rest_clearance(parts)
    assert min(around.values()) >= cm.PLUG_GAP, around
    # 선 받이의 벽이 플러그 밑을 지나서, 플러그는 2 mm도 밀려 나오지 못한다
    assert cm.plug_travel() <= 2.0


def test_plug_sits_where_it_was_measured() -> None:
    # 플러그 몸통의 위끝은 카메라 윗면에서 11.74 mm다 (잰 값). 고무 끝이 카메라 바닥면보다 2.0 mm 위, 팔의 J5 쪽
    # 옆면보다 12 mm 밖이다: 선 받이는 팔에서 곧게 낼 수 없다
    assert cm.PLUG_TOP == pytest.approx(11.74)
    plug_end = cm.CAM_H / 2 - cm.PLUG_TOP - cm.PLUG_LEN
    assert plug_end == pytest.approx(-cm.CAM_H / 2 + 1.96, abs=0.01)
    assert plug_end < -cm.ARM_W / 2 - 10.0
    assert cm.PROVISIONAL == ()


def test_rest_follows_the_plug(monkeypatch: pytest.MonkeyPatch) -> None:
    # 플러그가 붙는 자리(PLUG_TOP)를 바꾸면 선 받이가 그만큼 따라간다
    base = cm.rest_span()
    monkeypatch.setattr(cm, "PLUG_TOP", cm.PLUG_TOP + 2.0)
    moved = cm.rest_span()
    assert moved[0] == pytest.approx(base[0] - 2.0) and moved[1] == pytest.approx(base[1] - 2.0)
