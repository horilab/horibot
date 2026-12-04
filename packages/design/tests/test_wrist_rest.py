"""손목 받침 (0037): 뽑히는 형상인지, 높이 범위와 볼트, 쉬는 자세의 원통에만 닿는지, 깜빡 두고 켜도 걸리지 않는지."""

from __future__ import annotations

import pytest

from horibot_design.parts import joint as j
from horibot_design.parts import rest_shelf as rs
from horibot_design.parts import wrist_rest as wr
from horibot_design.printcheck import air_walls, mid_layer_levels, overhangs, wall_settings
from horibot_design.studies import wrist_rest as ws

# 부품 형상 시험: 평소에는 돌리지 않고, 부품 형상을 고쳤거나 뽑기 전에 --shapes로 돌린다 (루트 conftest.py)
pytestmark = pytest.mark.shapes

# 쉬는 자세를 고친 뒤(2026-12-03, J4 329°, J5 17.5°, 0037) 원통이 기울어, 2026-12-01에 블록과 같이 뽑은 받침이 맞지
# 않는다 (내릴 여유 1.7 mm, 테 사이 0.3 mm, 떠나는 길에서 2.1 mm³ 겹침). 받침을 새 자세에 다시 맞추면 뗀다 (docs/status.md)
NEW_REST_POSE = pytest.mark.xfail(
    strict=True, reason="쉬는 자세를 고친 뒤 손목 받침을 아직 다시 맞추지 않았다"
)


def test_parts_are_single_solids_that_print_without_support() -> None:
    made = wr.printed()
    assert set(made) == set(wr.LABELS)
    for name, (shape, up, color, preset) in made.items():
        assert shape.is_valid and len(shape.solids()) == 1, name
        # 흰색 0.20mm Standard: 젠가 블록과 같은 판에 올린다
        assert (color, preset) == ("white", "standard"), name
        over = overhangs(shape, up)
        assert over.total - over.flat < 1.0, (name, over.total, over.flat)
        assert mid_layer_levels(shape, up) == [], name
        found = [a for a in air_walls(shape, up, wall_settings(preset)) if a.blocking]
        assert found == [], (name, [a.describe() for a in found])
    # 걸치는 면은 안장의 끝 홈 하나뿐이다: 홈 폭(8.6 mm)을 건너는 다리이고 구멍이 없다
    saddle, up, _color, _preset = made["wrist_rest_saddle"]
    bridge = overhangs(saddle, up)
    assert bridge.flat == pytest.approx(2 * wr.NOTCH[1] * wr.SADDLE_T, rel=0.02)
    assert 2 * wr.NOTCH[1] < 10.0
    assert overhangs(made["wrist_rest_base"][0], (0.0, 0.0, 1.0)).total < 1.0
    assert overhangs(made["wrist_rest_wheel"][0], (0.0, 0.0, 1.0)).total < 1.0


def test_height_range_bolt_and_posts() -> None:
    checks = wr.checks()
    # 받칠 자리는 뒷덮개 테와 멈춤 나사 끝 사이이고, 안장은 양쪽으로 4 mm 넘게 남긴다 (손으로 2 mm 어긋나게
    # 놓아도 2 mm가 남는다)
    assert wr.SPAN[1] - wr.SPAN[0] > 39.0
    assert checks["안장과 뒷덮개 테 사이 (축 방향)"] > 4.0
    assert checks["안장과 멈춤 나사 끝 사이 (축 방향)"] > 4.0
    # 받침 면은 벽 나사 머리를 비킨 쪽에만 있고(2 mm 어긋나도 2 mm), 낮춘 면은 머리보다 2 mm 넘게 낮다
    assert checks["받침 면의 끝과 벽 나사 머리 사이 (축 방향)"] > 4.0
    assert checks["낮춘 면과 벽 나사 머리 사이"] > 2.0
    assert wr.WALL_SCREW_OUT == pytest.approx(1.05)
    # 볼트 M3 × 30: 가장 낮춰도 책상에 닿지 않고, 가장 올려도 바퀴의 너트를 다 지난다. × 25도 된다
    for bolt in (30.0, 25.0):
        c = wr.checks(bolt)
        assert c["가장 낮췄을 때 볼트 끝과 책상 사이"] > 1.0, bolt
        assert c["가장 올렸을 때 볼트 끝이 바퀴 너트 밑으로 지난 길이"] > 1.0, bolt
    assert checks["머리 밑의 살 (머리 자리와 너트 홈 사이)"] >= 2.4 - 1e-9
    assert checks["볼트 머리 윗면이 낮춘 면보다 낮은 깊이"] > 0.2
    # 기둥: 가장 올려도 안장의 홈에 5 mm 들어 있고, 가장 낮춰도 원통과 벽 나사 머리 밑에 있다
    assert checks["가장 올렸을 때 기둥이 안장의 홈에 든 길이"] >= 5.0
    assert checks["가장 낮췄을 때 기둥 꼭대기와 벽 나사 머리 사이"] > 1.5
    assert 0.25 <= checks["기둥과 홈 사이 (사방)"] <= 0.4
    # 바퀴는 양옆으로 4 mm 나와 손가락에 닿고, 기둥과 1 mm 넘게 뜬다
    assert checks["바퀴가 받침 몸통과 안장 옆으로 나온 길이"] >= 4.0
    assert checks["바퀴와 기둥 사이"] > 1.0
    # 층 경계: 바퀴의 너트 홈 바닥, 받침 몸통의 윗면과 기둥 꼭대기, 안장의 길이와 홈
    for value in (wr.WHEEL_T - wr.WHEEL_NUT, wr.TOP, wr.POST_TOP, wr.SADDLE_HL - wr.NOTCH[0]):
        assert value / 0.2 == pytest.approx(round(value / 0.2), abs=1e-6), value
    # 너트 홈은 흰색 시험편(fit1_nut_drops)의 값이다
    assert wr.NUT_SLOT == (5.6, 2.8) and j.NUT_AF == pytest.approx(5.6)


@pytest.mark.parametrize("lift", [0.0, wr.LIFT_MAX])
def test_parts_fit_together_without_overlap(lift: float) -> None:
    found = wr.fit_gaps(lift)
    for pair, (_d, volume) in found.items():
        assert volume < 0.01, (pair, volume)
    # 바퀴는 받침 몸통에 얹히고, 가장 낮추면 안장이 바퀴에 닿는다. 기둥과 홈은 0.3 mm 뜬다
    assert found[("손목 받침 몸통", "손목 받침 바퀴")][0] < 0.01
    assert found[("손목 받침 몸통", "손목 받침 안장")][0] == pytest.approx(0.3, abs=0.02)
    if lift == 0.0:
        assert found[("손목 받침 바퀴", "손목 받침 안장")][0] < 0.01
    # 볼트는 머리가 안장에 앉고 두 너트를 지난다
    bolt = next(p.name for p in wr.hardware(lift) if p.name.startswith("볼트"))
    assert found[("손목 받침 안장", bolt)][0] < 0.01
    assert found[(bolt, "너트 (안장)")][0] < 0.01 and found[(bolt, "너트 (바퀴)")][0] < 0.01


@pytest.mark.slow
@NEW_REST_POSE
@pytest.mark.parametrize("tool", [True, False])
def test_rest_touches_only_the_drum_in_the_rest_pose(tool: bool) -> None:
    q = ws.rest_pose(tool)
    # 원통 밑은 받침의 범위 안이고, 위아래로 2 mm 넘게 남는다 (실물 높이가 설계와 다를 몫)
    lift = wr.lift_for(ws.drum_bottom(q))
    assert 2.0 < lift < wr.LIFT_MAX - 2.0
    found = ws.gaps(tool, limit=6.0)
    # 닿는 것은 둘뿐이다: 안장의 받침 면에 원통, 받침 몸통의 바닥에 책상
    drum, desk = found.pop(ws.DRUM), found.pop("책상/책상")
    assert drum[0] < 0.02 and drum[1] == "손목 받침 안장"
    assert desk[0] < 0.02 and desk[1] == "손목 받침 몸통"
    for name, (d, piece, note) in found.items():
        assert d >= ws.GAP, (name, d, piece, note)
    # 바닥은 책상 위에 온전히 놓이고(베이스 쪽 것과 10 mm 넘게), 도구 끝 밑(스펀지 자리)을 막지 않는다
    for name, value in ws.footprint(tool).items():
        assert value > 10.0, (name, value)


@pytest.mark.slow
@NEW_REST_POSE
@pytest.mark.parametrize(
    ("tool", "j6", "shift"),
    [(True, 0.0, (0.0, 0.0)), (True, 90.0, (0.0, 5.0)), (False, 0.0, (0.0, 5.0))],
)
def test_arm_lifts_off_a_forgotten_rest(tool: bool, j6: float, shift: tuple[float, float]) -> None:
    # 쉬는 자세에서 시작하는 순서 파일의 첫 이동은 쉬는 자세 위다 (J2를 10° 세우고 J5를 0°로 되돌린다)
    path = ws.leave(tool, j6, steps=10, shift=shift)
    assert path[0][2] == ws.DRUM and path[0][1] < 0.02
    assert path[-1][0] == pytest.approx(rs.REST_ABOVE_LIFT)
    # 가는 동안 받침과 겹치지 않는다: 원통이 바로 위로 들리고(J2 1°에 1.8 mm), 3°부터는 손목의 어느 것도
    # 받침에 5 mm 안으로 오지 않는다 (D405가 받침 위를 지나간다)
    assert max(v for *_rest, v in path) <= 0.05
    dists = [d for _lift, d, _name, _v in path]
    assert dists[0] < dists[1] < dists[2] and dists[1] > 1.5 and dists[2] > 3.0
    assert min(dists[3:]) > 5.0, dists


def test_load_share_grows_with_lift_when_j4_swings_freely() -> None:
    rows = ws.load_share(True, (0.0, 1.0, 2.0))
    # 닿기만 해서는 받는 힘이 없고, 올린 만큼 받는다. J4가 헛돌면 1 mm에 손목 무게의 절반에 못 미친다
    assert rows[0]["받침이 받는 힘 [N]"] < 0.05
    shares = [r["손목 무게에서의 몫"] for r in rows]
    assert 0.1 < shares[1] < shares[2] < 0.5
    assert rows[0]["손목 무게 [N]"] == pytest.approx(5.4, abs=0.3)
