"""휘는 손끝의 표식이 D405 컬러 눈에 보이는지 (studies/jenga_tool_view, jenga 갈래 007)."""

from __future__ import annotations

import numpy as np
import pytest

from horibot_design.parts import jenga_tools as tools
from horibot_design.studies import jenga_tool_view as tv


def test_checker_sees_the_ledge_marks_and_catches_hidden_ones(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """검사가 헛돌지 않는다. J6 0°에서 흔들지 않고 보면 양 끝 두 벌의 표식 여섯이 다 보이고, 덩이 표식은 1 mm 휨에 2화소
    넘게 움직인다. 같은 검사가 머리 끝 가까이(x 18)의 턱에 둔 표식은 머리에 가린다고, 턱 밑면의 표식은 뒷면이라고, 처음
    그림처럼 옆면(법선 −y)에 둔 표식은 비스듬하다고 잡는다."""
    front = tv.views(tools.LEAF, 0.0, shake=False)
    assert len(front) == 6 and [mv.why for mv in front] == [""] * 6
    assert all(mv.shift_px > tv.MIN_SHIFT_PX for mv in front if mv.mark.part == "mover")
    assert all(mv.incidence < 45.0 for mv in front)

    half = (tools.MARK_HALF, 0.0, 0.0)
    low = tools.SEAT_Z + tools.LEDGE_UP - tools.RULER
    x_out = (tools.MOVER_X[0] + tools.MOVER_X[1]) / 2
    fakes = [
        tools.Mark((-18.0, 0.0, low), (0.0, 0.0, 1.0), half, "frame", "a"),
        tools.Mark(
            (x_out, 0.0, tools.SEAT_Z + tools.LEDGE_UP), (0.0, 0.0, -1.0), half, "mover", "b"
        ),
        tools.Mark((x_out, -tools.BODY_HW, -45.0), (0.0, -1.0, 0.0), half, "mover", "c"),
    ]
    monkeypatch.setattr(tools, "mark_set", lambda leaf=tools.LEAF: fakes)
    near_head, back, side = tv.views(tools.LEAF, 0.0, shake=False)
    assert near_head.why.startswith("도구에 가림")
    assert back.why == "뒷면"
    assert side.why.startswith("비스듬") and side.incidence > tv.INCIDENCE_MAX


def test_shaking_moves_the_tool_both_ways_on_every_axis() -> None:
    labels = [label for label, _ in tv.shakes()]
    assert labels[0] == "" and len(labels) == 13


@pytest.mark.parametrize("leaf", tools.VARIANTS)
def test_marks_are_readable_over_the_j6_used_for_pushing(leaf: float) -> None:
    """밀기·눈금 자세에 쓰는 J6(REQUIRED_J6)마다 다 보이는 표식 한 벌이 있다 (흔든 자세까지)."""
    bad = tv.failures(leaf)
    assert not bad, "\n".join(bad)


def test_both_sets_are_readable_at_once_around_j6_zero_and_half_turn() -> None:
    """J6 ±10° 안과 180° ± 10° 안에서는 양 끝 두 벌이 다 보인다 (흔든 자세까지): 한 벌이 탑이나 손에 가려도 읽는다."""
    for j6 in (-10.0, 0.0, 10.0, 170.0, 180.0, 190.0):
        hidden = [
            f"{mv.mark.face}/{mv.mark.part}: {mv.why}"
            for mv in tv.views(tools.LEAF, j6)
            if not mv.seen
        ]
        assert not hidden, (j6, hidden)


def test_marks_sit_in_the_grooves_of_the_printed_shape() -> None:
    """표식 자리(mark_set)가 형상의 홈과 같다: 표식 가운데와 양 끝 가까이의 바로 밑(홈 깊이의 절반)은 비어 있고, 홈 옆(y로
    ±1.5 mm)과 줄 끝 바깥의 같은 깊이는 차 있다. 판 길이가 달라도 자리가 같다."""
    marks = tools.mark_set(tools.LEAF)
    assert all(tools.mark_set(leaf) == marks for leaf in tools.VARIANTS)
    body = tools.cartridge(tools.LEAF).solids()[0]
    depth = tools.MARK[1]
    for m in marks:
        at, half, n = np.array(m.at), np.array(m.half), np.array(m.normal)
        for s in (0.0, 0.9, -0.9):
            p = at + s * half - n * depth / 2
            assert not body.is_inside(tuple(p)), (m, s)
            for dy in (1.5, -1.5):
                assert body.is_inside(tuple(p + np.array([0.0, dy, 0.0]))), (m, s, dy)
        for s in (1.3, -1.3):
            assert body.is_inside(tuple(at + s * half - n * depth / 2)), (m, s)


def test_each_set_is_a_ruler_and_a_pointer_rising_outward() -> None:
    """벌마다 틀 표식 둘과 덩이 표식 하나다. 틀의 두 줄은 높이가 RULER만큼 다르고(화면 속 자), 덩이 줄은 틀의 높은 줄과
    같은 높이다(휘지 않았을 때 한 줄로 보인다). 턱은 바깥으로 갈수록 낮아지지 않는다: 카메라가 도구 축 쪽에서 보므로 안쪽
    턱이 높으면 바깥 턱의 줄을 가린다."""
    by_face: dict[str, list[tools.Mark]] = {}
    for m in tools.mark_set():
        by_face.setdefault(m.face, []).append(m)
        assert m.normal == (0.0, 0.0, 1.0) and m.half == (tools.MARK_HALF, 0.0, 0.0)
    assert set(by_face) == {"+x", "-x"}
    for marks in by_face.values():
        marks.sort(key=lambda m: abs(m.at[0]))
        assert [m.part for m in marks] == ["frame", "frame", "mover"]
        z = [m.at[2] for m in marks]
        assert z[1] - z[0] == pytest.approx(tools.RULER) and z[2] == pytest.approx(z[1])
        assert abs(marks[0].at[0]) - tools.MARK_HALF > tools.HEAD[0] / 2 + 5.0  # 머리 끝에서 띄운다
