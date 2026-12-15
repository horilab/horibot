"""휘는 손끝의 표식이 D405 컬러 눈에 보이는지 (studies/jenga_tool_view, jenga 갈래 007)."""

from __future__ import annotations

import pytest

from horibot_design.parts import jenga_tools as tools
from horibot_design.studies import jenga_tool_view as tv


def test_checker_sees_the_mark_face_and_not_its_back(monkeypatch: pytest.MonkeyPatch) -> None:
    """검사가 헛돌지 않는다. 처음 그림의 −y 면 표식은 J6 0°에서 화면 안에 들고 시선이 막히지 않으며 (비스듬함 한계만 넓혀
    흔들지 않고 본다), J6 180°에서는 뒷면이다. 덩이 표식은 1 mm 휨에 2화소 넘게 움직인다."""
    monkeypatch.setattr(tv, "INCIDENCE_MAX", 70.0)
    front = tv.views(tools.SOFT, 0.0, shake=False)
    assert [mv.why for mv in front] == [""] * len(front)
    assert all(mv.shift_px > tv.MIN_SHIFT_PX for mv in front if mv.mark.part == "mover")
    back = tv.views(tools.SOFT, 180.0, shake=False)
    assert all(mv.why == "뒷면" for mv in back)


def test_shaking_moves_the_tool_both_ways_on_every_axis() -> None:
    labels = [label for label, _ in tv.shakes()]
    assert labels[0] == "" and len(labels) == 13


@pytest.mark.xfail(
    strict=True,
    reason=(
        "처음 그림(12-15): 위 틀 표식이 머리 모서리에 가리고(흔든 자세), 표식 면을 61 ~ 65° 비스듬히 보며, +y 면 표식이"
        " 없어 J6 180° 둘레를 못 읽는다. 다시 그린 설계가 통과하면 이 표시를 뺀다"
    ),
)
@pytest.mark.parametrize("leaf", tools.VARIANTS)
def test_marks_are_readable_over_the_j6_used_for_pushing(leaf: float) -> None:
    """밀기·눈금 자세에 쓰는 J6(REQUIRED_J6)마다 다 보이는 표식 한 벌이 있다 (흔든 자세까지)."""
    bad = tv.failures(leaf)
    assert not bad, "\n".join(bad)
