"""관절 각 보정의 무게 모형 (horibot_design.masses, 0049의 5): data/masses.json이 지금 설계와 같은지."""

from __future__ import annotations

from horibot_design import masses


def test_masses_file_matches_the_design() -> None:
    # 설계를 고치고 build를 돌리지 않으면 여기서 걸린다: uv run python -m horibot_design.masses build
    assert masses.check() == []


def test_flange_link_sits_on_the_j6_axis() -> None:
    """링크 6의 무게 중심은 J6 축(링크 좌표계의 y) 위다: 보정은 J6 각에 기대지 않는다."""
    link6 = masses.content()["links"][5]
    assert link6["link"] == 6
    assert link6["center_m"][0] == 0.0 and link6["center_m"][2] == 0.0
