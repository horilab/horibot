"""돌림판 위 탑의 자세 표 (`studies/jenga_table.py`)의 시험."""

from __future__ import annotations

import numpy as np
import pytest

from horibot_design.studies import jenga as jg
from horibot_design.studies import jenga_table as jt

SPOT = jt.Spot(200.0, 192.0, 42.4)


@pytest.mark.parametrize("what", ["grab", "place"])
def test_hand_camera_is_always_on_the_tower_side(what: str) -> None:
    """문 채로 손을 뒤집을 수 없다: 놓는 자세의 카메라가 바깥쪽이면 카메라가 탑 쪽에 오게 문 블록을 놓을 수 없어, 옆면도 위층도 안 보이는
    자세로 물었다 (12-24 리허설 e2: 7층 −1을 빼다 탑이 무너졌다)."""
    k = 9 if what == "grab" else 14
    h = jg.arm(jg.OPEN_SIDE, jg.BLOCK_G)
    good = set()
    for side in (0.0, 16.0):
        t = SPOT.tower(side if k % 2 else side - 90.0)
        for _, layer, i, _, rows in jt.work((SPOT, what, k, side)):
            for row in rows:
                lens, _ = jg.camera_pose(h, np.radians(row["q_deg"]))
                # 무는 곳은 탑 면(블록 가운데에서 −37.5 mm) 밖 20 mm쯤이다
                assert float((lens * 1e3 - t.block(layer, i)) @ t.axis(layer)) > -60.0
            good |= {i} if rows else set()
    assert good == {-1, 0, 1}  # 자리마다 두 손 방향 가운데 하나는 있다


def test_place_poses_can_step_aside_to_measure_and_leave() -> None:
    """놓기 전에 탑 옆으로 물러나 재고, 놓은 뒤 물러난다: 팔이 접혀 물러날 수 없는 자세를 먼저 골라 14층 가운데를 번번이 못 썼다
    (12-24 리허설 d1·d3·e2·f1·f3)."""
    h = jg.arm(jg.OPEN_SIDE, jg.BLOCK_G)
    t = SPOT.tower(-90.0)
    rows = {(i, eta): rows for _, _, i, eta, rows in jt.work((SPOT, "place", 14, 0.0))}
    assert all(rows[i, -1] for i in (-1, 0, 1))
    assert not any(rows[i, 1] for i in (-1, 0, 1))
    # 돌림판이 로봇에 가까우면, 손등을 10° 돌려 문 손은 정면에서 물러날 수 없고 판을 조금 더 돌려야 된다 (리허설 g1)
    near = jt.Spot(168.0, 192.0, 42.4)
    assert not any(row for *_, row in jt.work((near, "place", 14, 0.0)))
    assert all(row for *_, eta, row in jt.work((near, "place", 14, 8.0)) if eta < 0)
    # 도구가 로봇 쪽에서 들어가는 것은 판이 더 돌아 있어야 된다. 두 쪽이 다 있어야, 한쪽에 블록 끝이 나와 있어도 다른 쪽에서 놓는다
    assert max(jt.PLACE_SIDES) >= 32.0
    assert all(row for *_, row in jt.work((near, "place", 14, 32.0)))
    assert all(row for *_, row in jt.work((SPOT, "place", 16, 32.0)))
    _, down = jg.top_place_poses(t, 13, 0, -1, -1)
    aside = down.copy()
    aside[:3, 3] -= t.across(14) * jt.PEEK_MM[0] * 1e-3
    assert jg.free(h, jg.Scenes(t).get(h, ("full",), lambda: jg.tower_prims(t)), aside)
