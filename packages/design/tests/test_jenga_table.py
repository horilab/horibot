"""돌림판 위 탑의 자세 표 (`studies/jenga_table.py`)의 시험."""

from __future__ import annotations

import numpy as np
import pytest

from horibot_design.studies import jenga as jg
from horibot_design.studies import jenga_table as jt

SPOT = jt.Spot(200.0, 192.0, 42.4)


@pytest.mark.parametrize("what", ["grab", "place"])
def test_hand_camera_is_on_the_tower_side_first(what: str) -> None:
    """문 채로 손을 뒤집을 수 없다: 놓는 자세의 카메라가 바깥쪽이면 카메라가 탑 쪽에 오게 문 블록을 놓을 수 없어, 옆면도 위층도 안 보이는
    자세로 물었다 (12-24 리허설 e2: 7층 −1을 빼다 탑이 무너졌다)."""
    k = 9 if what == "grab" else 14
    h = jg.arm(jg.OPEN_SIDE, jg.BLOCK_G)
    good = set()
    for side in (0.0, 16.0):
        t = SPOT.tower(side if k % 2 else side - 90.0)
        for _, layer, i, eta, rows in jt.work((SPOT, what, k, side)):
            seen = [row["seen"] for row in rows]
            assert seen == sorted(seen, reverse=True), (layer, i, eta)
            for row in rows:
                lens, _ = jg.camera_pose(h, np.radians(row["q_deg"]))
                across = float((lens * 1e3 - t.block(k, i)) @ t.axis(k))
                # 무는 곳은 탑 면(블록 가운데에서 −37.5 mm) 밖 20 mm쯤이다
                assert row["seen"] == (across > -60.0)
            good |= {i} if any(seen) else set()
    assert good == {-1, 0, 1}  # 자리마다 두 손 방향 가운데 하나는 있다
