"""사진 거르기와 지켜보기 (2026-12-02 첫 판에서 생긴 일): 모서리가 한 줄로만 보인 사진에서 풀이가 멈추지 않는지, 왜곡을
휘고 펴면 제자리인지, 지켜보기가 보드가 다 보이지 않는 첫 보드 자세에서 세우라고 하는지."""

from __future__ import annotations

from typing import Any

import numpy as np

from horibot_camera_calibration import simulate, solve, watch, wrist
from horibot_camera_calibration.board import Board
from horibot_camera_calibration.solve import View

BOARD = Board()
K = np.array([[649.747, 0.0, 632.671], [0.0, 648.1, 359.595], [0.0, 0.0, 1.0]])
COEFFS = np.array([-0.052516, 0.059577, -0.000246, 0.000545, -0.019824])
SIZE = (1280, 720)


def _to_camera(x: float = -0.02, y: float = -0.06, z: float = 0.35) -> np.ndarray:
    """보드 → 카메라: 보드를 곧게 보고, 보드 원점이 카메라 좌표의 (x, y, z)에 있다."""
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


def _pixels(to_camera: np.ndarray) -> np.ndarray:
    p = BOARD.corners() @ to_camera[:3, :3].T + to_camera[:3, 3]
    return p[:, :2] / p[:, 2:3] * np.array([K[0, 0], K[1, 1]]) + np.array([K[0, 2], K[1, 2]])


def test_a_view_with_one_row_of_corners_is_not_used() -> None:
    pixels = _pixels(_to_camera())
    every = np.arange(len(pixels), dtype=np.int64)
    row = every[: BOARD.cols - 1]  # 첫 줄의 여섯 개
    assert solve.spread(BOARD, row) < 1e-9
    assert solve.spread(BOARD, every[: 2 * (BOARD.cols - 1)]) >= solve.MIN_SPREAD
    one_row = View(np.zeros(6), row, pixels[row])
    assert not solve.usable(BOARD, one_row)
    assert (
        solve.board_pnp(BOARD, one_row, K) is None
    )  # OpenCV를 부르지 않는다 (첫 판은 여기서 오류로 멈췄다)
    assert wrist.board_pose(one_row, BOARD, K) is None
    whole = View(np.zeros(6), every, pixels)
    pose = solve.board_pnp(BOARD, whole, K)
    assert pose is not None
    assert np.allclose(pose[1], _to_camera()[:3, 3], atol=1e-6)


def test_bending_and_straightening_pixels_cancel() -> None:
    flat = np.array([[700.0, 100.0], [1200.0, 650.0], [640.0, 360.0], [900.0, 400.0]])
    bent = simulate.distort(flat, K, COEFFS)
    assert float(np.abs(bent - flat).max()) > 3.0  # 화면 귀에서는 여러 화소 휜다
    assert np.allclose(wrist.straighten(bent, K, COEFFS), flat, atol=0.01)
    assert wrist.straighten(bent, K, None) is bent


SCRIPT = """name = "t"
joints = ["j1", "j2", "j3", "j4", "j5", "j6"]
[[steps]]
hold_s = 4 # 사진: 홈 처음
[[steps]]
hold_s = 10 # 사진: 보드 01 가
[[steps]]
hold_s = 4 # 사진: 보드 02 나
"""


def _plan(corners: np.ndarray) -> dict[str, Any]:
    pose = {"q_rad": [0.0] * 6, "corners_px": corners.tolist()}
    return {
        "camera": {"width": SIZE[0], "height": SIZE[1], "occluded_px": 654.0},
        "poses": [{"label": "가", **pose}, {"label": "나", **pose}],
    }


def _feed(
    watcher: watch.Watcher, frames: list[np.ndarray], start: float
) -> tuple[list[str], float]:
    lines, t = [], start
    for image in frames:
        lines += watcher.feed(t, image)
        t += 0.2
    return lines, t


def _moving(n: int) -> list[np.ndarray]:
    """팔이 움직이는 동안의 사진: 화면 전체가 장마다 바뀐다."""
    return [np.full((SIZE[1], SIZE[0], 3), 40 if k % 2 else 220, np.uint8) for k in range(n)]


def _run(board_frame: np.ndarray, corners: np.ndarray, flicker: int = 0) -> list[str]:
    """쉬는 자세(flicker장 동안 화면이 바뀐다: 카메라를 켤 때의 밝기 맞추기, 앞을 지나간 손) → 홈으로 가는 첫 움직임
    (12.8초) → 홈 처음 → 보드 01."""
    blank = np.full((SIZE[1], SIZE[0], 3), 150, np.uint8)
    watcher = watch.Watcher(_plan(corners), SCRIPT, BOARD)
    lines, t = _feed(watcher, [*_moving(flicker), *[blank] * 50], 0.0)  # 쉬는 자세: 세지 않는다
    assert lines == [] and not watcher.moved
    more, t = _feed(watcher, _moving(64), t)
    lines += more
    more, t = _feed(watcher, [blank] * 15, t)  # 홈 처음
    lines += more
    more, t = _feed(watcher, _moving(8), t)
    lines += more
    more, t = _feed(watcher, [board_frame] * 20, t)  # 보드 01
    lines += more
    return lines + watcher.finish()


def test_the_watcher_passes_a_board_seen_where_the_plan_expects_it() -> None:
    to_camera = _to_camera(x=0.03)
    image = simulate.render(BOARD, K, to_camera, SIZE, occluded_px=654.0)
    lines = _run(image, _pixels(to_camera))
    assert any("홈 처음" in line for line in lines)
    board = [line for line in lines if "보드 01 가" in line]
    assert len(board) == 2 and all("24/24" in line and "좋음" in line for line in board), lines
    assert not any(line.startswith(watch.STOP) for line in lines)


def test_a_flicker_before_the_start_does_not_shift_the_holds() -> None:
    # 2026-12-02 둘째 판: 시작 전 쉬는 자세에서 화면이 2초 바뀌었다. 그 뒤의 쉬는 자세를 첫 버티기로 세면 홈 자세가
    # 보드 01이 되어 세우라고 한다
    to_camera = _to_camera(x=0.03)
    image = simulate.render(BOARD, K, to_camera, SIZE, occluded_px=654.0)
    lines = _run(image, _pixels(to_camera), flicker=10)
    assert any(line.startswith("[01] 홈 처음") for line in lines), lines
    assert not any(line.startswith(watch.STOP) for line in lines), lines


def test_the_watcher_says_stop_when_the_gripper_hides_half_the_board() -> None:
    # 첫 판처럼 광축을 보드 가운데에 겨눈 자리: 보드의 왼쪽 반이 그리퍼 뒤에 있다
    to_camera = _to_camera(x=-0.0875)
    image = simulate.render(BOARD, K, to_camera, SIZE, occluded_px=654.0)
    lines = _run(image, _pixels(to_camera))
    board = [line for line in lines if "보드 01 가" in line]
    assert board and all("모자람" in line for line in board), lines
    assert sum(line.startswith(watch.STOP) for line in lines) == 1  # 한 번만 알린다


def test_the_watcher_says_stop_when_the_picture_size_is_not_the_planned_one() -> None:
    watcher = watch.Watcher(_plan(_pixels(_to_camera())), SCRIPT, BOARD)
    lines = watcher.feed(0.0, np.zeros((480, 640, 3), np.uint8))
    assert len(lines) == 1 and lines[0].startswith(watch.STOP) and "640×480" in lines[0]
