"""tools/motion_metrics.py: 판 하나의 이동 지표 (0032의 이동 한계와 확인 판)."""

import math
from itertools import pairwise

import numpy as np
import pytest

from tools import motion_metrics as mm

STEP = mm.STEP_DEG


def test_the_jerk_limited_move_time_matches_the_closed_form():
    # 30°를 30°/s, 60°/s², 300°/s³로: 가속이 붙는 데 0.2 + 0.5 s, 고르게 가는 동안 30 − 30 × 0.7 = 9° → 0.7 + 1.0 s
    assert mm.scurve_s(30, 30, 60, 300) == pytest.approx(1.7)
    assert mm.scurve_s(0, 30, 60, 300) == 0.0
    times = [mm.scurve_s(d, 30, 60, 300) for d in np.linspace(0.01, 40, 400)]
    assert all(b > a for a, b in pairwise(times)), "멀수록 오래 걸린다"


def test_the_model_time_is_decided_by_the_slowest_joint():
    moves = [
        mm.Move("joint", 50.0, 2.0, 2.0, 0, 100, np.array([30.0, 0, 0, 0, 60.0, 0]), np.zeros(6)),
    ]
    same = [[30.0, 60.0, 300.0]] * 6
    seconds, decided = mm.model_time(moves, same)
    assert seconds == pytest.approx(mm.scurve_s(60, 30, 60, 300))
    assert decided == {"J5": 1}
    faster_wrist = [[30.0, 60.0, 300.0]] * 4 + [[90.0, 180.0, 900.0]] * 2
    _, decided = mm.model_time(moves, faster_wrist)
    assert decided == {"J1": 1}


def test_a_stall_is_a_held_position_while_the_target_runs_ahead():
    target = np.arange(30, dtype=float)
    position = np.array([0.0] * 10 + list(range(10, 30)))  # 처음 10박자 그대로, 목표는 9칸 앞서 감
    assert mm.stalls(position, target) == 1
    assert mm.stalls(target - 1, target) == 0


def test_a_lasting_value_needs_the_whole_window():
    values = np.array([0, 5, 1, 2, 2, 2, 1, 9])
    assert mm.lasting(values, 3) == 2
    assert mm.lasting(values, 1) == 9
    assert mm.lasting(values, 20) == 0.0


def _log(
    target_deg: np.ndarray, position_deg: np.ndarray, speed_percent: float | None = 50.0
) -> mm.Log:
    """100 Hz 기록 하나와 그 전체를 이동 하나로 (끝에 2초 버티기)."""
    hold = np.repeat(target_deg[-1:], 200, axis=0)
    target = np.vstack([target_deg, hold]) / STEP
    position = np.vstack([position_deg, hold]) / STEP
    t = np.arange(len(target)) * mm.TICK_S
    move = {
        "kind": "move",
        "start": 0.0,
        "end": (len(target_deg) - 1) * mm.TICK_S,
        "speed_percent": speed_percent,
    }
    return mm.Log(
        t=t,
        position=np.round(position),
        target=np.round(target),
        load=np.zeros_like(target),
        moves=[move],
    )


def test_following_the_same_path_late_is_not_a_deviation_but_a_side_step_is():
    n = 400
    s = np.linspace(0, 1, n)[:, None]
    target = s * np.array([30.0, 20.0, 0, 0, 0, 0])
    late = np.vstack([target[:5], target[:-5]])  # 같은 길을 0.05초 늦게
    side = late + np.sin(np.pi * s) * np.array([0, 0, 0.5, 0, 0, 0])  # J3이 가운데에서 0.5° 비켜 감
    on_path = mm.deviation_mm(_log(target, late), mm.moves_of(_log(target, late)))
    off_path = mm.deviation_mm(_log(target, side), mm.moves_of(_log(target, side)))
    assert on_path[0][0] < 1.0
    assert off_path[0][0] == pytest.approx(math.radians(0.5) * mm.REACH_MM[2], abs=0.6)


def test_the_overshoot_after_a_move_counts_only_until_the_next_move():
    n = 300
    target = np.linspace(0, 30, n)[:, None] * np.array([1.0, 0, 0, 0, 0, 0])
    log = _log(target, target)
    end = len(target)
    log.position[end + 10 : end + 40, 0] += 4  # 멈춘 뒤 4칸 넘었다가 돌아온다
    moves = mm.moves_of(log)
    assert mm.overshoots(log, moves)[0] == [4.0]
    log.target[end + 50 :, 0] += 50  # 0.5초 뒤 다음 이동: 그 앞이 1초가 안 되니 보지 않는다
    log.position[end + 60 :, 0] += 50
    assert 0 not in mm.overshoots(log, moves)


def test_analyze_reports_every_metric_for_a_record():
    n = 400
    target = np.linspace(0, 1, n)[:, None] * np.array([40.0, 10.0, 0, 0, 0, 0])
    result = mm.analyze(_log(target, target), {"지금": [[30.0, 60.0, 300.0]] * 6})
    assert result["joint_moves"]["n"] == 1
    assert result["farthest_joint"] == {"J1": 1}
    assert result["models"]["지금"]["seconds"] == pytest.approx(
        mm.scurve_s(40, 30, 60, 300), abs=0.05
    )
    assert set(result["drag_seconds"]) == {"J1", "J2", "J3"}
    assert result["deviation_mm"]["n"] == 1
    assert "\n".join(mm.report(result))
