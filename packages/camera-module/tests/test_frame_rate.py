"""영상 흘림의 장 수 한도 (`FrameRate`): 찍은 때만으로 고른다."""

import itertools
import random

from horibot_camera_module.module import FrameRate


def taken(rate: FrameRate, times: list[float]) -> list[float]:
    out = []
    for t in times:
        if rate.due(t):
            rate.took(t)
            out.append(t)
    return out


def test_a_camera_at_the_same_rate_keeps_every_frame_despite_jitter() -> None:
    # 2026-12-08 손목 10분 재기의 D405 5장/s: 간격 평균 199.78 ms, 196.88~202.55 ms
    rng = random.Random(8)
    times = [0.0]
    for _ in range(3046):
        times.append(times[-1] + 199.78 + rng.uniform(-2.9, 2.8))
    gaps = [b - a for a, b in itertools.pairwise(times)]
    assert sum(g < 199 for g in gaps) > 100, (
        "지난 장에서 199 ms로 고르던 규칙은 이 장들을 건너뛰었다"
    )
    assert taken(FrameRate(5.0), times) == times


def test_a_faster_camera_is_thinned_to_the_rate_without_bursts() -> None:
    times = [i * 1000 / 30 for i in range(30 * 60)]  # 30장/s 1분
    out = taken(FrameRate(5.0), times)
    assert 300 <= len(out) <= 305, "1분에 5장/s (여유 1 %)"
    gaps = [b - a for a, b in itertools.pairwise(out)]
    assert min(gaps) >= 99, "반 주기보다 붙여 흘리지 않는다"
    assert abs(sorted(gaps)[len(gaps) // 2] - 200) < 1e-6, "대개 여섯 장마다 하나"


def test_a_slower_camera_and_a_stalled_one_keep_every_frame_without_catching_up() -> None:
    assert len(taken(FrameRate(5.0), [i * 333.3 for i in range(30)])) == 30
    rate = FrameRate(5.0)
    before = taken(rate, [i * 1000 / 30 for i in range(30)])
    after = taken(rate, [3000 + i * 1000 / 30 for i in range(30)])  # 2초 끊겼다가 이어짐
    assert after[0] == 3000, "이어진 첫 장을 흘린다"
    assert len(before) <= 6 and len(after) <= 6, "끊긴 동안 몫을 몰아서 흘리지 않는다"


def test_capture_time_going_backwards_starts_over() -> None:
    rate = FrameRate(5.0)
    taken(rate, [100_000 + i * 200 for i in range(10)])
    out = taken(rate, [50_000 + i * 200 for i in range(10)])  # 시계를 갈아 타 50초 거꾸로
    assert len(out) == 10, "거꾸로 간 뒤로도 같은 빠르기로 흘린다"
