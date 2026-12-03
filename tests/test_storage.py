"""용량 정리 도구(tools/storage.py)의 줄이기 셈: 실행 기록의 버티기 때와 장 이름으로 남길 것과 지울 것을 가른다."""

import json
from pathlib import Path

from tools import storage

SCRIPT = """name = "시험"
[[steps]]
move = "home"
[[steps]]
hold_s = 2 # 사진: 보드 1
[[steps]]
move = "rest"
[[steps]]
hold_s = 3
"""


def _run(folder: Path, t0: float) -> Path:
    """t0에 시작해 단계 1(움직임) 0 ~ 1 s, 2(버티기) 1 ~ 3 s, 3(움직임) 3 ~ 5 s, 4(버티기) 5 ~ 8 s인 실행 기록."""
    folder.mkdir(parents=True)
    (folder / "meta.json").write_text(
        json.dumps({"t0_unix_s": t0, "script": SCRIPT}), encoding="utf-8"
    )
    rows = ["t_s,step,mode"]
    for k in range(81):
        t = k * 0.1
        step = 1 if t < 1 else 2 if t < 3 else 3 if t < 5 else 4
        rows.append(f"{t:.1f},{step}-{'hold' if step % 2 == 0 else 'move'},0")
    (folder / "samples.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
    return folder


def test_hold_steps_are_the_steps_with_hold_s() -> None:
    assert storage.hold_steps(SCRIPT) == {2, 4}


def test_hold_windows_cover_the_holds_with_a_margin(tmp_path: Path) -> None:
    run = _run(tmp_path / "2026-12-04_010000_run-hori1", 1000.0)
    windows = sorted(storage.hold_windows(run, margin_s=1.0))
    assert windows == [(1000.0, 1003.9), (1004.0, 1009.0)]
    # 시각이 없는 옛 기록은 버티기를 알 수 없다
    old = tmp_path / "old"
    old.mkdir()
    (old / "meta.json").write_text(json.dumps({"script": SCRIPT}), encoding="utf-8")
    (old / "samples.csv").write_text("t_s,step\n0.0,1-move\n", encoding="utf-8")
    assert storage.hold_windows(old) == []


def test_frames_outside_the_holds_are_dropped_and_other_files_kept() -> None:
    windows = {"run-a": [(1000.0, 1003.9)], "run-b": [(2000.0, 2001.0)]}
    files = [
        ("0000001000500_color.jpg", 10),  # 1000.5 s: run-a의 버티기 안
        ("0000001000500_depth.png", 20),
        ("0000001500000_color.jpg", 30),  # 1500 s: 버티기 밖
        ("0000002000999.jpg", 40),  # 셀 카메라 장, run-b 안
        ("frames.csv", 5),
        ("meta.json", 6),
        ("sweep-pauses.jpg", 7),
    ]
    p = storage.plan(files, windows)
    assert p.drop == ["0000001500000_color.jpg"]
    assert p.drop_bytes == 30
    assert p.keep_bytes == 10 + 20 + 40 + 5 + 6 + 7
    assert p.runs == ["run-a", "run-b"]


def test_frame_and_folder_times() -> None:
    assert storage.frame_time("1796312938336_color.jpg") == 1796312938.336
    assert storage.frame_time("1796192523404.jpg") == 1796192523.404
    assert storage.frame_time("frames.csv") is None
    assert storage.folder_time("2026-12-04_010149_run-hori1") is not None
    assert storage.folder_time("notes") is None
