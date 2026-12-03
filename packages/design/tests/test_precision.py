"""정밀도 재기 순서(docs/decisions/0012)가 찾은 길(data/scripts/precision/paths.json)과 지금 자세로 만든 것과 같은지 본다."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from horibot_design.studies import precision as pr

# 찾은 길이 지금 자세와 맞지 않는다 (2026-12-03에 D405 받침과 쉬는 자세를 바꿨다). 다시 찾으면 새 D405가 대기 자세에서
# 게이지와 옮겨 가는 길의 여유(30 mm)를 5.1 mm 넘어 길이 나오지 않는다. 다음 다이얼 재기 전에 대기 자세부터 다시 정하고
# 길을 다시 찾은 뒤 뗀다 (docs/status.md)
STALE_PATHS = pytest.mark.xfail(
    strict=True, reason="D405 받침과 쉬는 자세를 바꾼 뒤 정밀도 재기의 길을 다시 찾지 못했다"
)


@STALE_PATHS
def test_planned_paths_fit_the_current_poses() -> None:
    # 재는 자세나 이름 붙은 자세를 고치면 실패한다: uv run python -m horibot_design.studies.precision paths
    assert pr.path_problems() == []


@STALE_PATHS
def test_script_file_matches_the_planned_paths() -> None:
    # 순서 만들기를 고치고 파일을 다시 쓰지 않으면 실패한다: uv run python -m horibot_design.studies.precision script
    assert pr.SCRIPT_FILE.read_text(encoding="utf-8") == pr.script_text()


def test_caliper_distances_give_back_the_offsets() -> None:
    f = pr.feet()
    assert f.offsets(f.to_bracket, f.tower_to_edge) == (0.0, 0.0)
    # 기둥 발의 바깥 옆면은 책상 오른쪽 끝(-y)에서 놓을 자리(10 mm)에 있다
    assert abs(f.tower_to_edge - pr.TOWER_EDGE_GAP) < 0.5
    # 받침을 책상 왼쪽 끝(+y)에서 2 mm 더 멀리(-y), 기둥을 책상 오른쪽 끝(-y)에서 3 mm 더 멀리(+y) 놓았다
    bracket_dy, tower_dy = f.offsets(f.to_bracket + 2.0, f.tower_to_edge + 3.0)
    assert (round(bracket_dy, 9), round(tower_dy, 9)) == (-2.0, 3.0)


@STALE_PATHS
def test_the_way_out_of_rest_and_to_the_far_poses_is_straight_and_wide() -> None:
    # 쉬는 자세에서는 쉬는 자세 위를 거쳐 대기 자세로 곧게, 대기 자세에서 먼 자세로 곧게 간다 (비집고 돌아가는 길을 쓰지 않는다)
    paths = pr.planned()["paths"]
    assert len(paths[pr.FIRST_PATH]) == 3
    assert all(len(paths[f"{tag} {pr.FAR_PATH}"]) == 2 for tag in "①②")
    assert pr.TRANSIT_MARGIN >= 30.0
    # 순서는 시작과 끝에만 사람을 기다린다
    pauses = [line for line in pr.script_text().splitlines() if line.startswith("pause = ")]
    assert len(pauses) == 2


def _taught_file(folder: Path, name: str, **over: object) -> Path:
    """가르치기 도구(tools/dial_teach.py)가 쓰는 꼴의 파일: 두 팔 모양 모두 계획한 재기 자세를 누른 자세로."""
    shapes = {}
    for tag, spot in zip("①②", pr.spots(), strict=True):
        shapes[tag] = {
            "bottom_deg": np.degrees(spot.poses["밑"]).tolist(),
            "press_deg": np.degrees(spot.poses["재기"]).tolist(),
            "touch_above_bottom_mm": 8.0,
        }
    body = {
        "taught_at": "2026-12-02T15:00:00",
        "scene": "자리",
        "fake_contact_mm": None,
        "shapes": shapes,
    }
    body.update(over)
    path = folder / name
    path.write_text(json.dumps(body, ensure_ascii=False), encoding="utf-8")
    return path


def test_taught_press_poses_are_used_only_when_they_fit(tmp_path: Path) -> None:
    good = pr.taught(_taught_file(tmp_path, "good.json"))
    assert sorted(good.press) == ["①", "②"] and good.taught_at.startswith("2026-12-02")
    assert all("쓴다" in note for note in good.notes)
    # 시험용(가짜 닿음), 멈춘 가르치기, 다른 자리에서 가르친 것은 쓰지 않는다
    for name, over, word in (
        ("fake.json", {"fake_contact_mm": 9.0}, "시험용"),
        ("stopped.json", {"stopped": "새 사진이 오지 않는다"}, "멈췄다"),
    ):
        got = pr.taught(_taught_file(tmp_path, name, **over))
        assert got.press == {} and word in got.notes[0], got.notes
    moved = pr.taught(_taught_file(tmp_path, "moved.json"), scene="다른 자리")
    assert moved.press == {} and "다른 자리에서 가르쳤다" in moved.notes[0]
    # 한 팔 모양만 가르쳤으면 그 모양만 쓴다
    one = json.loads((tmp_path / "good.json").read_text(encoding="utf-8"))
    del one["shapes"]["②"]
    (tmp_path / "one.json").write_text(json.dumps(one, ensure_ascii=False), encoding="utf-8")
    assert sorted(pr.taught(tmp_path / "one.json").press) == ["①"]
    # 계획한 재기 자세에서 너무 먼 누른 자세(J1을 5° 돌린 것: 옆으로 2 cm쯤)는 쓰지 않는다
    far = json.loads((tmp_path / "good.json").read_text(encoding="utf-8"))
    far["shapes"]["①"]["press_deg"][0] += 5.0
    (tmp_path / "far.json").write_text(json.dumps(far, ensure_ascii=False), encoding="utf-8")
    got = pr.taught(tmp_path / "far.json")
    assert sorted(got.press) == ["②"] and any("①" in n and "쓰지 않는다" in n for n in got.notes)
    # 밑의 자세가 계획과 다르면(다른 길로 갔다) 쓰지 않는다
    off = json.loads((tmp_path / "good.json").read_text(encoding="utf-8"))
    off["shapes"]["②"]["bottom_deg"][2] += 2.0
    (tmp_path / "off.json").write_text(json.dumps(off, ensure_ascii=False), encoding="utf-8")
    assert sorted(pr.taught(tmp_path / "off.json").press) == ["①"]


def test_a_taught_press_pose_replaces_the_planned_one_in_the_queries(tmp_path: Path) -> None:
    good = pr.taught(_taught_file(tmp_path, "good.json"))
    names = [q["name"] for q in pr.approach_queries(good.press)]
    assert not any(name.endswith("밑 → 재기") for name in names)
    asked = pr.taught_queries(good.press)
    assert [q["name"] for q in asked] == ["① 밑 → 재기", "② 밑 → 재기"]
    for q, spot in zip(asked, pr.spots(), strict=True):
        assert math.isclose(q["to"][1], math.degrees(spot.poses["재기"][1]), abs_tol=1e-3)
        assert q["ignore"] == ["바늘"]
    # 가르친 것이 없으면 계산한 재기 자세를 다가가는 구간에서 묻는다
    assert sum(q["name"].endswith("밑 → 재기") for q in pr.approach_queries({})) == 2
    assert pr.taught_queries({}) == []
