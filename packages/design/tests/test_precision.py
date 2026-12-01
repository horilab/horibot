"""정밀도 재기 순서(docs/decisions/0012)가 찾은 길(data/scripts/precision/paths.json)과 지금 자세로 만든 것과 같은지 본다."""

from __future__ import annotations

from horibot_design.studies import precision as pr


def test_planned_paths_fit_the_current_poses() -> None:
    # 재는 자세나 이름 붙은 자세를 고치면 실패한다: uv run python -m horibot_design.studies.precision paths
    assert pr.path_problems() == []


def test_script_file_matches_the_planned_paths() -> None:
    # 순서 만들기를 고치고 파일을 다시 쓰지 않으면 실패한다: uv run python -m horibot_design.studies.precision script
    assert pr.SCRIPT_FILE.read_text(encoding="utf-8") == pr.script_text()


def test_caliper_distances_give_back_the_offsets() -> None:
    f = pr.feet()
    assert f.offsets(f.to_bracket, f.to_tower) == (0.0, 0.0)
    # 받침을 책상 옆 끝에서 2 mm 더 멀리(-y), 기둥을 받침 발에서 3 mm 더 멀리 놓았다
    bracket_dy, tower_dy = f.offsets(f.to_bracket + 2.0, f.to_tower + 3.0)
    assert (round(bracket_dy, 9), round(tower_dy, 9)) == (-2.0, -5.0)
