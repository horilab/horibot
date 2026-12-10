"""젠가 블록과 젠가 자세 검토: 블록이 뽑히는 형상인지, 홈이 손가락 끝에 맞는지, 미는 자세의 기하가 맞는지."""

from __future__ import annotations

import subprocess
from pathlib import Path

import numpy as np
import pytest

from horibot_design.parts import gripper as gp
from horibot_design.parts import jenga as jb
from horibot_design.printcheck import air_walls, mid_layer_levels, overhangs, wall_settings
from horibot_design.statics import frame_poses
from horibot_design.studies import jenga as jg
from horibot_design.studies.packaging import DEG, MM


@pytest.mark.slow
def test_blocks_print_flat_without_support() -> None:
    printed = jb.printed()
    assert set(jb.LABELS) == set(printed)
    for name, (shape, up, color, preset, _n) in printed.items():
        assert shape.is_valid and len(shape.solids()) == 1, name
        over = overhangs(shape, up)
        assert over.flat < 1.0, (name, over.flat)  # 수평으로 걸치는 면이 없다
        assert not mid_layer_levels(shape, up), name
        assert not [a for a in air_walls(shape, up, wall_settings(preset)) if a.blocking], name
        assert color == "white" and preset == "standard"
    # 둘째 판: 블록 21개와 얇은 블록 셋 (판 하나에 퍼지 선을 피해 들어가는 가장 많은 수)
    assert {name: v[3:] for name, v in printed.items()} == {
        "jenga_block": ("standard", 21),
        "jenga_block_thin": ("standard", 3),
    }


def test_block_outline_and_thin_block() -> None:
    bb = jb.block().bounding_box()
    assert (bb.size.X, bb.size.Y, bb.size.Z) == pytest.approx((75.0, 25.0, 18.0), abs=1e-6)
    assert jb.block(jb.THIN).bounding_box().size.Z == pytest.approx(17.8, abs=1e-6)
    # 한 층 얇은 블록도 수평면이 층 경계에 있다
    assert round(jb.THIN / 0.2) * 0.2 == pytest.approx(jb.THIN)


def test_end_faces_have_four_grooves_with_different_spacing() -> None:
    """양 끝면의 세로 홈 넷 (jenga 0001): 간격이 서로 달라 D405의 두 눈 영상에서 옆 줄을 같은 줄로 짝짓지 않는다."""
    gaps = np.round(np.diff(jb.END_MARK_Y), 6)
    assert len(gaps) == 3 and len(set(gaps)) == 3
    w, d = jb.GROOVE
    cut = jb.block(ends=False).volume - jb.block().volume
    # 홈 여덟이 끝면을 위아래로 지난다 (깎은 모서리에서는 덜 판다)
    assert cut == pytest.approx(8 * w * d * (jb.THICK - 2 * jb.EDGE), rel=0.05)


@pytest.mark.slow
def test_groove_fits_the_finger_tips() -> None:
    fit = jb.fit()
    assert fit["닫은 손가락 끝과 홈 사이"] > 2.0
    assert fit["잡았을 때 손가락 끝과 블록 사이 (닿는다)"] < 0.02
    assert fit["0.3 mm 더 벌리면 겹치는 부피 [mm³]"] > 0.1  # 턱이 경사에 걸린다
    assert fit["잡았을 때 손가락 목과 입구 사이"] > 0.05
    assert fit["홈 옆벽"] >= 5.0 and fit["홈 밑의 살"] >= 6.0
    assert 2 * jb.grasp_x() < gp.OPEN_MAX
    room = jb.insert_room()
    assert room["길이 쪽 [mm]"] >= 2.0 and room["폭 쪽 [mm]"] >= 2.0


def test_push_pose_puts_the_finger_in_the_block_slot() -> None:
    """미는 자세: 미는 손가락의 줄기 가운데가 블록의 가운데 선 위에 있고, 손가락의 폭 13 mm가 세로로 선다. 도구 -x
    손가락으로 밀면(finger -1) 같은 자리에서 플랜지가 도구 축 둘레로 반 바퀴 돈다 (J6만 180° 다르다)."""
    t = jg.TOWER
    h = jg.arm(jg.OPEN_PUSH, 0.0)
    depths = (-jg.STANDOFF, 0.0, jg.PUSH_DEPTH / 2, jg.PUSH_DEPTH)
    for layer, i, sign, side in ((4, 0, 1, 1), (9, 1, -1, -1), (14, -1, 1, -1)):
        d = sign * t.axis(layer)
        plus = jg.push_poses(t, layer, i, sign, side)
        for finger in (1, -1):
            poses = jg.push_poses(t, layer, i, sign, side, finger)
            for depth, T, P in zip(depths, poses, plus, strict=True):
                rot, origin = T[:3, :3], T[:3, 3] / MM
                tip = origin + rot @ np.array([finger * jg.PUSH_TIP_X, 0.0, gp.H_TIP])
                want = t.block(layer, i) - d * jg.BLOCK_L / 2 + d * depth
                assert tip == pytest.approx(want, abs=1e-6)
                assert rot[:, 2] == pytest.approx(d, abs=1e-9)  # 도구 축이 미는 방향
                assert abs(rot[2, 1]) == pytest.approx(1.0, abs=1e-9)  # 손가락의 폭 방향이 세로
                # 다른 손가락은 탑 밖에 있다
                other = origin + rot @ np.array([-finger * jg.PUSH_TIP_X, 0.0, gp.H_TIP])
                across = abs(float((other - t.center) @ t.across(layer)))
                assert across - gp.SHANK_U / 2 > jg.BLOCK_L / 2 + 2.0
                assert origin == pytest.approx(P[:3, 3] / MM, abs=1e-9)
                assert rot == pytest.approx(P[:3, :3] @ np.diag([finger, finger, 1.0]), abs=1e-9)
    assert h.robot.lower[3] == pytest.approx(20 * DEG)


def test_face_view_matches_the_first_block_photos() -> None:
    """블록 15개 첫 판(2026-12-05, 5층 탑)의 끝면 앞 30 mm 자세에서 찍은 사진: 먼 손가락으로 미는 3층 가운데는 그리퍼
    몸통이 끝면을 다 가렸고, 카메라 쪽 손가락으로 미는 4층 +1은 끝면과 손가락이 같이 보였다. 관절 각은 그 판의 순서
    파일(설계의 밀기 줄)이다."""
    t = jg.TOWER
    h = jg.arm(jg.OPEN_PUSH, 0.0)
    photos = (
        (3, 0, -1, 1, (-146.491, -84.167, -27.701, 291.869, 123.509, -90.0), False),
        (4, 1, -1, -1, (-94.946, -79.631, -31.977, 291.608, 85.054, 90.0), True),
    )
    for layer, i, sign, side, q_deg, seen in photos:
        q = np.radians(q_deg)
        d = sign * t.axis(layer)
        face = t.block(layer, i) - d * jg.BLOCK_L / 2
        scene = jg.scene_of(h, jg.tower_prims(t, 5, slot=(layer, i)))
        view = jg.face_view(h, scene, q, face, -d, t.across(layer))
        assert view.seen is seen
        assert view.color == (pytest.approx(0.93, abs=0.05) if seen else 0.0)
        axis_point = face - d * jg.STANDOFF - jg.push_side(t, layer, sign, side) * jg.PUSH_TIP_X
        camera = (jg.eyes(h, q)[0] / MM - axis_point) @ jg.push_side(t, layer, sign, side)
        assert bool(camera > 0) is seen  # 보인 쪽은 카메라 쪽 손가락으로 밀었다


def test_pushes_use_the_camera_side_finger_at_one_j6() -> None:
    """밀기는 카메라 쪽 손가락으로 끝면을 보며 J6 PUSH_J6에 민다 (jenga 0006). 먼 손가락으로 미는 줄은 끝면이 다
    가린다. 카메라 쪽 줄이 없는 5층 가운데는 먼 손가락으로 민다."""
    sc = jg.Scenes(jg.TOWER)
    found = jg.pushes(sc, 9, 0, 1)
    pick = jg.pick_push(found)
    assert pick is not None and pick.watched
    assert pick.camera > 0 and pick.j6 == pytest.approx(jg.PUSH_J6)
    path = jg.push_ok(sc, 9, 0, 1)
    assert path is not None and np.allclose(path[0], pick.path[0])
    far = [p for p in found if p.camera < 0]
    assert far and all(p.view.color == 0.0 for p in far)
    # 카메라 쪽 줄은 J6 +90°와 -90° 둘 다 있다 (다른 손가락으로 J6만 반 바퀴)
    assert {round(p.j6) for p in found if p.camera > 0 and p.view.seen} == {90, -90}
    fallback = jg.pick_push(jg.pushes(sc, 5, 0, -1))
    assert fallback is not None and not fallback.watched and fallback.camera < 0


def test_flange_pose_matches_the_arm_model_tool_frame() -> None:
    """flange_pose의 도구 좌표가 팔 모델의 도구 좌표(ur_arm.TOOL_ROT)와 같다: 도구 끝점이 준 자리에 온다."""
    h = jg.arm(jg.OPEN_GROOVE, 0.0)
    T = jg.pick_pose(200.0, -100.0, 30 * DEG)
    sols = h.ik.solve(T)
    assert len(sols) > 0
    flange = frame_poses(h.robot, sols[0])[-1]
    tcp = flange[:3, 3] + flange[:3, 2] * gp.H_TCP * MM
    assert tcp / MM == pytest.approx((200.0, -100.0, jg.BLOCK_T - jg.GROOVE_DEPTH), abs=1e-4)
    assert flange[:3, 2] == pytest.approx((0.0, 0.0, -1.0), abs=1e-6)


def test_blocked_rules() -> None:
    from horibot_design.studies.packaging import Hit

    assert jg.blocked([Hit("도구", "탑", 0.0005)]) is not None  # 탑과 2 mm 안
    assert jg.blocked([Hit("도구", "탑", 0.0005)], ("도구",)) is None  # 미는 손가락은 닿기 전까지
    assert jg.blocked([Hit("도구", "탑", -0.001)], ("도구",)) is not None
    assert jg.blocked([Hit("아래팔", "책상 여유", 0.001)]) is not None
    assert jg.blocked([Hit("J4 집", "J5 집", 0.001)]) is None  # 팔의 부품끼리는 겹칠 때만


@pytest.mark.slow
def test_chosen_tower_spot_removes_a_middle_block_and_stacks() -> None:
    """고른 탑 자리에서 가운데 층의 블록 하나를 밀고 잡아 빼는 줄과, 맨 위 층을 쌓는 줄이 있다."""
    sc = jg.Scenes(jg.TOWER)
    assert jg.removable(" ".join(jg.remove_ways(sc, 9, 0)))
    assert jg.stack_ok(sc, jg.LAYERS, 0) is not None
    assert jg.on_desk(jg.TOWER) and jg.rest_clear(jg.TOWER)


def test_layer_three_is_skipped_because_the_gripper_body_meets_the_desk() -> None:
    """3층을 옆에서 물면 그리퍼 몸통 끝이 책상에서 기준(3 mm) 안이고, 4층은 넉넉하다."""
    assert jg.SKIP_LAYERS == 3
    assert jg.BLOCK_T * 2.5 - gp.HOUSE_HL < jg.DESK_GAP
    assert jg.BLOCK_T * 3.5 - gp.HOUSE_HL > jg.DESK_GAP + 10.0


def test_module_check_that_did_not_run_is_not_read_from_an_old_answer(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """로봇 모듈 check가 0(다 지남)과 1(막힌 물음이 있고 답은 썼다) 밖으로 끝나면 멈추고, 지난 답을 읽지 않는다.
    2026-12-10 밤 도는 로봇 모듈이 실행 파일을 잡고 있어 cargo가 다시 짓지 못했는데(101) 지난 답을 읽었다."""
    monkeypatch.setattr(jg, "PUSH_VIEW_FILE", tmp_path / "push_view.json")
    old = tmp_path / "t-answers.json"
    old.write_text('{"answers": [], "kinematics_hash": "old"}', encoding="utf-8")

    def locked(args: list[str], **_: object) -> subprocess.CompletedProcess[str]:
        return subprocess.CompletedProcess(args, 101, "", "error: failed to remove file")

    monkeypatch.setattr(subprocess, "run", locked)
    with pytest.raises(RuntimeError, match="종료 코드 101"):
        jg._run_check("t", [], ())
    assert not old.exists()

    def blocked(args: list[str], **_: object) -> subprocess.CompletedProcess[str]:
        out = Path(args[args.index("--out") + 1])
        out.write_text('{"answers": [{"name": "a"}], "kinematics_hash": "h"}', encoding="utf-8")
        return subprocess.CompletedProcess(args, 1, "", "")

    monkeypatch.setattr(subprocess, "run", blocked)
    assert jg._run_check("t", [], ()) == ({"a": {"name": "a"}}, "h")
