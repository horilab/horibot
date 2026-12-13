"""3D 페이지 데이터: 틀이 기대하는 모양으로 나오는지, 박스 쌓기 자세와 젠가 장면이 다 풀리는지."""

from __future__ import annotations

import json

import numpy as np
import pytest

from horibot_design.pages import HERE, arm_page, jenga_page, joint_page, turntable_page
from horibot_design.parts import camera_mount, gripper, turntable
from horibot_design.statics import frame_poses
from horibot_design.studies import jenga as jg
from horibot_design.studies.packaging import MM


def test_templates_have_one_data_slot() -> None:
    joint = (HERE / "joint_page.html").read_text(encoding="utf-8")
    assert joint.count("__MESH_JSON__") == 1
    assert joint.count("__TITLE__") == 1
    assert (HERE / "arm_page.html").read_text(encoding="utf-8").count("__DATA__") == 1
    assert (HERE / "jenga_page.html").read_text(encoding="utf-8").count("__DATA__") == 1


def _check_joint_page(data: dict, names: tuple[str, ...]) -> None:
    """부품 메시가 온전하고, 조립 단계가 이름으로 모든 부품을 찾는다."""
    found = {p["n"] for p in data["parts"]}
    for name in names:
        assert name in found
    page = data["page"]
    steps = len(page["steps"])
    for p in data["parts"]:
        assert len(p["v"]) % 3 == 0 and len(p["i"]) % 3 == 0, p["n"]
        assert max(p["i"]) < len(p["v"]) // 3, p["n"]
        roles = [
            r for r in page["roles"] if p["n"] == r["n"] or (r["pre"] and p["n"].startswith(r["n"]))
        ]
        assert roles, f"조립 단계가 없는 부품: {p['n']}"
        assert 0 <= roles[0]["step"] < steps, p["n"]
    assert page["frame"]["y1"] > page["frame"]["y0"]


@pytest.mark.slow
@pytest.mark.pages
def test_joint_page_has_every_part_of_the_first_joint() -> None:
    names = (
        "손목 몸통 (부모)",
        "손목 몸통 (자식)",
        "출력 원판",
        "허브 판",
        "누름 틀",
        "서보 받침",
        "뒷덮개",
    )
    _check_joint_page(joint_page.mesh_data(), names)


@pytest.mark.slow
@pytest.mark.pages
def test_shoulder_page_has_every_part_of_the_shoulder() -> None:
    names = ("어깨 집", "위팔", "출력 원판", "허브 판", "누름 틀", "서보 받침", "뒷덮개")
    _check_joint_page(joint_page.shoulder_data(), names)


@pytest.mark.slow
@pytest.mark.pages
def test_base_page_has_every_part_of_j1() -> None:
    names = (
        "베이스 몸통",
        "책상에 무는 판",
        "돌림판",
        "허브",
        "사이 고리",
        "누름 틀",
        "서보 받침",
        "J1 몸통",
        "책상",
    )
    _check_joint_page(joint_page.base_data(), names)


@pytest.mark.slow
@pytest.mark.pages
def test_wrist_end_page_has_every_part_of_the_flange_and_camera_mount() -> None:
    names = tuple(p.name for p in camera_mount.assembly())
    assert "D405 받침" in names and "플랜지 원판" in names and "도구 어댑터 판" in names
    _check_joint_page(joint_page.wrist_end_data(), names)


@pytest.mark.slow
@pytest.mark.pages
def test_gripper_page_has_every_part_and_moves_the_fingers() -> None:
    names = tuple(p.name for p in gripper.gripper_parts())
    assert "그리퍼 몸통" in names and "피니언" in names and "손가락 받침 2" in names
    data = joint_page.gripper_data()
    _check_joint_page(data, names)
    page = data["page"]
    assert page["grip"]["max"] == gripper.OPEN_MAX and page["flip"] is True
    # 손가락과 받침, 그 나사는 양쪽이 반대로 가고, 피니언과 그 나사는 돈다
    slide = {r["n"]: r.get("slide") for r in page["roles"]}
    for k, sign in ((1, 1), (2, -1)):
        assert slide[f"손가락 {k}"] == sign and slide[f"손가락 받침 {k}"] == sign
        assert slide[f"손가락 나사 M3x12 {k}"] == sign and slide[f"너트 (손가락) {k}"] == sign
    assert all(r.get("gear") for r in page["roles"] if r["n"].startswith("피니언"))
    # 그리퍼를 단 그림에는 도구 어댑터 판이 없다 (몸통의 윗판이 그 구실이다)
    assert "도구 어댑터 판" not in {p["n"] for p in data["parts"]}


@pytest.mark.slow
@pytest.mark.pages
def test_arm_page_solves_every_box_stacking_pose() -> None:
    data = arm_page.page_data()
    variant = data["variants"][0]
    assert len(variant["chain"]) == 6
    assert all(len(f["q"]) == 6 for f in variant["frames"])
    assert {p["s"] for p in variant["prims"]} <= {"box", "cyl", "ring", "dtube", "prism"}
    # 팔꿈치 위, J5 > 0인 작업 갈래로만 푼다
    assert all(f["q"][2] > 0 and f["q"][4] > 0 for f in variant["frames"])
    # 도구는 검토 모델의 그린 평행 그리퍼다: 플랜지에 앉는 판, 틀, 랙 집, 손가락
    names = {p["n"] for p in variant["prims"]}
    assert {"adapter", "gripper_frame", "gripper_house", "finger+1_tip", "finger-1_tip"} <= names
    assert not any("_mass_" in n for n in names)
    assert variant["tcp_mm"] == pytest.approx(gripper.H_TCP)
    # 박스를 잡는 자리의 도구 끝점은 박스 윗면에서 손가락 어깨까지의 깊이만큼 아래다
    grips = [f for f in variant["frames"] if f["ev"] == "grip"]
    depth = gripper.H_TCP - gripper.H_SHOULDER
    assert grips and all(f["tcp"][2] == pytest.approx(data["box_mm"] - depth) for f in grips)
    # D405는 기울인 자리다: 광축이 도구 축(링크 5의 +y)에서 J6 축 쪽(-x)으로 20° 누워 있다
    assert variant["cam"]["axis"] == pytest.approx([-0.342, 0.94, 0.0], abs=1e-3)
    for prism in (p for p in variant["prims"] if p["s"] == "prism"):
        assert len(prism["pts"]) >= 3 and prism["z"][0] > 0


@pytest.mark.slow
@pytest.mark.pages
def test_jenga_page_solves_every_scene_and_keeps_carried_blocks_in_place() -> None:
    """젠가 페이지: 장면마다 자세가 풀리고, 무는 단계와 놓는 단계에서 블록이 튀지 않는다 (문 블록이 플랜지를 따라
    간 자리가 그 단계의 베이스 좌표 자리와 같다). 팔은 젠가 검토와 같은 기구학이다."""
    data = jenga_page.page_data()
    arm = data["arm"]
    h = jg.arm(jg.OPEN_GROOVE, 0.0)
    for link, joint in zip(arm["chain"], h.robot.joints, strict=True):
        assert link["origin"] == pytest.approx(np.array(joint.origin) / MM, abs=1e-3)
        assert link["axis"] == pytest.approx(joint.axis, abs=1e-9)
    assert {f["sg"] for f in arm["fingers"]} == {1, -1}
    assert not any(p["n"].startswith("finger") for p in arm["prims"])
    keys = [s["key"] for s in data["scenes"]]
    assert len(keys) == len(set(keys)) and {"wait", "push", "grab", "top", "layer3"} <= set(keys)
    for s in data["scenes"]:
        assert s["steps"] and all(len(st["q"]) == 6 for st in s["steps"])
        for a, b in zip(s["steps"], s["steps"][1:], strict=False):
            if a["c"] != b["c"]:  # 물거나 놓는 단계는 팔이 서 있다
                assert a["q"] == b["q"], s["key"]
                world = np.array((a["w"] or b["w"]), dtype=float).reshape(4, 4)
                flange = np.array(frame_poses(h.robot, np.array(a["q"]))[-1], dtype=float)
                flange[:3, 3] /= MM
                held = flange @ np.array(s["rel"], dtype=float).reshape(4, 4)
                # 관절 각을 1e-5 rad로 줄여 적은 몫만큼 어긋날 수 있다
                assert held == pytest.approx(world, abs=0.02), s["key"]
    assert json.dumps(data)  # 틀의 __DATA__ 자리에 그대로 들어간다


@pytest.mark.slow
@pytest.mark.pages
def test_turntable_page_shows_every_scene_on_the_raised_tower() -> None:
    """돌림판 페이지 (jenga 갈래 006): 장면마다 보일 것이 다 있고, 판 위 탑의 1층 밑이 판 윗면이며, 나온 끝을 무는
    단계에서 블록이 튀지 않는다. 젠가 페이지의 틀을 같이 쓰므로 머리말과 제목만 바꾼다."""
    data = turntable_page.page_data()
    keys = [s["key"] for s in data["scenes"]]
    assert len(keys) == len(set(keys))
    assert {"layout", "body", "inside", "seat", "seat-print", "case", "grab"} <= set(keys)
    for s in data["scenes"]:
        assert set(s["extra"]) <= set(data["extras"]), s["key"]
        assert all(f"{k},{i}" in data["blocks"] for k, i in s["tower"]), s["key"]
        assert s["steps"] and all(len(step["q"]) == 6 for step in s["steps"]), s["key"]
    for key, e in data["extras"].items():
        assert len(e["v"]) % 3 == 0 and len(e["i"]) % 3 == 0, key
        assert max(e["i"]) < len(e["v"]) // 3, key
    bottoms = [data["blocks"][f"1,{i}"][11] for i in (-1, 0, 1)]
    assert bottoms == pytest.approx([turntable.PLATE_TOP] * 3)
    h = jg.arm(jg.OPEN_SIDE, jg.BLOCK_G)
    grab = next(s for s in data["scenes"] if s["key"] == "grab")
    for a, b in zip(grab["steps"], grab["steps"][1:], strict=False):
        if a["c"] != b["c"]:
            assert a["q"] == b["q"]
            flange = np.array(frame_poses(h.robot, np.array(a["q"]))[-1], dtype=float)
            flange[:3, 3] /= MM
            held = flange @ np.array(grab["rel"], dtype=float).reshape(4, 4)
            world = np.array(a["w"] or b["w"], dtype=float).reshape(4, 4)
            assert held == pytest.approx(world, abs=0.02)
    page = turntable_page.render()
    assert "__DATA__" not in page and f"<title>{turntable_page.TITLE}</title>" in page
