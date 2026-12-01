"""펜던트 화면의 3D 모양 파일 (horibot_design.model, 0048의 5): GLB 꼴, 메시의 법선, 파일 나누기, 설계와 같은지.

모양 파일이 부딪힘 자료와 같은 자리에 놓이는지는 펜던트의 vitest가 화면과 같은 읽개로 풀어 본다
(pendant/packages/scene/test/model.test.ts)."""

from __future__ import annotations

import json
import struct

import numpy as np
import pytest
from build123d import Box, Cylinder

from horibot_design import model as m


def _chunks(data: bytes) -> tuple[dict, bytes]:
    magic, version, total = struct.unpack_from("<4sII", data, 0)
    assert (magic, version, total) == (b"glTF", 2, len(data))
    size, kind = struct.unpack_from("<I4s", data, 12)
    assert kind == b"JSON" and size % 4 == 0
    doc = json.loads(data[20 : 20 + size])
    bsize, bkind = struct.unpack_from("<I4s", data, 20 + size)
    assert bkind == b"BIN\0" and bsize % 4 == 0
    return doc, data[28 + size : 28 + size + bsize]


def test_glb_keeps_each_material_as_one_mesh() -> None:
    V = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    N = np.array([[0.0, 0.0, 1.0]] * 3)
    F = np.array([[0, 1, 2]])
    doc, binary = _chunks(m.glb([("white", V, N, F), ("black", V + 2.0, N, F)]))
    assert [mat["name"] for mat in doc["materials"]] == ["white", "black"]
    assert [node["name"] for node in doc["nodes"]] == ["white", "black"]
    position = doc["accessors"][doc["meshes"][1]["primitives"][0]["attributes"]["POSITION"]]
    assert position["min"] == [2.0, 2.0, 2.0] and position["max"] == [3.0, 3.0, 2.0]
    for view in doc["bufferViews"]:
        assert view["byteOffset"] % 4 == 0
        assert view["byteOffset"] + view["byteLength"] <= len(binary)
    # 색은 선형으로 적는다: sRGB 0xF1(241)은 선형 0.88쯤
    white = doc["materials"][0]["pbrMetallicRoughness"]["baseColorFactor"]
    assert white[0] == pytest.approx(0.879, abs=1e-3) and white[3] == 1.0


def test_mesh_faces_point_outward_with_surface_normals() -> None:
    for shape in (Box(20, 10, 6), Cylinder(8, 12)):
        V, N, F = m.mesh_of(shape)
        assert np.allclose(np.linalg.norm(N, axis=1), 1.0, atol=1e-6)
        # 삼각형이 감기는 쪽이 법선과 같고, 몸통 가운데(원점)에서 밖을 본다
        a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
        wound = np.cross(b - a, c - a)
        center = (a + b + c) / 3
        assert np.all(np.einsum("ij,ij->i", wound, N[F[:, 0]]) > 0)
        assert np.all(np.einsum("ij,ij->i", wound, center) > 0)


def test_cylinder_mesh_stays_within_the_chord_tolerance() -> None:
    radius = 40.0
    V, _, _ = m.mesh_of(Cylinder(radius, 10))
    side = V[np.abs(np.abs(V[:, 2]) - 5.0) > 1e-6]  # 옆면의 꼭짓점은 원 위에 있다
    assert np.allclose(np.linalg.norm(side[:, :2], axis=1), radius, atol=1e-6)
    rim = V[np.isclose(V[:, 2], 5.0)]
    angles = np.sort(np.unique(np.round(np.arctan2(rim[:, 1], rim[:, 0]), 9)))
    gap = np.max(np.diff(np.concatenate([angles, angles[:1] + 2 * np.pi])))
    sag = radius * (1 - np.cos(gap / 2))
    assert sag <= m.MESH_TOLERANCE_MM + 1e-6
    assert gap <= m.MESH_ANGLE_RAD + 1e-6


def test_bodies_split_links_tool_and_fingers() -> None:
    shape = Box(1, 1, 1)
    turn = np.eye(4)
    turn[:3, :3] = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]
    frames = {"j1": (0, np.eye(4)), "j6_out": (6, turn), "flange": (6, np.eye(4))}
    parts = [
        m.Source("그리퍼/손가락 (왼쪽)", "j6_out", "black", "gripper", (0.5, 0.0, 0.0), shape),
        m.Source("베이스/몸통", "j1", "white", "", None, shape),
        m.Source("그리퍼/몸통", "j6_out", "white", "gripper", None, shape),
        m.Source("플랜지/원판", "flange", "black", "", None, shape),
        m.Source("그리퍼/손가락 (오른쪽)", "j6_out", "black", "gripper", (-0.5, 0.0, 0.0), shape),
        m.Source("그리퍼/손가락 받침 (왼쪽)", "j6_out", "metal", "gripper", (0.5, 0.0, 0.0), shape),
    ]
    found = m.bodies(parts, frames)
    assert [b.name for b in found] == ["link0", "link6", "gripper", "finger1", "finger2"]
    finger = found[3]
    assert [p.name for p in finger.parts] == ["그리퍼/손가락 (왼쪽)", "그리퍼/손가락 받침 (왼쪽)"]
    # 손가락의 옮김은 링크 좌표로 적는다 (틀이 z 둘레로 90° 돈 링크 6)
    assert finger.slide == pytest.approx((0.0, 0.5, 0.0))
    assert found[2].tool == "gripper" and found[2].slide is None


def test_quaternion_matches_the_rotation() -> None:
    rng = np.random.default_rng(3)
    for _ in range(20):
        Q, _ = np.linalg.qr(rng.normal(size=(3, 3)))
        Q *= np.sign(np.linalg.det(Q))
        x, y, z, w = m._quat_xyzw(Q)
        R = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ]
        )
        assert np.allclose(R, Q, atol=1e-6) and w >= 0


@pytest.mark.slow
def test_model_files_match_the_design() -> None:
    # 설계를 고치고 build를 돌리지 않으면 여기서 걸린다: uv run python -m horibot_design.model build
    assert m.check() == []
