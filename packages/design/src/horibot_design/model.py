"""펜던트 화면의 3D 모양 파일 (docs/decisions/0048-pendant-screen.md의 5): 링크마다 GLB와 목록 파일을 data/model/에 쓴다.

    uv run python -m horibot_design.model build   # 설계에서 다시 쓴다 (부품 형상을 고치면 돌려 같이 커밋한다)
    uv run python -m horibot_design.model check   # data/model/이 지금 설계와 같은지 (pytest도 본다)

화면은 컨트롤러가 상태에 싣는 링크 자리(J1 ~ J6. 베이스는 원점)와 그리퍼 폭으로 이 파일들을 놓는다. 화면은 기구학을
계산하지 않는다 (0044의 4).
- 부품: 부딪힘 검사의 부품(collision.items: 팔의 모든 묶음과 책상 클램프)과 책상 판. 나사·너트·와셔는 뺀다.
- 좌표: 부딪힘 자료(data/collision/parts.json)와 같은 링크 좌표계, mm.
- 파일: 링크마다 하나(link0 ~ link6), 도구(그리퍼)의 몸통 하나, 열림 폭을 따라 곧게 움직이는 손가락마다 하나. 파일
  안에서 부품을 실물 재료(흰 PLA, 검은 PLA, 금속, 책상)마다 한 덩어리로 묶어 그리는 덩어리를 줄인다.
- 메시: 화면용으로 형상의 사본에서 따로 만든다 (현 오차 MESH_TOLERANCE_MM, 절대값). 법선은 곡면에서 바로 받고,
  꼭짓점을 면마다 따로 두어 모서리가 각지게 보인다. build123d의 tessellate는 오차를 상대값으로 쓰고 이미 만든 메시를
  다시 쓰므로 쓰지 않는다.
- 줄이기: gltfpack(펜던트의 개발 도구, pendant/node_modules)의 양자화와 meshopt 압축(EXT_meshopt_compression).
  gzip은 화면을 만들 때(pnpm build) 누른다.
- 이름: 파일 이름은 내용의 해시다. 목록(manifest.json)이 파일마다 링크, 도구, 손가락이 열림 폭 1 mm마다 옮겨 가는
  양(링크 좌표), 삼각형과 크기를 적고, 손목 카메라(D405) 렌즈 면의 자리와 설계 지문(source)을 적는다. check는 지문을
  다시 계산해 견준다: 부품과 재료, 형상의 B-rep 성질, 틀의 자리, 설정 (메시는 다시 만들지 않는다).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
import subprocess
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np

from horibot_design.robot import Mat
from horibot_design.values import REPO_ROOT

if TYPE_CHECKING:
    from build123d import Compound

OUT = REPO_ROOT / "data" / "model"
MANIFEST = OUT / "manifest.json"
PENDANT = REPO_ROOT / "pendant"
GLTFPACK = PENDANT / "node_modules" / "gltfpack"
# -cc: 양자화와 meshopt 압축(필터까지), -ce ext: EXT_meshopt_compression (0048의 5), -km: 재료 이름을 남긴다
GLTFPACK_ARGS = ("-cc", "-ce", "ext", "-km")
FORMAT = 1  # 목록과 파일의 꼴. 바꾸면 올린다

MESH_TOLERANCE_MM = 0.5  # 현 오차 (절대값)
MESH_ANGLE_RAD = 0.7  # 이웃한 메시 면의 법선 사이 각의 상한

# 목표 (0048의 5, 어림): 첫 로드에 받는 합, 삼각형, 그리는 덩어리
MAX_BYTES = 2_000_000
MAX_TRIANGLES = 100_000
MAX_MESHES = 30

# 실물 재료: 3D 페이지의 색 구실(parts/joint.py의 Part.color) → 재료. 검은 PLA로 뽑는 덮개·틀과 서보·선은 화면에서
# 한 재료다 (그리는 덩어리를 줄인다)
MATERIAL_OF = {
    "body": "white",
    "plug": "white",
    "cap": "black",
    "frame": "black",
    "servo": "black",
    "wire": "black",
    "metal": "metal",
    "desk": "desk",
}
# 재료의 색 (sRGB). 흰 PLA, 검은 PLA, 금속은 3D 페이지(mjcf_view.COLORS)의 body, cap, metal과 같다
MATERIALS = {"white": 0xF1F1EE, "black": 0x2B2E33, "metal": 0xB7BEC7, "desk": 0xD9D2C5}
ROUGHNESS = {"white": 0.7, "black": 0.6, "metal": 0.35, "desk": 0.8}

ABOUT = (
    "펜던트 화면의 3D 모양 파일 (docs/decisions/0048-pendant-screen.md의 5). "
    "uv run python -m horibot_design.model build이 만든다. 손으로 고치지 않는다."
)


@dataclass(frozen=True)
class Source:
    """그릴 부품 하나. 형상은 그 틀의 좌표(mm)다."""

    name: str
    frame: str
    material: str
    tool: str  # "" (팔, 베이스, 책상), "gripper"
    slide: tuple[float, float, float] | None  # 열림 폭 1 mm마다 옮겨 가는 양 (틀 좌표, mm)
    shape: Compound


@dataclass
class Body:
    """파일 하나에 들 부품들: 링크 하나, 도구의 몸통, 손가락 하나."""

    name: str
    link: int
    tool: str
    slide: tuple[float, float, float] | None  # 링크 좌표 [mm / 열림 폭 mm]
    parts: list[Source] = field(default_factory=list)


def sources() -> list[Source]:
    """그릴 부품: 부딪힘 검사의 부품 가운데 나사·너트가 아닌 것과 책상 판 (부딪힘 검사와 같은 순서)."""
    from horibot_design import collision
    from horibot_design import placement as pl

    placed = [*pl.arm_parts(), *pl.desk_parts()]
    color = {p.name: p.color for p in placed}
    out = [
        Source(it.name, it.frame, MATERIAL_OF[color[it.name]], it.tool, it.slide, it.shape)
        for it in collision.items()
        if not it.hardware
    ]
    out += [
        Source(p.name, p.frame, "desk", "", None, p.shape)
        for p in placed
        if p.name == collision.DESK_BOARD
    ]
    return out


def bodies(parts: list[Source], frames: dict[str, tuple[int, Mat]]) -> list[Body]:
    """부품을 파일마다 묶는다: 링크 0 ~ 6, 도구의 몸통, 손가락 (손가락은 링크 좌표의 옮김이 같은 부품끼리)."""
    found: dict[str, Body] = {}
    fingers: dict[tuple[float, ...], str] = {}
    for part in parts:
        link, T = frames[part.frame]
        if part.slide is not None:
            v = T[:3, :3] @ np.asarray(part.slide, dtype=float)
            key = tuple(np.round(v, 6))
            if key not in fingers:
                fingers[key] = f"finger{len(fingers) + 1}"
            name = fingers[key]
            slide: tuple[float, float, float] | None = (float(v[0]), float(v[1]), float(v[2]))
        else:
            name = "gripper" if part.tool else f"link{link}"
            slide = None
        body = found.setdefault(name, Body(name, link, part.tool, slide))
        if body.link != link:
            raise ValueError(f"{part.name}: {name}의 부품이 링크 {body.link}와 {link}에 걸친다")
        body.parts.append(part)
    order = [f"link{k}" for k in range(7)] + ["gripper"] + sorted(fingers.values())
    return [found[name] for name in order if name in found]


def camera_pose(frames: dict[str, tuple[int, Mat]]) -> tuple[int, Mat]:
    """손목 카메라(D405) 렌즈 면 가운데의 자리: (링크, T_link_카메라 [mm]). z가 광축, x가 카메라 윗면 쪽이다
    (parts/camera_mount.py의 FRAME, J6의 서보 좌표)."""
    from horibot_design import placement as pl
    from horibot_design.parts import camera_mount

    link, T = frames["j6"]
    return link, T @ pl.matrix_of(camera_mount.FRAME)


# --- 메시 ---------------------------------------------------------------------------------------------------


def mesh_of(shape: Compound) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """형상의 사본을 메시로: (꼭짓점 [mm], 법선, 삼각형). 꼭짓점은 면마다 따로다 (모서리가 각진다)."""
    # OCP의 형식 정보에 이 이름들이 없다 (실행에는 있다, collision.signature와 같다)
    from OCP.BRep import BRep_Tool  # pyright: ignore[reportAttributeAccessIssue]
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy  # pyright: ignore[reportAttributeAccessIssue]
    from OCP.BRepLib import (
        BRepLib_ToolTriangulatedShape,  # pyright: ignore[reportAttributeAccessIssue]
    )
    from OCP.BRepMesh import BRepMesh_IncrementalMesh  # pyright: ignore[reportAttributeAccessIssue]
    from OCP.TopAbs import (
        TopAbs_FACE,  # pyright: ignore[reportAttributeAccessIssue]
        TopAbs_REVERSED,  # pyright: ignore[reportAttributeAccessIssue]
    )
    from OCP.TopExp import TopExp_Explorer  # pyright: ignore[reportAttributeAccessIssue]
    from OCP.TopLoc import TopLoc_Location  # pyright: ignore[reportAttributeAccessIssue]
    from OCP.TopoDS import TopoDS

    # 사본에서 만든다: 원본에 붙은 메시(부딪힘 검사의 것)를 다시 쓰지도, 원본에 남기지도 않는다
    copied = BRepBuilderAPI_Copy(shape.wrapped, True, False).Shape()
    BRepMesh_IncrementalMesh(copied, MESH_TOLERANCE_MM, False, MESH_ANGLE_RAD, True)
    V: list[np.ndarray] = []
    N: list[np.ndarray] = []
    F: list[np.ndarray] = []
    offset = 0
    explorer = TopExp_Explorer(copied, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())  # pyright: ignore[reportAttributeAccessIssue]
        explorer.Next()
        loc = TopLoc_Location()
        poly = BRep_Tool.Triangulation_s(face, loc)
        if poly is None or poly.NbTriangles() == 0:
            continue
        BRepLib_ToolTriangulatedShape.ComputeNormals_s(face, poly)
        trsf = loc.Transformation()
        n = poly.NbNodes()
        points = [poly.Node(i).Transformed(trsf) for i in range(1, n + 1)]
        normals = [poly.Normal(i).Transformed(trsf) for i in range(1, n + 1)]
        reverse = face.Orientation() == TopAbs_REVERSED
        tris = np.array([(t.Value(1), t.Value(2), t.Value(3)) for t in poly.Triangles()]) - 1
        if reverse:
            tris = tris[:, [0, 2, 1]]
        V.append(np.array([(p.X(), p.Y(), p.Z()) for p in points]))
        normal = np.array([(d.X(), d.Y(), d.Z()) for d in normals])
        N.append(-normal if reverse else normal)
        F.append(tris + offset)
        offset += n
    if not F:
        raise ValueError("메시가 비었다")
    return np.vstack(V), np.vstack(N), np.vstack(F)


def placed_mesh(
    part: Source, frames: dict[str, tuple[int, Mat]]
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """부품의 메시를 링크 좌표로 옮긴다."""
    V, N, F = mesh_of(part.shape)
    T = frames[part.frame][1]
    R = T[:3, :3]
    return V @ R.T + T[:3, 3], N @ R.T, F


# --- GLB ----------------------------------------------------------------------------------------------------


def _linear(value: int) -> list[float]:
    """sRGB 색 0xRRGGBB → glTF의 baseColorFactor (선형)."""

    def channel(c: float) -> float:
        return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4

    rgb = [((value >> s) & 255) / 255 for s in (16, 8, 0)]
    return [round(channel(c), 6) for c in rgb] + [1.0]


def glb(meshes: list[tuple[str, np.ndarray, np.ndarray, np.ndarray]]) -> bytes:
    """재료마다 메시 하나인 GLB: (재료 이름, 꼭짓점 [mm], 법선, 삼각형)."""
    buffer = bytearray()
    views: list[dict[str, Any]] = []
    accessors: list[dict[str, Any]] = []

    def view(data: bytes, target: int) -> int:
        buffer.extend(b"\0" * (-len(buffer) % 4))
        views.append(
            {"buffer": 0, "byteOffset": len(buffer), "byteLength": len(data), "target": target}
        )
        buffer.extend(data)
        return len(views) - 1

    def accessor(data: np.ndarray, kind: str, target: int, bounds: bool) -> int:
        component = 5125 if data.dtype == np.uint32 else 5126
        out: dict[str, Any] = {
            "bufferView": view(data.tobytes(), target),
            "componentType": component,
            "count": len(data) if kind == "VEC3" else data.size,
            "type": kind,
        }
        if bounds:
            out["min"] = [float(v) for v in data.min(axis=0)]
            out["max"] = [float(v) for v in data.max(axis=0)]
        accessors.append(out)
        return len(accessors) - 1

    gltf_meshes, nodes, materials = [], [], []
    for k, (material, V, N, F) in enumerate(meshes):
        position = accessor(V.astype("<f4"), "VEC3", 34962, True)
        normal = accessor(N.astype("<f4"), "VEC3", 34962, False)
        indices = accessor(F.astype("<u4").reshape(-1), "SCALAR", 34963, False)
        materials.append(
            {
                "name": material,
                "pbrMetallicRoughness": {
                    "baseColorFactor": _linear(MATERIALS[material]),
                    "metallicFactor": 0.0,
                    "roughnessFactor": ROUGHNESS[material],
                },
            }
        )
        gltf_meshes.append(
            {
                "name": material,
                "primitives": [
                    {
                        "attributes": {"POSITION": position, "NORMAL": normal},
                        "indices": indices,
                        "material": k,
                    }
                ],
            }
        )
        nodes.append({"name": material, "mesh": k})
    doc = {
        "asset": {"version": "2.0", "generator": "horibot_design.model"},
        "scene": 0,
        "scenes": [{"nodes": list(range(len(nodes)))}],
        "nodes": nodes,
        "meshes": gltf_meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [{"byteLength": len(buffer) + (-len(buffer) % 4)}],
    }
    text = json.dumps(doc, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    text += b" " * (-len(text) % 4)
    data = bytes(buffer) + b"\0" * (-len(buffer) % 4)
    total = 12 + 8 + len(text) + 8 + len(data)
    return (
        struct.pack("<4sII", b"glTF", 2, total)
        + struct.pack("<I4s", len(text), b"JSON")
        + text
        + struct.pack("<I4s", len(data), b"BIN\0")
        + data
    )


def body_glb(body: Body, frames: dict[str, tuple[int, Mat]]) -> tuple[bytes, int, int]:
    """파일 하나의 GLB (압축 전): (내용, 삼각형 수, 덩어리 수). 재료마다 부품의 메시를 이어 붙인다."""
    by_material: dict[str, list[tuple[np.ndarray, np.ndarray, np.ndarray]]] = {}
    for part in body.parts:
        by_material.setdefault(part.material, []).append(placed_mesh(part, frames))
    meshes = []
    triangles = 0
    for material in MATERIALS:
        pieces = by_material.get(material)
        if not pieces:
            continue
        V, N, F, offset = [], [], [], 0
        for v, n, f in pieces:
            V.append(v)
            N.append(n)
            F.append(f + offset)
            offset += len(v)
        faces = np.vstack(F)
        triangles += len(faces)
        meshes.append((material, np.vstack(V), np.vstack(N), faces))
    return glb(meshes), triangles, len(meshes)


def gltfpack_version() -> str:
    path = GLTFPACK / "package.json"
    if not path.exists():
        raise SystemExit("gltfpack이 없다: pendant에서 corepack pnpm install")
    return str(json.loads(path.read_text(encoding="utf-8"))["version"])


def pack(raw: bytes, tmp: Path, name: str) -> bytes:
    """gltfpack으로 양자화하고 meshopt로 누른다."""
    src, dst = tmp / f"{name}.raw.glb", tmp / f"{name}.glb"
    src.write_bytes(raw)
    cmd = ["node", str(GLTFPACK / "cli.js"), "-i", str(src), "-o", str(dst), *GLTFPACK_ARGS]
    done = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if done.returncode != 0 or not dst.exists():
        raise SystemExit(f"gltfpack이 {name}을 누르지 못했다: {done.stderr.strip()[-400:]}")
    return dst.read_bytes()


# --- 지문, 목록 ------------------------------------------------------------------------------------------------


def _rounded(T: Mat) -> list[list[float]]:
    return [[round(float(v), 6) + 0.0 for v in row] for row in T]


def source_of(
    parts: list[Source], frames: dict[str, tuple[int, Mat]], camera: tuple[int, Mat]
) -> str:
    """설계 지문: 부품(이름, 틀, 재료, 도구, 움직임, 형상의 B-rep 성질), 틀의 자리, 카메라 자리, 설정의 해시."""
    from horibot_design import collision

    used = sorted({p.frame for p in parts})
    text = json.dumps(
        {
            "format": FORMAT,
            "mesh": [MESH_TOLERANCE_MM, MESH_ANGLE_RAD],
            "gltfpack": list(GLTFPACK_ARGS),
            "materials": {k: [MATERIALS[k], ROUGHNESS[k]] for k in MATERIALS},
            "parts": [
                [
                    p.name,
                    p.frame,
                    p.material,
                    p.tool,
                    None if p.slide is None else [round(v, 9) + 0.0 for v in p.slide],
                    collision.signature(p.shape),
                ]
                for p in parts
            ],
            "frames": {f: [frames[f][0], _rounded(frames[f][1])] for f in used},
            "camera": [camera[0], _rounded(camera[1])],
        },
        ensure_ascii=False,
    )
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:16]


def _quat_xyzw(R: Mat) -> list[float]:
    """회전 행렬 → 단위 사원수 [x, y, z, w] (w ≥ 0)."""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [s / 4, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 1] + R[1, 0]) / s, s / 4, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4, (R[1, 0] - R[0, 1]) / s]
    if q[3] < 0:
        q = [-v for v in q]
    return [round(v, 7) + 0.0 for v in q]


def write_manifest(content: dict[str, Any]) -> None:
    head = {k: v for k, v in content.items() if k != "shapes"}
    lines = [json.dumps(head, ensure_ascii=False)[:-1] + ',\n"shapes": [']
    lines.append(",\n".join(json.dumps(s, ensure_ascii=False) for s in content["shapes"]))
    lines.append("]}\n")
    MANIFEST.write_text("\n".join(lines), encoding="utf-8", newline="\n")


def build() -> int:
    """모양 파일과 목록을 다시 쓴다. 목록에 없는 GLB는 지운다."""
    from horibot_design import collision

    t0 = time.perf_counter()
    parts = sources()
    frames = collision.frame_transforms()
    camera = camera_pose(frames)
    found = bodies(parts, frames)
    version = gltfpack_version()
    print(
        f"부품 {len(parts)}개, 파일 {len(found)}개 ({time.perf_counter() - t0:.0f} s)", flush=True
    )
    shapes: list[dict[str, Any]] = []
    OUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        for body in found:
            raw, triangles, meshes = body_glb(body, frames)
            packed = pack(raw, Path(tmp), body.name)
            name = f"{hashlib.sha256(packed).hexdigest()[:16]}.glb"
            (OUT / name).write_bytes(packed)
            entry: dict[str, Any] = {"name": body.name, "link": body.link}
            if body.tool:
                entry["tool"] = body.tool
            if body.slide is not None:
                entry["slide_mm_per_mm"] = [round(v, 9) + 0.0 for v in body.slide]
            entry |= {
                "file": name,
                "triangles": triangles,
                "meshes": meshes,
                "bytes": len(packed),
                "raw_bytes": len(raw),
            }
            shapes.append(entry)
            print(
                f"  {body.name:8s} 부품 {len(body.parts):3d}  삼각형 {triangles:6d}  덩어리 {meshes}  "
                f"{len(raw) / 1e3:7.0f} kB → {len(packed) / 1e3:5.0f} kB  ({time.perf_counter() - t0:.0f} s)",
                flush=True,
            )
    link, T = camera
    content = {
        "about": ABOUT,
        "format": FORMAT,
        "units": "mm",
        "source": source_of(parts, frames, camera),
        "gltfpack": version,
        "triangles": sum(s["triangles"] for s in shapes),
        "meshes": sum(s["meshes"] for s in shapes),
        "bytes": sum(s["bytes"] for s in shapes),
        "camera": {
            "name": "D405",
            "link": link,
            "xyz_mm": [round(float(v), 3) + 0.0 for v in T[:3, 3]],
            "quat_xyzw": _quat_xyzw(T[:3, :3]),
        },
        "shapes": shapes,
    }
    write_manifest(content)
    wanted = {s["file"] for s in shapes}
    stale = [p for p in OUT.glob("*.glb") if p.name not in wanted]
    for p in stale:
        p.unlink()
    print(
        f"{MANIFEST.relative_to(REPO_ROOT)}: 삼각형 {content['triangles']}, 덩어리 {content['meshes']}, "
        f"{content['bytes'] / 1e3:.0f} kB, 지운 파일 {len(stale)}, {time.perf_counter() - t0:.0f} s"
    )
    over = budget_problems(content)
    if over:
        print("\n".join(over))
        return 1
    return 0


def budget_problems(content: dict[str, Any]) -> list[str]:
    """크기 목표 (0048의 5)를 넘은 것."""
    out = []
    if content["bytes"] > MAX_BYTES:
        out.append(f"크기 {content['bytes']} B가 목표 {MAX_BYTES} B를 넘는다")
    if content["triangles"] > MAX_TRIANGLES:
        out.append(f"삼각형 {content['triangles']}개가 목표 {MAX_TRIANGLES}개를 넘는다")
    if content["meshes"] > MAX_MESHES:
        out.append(f"덩어리 {content['meshes']}개가 목표 {MAX_MESHES}개를 넘는다")
    return out


def check() -> list[str]:
    """data/model/이 지금 설계와 같은지 본다: 설계 지문, 파일과 그 해시, 크기 목표. 문제를 모아 낸다."""
    from horibot_design import collision

    if not MANIFEST.exists():
        return [f"{MANIFEST.relative_to(REPO_ROOT)}이 없다 (build로 만든다)"]
    content = json.loads(MANIFEST.read_text(encoding="utf-8"))
    problems: list[str] = []
    if content.get("format") != FORMAT:
        problems.append(
            f"꼴이 {content.get('format')}이다 ({FORMAT}이어야 한다. build로 다시 만든다)"
        )
    parts = sources()
    frames = collision.frame_transforms()
    if content.get("source") != source_of(parts, frames, camera_pose(frames)):
        problems.append(
            "설계가 바뀌었다: uv run python -m horibot_design.model build로 다시 만든다"
        )
    wanted = {s["file"] for s in content["shapes"]}
    for s in content["shapes"]:
        path = OUT / s["file"]
        if not path.exists():
            problems.append(f"{s['name']}: {s['file']}이 없다")
        elif f"{hashlib.sha256(path.read_bytes()).hexdigest()[:16]}.glb" != s["file"]:
            problems.append(f"{s['name']}: {s['file']}의 내용이 이름의 해시와 다르다")
    extra = sorted(p.name for p in OUT.glob("*.glb") if p.name not in wanted)
    if extra:
        problems.append(f"목록에 없는 파일: {extra}")
    return problems + budget_problems(content)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m horibot_design.model", description="펜던트 화면의 3D 모양 파일 (0048의 5)"
    )
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("build", help="설계에서 data/model/을 다시 쓴다")
    sub.add_parser("check", help="data/model/이 지금 설계와 같은지 본다")
    ns = parser.parse_args(argv)
    if ns.command == "build":
        return build()
    problems = check()
    print("\n".join(problems) if problems else "모양 파일이 지금 설계와 같다")
    return 1 if problems else 0


if __name__ == "__main__":
    raise SystemExit(main())
