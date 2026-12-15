"""젠가 도구와 돌림판 길 1 3D 페이지 (jenga 갈래 007·006, 2026-12-15 Fable 설계).

틀은 젠가 페이지(jenga_page.html)를 같이 쓴다. 도구 형상은 parts/jenga_tools.py(설계 A), 돌림판 형상은
parts/turntable_wide.py(설계 B)다. 팔 자세는 젠가 검토(studies/jenga.py)와 같은 팔 모형, 관절 범위, 부딪힘 검사로 푼 관절
각이다 (쥔 도구는 부딪힘 검사에 넣지 않았다). 밀기와 눈금 자세는 표식이 D405에 읽히는 J6(studies/jenga_tool_view)로 푼다.
좌표는 베이스 좌표 mm(x 앞, y 왼쪽, z 위)다.

    uv run python -m horibot_design.pages.jenga_tools_page      # build/pages/jenga_tools.html
"""

from __future__ import annotations

import json
import math

import numpy as np
import numpy.typing as npt
from build123d import Compound

from horibot_design.pages import HERE, OUT_DIR
from horibot_design.pages import jenga_page as jp
from horibot_design.parts import gripper as gp
from horibot_design.parts import jenga_tools as jt
from horibot_design.parts import turntable_wide as tw
from horibot_design.robot import rotation
from horibot_design.studies import jenga as jg
from horibot_design.studies import jenga_tool_view as tv
from horibot_design.studies import packaging as pk
from horibot_design.studies.packaging import DEG, MM, Z

TITLE = "젠가 도구와 돌림판"
LAY = (jg.TOWER.x, jg.TOWER.y)  # 돌림판 축 (지금 탑 자리)
TOWER = jg.Tower(
    LAY[0], LAY[1], math.pi / 2, base=tw.TOWER_Z, pedestal=tw.PLATE_R
)  # 13층 블록이 로봇 쪽 면(−y)을 본다
TARGET = (13, 0)  # 목표 시험 1: 맨 위층 가운데
PUSH = 30.0  # 미는 깊이 (38 mm는 블록 무게 가운데가 받침 끝 밖이다)
HOLDER_AT = (30.0, 235.0)  # 거치대 가운데 (책상 왼쪽 뒤, 돌림판 옆)
HOLDER_YAW = 0.0  # 칸이 로봇(−y) 쪽으로 열린다
SHOW_X = 235.0  # 부품 보기 줄 (x)
SHOW_Y = {44.0: 5.0}  # 부품 보기에서 선 도구 (판 44를 끼운 것 하나)의 자리 (y)
SPARE_AT = {
    50.0: (215.0, 95.0),
    39.0: (215.0, -85.0),
    35.0: (215.0, -175.0),
}  # 눕힌 여벌의 가운데 (x, y)
SHOW_Z = 30.0  # 부품 보기에서 도구 끝의 높이
SWAP_LIFT = 28.0  # 끼우기 장면에서 머리를 들어 올린 양
TIP_H = gp.H_SHOULDER + jt.length(jt.SOFT)  # 플랜지 면에서 도구 끝까지
HOLD_OPEN = 10.0  # 홈 안에서 벌린 손가락 폭 (블록 홈 잡기와 같음)
FRONT_OPEN = 31.0  # 앞에서 양옆으로 물러 갈 때 (폭 25 + 3 mm씩)
TOOL_G = 31.0  # 도구 무게 [g] (설계 A의 셈 약 30 g)
CALIB_G = 101.0  # 눈금 자세의 짐: 도구 + 접시 + 블록 다섯 (설계 A)
WAIT = np.radians(jp.WAIT_DEG)

FLANGE_T_TOOL = jt.flange_t_tool()  # 도구 좌표 → 플랜지 좌표 (머리 윗면이 손가락 어깨에 온다)

# 먼저 뽑을 것 (맞춤 시험편과 도구 한 벌)을 책상 앞쪽에 뽑는 자세로 늘어놓는 자리 (x, y)
COUPON_AT = {
    "ttw_fit_box": (160.0, 35.0),
    "ttw_fit_tray_a": (215.0, -215.0),
    "ttw_fit_tray_b": (215.0, -105.0),
    "ttw_fit_seat": (110.0, -235.0),
    "ttw_fit_hub": (110.0, -165.0),
    "ttw_fit_axle": (110.0, -115.0),
    "ttw_fit_sleeve_495": (95.0, -82.0),
    "ttw_fit_sleeve_500": (110.0, -82.0),
    "ttw_fit_sleeve_505": (125.0, -82.0),
    "jenga_tool_head": (35.0, -235.0),
    "jenga_tool_force_44": (30.0, -150.0),
}


_TESS: dict[tuple[int, float], tuple[Compound, np.ndarray, list[int]]] = {}


def _mesh_t(shape: Compound, T: np.ndarray, tol: float = 0.1) -> dict:
    """형상을 T로 옮긴 삼각형 그물 (같은 형상을 여러 자리에 놓을 때 한 번만 나눈다)."""
    key = (id(shape), tol)
    if key not in _TESS or _TESS[key][0] is not shape:
        verts, tris = shape.tessellate(tol, 0.3)
        _TESS[key] = (
            shape,
            np.array([[p.X, p.Y, p.Z] for p in verts]),
            [k for tri in tris for k in tri],
        )
    _, v0, idx = _TESS[key]
    v = v0 @ T[:3, :3].T + T[:3, 3]
    return {"v": [round(float(c), 2) for c in v.ravel()], "i": idx}


def _frame(x: npt.ArrayLike, z: npt.ArrayLike, at: npt.ArrayLike) -> np.ndarray:
    """x축, z축, 원점으로 만든 행렬 (y = z × x)."""
    xa = np.asarray(x, float)
    za = np.asarray(z, float)
    xa, za = xa / np.linalg.norm(xa), za / np.linalg.norm(za)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([xa, np.cross(za, xa), za])
    T[:3, 3] = np.asarray(at, float)
    return T


def _yaw(a: float, at: tuple[float, float, float]) -> np.ndarray:
    return _frame(np.array([math.cos(a), math.sin(a), 0.0]), Z, at)


def _move(T: np.ndarray, d: tuple[float, float, float]) -> np.ndarray:
    """T의 좌표에서 d만큼 옮긴 행렬."""
    M = np.eye(4)
    M[:3, 3] = d
    return T @ M


def _up_to_z(up: tuple[float, float, float]) -> np.ndarray:
    """부품 좌표의 up 방향을 +z로 돌리는 행렬 (3 × 3)."""
    u = np.asarray(up, float)
    u = u / np.linalg.norm(u)
    z = np.array([0.0, 0.0, 1.0])
    c = float(u @ z)
    if c > 1.0 - 1e-9:
        return np.eye(3)
    if c < -1.0 + 1e-9:
        return np.diag([1.0, -1.0, -1.0])  # x축으로 180°
    axis = np.cross(u, z)
    s = float(np.linalg.norm(axis))
    k = axis / s
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + s * K + (1.0 - c) * (K @ K)


def _bed_T(shape: Compound, up: tuple[float, float, float], at: tuple[float, float]) -> np.ndarray:
    """뽑는 자세로 책상에 놓는 행렬: 부품의 up이 위, 밑면이 책상, 가운데가 at (x, y)."""
    R = _up_to_z(up)
    verts, _ = shape.tessellate(0.5, 0.5)
    v = np.array([[p.X, p.Y, p.Z] for p in verts]) @ R.T
    lo, hi = v.min(0), v.max(0)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [at[0] - (lo[0] + hi[0]) / 2, at[1] - (lo[1] + hi[1]) / 2, -lo[2]]
    return T


def _tt(x: float, y: float, z: float) -> list[float]:
    """돌림판 좌표 → 베이스 좌표."""
    return [round(LAY[0] + x, 1), round(LAY[1] + y, 1), round(z, 1)]


def _cam(pos: tuple[float, float, float], target: tuple[float, float, float]) -> dict:
    return {"pos": [round(v, 1) for v in pos], "target": [round(v, 1) for v in target]}


def _holder_T() -> np.ndarray:
    return _yaw(HOLDER_YAW, (HOLDER_AT[0], HOLDER_AT[1], 0.0))


def _holder_point(p: tuple[float, float, float]) -> np.ndarray:
    return (_holder_T() @ np.array([*p, 1.0]))[:3]


def _show_T(leaf: float) -> np.ndarray:
    """부품 보기: 끝이 밑, 도구의 xz 면(얇은 한 장)이 로봇 쪽(−x)을 본다. 도구 x = 베이스 −y, 도구 y = 베이스 +x."""
    return _frame(np.array([0.0, -1.0, 0.0]), Z, (SHOW_X, SHOW_Y[leaf], SHOW_Z + jt.length(leaf)))


def _spare_T(leaf: float, at: tuple[float, float]) -> np.ndarray:
    """여벌 힘 재는 부분: 뽑힌 그대로(−y 면이 책상) 눕혀, 긴 쪽이 베이스 x를 보게 at에 둔다."""
    T = _bed_T(jt.cartridge(leaf), (0.0, 1.0, 0.0), (0.0, 0.0))
    return _yaw(math.pi / 2, (at[0], at[1], 0.0)) @ T


# ------------------------------------------------------------------------------------------------
# 팔 자세


def _scene_room(h, holder: bool = False) -> pk.Scene:  # type: ignore[no-untyped-def]
    """책상 여유와 벽. holder면 거치대 둘레 상자도 넣는다 (팔이 거치대를 지나가지 않게)."""
    b = pk.Builder()
    jg.room(b)
    if holder:
        bx, by = jt.BASE[0] / 2, jt.BASE[1] / 2
        b.box(
            0,
            "holder",
            (-bx * MM, -by * MM, 0.0),
            (bx * MM, by * MM, (jt.SHELF_Z + jt.GUIDE_H) * MM),
            material="tool",
            mass=0.0,
            group="벽",
            frame=(np.array([HOLDER_AT[0], HOLDER_AT[1], 0.0]) * MM, rotation(Z, HOLDER_YAW)),
        )
    return jg.scene_of(h, b.prims)


def _solve(h, steps: list[tuple[pk.Scene, np.ndarray]], what: str) -> list[np.ndarray]:  # type: ignore[no-untyped-def]
    return jp._need(jg.chain(h, steps), what)


def _tool_steps(h, qs: list[np.ndarray]) -> list[np.ndarray]:  # type: ignore[no-untyped-def]
    """자세마다 쥔 도구의 베이스 좌표 행렬."""
    return [jp._flange_mm(h, q) @ FLANGE_T_TOOL for q in qs]


def reads_marks(q: np.ndarray) -> bool:
    """자세 q의 J6에서 D405가 표식 한 벌을 읽는가 (studies/jenga_tool_view, 흔든 자세까지). 카메라에 대한 도구 자리는
    J6 하나로 정해진다."""
    return tv.readable(jt.SOFT, math.degrees(float(q[5]))) is not None


ROLLS = (0.0, 180.0, 30.0, 330.0, 150.0, 210.0, 90.0, 270.0, 60.0, 120.0, 240.0, 300.0)


def _readable_chain(h, d: np.ndarray, x0: np.ndarray, make, what: str) -> list[np.ndarray]:  # type: ignore[no-untyped-def]
    """도구 축 d 둘레로 손가락 방향 x0을 돌려 가며 줄을 풀고, 자세마다 표식이 읽히는 첫 줄을 낸다."""
    for roll in ROLLS:
        t = math.radians(roll)
        x_t = x0 * math.cos(t) + np.cross(d, x0) * math.sin(t)
        path = jg.chain(h, make(x_t))
        if path is not None and all(reads_marks(q) for q in path):
            return path
    raise RuntimeError(f"젠가 도구 페이지의 자세를 풀지 못했다 (표식이 읽히는 J6): {what}")


def push_path() -> tuple[list[np.ndarray], list[np.ndarray]]:
    """휘는 손끝으로 맨 위층 가운데를 로봇 쪽 면에서 미는 길: 끝면 앞 15 mm, 닿음, 30 mm 민 자리.
    수평으로 미는 자세에서 D405는 늘 도구 옆(수평)에 온다. 표식이 읽히는 J6(0° 둘레)를 고르면 손가락이 위아래로
    벌어진다."""
    h = jg.arm(HOLD_OPEN, TOOL_G)
    layer, i = TARGET
    a = TOWER.axis(layer)
    face = TOWER.block(layer, i) - a * jg.BLOCK_L / 2
    sc = jg.Scenes(TOWER)
    full = sc.get(h, ("full",), lambda: jg.tower_prims(TOWER))

    def make(x_t: np.ndarray) -> list:
        return [
            (full, jg.flange_pose(face + a * s, x_t, a, (0.0, TIP_H, 0.0)))
            for s in (-15.0, 0.0, PUSH)
        ]

    qs = _readable_chain(h, a, np.cross(Z, a), make, "휘는 손끝으로 밀기")
    return qs, _tool_steps(h, qs)


def front_grab_path() -> list[np.ndarray]:
    """180° 돌린 뒤 로봇 쪽으로 나온 끝(PUSH)을 앞에서 양옆으로 무는 길: 50 mm 뒤, 무는 자리, 다 뺀 자리."""
    h = jg.arm(FRONT_OPEN, 0.0)
    layer, i = TARGET
    a = TOWER.axis(layer)
    face = TOWER.block(layer, i) - a * jg.BLOCK_L / 2
    tip_at = face - a * (PUSH - 20.0)  # 나온 끝 30 mm 가운데 20 mm를 손가락이 겹친다
    x_t = np.cross(Z, a)
    sc = jg.Scenes(TOWER)
    stub = sc.get(h, ("stub",), lambda: jg.tower_prims(TOWER, stub=(layer, i, -PUSH)))
    gone = sc.get(h, ("slot",), lambda: jg.tower_prims(TOWER, slot=(layer, i)))
    out = jg.BLOCK_L - PUSH + 10.0
    poses = [
        jg.flange_pose(tip_at - a * 50.0, x_t, a, (0.0, gp.H_TIP, 0.0)),
        jg.flange_pose(tip_at, x_t, a, (0.0, gp.H_TIP, 0.0)),
        jg.flange_pose(tip_at - a * out, x_t, a, (0.0, gp.H_TIP, 0.0)),
    ]
    return _solve(h, [(stub, poses[0]), (stub, poses[1]), (gone, poses[2])], "앞에서 양옆으로 물기")


def holder_path() -> tuple[list[np.ndarray], list[np.ndarray]]:
    """거치대 칸 0의 도구를 집는 길: 45 mm 위, 앉은 자리 (손가락이 홈에)."""
    h = jg.arm(HOLD_OPEN, TOOL_G)
    head = _holder_point(jt.tool_on_holder(0))
    x_t = _holder_T()[:3, :3] @ np.array([0.0, 1.0, 0.0])  # 도구 x = 거치대 y (칸 방향)
    down = -np.asarray(Z, float)
    room = _scene_room(h, holder=True)
    poses = [
        jg.flange_pose(head + np.array([0.0, 0.0, lift]), x_t, down, (0.0, gp.H_SHOULDER, 0.0))
        for lift in (45.0, 0.0)
    ]
    qs = _solve(h, [(room, T) for T in poses], "거치대에서 도구 집기")
    return qs, _tool_steps(h, qs)


CALIB_AT = (240.0, -150.0, 270.0)  # 눈금 재기: 도구 머리 윗면 자리


def calib_path() -> tuple[list[np.ndarray], list[np.ndarray]]:
    """도구를 끝이 밑으로 세워 들고 접시를 건 자세 (표식이 읽히는 J6)."""
    h = jg.arm(HOLD_OPEN, CALIB_G)
    down = -np.asarray(Z, float)
    room = _scene_room(h)

    def make(x_t: np.ndarray) -> list:
        return [(room, jg.flange_pose(np.array(CALIB_AT), x_t, down, (0.0, gp.H_SHOULDER, 0.0)))]

    qs = _readable_chain(h, down, np.array([0.0, -1.0, 0.0]), make, "눈금 재기 자세")
    return qs, _tool_steps(h, qs)


SWEEP_J6 = (0.0, 20.0, 40.0, 60.0, 90.0, 180.0)  # 그리퍼 돌리기 장면: 닿는 자세의 J6에 더하는 각
BLOCKERS = (("gripper", "그리퍼 몸"), ("도구", "도구"))  # 검사의 가린 까닭 → 쉬운 말
OTHER_WHY = (("화면 밖", "화면 밖"), ("비스듬", "너무 비스듬"), ("거리", "거리"), ("뒷면", "뒷면"))


def read_label(j6_deg: float) -> str:
    """J6에서 설계 검사(studies/jenga_tool_view, 흔든 자세까지)가 본 표식 결과를 한 줄로."""
    faces: dict[str, list[tv.MarkView]] = {}
    for mv in tv.views(jt.SOFT, j6_deg):
        faces.setdefault(mv.mark.face, []).append(mv)
    whole = [face for face, mvs in faces.items() if all(mv.seen for mv in mvs)]
    a = (j6_deg + 180.0) % 360.0 - 180.0
    name = f"J6 {180.0 if abs(a + 180.0) < 1e-6 else a:.0f}°"
    if len(whole) == len(faces):
        return f"{name}: 줄 여섯 다 읽힘"
    if whole:
        return f"{name}: 카메라 쪽 한 벌(줄 셋) 읽힘"
    why = " ".join(mv.why for mvs in faces.values() for mv in mvs if not mv.seen)
    hidden = [ko for key, ko in BLOCKERS if key in why]
    parts = (["·".join(hidden) + "에 가림"] if hidden else []) + [
        ko for key, ko in OTHER_WHY if key in why
    ]
    return f"{name}: 못 읽음 ({', '.join(parts) or why})"


def j6_sweep(contact: np.ndarray) -> tuple[list[np.ndarray], list[np.ndarray], list[str]]:
    """닿는 자세에서 J6만 돌린 자세들, 그때의 도구 자리, 표식 결과. 카메라와 도구의 상대 자리는 J6만으로 정해져서, 검사의
    결과가 이 자세에도 그대로 맞는다 (탑은 검사에 없다)."""
    h = jg.arm(HOLD_OPEN, TOOL_G)
    qs = []
    for d in SWEEP_J6:
        q = np.array(contact, dtype=float)
        q[5] = float(contact[5]) + math.radians(d)
        qs.append(q)
    labels = [read_label(math.degrees(float(q[5]))) for q in qs]
    return qs, _tool_steps(h, qs), labels


# ------------------------------------------------------------------------------------------------
# 물체


def tool_keys(key: str) -> list[str]:
    """도구 하나의 그림 조각 (머리와 힘 재는 부분, 조임 볼트, 표식 펜)."""
    return [key, key + "-bolt", key + "-ink"]


def extras(
    push_tools: list[np.ndarray],
    hold_tools: list[np.ndarray],
    calib_tools: list[np.ndarray],
    sweep_tools: list[np.ndarray],
) -> dict[str, dict]:
    out: dict[str, dict] = {}
    body = Compound([jt.head(), jt.cartridge(jt.SOFT)])
    bolt = jt.clamp_bolt()
    ink = {leaf: jt.ink(leaf) for leaf in jt.VARIANTS}

    def tool(key: str, T: np.ndarray) -> None:
        """머리 하나에 판 44를 끼운 도구 (판 중에 쓰는 것)."""
        out[key] = {**_mesh_t(body, T, 0.08), "c": "white"}
        out[key + "-bolt"] = {**_mesh_t(bolt, T, 0.1), "c": "steel"}
        out[key + "-ink"] = {**_mesh_t(ink[jt.SOFT], T, 0.05), "c": "ink"}

    # 부품 보기: 판 44를 끼운 도구 하나. 여벌 힘 재는 부분 셋은 뽑힌 그대로 책상에 눕혀 둔다 (도구가 넷으로 보이지 않게)
    tool("show-44", _show_T(jt.SOFT))
    for leaf, at in SPARE_AT.items():
        T = _spare_T(leaf, at)
        out[f"cart-{leaf:.0f}"] = {**_mesh_t(jt.cartridge(leaf), T, 0.08), "c": "white"}
        out[f"cart-{leaf:.0f}-ink"] = {**_mesh_t(ink[leaf], T, 0.05), "c": "ink"}
    # 끼우기: 머리와 볼트를 들어 올린 모습 (판 44 자리)
    S = _show_T(jt.SOFT)
    out["swap-cart"] = {**_mesh_t(jt.cartridge(jt.SOFT), S, 0.08), "c": "white"}
    out["swap-cart-ink"] = {**_mesh_t(ink[jt.SOFT], S, 0.05), "c": "ink"}
    lifted = _move(S, (0.0, 0.0, SWAP_LIFT))
    out["swap-head"] = {**_mesh_t(jt.head(), lifted, 0.08), "c": "white"}
    out["swap-bolt"] = {**_mesh_t(bolt, lifted, 0.1), "c": "steel"}
    for k, T in enumerate(push_tools):
        tool(f"push-{k}", T)
    for k, T in enumerate(hold_tools):
        tool(f"hold-{k}", T)
    for k, T in enumerate(calib_tools):
        tool(f"calib-{k}", T)
    for k, T in enumerate(sweep_tools):
        tool(f"sweep-{k}", T)
    # 거치대 (도구는 하나라 칸 0에만 둔다. 칸 1은 둘째 머리를 뽑을 때의 자리)
    out["holder"] = {**_mesh_t(jt.holder(), _holder_T(), 0.1), "c": "white"}
    # 눈금 접시: 걸이 구멍이 도구 끝의 가로 구멍에, 구멍 축이 도구 y
    T = calib_tools[0]
    hole = T @ np.array([0.0, 0.0, jt.layout(jt.SOFT)["tip_end"] + jt.HANG_HOLE[1], 1.0])
    dish_T = _frame(T[:3, 1], Z, hole[:3])
    out["dish"] = {**_mesh_t(jt.dish(), dish_T, 0.1), "c": "white"}
    floor = -jt.HANGER[2]
    for n in range(2):  # 블록 둘을 접시 y로 눕혀 얹음
        bT = dish_T @ _frame(np.array([0.0, 1.0, 0.0]), Z, (0.0, 0.0, floor + n * jg.BLOCK_T))
        out[f"dish-block-{n}"] = {**_mesh_t(_block(), bT, 0.1), "c": "blockW"}
    # 돌림판: 판 0°(기준 벽이 −x, −y)와 180°(밀 때. 기준 벽이 로봇 반대쪽)
    TT = _yaw(0.0, (LAY[0], LAY[1], 0.0))
    TT180 = _yaw(math.pi, (LAY[0], LAY[1], 0.0))
    for name, shape, color in tw.placed():
        out[f"tw-{name}"] = {**_mesh_t(shape, TT, 0.1), "c": color}
        if name in ROTATING:
            out[f"tw-{name}-180"] = {**_mesh_t(shape, TT180, 0.1), "c": color}
    # 먼저 뽑을 것: 맞춤 시험편과 도구 한 벌을 뽑는 자세로
    first = {**tw.coupons(), **{k: v for k, v in jt.printed().items() if k in COUPON_AT}}
    for name, (shape, up, color, _preset, _count) in first.items():
        T = _bed_T(shape, up, COUPON_AT[name])
        out[f"cp-{name}"] = {**_mesh_t(shape, T, 0.1), "c": "cap" if color == "black" else "white"}
    return out


ROTATING = ("도는 판", "젠가 상판")  # 판과 같이 도는 것


def turntable_keys(turn: float = 0.0, drop: tuple[str, ...] = ()) -> list[str]:
    """돌림판 그림 조각 (turn: 판의 돌림 0 또는 180)."""
    out = []
    for name, _, _ in tw.placed():
        if name in drop:
            continue
        out.append(f"tw-{name}-180" if turn == 180.0 and name in ROTATING else f"tw-{name}")
    return out


_BLOCK: Compound | None = None


def _block() -> Compound:
    global _BLOCK
    if _BLOCK is None:
        from horibot_design.parts import jenga as jb

        _BLOCK = jb.block()
    return _BLOCK


# ------------------------------------------------------------------------------------------------
# 장면


def _eye_numbers() -> dict[str, float]:
    """J6 0°에서 D405가 본 표식 (흔들지 않은 자세): 비스듬함과 1 mm 휨의 화소, 거리의 범위."""
    mvs = tv.views(jt.SOFT, 0.0, shake=False)
    inc = [mv.incidence for mv in mvs]
    shift = [mv.shift_px for mv in mvs if mv.mark.part == "mover"]
    dist = [mv.dist for mv in mvs]
    return {
        "inc0": min(inc),
        "inc1": max(inc),
        "px0": min(shift),
        "px1": max(shift),
        "d0": min(dist),
        "d1": max(dist),
    }


def _readable_span() -> tuple[float, float]:
    """J6 0° 둘레에서 표식이 읽히는 범위 [°] (5° 간격, 흔든 자세까지)."""
    lo = hi = 0.0
    while tv.readable(jt.SOFT, lo - 5.0) is not None and lo > -90.0:
        lo -= 5.0
    while tv.readable(jt.SOFT, hi + 5.0) is not None and hi < 90.0:
        hi += 5.0
    return lo, hi


def scenes(paths: dict) -> list[dict]:
    tower = jp._layers(jg.LAYERS)
    no_target = jp._layers(jg.LAYERS, skip=TARGET)
    wait = [jp._step(WAIT, 16.0, None, False, "팔은 대기 자세")]
    p = jt.layout(jt.SOFT)
    eye = _eye_numbers()
    span = _readable_span()
    k = {leaf: jt.stiffness(leaf) for leaf in jt.VARIANTS}
    stop = {leaf: k[leaf] * jt.STOP for leaf in jt.VARIANTS}

    def at_show(x: float, z: float, leaf: float = jt.SOFT, y: float = -jt.BODY_HW) -> list[float]:
        # 부품 보기 도구 위 점: 도구 좌표 (x, y, z) → 베이스 (도구 x = −y, 도구 y = +x)
        return [
            round(SHOW_X + y - 0.5, 1),
            round(SHOW_Y[leaf] - x, 1),
            round(SHOW_Z + jt.length(leaf) + z, 1),
        ]

    def scene(key: str, group: str, title: str, text: str, extra: list[str], **kw: object) -> dict:
        return {
            "key": key,
            "group": group,
            "title": title,
            "text": text,
            "tower": kw.pop("tower", []),
            "loose": [],
            "steps": kw.pop("steps", wait),
            "rel": kw.pop("rel", None),
            "view": kw.pop("view", "near"),
            "extra": extra,
            **kw,
        }

    layer, i = TARGET
    a = TOWER.axis(layer)
    block0 = jp.tower_block(TOWER, layer, i)
    pushed = jp.tower_block(TOWER, layer, i, PUSH)
    out_blk = jp.tower_block(TOWER, layer, i, -PUSH)
    face = TOWER.block(layer, i) - a * jg.BLOCK_L / 2

    push_q, _ = paths["push"]
    grab_q = paths["grab"]
    hold_q, _ = paths["hold"]
    calib_q, _ = paths["calib"]
    sweep_q, _, sweep_labels = paths["sweep"]
    hf = jg.arm(FRONT_OPEN, 0.0)
    rel = np.linalg.inv(jp._flange_mm(hf, grab_q[1])) @ out_blk
    push_steps = [
        {
            **jp._step(push_q[0], HOLD_OPEN, block0, False, "끝면 앞 15 mm"),
            "x": tool_keys("push-0"),
        },
        {
            **jp._step(push_q[1], HOLD_OPEN, block0, False, "닿음 (휨이 보이기 시작)"),
            "x": tool_keys("push-1"),
        },
        {
            **jp._step(push_q[2], HOLD_OPEN, pushed, False, f"{PUSH:.0f} mm 밀었음"),
            "x": tool_keys("push-2"),
        },
    ]
    sweep_steps = [
        {**jp._step(q, HOLD_OPEN, block0, False, label), "x": tool_keys(f"sweep-{k}")}
        for k, (q, label) in enumerate(zip(sweep_q, sweep_labels, strict=True))
    ]
    hi_z = jt.SEAT_Z + jt.LEDGE_UP
    sy = SHOW_Y[jt.SOFT]
    show_cam = _cam(
        (SHOW_X - 185.0, sy - 55.0, SHOW_Z + jt.length() + 70.0),
        (SHOW_X, sy, SHOW_Z + jt.length() - 45.0),
    )
    leaves = " · ".join(f"{leaf:.0f}" for leaf in jt.VARIANTS)
    push_j6 = math.degrees(float(push_q[1][5]))
    calib_j6 = math.degrees(float(calib_q[0][5]))
    hold_j6 = math.degrees(float(hold_q[1][5]))
    top_w = tw.TRAY_MAX

    return [
        scene(
            "tool",
            "휘는 손끝",
            "휘는 손끝 (판 44 mm)",
            f"그리퍼가 집어 쓰는 출력 도구예요. 위의 머리({jt.HEAD[0]:.0f} × {jt.HEAD[1]:.0f} × {jt.HEAD[2]:.0f})는 윗면에 "
            "블록과 똑같은 홈이 있어서, 블록을 쌓을 때처럼 오므린 손가락 끝을 홈에 넣고 벌려 쥐어요. 그 밑의 힘 재는 부분은 "
            f"두께 {2 * jt.BODY_HW:.0f} mm의 얇은 한 장이에요. 고정 틀과 움직이는 덩이를 얇은 판 두 장(두께 {jt.LEAF_T:g}, "
            f"폭 {jt.LEAF_W:.0f})이 잇고, 끝으로 블록을 밀면 덩이가 머리 쪽으로 곧게 밀리다가 {jt.STOP:.0f} mm에서 멈춤턱에 "
            "닿아요. 양 끝의 턱 위에 펜으로 칠한 짧은 줄이 셋씩 있어요: 틀의 낮은 줄, 틀의 높은 줄, 덩이의 줄. 휘지 않으면 "
            f"덩이 줄과 틀의 높은 줄이 같은 높이이고, 휜 만큼 어긋나요. 틀의 두 줄은 높이가 {jt.RULER:.0f} mm 달라서 화면 "
            f"속 자가 돼요. 휨 × 단단함(셈 {k[jt.SOFT]:.2f} N/mm) = 미는 힘. 끝은 {jt.TIP[0]:.0f} × {jt.TIP[1]:.0f} mm라 "
            f"블록 사이 18 mm 칸에 위아래 5 mm씩 남고, 길이는 {jt.length():.0f} mm예요.",
            tool_keys("show-44"),
            tags=[
                {"p": at_show(0.0, 2.0), "t": "블록과 같은 홈 (손가락으로 벌려 쥠)"},
                {
                    "p": at_show(jt.HEAD[0] / 2 + 3.0, jt.SEAT_Z + jt.BOLT_UP),
                    "t": "조임 볼트 M3 × 8",
                },
                {"p": at_show(-jt.MOVER_X[1] + 2.0, hi_z, y=0.0), "t": "덩이의 줄"},
                {
                    "p": at_show(-jt.FRAME_X[1], hi_z - jt.RULER, y=0.0),
                    "t": "틀의 줄 둘 (4 mm 다름)",
                },
                {"p": at_show(0.0, p["leaf1"]), "t": "얇은 판 두 장"},
                {"p": at_show(-p["x_in"] - 2.0, p["mover_top"] + 1.5), "t": "멈춤턱 (3 mm)"},
                {
                    "p": at_show(0.0, p["tip_end"] + 4.0),
                    "t": f"가는 끝 {jt.TIP[0]:.0f} × {jt.TIP[1]:.0f}",
                },
            ],
            cam=show_cam,
        ),
        scene(
            "variants",
            "휘는 손끝",
            "도구는 하나, 힘 재는 부분만 바꿔 끼움",
            "도구는 하나예요. 위의 작은 머리(그리퍼가 쥐는 곳)는 한 번만 뽑고, 그 밑의 힘 재는 부분만 바꿔 끼워요 (사용자 "
            "생각). 힘 재는 부분은 속의 작은 조각이 아니라 머리 밑에서 끝까지의 몸이에요: 얇은 판은 틀·움직이는 덩이와 한 "
            "번에 뽑아야 흔들림 없이 힘을 재서, 이 몸째로 바꿔요. 서 있는 것이 판 44를 끼운 도구이고, 눕혀 둔 셋은 바꿔 "
            f"끼울 여벌이에요 (뽑힌 모양 그대로). 판 길이({leaves} mm)만 다르고 바깥 꼴, 표식, 길이가 같아요. 하나씩 끼워 "
            "눈금을 매기고 블록을 밀어 보아 잘 맞는 단단함을 골라요. 셈(PLA E 3 GPa 가정)으로는 "
            + ", ".join(
                f"판 {leaf:.0f} mm {k[leaf]:.2f} N/mm (멈춤턱 {stop[leaf]:.1f} N)"
                for leaf in jt.VARIANTS
            )
            + "예요. 판 두께가 조금만 달라도 단단함이 크게 달라져 뽑은 것마다 눈금을 매겨요. 발 밑면의 금 개수(1 ~ 4)로 "
            "어느 것인지 가려요.",
            tool_keys("show-44")
            + [key for leaf in SPARE_AT for key in (f"cart-{leaf:.0f}", f"cart-{leaf:.0f}-ink")],
            tags=[
                {"p": at_show(0.0, 6.0), "t": "머리 (하나만 뽑음)"},
                {"p": at_show(0.0, p["leaf1"]), "t": "힘 재는 부분 (판 44, 끼운 것)"},
                *(
                    {
                        "p": [at[0], at[1], 2 * jt.BODY_HW + 3.0],
                        "t": f"여벌: 판 {leaf:.0f} mm · {k[leaf]:.2f} N/mm",
                    }
                    for leaf, at in SPARE_AT.items()
                ),
            ],
            cam=_cam(
                (SHOW_X + 420.0, -40.0 - 60.0, SHOW_Z + jt.length() + 260.0),
                (SHOW_X - 10.0, -40.0, 40.0),
            ),
        ),
        scene(
            "swap",
            "휘는 손끝",
            "끼우기: 제비꼬리와 볼트 하나",
            "머리를 들어 올려 보인 모습이에요. 힘 재는 부분 위의 제비꼬리를 머리 밑 홈의 트인 옆에서 밀어 넣으면 막힌 "
            "끝에서 멈춰요. 머리 끝의 M3 × 8 볼트를 2.5 mm 육각렌치로 조이면 볼트 끝이 제비꼬리의 기운 "
            "옆면을 밀어, 반대쪽 옆면에 붙이고 판을 머리 밑면으로 끌어 올려요. 미는 힘은 판 윗면에서 머리 밑면으로 바로 가고, "
            "볼트가 풀려도 제비꼬리가 걸려 빠지지 않아요. 바꿀 때는 볼트를 한 바퀴 풀고 밀어 빼요. 표식 여섯은 모두 힘 재는 "
            "부분에 있어서, 끼운 자리가 조금 달라도 읽는 값은 같아요.",
            ["swap-cart", "swap-cart-ink", "swap-head", "swap-bolt"],
            tags=[
                {"p": at_show(0.0, jt.SEAT_Z + SWAP_LIFT - 2.0), "t": "머리 밑 제비꼬리 홈"},
                {"p": at_show(0.0, jt.SEAT_Z + 3.0), "t": "제비꼬리"},
                {
                    "p": at_show(jt.HEAD[0] / 2 + 3.0, jt.SEAT_Z + jt.BOLT_UP + SWAP_LIFT),
                    "t": "M3 × 8 (너트는 머리 속)",
                },
            ],
            cam=_cam(
                (SHOW_X - 150.0, sy - 120.0, SHOW_Z + jt.length() + 60.0),
                (SHOW_X, sy, SHOW_Z + jt.length() - 10.0),
            ),
        ),
        scene(
            "holder",
            "도구 집기",
            "거치대에서 집기",
            f"도구는 머리를 위로 해서 거치대 칸에 걸쳐 둬요. 칸 폭 {jt.SLOT_W:.0f} mm로 힘 재는 부분(두께 8)이 내려가고, "
            "머리가 양옆에 얹혀요. 머리 자리 둘레의 45° 비탈이 조금 틀려도 머리를 제자리로 미끄러뜨려요. 팔은 위에서 내려와 "
            "손가락 끝을 홈에 넣고 벌려 쥐고, 들어 올려 앞(칸이 열린 쪽)으로 빼요. 블록을 집을 때와 같은 움직임이에요. 칸은 "
            "둘이지만 도구는 하나라 한 칸만 써요. 판 중에 두 단단함을 다 써야 한다고 나오면 그때 머리를 하나 더 뽑아 빈 칸에 "
            f"둬요 (사람 손 없이 바꿔 쓰려고). 이 자세의 J6는 {hold_j6:.0f}°이고, 이때도 표식이 읽혀요.",
            ["holder"],
            tags=[
                {
                    "p": [
                        round(v, 1)
                        for v in _holder_point((jt.SLOT_X[1], jt.TOOL_Y, jt.SHELF_Z + 10.0))
                    ],
                    "t": "빈 칸 (둘째 머리를 뽑을 때)",
                }
            ],
            steps=[
                {
                    **jp._step(hold_q[0], HOLD_OPEN, None, False, "45 mm 위"),
                    "x": tool_keys("hold-0"),
                },
                {
                    **jp._step(hold_q[1], HOLD_OPEN, None, False, "손가락이 홈에 들어가 벌림"),
                    "x": tool_keys("hold-1"),
                },
            ],
            cam=_cam(
                (HOLDER_AT[0] + 150.0, HOLDER_AT[1] + 240.0, 250.0),
                (HOLDER_AT[0], HOLDER_AT[1], 90.0),
            ),
        ),
        scene(
            "calib",
            "도구 집기",
            "눈금 매기기",
            "뽑은 힘 재는 부분마다 한 번, 블록을 추로 써서 휨과 힘의 줄을 얻어요. 도구를 끝이 밑으로 세워 들고, 끝의 가로 "
            "구멍에 M3 × 12로 접시를 걸어요 (놀게 두어 그네처럼 매달려요). 사람이 블록을 0 ~ 5개 얹으면 손목 카메라가 "
            f"표식으로 휨을 읽어요. 세 번 되풀이해 되풀이 차와 영점 돌아옴도 봐요. 이 자세의 J6는 {calib_j6:.1f}°예요. 세운 "
            "자세와 눕혀 미는 자세는 덩이 제 무게 때문에 영점이 조금 달라서, 영점은 쓰는 자세에서 다시 읽어요.",
            ["dish", "dish-block-0", "dish-block-1"],
            steps=[
                {
                    **jp._step(calib_q[0], HOLD_OPEN, None, False, "블록 둘 (0.23 N)"),
                    "x": tool_keys("calib-0"),
                }
            ],
            cam=_cam(
                (CALIB_AT[0] + 330.0, CALIB_AT[1] - 300.0, CALIB_AT[2] - 40.0),
                (CALIB_AT[0], CALIB_AT[1], CALIB_AT[2] - 125.0),
            ),
        ),
        scene(
            "push",
            "한 수",
            "휘는 손끝으로 밀기",
            f"목표 시험 1의 맨 위층 가운데예요. 팔은 탑의 한 면(로봇 쪽) 앞에서만 일해요. 끝면 자리를 셈하지 않고, 휨이 보일 "
            f"때까지 다가가 닿아요. 0.5 mm씩 2 mm까지 밀며 힘(휨)과 이웃 움직임을 읽고, 괜찮으면 {PUSH:.0f} mm까지 밀어요. "
            f"밀 때는 판을 180° 돌려 두어 쟁반의 단단한 기준 벽 쪽으로 밀어요 (누름판 쪽으로 밀면 누름판이 휘어요). 손목 "
            f"카메라(D405)는 J6 몸통에 달려 그리퍼와 같이 돌지 않아서, 이 자세에서 도구 옆에 와요. J6 {push_j6:.0f}°로 쥐면 "
            "손가락은 위아래로 벌어지고, 카메라는 도구의 양 끝 턱 위 줄 여섯을 다 봐요. 그리퍼 몸통과 카메라는 도구 길이만큼 "
            '탑에서 떨어져 있어요. 오른쪽 위 "D405 눈"을 누르면 카메라가 보는 모습이 나와요.',
            turntable_keys(180.0),
            tower=no_target,
            steps=push_steps,
            cam=_cam(
                (face[0] + 260.0, face[1] - 260.0, face[2] + 90.0),
                (face[0] - 10.0, face[1] - 40.0, face[2] - 10.0),
            ),
        ),
        scene(
            "push-eye",
            "한 수",
            "D405 눈으로 본 밀기",
            f"위 장면을 D405 컬러 눈 자리에서 본 모습이에요. 점선이 사진 테두리(가로 84°·세로 58°)이고, 실제 사진과는 위아래나 좌우가 뒤집혀 보일 수 있어요. 도구 양 끝의 턱 위 줄 "
            f"여섯이 보여요. 셈으로 표식 면을 {eye['inc0']:.0f} ~ {eye['inc1']:.0f}° 비스듬히, {eye['d0']:.0f} ~ "
            f"{eye['d1']:.0f} mm에서 봐서, 1 mm 휨이 화면에서 {eye['px0']:.1f} ~ {eye['px1']:.1f}화소 움직여요. "
            f"설계 검사(studies/jenga_tool_view)가 J6 {span[0]:.0f}° ~ +{span[1]:.0f}°와 그 반대편(180° 둘레)에서, "
            "도구를 ±2 mm·±2° 흔든 자세까지 줄 여섯의 가운데와 양 끝이 화면 안이고 도구·팔·그리퍼에 가리지 않는 것을 봐요. "
            "실제 사진에서 펜 줄이 읽히는지는 첫 장으로 봐요.",
            turntable_keys(180.0),
            tower=no_target,
            steps=push_steps,
            view="eye",
        ),
        scene(
            "push-j6",
            "한 수",
            "그리퍼를 돌리면 (D405 눈)",
            "밀기에서 닿은 자세 그대로 J6만 돌려 본 모습이에요. D405는 J6 몸통에 달려 그리퍼와 같이 돌지 않아서, J6를 "
            "돌리면 카메라 앞에서 도구만 돌아요. 단계를 넘기면 J6가 "
            + " → ".join(f"{d:.0f}" for d in SWEEP_J6)
            + "°로 가고, 단계 이름이 설계 검사(도구를 ±2 mm·±2° 흔든 자세까지)의 결과예요. "
            f"J6 {span[0]:.0f}° ~ +{span[1]:.0f}°와 그 반대편(180° 둘레)에서는 적어도 카메라 쪽 한 벌(줄 셋)이 다 보이고, "
            "그 사이(45° ~ 135°)는 도구와 그리퍼 몸에 가려 못 읽어요. 그래서 밀기 자세는 표식이 읽히는 J6로만 풀어요. "
            "끝이 8 × 8이라 J6가 달라도 미는 자리는 같아요. 검사는 탑을 넣지 않아서, 탑이 가리는지는 이 그림으로 봐요.",
            turntable_keys(180.0),
            tower=no_target,
            steps=sweep_steps,
            view="eye",
        ),
        scene(
            "turntable",
            "돌림판",
            "돌림판 길 1",
            f"12-14에 고른 A(서보는 판 가운데 밑에 혼으로 바로, 톱니 없음)를 넓고 낮게 다듬은 모습이에요. 받침 바닥 지름 "
            f"{2 * tw.BASE_R:.0f}, 판 지름 {2 * tw.PLATE_R:.0f}, 탑 밑면은 책상에서 {tw.TOWER_Z:.1f} mm예요 (가로 : 높이 "
            f"{2 * tw.BASE_R / tw.TOWER_Z:.1f} : 1). 판이 탑보다 커서 탑 모서리가 판 밖으로 나오지 않아요. 검정 젠가 상판이 "
            f"1층을 잡아요 (치수가 조금 달라도 잡는 누름판 쟁반). 굴림대 625ZZ {len(tw.ROLLER_AZ)}개가 판을 받쳐요. 보드 "
            "OpenRB-150은 받침 옆에 붙은 작은 상자에 넣고(받침과 한 부품), XL330에 딸려 온 18 cm 선으로 이어요.",
            turntable_keys(),
            tower=tower,
            tags=[
                {"p": _tt(0.0, -tw.PLATE_R, tw.TRACK_Z), "t": f"판 지름 {2 * tw.PLATE_R:.0f}"},
                {
                    "p": _tt(tw.BASE_R * 0.7, -tw.BASE_R * 0.7, 6.0),
                    "t": f"받침 지름 {2 * tw.BASE_R:.0f}",
                },
                {
                    "p": [round(face[0], 1), round(face[1], 1), round(face[2] + 12.0, 1)],
                    "t": "로봇이 일하는 면",
                },
            ],
            cam=_cam((LAY[0] + 330.0, LAY[1] - 380.0, 330.0), (LAY[0] - 20.0, LAY[1], 110.0)),
        ),
        scene(
            "tray",
            "돌림판",
            "1층 누름판 쟁반",
            f"탑을 뺀 젠가 상판이에요. ㄱ자의 단단한 기준 벽 둘(높이 {tw.TRAY_H:.0f})과, 맞은편 두 쪽의 얇게 휘는 누름판 "
            f"셋씩이 1층을 기준 벽에 살짝 눌러 붙여요. 블록이 조금 크거나 작아도, 로봇이 1 mm씩 띄워 놓아도 누름판이 더 "
            f"휘거나 덜 휘어 잡아요: 1층 너비 75 ~ {top_w:.0f} mm를 두 방향 모두 받아요. 누름판 위는 바깥으로 비스듬해서 "
            f"위에서 내려놓으면 벌어지며 들어가요. 누름 힘은 셈으로 75 mm일 때 한 쪽 {tw.tray_force(75.0):.1f} N, "
            f"{top_w:.0f} mm일 때 {tw.tray_force(top_w):.1f} N이에요. 실제 힘은 시험 테 둘로 블록을 놓아 보고 골라요. "
            "1층 블록은 빼지 않아요. 상판은 M3 × 8 넷으로 판에 조여 바꿔 끼워요.",
            turntable_keys(),
            tags=[
                {
                    "p": _tt(tw.DATUM - 1.5, 20.0, tw.TOWER_Z + tw.TRAY_H + 2.0),
                    "t": "기준 벽 (단단)",
                },
                {
                    "p": _tt(-20.0, tw.DATUM - 1.5, tw.TOWER_Z + tw.TRAY_H + 2.0),
                    "t": "기준 벽 (단단)",
                },
                {"p": _tt(tw.BEAM_IN - 3.0, -17.0, tw.TOWER_Z + 6.0), "t": "누름판 셋"},
                {"p": _tt(8.0, tw.BEAM_IN - 3.0, tw.TOWER_Z + 6.0), "t": "누름판 셋"},
            ],
            cam=_cam((LAY[0] + 170.0, LAY[1] - 200.0, 200.0), (LAY[0], LAY[1], 30.0)),
        ),
        scene(
            "plate",
            "돌림판",
            "도는 판과 서보 혼",
            "상판을 뗀 모습이에요. 판 가운데의 통은 판과 한 덩어리로 뽑고, 얇게 휘는 팔 셋이 판에 이어요. 통은 서보 혼에 "
            "M2 × 6 넷으로 조여요. 끼우는 틈이 없어 도는 쪽으로 노는 것이 없고(톱니를 뺀 까닭과 같아요), 판 높이는 굴림대가 "
            "정하고 높이 오차는 팔이 휘어 받아요. 귀 셋과 걸림턱이 판이 들리는 것을 막아요. 판의 작은 구멍은 나중에 움직이는 "
            "집게 상판(XL330)을 끼울 때 선이 지나갈 자리예요.",
            turntable_keys(drop=("젠가 상판",)),
            tags=[
                {"p": _tt(0.0, 0.0, tw.PLATE_TOP + 3.0), "t": "통 (혼에 M2 × 6 넷)"},
                {"p": _tt(-19.5, 0.0, tw.PLATE_TOP + 1.0), "t": "휘는 팔 셋"},
                {
                    "p": _tt(-tw.WIRE_HOLE[0], 0.0, tw.PLATE_TOP + 1.0),
                    "t": "선 구멍 (나중 집게 상판)",
                },
            ],
            cam=_cam((LAY[0] + 120.0, LAY[1] - 150.0, 190.0), (LAY[0], LAY[1], 30.0)),
        ),
        scene(
            "turntable-inside",
            "돌림판",
            "판을 뗀 속",
            f"도는 판과 상판을 뗀 모습이에요. 서보(XL330-M288)가 가운데에 뒷면을 밑으로 앉고, 나사 하나로 먼 끝 벽에 밀고 "
            f"누름쇠로 눌러 잡아요. 판은 625ZZ 굴림대 {len(tw.ROLLER_AZ)}개(반지름 {tw.ROLLER_R:.0f} mm) 위에서 돌아요. "
            "넷이면 받치는 폭이 1층보다 좁아 여섯으로 했어요. 굴림대가 탑 무게와 미는 힘을 받고, 서보는 돌리기만 해요. 굴림대 "
            "축은 M3 × 12를 바깥에서 넣어 안쪽 고리 벽에 조여요. 서보 선은 바닥의 홈을 지나 보드 상자로 가요.",
            turntable_keys(drop=("도는 판", "젠가 상판")),
            tags=[
                {"p": _tt(0.0, 0.0, tw.HORN_TOP + 4.0), "t": "XL330 (혼이 위)"},
                {
                    "p": _tt(tw.ROLLER_R * 0.5, -tw.ROLLER_R * 0.866, tw.TRACK_Z + 3.0),
                    "t": f"굴림대 ({len(tw.ROLLER_AZ)}개, 반지름 {tw.ROLLER_R:.0f})",
                },
                {"p": _tt(*tw.groove_exit()[:2], 6.0), "t": "선 홈 → 보드 상자"},
            ],
            cam=_cam((LAY[0] + 140.0, LAY[1] - 190.0, 200.0), (LAY[0], LAY[1], 18.0)),
        ),
        scene(
            "board",
            "돌림판",
            "보드 상자 속 OpenRB-150",
            "OpenRB-150은 위가 트인 작은 상자 안 기둥 넷에 M2 × 6으로 달아요. 보드 밑의 핀과 소켓(사용자가 잰 10, 11 mm)에 "
            "여유를 두고 띄웠어요. 상자는 바닥판으로 받침에 붙어 받침과 한 번에 뽑아요 (사용자 생각, 12-15): 따로 두면 "
            "상자가 밀리거나 USB 선이 당겨질 때 짧은 서보 선이 받침 속 커넥터를 당겨요. 서보 선은 받침의 선 홈에서 바닥판의 "
            "홈을 따라 상자 벽 앞까지 가고, 벽을 따라 올라 트인 곳으로 단자에 꽂아요. 다이나믹셀 단자가 돌림판 쪽을 보고, "
            f"USB-C는 옆 끝으로 꽂아 hori3(파이)에 이어요. 18 cm 선 가운데 {tw.cable_length():.0f} mm를 써요. 서보 전원은 "
            "USB에서 받아요.",
            turntable_keys(),
            tags=[
                {"p": _tt(tw.BOX_AT[0], tw.BOX_AT[1], tw.BOARD_Z + 12.0), "t": "OpenRB-150"},
                {
                    "p": _tt(tw.BOX_AT[0], tw.BOX_AT[1] + tw.BOX[0] / 2, tw.BOARD_Z + 3.0),
                    "t": "USB-C 쪽",
                },
                {"p": _tt(*tw.groove_exit()[:2], 8.0), "t": "서보 선 (18 cm)"},
                {
                    "p": _tt(
                        tw._box_wall_x() + 4.0, tw.BOX_AT[1] - tw.BOX[0] / 2 + 6.0, tw.FLOOR_T + 1.0
                    ),
                    "t": "바닥판 (받침과 상자를 한 부품으로)",
                },
            ],
            cam=_cam(
                (LAY[0] + tw.BOX_AT[0] + 120.0, LAY[1] + tw.BOX_AT[1] + 150.0, 160.0),
                (LAY[0] + tw.BOX_AT[0], LAY[1] + tw.BOX_AT[1], 8.0),
            ),
        ),
        scene(
            "first-prints",
            "뽑기",
            "먼저 뽑을 것 (맞춤 시험편)",
            "큰 부품 전에 먼저 뽑아 맞춰 보는 것들을 뽑는 자세로 늘어놓았어요. 오른쪽 검정 둘은 쟁반 시험 테예요: 누름 힘이 "
            "서로 다른 누름판이 있어서 블록 셋을 놓아 보고 놓기 쉽고 잘 잡는 것을 골라요 (블록 너비와 길이도 이때 재요). "
            "가운데 흰 것은 서보 자리(선을 꽂은 서보가 앉는지), 혼에 무는 통(M2가 물리는지, 눌러서 움직이는지), 굴림대 축, "
            "굴림대 통 셋(지름 4.95 · 5.00 · 5.05 가운데 맞는 것)이에요. 뒤쪽 상자는 받침에 붙는 보드 상자와 같은 꼴이라, "
            "OpenRB-150을 M2 × 6으로 달고 USB-C와 서보 선을 꽂아 봐요. 왼쪽은 도구 머리 하나와 판 44 mm 힘 재는 부분 하나로, "
            "끼워 보고 흔들리지 않는지 봐요 (머리는 이것 하나로 계속 써요).",
            [f"cp-{name}" for name in COUPON_AT],
            tags=[
                {"p": [*COUPON_AT[name], 14.0], "t": label}
                for name, label in (
                    ("ttw_fit_box", "보드 상자 (OpenRB 끼워 보기)"),
                    ("ttw_fit_tray_a", "쟁반 시험 테 가 (검정)"),
                    ("ttw_fit_tray_b", "쟁반 시험 테 나 (검정)"),
                    ("ttw_fit_seat", "서보 자리"),
                    ("ttw_fit_hub", "혼에 무는 통"),
                    ("ttw_fit_axle", "굴림대 축"),
                    ("ttw_fit_sleeve_500", "굴림대 통 셋"),
                    ("jenga_tool_head", "도구 머리"),
                    ("jenga_tool_force_44", "힘 재는 부분 (판 44)"),
                )
            ],
            cam=_cam((420.0, -470.0, 380.0), (130.0, -160.0, 0.0)),
        ),
        scene(
            "front-grab",
            "한 수",
            "돌린 뒤 앞에서 양옆으로 물기",
            f"도구를 거치대에 두는 동안 판이 180° 돌아, 반대쪽으로 나온 끝({PUSH:.0f} mm)이 로봇 쪽으로 와요. 팔은 같은 면 "
            "앞에서 손가락을 양옆(블록 폭 쪽)으로 벌려 다가가 물어요. 블록 밑에 손가락이 없어 탑 위에 곧게 내려놓을 수 있고, "
            "그리퍼 몸통은 판 밖에 있어요. holding이면 3 mm 당겨 보고, 그 뒤에도 holding이면 곧게 뒤로 빼요 (갈래 001의 "
            "판단). 탑을 도는 이동이 없어요.",
            turntable_keys(),
            tower=no_target,
            steps=[
                jp._step(grab_q[0], FRONT_OPEN, out_blk, False, "50 mm 뒤 (손가락 31 mm)"),
                jp._step(grab_q[1], FRONT_OPEN, out_blk, False, "나온 끝을 사이에 둠"),
                jp._step(grab_q[1], jg.BLOCK_W, None, True, "양옆으로 묾"),
                jp._step(grab_q[2], jg.BLOCK_W, None, True, "곧게 뺌"),
            ],
            rel=jp._r(rel),
            cam=_cam(
                (face[0] + 45.0, face[1] - 175.0, face[2] + 215.0),
                (face[0] - 5.0, face[1] - 40.0, face[2] - 5.0),
            ),
        ),
    ]


def page_info() -> dict:
    k = {leaf: jt.stiffness(leaf) for leaf in jt.VARIANTS}
    span = _readable_span()
    return {
        "eyebrow": "HORIBOT · 젠가 · jenga 갈래 007 도구 · 006 돌림판 (2026-12-15 Fable 설계)",
        "title": TITLE,
        "lede": "2026-12-15 Fable이 설계한 휘는 손끝과 돌림판이에요. 휘는 손끝은 머리 하나에 힘 재는 부분(단단함 넷)을 "
        "바꿔 끼우고, 손목 카메라가 양 끝 턱 위의 줄로 휨을 읽어요. 돌림판은 낮고 넓게, 1층은 치수가 조금 달라도 잡는 "
        "누름판 쟁반이에요. 숫자는 셈이고 아직 뽑지 않았어요. 맞춤 시험편부터 뽑아 실물로 맞춰요.",
        "spec": [
            [
                "휘는 손끝",
                f"길이 {jt.length():.0f} mm · 머리 {jt.HEAD[0]:.0f} × {jt.HEAD[1]:.0f} × {jt.HEAD[2]:.0f} (블록 홈) · "
                f"판 {jt.LEAF_T:g} × {jt.LEAF_W:.0f} · 멈춤턱 {jt.STOP:.0f} mm",
            ],
            [
                "단단함 (셈)",
                " · ".join(f"판 {leaf:.0f}: {k[leaf]:.2f} N/mm" for leaf in jt.VARIANTS)
                + " (PLA E 3 GPa 가정)",
            ],
            [
                "읽기",
                f"양 끝 턱 위 줄 여섯 (틀 둘, 덩이 하나씩) · J6 {span[0]:.0f}° ~ +{span[1]:.0f}°와 그 반대편에서 읽힘 "
                "(45° ~ 135°는 가림)",
            ],
            [
                "거치대",
                f"칸 둘 (도구가 하나라 지금은 한 칸) · 선반 {jt.SHELF_Z:.0f} mm · 머리 자리 45° 비탈",
            ],
            [
                "돌림판 길 1",
                f"받침 {2 * tw.BASE_R:.0f} · 판 {2 * tw.PLATE_R:.0f} · 탑 밑면 {tw.TOWER_Z:.1f} mm · "
                f"굴림대 {len(tw.ROLLER_AZ)}개 · 누름판 쟁반 75 ~ {tw.TRAY_MAX:.0f} mm",
            ],
            ["팔 자세", "검토 팔 모형으로 푼 관절 각 (쥔 도구는 부딪힘 검사에 넣지 않음)"],
            [
                "확인 필요",
                "XL330 실물 값 · 누름판과 휘는 판의 실제 힘 · 펜 줄이 실제 사진에서 읽히는지",
            ],
        ],
    }


def page_data() -> dict:
    push_q, push_tools = push_path()
    grab_q = front_grab_path()
    hold_q, hold_tools = holder_path()
    calib_q, calib_tools = calib_path()
    sweep_q, sweep_tools, sweep_labels = j6_sweep(push_q[1])
    paths = {
        "push": (push_q, push_tools),
        "grab": grab_q,
        "hold": (hold_q, hold_tools),
        "calib": (calib_q, calib_tools),
        "sweep": (sweep_q, sweep_tools, sweep_labels),
    }
    t = TOWER
    return {
        "arm": jp.arm_data(),
        "desk": {"x": list(jg.DESK_X), "y": list(jg.DESK_Y), "wall": jg.WALL_X},
        "tower": {"x": t.x, "y": t.y, "yaw": round(t.yaw / DEG, 2), "half": jg.BLOCK_L / 2},
        "pick": {"x": list(jp.PICK_ZONE[0]), "y": list(jp.PICK_ZONE[1])},
        "block": jp.block_mesh(),
        "blocks": {
            f"{k},{i}": jp._r(jp.tower_block(t, k, i))
            for k in range(1, jg.LAYERS + 1)
            for i in (-1, 0, 1)
        },
        "extras": extras(push_tools, hold_tools, calib_tools, sweep_tools),
        "scenes": scenes(paths),
        "page": page_info(),
    }


def render() -> str:
    template = (HERE / "jenga_page.html").read_text(encoding="utf-8")
    data = json.dumps(page_data(), ensure_ascii=False, separators=(",", ":"))
    search = (
        "젠가 로봇이 집어 쓰는 출력 도구(바꿔 끼우는 휘는 손끝, 거치대, 눈금 접시)와 탑을 돌리는 돌림판(누름판 쟁반)의 "
        "3D 설계 페이지. 장면을 골라 팔이 도구로 블록을 미는 모습, D405 눈으로 본 모습, 먼저 뽑을 시험편을 본다."
    )
    page = template.replace(
        "<title>젠가 탑과 자세</title>",
        f'<title>{TITLE}</title>\n<meta name="claude:search" content="{search}">',
        1,
    )
    return page.replace("__DATA__", data)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out = OUT_DIR / "jenga_tools.html"
    out.write_text(render(), encoding="utf-8", newline="\n")
    print(f"썼다: {out} ({out.stat().st_size / 1000:.0f} kB)")


if __name__ == "__main__":
    main()
