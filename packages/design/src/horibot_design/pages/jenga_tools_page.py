"""젠가 도구와 돌림판 길 1 3D 페이지 (jenga 갈래 007·006, 2026-12-15 Fable 검토의 꼴을 처음 그린 것).

틀은 젠가 페이지(jenga_page.html)를 같이 쓴다. 도구 형상은 parts/jenga_tools.py, 돌림판 형상은 parts/turntable_wide.py다.
팔 자세는 젠가 검토(studies/jenga.py)와 같은 팔 모형, 관절 범위, 부딪힘 검사로 푼 관절 각이다 (쥔 도구는 부딪힘 검사에
넣지 않았다). 좌표는 베이스 좌표 mm(x 앞, y 왼쪽, z 위)다.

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
DISPLAY = (235.0, -40.0)  # 부품 보기 자리
TIP_H = gp.H_SHOULDER + jt.length(jt.SOFT)  # 플랜지 면에서 도구 끝까지
HOLD_OPEN = 10.0  # 홈 안에서 벌린 손가락 폭 (블록 홈 잡기와 같음)
FRONT_OPEN = 31.0  # 앞에서 양옆으로 물러 갈 때 (폭 25 + 3 mm씩)
WAIT = np.radians(jp.WAIT_DEG)

# 도구 좌표 → 플랜지 좌표: 도구 x = 도구 x, 도구 y = 그리퍼 z(−y가 D405 쪽) = 플랜지 −y, 도구 z(플랜지 쪽) = 플랜지 −z.
# 머리 윗면(도구 z = 0)이 손가락 어깨(플랜지에서 H_SHOULDER)에 온다
FLANGE_T_TOOL = np.array(
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0, gp.H_SHOULDER],
        [0.0, 0.0, 0.0, 1.0],
    ]
)


def _mesh_t(shape: Compound, T: np.ndarray, tol: float = 0.1) -> dict:
    verts, tris = shape.tessellate(tol, 0.3)
    v = np.array([[p.X, p.Y, p.Z] for p in verts]) @ T[:3, :3].T + T[:3, 3]
    return {"v": [round(float(c), 2) for c in v.ravel()], "i": [k for tri in tris for k in tri]}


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


def _tt(x: float, y: float, z: float) -> list[float]:
    """돌림판 좌표 → 베이스 좌표."""
    return [round(LAY[0] + x, 1), round(LAY[1] + y, 1), round(z, 1)]


def _cam(pos: tuple[float, float, float], target: tuple[float, float, float]) -> dict:
    return {"pos": [round(v, 1) for v in pos], "target": [round(v, 1) for v in target]}


def _holder_T() -> np.ndarray:
    return _yaw(HOLDER_YAW, (HOLDER_AT[0], HOLDER_AT[1], 0.0))


def _holder_point(p: tuple[float, float, float]) -> np.ndarray:
    return (_holder_T() @ np.array([*p, 1.0]))[:3]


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


def camera_facing(h, q: np.ndarray) -> float:  # type: ignore[no-untyped-def]
    """D405가 도구 축에서 어느 쪽에 있나: 플랜지 +y(= 도구의 표식 면 −y 쪽)와의 cos. 1이면 표식을 정면으로 본다.
    D405는 J6 몸통(링크 5)에 달려 그리퍼와 같이 돌지 않는다. 그래서 J6 = 0일 때만 플랜지 +y 쪽이다."""
    F = jp._flange_mm(h, q)
    pos, _ = jg.camera_pose(h, q)
    c = np.asarray(pos) * 1000.0 - F[:3, 3]
    c = c - F[:3, 2] * (c @ F[:3, 2])
    return float(c @ F[:3, 1] / np.linalg.norm(c))


ROLLS = (90.0, 270.0, 0.0, 180.0, 60.0, 120.0, 240.0, 300.0, 30.0, 150.0, 210.0, 330.0)


def _facing_chain(h, d: np.ndarray, x0: np.ndarray, make, what: str) -> list[np.ndarray]:  # type: ignore[no-untyped-def]
    """도구 축 d 둘레로 손가락 방향 x0을 돌려 가며 줄을 풀고, D405가 표식 면을 정면으로 보는(cos > 0.95) 첫 줄을 낸다."""
    first = None
    for roll in ROLLS:
        t = math.radians(roll)
        x_t = x0 * math.cos(t) + np.cross(d, x0) * math.sin(t)
        path = jg.chain(h, make(x_t))
        if path is None:
            continue
        if camera_facing(h, path[min(1, len(path) - 1)]) > 0.95:
            return path
        first = first or path
    return jp._need(first, what)


def push_path() -> tuple[list[np.ndarray], list[np.ndarray]]:
    """휘는 손끝으로 맨 위층 가운데를 로봇 쪽 면에서 미는 길: 끝면 앞 15 mm, 닿음, 30 mm 민 자리.
    수평으로 미는 자세에서 D405는 늘 도구 옆(수평)에 온다. 표식 면을 정면으로 보는 J6 = 0을 고르면 손가락이 위아래로
    벌어진다."""
    h = jg.arm(HOLD_OPEN, 25.0)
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

    qs = _facing_chain(h, a, np.cross(Z, a), make, "휘는 손끝으로 밀기")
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
    h = jg.arm(HOLD_OPEN, 25.0)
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
    """도구를 끝이 밑으로 세워 들고 접시를 건 자세 (D405가 표식 면을 정면으로)."""
    h = jg.arm(HOLD_OPEN, 60.0)
    down = -np.asarray(Z, float)
    room = _scene_room(h)

    def make(x_t: np.ndarray) -> list:
        return [(room, jg.flange_pose(np.array(CALIB_AT), x_t, down, (0.0, gp.H_SHOULDER, 0.0)))]

    qs = _facing_chain(h, down, np.array([0.0, -1.0, 0.0]), make, "눈금 재기 자세")
    return qs, _tool_steps(h, qs)


# ------------------------------------------------------------------------------------------------
# 물체


def extras(
    push_tools: list[np.ndarray], hold_tools: list[np.ndarray], calib_tools: list[np.ndarray]
) -> dict[str, dict]:
    out: dict[str, dict] = {}
    soft, stiff = jt.flex_tip(jt.SOFT), jt.flex_tip(jt.STIFF)
    ink_soft, ink_stiff = jt.ink(jt.SOFT), jt.ink(jt.STIFF)

    def tool(key: str, T: np.ndarray, which: str = "soft") -> None:
        shape, ink = (soft, ink_soft) if which == "soft" else (stiff, ink_stiff)
        out[key] = {**_mesh_t(shape, T, 0.05), "c": "white"}
        out[key + "-ink"] = {**_mesh_t(ink, T, 0.05), "c": "ink"}

    # 부품 보기: 끝이 밑, 표식 면(도구 −y)이 로봇 쪽(−x)을 본다. 도구 x = −y(베이스), 도구 y = +x
    for which, dy in (("soft", 0.0), ("stiff", -70.0)):
        T = _frame(np.array([0.0, -1.0, 0.0]), Z, (DISPLAY[0], DISPLAY[1] + dy, 30.0 + jt.length()))
        tool(f"show-{which}", T, which)
    for k, T in enumerate(push_tools):
        tool(f"push-{k}", T)
    for k, T in enumerate(hold_tools):
        tool(f"hold-{k}", T)
    for k, T in enumerate(calib_tools):
        tool(f"calib-{k}", T)
    # 거치대와 칸 1의 단단한 도구
    HT = _holder_T()
    out["holder"] = {**_mesh_t(jt.holder(), HT, 0.1), "c": "white"}
    hx, hy, hz = jt.tool_on_holder(1)
    resting = HT @ _frame(np.array([0.0, 1.0, 0.0]), Z, (hx, hy, hz))
    tool("holder-stiff", resting, "stiff")
    # 눈금 접시: 걸이 구멍이 도구 끝의 가로 구멍에, 구멍 축이 도구 y
    T = calib_tools[0]
    hole = T @ np.array([0.0, 0.0, jt.layout(jt.SOFT)["tip_end"] + jt.HANG_HOLE[1], 1.0])
    dish_T = _frame(T[:3, 1], Z, hole[:3])
    out["dish"] = {**_mesh_t(jt.dish(), dish_T, 0.1), "c": "white"}
    floor = -jt.HANGER[2]
    for n in range(2):  # 블록 둘을 눕혀 얹음 (길이가 접시 x)
        bT = dish_T @ _frame(np.array([1.0, 0.0, 0.0]), Z, (0.0, 0.0, floor + n * jg.BLOCK_T))
        out[f"dish-block-{n}"] = {**_mesh_t(_block(), bT, 0.1), "c": "blockW"}
    # 돌림판
    TT = _yaw(0.0, (LAY[0], LAY[1], 0.0))
    for name, shape, color in tw.placed():
        out[f"tw-{name}"] = {**_mesh_t(shape, TT, 0.1), "c": color}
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


def scenes(paths: dict) -> list[dict]:
    tw_all = [f"tw-{name}" for name, _, _ in tw.placed()]
    tw_body = [k for k in tw_all]
    tw_inside = [k for k in tw_all if k not in ("tw-도는 판", "tw-젠가 상판")]
    tower = jp._layers(jg.LAYERS)
    no_target = jp._layers(jg.LAYERS, skip=TARGET)
    wait = [jp._step(WAIT, 16.0, None, False, "팔은 대기 자세")]
    show = ["show-soft", "show-soft-ink", "show-stiff", "show-stiff-ink"]
    p = jt.layout(jt.SOFT)
    dx, dy = DISPLAY
    top = 30.0 + jt.length()

    def at_show(x: float, z: float, dyy: float = 0.0) -> list[float]:
        # 부품 보기 도구의 표식 면 위 점: 도구 좌표 (x, −4, z) → 베이스 (도구 x = −y, 도구 y = +x)
        return [round(dx - 4.5, 1), round(dy + dyy - x, 1), round(top + z, 1)]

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
            "view": "near",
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
    hf = jg.arm(FRONT_OPEN, 0.0)
    rel = np.linalg.inv(jp._flange_mm(hf, grab_q[1])) @ out_blk

    return [
        scene(
            "tool",
            "휘는 손끝",
            "휘는 손끝 (무른 것)",
            "그리퍼가 집어 쓰는 출력 도구예요. 위는 블록을 짧게 자른 머리(40 × 25 × 18)이고 윗면에 블록과 똑같은 홈이 "
            "있어서, 블록을 쌓을 때처럼 오므린 손가락 끝을 홈에 넣고 벌려 쥐어요. 그 밑의 휘는 곳은 고정 틀(머리 밑 판과 "
            "왼쪽 기둥)과 움직이는 덩이(오른쪽 기둥과 발)를 얇은 판 두 장(두께 0.8, 폭 6, 길이 40)이 이어요. 끝으로 블록을 "
            "밀면 덩이가 머리 쪽으로 곧게 밀리고, 3 mm 가면 덩이 위 끝이 틀 판에 닿아요 (멈춤턱). 덩이와 틀의 검은 표식 "
            f"셋을 손목 카메라가 보고 휜 양을 읽어요: 휨 × 단단함(셈 {jt.stiffness(jt.SOFT):.2f} N/mm) = 미는 힘. "
            f"끝 단면은 8 × 12 mm이고, 밀 때는 8 mm 쪽이 세로라 블록 사이 18 mm 칸에 위아래 5 mm씩 남아요. 길이는 "
            f"{jt.length():.0f} mm예요.",
            ["show-soft", "show-soft-ink"],
            tags=[
                {"p": at_show(0.0, 2.0), "t": "블록과 같은 홈 (손가락으로 벌려 쥠)"},
                {"p": at_show(0.0, p["plate_bot"] + 1.0), "t": "멈춤턱 (3 mm)"},
                {"p": at_show(-14.0, p["leaf1"]), "t": "얇은 판 두 장"},
                {"p": at_show(p["x_in"] + 3.0, (p["leaf1"] + p["leaf2"]) / 2), "t": "덩이의 표식"},
                {
                    "p": at_show(-(p["x_in"] + 3.0), (p["leaf1"] + p["leaf2"]) / 2 + 10.0),
                    "t": "틀의 표식 둘 (20 mm)",
                },
                {"p": at_show(0.0, p["tip_end"] + 4.0), "t": "가는 끝 8 × 12 (걸이 구멍)"},
            ],
            cam=_cam((dx - 175.0, dy - 95.0, top + 10.0), (dx, dy - 4.0, top - 55.0)),
        ),
        scene(
            "two",
            "휘는 손끝",
            "단단함 둘",
            f"판 길이만 달라요. 무른 것(판 40 mm, 셈 {jt.stiffness(jt.SOFT):.2f} N/mm, 멈춤턱까지 "
            f"{jt.stiffness(jt.SOFT) * jt.STOP:.1f} N)은 위쪽 층의 작은 힘을 가르고, 단단한 것(판 32 mm, "
            f"{jt.stiffness(jt.STIFF):.2f} N/mm, {jt.stiffness(jt.STIFF) * jt.STOP:.1f} N)은 아래쪽 층에 써요. 판 두께가 "
            "0.05 mm만 달라도 단단함이 20 % 달라지니 뽑은 것마다 블록을 추로 눈금을 매겨요. PLA 흰색 한 덩어리로, 판이 벽 "
            "줄로 그려지게 눕혀 뽑아요.",
            show,
            tags=[
                {"p": at_show(0.0, 8.0), "t": f"무른 것 ({jt.stiffness(jt.SOFT):.2f} N/mm)"},
                {
                    "p": at_show(0.0, 8.0, -70.0),
                    "t": f"단단한 것 ({jt.stiffness(jt.STIFF):.2f} N/mm)",
                },
            ],
            cam=_cam((dx - 230.0, dy - 120.0, top + 20.0), (dx, dy - 35.0, top - 55.0)),
        ),
        scene(
            "holder",
            "도구 집기",
            "거치대에서 집기",
            "도구는 머리를 위로 해서 거치대 칸에 걸쳐 둬요. 칸 폭 12 mm로 휘는 곳과 끝이 지나가고, 머리(폭 25)가 양옆에 "
            "얹혀요. 머리 자리 둘레의 45° 비탈이 ±3 mm 틀려도 머리를 제자리로 미끄러뜨려요. 팔은 위에서 내려와 손가락 끝을 "
            "홈에 넣고 벌려 쥐고, 들어 올려 앞(칸이 열린 쪽)으로 빼요. 블록을 집을 때와 같은 움직임이에요. 오른쪽 칸에는 "
            "단단한 것이 있어요.",
            ["holder", "holder-stiff", "holder-stiff-ink"],
            steps=[
                {
                    **jp._step(hold_q[0], HOLD_OPEN, None, False, "45 mm 위"),
                    "x": ["hold-0", "hold-0-ink"],
                },
                {
                    **jp._step(hold_q[1], HOLD_OPEN, None, False, "손가락이 홈에 들어가 벌림"),
                    "x": ["hold-1", "hold-1-ink"],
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
            "뽑은 도구마다 한 번, 블록을 추로 써서 휨과 힘의 줄을 얻어요. 도구를 끝이 밑으로 세워 들고, 끝의 가로 구멍에 "
            "M3 볼트로 접시를 걸어요. 사람이 블록을 0, 1, 2, 3, 5개 얹으면(하나 11.93 g = 0.117 N) 손목 카메라가 표식으로 "
            "휨을 읽어요. 세 번 되풀이해 되풀이 차와 영점 돌아옴도 봐요.",
            ["dish", "dish-block-0", "dish-block-1"],
            steps=[
                {
                    **jp._step(calib_q[0], HOLD_OPEN, None, False, "블록 둘 (0.23 N)"),
                    "x": ["calib-0", "calib-0-ink"],
                }
            ],
            cam=_cam(
                (CALIB_AT[0] + 260.0, CALIB_AT[1] - 250.0, CALIB_AT[2] - 10.0),
                (CALIB_AT[0], CALIB_AT[1], CALIB_AT[2] - 95.0),
            ),
        ),
        scene(
            "turntable",
            "돌림판",
            "돌림판 길 1",
            f"12-14에 고른 A(서보는 판 가운데 밑에 혼으로 바로, 톱니 없음)를 넓고 낮게 다듬은 모습이에요. 받침 바닥 지름 "
            f"{2 * tw.BASE_R:.0f}, 판 지름 {2 * tw.PLATE_R:.0f}, 탑 밑면은 책상에서 {tw.TOWER_Z:.0f} mm예요 (가로 : 높이 "
            f"약 3 : 1). 판이 탑보다 커서 탑 모서리가 판 밖으로 나오지 않아요. 젠가 상판(검정)의 네모 턱 3 mm가 1층을 "
            "감싸요. 보드 OpenRB-150은 작은 상자에 따로 넣어 원하는 곳에 두고, XL330에 딸려 온 18 cm 선으로 이어요.",
            tw_all,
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
            "turntable-body",
            "돌림판",
            "판과 1층 쟁반",
            f"탑을 뺀 모습이에요. 젠가 상판의 네모 턱(안쪽 {tw.TRAY_IN:.0f} mm, 높이 {tw.TRAY_H:.0f} mm)이 1층 블록 셋을 "
            "감싸 탑 전체가 판 위에서 밀리는 것을 막고, 사람이 쌓을 때 1층을 반듯하게 잡아 줘요. 그 대신 1층 블록은 뺄 수 "
            "없어요 (사용자가 정할 제안). 안쪽 치수는 블록 셋을 붙여 잰 너비로 정해요. 상판은 바꿔 끼워요.",
            tw_body,
            tags=[
                {
                    "p": _tt(0.0, -tw.TRAY_IN / 2 - 1.0, tw.TOWER_Z + tw.TRAY_H + 2.0),
                    "t": "네모 턱 3 mm",
                },
                {"p": _tt(0.0, 0.0, tw.TOWER_Z + 1.0), "t": "젠가 상판 (검정, 바꿔 끼움)"},
                {"p": _tt(tw.PLATE_R * 0.8, 0.0, tw.TRACK_Z + 2.0), "t": "도는 판 (흰색)"},
                {"p": _tt(*tw.BOX_AT, tw.BOX[2] + 3.0), "t": "보드 상자 (따로 놓음, 18 cm 선)"},
            ],
            cam=_cam((LAY[0] + 170.0, LAY[1] - 200.0, 190.0), (LAY[0], LAY[1], 25.0)),
        ),
        scene(
            "turntable-inside",
            "돌림판",
            "판을 뗀 속",
            f"도는 판과 상판을 뗀 모습이에요. 서보(XL330-M288)가 가운데에 서서 혼으로 판을 바로 돌려요 (톱니 없음). 판은 "
            f"625ZZ 굴림대 넷(반지름 {tw.ROLLER_R:.0f} mm) 위에서 돌아요: 12-13 설계(27 mm)보다 바깥이라 탑 모서리 가까이를 "
            "받쳐요. 굴림대가 탑 무게와 미는 힘을 받고, 서보는 돌리기만 해요. 선은 받침 벽의 홈으로 나가 보드 상자로 가요.",
            tw_inside,
            tags=[
                {"p": _tt(0.0, 0.0, tw.HORN_TOP + 4.0), "t": "XL330 (혼이 위)"},
                {
                    "p": _tt(tw.ROLLER_R * 0.7071, -tw.ROLLER_R * 0.7071, tw.TRACK_Z + 3.0),
                    "t": f"굴림대 (반지름 {tw.ROLLER_R:.0f})",
                },
            ],
            cam=_cam((LAY[0] + 140.0, LAY[1] - 190.0, 200.0), (LAY[0], LAY[1], 18.0)),
        ),
        scene(
            "board",
            "돌림판",
            "보드 상자 속 OpenRB-150",
            "OpenRB-150(66 × 25 mm, OMX 모형 치수)은 위가 트인 작은 상자 안 기둥 넷에 M2로 달아요. 상자는 돌림판에 붙이지 "
            "않고 사용자가 놓고 싶은 곳에 둬요 (12-13 사용자 말). XL330에 딸려 온 18 cm 선이 받침 벽의 홈으로 나와 보드의 "
            "다이나믹셀 단자에 꽂히고, USB-C는 상자 옆 창으로 꽂아 hori3(파이)에 이어요. 서보 전원은 USB에서 받아요.",
            tw_all,
            tags=[
                {"p": _tt(tw.BOX_AT[0], tw.BOX_AT[1], tw.BOARD_Z + 12.0), "t": "OpenRB-150"},
                {
                    "p": _tt(tw.BOX_AT[0] - tw.BOX[0] / 2, tw.BOX_AT[1], tw.BOARD_Z + 4.0),
                    "t": "USB-C 창",
                },
                {"p": _tt(-38.0, 52.0, 8.0), "t": "서보 선 (18 cm)"},
            ],
            cam=_cam(
                (LAY[0] + tw.BOX_AT[0] - 70.0, LAY[1] + tw.BOX_AT[1] + 120.0, 150.0),
                (LAY[0] + tw.BOX_AT[0], LAY[1] + tw.BOX_AT[1], 8.0),
            ),
        ),
        scene(
            "push",
            "한 수",
            "휘는 손끝으로 밀기",
            f"목표 시험 1의 맨 위층 가운데예요. 팔은 탑의 한 면(로봇 쪽) 앞에서만 일해요. 끝면 자리를 셈하지 않고, 휨이 보일 "
            f"때까지 다가가 닿아요. 0.5 mm씩 2 mm까지 밀며 힘(휨)과 이웃 움직임을 읽고, 괜찮으면 {PUSH:.0f} mm까지 밀어요 "
            "(지금 값 38 mm는 블록 무게 가운데가 받치는 끝 밖이라 줄여요). 손목 카메라(D405)는 이 자세에서 위가 아니라 도구 "
            "옆에 와요: J6 몸통에 달려 있어 그리퍼와 같이 돌지 않기 때문이에요. 그래서 J6를 0°로 두어 카메라가 휜 곳의 표식을 "
            "정면으로 보게 쥐고, 이때 손가락은 위아래로 벌어져요. 그리퍼 몸통과 카메라는 도구 길이만큼 탑에서 떨어져 있어요.",
            tw_all,
            tower=no_target,
            steps=[
                {
                    **jp._step(push_q[0], HOLD_OPEN, block0, False, "끝면 앞 15 mm"),
                    "x": ["push-0", "push-0-ink"],
                },
                {
                    **jp._step(push_q[1], HOLD_OPEN, block0, False, "닿음 (휨이 보임)"),
                    "x": ["push-1", "push-1-ink"],
                },
                {
                    **jp._step(push_q[2], HOLD_OPEN, pushed, False, f"{PUSH:.0f} mm 밀었음"),
                    "x": ["push-2", "push-2-ink"],
                },
            ],
            cam=_cam(
                (face[0] + 260.0, face[1] - 260.0, face[2] + 90.0),
                (face[0] - 10.0, face[1] - 40.0, face[2] - 10.0),
            ),
        ),
        scene(
            "front-grab",
            "한 수",
            "돌린 뒤 앞에서 양옆으로 물기",
            f"도구를 거치대에 두는 동안 판이 180° 돌아, 반대쪽으로 나온 끝({PUSH:.0f} mm)이 로봇 쪽으로 와요. 팔은 같은 면 "
            "앞에서 손가락을 양옆(블록 폭 쪽)으로 벌려 다가가 물어요. 블록 밑에 손가락이 없어 탑 위에 곧게 내려놓을 수 있고, "
            "그리퍼 몸통은 판 밖에 있어요. holding이면 3 mm 당겨 보고, 그 뒤에도 holding이면 곧게 뒤로 빼요 (갈래 001의 "
            "판단). 탑을 도는 이동이 없어요.",
            tw_all,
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
    return {
        "eyebrow": "HORIBOT · 젠가 · jenga 갈래 007 도구 · 006 돌림판 (처음 그림)",
        "title": TITLE,
        "lede": "2026-12-15 Fable 검토의 꼴을 처음 그린 것이에요. 첫 도구는 휘는 손끝 하나(단단함 둘)이고, 블록을 물고 "
        "놓는 일은 맨 손가락이 해요. 돌림판은 12-14에 고른 A를 넓고 낮게 다듬었어요. 치수는 셈이고 아직 뽑지 않았어요.",
        "spec": [
            [
                "휘는 손끝",
                f"길이 {jt.length():.0f} mm · 머리 40 × 25 × 18 (블록 홈) · 판 0.8 × 6, 길이 40·32 · 멈춤턱 3 mm",
            ],
            [
                "단단함 (셈)",
                f"무른 것 {jt.stiffness(jt.SOFT):.2f} N/mm · 단단한 것 {jt.stiffness(jt.STIFF):.2f} N/mm (PLA E 3 GPa 가정)",
            ],
            ["읽기", "표식 셋 (틀 둘 20 mm, 덩이 하나) · 1 mm 휨이 2 ~ 3 화소 (셈)"],
            ["거치대", f"칸 둘 · 선반 {jt.SHELF_Z:.0f} mm · 45° 비탈로 ±3 mm 맞춤"],
            [
                "돌림판 길 1",
                f"받침 {2 * tw.BASE_R:.0f} · 판 {2 * tw.PLATE_R:.0f} · 탑 밑면 {tw.TOWER_Z:.0f} mm · 굴림대 반지름 {tw.ROLLER_R:.0f} · 1층 쟁반 턱 3",
            ],
            ["팔 자세", "검토 팔 모형으로 푼 관절 각 (쥔 도구는 부딪힘 검사에 넣지 않음)"],
            [
                "확인 필요",
                "블록 미는 힘 · 홈으로 쥔 도구를 눕혀 밀 때의 버팀 · 긴 도구 자세가 팔에 닿는지",
            ],
        ],
    }


def page_data() -> dict:
    push_q, push_tools = push_path()
    grab_q = front_grab_path()
    hold_q, hold_tools = holder_path()
    calib_q, calib_tools = calib_path()
    paths = {
        "push": (push_q, push_tools),
        "grab": grab_q,
        "hold": (hold_q, hold_tools),
        "calib": (calib_q, calib_tools),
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
        "extras": extras(push_tools, hold_tools, calib_tools),
        "scenes": scenes(paths),
        "page": page_info(),
    }


def render() -> str:
    template = (HERE / "jenga_page.html").read_text(encoding="utf-8")
    data = json.dumps(page_data(), ensure_ascii=False, separators=(",", ":"))
    search = (
        "젠가 로봇이 집어 쓰는 출력 도구(휘는 손끝, 거치대, 눈금 접시)와 탑을 돌리는 돌림판을 처음 그린 3D 페이지. "
        "장면을 골라 팔이 도구로 블록을 밀고 앞에서 물어 빼는 모습을 돌려 보고 확대한다. 설계 검토용 CAD 장면이다."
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
