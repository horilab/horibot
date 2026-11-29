"""젠가를 팔 자세로 할 수 있는지 보는 검토 (탑 자리와 방향, 밀기, 나온 끝 잡기, 탑 위에 놓기, 처음 쌓기, 집는 자리).

정해진 조건 (2026-11-29, 사용자): 블록 25 × 75 × 18 mm, 15층 45개, 그리퍼는 지금 평행 그리퍼 그대로, 손가락 하나로
블록 끝을 밀고 반대편으로 나온 끝을 잡아 뺀다. 로봇은 아래 세 층을 빼지 않고, 탑을 받침으로 올리지 않는다.
- 1, 2층: 도구를 눕히면 손목 원통(반지름 23.5 mm)과 그리퍼 몸통(반폭 18.3 mm)이 책상에 걸려 밀 수 없다.
- 3층: 나온 끝을 옆에서 물 때 그리퍼 몸통의 끝(도구 축에서 44.3 mm)이 책상에서 0.7 mm다 (기준 3 mm). 책상 전체를
  훑어도 3층을 빼는 탑 자리가 없었다. 4층도 밀 자세가 없는 한 자리는 빼지 않는다 (결과에 "안 됨"으로 나온다).

팔은 검토 모델(studies/ur_arm.py: 상자와 원기둥, 선의 무게 포함)이고, 탑은 책상에 고정된 상자로 넣는다. 해는
해석적 IK의 모든 해 가운데 관절 범위(로봇 설정의 소프트 한계) 안이고, 부딪히지 않고, 버팀 토크가 정격의 0.8배
안인 것이다. 동작 하나는 자세 몇 개를 잇는 길이고, 이웃한 자세의 관절 각이 크게 뛰지 않는 해의 줄이 있어야 된다.

자세 (도구 좌표: x가 손가락이 벌어지는 쪽, 도구 축이 플랜지에서 손가락 끝 쪽):
- 밀기: 도구 축이 블록의 길이 방향이고 수평이다. 손가락의 폭 13 mm가 세로로 서게 돌리고(손가락이 수평으로
  벌어진다), 다 벌려서 미는 손가락만 블록 자리로 들어간다. 다른 손가락은 탑 옆 밖에 있다.
- 옆에서 잡기: 도구 축이 수평이고 나온 끝과 직각이다. 손가락이 나온 끝의 위아래를 문다. 그대로 블록의 길이
  방향으로 옮겨 뺀다.
- 위에서 잡기: 도구가 아래를 보고 손가락이 나온 끝의 양옆을 문다.
- 탑 위에 놓기: 옆에서 잡은 그대로 탑 위로 옮겨, 잡은 끝이 탑 밖으로 나오게 내려놓는다.
- 처음 쌓기와 집기: 도구가 아래를 보고 블록 윗면의 홈을 손가락을 벌려 잡는다 (0030).

    uv run python -m horibot_design.studies.jenga                 # 고른 탑 자리(TOWER)의 처음 쌓기, 빼기, 탑 위에 놓기
    uv run python -m horibot_design.studies.jenga views           # D405로 블록 끝면과 탑 맨 위를 보는 자세
    uv run python -m horibot_design.studies.jenga pick            # 집는 자리로 쓸 수 있는 칸, 쉬는 자세가 차지하는 자리
    uv run python -m horibot_design.studies.jenga wait            # 사람 차례에 기다리는 자세 (버팀 토크가 작은 자세)
    uv run python -m horibot_design.studies.jenga budget          # 미는 손가락 끝의 높이 오차
    uv run python -m horibot_design.studies.jenga check           # 대표 자세를 설계 형상(placement)에 놓고 본 틈 (2분쯤)
    uv run python -m horibot_design.studies.jenga layers 3 3      # 층을 골라 빼기 (3층이 안 되는 까닭)
    uv run python -m horibot_design.studies.jenga layers 15 20 22 # 탑이 22층으로 자란 뒤의 15 ~ 20층
    uv run python -m horibot_design.studies.jenga gauge           # 다이얼 게이지 받침을 놓는 자리와 재는 자세, 틈
    uv run python -m horibot_design.studies.jenga oldgauge        # 옛 관절 시험대의 게이지 받침으로 재는 자리와 자세, 틈
    uv run python -m horibot_design.studies.jenga search [fine]   # 탑 자리와 방향 후보 훑기 (8분쯤, 결과는 build/jenga/)
    uv run python -m horibot_design.studies.jenga at 200 150 -7.5 # 탑 자리 (x mm, y mm, 돌림 °)를 바꿔 보기 (다른 명령도 같다)
"""

from __future__ import annotations

import functools
import json
import math
import sys
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, replace

import mujoco
import numpy as np
from build123d import Compound, Pos, Rot

from horibot_design import placement as pl
from horibot_design.parts import gauge_stand as gs
from horibot_design.parts import gripper as gp
from horibot_design.parts import joint_test as jt
from horibot_design.parts.shapes import box, cyl_z, far_apart, solid
from horibot_design.robot import Mat, rotation
from horibot_design.statics import frame_poses
from horibot_design.studies import error_budget as eb
from horibot_design.studies import packaging as pk
from horibot_design.studies import ur_arm as ua
from horibot_design.studies import ur_compare as uc
from horibot_design.studies.common import RATED_MARGIN
from horibot_design.studies.packaging import DEG, MM, Z
from horibot_design.values import REPO_ROOT, read_toml

ROBOT_TOML = REPO_ROOT / "data" / "robot.toml"
SEARCH_FILE = REPO_ROOT / "build" / "jenga" / "search.json"
FINE_FILE = REPO_ROOT / "build" / "jenga" / "search_fine.json"

# 블록과 탑 [mm]
BLOCK_L, BLOCK_W, BLOCK_T = 75.0, 25.0, 18.0
LAYERS = 15
SKIP_LAYERS = 3  # 로봇이 빼지 않는 아래 층 수 (2026-11-29 사용자 결정: 위 설명의 까닭으로 3층까지)
BLOCK_G = 45.0  # 블록 무게의 상한 [g]: 속을 다 채운 PLA 42.5 g
# 책상 (0014, 0041): 베이스 좌표 x가 앞(사람 쪽), y가 왼쪽. J1 축은 뒤 가장자리에서 60 mm, 책상은 550 × 340 mm
DESK_X = (-60.0, 280.0)
DESK_Y = (-275.0, 275.0)
WALL_X = -211.0
# 밀기
OPEN_PUSH = 58.0  # 다 벌린 열림 폭 [mm]: 서보로 58.6 mm까지 벌려 봤다 (0030)
PUSH_DEPTH = 38.0  # 손가락이 블록 자리로 들어가는 깊이: 손가락은 몸통 밑면에서 40 mm다
PUSH_FORCE = 5.0  # 밀 때 손가락이 받는 힘의 상한 어림 [N] (보고의 근거)
STANDOFF = 30.0  # 밀기 전에 블록 끝면에서 띄워 서는 거리
# 잡기
GRIP_FROM_FACE = 24.0  # 탑 면에서 무는 가운데까지: 랙 집의 반폭 18.3 mm가 탑 면과 5.7 mm 뜬다
OPEN_SIDE = 30.0  # 옆에서 잡으러 갈 때의 열림 폭 (두께 18 mm에 6 mm씩)
OPEN_TOP = 37.0  # 위에서 잡으러 갈 때의 열림 폭 (폭 25 mm에 6 mm씩)
REACH_PAST = 8.0  # 옆에서 잡을 때 손가락 끝이 블록 가운데 선을 지나가는 길이
PULL = BLOCK_L - PUSH_DEPTH + 10.0  # 빼는 거리: 남은 37 mm에 10 mm 더
# 탑 위에 놓기
OVERHANG = 35.0  # 잡은 끝이 탑 밖으로 나오는 길이: 무는 가운데가 탑 면에서 21 mm
GRIP_FROM_END = 14.0  # 블록 끝에서 무는 가운데까지
LIFT = 20.0  # 놓기 전에 띄워 서는 높이
# 처음 쌓기와 집기
OPEN_GROOVE = 16.0  # 홈을 잡은 열림 폭의 어림 (형상을 정하면 바꾼다)
STACK_LIFT = 12.0  # 놓기 전에 띄워 서는 높이: 든 블록의 밑이 앞 층 위로 12 mm 뜬다 (25 mm면 맨 위 두 층에서 관절 범위에 걸린다)
GROOVE_DEPTH = gp.H_TCP - gp.H_SHOULDER  # 블록 윗면에서 도구 끝점까지 (손가락 어깨가 윗면에 닿는다)
MAX_JUMP = 35 * DEG  # 이웃한 자세 사이에서 관절 하나가 바뀌어도 되는 각
DESK_GAP = 3.0  # 팔과 책상 사이에 남길 틈 [mm]: 컨트롤러의 부딪힘 검사 여유 (로봇 설정의 margin_mm)
J5_LOWER = -145.0  # 로봇 설정의 J5 소프트 한계 [°] (설계 범위 -160°보다 좁다)


@dataclass(frozen=True)
class Tower:
    """탑의 자리 [mm]와 돌림 [rad]. 홀수 층의 블록은 u = (cos, sin) 방향으로 길고, 짝수 층은 그와 직각이다."""

    x: float
    y: float
    yaw: float

    @property
    def center(self) -> np.ndarray:
        return np.array([self.x, self.y, 0.0])

    def axis(self, layer: int) -> np.ndarray:
        """그 층 블록의 길이 방향."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.array([c, s, 0.0]) if layer % 2 else np.array([-s, c, 0.0])

    def across(self, layer: int) -> np.ndarray:
        """그 층에서 블록이 늘어선 방향 (z × 길이 방향)."""
        return np.cross(Z, self.axis(layer))

    def block(self, layer: int, i: int) -> np.ndarray:
        """블록 (층, 자리 -1·0·1)의 가운데 [mm]."""
        return (
            self.center
            + self.across(layer) * BLOCK_W * i
            + np.array([0.0, 0.0, BLOCK_T * (layer - 0.5)])
        )

    def corners(self) -> np.ndarray:
        h = BLOCK_L / 2
        r = rotation(Z, self.yaw)[:2, :2]
        return np.array(
            [self.center[:2] + r @ np.array(p) for p in ((h, h), (h, -h), (-h, h), (-h, -h))]
        )


UP = np.array([0.0, 0.0, 1.0])

# 고른 탑 자리 (search로 훑어 골랐다): 로봇 앞 왼쪽, 면이 책상 변과 나란하다
TOWER = Tower(170.0, 180.0, 0.0)

# ------------------------------------------------------------------------------------------------
# 팔과 장면


@functools.cache
def arm(opening: float, payload_g: float) -> uc.Hori:
    """손가락을 opening [mm]만큼 벌리고 짐 payload_g [g]를 든 팔."""
    tool = replace(ua.gripper(opening), payload=payload_g / 1000)
    return ua.hori(ua.Concept(), tool)


def _block_box(b: pk.Builder, t: Tower, name: str, layer: int, i: int, shift: float = 0.0) -> None:
    """블록 하나. shift는 길이 방향으로 옮긴 거리다."""
    a, w, c = t.axis(layer), t.across(layer), t.block(layer, i)
    rot = np.column_stack([a, w, Z])
    lo = (-BLOCK_L / 2 * MM, -BLOCK_W / 2 * MM, -BLOCK_T / 2 * MM)
    hi = (BLOCK_L / 2 * MM, BLOCK_W / 2 * MM, BLOCK_T / 2 * MM)
    b.box(0, name, lo, hi, material="tool", mass=0.0, group="탑", frame=((c + a * shift) * MM, rot))


def tower_prims(
    t: Tower,
    layers: int = LAYERS,
    slot: tuple[int, int] | None = None,
    stub: tuple[int, int, float] | None = None,
) -> list[pk.Prim]:
    """탑의 형상. slot = (층, 자리)면 그 블록을 뺀 자리를 비운다 (미는 손가락이 들어간다).
    stub = (층, 자리, 옮긴 거리)면 그 블록이 길이 방향으로 그만큼 나와 있다."""
    b = pk.Builder()
    f = (t.center * MM, rotation(Z, t.yaw))
    h = BLOCK_L / 2 * MM

    def slab(name: str, z0: float, z1: float) -> None:
        if z1 > z0:
            b.box(
                0,
                name,
                (-h, -h, z0 * MM),
                (h, h, z1 * MM),
                material="tool",
                mass=0.0,
                group="탑",
                frame=f,
            )

    if slot is None:
        slab("tower", 0.0, BLOCK_T * layers)
    else:
        k = slot[0]
        slab("tower_below", 0.0, BLOCK_T * (k - 1))
        slab("tower_above", BLOCK_T * k, BLOCK_T * layers)
        for i in (-1, 0, 1):
            if i != slot[1]:
                _block_box(b, t, f"tower_block{i:+d}", k, i)
    if stub is not None:
        _block_box(b, t, "tower_stub", stub[0], stub[1], stub[2])
    # 책상 여유: 책상 면 위 1 mm까지의 판. 장면의 닿음 여유 2 mm와 더해 팔이 책상에서 DESK_GAP 안으로 오면 걸린다
    b.box(
        0,
        "desk_guard",
        (-0.5, -0.6, -0.01),
        (0.6, 0.6, (DESK_GAP - pk.CONTACT_MARGIN / MM) * MM),
        material="tool",
        mass=0.0,
        group="책상 여유",
    )
    wall = 0.02
    b.box(
        0,
        "wall",
        (WALL_X * MM - wall, -0.5, 0.0),
        (WALL_X * MM, 0.5, 0.8),
        material="tool",
        mass=0.0,
        group="벽",
    )
    return b.prims


def scene_of(h: uc.Hori, fixed: list[pk.Prim]) -> pk.Scene:
    """팔과 책상에 고정된 것들의 장면. 그리퍼의 무게 덩어리(ur_arm.GRIPPER_LUMPS)는 형상이 아니라서 뺀다: 손가락의
    덩어리가 두 손가락 사이의 빈 곳에 있어, 밀 때 그 사이로 들어오는 탑 면과 겹친다."""
    prims = [p for p in h.prims if not p.name.startswith("gripper_mass")]
    return pk.build_scene(h.robot, prims, fixed=fixed)


def flange_pose(
    point: np.ndarray, x_t: np.ndarray, d: np.ndarray, tool_xhz: Sequence[float]
) -> Mat:
    """도구 좌표의 점 tool_xhz (x, 플랜지 면에서의 높이 H, z) [mm]가 point [mm]에 오고, 손가락이 x_t 쪽으로 벌어지고,
    도구 축이 d인 플랜지 자세 [m]. 플랜지 좌표는 x가 도구 x, y가 도구 -z, z가 도구 축이다 (ur_arm.TOOL_ROT)."""
    rot = np.column_stack([x_t, np.cross(d, x_t), d])
    x, hh, z = tool_xhz
    T = np.eye(4)
    T[:3, :3] = rot
    T[:3, 3] = (np.asarray(point, float) - rot @ np.array([x, -z, hh])) * MM
    return T


def blocked(found: list[pk.Hit], near_tower: Sequence[str] = ()) -> pk.Hit | None:
    """부딪힘으로 볼 쌍. 책상 여유, 벽, 탑과는 장면의 닿음 여유(packaging.CONTACT_MARGIN, 2 mm) 안이면 부딪힘이다.
    near_tower의 묶음(미는 손가락이 달린 "도구")은 탑에 닿기 전까지 괜찮다. 팔의 부품끼리와 베이스는 겹칠 때만이다
    (검토 형상이 상자와 원기둥이라 좁은 틈은 실제 부품으로 따로 본다)."""
    for hit in found:
        pair = {hit.a, hit.b}
        if pair & {"책상 여유", "벽", "탑"}:
            loose = "탑" in pair and bool(pair & set(near_tower))
            if hit.dist < (-pk.PENETRATION if loose else pk.CONTACT_MARGIN - 1e-6):
                return hit
        elif hit.dist < -pk.PENETRATION:
            return hit
    return None


def free(
    h: uc.Hori,
    scene: pk.Scene,
    T: Mat,
    near_tower: Sequence[str] = (),
    max_ratio: float = RATED_MARGIN,
) -> list[np.ndarray]:
    """관절 범위 안이고, 부딪히지 않고, 버팀 토크가 정격의 max_ratio배 안인 해."""
    lower, upper = h.robot.lower.copy(), h.robot.upper
    lower[4] = max(lower[4], J5_LOWER * DEG)
    out = []
    for raw in h.ik.solve(T):
        q = ua.fit_ranges(raw, lower, upper)
        if q is None or blocked(pk.hits(scene, q), near_tower) is not None:
            continue
        if h.torque(q)[1:].max() <= max_ratio:
            out.append(q)
    return out


def chain(
    h: uc.Hori, steps: Sequence[tuple[pk.Scene, Mat]], near_tower: Sequence[str] = ()
) -> list[np.ndarray] | None:
    """자세들을 차례로 잇는 해의 줄. 이웃한 자세 사이에서 관절 각이 MAX_JUMP 넘게 뛰지 않는 것 가운데, 버팀 토크가
    가장 작은 줄을 준다. 없으면 None."""
    layers = [free(h, scene, T, near_tower) for scene, T in steps]
    if any(not sols for sols in layers):
        return None
    best: tuple[float, list[np.ndarray]] | None = None
    for q0 in layers[0]:
        path = [q0]
        for sols in layers[1:]:
            near = min(sols, key=lambda q: float(np.abs(q - path[-1]).max()))
            if np.abs(near - path[-1]).max() > MAX_JUMP:
                break
            path.append(near)
        else:
            load = max(float(h.torque(q)[1:].max()) for q in path)
            if best is None or load < best[0]:
                best = (load, path)
    return None if best is None else best[1]


# ------------------------------------------------------------------------------------------------
# 동작마다의 플랜지 자세


def push_poses(t: Tower, layer: int, i: int, sign: int, side: int) -> list[Mat]:
    """블록 (층, 자리)를 길이 방향의 sign 쪽으로 미는 길: 끝면 앞 STANDOFF, 닿는 자리, 절반, 다 민 자리.

    side는 그리퍼의 가운데가 미는 손가락의 어느 옆에 있는지다 (+1이면 z × 미는 방향 쪽)."""
    d = sign * t.axis(layer)
    x_t = -side * np.cross(Z, d)  # 미는 손가락(도구 +x 쪽)이 그리퍼 가운데에서 x_t 쪽에 있다
    face = t.block(layer, i) - d * BLOCK_L / 2
    tip = (OPEN_PUSH / 2 + gp.SHANK_U / 2, gp.H_TIP, 0.0)
    return [
        flange_pose(face + d * s, x_t, d, tip) for s in (-STANDOFF, 0.0, PUSH_DEPTH / 2, PUSH_DEPTH)
    ]


def side_grab_poses(
    t: Tower, layer: int, i: int, sign: int, eta: int, out: float = PUSH_DEPTH
) -> list[Mat]:
    """sign 쪽으로 out만큼 나온 끝을 옆에서 무는 길: 물기 전(도구 축으로 50 mm 뒤), 무는 자리, 다 뺀 자리.

    도구 축은 eta × (z × 블록의 길이 방향)이고, 손가락이 위아래로 벌어진다."""
    d = sign * t.axis(layer)
    axis = eta * np.cross(Z, d)
    grip = t.block(layer, i) + d * (BLOCK_L / 2 + out - PUSH_DEPTH + GRIP_FROM_FACE)
    tip = (0.0, gp.H_TIP, 0.0)
    at = grip + axis * REACH_PAST
    return [
        flange_pose(at - axis * 50.0, UP, axis, tip),
        flange_pose(at, UP, axis, tip),
        flange_pose(at + d * PULL, UP, axis, tip),
    ]


def top_grab_poses(t: Tower, layer: int, i: int, sign: int) -> list[Mat]:
    """sign 쪽으로 나온 끝을 위에서 무는 길: 30 mm 위, 무는 자리, 다 뺀 자리. 손가락 끝은 블록 밑면보다 3 mm 위다."""
    d = sign * t.axis(layer)
    x_t = np.cross(Z, d)
    grip = t.block(layer, i) + d * (BLOCK_L / 2 + GRIP_FROM_FACE)
    tip_at = grip + np.array([0.0, 0.0, -BLOCK_T / 2 + 3.0])
    tip = (0.0, gp.H_TIP, 0.0)
    down = -np.asarray(Z, float)
    return [
        flange_pose(tip_at + np.array([0.0, 0.0, 30.0]), x_t, down, tip),
        flange_pose(tip_at, x_t, down, tip),
        flange_pose(tip_at + d * PULL, x_t, down, tip),
    ]


def top_place_poses(t: Tower, layers: int, i: int, sign: int, eta: int) -> list[Mat]:
    """옆에서 잡은 블록을 layers층인 탑 위(layers + 1번째 층의 자리 i)에 놓는 길: LIFT만큼 위, 놓는 자리.

    잡은 끝이 sign 쪽 탑 면 밖으로 OVERHANG만큼 나온다."""
    layer = layers + 1
    d = sign * t.axis(layer)
    axis = eta * np.cross(Z, d)
    grip = t.block(layer, i) + d * (BLOCK_L / 2 + OVERHANG - GRIP_FROM_END)
    at = grip + axis * REACH_PAST
    tip = (0.0, gp.H_TIP, 0.0)
    up = np.array([0.0, 0.0, LIFT])
    return [flange_pose(at + up, UP, axis, tip), flange_pose(at, UP, axis, tip)]


def stack_poses(t: Tower, layer: int, i: int) -> list[Mat]:
    """처음 쌓기: 블록 (층, 자리)를 홈으로 잡고 놓는 길 (STACK_LIFT 위, 놓는 자리). 손가락은 블록의 길이 방향으로 벌어진다."""
    a = t.axis(layer)
    top = t.block(layer, i) + np.array([0.0, 0.0, BLOCK_T / 2])
    tcp = (0.0, gp.H_TCP, 0.0)
    down = -np.asarray(Z, float)
    at = top - np.array([0.0, 0.0, GROOVE_DEPTH])
    return [
        flange_pose(at + np.array([0.0, 0.0, STACK_LIFT]), a, down, tcp),
        flange_pose(at, a, down, tcp),
    ]


def pick_pose(x: float, y: float, yaw: float, lift: float = 0.0) -> Mat:
    """집는 자리: 책상에 놓인 블록(윗면 18 mm)의 홈을 잡는 자세. yaw는 블록의 길이 방향 [rad]."""
    a = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    at = np.array([x, y, BLOCK_T - GROOVE_DEPTH + lift])
    return flange_pose(at, a, -np.asarray(Z, float), (0.0, gp.H_TCP, 0.0))


# ------------------------------------------------------------------------------------------------
# 동작이 되는지


@dataclass
class Scenes:
    """탑 자리 하나의 장면들 (필요할 때 만든다)."""

    t: Tower
    layers: int = LAYERS

    def __post_init__(self) -> None:
        self._cache: dict[tuple, pk.Scene] = {}

    def get(self, h: uc.Hori, key: tuple, make: Callable[[], list[pk.Prim]]) -> pk.Scene:
        full = (id(h), *key)
        if full not in self._cache:
            self._cache[full] = scene_of(h, make())
        return self._cache[full]


def push_ok(sc: Scenes, layer: int, i: int, sign: int) -> list[np.ndarray] | None:
    """밀기: 그리퍼 가운데를 어느 옆에 두든 되는 줄 하나."""
    h = arm(OPEN_PUSH, 0.0)
    scene = sc.get(h, ("slot", layer, i), lambda: tower_prims(sc.t, sc.layers, slot=(layer, i)))
    for side in (1, -1):
        path = chain(h, [(scene, T) for T in push_poses(sc.t, layer, i, sign, side)], ("도구",))
        if path is not None:
            return path
    return None


def side_grab_ok(sc: Scenes, layer: int, i: int, sign: int) -> list[np.ndarray] | None:
    h = arm(OPEN_SIDE, BLOCK_G)
    near = sc.get(
        h,
        ("stub", layer, i, sign),
        lambda: tower_prims(sc.t, sc.layers, stub=(layer, i, sign * PUSH_DEPTH)),
    )
    gone = sc.get(h, ("slot", layer, i), lambda: tower_prims(sc.t, sc.layers, slot=(layer, i)))
    for eta in (1, -1):
        a, b, c = side_grab_poses(sc.t, layer, i, sign, eta)
        path = chain(h, [(near, a), (near, b), (gone, c)])
        if path is not None:
            return path
    return None


def top_grab_ok(sc: Scenes, layer: int, i: int, sign: int) -> list[np.ndarray] | None:
    h = arm(OPEN_TOP, BLOCK_G)
    near = sc.get(
        h,
        ("stub", layer, i, sign),
        lambda: tower_prims(sc.t, sc.layers, stub=(layer, i, sign * PUSH_DEPTH)),
    )
    gone = sc.get(h, ("slot", layer, i), lambda: tower_prims(sc.t, sc.layers, slot=(layer, i)))
    a, b, c = top_grab_poses(sc.t, layer, i, sign)
    return chain(h, [(near, a), (near, b), (gone, c)])


def top_place_ok(sc: Scenes, layers: int) -> tuple[int, int, int] | None:
    """layers층인 탑 위에 블록 하나를 놓을 수 있는 (자리, 나오는 쪽, 도구 축 쪽) 하나."""
    h = arm(OPEN_SIDE, BLOCK_G)
    scene = sc.get(h, ("full", layers), lambda: tower_prims(sc.t, layers))
    for i in (0, 1, -1):
        for sign in (1, -1):
            for eta in (1, -1):
                if chain(h, [(scene, T) for T in top_place_poses(sc.t, layers, i, sign, eta)]):
                    return i, sign, eta
    return None


def stack_ok(sc: Scenes, layer: int, i: int) -> tuple[str, list[np.ndarray]] | None:
    """처음 쌓기의 줄과 다가가는 법: "위"(STACK_LIFT 위에서 내려놓는다)나 "옆"(가운데 자리 쪽 30 mm 옆, 3 mm 위에서
    옆으로 들어온다). "옆"은 그 층의 가운데 블록보다 먼저 놓아야 한다."""
    h = arm(OPEN_GROOVE, BLOCK_G)
    scene = sc.get(h, ("full", layer - 1), lambda: tower_prims(sc.t, layer - 1))
    above, at = stack_poses(sc.t, layer, i)
    path = chain(h, [(scene, above), (scene, at)])
    if path is not None:
        return "위", path
    if i != 0:
        beside = at.copy()
        beside[:3, 3] += (-i * sc.t.across(layer) * 30.0 + np.array([0.0, 0.0, 3.0])) * MM
        path = chain(h, [(scene, beside), (scene, at)])
        if path is not None:
            return "옆", path
    return None


@dataclass
class Result:
    t: Tower
    stack: int  # 처음 쌓기가 되는 블록 수 (45개 가운데)
    blocks: dict[tuple[int, int], str]  # (층, 자리) → 빼는 방법 ("+옆", "-위" 등) 또는 ""
    top: int  # 탑 위에 놓을 수 있는 가장 높은 탑의 층 수
    beside: list[tuple[int, int]]  # 처음 쌓을 때 옆으로 들어와야 하는 블록 (층, 자리)


def remove_ways(sc: Scenes, layer: int, i: int) -> list[str]:
    """블록 하나를 빼는 방법들: 미는 쪽(+, -)과 나온 끝을 잡는 법(옆, 위). 밀기만 되면 "+밀기만"처럼 적는다."""
    out = []
    for sign in (1, -1):
        name = "+" if sign > 0 else "-"
        if push_ok(sc, layer, i, sign) is None:
            continue
        ways = [
            way
            for way, ok in (("옆", side_grab_ok), ("위", top_grab_ok))
            if ok(sc, layer, i, sign) is not None
        ]
        out.append(name + ("".join(ways) or "밀기만"))
    return out


def removable(ways: str) -> bool:
    return any(not w.endswith("밀기만") for w in ways.split())


def evaluate(t: Tower, layers: Iterable[int] | None = None, top_max: int = 40) -> Result:
    sc = Scenes(t)
    found = {(k, i): stack_ok(sc, k, i) for k in range(1, LAYERS + 1) for i in (-1, 0, 1)}
    stack = sum(v is not None for v in found.values())
    beside = [key for key, v in found.items() if v is not None and v[0] == "옆"]
    blocks = {}
    for k in layers or range(SKIP_LAYERS + 1, LAYERS):
        for i in (-1, 0, 1):
            blocks[(k, i)] = " ".join(remove_ways(sc, k, i))
    top = LAYERS - 1
    while top < top_max and top_place_ok(sc, top + 1) is not None:
        top += 1
    return Result(t, stack, blocks, top, beside)


def named_poses() -> dict[str, np.ndarray]:
    """로봇 설정의 이름 붙은 자세 [rad] (쉬는 자세, 쉬는 자세 위, 홈)."""
    poses = read_toml(ROBOT_TOML)["poses"]
    return {name.removesuffix("_deg"): np.radians(q) for name, q in poses.items()}


def rest_clear(t: Tower, layers: int = 20) -> bool:
    """쉬는 자세와 쉬는 자세 위, 그 사이의 길(0037)에서 팔이 layers층 탑에서 닿음 여유 넘게 떨어져 있는지."""
    h = arm(OPEN_GROOVE, 0.0)
    scene = scene_of(h, tower_prims(t, layers))
    poses = named_poses()
    rest, above = poses["rest"], poses["rest_above"]
    for q in (rest + (above - rest) * u for u in np.linspace(0.0, 1.0, 6)):
        if any("탑" in (hit.a, hit.b) for hit in pk.hits(scene, q)):
            return False
    return True


def on_desk(t: Tower, margin: float = 20.0) -> bool:
    c = t.corners()
    return bool(
        (c[:, 0] >= DESK_X[0] + margin).all()
        and (c[:, 0] <= DESK_X[1] - margin).all()
        and (np.abs(c[:, 1]) <= DESK_Y[1] - margin).all()
    )


def report(r: Result) -> None:
    t = r.t
    print(f"## 탑 가운데 ({t.x:.0f}, {t.y:.0f}) mm, 돌림 {t.yaw / DEG:.0f}°")
    print(
        f"- 처음 쌓기: 45개 가운데 {r.stack}개"
        + (
            f" (옆으로 들어와 놓는 블록: {r.beside}. 그 층에서 가운데 블록보다 먼저 놓는다)"
            if r.beside
            else ""
        )
    )
    done = sum(removable(v) for v in r.blocks.values())
    print(f"- 빼기: {len(r.blocks)}개 가운데 {done}개 (층마다 자리 -1 · 0 · +1, 미는 쪽과 잡는 법)")
    for k in sorted({k for k, _ in r.blocks}):
        print(
            f"  - {k:2d}층: " + " | ".join(f"{r.blocks[(k, i)] or '안 됨':12s}" for i in (-1, 0, 1))
        )
    print(
        f"- 탑 위에 놓기: 탑이 {r.top}층일 때까지 (그 위에 놓으면 {r.top + 1}층, 놓는 높이 {r.top * BLOCK_T:.0f} mm)"
    )


# ------------------------------------------------------------------------------------------------
# D405가 보는 자세

FOV_HALF = (
    42 * DEG - 3 * DEG,
    29 * DEG - 3 * DEG,
)  # 카메라의 가로, 세로 시야의 절반 (84° × 58°, 대당 ±3°)
VIEW_RANGE = (0.08, 0.30)  # 렌즈에서 보는 점까지 [m]: 848×480의 가장 가까운 거리 7 cm에 여유
VIEW_INCIDENCE = 65 * DEG  # 보는 면의 법선과 시선 사이 각의 상한
AXIS_CROSS = 35.0  # 광축이 도구 축과 만나는 곳: 도구 끝점보다 이만큼 앞 (렌즈가 축에서 49.3 mm, 20° 기울임) [mm]


def camera_pose(h: uc.Hori, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """베이스 좌표에서 본 D405의 렌즈 면 가운데 [m]와 좌표 (열: 세로, 가로, 광축)."""
    origin, rot = ua.camera_frame(ua.Concept())
    t5 = frame_poses(h.robot, q)[5]
    return t5[:3, :3] @ origin + t5[:3, 3], t5[:3, :3] @ rot


def sees(
    h: uc.Hori, scene: pk.Scene, q: np.ndarray, point: np.ndarray, normal: np.ndarray
) -> tuple[float, float] | None:
    """자세 q에서 D405가 면 위의 점 point [mm]를 보면 (거리 [m], 면의 법선과 시선 사이 각 [rad])."""
    lens, rot = camera_pose(h, q)
    target = (np.asarray(point, float) + np.asarray(normal, float) * 1.0) * MM
    v = target - lens
    dist = float(np.linalg.norm(v))
    depth = float(v @ rot[:, 2])
    if depth <= 0 or not VIEW_RANGE[0] <= dist <= VIEW_RANGE[1]:
        return None
    wide, tall = math.atan2(v @ rot[:, 1], depth), math.atan2(v @ rot[:, 0], depth)
    if abs(wide) > FOV_HALF[0] or abs(tall) > FOV_HALF[1]:
        return None
    incidence = math.acos(float(np.clip(-(v / dist) @ normal, -1.0, 1.0)))
    if incidence > VIEW_INCIDENCE:
        return None
    m, d = scene.model, scene.data
    d.qpos[:] = q
    mujoco.mj_forward(m, d)
    link5 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "link5")
    geomid = np.zeros(1, dtype=np.int32)
    hit = mujoco.mj_ray(m, d, lens, v, None, 1, link5, geomid)
    if 0 <= hit < 0.999:
        return None
    return dist, incidence


def _directions(normal: np.ndarray) -> list[np.ndarray]:
    """면을 보러 다가가는 도구 축 후보: 면에 곧게, 그리고 25°와 45° 기울여 여덟 방향."""
    e1 = -np.asarray(normal, float)
    helper = np.array([0.0, 0.0, 1.0]) if abs(e1[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    e2 = np.cross(helper, e1)
    e2 /= np.linalg.norm(e2)
    e3 = np.cross(e1, e2)
    out = [e1]
    for alpha in (25 * DEG, 45 * DEG):
        for k in range(8):
            beta = k * 45 * DEG
            side = e2 * math.cos(beta) + e3 * math.sin(beta)
            out.append(e1 * math.cos(alpha) + side * math.sin(alpha))
    return out


def look(
    h: uc.Hori,
    scene: pk.Scene,
    point: np.ndarray,
    normal: np.ndarray,
    near: np.ndarray | None = None,
) -> tuple[np.ndarray, float, float] | None:
    """면 위의 점을 D405로 보는 자세 하나: (관절 각, 거리, 시선 각). 손가락은 다 벌려 둔다.

    도구 축을 면 쪽으로 두고, 광축이 도구 축과 만나는 곳(도구 끝점보다 AXIS_CROSS 앞)을 그 점 가까이에 둔다.
    near를 주면 보는 자세 가운데 J1 ~ J5가 near와 가장 가까운 것을 고르고, 없으면 시선이 면에 가장 곧은 것을 고른다."""
    best: tuple[float, np.ndarray, float, float] | None = None
    for a in _directions(normal):
        helper = np.array([0.0, 0.0, 1.0]) if abs(a[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        u = np.cross(helper, a)
        u /= np.linalg.norm(u)
        w = np.cross(a, u)
        for back in (60.0, 20.0, 110.0):
            tcp = np.asarray(point, float) - a * (AXIS_CROSS + back)
            for k in range(4):
                x_t = u * math.cos(k * 45 * DEG) + w * math.sin(k * 45 * DEG)
                for q in free(h, scene, flange_pose(tcp, x_t, a, (0.0, gp.H_TCP, 0.0))):
                    seen = sees(h, scene, q, point, normal)
                    if seen is None:
                        continue
                    cost = seen[1] if near is None else float(np.abs(q[:5] - near[:5]).max())
                    if best is None or cost < best[0]:
                        best = (cost, q, *seen)
            if near is None and best is not None and best[0] < 30 * DEG:
                return best[1:]
    return None if best is None else best[1:]


def view_targets(t: Tower, layers: int = LAYERS) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """봐야 할 곳: 네 면의 낮은 층, 가운데 층, 높은 층의 블록 끝면 가운데와 탑 맨 위."""
    out: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for k in (SKIP_LAYERS + 1, SKIP_LAYERS + 2, 8, 9, layers - 2, layers - 1):
        for sign in (1, -1):
            a = sign * t.axis(k)
            out[f"{k}층 {'+' if sign > 0 else '-'} 쪽 끝면"] = (t.block(k, 0) + a * BLOCK_L / 2, a)
    top = t.center + np.array([0.0, 0.0, BLOCK_T * layers])
    out[f"탑 맨 위 ({layers}층)"] = (top, np.asarray(Z, float))
    return out


def print_views(t: Tower) -> None:
    h = arm(OPEN_PUSH, 0.0)
    print(f"## D405가 보는 자세: 탑 ({t.x:.0f}, {t.y:.0f}) mm, 돌림 {t.yaw / DEG:.0f}°")
    for layers in (LAYERS, LAYERS + 5):
        scene = scene_of(h, tower_prims(t, layers))
        targets = view_targets(t, layers)
        if layers != LAYERS:
            targets = {k: v for k, v in targets.items() if "맨 위" in k}
        for name, (point, normal) in targets.items():
            found = look(h, scene, point, normal)
            if found is None:
                print(f"- {name}: 보는 자세 없음")
            else:
                q, dist, inc = found
                print(
                    f"- {name}: 거리 {dist * 100:.0f} cm, 시선이 면에서 {inc / DEG:.0f}° 기움, "
                    f"q = [{' '.join(f'{v / DEG:.0f}' for v in q)}]"
                )


# ------------------------------------------------------------------------------------------------
# 집는 자리와 쉬는 자세가 차지하는 자리

PICK_YAWS = tuple(k * 30 * DEG for k in range(6))


def pick_cells(t: Tower, step: float = 20.0) -> dict[tuple[float, float], bool]:
    """책상의 칸마다, 놓인 블록을 어느 방향(30°씩 여섯)이든 홈으로 잡고 25 mm 들 수 있는지."""
    h = arm(OPEN_GROOVE, BLOCK_G)
    scene = scene_of(h, tower_prims(t, LAYERS + 5))
    out = {}
    for x in np.arange(60.0, DESK_X[1] - 30.0 + 1e-6, step):
        for y in np.arange(DESK_Y[0] + 40.0, DESK_Y[1] - 40.0 + 1e-6, step):
            ok = all(
                chain(h, [(scene, pick_pose(x, y, yaw, lift)) for lift in (25.0, 0.0)]) is not None
                for yaw in PICK_YAWS
            )
            out[(float(x), float(y))] = ok
    return out


def rest_footprint() -> tuple[np.ndarray, float]:
    """쉬는 자세에서 손목과 도구가 책상 위에 드리우는 자리 (x, y의 범위 [mm])와 가장 낮은 높이 [mm].
    검토 형상의 가운데 점들로 본 어림이다."""
    h = arm(OPEN_GROOVE, 0.0)
    frames = frame_poses(h.robot, named_poses()["rest"])
    pts = []
    for p in h.prims:
        if p.link >= 4:
            f = frames[min(p.link, 6)]
            pts.append(f[:3, :3] @ p.pos + f[:3, 3])
    arr = np.array(pts) / MM
    return np.array([arr.min(axis=0)[:2], arr.max(axis=0)[:2]]), float(arr[:, 2].min())


def print_pick(t: Tower) -> None:
    cells = pick_cells(t)
    xs, ys = sorted({x for x, _ in cells}), sorted({y for _, y in cells})
    box_xy, low = rest_footprint()
    print(f"## 집는 자리: 블록을 어느 방향이든 홈으로 잡는 칸 (o), 탑 ({t.x:.0f}, {t.y:.0f})")
    print("   y: " + " ".join(f"{y:4.0f}" for y in ys))
    for x in reversed(xs):
        print(f"x {x:4.0f} " + " ".join(f"{'o' if cells[(x, y)] else '.':>4s}" for y in ys))
    print(
        f"- 쉬는 자세의 손목과 도구가 드리우는 자리 (부품 가운데 점): x {box_xy[0][0]:.0f} ~ {box_xy[1][0]:.0f}, "
        f"y {box_xy[0][1]:.0f} ~ {box_xy[1][1]:.0f} mm, 가장 낮은 가운데 점 {low:.0f} mm"
    )


# ------------------------------------------------------------------------------------------------
# 사람 차례에 기다리는 자세


@functools.cache
def _wait_table() -> tuple[tuple[float, tuple[float, ...], tuple[float, ...]], ...]:
    """J2 ~ J5의 자세마다 (가장 큰 버팀 토크 / 정격, (J2 … J5 [°]), 관절마다의 몫), 작은 것부터. 버팀 토크는 J1과
    상관없다. J2, J3, J4를 5°, 10°, 10°씩, J5를 0°와 ±90°로 훑고 J6는 0°다."""
    h = arm(OPEN_GROOVE, 0.0)
    rows = []
    for q2 in range(-40, 41, 5):
        for q3 in range(-150, 151, 10):
            for q4 in range(30, 331, 10):
                for q5 in (0, 90, -90):
                    ratio = h.torque(np.radians([0.0, q2, q3, q4, q5, 0.0]))
                    rows.append(
                        (float(ratio[1:].max()), (q2, q3, q4, q5), tuple(map(float, ratio)))
                    )
    rows.sort(key=lambda r: r[0])
    return tuple(rows[:3000])


def wait_candidates(
    j1_deg: float, t: Tower, keep: int = 5
) -> list[tuple[float, np.ndarray, np.ndarray]]:
    """J1을 j1_deg에 둔 채 버팀 토크가 가장 작은 자세들: (가장 큰 버팀 토크 / 정격, 관절 각, 관절마다의 몫).

    탑(20층), 책상, 벽과 닿음 여유 안으로 가까워지지 않고, 팔의 부품끼리 겹치지 않아야 한다."""
    h = arm(OPEN_GROOVE, 0.0)
    scene = scene_of(h, tower_prims(t, LAYERS + 5))
    out = []
    for worst, (q2, q3, q4, q5), ratio in _wait_table():
        q = np.radians([j1_deg, q2, q3, q4, q5, 0.0])
        if blocked(pk.hits(scene, q)) is None:
            out.append((worst, q, np.array(ratio)))
            if len(out) >= keep:
                break
    return out


def reach_of(h: uc.Hori, q: np.ndarray) -> tuple[float, float]:
    """자세 q에서 팔(링크 2부터)의 부품 가운데 점이 J1 축에서 가장 먼 거리와 가장 높은 높이 [mm]."""
    frames = frame_poses(h.robot, q)
    pts = np.array(
        [
            frames[min(p.link, 6)][:3, :3] @ p.pos + frames[min(p.link, 6)][:3, 3]
            for p in h.prims
            if p.link >= 2
        ]
    )
    return float(np.hypot(pts[:, 0], pts[:, 1]).max() / MM), float(pts[:, 2].max() / MM)


def print_wait(t: Tower) -> None:
    h = arm(OPEN_GROOVE, 0.0)
    poses = named_poses()
    print(f"## 사람 차례에 기다리는 자세: 탑 ({t.x:.0f}, {t.y:.0f}), 버팀 토크 / 정격 (J2 ~ J6)")
    for name in ("home", "rest_above"):
        ratio = h.torque(poses[name])
        print(f"- 견줌 {name}: " + " ".join(f"{v:.2f}" for v in ratio[1:]))
    for j1 in (-55.0, -90.0, -120.0):
        for worst, q, ratio in wait_candidates(j1, t, keep=2):
            far, high = reach_of(h, q)
            print(
                f"- J1 {j1:.0f}°: q = [{' '.join(f'{v / DEG:.0f}' for v in q)}], 가장 큰 몫 {worst:.3f} "
                f"({' '.join(f'{v:.3f}' for v in ratio[1:])}), 축에서 가장 먼 가운데 점 {far:.0f} mm, "
                f"높이 {high:.0f} mm"
            )


# ------------------------------------------------------------------------------------------------
# 미는 손가락 끝의 위치 오차 (studies/error_budget.py의 몫들을 미는 자세에 쓴다)

SLOT_ROOM = (BLOCK_T - 2 * gp.FINGER_HW) / 2  # 손가락 몸통의 위아래로 남는 틈 2.5 mm
FINGER_PLAY = 0.3  # 손가락 받침이 통로에서 노는 양 [mm] (0030의 어림, 손가락의 폭 방향)
# 카메라로 본 블록 끝면의 높이 오차 [mm] (가정: 손목 카메라 캘리브레이션을 한 뒤의 값으로, 재서 바꾼다).
# 화소: 640×480에서 초점 거리 약 355화소라 15 cm 거리에서 한 화소가 0.42 mm다. 모서리를 한 화소 안으로 찾는다고 본다.
# 손-눈: 카메라 방향이 0.3° 틀리면 15 cm 앞에서 0.8 mm다. 자리는 0.5 mm로 본다.
CAMERA_ERRORS = {"화소 (15 cm에서 한 화소)": 0.42, "손-눈 방향 0.3°": 0.8, "손-눈 자리": 0.5}


def _pose_of(h: uc.Hori, q: np.ndarray, point: np.ndarray, last_joint: int = 6) -> eb.Pose:
    """점 point [m]가 관절 last_joint가 움직이는 링크에 붙었다고 볼 때의 오차 예산용 자세."""
    frames = frame_poses(h.robot, q)
    jv = np.zeros((3, 6))
    for i in range(last_joint):
        f = frames[i + 1]
        jv[:, i] = np.cross(f[:3, :3] @ np.asarray(h.robot.joints[i].axis), point - f[:3, 3])
    return eb.Pose(float(np.hypot(point[0], point[1])), q, point, jv, frames)


def _sources(a: eb.Arm, p: eb.Pose) -> dict[str, np.ndarray]:
    """자세마다 정해지는 오차 몫 (3 × n 벡터들) [m]."""
    return {
        "영점 (핀 구멍 자리 ±0.1 mm)": eb.zero_moves(p),
        "링크 길이 (±0.2 mm)": eb.length_moves(p),
        "베어링 기울기 (넓게 0.38°)": eb.tilt_moves(a, p) * eb.TILT_PLAY[1] / 2,
        "관의 휨": eb.bending(a, p).reshape(3, 1),
        "J1 축 기울기": eb.base_tilt(p).reshape(3, 1),
    }


def _rss(v: np.ndarray) -> np.ndarray:
    return np.sqrt((np.atleast_2d(v.T).T ** 2).sum(axis=1))


def push_budget(t: Tower, layer: int, i: int, sign: int) -> dict | None:
    """블록 하나를 밀 때 손가락 끝의 오차 [mm] (x, y, z). 안 보고 그 자리로 갈 때와, 밀기 직전에 D405로 끝면을
    보고 갈 때(보는 자세와 미는 자세에 같이 든 몫은 빠진다)를 낸다."""
    sc = Scenes(t)
    path = push_ok(sc, layer, i, sign)
    if path is None:
        return None
    h = arm(OPEN_PUSH, 0.0)
    a = eb.Arm(h, ua.gripper(OPEN_PUSH), ua.Concept())
    d = sign * t.axis(layer)
    face = t.block(layer, i) - d * BLOCK_L / 2
    q_push = path[1]
    p_push = _pose_of(h, q_push, face * MM)
    blind = {name: _rss(v) / MM for name, v in _sources(a, p_push).items()}
    repeat = eb.repeatability(p_push, 1.0) / MM
    sag = eb.sag(a, p_push) / MM
    out: dict = {
        "q": q_push,
        "blind": blind,
        "repeat": repeat,
        "sag": sag,
        "j6_lash": ua.BACKLASH[5] / 2 * (OPEN_PUSH / 2 + gp.SHANK_U / 2),
        "hold": h.torque(q_push),
        "push_torque": push_torque(h, q_push, face * MM, -d * PUSH_FORCE),
    }
    scene = scene_of(h, tower_prims(t, LAYERS))
    seen = look(h, scene, face, -d, near=q_push)
    if seen is not None:
        q_look = seen[0]
        p_look = _pose_of(h, q_look, face * MM, last_joint=5)
        push_s, look_s = _sources(a, p_push), _sources(a, p_look)
        out["q_look"] = q_look
        out["relative"] = {name: _rss(push_s[name] - look_s[name]) / MM for name in push_s}
        out["repeat_look"] = eb.repeatability(p_look, 1.0) / MM
        out["look_jump"] = float(np.abs(q_look[:5] - q_push[:5]).max())
        out["look_dist"] = seen[1]
    return out


def push_torque(h: uc.Hori, q: np.ndarray, point: np.ndarray, force: np.ndarray) -> np.ndarray:
    """손가락 끝(point [m])에 force [N]가 걸릴 때 관절마다 더 드는 토크 / 정격."""
    frames = frame_poses(h.robot, q)
    tau = np.zeros(6)
    for k in range(6):
        f = frames[k + 1]
        axis = f[:3, :3] @ np.asarray(h.robot.joints[k].axis)
        tau[k] = axis @ np.cross(point - f[:3, 3], force)
    return np.abs(tau) / h.rated


def print_budget(t: Tower, blocks: Sequence[tuple[int, int, int]] | None = None) -> None:
    print(
        f"## 미는 손가락 끝의 높이 오차 [mm]: 탑 ({t.x:.0f}, {t.y:.0f}), 위아래로 남는 틈 {SLOT_ROOM:.1f} mm"
    )
    cam = math.sqrt(sum(v * v for v in CAMERA_ERRORS.values()))
    for layer, i, sign in blocks or [(k, 0, s) for k in (4, 5, 9, 10, 13, 14) for s in (1, -1)]:
        b = push_budget(t, layer, i, sign)
        name = f"{layer}층 자리 {i:+d}, {'+' if sign > 0 else '-'} 쪽으로"
        if b is None:
            print(f"- {name}: 미는 자세 없음")
            continue
        z = {k: float(v[2]) for k, v in b["blind"].items()}
        fixed = math.sqrt(b["repeat"][2] ** 2 + b["j6_lash"] ** 2 + FINGER_PLAY**2)
        blind = math.sqrt(sum(v * v for v in z.values()) + fixed**2)
        line = (
            f"- {name}: 안 보고 {blind:.2f} ("
            + ", ".join(f"{k.split(' (')[0]} {v:.2f}" for k, v in z.items())
            + f", 반복 ±1칸 {b['repeat'][2]:.2f}, J6 백래시 {b['j6_lash']:.2f}, 손가락 받침 {FINGER_PLAY:.2f})"
            + f" | 보정 전 서보 처짐 {b['sag'][2]:.1f}"
        )
        if "relative" in b:
            rel = {k: float(v[2]) for k, v in b["relative"].items()}
            both = math.sqrt(fixed**2 + b["repeat_look"][2] ** 2)
            total = math.sqrt(sum(v * v for v in rel.values()) + both**2 + cam**2)
            line += (
                f" | 보고 {total:.2f} (팔 {math.sqrt(sum(v * v for v in rel.values())):.2f}, "
                f"반복·백래시·받침 {both:.2f}, 카메라 {cam:.2f}; 보는 자세는 미는 자세에서 관절이 가장 많이 "
                f"{b['look_jump'] / DEG:.0f}° 다르고 끝면까지 {b['look_dist'] * 100:.0f} cm)"
            )
        else:
            line += " | 끝면을 보는 자세 없음"
        print(line)
        print(
            f"    버팀 토크 / 정격 {' '.join(f'{v:.2f}' for v in b['hold'][1:])}, "
            f"{PUSH_FORCE:.0f} N으로 밀 때 더 드는 몫 {' '.join(f'{v:.2f}' for v in b['push_torque'])} (J1 ~ J6)"
        )


# ------------------------------------------------------------------------------------------------
# 실제 부품으로 다시 보기 (검토 형상으로 찾은 자세를 placement의 설계 형상에 놓는다)


def _tower_solids(
    t: Tower,
    layers: int,
    slot: tuple[int, int] | None = None,
    stub: tuple[int, int, float] | None = None,
) -> list[Compound]:
    """tower_prims와 같은 탑을 설계 형상(mm)으로."""
    turn = Pos(t.x, t.y, 0.0) * Rot(0, 0, t.yaw / DEG)
    h = BLOCK_L / 2

    def one(layer: int, i: int, shift: float = 0.0) -> Compound:
        if layer % 2:
            return box(-h + shift, h + shift, BLOCK_W * (i - 0.5), BLOCK_W * (i + 0.5), 0, BLOCK_T)
        return box(-BLOCK_W * (i + 0.5), -BLOCK_W * (i - 0.5), -h + shift, h + shift, 0, BLOCK_T)

    out: list[Compound] = []
    if slot is None:
        out.append(box(-h, h, -h, h, 0.0, BLOCK_T * layers))
    else:
        k = slot[0]
        if k > 1:
            out.append(box(-h, h, -h, h, 0.0, BLOCK_T * (k - 1)))
        if k < layers:
            out.append(box(-h, h, -h, h, BLOCK_T * k, BLOCK_T * layers))
        out += [Pos(0, 0, BLOCK_T * (k - 1)) * one(k, i) for i in (-1, 0, 1) if i != slot[1]]
    if stub is not None:
        out.append(Pos(0, 0, BLOCK_T * (stub[0] - 1)) * one(stub[0], stub[1], stub[2]))
    return [solid(turn * s) for s in out]


@functools.cache
def _real_parts(opening: float) -> tuple[pl.ArmPart, ...]:
    """설계 형상의 팔. 그리퍼만 손가락을 opening만큼 벌린 것으로 바꾼다."""
    keep = [p for p in pl.arm_parts() if not p.name.startswith("그리퍼/")]
    return (*keep, *pl._from_joint("그리퍼", 6, gp.gripper_parts(opening)))


def real_gaps(
    q: np.ndarray, opening: float, tower: Sequence[Compound]
) -> tuple[tuple[float, str], tuple[float, str], tuple[float, str]]:
    """자세 q에서 설계 형상의 (탑까지의 틈과 그 부품, 손가락을 뺀 부품의 탑까지의 틈, 책상까지의 높이) [mm].
    링크 2부터의 부품을 본다."""
    near, body, low = (1e9, ""), (1e9, ""), (1e9, "")
    for part, shape in pl.place(_real_parts(opening), q):
        if part.link < 2:
            continue
        z = shape.bounding_box().min.Z
        if z < low[0]:
            low = (z, part.name)
        for s in tower:
            if far_apart(shape, s, 12.0):
                continue
            dist = shape.distance_to(s)
            if dist < near[0]:
                near = (dist, part.name)
            if dist < body[0] and "손가락" not in part.name:
                body = (dist, part.name)
    return near, body, low


def print_check(t: Tower) -> None:
    """대표 동작의 자세마다 설계 형상으로 본 틈. 검토 형상(상자와 원기둥)이 놓친 닿음이 없는지 본다."""
    sc = Scenes(t)
    print(f"## 설계 형상으로 다시 본 틈 [mm]: 탑 ({t.x:.0f}, {t.y:.0f}), 돌림 {t.yaw / DEG:.0f}°")
    print("   (탑까지 가장 가까운 부품 / 손가락 말고 가장 가까운 부품 / 책상에서 가장 낮은 부품)")
    rows: list[tuple[str, float, list[np.ndarray], list[list[Compound]]]] = []
    for layer, i, sign in ((4, 0, -1), (5, -1, -1), (9, 0, 1), (14, 1, 1)):
        name = f"{layer}층 자리 {i:+d} {'+' if sign > 0 else '-'}"
        slot = _tower_solids(t, LAYERS, slot=(layer, i))
        path = push_ok(sc, layer, i, sign)
        if path is not None:
            rows.append((f"밀기 {name}", OPEN_PUSH, path, [slot] * len(path)))
        path = side_grab_ok(sc, layer, i, sign)
        if path is not None:
            stub = _tower_solids(t, LAYERS, stub=(layer, i, sign * PUSH_DEPTH))
            rows.append((f"옆에서 잡기 {name}", OPEN_SIDE, path, [stub, stub, slot]))
    h = arm(OPEN_SIDE, BLOCK_G)
    for layers in (LAYERS, 24):
        found = top_place_ok(sc, layers)
        if found is not None:
            i, sign, eta = found
            scene = sc.get(h, ("full", layers), lambda n=layers: tower_prims(t, n))
            path = chain(h, [(scene, T) for T in top_place_poses(t, layers, i, sign, eta)])
            full = _tower_solids(t, layers)
            if path is not None:
                rows.append((f"탑 위에 놓기 ({layers}층 위)", OPEN_SIDE, path, [full] * len(path)))
    for layer, i in ((1, 0), (15, 1), (15, -1)):
        stacked = stack_ok(sc, layer, i)
        if stacked is not None:
            full = _tower_solids(t, layer - 1) if layer > 1 else []
            rows.append(
                (f"쌓기 {layer}층 자리 {i:+d} ({stacked[0]})", OPEN_GROOVE, stacked[1], [full] * 2)
            )
    for name, opening, path, towers in rows:
        for step, (q, tower) in enumerate(zip(path, towers, strict=True)):
            near, body, low = real_gaps(q, opening, tower)
            print(
                f"- {name} [{step}] q = [{' '.join(f'{v / DEG:.0f}' for v in q)}]: "
                f"탑 {near[0]:.1f} ({near[1]}) / {body[0]:.1f} ({body[1]}) / 책상 {low[0]:.1f} ({low[1]})"
            )


# ------------------------------------------------------------------------------------------------
# 층을 골라 빼기를 다시 보기 (로봇이 빼지 않는 층의 까닭, 탑이 자란 뒤의 층)


def print_layers(t: Tower, first: int, last: int, tower_layers: int | None = None) -> None:
    """first ~ last층의 블록마다 빼는 방법. tower_layers는 그때 탑의 층 수다 (주지 않으면 15층과 last + 2 가운데 큰 쪽)."""
    n = tower_layers or max(LAYERS, last + 2)
    sc = Scenes(t, layers=n)
    print(
        f"## 빼기: 탑 ({t.x:.0f}, {t.y:.0f}) mm, 돌림 {t.yaw / DEG:.0f}°, 탑 {n}층일 때 {first} ~ {last}층"
    )
    print(
        "   (층마다 자리 -1 · 0 · +1. 미는 쪽 +, -와 나온 끝을 잡는 법 옆, 위. '밀기만'은 밀 수는 있고 잡지 못한다)"
    )
    done = total = 0
    for k in range(first, last + 1):
        ways = [" ".join(remove_ways(sc, k, i)) for i in (-1, 0, 1)]
        done += sum(removable(w) for w in ways)
        total += 3
        low = BLOCK_T * (k - 0.5) - gp.HOUSE_HL
        print(
            f"- {k:2d}층: "
            + " | ".join(f"{w or '안 됨':12s}" for w in ways)
            + f" | 옆에서 물 때 그리퍼 몸통 끝(도구 축에서 {gp.HOUSE_HL:.1f})과 책상 사이 {low:.1f} mm"
            + ("" if low >= DESK_GAP else f" (기준 {DESK_GAP:.0f} mm에 못 미친다)")
        )
    print(f"- 뺄 수 있는 블록: {total}개 가운데 {done}개")


# ------------------------------------------------------------------------------------------------
# 다이얼 게이지로 미는 자세의 높이 반복 정밀도 재기 (parts/gauge_stand.py의 받침)

FINGER_TOUCH_H = (
    75.0  # 미는 손가락의 윗면을 따로 잴 때 닿는 점 (플랜지 면에서, 손가락 줄기의 가운데쯤)
)
# 재는 자리: (이름, 블록의 자리, 미는 쪽). 층은 gauge_stand.LAYER(9층)다. 두 자세의 랙 집 윗면이 같은 높이라 받침 하나로 잰다.
# 먼 쪽에서 미는 자세는 어깨의 버팀 토크가 정격의 0.71배로, 낮은 층(5층 0.72배)과 같은 크기다 (budget)
GAUGE_SPOTS = (
    ("책상 왼쪽 변: 9층 블록을 가까운 쪽에서 미는 자세", 0, 1, "left"),
    ("책상 앞 변: 9층 블록을 먼 쪽에서 미는 자세", 0, -1, "front"),
)


@dataclass
class GaugeSpot:
    """재는 자리 하나: 받침을 놓는 자리와 팔의 자세들."""

    origin: np.ndarray  # 게이지 줄기 축 밑의 책상 위 점 (베이스 좌표 [mm])
    along: np.ndarray  # 받침의 x (도구 축 방향)
    across: np.ndarray  # 받침의 y
    face_up: np.ndarray  # 랙 집 윗면의 법선 (베이스 좌표)
    poses: dict[str, np.ndarray]  # 자세 이름 → 관절 각

    def place(self, shape: Compound) -> Compound:
        """받침 좌표의 형상을 베이스 좌표로."""
        T = np.eye(4)
        T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = self.along, self.across, UP, self.origin
        return solid(shape.moved(pl.location_of(T)))


def gauge_spot(t: Tower, i: int, sign: int) -> GaugeSpot | None:
    """9층 블록을 미는 자세(탑이 있을 때의 해)에서 게이지로 재는 자리. 재는 동안 탑은 치운다.

    자세: "들어옴"(밀기 전 자리에서 UNDER 낮게), "밑"(재는 자리 밑), "재기"(랙 집 윗면이 바늘을 누른다),
    "손가락 밑", "손가락 재기"(미는 손가락의 윗면을 같은 게이지로 따로 잰다)."""
    layer = gs.LAYER
    sc = Scenes(t)
    h = arm(OPEN_PUSH, 0.0)
    slot = sc.get(h, ("slot", layer, i), lambda: tower_prims(t, LAYERS, slot=(layer, i)))
    for side in (1, -1):
        targets = push_poses(t, layer, i, sign, side)
        path = chain(h, [(slot, T) for T in targets], ("도구",))
        if path is not None:
            break
    else:
        return None
    standoff, contact = targets[0], targets[1]
    rot, origin = contact[:3, :3], contact[:3, 3] / MM
    tool_z = -rot[:, 1]  # 도구 좌표의 z (손가락의 폭 방향)
    zup = 1.0 if tool_z[2] > 0 else -1.0
    touch = origin + rot @ np.array([0.0, -zup * gp.HOUSE_HW, gs.TOUCH_H])
    finger = origin + rot @ np.array(
        [OPEN_PUSH / 2 + gp.SHANK_U / 2, -zup * gp.FINGER_HW, FINGER_TOUCH_H]
    )
    along = rot[:, 2]
    empty = scene_of(h, tower_prims(t, 0))

    def moved(T: Mat, shift: np.ndarray) -> Mat:
        out = T.copy()
        out[:3, 3] += shift * MM
        return out

    down = np.array([0.0, 0.0, -gs.UNDER])
    to_finger = touch - finger
    steps = {
        "들어옴": moved(standoff, down),
        "밑": moved(contact, down),
        "재기": contact,
        "손가락 밑": moved(contact, to_finger + down),
        "손가락 재기": moved(contact, to_finger),
    }
    poses: dict[str, np.ndarray] = {}
    last = path[1]
    for name, T in steps.items():
        sols = free(h, empty, T)
        if not sols:
            return None
        last = min(sols, key=lambda q: float(np.abs(q - last).max()))
        poses[name] = last
    return GaugeSpot(
        np.array([touch[0], touch[1], 0.0]), along, np.cross(UP, along), zup * tool_z, poses
    )


def print_gauge(t: Tower) -> None:
    """재는 자리마다 받침을 놓는 자리, 팔의 자세, 설계 형상으로 본 받침·게이지와의 틈."""
    h = arm(OPEN_PUSH, 0.0)
    print(
        f"## 다이얼 게이지로 재는 자리: 탑 자리 ({t.x:.0f}, {t.y:.0f}), 재는 면 높이 {gs.TOP:.1f} mm (탑은 치운다)"
    )
    for name, i, sign, edge in GAUGE_SPOTS:
        spot = gauge_spot(t, i, sign)
        if spot is None:
            print(f"- {name}: 자세 없음")
            continue
        stand = spot.place(gs.stand())
        clamp = spot.place(gs.clamp_room(edge))
        post = spot.origin + spot.along * sum(gs.POST_X) / 2
        tilt = math.degrees(math.acos(float(np.clip(spot.face_up[2], -1.0, 1.0))))
        print(f"- {name}")
        print(
            f"  - 게이지 줄기 축 ({spot.origin[0]:.1f}, {spot.origin[1]:.1f}) mm, 받침의 x(기둥 쪽) "
            f"({spot.along[0]:.0f}, {spot.along[1]:.0f}), y(옆 발 쪽) ({spot.across[0]:.0f}, {spot.across[1]:.0f}), "
            f"기둥 가운데 ({post[0]:.1f}, {post[1]:.1f}) | 책상 변까지: 왼쪽 {DESK_Y[1] - spot.origin[1]:.1f}, "
            f"앞 {DESK_X[1] - spot.origin[0]:.1f} mm"
        )
        print(f"  - 재는 면(랙 집 윗면)의 법선이 연직에서 {tilt:.2f}° (게이지 줄기는 연직이다)")
        for pose, q in spot.poses.items():
            pressed = gs.PRELOAD if "재기" in pose else 0.0
            parts = {k: spot.place(v) for k, v in gs.gauge(pressed=pressed).items()}
            needle = parts.pop("바늘")
            to_stand, _, low = real_gaps(q, OPEN_PUSH, [stand])
            to_clamp, _, _ = real_gaps(q, OPEN_PUSH, [clamp])
            to_gauge, _, _ = real_gaps(q, OPEN_PUSH, list(parts.values()))
            to_needle, _, _ = real_gaps(q, OPEN_PUSH, [needle])
            hold = h.torque(q)

            def show(gap: tuple[float, str]) -> str:
                return "12 넘음" if gap[0] > 1e8 else f"{gap[0]:.1f} ({gap[1]})"

            print(
                f"  - {pose}: q = [{' '.join(f'{v / DEG:.1f}' for v in q)}] | 받침 {show(to_stand)}, "
                f"클램프 자리 {show(to_clamp)}, 줄기·눈금판 {show(to_gauge)}, 바늘 {show(to_needle)}, "
                f"책상 {low[0]:.1f} | "
                f"버팀 토크 / 정격 {hold[1:].max():.2f}"
            )


# 옛 관절 시험대의 게이지 받침 (parts/joint_test.gauge_bracket, 2026-11-10에 뽑아 둔 것)으로 재기 (2026-11-29).
# 받침 좌표: x가 위(책상 면 x = X_DESK), y가 책상 가장자리(y = EDGE_Y)에서 안쪽, z가 가장자리를 따라. 세로 게이지 줄기
# 축이 y = 0, z = 0이다. 기둥과 옆 집게는 +z 쪽에 있어서, 그리퍼는 -z 쪽에서 들어와 도구 축이 +z를 보고, 손가락은
# 닫아 둔다. 게이지를 끝까지 꽂으면(목이 집게 윗면에 닿게) 바늘 끝이 책상에서 148.3 mm이고, 8층 블록을 미는 높이
# (도구 축 135 mm)에서 랙 집 윗면(153.3 mm)이 바늘을 5 mm 누른다.
OLD_GAUGE_TOOL_H = BLOCK_T * 7.5  # 도구 축 높이: 8층 블록 가운데
OLD_GAUGE_CLAMP_TOP = (
    jt.GAUGE_CLAMP_X + jt.GAUGE_CLAMP_H / 2 - jt.X_DESK
)  # 세로 집게 윗면 (책상 위)
OLD_GAUGE_STEM_END = OLD_GAUGE_CLAMP_TOP - jt.GAUGE_STEM_L  # 줄기를 끝까지 꽂았을 때 줄기 끝
OLD_GAUGE_TIP = OLD_GAUGE_STEM_END - jt.GAUGE_TIP  # 안 눌린 바늘 끝
# 클램프를 물 수 있는 변은 앞 변과 로봇의 오른쪽 변이다. 로봇의 왼쪽 변(사람이 로봇을 볼 때 오른쪽)은 옆판이 상판 끝까지
# 올라와 물 자리가 없다 (2026-11-29 사진).
# 받침은 앞 변 한 자리에 한 번만 물고, 같은 재는 점을 팔꿈치를 꺾는 쪽이 다른 두 팔 모양으로 누른다 (2026-11-29).
# 오른쪽 변에서는 어깨를 뒤로 넘긴 모양으로만 닿아 실제 미는 자세와 너무 다르고, 앞 변 두 자리는 클램프를 옮겨
# 물어야 한다. 두 모양 모두 버팀 토크가 정격의 0.69배쯤으로, 미는 자세 가운데 무거운 쪽(0.73배)과 비슷하다.
# 재는 자리: (이름, 책상 변, 변을 따라 받침 줄기 축의 자리 [mm], 팔꿈치 관절(J3)의 부호)
OLD_GAUGE_SPOTS = (
    ("책상 앞 변, 팔 모양 ① (J3 +)", "front", 140.0, 1),
    ("책상 앞 변, 팔 모양 ② (J3 -)", "front", 140.0, -1),
)


def old_bracket_frame(edge: str, s: float) -> np.ndarray:
    """옛 게이지 받침 좌표 → 베이스 좌표 (mm). 받침은 한 모양이라 변마다 받침 +z(기둥 쪽)가 정해진다: 앞 변에서는
    로봇의 오른쪽(-y), 로봇의 오른쪽 변에서는 로봇 쪽(-x)이다. s는 변을 따라 줄기 축의 자리(앞 변은 y, 오른쪽 변은
    x)다."""
    T = np.eye(4)
    if edge == "front":
        T[:3, 0], T[:3, 1], T[:3, 2] = (0, 0, 1), (-1, 0, 0), (0, -1, 0)
        T[:3, 3] = (DESK_X[1] + jt.EDGE_Y, s, -jt.X_DESK)
    elif edge == "right":
        T[:3, 0], T[:3, 1], T[:3, 2] = (0, 0, 1), (0, 1, 0), (-1, 0, 0)
        T[:3, 3] = (s, DESK_Y[0] - jt.EDGE_Y, -jt.X_DESK)
    else:
        raise ValueError(f"옛 게이지 받침을 물 수 없는 변이다: {edge}")
    return T


@dataclass
class OldGaugeSpot:
    """옛 받침으로 재는 자리 하나: 받침을 놓는 자리와 팔의 자세들."""

    edge: str
    frame: np.ndarray  # 받침 좌표 → 베이스 좌표 (mm)
    poses: dict[str, np.ndarray]

    def place(self, shape: Compound) -> Compound:
        return solid(shape.moved(pl.location_of(self.frame)))

    @property
    def axis_xy(self) -> np.ndarray:
        """게이지 줄기 축의 책상 위 자리 (mm)."""
        return self.frame[:2, 3].copy()

    def gauge(self, pressed: float = 0.0) -> dict[str, Compound]:
        """게이지의 자리만 잡은 형상 (베이스 좌표). 눈금판은 줄기를 어느 쪽으로 돌려 잡아도 덮는 세로 원통이다."""
        x, y = self.axis_xy
        top, end = OLD_GAUGE_CLAMP_TOP, OLD_GAUGE_STEM_END
        dial = top + 6.0
        return {
            "줄기": cyl_z(jt.GAUGE_STEM_D / 2, end, top, x, y),
            "눈금판": cyl_z(gs.DIAL_D / 2, dial, dial + gs.DIAL_D, x, y),
            "바늘": cyl_z(2.5, OLD_GAUGE_TIP + pressed, end, x, y),
        }


def old_gauge_spot(t: Tower, edge: str, s: float, elbow: int) -> OldGaugeSpot | None:
    """옛 받침을 edge 변의 s 자리에 물었을 때 재는 자세: "들어옴"(30 mm 뒤, 8 mm 밑), "밑"(8 mm 밑), "재기".
    재기 자세는 팔꿈치(J3)의 부호가 elbow인 해 가운데 버팀 토크가 가장 작은 것이고, 밑과 들어옴은 앞 자세에 가장
    가까운 해다. 재는 동안 탑은 치운다."""
    F = old_bracket_frame(edge, s)
    d = F[:3, 2]
    touch = np.array([F[0, 3], F[1, 3], OLD_GAUGE_TOOL_H + gp.HOUSE_HW])
    h = arm(0.0, 0.0)
    scene = scene_of(h, tower_prims(t, 0))
    names = ("들어옴", "밑", "재기")
    shifts = (-d * 30.0 - UP * 8.0, -UP * 8.0, np.zeros(3))
    best: tuple[float, list[np.ndarray]] | None = None
    for xs in (1, -1):
        x_t = xs * np.cross(Z, d)
        zup = 1.0 if (-np.cross(d, x_t))[2] > 0 else -1.0
        tool = (0.0, gs.TOUCH_H, zup * gp.HOUSE_HW)
        targets = [flange_pose(touch + sh, x_t, d, tool) for sh in shifts]
        measure = [q for q in free(h, scene, targets[-1]) if q[2] * elbow > 0]
        if not measure:
            continue
        path = [min(measure, key=lambda q: float(h.torque(q)[1:].max()))]
        for T in reversed(targets[:-1]):
            sols = free(h, scene, T)
            if not sols:
                break
            near = min(sols, key=lambda q: float(np.abs(q - path[0]).max()))
            if float(np.abs(near - path[0]).max()) > MAX_JUMP:
                break
            path.insert(0, near)
        if len(path) == len(targets):
            cost = max(float(h.torque(q)[1:].max()) for q in path)
            if best is None or cost < best[0]:
                best = (cost, path)
    if best is None:
        return None
    return OldGaugeSpot(edge, F, dict(zip(names, best[1], strict=True)))


def print_old_gauge(t: Tower) -> None:
    """옛 받침으로 재는 자리마다 팔의 자세와, 설계 형상으로 본 받침·게이지와의 틈."""
    h = arm(0.0, 0.0)
    bracket0 = jt.gauge_bracket()
    print(
        f"## 옛 게이지 받침으로 재기: 바늘 끝(안 눌림) {OLD_GAUGE_TIP:.1f} mm, 재는 면(랙 집 윗면) "
        f"{OLD_GAUGE_TOOL_H + gp.HOUSE_HW:.1f} mm, 손가락은 닫는다 (탑은 치운다)"
    )
    for name, edge, s, elbow in OLD_GAUGE_SPOTS:
        spot = old_gauge_spot(t, edge, s, elbow)
        if spot is None:
            print(f"- {name}: 자세 없음")
            continue
        bracket = spot.place(bracket0)
        x, y = spot.axis_xy
        print(f"- {name}: 줄기 축 ({x:.1f}, {y:.1f}) mm")
        for pose, q in spot.poses.items():
            pressed = 5.0 if pose == "재기" else 0.0
            parts = spot.gauge(pressed)
            needle = parts.pop("바늘")
            to_b, _, low = real_gaps(q, 0.0, [bracket])
            to_g, _, _ = real_gaps(q, 0.0, list(parts.values()))
            to_n, _, _ = real_gaps(q, 0.0, [needle])

            def show(gap: tuple[float, str]) -> str:
                return "12 넘음" if gap[0] > 1e8 else f"{gap[0]:.1f} ({gap[1]})"

            print(
                f"  - {pose}: q = [{' '.join(f'{v / DEG:.1f}' for v in q)}] | 받침 {show(to_b)}, 줄기·눈금판 "
                f"{show(to_g)}, 바늘 {show(to_n)}, 책상 {low[0]:.1f} | 버팀 토크 / 정격 {h.torque(q)[1:].max():.2f}"
            )


# 거친 훑기에서 보는 층. TOWER는 3층도 넣어 (3, 4, 6, 9, 12, 14)로 훑은 결과로 골랐다 (그때는 아래 두 층만 뺐다)
SEARCH_LAYERS = (SKIP_LAYERS + 1, SKIP_LAYERS + 2, 6, 9, 12, 14)


def _search_one(xyz: tuple[float, float, float]) -> dict:
    t = Tower(xyz[0], xyz[1], xyz[2] * DEG)
    r = evaluate(t, SEARCH_LAYERS, top_max=20)
    return {
        "x": xyz[0],
        "y": xyz[1],
        "yaw": xyz[2],
        "stack": r.stack,
        "blocks": {f"{k},{i}": v for (k, i), v in r.blocks.items()},
        "top": r.top,
        "rest": rest_clear(t),
    }


def _fine_one(xyz: tuple[float, float, float]) -> dict:
    t = Tower(xyz[0], xyz[1], xyz[2] * DEG)
    r = evaluate(t, top_max=20)
    return {
        "x": xyz[0],
        "y": xyz[1],
        "yaw": xyz[2],
        "stack": r.stack,
        "blocks": {f"{k},{i}": v for (k, i), v in r.blocks.items()},
        "top": r.top,
        "rest": rest_clear(t),
    }


def search(fine: bool = False) -> None:
    """탑 자리와 방향 후보를 훑는다: 처음 쌓기, 빼기, 탑 위에 놓기, 쉬는 자세. 결과는 build/jenga/에 쓴다.

    거친 훑기는 책상 전체에서 층 여섯만, 고운 훑기는 거친 훑기에서 가장 나은 자리 둘레에서 3 ~ 14층을 다 본다."""
    from concurrent.futures import ProcessPoolExecutor

    if fine:
        grid = [
            (float(x), float(y), yaw)
            for x in range(160, 211, 10)
            for y in range(140, 191, 10)
            for yaw in (-15.0, -7.5, 0.0, 7.5, 15.0)
        ]
        out, one = FINE_FILE, _fine_one
    else:
        grid = [
            (float(x), float(y), yaw)
            for x in range(120, 241, 20)
            for y in range(-220, 221, 20)
            for yaw in (0.0, 22.5, 45.0, 67.5)
            if abs(y) >= 60 and on_desk(Tower(x, y, yaw * DEG))
        ]
        out, one = SEARCH_FILE, _search_one
    print(f"후보 {len(grid)}개")
    with ProcessPoolExecutor(max_workers=16) as pool:
        rows = list(pool.map(one, grid, chunksize=2))
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    print_search(rows)


def print_search(rows: list[dict], top: int = 40) -> None:
    rows = sorted(
        rows, key=lambda r: (-sum(removable(v) for v in r["blocks"].values()), -r["stack"])
    )
    print("x, y, 돌림 | 처음 쌓기 /45 | 빼기 | 놓을 수 있는 탑 층 | 쉬는 자세")
    for r in rows[:top]:
        done = sum(removable(v) for v in r["blocks"].values())
        print(
            f"{r['x']:4.0f} {r['y']:5.0f} {r['yaw']:5.1f} | {r['stack']:2d} | {done:2d} | {r['top']:2d} | "
            f"{'됨' if r['rest'] else '닿음'}"
        )


def main() -> None:
    args = sys.argv[1:]
    if args[:1] == ["search"]:
        search(fine=args[1:2] == ["fine"])
        return
    if args[:1] == ["layers"]:
        first, last = int(args[1]), int(args[2])
        print_layers(TOWER, first, last, int(args[3]) if len(args) > 3 else None)
        return
    t = TOWER
    if len(args) >= 4:
        t = Tower(float(args[1]), float(args[2]), float(args[3]) * DEG)
    commands: dict[str, Callable[[], None]] = {
        "at": lambda: report(evaluate(t)),
        "views": lambda: print_views(t),
        "pick": lambda: print_pick(t),
        "wait": lambda: print_wait(t),
        "budget": lambda: print_budget(t),
        "check": lambda: print_check(t),
        "gauge": lambda: print_gauge(t),
        "oldgauge": lambda: print_old_gauge(t),
    }
    commands[args[0] if args else "at"]()


if __name__ == "__main__":
    main()
