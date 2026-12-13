"""젠가를 팔 자세로 할 수 있는지 보는 검토 (탑 자리와 방향, 밀기, 나온 끝 잡기, 탑 위에 놓기, 처음 쌓기, 집는 자리).

정해진 조건 (2026-11-29, 사용자): 블록 25 × 75 × 18 mm, 13층 39개(2026-12-07에 15층 45개에서 낮췄다), 그리퍼는
지금 평행 그리퍼 그대로, 손가락 하나로 블록 끝을 밀고 반대편으로 나온 끝을 잡아 뺀다. 로봇은 아래 세 층을 빼지 않고,
탑을 받침으로 올리지 않는다.
- 1, 2층: 도구를 눕히면 손목 원통(반지름 23.5 mm)과 그리퍼 몸통(반폭 18.3 mm)이 책상에 걸려 밀 수 없다.
- 3층: 나온 끝을 옆에서 물 때 그리퍼 몸통의 끝(도구 축에서 44.3 mm)이 책상에서 0.7 mm다 (기준 3 mm). 책상 전체를
  훑어도 3층을 빼는 탑 자리가 없었다. 4층도 밀 자세가 없는 한 자리는 빼지 않는다 (결과에 "안 됨"으로 나온다).

팔은 검토 모델(studies/ur_arm.py: 상자와 원기둥, 선의 무게 포함)이고, 탑은 책상에 고정된 상자로 넣는다. 해는
해석적 IK의 모든 해 가운데 관절 범위(로봇 설정의 소프트 한계) 안이고, 부딪히지 않고, 버팀 토크가 정격의 0.8배
안인 것이다. 동작 하나는 자세 몇 개를 잇는 길이고, 이웃한 자세의 관절 각이 크게 뛰지 않는 해의 줄이 있어야 된다.

자세 (도구 좌표: x가 손가락이 벌어지는 쪽, 도구 축이 플랜지에서 손가락 끝 쪽):
- 밀기: 도구 축이 블록의 길이 방향이고 수평이다. 손가락의 폭 13 mm가 세로로 서게 돌리고(손가락이 수평으로
  벌어진다), 다 벌려서 미는 손가락만 블록 자리로 들어간다. 다른 손가락은 탑 옆 밖에 있다. 미는 손가락은 카메라 쪽
  손가락이고 J6은 PUSH_J6다: 끝면 앞 30 mm에서 끝면과 손가락이 한 사진에 보인다. 그런 줄이 없는 자리는 먼 손가락으로
  민다 (그리퍼 몸통이 끝면을 가린다).
- 옆에서 잡기: 도구 축이 수평이고 나온 끝과 직각이다. 손가락이 나온 끝의 위아래를 문다. 그대로 블록의 길이
  방향으로 옮겨 뺀다.
- 위에서 잡기: 도구가 아래를 보고 손가락이 나온 끝의 양옆을 문다.
- 탑 위에 놓기: 옆에서 잡은 그대로 탑 위로 옮겨, 잡은 끝이 탑 밖으로 나오게 내려놓는다.
- 처음 쌓기와 집기: 도구가 아래를 보고 블록 윗면의 홈을 손가락을 벌려 잡는다 (0030).

    uv run python -m horibot_design.studies.jenga                 # 고른 탑 자리(TOWER)의 처음 쌓기, 빼기, 탑 위에 놓기
    uv run python -m horibot_design.studies.jenga views           # D405로 블록 끝면과 탑 맨 위를 보는 자세
    uv run python -m horibot_design.studies.jenga pushview        # 밀 자리마다 카메라 쪽 손가락으로 끝면을 보며 미는 줄 (1분쯤)
    uv run python -m horibot_design.studies.jenga pick            # 집는 자리로 쓸 수 있는 칸, 쉬는 자세가 차지하는 자리
    uv run python -m horibot_design.studies.jenga wait            # 사람 차례에 기다리는 자세 (버팀 토크가 작은 자세)
    uv run python -m horibot_design.studies.jenga budget          # 미는 손가락 끝의 높이 오차
    uv run python -m horibot_design.studies.jenga check           # 대표 자세를 설계 형상(placement)에 놓고 본 틈 (2분쯤)
    uv run python -m horibot_design.studies.jenga bench           # 재기 2: 블록 하나하나의 탑에서 로봇 모듈 검사의 시간과 지나는 여유
    uv run python -m horibot_design.studies.jenga layers 3 3      # 층을 골라 빼기 (3층이 안 되는 까닭)
    uv run python -m horibot_design.studies.jenga layers 15 20 22 # 탑이 22층으로 자란 뒤의 15 ~ 20층
    uv run python -m horibot_design.studies.jenga oldgauge       # 옛 관절 시험대의 게이지 받침으로 재는 자리와 자세, 틈
    uv run python -m horibot_design.studies.jenga search [fine]   # 탑 자리와 방향 후보 훑기 (8분쯤, 결과는 build/jenga/)
    uv run python -m horibot_design.studies.jenga at 200 150 -7.5 # 탑 자리 (x mm, y mm, 돌림 °)를 바꿔 보기 (다른 명령도 같다)
    uv run python -m horibot_design.studies.jenga poses 9 ../jenga/params/poses.json 0 171 182 1.5 tops=6-13
                                                                  # 자세 표 (jenga 0003의 3): 9층, 틈 0 mm, 잰 탑 자리 (x, y, 돌림 °),
                                                                  # 맨 위 보기는 6 ~ 13층 (사람이 쌓은 탑을 재는 자세)
"""

from __future__ import annotations

import functools
import json
import math
import subprocess
import sys
from collections.abc import Callable, Iterable, Iterator, Sequence
from dataclasses import dataclass, replace
from pathlib import Path

import mujoco
import numpy as np
from build123d import Compound, Pos, Rot

from horibot_design import placement as pl
from horibot_design import robot as rbt
from horibot_design import scene as scn
from horibot_design.parts import camera_mount as cmt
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
LAYERS = 13  # 처음 탑의 층 수 (2026-12-07 사용자: 최종 젠가는 13층 39개)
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
PUSH_TIP_X = OPEN_PUSH / 2 + gp.SHANK_U / 2  # 그리퍼 가운데에서 미는 손가락 줄기 가운데까지 [mm]
# 밀 때의 J6 [°] (2026-12-05, jenga 0006): 미는 손가락이 카메라 쪽 손가락이면 끝면 앞 30 mm에서 끝면과 손가락이 한
# 사진에 보이고, 먼 손가락이면 그리퍼 몸통이 끝면을 다 가린다 (블록 15개 첫 판의 사진 다섯과 FaceView의 광선 셈이
# 같다). 카메라 쪽 줄은 J1 ~ J5가 같은 채 J6 +90°와 -90°가 둘 다 된다. -90°를 고른다: J6을 넘는 그리퍼 선이 덜
# 감기고 (선 길이 71.9 mm, 가장 좁은 틈 4.65 mm. +90°는 79.7 mm, 3.83 mm. studies/wiring.gripper_routes), 그리퍼와
# 팔·탑 사이가 같거나 넓다 (로봇 모듈 검사에서 다섯 자세가 0.7 ~ 0.9 mm 넓고 나머지는 같다). 한 J6로만 밀면 미는
# 손가락이 늘 같은 손가락이라, 사진 속 손가락 자리를 그 J6 하나로 정한다
PUSH_J6 = -90.0
# 끝면이 보이는지 볼 점: 끝면 가운데에서 (가로, 세로) [mm], 25 × 18 mm 면에 5 × 3
FACE_GRID = tuple((a, v) for v in (-7.0, 0.0, 7.0) for a in (-10.0, -5.0, 0.0, 5.0, 10.0))
FACE_SEEN = 0.8  # 끝면이 보인다: 가운데 점을 두 눈이 다 보고, 컬러 눈이 FACE_GRID의 이 몫 넘게 본다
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
    """탑의 자리 [mm]와 돌림 [rad]. 홀수 층의 블록은 u = (cos, sin) 방향으로 길고, 짝수 층은 그와 직각이다.
    gap은 같은 층 블록 사이 틈 [mm]이다: 설계 검토는 0(맞닿음)이고, 실제로 쌓은 탑은 틈을 두어 그만큼 넓다
    (2026-12-08 첫 쌓기 판은 3 mm, 자세 표는 그 탑으로 셈한다). base는 탑 밑의 높이 [mm]다: 탑을 돌림판에 얹으면 판
    윗면의 높이이고(parts/turntable.py), pedestal은 그 밑을 받치는 것의 반폭 [mm]이다 (0이면 형상에 넣지 않는다)."""

    x: float
    y: float
    yaw: float
    gap: float = 0.0
    base: float = 0.0
    pedestal: float = 0.0

    @property
    def center(self) -> np.ndarray:
        return np.array([self.x, self.y, 0.0])

    @property
    def half(self) -> float:
        """탑 둘레의 반폭 [mm]: 층마다 길이 방향은 BLOCK_L / 2, 늘어선 방향은 블록 셋과 틈 둘의 반이다."""
        return max(BLOCK_L, 3 * BLOCK_W + 2 * self.gap) / 2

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
            + self.across(layer) * (BLOCK_W + self.gap) * i
            + np.array([0.0, 0.0, self.base + BLOCK_T * (layer - 0.5)])
        )

    def corners(self) -> np.ndarray:
        h = self.half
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
    h = t.half * MM

    def slab(name: str, z0: float, z1: float) -> None:
        if z1 > z0:
            b.box(
                0,
                name,
                (-h, -h, (t.base + z0) * MM),
                (h, h, (t.base + z1) * MM),
                material="tool",
                mass=0.0,
                group="탑",
                frame=f,
            )

    if t.base > 0.0 and t.pedestal > 0.0:
        p = t.pedestal * MM
        b.box(
            0,
            "tower_pedestal",
            (-p, -p, 0.0),
            (p, p, t.base * MM),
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
    room(b)
    return b.prims


def room(b: pk.Builder) -> None:
    """책상 여유와 벽: 탑이나 다른 물체를 둔 장면에 같이 넣는다."""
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


# 탑 재기의 덩어리 (jenga `jenga_skills.scene.stale_tower`, 값은 jenga params의 [scene] stale_margin_mm·stale_above_mm와
# [stack] gap_mm): 사람이 손댄 탑은 다시 재기 전까지 이 덩어리로 장면에 들어가고, 탑 재기는 그 장면에서 맨 위 보기 자세로
# 간다. 그래서 맨 위 보기는 이 덩어리와 견주어 고른다 (2026-12-09 밤: 설계 탑과만 견준 10층 위 보기가 실물 판에서 덩어리에
# 위팔이 걸려 막혔다)
STALE_MARGIN = 20.0
STALE_ABOVE = 75.0
STALE_GAP = 1.0
# 맨 위 보기 자세가 가장 가까운 것(덩어리, 팔 자신)과 떨어질 거리 [mm]: 로봇 모듈 serve가 끝 자세에 두는 여유 5.0 mm
# (2026-12-09 밤 시뮬레이션: 아래팔 ↔ 그리퍼 몸통 3.7 mm에서 "여유를 1.3 mm 넘었다")에 1 mm를 더한 어림이다. 표 내기의
# check는 그 쌍을 4 mm 안팎에서도 지나게 해서 serve와 다르다
TOP_VIEW_CLEAR = 6.0


def stale_half() -> float:
    """탑 재기 덩어리의 반폭 [mm] (jenga `stale_tower`와 같은 셈)."""
    return max(BLOCK_L, 3 * BLOCK_W + 2 * STALE_GAP) / 2 + STALE_MARGIN


def stale_prims(t: Tower, layers: int) -> list[pk.Prim]:
    """탑 재기 때 layers층 탑을 덮는 덩어리의 형상."""
    b = pk.Builder()
    h = stale_half() * MM
    b.box(
        0,
        "tower",
        (-h, -h, 0.0),
        (h, h, (t.base + BLOCK_T * layers + STALE_ABOVE) * MM),
        material="tool",
        mass=0.0,
        group="탑",
        frame=(t.center * MM, rotation(Z, t.yaw)),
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


def chains(
    h: uc.Hori, steps: Sequence[tuple[pk.Scene, Mat]], near_tower: Sequence[str] = ()
) -> list[list[np.ndarray]]:
    """자세들을 차례로 잇는 해의 줄 모두: 첫 자세의 해마다 다음 자세에서 가장 가까운 해를 잇고, 이웃한 자세 사이에서
    관절 각이 MAX_JUMP 넘게 뛰면 버린다."""
    layers = [free(h, scene, T, near_tower) for scene, T in steps]
    if any(not sols for sols in layers):
        return []
    out = []
    for q0 in layers[0]:
        path = [q0]
        for sols in layers[1:]:
            near = min(sols, key=lambda q: float(np.abs(q - path[-1]).max()))
            if np.abs(near - path[-1]).max() > MAX_JUMP:
                break
            path.append(near)
        else:
            out.append(path)
    return out


def path_load(h: uc.Hori, path: Sequence[np.ndarray]) -> float:
    """줄에서 가장 큰 버팀 토크 / 정격 (J2 ~ J6)."""
    return max(float(h.torque(q)[1:].max()) for q in path)


def chain(
    h: uc.Hori, steps: Sequence[tuple[pk.Scene, Mat]], near_tower: Sequence[str] = ()
) -> list[np.ndarray] | None:
    """자세들을 차례로 잇는 해의 줄(chains) 가운데 버팀 토크가 가장 작은 줄. 없으면 None."""
    found = chains(h, steps, near_tower)
    return min(found, key=lambda path: path_load(h, path)) if found else None


# ------------------------------------------------------------------------------------------------
# 동작마다의 플랜지 자세


def push_side(t: Tower, layer: int, sign: int, side: int) -> np.ndarray:
    """그리퍼 가운데에서 미는 손가락 쪽 (수평, 블록이 늘어선 방향). side는 그리퍼의 가운데가 미는 손가락의 어느 옆에
    있는지다 (+1이면 z × 미는 방향 쪽)."""
    return -side * np.cross(Z, sign * t.axis(layer))


def push_poses(t: Tower, layer: int, i: int, sign: int, side: int, finger: int = 1) -> list[Mat]:
    """블록 (층, 자리)를 길이 방향의 sign 쪽으로 미는 길: 끝면 앞 STANDOFF, 닿는 자리, 절반, 다 민 자리.

    side는 그리퍼의 가운데가 미는 손가락의 어느 옆에 있는지다 (push_side). finger는 미는 손가락이 도구의 +x 쪽(1)인지
    -x 쪽(-1)인지다: 플랜지를 도구 축 둘레로 반 바퀴 돌린 것이라 같은 손목에서 J6만 180° 다르다."""
    d = sign * t.axis(layer)
    x_t = push_side(t, layer, sign, side)
    face = t.block(layer, i) - d * BLOCK_L / 2
    tip = (finger * PUSH_TIP_X, gp.H_TIP, 0.0)
    return [
        flange_pose(face + d * s, finger * x_t, d, tip)
        for s in (-STANDOFF, 0.0, PUSH_DEPTH / 2, PUSH_DEPTH)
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


@dataclass(frozen=True, eq=False)
class Push:
    """밀기 줄 하나: push_poses의 네 자세를 잇는 관절 각 (chains)."""

    path: list[np.ndarray]
    side: int
    finger: int
    camera: float  # 컬러 눈이 그리퍼 가운데에서 미는 손가락 쪽으로 떨어진 거리 [mm]: +면 카메라 쪽 손가락으로 민다
    view: FaceView  # 끝면 앞 30 mm 자세에서 D405가 끝면을 보는 것
    load: float  # path_load

    @property
    def j6(self) -> float:
        return math.degrees(float(self.path[0][5]))

    @property
    def watched(self) -> bool:
        """카메라 쪽 손가락으로 밀고, J6이 PUSH_J6이며, 30 mm 자세에서 끝면이 보인다."""
        return self.camera > 0.0 and abs(self.j6 - PUSH_J6) < 1.0 and self.view.seen


def pushes(sc: Scenes, layer: int, i: int, sign: int) -> list[Push]:
    """블록 (층, 자리)를 sign 쪽으로 미는 줄 모두: 그리퍼 가운데를 둘 옆 둘 × 미는 손가락 둘 × 30 mm 자세의 IK
    해마다."""
    h = arm(OPEN_PUSH, 0.0)
    scene = sc.get(h, ("slot", layer, i), lambda: tower_prims(sc.t, sc.layers, slot=(layer, i)))
    d = sign * sc.t.axis(layer)
    face = sc.t.block(layer, i) - d * BLOCK_L / 2
    out = []
    for side in (1, -1):
        x_t = push_side(sc.t, layer, sign, side)
        axis_point = face - d * STANDOFF - x_t * PUSH_TIP_X  # 30 mm 자세의 도구 축 위 한 점 [mm]
        for finger in (1, -1):
            steps = [(scene, T) for T in push_poses(sc.t, layer, i, sign, side, finger)]
            for path in chains(h, steps, ("도구",)):
                eye = eyes(h, path[0])[0] / MM
                view = face_view(h, scene, path[0], face, -d, sc.t.across(layer))
                camera = float((eye - axis_point) @ x_t)
                out.append(Push(path, side, finger, camera, view, path_load(h, path)))
    return out


def pick_push(found: Sequence[Push], accept: Callable[[Push], bool] | None = None) -> Push | None:
    """쓸 밀기 줄: 카메라 쪽 손가락으로 끝면을 보며 미는 줄(Push.watched) 가운데 버팀 토크가 가장 작은 것. 그런 줄이
    없으면 2026-12-05 전처럼 고른다: 도구 +x 손가락으로 미는 줄을 먼저, 그리퍼 가운데를 +1 옆에 둔 줄을 먼저, 버팀
    토크가 가장 작은 것 (대개 먼 손가락으로 밀어 끝면이 가린다). accept를 주면 그것이 받는 줄만 본다 (로봇 모듈 검사,
    print_push_view)."""
    ok = [p for p in found if accept is None or accept(p)]
    watched = [p for p in ok if p.watched]
    if watched:
        return min(watched, key=lambda p: p.load)
    for finger in (1, -1):
        for side in (1, -1):
            rest = [p for p in ok if p.side == side and p.finger == finger]
            if rest:
                return min(rest, key=lambda p: p.load)
    return None


# 톡 치기 (jenga `build/push-2026-12-09/analysis-2026-12-10.md`의 "톡 치고 보기", 2026-12-10): 도구 축을 탑 옆에서 끝면을
# 따라 들이밀고 미는 손가락의 바깥 면을 끝면 앞에 둔 채, 팔은 서 있고 그리퍼를 벌려 블록을 민다. 몸통은 탑 옆 밖이다.
# 손가락 끝 쪽이 끝면에 가까워지게 도구 축을 수평으로 TAP_TILTS만큼 돌린다: 손가락 뿌리(두께 10)가 줄기(8)·끝(5.4)보다
# 두꺼워 곧게 대면 몸통 쪽 뿌리가 끝면 가장자리에 먼저 닿는다. 카메라(링크 5)는 이 자세에서 탑 옆면을 본다:
# 위아래 층 끝면 여섯과 옆 블록 긴 옆면이 보이면 미는 쪽 움직임이 장에서 옆으로 보인다 (jenga
# `build/tap-2026-12-10` 셈: 옆 블록은 5·7 ~ 12층에서 일곱 면이 다 보인다)
TAP_OPEN = 32.0  # 톡 출발 자세의 열림 폭 [mm] (jenga params [tap] open_mm와 같아야 한다)
TAP_GAP = 6.0  # 출발 자세에서 닿을 곳과 설계 끝면 사이 [mm]: 탑 재기·기구학 오차를 덮고 그리퍼를 벌려 다가간다
TAP_OPEN_MAX = 50.0  # 톡에서 벌릴 수 있는 폭 [mm]: 32 + 2 × (6 + 3)
TAP_TILTS = (6.0, 9.0, 12.0, 16.0)
TAP_EDGE = 2.0  # 닿는 자리가 블록 끝면 가장자리에서 들어온 거리 [mm]
_KNEE = gp.H_ROOT + gp.ROOT_H + (gp.LC - gp.SHANK_U)
TAP_PROFILE = ((gp.LC, _KNEE), (gp.SHANK_U, gp.H_SHOULDER), (gp.BARB_U, gp.H_TIP))
"""손가락 바깥 면: (두께 [mm], 그 두께가 끝나는 높이 H [mm]) - 뿌리, 줄기, 끝 (ur_arm.draw_gripper와 같다)"""


def tap_contact(tilt: float) -> tuple[float, float]:
    """기울기 tilt [rad]에서 미는 쪽으로 가장 나온 손가락 겉의 (두께, 높이 H)."""
    return max(TAP_PROFILE, key=lambda p: p[0] * math.cos(tilt) + p[1] * math.sin(tilt))


def tap_pose(
    t: Tower, layer: int, i: int, sign: int, s: int, f: int, tilt: float, wc: float, gap: float
) -> Mat:
    """블록 (층, 자리)를 sign 쪽으로 미는 그리퍼 톡 자세: 몸통은 층의 늘어선 방향 s 쪽 탑 옆, 미는 손가락은 도구 f·x,
    닿는 곳은 끝면 위 탑 가운데 줄에서 wc [mm] 자리이고 끝면에서 gap [mm] 앞."""
    a, w = t.axis(layer), t.across(layer)
    dpush = sign * a
    d_tool = -s * w * math.cos(tilt) + dpush * math.sin(tilt)
    n_push = dpush * math.cos(tilt) + s * w * math.sin(tilt)
    thick, hc = tap_contact(tilt)
    face_mid = t.block(layer, 0) - dpush * BLOCK_L / 2
    point = face_mid + w * wc - dpush * gap
    return flange_pose(point, f * n_push, d_tool, (f * (TAP_OPEN / 2 + thick), hc, 0.0))


def tap_seen(h: uc.Hori, scene: pk.Scene, q: np.ndarray, t: Tower, layer: int, s: int) -> int:
    """톡 자세에서 D405 컬러 눈이 FACE_SEEN 넘게 보는 이웃 면 수 (위아래 층의 s 쪽 끝면 여섯, 과녁 층 s 쪽 옆 블록의
    긴 옆면). 시선이 팔·그리퍼·탑에 막히지 않고 화면 안인 점의 몫이다."""
    w = t.across(layer)
    faces = []
    for k in (layer + 1, layer - 1):
        if 1 <= k <= LAYERS:
            for j in (-1, 0, 1):
                faces.append((t.block(k, j) + s * w * BLOCK_L / 2, t.across(k), FACE_GRID))
    long_grid = tuple((a, v) for v in (-7.0, 0.0, 7.0) for a in (-30.0, -15.0, 0.0, 15.0, 30.0))
    faces.append((t.block(layer, s) + s * w * BLOCK_W / 2, t.axis(layer), long_grid))
    color, _right, rot = eyes(h, q)
    m, d = scene.model, scene.data
    d.qpos[:] = q
    mujoco.mj_forward(m, d)
    link5 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "link5")
    geomid = np.zeros(1, dtype=np.int32)
    up = np.asarray(Z, dtype=np.float64)
    count = 0
    for center, across, grid in faces:
        seen = 0
        for a_, v in grid:
            p = (center + across * a_ + up * v + s * w * 1.0) * MM
            vec = p - color
            depth = float(vec @ rot[:, 2])
            inside = (
                depth > 0
                and abs(math.atan2(float(vec @ rot[:, 1]), depth)) <= FOV_HALF[0]
                and abs(math.atan2(float(vec @ rot[:, 0]), depth)) <= FOV_HALF[1]
            )
            hit = mujoco.mj_ray(m, d, color, vec, None, 1, link5, geomid)
            seen += int(inside and not 0 <= hit < 0.999)
        count += int(seen / len(grid) >= FACE_SEEN)
    return count


@dataclass(frozen=True, eq=False)
class Tap:
    """그리퍼 톡 자세 하나 (tap_pose): 출발 자세(끝면 TAP_GAP 앞, TAP_OPEN)의 관절 각과 고른 값."""

    q: np.ndarray
    s: int
    f: int
    tilt_deg: float
    wc: float
    off_center: float  # 닿는 자리가 블록 끝면 가운데에서 떨어진 거리 [mm]
    seen: int  # tap_seen


def taps(sc: Scenes, layer: int, i: int, sign: int) -> list[Tap]:
    """블록 (층, 자리)를 sign 쪽으로 미는 그리퍼 톡 출발 자세 모두: 몸통 쪽 s(먼 옆 블록 쪽은 손가락이 못 닿는다) ×
    미는 손가락 둘 × TAP_TILTS × 닿는 자리 다섯 × IK 해. 출발 자세는 손가락이 끝면에서 TAP_GAP 떨어져 있어 도구까지
    탑과 장면의 닿음 여유(2 mm) 밖이어야 한다. 벌리는 동안은 미는 손가락만 탑 쪽으로 가고, 다른 손가락은 탑 밖으로
    나가며 몸통은 서 있다."""
    # 가운데 블록은 옆에서 보면 과녁이 옆 블록 뒤에 가려, 그리퍼를 벌리며 과녁이 움직였는지 볼 수 없다 (jenga는 팔 톡으로
    # 친다, 2026-12-10). 옆 블록은 과녁의 긴 옆면이 보인다 (tap_seen의 일곱째 면)
    if i == 0:
        return []
    h0 = arm(TAP_OPEN, 0.0)
    s0 = sc.get(h0, ("full", sc.layers), lambda: tower_prims(sc.t, sc.layers))
    out = []
    for s in (1, -1):
        if i == -s:
            continue
        lo = i * BLOCK_W - BLOCK_W / 2 + TAP_EDGE
        hi = i * BLOCK_W + BLOCK_W / 2 - TAP_EDGE
        for tilt_deg in TAP_TILTS:
            tilt = tilt_deg * DEG
            for wc in np.linspace(lo, hi, 5):
                for f in (1, -1):
                    start = tap_pose(sc.t, layer, i, sign, s, f, tilt, float(wc), TAP_GAP)
                    for path in chains(h0, [(s0, start)]):
                        out.append(
                            Tap(
                                path[0],
                                s,
                                f,
                                tilt_deg,
                                float(wc),
                                abs(float(wc) - i * BLOCK_W),
                                tap_seen(h0, s0, path[0], sc.t, layer, s),
                            )
                        )
    return out


def tap_rank(p: Tap) -> tuple[int, float]:
    """톡 고르기: 이웃 면이 많이 보이고, 옆으로 미는 몫(sin 기울기)과 가운데에서 비킨 거리가 작은 것."""
    return (p.seen, -(p.off_center + 25.0 * math.sin(p.tilt_deg * DEG)))


def push_ok(sc: Scenes, layer: int, i: int, sign: int) -> list[np.ndarray] | None:
    """밀기: 쓸 줄(pick_push)의 관절 각. 줄이 없으면 None."""
    p = pick_push(pushes(sc, layer, i, sign))
    return None if p is None else p.path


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
    stack: int  # 처음 쌓기가 되는 블록 수 (LAYERS × 3개 가운데)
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
        f"- 처음 쌓기: {LAYERS * 3}개 가운데 {r.stack}개"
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
# 렌즈 면 가운데가 도구 끝점보다 도구 축을 따라 뒤에 있는 거리 [mm] (parts/camera_mount.py의 받침, 그리퍼의 도구 끝점 높이)
LENS_BEHIND_TCP = gp.H_TCP - cmt.LENS_AHEAD
# 광축이 도구 축과 만나는 곳: 도구 끝점보다 이만큼 앞 [mm]. 2026-12-03 받침(렌즈가 축에서 74 mm, 20° 기울임)에서 약
# 127 mm다 (옛 받침은 35 mm)
AXIS_CROSS = cmt.LENS_AHEAD + cmt.LENS_R / math.tan(math.radians(cmt.TILT)) - gp.H_TCP
# 렌즈에서 보는 점까지 도구 축을 따라 [mm]: 이 차례로 찾는다. 렌즈와 보는 점 사이는 15 ~ 23 cm로 옛 받침에서 찾던 거리
# (15 ~ 19 cm)와 비슷하고, 보는 점은 화면 가운데에서 10° 안쪽이다 (광축은 렌즈에서 도구 축을 따라 약 203 mm에서 축과
# 만난다)
VIEW_DEPTHS = (170.0, 130.0, 220.0)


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


@functools.cache
def _eyes_in_link5() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """링크 5 좌표에서 본 D405의 컬러 눈(왼쪽 센서)과 오른쪽 눈 [m], 카메라 좌표의 방향 (ur_arm.color_frame)."""
    c = ua.Concept()
    color, rot = ua.color_frame(c)
    lens, _ = ua.camera_frame(c)
    x, y, z = cmt.COLOR_ORIGIN
    # 오른쪽 센서는 렌즈 면 가운데를 사이에 두고 컬러 눈의 가로 반대편이다 (두 눈 사이 18 mm)
    return color, lens + rot @ (np.array([x, -y, z]) * MM), rot


def eyes(h: uc.Hori, q: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """자세 q에서 베이스 좌표로 본 D405의 컬러 눈과 오른쪽 눈 [m], 카메라 좌표 (열: 윗면 쪽, 가로(J6 축에서 멀어지는
    쪽), 광축). 사진에 무엇이 보이는지는 컬러 눈으로 따지고, 깊이는 두 눈에 다 보여야 나온다."""
    color, right, rot = _eyes_in_link5()
    t5 = frame_poses(h.robot, q)[5]
    R, p = t5[:3, :3], t5[:3, 3]
    return R @ color + p, R @ right + p, R @ rot


@dataclass(frozen=True)
class FaceView:
    """D405가 블록 끝면을 보는 것: FACE_GRID의 점마다 두 눈에서 점까지의 광선이 팔과 그리퍼(링크 5 밖의 검토 형상)나
    탑에 막히지 않는지. 컬러 눈은 화면(FOV_HALF) 안인 점만 센다."""

    color: float  # 컬러 눈이 보는 몫
    right: float  # 오른쪽 눈이 보는 몫
    center: bool  # 끝면 가운데를 두 눈이 다 보고 화면 안이다
    dist_mm: float  # 컬러 눈에서 끝면 가운데까지

    @property
    def seen(self) -> bool:
        return self.center and self.color >= FACE_SEEN


def face_view(
    h: uc.Hori,
    scene: pk.Scene,
    q: np.ndarray,
    face: np.ndarray,
    normal: np.ndarray,
    across: np.ndarray,
) -> FaceView:
    """자세 q에서 D405가 끝면(가운데 face [mm], 바깥 법선 normal, 가로 방향 across)을 보는 것."""
    color, right, rot = eyes(h, q)
    m, d = scene.model, scene.data
    d.qpos[:] = q
    mujoco.mj_forward(m, d)
    link5 = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "link5")
    geomid = np.zeros(1, dtype=np.int32)

    def clear(eye: np.ndarray, p: np.ndarray) -> bool:
        hit = mujoco.mj_ray(m, d, eye, p - eye, None, 1, link5, geomid)
        return not 0 <= hit < 0.999

    def inside(p: np.ndarray) -> bool:
        v = p - color
        depth = float(v @ rot[:, 2])
        return (
            depth > 0
            and abs(math.atan2(float(v @ rot[:, 1]), depth)) <= FOV_HALF[0]
            and abs(math.atan2(float(v @ rot[:, 0]), depth)) <= FOV_HALF[1]
        )

    up = np.asarray(Z, dtype=np.float64)
    points = [(face + across * a + up * v + normal * 1.0) * MM for a, v in FACE_GRID]
    by_color = [clear(color, p) and inside(p) for p in points]
    by_right = [clear(right, p) for p in points]
    mid = FACE_GRID.index((0.0, 0.0))
    return FaceView(
        float(np.mean(by_color)),
        float(np.mean(by_right)),
        by_color[mid] and by_right[mid],
        float(np.linalg.norm(points[mid] - color)) / MM,
    )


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
    sight: pk.Scene | None = None,
) -> tuple[np.ndarray, float, float] | None:
    """면 위의 점을 D405로 보는 자세 하나: (관절 각, 거리, 시선 각). 손가락은 다 벌려 둔다.

    도구 축을 면 쪽으로 두고, 렌즈에서 그 점까지 도구 축을 따라 VIEW_DEPTHS만큼 떨어진다.
    near를 주면 보는 자세 가운데 J1 ~ J5가 near와 가장 가까운 것을 고르고, 없으면 시선이 면에 가장 곧은 것을 고른다.
    sight를 주면 시선이 가리는지는 그 장면으로 보고, scene으로는 팔이 부딪히는지만 본다 (탑 재기의 덩어리는 팔이 피할
    부피이고 보는 점이 그 안에 있다)."""
    best: tuple[float, np.ndarray, float, float] | None = None
    for group in look_all(h, scene, point, normal, sight):
        for q, dist, inc in group:
            cost = inc if near is None else float(np.abs(q[:5] - near[:5]).max())
            if best is None or cost < best[0]:
                best = (cost, q, dist, inc)
        if near is None and best is not None and best[0] < 30 * DEG:
            return best[1:]
    return None if best is None else best[1:]


def look_all(
    h: uc.Hori,
    scene: pk.Scene,
    point: np.ndarray,
    normal: np.ndarray,
    sight: pk.Scene | None = None,
) -> Iterator[list[tuple[np.ndarray, float, float]]]:
    """면 위의 점을 D405로 보는 자세들 ([`look`]의 후보): 도구 축 방향과 보는 거리마다 찾은 (관절 각, 거리, 시선 각)의
    묶음. sight는 [`look`]과 같다."""
    for a in _directions(normal):
        helper = np.array([0.0, 0.0, 1.0]) if abs(a[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        u = np.cross(helper, a)
        u /= np.linalg.norm(u)
        w = np.cross(a, u)
        for depth in VIEW_DEPTHS:
            tcp = np.asarray(point, float) - a * (depth - LENS_BEHIND_TCP)
            group = []
            for k in range(4):
                x_t = u * math.cos(k * 45 * DEG) + w * math.sin(k * 45 * DEG)
                for q in free(h, scene, flange_pose(tcp, x_t, a, (0.0, gp.H_TCP, 0.0))):
                    seen = sees(h, scene if sight is None else sight, q, point, normal)
                    if seen is not None:
                        group.append((q, *seen))
            yield group


def view_targets(t: Tower, layers: int = LAYERS) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """봐야 할 곳: 네 면의 낮은 층, 가운데 층, 높은 층의 블록 끝면 가운데와 탑 맨 위."""
    out: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for k in (SKIP_LAYERS + 1, SKIP_LAYERS + 2, 8, 9, layers - 2, layers - 1):
        for sign in (1, -1):
            a = sign * t.axis(k)
            out[f"{k}층 {'+' if sign > 0 else '-'} 쪽 끝면"] = (t.block(k, 0) + a * BLOCK_L / 2, a)
    top = t.center + np.array([0.0, 0.0, t.base + BLOCK_T * layers])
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
# 밀 자리마다 카메라 쪽 손가락으로 끝면을 보며 미는 줄 (jenga 0006, 2026-12-05)

PUSH_VIEW_FILE = REPO_ROOT / "build" / "jenga" / "push_view.json"
# 로봇 모듈이 읽는 로봇 모델 파일 (컨트롤러가 쓴다)
MODEL_FILE = REPO_ROOT / "build" / "robot-model.json"
# 로봇 모듈 검사에서 탑과 둘 여유 [mm]: 팔의 부품끼리 두는 여유(로봇 설정의 margin_mm 3 mm에 길 찾기의 덧여유
# 2 mm)와 같다
MODULE_MARGIN = 5.0
# 로봇 모델의 기구학으로 다시 푼 관절 각이 설계 관절 각에서 관절 하나라도 이보다 많이 돌면 다른 IK 해로 넘어간
# 것이다 [°] (재기 2, 2026-12-07: 같은 해는 밀기 자세에서 1.9 ~ 9.3° 달랐다)
BRANCH_DEG = 20.0
PUSH_STEPS = ("30 mm", "닿음", "19 mm", "38 mm")  # push_poses의 자세 이름


def _deg(q: np.ndarray) -> list[float]:
    return [round(math.degrees(float(v)), 3) for v in q]


def _write_model_file() -> None:
    """로봇 모델 파일(MODEL_FILE)을 지금 로봇 설정으로 다시 쓴다 (컨트롤러의 model 명령)."""
    model = ("run", "-q", "-p", "horibot-controller", "--", "model", "--out", str(MODEL_FILE))
    if subprocess.run(["cargo", *model], cwd=REPO_ROOT, check=False).returncode:
        raise RuntimeError("로봇 모델 파일을 쓰지 못했다")


def _flange_m(q: np.ndarray) -> list[list[float]]:
    """설계 기구학(축 기울기 없음)의 관절 각 q [rad]에서 플랜지 자세 (베이스, 4×4, m)."""
    return np.round(rbt.flange_pose(arm(OPEN_PUSH, 0.0).robot, q), 9).tolist()


def _run_check(
    stem: str,
    moves: Sequence[tuple[str, np.ndarray, np.ndarray]],
    extra: Sequence[str],
    fingers: float = OPEN_PUSH,
) -> tuple[dict[str, dict], str]:
    """로봇 모듈 check에 (이름, 시작, 끝) 곧은 길을 플랜지 자세로 묻는다 (시작과 끝이 같으면 그 자리에 서는 물음):
    이름 → 답과 기구학 지문. fingers는 손가락의 열림 폭 [mm]이다."""
    out = PUSH_VIEW_FILE.parent
    queries, answers = out / f"{stem}-queries.json", out / f"{stem}-answers.json"
    body = {"queries": []}
    for name, a, b in moves:
        body["queries"].append(
            {
                "name": name,
                "from": {"flange_m": _flange_m(a), "near_deg": _deg(a)},
                "to": {"flange_m": _flange_m(b), "near_deg": _deg(b)},
            }
        )
    queries.write_text(json.dumps(body, ensure_ascii=False), encoding="utf-8")
    # 지난 답이 남아 있으면 check가 돌지 못해도 그 답을 읽는다: 2026-12-10 밤 도는 로봇 모듈이 실행 파일을 잡고
    # 있어 cargo가 다시 짓지 못했는데(종료 코드 101) 지난 답을 읽어 자세 표가 없는 이름으로 멈췄다
    answers.unlink(missing_ok=True)
    run = subprocess.run(
        [
            *("cargo", "run", "-q", "--release", "-p", "horibot-robot-module", "--", "check"),
            *("--model", str(MODEL_FILE), *extra),
            *("--fingers", f"{fingers:g}", "--queries", str(queries), "--out", str(answers)),
        ],
        cwd=REPO_ROOT,
        check=False,
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    # check는 다 지나면 0, 막힌 물음이 있으면 1(답은 썼다), 돌지 못하면 2다. 그 밖(cargo가 짓지 못함)도 돌지 못한 것이다
    if run.returncode not in (0, 1):
        raise RuntimeError(
            f"로봇 모듈의 check를 돌리지 못했다 (종료 코드 {run.returncode}): {run.stderr.strip()}"
        )
    data = json.loads(answers.read_text(encoding="utf-8"))
    return {a["name"]: a for a in data["answers"]}, data["kinematics_hash"]


def module_check(
    t: Tower,
    named: Sequence[tuple[str, np.ndarray]],
    layers: int = LAYERS,
    inside: Sequence[tuple[str, np.ndarray, np.ndarray]] = (),
    stale: bool = False,
    fingers: float = OPEN_PUSH,
) -> tuple[dict[str, dict], str]:
    """로봇 모듈 check로 되는지: 이름 → 답(ok, distance_mm, what, q_deg)과 로봇 모델의 기구학 지문.

    설계 관절 각은 축 기울기 없는 설계 기구학으로 푼 것이라, 플랜지 자세로 넘겨 로봇 모듈이 로봇 모델의 기구학(보정한
    축 기울기 포함)으로 다시 푼다 (설계 관절 각에 가장 가까운 해, 컨트롤러가 자세로 갈 때와 같다). 실제 팔은 그 관절
    각으로 서므로 q_deg(끝 자세)가 그것이다. 설계 관절 각에서 BRANCH_DEG 넘게 돈 관절이 있으면 다른 해라 막힌 것으로
    본다.
    - named: 그 자세에 선다. 컨트롤러와 같은 형상과 여유(길 찾기의 덧여유 포함)로 layers층 탑 상자 하나(여유
      MODULE_MARGIN)와 견준다. stale이면 탑 상자 대신 탑 재기의 덩어리(STALE_*)다.
    - inside: (이름, 시작, 끝)의 짧은 곧은 길 (미는 줄의 토막). 미는 손가락이 블록 자리에 들어 탑 상자로는 볼 수
      없다. 로봇 자신·책상·벽만 컨트롤러의 여유(덧여유 없이)로 본다: 컨트롤러가 그 길을 막는지다.
    손가락은 fingers [mm] 벌린다 (밀기는 OPEN_PUSH, 그리퍼 톡은 TAP_OPEN). 로봇 모델 파일을 먼저 다시 쓴다."""
    half = stale_half() if stale else t.half
    top = t.base + BLOCK_T * layers + (STALE_ABOVE if stale else 0.0)
    tower = solid(
        Pos(t.x, t.y, 0.0)
        * (Rot(0, 0, math.degrees(t.yaw)) * box(-half, half, -half, half, 0.0, top))
    )
    scene_file = scn.write(
        PUSH_VIEW_FILE.parent / "push-view-scene.json",
        f"젠가 {layers}층 탑" + (" 덩어리 (탑 재기)" if stale else ""),
        [scn.SceneObject("탑", tower, MODULE_MARGIN)],
    )
    _write_model_file()
    stands = [(name, q, q) for name, q in named]
    answers, kinematics_hash = _run_check(
        "push-view", stands, ("--scene", str(scene_file)), fingers
    )
    if inside:
        more, _ = _run_check("push-inside", inside, ("--extra-margin", "0"), fingers)
        answers |= more
    design = {name: (_deg(a), _deg(b)) for name, a, b in [*stands, *inside]}
    for name, a in answers.items():
        if a.get("error"):
            a["what"] = a["error"]
        ends = (a["waypoints_deg"][0], a["waypoints_deg"][-1]) if a["waypoints_deg"] else None
        a["q_deg"] = None if ends is None else ends[1]
        if ends is not None:
            moved = max(
                abs((x - y + 180.0) % 360.0 - 180.0)
                for got, want in zip(ends, design[name], strict=True)
                for x, y in zip(got, want, strict=True)
            )
            if moved > BRANCH_DEG:
                a["ok"] = False
                a["what"] = f"다른 IK 해로 넘어감 (관절이 {moved:.0f}° 돈다)"
    return answers, kinematics_hash


def watch_blockers(sc: Scenes, layer: int, i: int, sign: int) -> str:
    """카메라 쪽 손가락으로 J6 PUSH_J6에 미는 줄이 없는 까닭: 옆마다 그런 해가 처음 없어지는 자세와 그 자세의 해마다의
    까닭 (관절 범위, 부딪힌 쌍, 버팀 토크). 자세마다 해가 있으면 이웃한 자세의 해가 MAX_JUMP 넘게 떨어진 것이다."""
    h = arm(OPEN_PUSH, 0.0)
    scene = sc.get(h, ("slot", layer, i), lambda: tower_prims(sc.t, sc.layers, slot=(layer, i)))
    lower, upper = h.robot.lower.copy(), h.robot.upper
    lower[4] = max(lower[4], J5_LOWER * DEG)
    d = sign * sc.t.axis(layer)
    face = sc.t.block(layer, i) - d * BLOCK_L / 2
    depths = (-STANDOFF, 0.0, PUSH_DEPTH / 2, PUSH_DEPTH)
    out = []
    for side in (1, -1):
        x_t = push_side(sc.t, layer, sign, side)
        first = None
        for k, depth in enumerate(depths):
            axis_point = face + d * depth - x_t * PUSH_TIP_X
            why: set[str] = set()
            for finger in (1, -1):
                T = push_poses(sc.t, layer, i, sign, side, finger)[k]
                for raw in h.ik.solve(T):
                    raw = np.asarray(raw, dtype=np.float64)
                    j6 = (math.degrees(float(raw[5])) + 180.0) % 360.0 - 180.0
                    if abs(j6 - PUSH_J6) > 1.0 or (eyes(h, raw)[0] / MM - axis_point) @ x_t <= 0:
                        continue
                    q = ua.fit_ranges(raw, lower, upper)
                    if q is None:
                        bad = [
                            f"J{n + 1}"
                            for n in range(6)
                            if not any(
                                lower[n] - 1e-9 <= raw[n] + 2 * math.pi * m <= upper[n] + 1e-9
                                for m in (-1, 0, 1)
                            )
                        ]
                        why.add("범위 밖 " + "·".join(bad))
                    elif (hit := blocked(pk.hits(scene, q), ("도구",))) is not None:
                        why.add(f"{hit.a}–{hit.b}")
                    elif h.torque(q)[1:].max() > RATED_MARGIN:
                        why.add("버팀 토크")
                    else:
                        why.add("")
            if "" not in why:
                first = f"{PUSH_STEPS[k]}에서 " + (", ".join(sorted(why)) if why else "IK 해 없음")
                break
        out.append(f"옆 {side:+d}: {first or '자세마다 해는 있으나 잇지 못함'}")
    return "; ".join(out)


def print_push_view(t: Tower, check: bool = True) -> None:
    """밀 자리(SKIP_LAYERS + 1 ~ LAYERS - 1층)마다 카메라 쪽 손가락으로 끝면을 보며 미는 줄(Push.watched)이 있는지.

    줄은 pushes가 검토 형상으로 찾고, 모든 줄을 로봇 모듈 check로 다시 본다 (module_check): 검토 형상은 팔의 부품끼리
    겹칠 때만 막아서, 컨트롤러가 여유 안이라 막는 자세를 지나보낸다. 설계 관절 각은 축 기울기 없는 설계 기구학의
    것이라 로봇 모듈이 로봇 모델의 기구학(보정한 축 기울기)으로 다시 풀어서 본다. 끝면 앞 30 mm 자세는 탑 상자와
    견주고, 30 mm → 닿음 → 19 mm → 38 mm의 토막은 미는 손가락이 블록 자리로 들어가 탑 상자로는 볼 수 없어 탑은 검토
    형상으로 보고 로봇 자신·책상·벽만 컨트롤러의 여유로 본다. 다 지난 줄로 고른 줄(pick_push)과 후보를
    PUSH_VIEW_FILE에 쓴다: 실제로 쓸 미는 줄은 이 파일의 것이다 (push_ok는 검토 형상만 보고 고른다). 줄의 q_deg는
    로봇 모델로 푼 관절 각이고 그 기구학 지문(kinematics_hash)을 같이 쓴다: 보정이 바뀌면 다시 셈한다."""
    sc = Scenes(t)
    keys = [(k, i, s) for k in range(SKIP_LAYERS + 1, LAYERS) for i in (-1, 0, 1) for s in (1, -1)]
    found = {key: pushes(sc, *key) for key in keys}
    named = {f"{k} {i} {s} #{n}": p for (k, i, s), ps in found.items() for n, p in enumerate(ps)}
    answers: dict[str, dict] = {}
    kinematics_hash = None
    if check:
        inside = [
            (f"{name} [{n}]", p.path[n - 1], p.path[n])
            for name, p in named.items()
            for n in range(1, len(p.path))
        ]
        answers, kinematics_hash = module_check(
            t, [(name, p.path[0]) for name, p in named.items()], inside=inside
        )
    verdict: dict[int, dict] = {}
    for name, p in named.items():
        if name not in answers:
            continue
        parts = [answers[name]] + [answers[f"{name} [{n}]"] for n in range(1, len(p.path))]
        bad = next((n for n, a in enumerate(parts) if not a["ok"]), None)
        worst = parts[0] if bad is None else parts[bad]
        where = "30 mm 자세" if not bad else f"{PUSH_STEPS[bad - 1]} → {PUSH_STEPS[bad]}"
        verdict[id(p)] = {
            "ok": bad is None,
            "distance_mm": worst["distance_mm"] if worst["distance_mm"] is not None else -1.0,
            "what": worst["what"] if bad is None else f"{where}: {worst['what']}",
            "q_deg": [a["q_deg"] for a in parts],
        }

    def passes(p: Push) -> bool:
        a = verdict.get(id(p))
        return a is None or bool(a["ok"])

    def tightest(ps: Sequence[Push]) -> str:
        """검사에 걸린 줄 가운데 가장 덜 빠듯한 것의 쌍과 거리."""
        a = verdict[id(max(ps, key=lambda p: verdict[id(p)]["distance_mm"]))]
        return f"{a['what'].split(' (길의')[0]}, {a['distance_mm']:.1f} mm"

    def cell(key: tuple[int, int, int]) -> str:
        ps = found[key]
        if not ps:
            return "밀 줄 없음"
        watched = [p for p in ps if p.watched]
        if not watched:
            return "카메라 쪽 줄 없음"
        if any(passes(p) for p in watched):
            return "됨"
        return f"검사에 걸림 ({tightest(watched)})"

    cells = {key: cell(key) for key in keys}
    picks = {key: pick_push(found[key], passes) for key in keys}
    print(
        f"## 카메라 쪽 손가락으로 끝면을 보며 미는 줄: 탑 ({t.x:.0f}, {t.y:.0f}) mm, 돌림 {t.yaw / DEG:.0f}°, "
        f"{LAYERS}층, J6 {PUSH_J6:+.0f}°" + ("" if check else " (로봇 모듈 검사 없이)")
    )
    print("층 | 자리 -1 | 0 | +1  (+, -는 카메라 쪽으로 되는 미는 쪽)")
    for k in range(SKIP_LAYERS + 1, LAYERS):
        row = []
        for i in (-1, 0, 1):
            ok = "".join("+-"[n] for n, s in enumerate((1, -1)) if cells[(k, i, s)] == "됨")
            pushable = any(found[(k, i, s)] for s in (1, -1))
            row.append(ok or ("없음" if pushable else "밀 줄 없음"))
        print(f"{k:2d} | " + " | ".join(f"{c:9s}" for c in row))
    spots = {(k, i) for k, i, _ in keys}
    pushable = [sp for sp in spots if any(found[(*sp, s)] for s in (1, -1))]
    good = [sp for sp in pushable if any(cells[(*sp, s)] == "됨" for s in (1, -1))]
    both = sorted(sp for sp in good if all(cells[(*sp, s)] == "됨" for s in (1, -1)))
    ways = [key for key in keys if found[key]]
    print(
        f"- 밀 줄이 있는 {len(pushable)}자리 가운데 {len(good)}자리, 미는 쪽으로 {len(ways)}쪽 가운데 "
        f"{sum(cells[key] == '됨' for key in ways)}쪽. 양쪽 다 되는 자리: {both}"
    )
    if check:
        dead = sorted(sp for sp in pushable if all(picks[(*sp, s)] is None for s in (1, -1)))
        print(f"- 로봇 모듈 검사를 지나는 밀 줄이 하나도 없는 자리 (먼 손가락 줄까지): {dead}")
    print("- 안 되는 미는 쪽과 까닭:")
    for key in ways:
        if cells[key] == "됨":
            continue
        k, i, s = key
        why = cells[key] if cells[key] != "카메라 쪽 줄 없음" else watch_blockers(sc, k, i, s)
        if check and picks[key] is None:
            why += f". 밀 줄이 모두 검사에 걸린다 ({tightest(found[key])})"
        print(f"  - {k}층 {i:+d} 미는 쪽 {'+' if s > 0 else '-'}: {why}")
    rows = []
    for key in keys:
        k, i, s = key
        ps = found[key]
        pick = picks[key]
        rows.append(
            {
                "layer": k,
                "i": i,
                "sign": s,
                "result": cells[key],
                "pick": None
                if pick is None
                else {
                    "side": pick.side,
                    "finger": pick.finger,
                    "watched": pick.watched,
                    # 로봇 모델의 기구학으로 푼 관절 각 (검사 없이 셈하면 설계 관절 각)
                    "q_deg": verdict[id(pick)]["q_deg"]
                    if id(pick) in verdict
                    else [_deg(q) for q in pick.path],
                    "design_q_deg": [_deg(q) for q in pick.path],
                    "flange_m": [_flange_m(q) for q in pick.path],
                },
                "candidates": [
                    {
                        "side": p.side,
                        "finger": p.finger,
                        "j6_deg": round(p.j6, 3),
                        "camera_mm": round(p.camera, 1),
                        "face_color": p.view.color,
                        "face_right": p.view.right,
                        "face_center": p.view.center,
                        "face_dist_mm": round(p.view.dist_mm, 1),
                        "load": round(p.load, 3),
                        "watched": p.watched,
                        "module": None
                        if id(p) not in verdict
                        else {key2: verdict[id(p)][key2] for key2 in ("ok", "distance_mm", "what")},
                    }
                    for p in ps
                ],
            }
        )
    PUSH_VIEW_FILE.parent.mkdir(parents=True, exist_ok=True)
    PUSH_VIEW_FILE.write_text(
        json.dumps(
            {
                "tower": [t.x, t.y, math.degrees(t.yaw)],
                "layers": LAYERS,
                "push_j6_deg": PUSH_J6,
                "module_margin_mm": MODULE_MARGIN if check else None,
                "kinematics_hash": kinematics_hash,
                "pushes": rows,
            },
            ensure_ascii=False,
            indent=1,
        ),
        encoding="utf-8",
    )
    print(f"썼다: {PUSH_VIEW_FILE.relative_to(REPO_ROOT)}")


# ------------------------------------------------------------------------------------------------
# 자세 표: 지금 탑에서 하는 밀기·옆에서 잡아 빼기·탑 위에 놓기의 출발 자세 (jenga params/poses.json, 2026-12-09)

_SIGN = {1: "+", -1: "-"}
_INDEX = {-1: "-1", 0: "0", 1: "+1"}


def _segments(name: str, path: Sequence[np.ndarray]) -> list[tuple[str, np.ndarray, np.ndarray]]:
    """줄의 곧은 토막 (이름 [n], 앞 자세, 뒤 자세)."""
    return [(f"{name} [{n}]", path[n - 1], path[n]) for n in range(1, len(path))]


def _passed(answers: dict[str, dict], name: str, path: Sequence[np.ndarray]) -> list[float] | None:
    """로봇 모듈 검사를 다 지났으면 출발 자세의 로봇 모델 관절 각 [°]. 아니면 None."""
    parts = [answers.get(name)] + [answers.get(f"{name} [{n}]") for n in range(1, len(path))]
    if any(a is None or not a["ok"] for a in parts):
        return None
    first = parts[0]
    assert first is not None
    return first["q_deg"]


def export_poses(t: Tower, layers: int, out: Path, tops: Sequence[int] = ()) -> None:
    """jenga 자세 표 (`jenga_msgs.PoseTable`, jenga 0003의 3): layers층 탑에서 하는 동작의 출발 자세를 로봇 모델의
    기구학으로 푼 관절 각으로 쓴다. 이름의 꼴은 jenga `jenga_skills.names`다.

    - 밀기 `jenga/밀기/{층}/{자리}/{쪽}`: SKIP_LAYERS + 1 ~ layers층. 줄은 print_push_view처럼 모든 후보를 로봇 모듈로
      보고 pick_push로 고른다. 출발 자세는 끝면 앞 STANDOFF.
    - 옆에서 잡기 `jenga/잡기/{층}/{자리}/{쪽}/옆{eta}`: 밀 줄이 있는 자리와 쪽마다 도구 축 eta 둘. 출발 자세는 무는
      자리에서 도구 축으로 50 mm 뒤.
    - 탑 위에 놓기 `jenga/놓기/{층}/{자리}/{쪽}/{eta}`: layers + 1층과 layers + 2층 (놓으며 탑이 자란다). 출발 자세는
      놓는 자리 LIFT 위.
    - 그리퍼 톡 `jenga/톡/{층}/{자리}/{쪽}`: 블록마다 taps 가운데 이웃 면이 다섯 넘게 보이는 것을 tap_rank 차례로
      앞 다섯까지 보고, 로봇 모듈을 지난 첫 것. 출발 자세는 손가락이 끝면 TAP_GAP 앞, 열림 TAP_OPEN이다.
    - 맨 위 보기 `jenga/보기/위/{층}`: tops의 층마다. 탑 재기가 장면에 넣는 덩어리(STALE_*)와 견준다.
    - 대기 `jenga/대기`와 집는 자리 보기 `jenga/보기/집는자리`: 실물에서 간 R1 관절 각(READY_DEG, PICK_VIEW_DEG)을 그대로
      둔다 (처음 쌓기, jenga 걸음 3). 처음 쌓기의 놓을 자리는 jenga가 잰 블록에서 셈해 끝점 자세로 가므로 표에 없다.

    검사는 print_push_view와 같다: 출발 자세는 그 동작 때의 탑 상자(여유 MODULE_MARGIN)와, 동작의 곧은 토막은 로봇
    자신·책상·벽만 컨트롤러의 여유로 본다 (손가락이 블록 자리에 들거나 블록을 쥐어 탑 상자로는 볼 수 없다). 설계
    탑은 블록 사이 틈이 없고 층 높이가 BLOCK_T라, 실제 탑과 몇 mm 다르다: 출발 자세는 다가가기 시작하는 곳이고 끝점은
    jenga가 본 블록 자세로 셈한다."""
    sc = Scenes(t, layers)
    poses: dict[str, list[float]] = {}
    report_rows: list[str] = []

    # 밀기와 옆에서 잡기 (layers층 탑)
    stands: list[tuple[str, np.ndarray]] = []
    inside: list[tuple[str, np.ndarray, np.ndarray]] = []
    push_found: dict[tuple[int, int, int], list[Push]] = {}
    grab_found: dict[tuple[int, int, int, int], list[np.ndarray]] = {}
    for k in range(SKIP_LAYERS + 1, layers + 1):
        for i in (-1, 0, 1):
            for s in (1, -1):
                ps = pushes(sc, k, i, s)
                push_found[(k, i, s)] = ps
                for n, p in enumerate(ps):
                    name = f"밀기 {k} {i} {s} #{n}"
                    stands.append((name, p.path[0]))
                    inside.extend(_segments(name, p.path))
                if not ps:
                    continue
                h = arm(OPEN_SIDE, BLOCK_G)
                near = sc.get(
                    h,
                    ("stub", k, i, s),
                    lambda k=k, i=i, s=s: tower_prims(t, layers, stub=(k, i, s * PUSH_DEPTH)),
                )
                gone = sc.get(
                    h, ("slot", k, i), lambda k=k, i=i: tower_prims(t, layers, slot=(k, i))
                )
                for eta in (1, -1):
                    a, b, c = side_grab_poses(t, k, i, s, eta)
                    path = chain(h, [(near, a), (near, b), (gone, c)])
                    if path is None:
                        continue
                    grab_found[(k, i, s, eta)] = path
                    name = f"잡기 {k} {i} {s} {eta}"
                    stands.append((name, path[0]))
                    inside.extend(_segments(name, path))
    answers, kinematics_hash = module_check(t, stands, layers=layers, inside=inside)
    for (k, i, s), ps in push_found.items():
        by_id = {id(p): f"밀기 {k} {i} {s} #{n}" for n, p in enumerate(ps)}

        # jenga의 밀기 솜씨(`jenga_tower.T_block_push`)는 도구 +x 손가락으로 민다: 그 줄(finger 1)만 쓴다. 먼 손가락
        # 줄(finger -1, 카메라 쪽 J6 -90°)은 jenga가 도구 x로 옆을 정할 때 그리퍼 가운데를 블록 반대편으로 셈한다
        # (2026-12-09 리허설: 끝면 앞 고쳐 서기가 "팔이 닿지 않는다"로 막힘)
        def usable(p: Push, by_id: dict[int, str] = by_id) -> bool:
            return p.finger == 1 and _passed(answers, by_id[id(p)], p.path) is not None

        pick = pick_push(ps, usable)
        where = f"{k}층 {i:+d} {_SIGN[s]}"
        if pick is None:
            report_rows.append(
                f"- 밀기 {where}: {'밀 줄 없음' if not ps else '검사를 지난 줄 없음'}"
            )
            continue
        q = _passed(answers, by_id[id(pick)], pick.path)
        assert q is not None
        poses[f"jenga/밀기/{k:02d}/{_INDEX[i]}/{_SIGN[s]}"] = q
        report_rows.append(f"- 밀기 {where}: 됨 ({'카메라 쪽' if pick.watched else '먼'} 손가락)")
        for eta in (1, -1):
            path = grab_found.get((k, i, s, eta))
            q = None if path is None else _passed(answers, f"잡기 {k} {i} {s} {eta}", path)
            if q is not None:
                poses[f"jenga/잡기/{k:02d}/{_INDEX[i]}/{_SIGN[s]}/옆{_SIGN[eta]}"] = q
            report_rows.append(
                f"  - 옆에서 잡기 eta {_SIGN[eta]}: {'됨' if q is not None else '안 됨'}"
            )

    # 그리퍼 톡 `jenga/톡/{층}/{자리}/{쪽}` (2026-12-10, jenga "톡 치고 보기"): 블록마다 이웃 면이 다섯 넘게 보이는
    # 후보를 tap_rank 차례로 앞 다섯까지 로봇 모듈로 보고(그 탑 상자, 여유 MODULE_MARGIN) 지난 첫 것을 쓴다. 없으면 jenga는
    # 그 블록을 팔 톡(밀기 자세)으로 친다
    tap_stands: list[tuple[str, np.ndarray]] = []
    tap_cands: dict[tuple[int, int, int], list[Tap]] = {}
    for k in range(SKIP_LAYERS + 1, layers + 1):
        for i in (-1, 0, 1):
            for s in (1, -1):
                found = sorted(
                    (p for p in taps(sc, k, i, s) if p.seen >= 5), key=tap_rank, reverse=True
                )[:5]
                tap_cands[(k, i, s)] = found
                tap_stands.extend((f"톡 {k} {i} {s} #{n}", p.q) for n, p in enumerate(found))
    tap_got, _ = (
        module_check(t, tap_stands, layers=layers, fingers=TAP_OPEN) if tap_stands else ({}, "")
    )
    for (k, i, s), found in tap_cands.items():
        where = f"{k}층 {i:+d} {_SIGN[s]}"
        passed = [
            (n, p)
            for n, p in enumerate(found)
            if (a := tap_got.get(f"톡 {k} {i} {s} #{n}")) is not None and a["ok"]
        ]
        if not passed:
            report_rows.append(
                f"- 그리퍼 톡 {where}: {'보는 자세 없음' if not found else '검사를 지난 자세 없음'}"
            )
            continue
        n, p = passed[0]
        poses[f"jenga/톡/{k:02d}/{_INDEX[i]}/{_SIGN[s]}"] = tap_got[f"톡 {k} {i} {s} #{n}"]["q_deg"]
        report_rows.append(
            f"- 그리퍼 톡 {where}: 됨 (기울기 {p.tilt_deg:g}°, 가운데에서 {p.off_center:.1f} mm,"
            f" 보이는 이웃 면 {p.seen}/7)"
        )

    # 탑 위에 놓기 (탑이 top층일 때 top + 1층에)
    for top in (layers, layers + 1):
        h = arm(OPEN_SIDE, BLOCK_G)
        scene = sc.get(h, ("full", top), lambda top=top: tower_prims(t, top))
        place_stands: list[tuple[str, np.ndarray]] = []
        place_inside: list[tuple[str, np.ndarray, np.ndarray]] = []
        place_found: dict[tuple[int, int, int], list[np.ndarray]] = {}
        for i in (-1, 0, 1):
            for s in (1, -1):
                for eta in (1, -1):
                    path = chain(h, [(scene, T) for T in top_place_poses(t, top, i, s, eta)])
                    if path is None:
                        continue
                    place_found[(i, s, eta)] = path
                    name = f"놓기 {top + 1} {i} {s} {eta}"
                    place_stands.append((name, path[0]))
                    place_inside.extend(_segments(name, path))
        got, _ = (
            module_check(t, place_stands, layers=top, inside=place_inside)
            if place_stands
            else ({}, "")
        )
        for (i, s, eta), path in place_found.items():
            q = _passed(got, f"놓기 {top + 1} {i} {s} {eta}", path)
            if q is not None:
                poses[f"jenga/놓기/{top + 1:02d}/{_INDEX[i]}/{_SIGN[s]}/{_SIGN[eta]}"] = q
        n_ok = sum(1 for name in poses if name.startswith(f"jenga/놓기/{top + 1:02d}/"))
        report_rows.append(
            f"- 탑 위에 놓기 {top + 1}층: 설계 줄 {len(place_found)}개 가운데 검사를 지난 {n_ok}개"
        )

    # 맨 위를 보는 자세 `jenga/보기/위/{층}` (탑 재기, 2026-12-09): 사람이 쌓은 탑의 자리·방향·높이를 판 맨 앞에 사진으로
    # 잰다. 탑이 n층일 때 맨 위 가운데를 D405로 보는 자세(look)를, 탑 재기가 그때 장면에 넣는 덩어리(STALE_*)와 로봇
    # 모듈로 본다. 시선이 가리는지는 n층 탑으로 본다 (보는 점이 덩어리 안이다)
    h = arm(OPEN_PUSH, 0.0)
    for n in tops:
        scene = scene_of(h, stale_prims(t, n))
        sight = scene_of(h, tower_prims(t, n))
        top = t.center + np.array([0.0, 0.0, t.base + BLOCK_T * n])
        # 후보를 다 모아 한 번에 로봇 모듈로 보고, 시선이 곧은 차례로 TOP_VIEW_CLEAR 넘게 떨어진 첫 자세를 쓴다
        cands = sorted(
            (c for group in look_all(h, scene, top, np.asarray(Z, float), sight) for c in group),
            key=lambda c: c[2],
        )
        named = [(f"위 {n} #{k}", c[0]) for k, c in enumerate(cands)]
        got, _ = module_check(t, named, layers=n, stale=True) if named else ({}, "")
        pick = None
        for k, (_, dist, inc) in enumerate(cands):
            a = got.get(f"위 {n} #{k}")
            if a is not None and a["ok"] and a["distance_mm"] >= TOP_VIEW_CLEAR:
                pick = (a, dist, inc)
                break
        if pick is None:
            report_rows.append(
                f"- 맨 위 보기 {n}층: 후보 {len(cands)}개 가운데 {TOP_VIEW_CLEAR:g} mm 넘게 떨어져 검사를"
                " 지난 것 없음"
            )
            continue
        a, dist, inc = pick
        poses[f"jenga/보기/위/{n:02d}"] = a["q_deg"]
        report_rows.append(
            f"- 맨 위 보기 {n}층: 됨 (거리 {dist * 100:.0f} cm, 시선이 면에서 {inc / DEG:.0f}° 기움,"
            f" 후보 {len(cands)}개, 가장 가까운 것 {a['what']})"
        )

    # 대기와 집는 자리 보기 (jenga 0003의 9의 걸음 3, 처음 쌓기): 12-07·12-08 실물 판에서 R1 도구로 간 관절 각을 그대로
    # 쓴다. module_check는 플랜지 자세로 다시 푸는데, 준비 자세는 J5 0°(손목 특이 자세)라 다른 해로 넘어가 견줄 수 없다
    # (2026-12-09, 109°). 그 자세로 가는 길은 판 중에 로봇 모듈이 장면과 본다
    for name, q in (("jenga/대기", READY_DEG), ("jenga/보기/집는자리", PICK_VIEW_DEG)):
        poses[name] = list(q)
        report_rows.append(f"- {name}: R1 관절 각 그대로")

    commit = subprocess.run(
        ["git", "describe", "--always", "--dirty"],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
        check=False,
    ).stdout.strip()
    table = {
        "made": {
            "commit": commit,
            "command": (
                f"uv run python -m horibot_design.studies.jenga poses {layers} {out} {t.gap:g} "
                f"{t.x:g} {t.y:g} {math.degrees(t.yaw):g}"
                + (f" tops={tops[0]}-{tops[-1]}" if tops else "")
            ),
            "tower": f"{t.x:g} {t.y:g} {math.degrees(t.yaw):g}, 틈 {t.gap:g} mm",
            "kinematics_hash": kinematics_hash,
        },
        "poses_deg": {name: [round(float(v), 3) for v in q] for name, q in sorted(poses.items())},
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(table, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print(
        f"## 자세 표: 탑 ({t.x:.0f}, {t.y:.0f}) mm, 돌림 {math.degrees(t.yaw):.0f}°, {layers}층, 자세 {len(poses)}개"
    )
    print("\n".join(report_rows))
    print(f"썼다: {out}")


# ------------------------------------------------------------------------------------------------
# 재기 2: 탑을 블록 하나하나로 넣은 장면에서 로봇 모듈 검사의 시간과 지나는 여유 (horibot 0046의 11)

BENCH_SCENE = PUSH_VIEW_FILE.parent / "bench-scene.json"
BENCH_MOTIONS = PUSH_VIEW_FILE.parent / "bench-motions.json"
BENCH_OUT = PUSH_VIEW_FILE.parent / "bench.json"
# 젠가 날의 준비 자세 [°] (0050의 10): 동작마다 여기서 그 길의 처음으로 가고 끝에서 여기로 오는 길을 같이 본다
READY_DEG = (-35.0, 20.0, 140.0, 329.0, 0.0, 0.0)
# 집는 자리를 보는 자세 [°]: 12-06 view-plan의 pick-9. 12-07·12-08 실물 판에서 R1 도구가 이 관절 각으로 가서 먼 보기를 했다
# (build/jenga-r1/stack_run.py의 PICK9)
PICK_VIEW_DEG = (-53.021, -1.984, 147.979, 287.793, -101.873, 0.0)
# 집는 자리에 늘어놓은 블록의 가운데 (x, y) [mm]: jenga의 params/jenga.toml [pick](x 100 ~ 240, y -235 ~ -95 mm)과
# jenga_tower.pick_spots(가운데 줄에 길이를 y로 두고 27 mm 간격)로 시뮬레이션이 처음 쌓기를 시작하는 다섯 자리
PICK_ROW = tuple((100.0 + BLOCK_W / 2 + 2.0 + 27.0 * n, -165.0) for n in range(5))


def block_name(layer: int, i: int) -> str:
    """장면에서 탑 블록의 이름."""
    return f"탑 {layer}층 {i:+d}"


def bench_scene(t: Tower) -> Path:
    """재기 2의 장면: LAYERS층 탑의 블록 하나하나와 집는 자리의 블록 (물체마다 여유 MODULE_MARGIN)."""
    turn = Pos(t.x, t.y, 0.0) * Rot(0, 0, t.yaw / DEG)
    objects = [
        scn.SceneObject(
            block_name(k, i),
            solid(turn * (Pos(0, 0, BLOCK_T * (k - 1)) * _block_in_tower(k, i))),
            MODULE_MARGIN,
        )
        for k in range(1, LAYERS + 1)
        for i in (-1, 0, 1)
    ]
    h = BLOCK_L / 2
    for n, (x, y) in enumerate(PICK_ROW):
        shape = solid(box(x - BLOCK_W / 2, x + BLOCK_W / 2, y - h, y + h, 0.0, BLOCK_T))
        objects.append(scn.SceneObject(f"집는 자리 {n + 1}", shape, MODULE_MARGIN))
    name = f"젠가 {LAYERS}층 탑의 블록 {LAYERS * 3}개와 집는 자리 {len(PICK_ROW)}개"
    return scn.write(BENCH_SCENE, name, objects)


def _bench_pose(q: np.ndarray, joint: bool) -> dict:
    """동작의 자세 하나: 설계 기구학(축 기울기 없음)의 관절 각과, 관절 자세가 아니면 그 플랜지 자세 [m]."""
    return {"q_deg": _deg(q), "flange_m": None if joint else _flange_m(q)}


def _motion(
    name: str,
    kind: str,
    fingers: float,
    poses: Sequence[dict],
    touch: Sequence[str] = (),
    line: bool = False,
) -> dict:
    return {
        "name": name,
        "kind": kind,
        "fingers_mm": fingers,
        "touch": list(touch),
        "line": line,
        "poses": list(poses),
    }


def bench_motions(t: Tower) -> list[dict]:
    """재기 2의 동작: 젠가가 탑과 집는 자리 둘레에서 하는 동작(밀기, 옆에서 잡아 빼기, 탑 위에 놓기, 집기)마다 그 길과,
    준비 자세에서 그 길의 처음으로 가는 길과 끝에서 준비 자세로 오는 길(관절 공간의 곧은 길, 종류 "오가기").
    동작의 자세는 플랜지 자세로 주고(이웃한 자세 사이는 손끝 직선), 준비 자세는 관절 자세로 준다: 실제 팔은 컨트롤러가
    보정한 기구학으로 손끝 자세를 푼다. 손가락은 그 동작의 열림 폭이고, 미는·잡는·집는 블록과는 손가락이 닿아도
    된다. 탑 위에 놓을 때 든 블록은 장면에 넣지 않는다 (설계 형상의 틈 검토 print_check와 같다)."""
    sc = Scenes(t)
    ready = _bench_pose(np.radians(READY_DEG), joint=True)
    out: list[dict] = []

    def add(
        kind: str, where: str, fingers: float, path: Sequence[np.ndarray], touch: Sequence[str] = ()
    ) -> None:
        name = f"{kind} {where}"
        poses = [_bench_pose(q, joint=False) for q in path]
        out.append(_motion(f"{name}: 가기", "오가기", fingers, [ready, poses[0]]))
        out.append(_motion(name, kind, fingers, poses, touch, line=True))
        out.append(_motion(f"{name}: 오기", "오가기", fingers, [poses[-1], ready]))

    for k in range(SKIP_LAYERS + 1, LAYERS):
        for i in (-1, 0, 1):
            for s in (1, -1):
                where = f"{k}층 {i:+d} {'+' if s > 0 else '-'}"
                push = pick_push(pushes(sc, k, i, s))
                if push is None:
                    continue
                add("밀기", where, OPEN_PUSH, push.path, [block_name(k, i)])
                grab = side_grab_ok(sc, k, i, s)
                if grab is not None:
                    add("옆에서 잡아 빼기", where, OPEN_SIDE, grab, [block_name(k, i)])
    found = top_place_ok(sc, LAYERS)
    if found is not None:
        i, s, eta = found
        h = arm(OPEN_SIDE, BLOCK_G)
        scene = sc.get(h, ("full", LAYERS), lambda: tower_prims(t, LAYERS))
        path = chain(h, [(scene, T) for T in top_place_poses(t, LAYERS, i, s, eta)])
        if path is not None:
            add("탑 위에 놓기", f"{LAYERS + 1}층 {i:+d}", OPEN_SIDE, path)
    h = arm(OPEN_GROOVE, BLOCK_G)
    scene = sc.get(h, ("full", LAYERS), lambda: tower_prims(t, LAYERS))
    for n, (x, y) in enumerate(PICK_ROW):
        path = chain(h, [(scene, pick_pose(x, y, math.pi / 2, lift)) for lift in (25.0, 0.0)])
        if path is not None:
            add("집기", f"{n + 1}", OPEN_GROOVE, path, [f"집는 자리 {n + 1}"])
    return out


def print_bench(t: Tower) -> None:
    """재기 2를 돌린다: 장면과 동작을 쓰고, 로봇 모델 파일을 다시 쓴 뒤 로봇 모듈의 scene_bench로 잰다. 요약은
    scene_bench가 찍고, 동작마다의 결과는 BENCH_OUT에 쓴다."""
    scene = bench_scene(t)
    motions = bench_motions(t)
    BENCH_MOTIONS.write_text(json.dumps({"motions": motions}, ensure_ascii=False), encoding="utf-8")
    print(
        f"썼다: {scene.relative_to(REPO_ROOT)}, {BENCH_MOTIONS.relative_to(REPO_ROOT)} "
        f"(동작 {len(motions)}개)",
        flush=True,
    )
    _write_model_file()
    speed = read_toml(ROBOT_TOML)["run_loop"]["max_speed_deg_s"]
    bench = ("run", "-q", "--release", "-p", "horibot-robot-module", "--example", "scene_bench")
    subprocess.run(
        [
            *("cargo", *bench, "--"),
            *("--model", str(MODEL_FILE), "--scene", str(scene), "--motions", str(BENCH_MOTIONS)),
            *("--speed-deg-s", f"{speed:g}", "--out", str(BENCH_OUT)),
        ],
        cwd=REPO_ROOT,
        check=True,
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


def _block_in_tower(layer: int, i: int, shift: float = 0.0) -> Compound:
    """탑 좌표계(가운데, 돌림 전)에서 층 바닥에 놓인 블록 (층, 자리)의 설계 형상 (mm). shift는 길이 방향으로 옮긴
    거리다."""
    h = BLOCK_L / 2
    if layer % 2:
        return box(-h + shift, h + shift, BLOCK_W * (i - 0.5), BLOCK_W * (i + 0.5), 0, BLOCK_T)
    return box(-BLOCK_W * (i + 0.5), -BLOCK_W * (i - 0.5), -h + shift, h + shift, 0, BLOCK_T)


def _tower_solids(
    t: Tower,
    layers: int,
    slot: tuple[int, int] | None = None,
    stub: tuple[int, int, float] | None = None,
) -> list[Compound]:
    """tower_prims와 같은 탑을 설계 형상(mm)으로."""
    turn = Pos(t.x, t.y, t.base) * Rot(0, 0, t.yaw / DEG)
    h = BLOCK_L / 2
    one = _block_in_tower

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
        low = t.base + BLOCK_T * (k - 0.5) - gp.HOUSE_HL
        print(
            f"- {k:2d}층: "
            + " | ".join(f"{w or '안 됨':12s}" for w in ways)
            + f" | 옆에서 물 때 그리퍼 몸통 끝(도구 축에서 {gp.HOUSE_HL:.1f})과 책상 사이 {low:.1f} mm"
            + ("" if low >= DESK_GAP else f" (기준 {DESK_GAP:.0f} mm에 못 미친다)")
        )
    print(f"- 뺄 수 있는 블록: {total}개 가운데 {done}개")


# ------------------------------------------------------------------------------------------------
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
OLD_GAUGE_DIAL_D = 57.0  # 다이얼 게이지 Mitutoyo 2046A의 눈금판 지름 (미츠토요 자료)
# 바늘이 닿는 점의 도구 좌표 H (플랜지 면에서): 랙 집 윗면의 평평한 띠(바닥판 윗면 ~ 밑 모서리를 깎기 시작하는 곳)의 가운데
OLD_GAUGE_TOUCH_H = (gp.H_FRONT + gp.H_BOTTOM - gp.TUB_CHAMFER) / 2
# 겨누는 점을 띠 안에서 플랜지 쪽으로 이만큼 옮긴다 [mm]. 2026-12-02 옆 찾기: 띠 가운데를 겨눈 실물 팔은 바늘이 띠의
# 깎은 모서리 쪽 끝에서 1 ~ 3 mm 안에 닿아, 누를 때마다 모서리에 걸치거나 띠 밖으로 빠졌다 (영점과 링크 길이를 맞추기
# 전 팔의 옆 어긋남). 팔을 베이스 −y로 옮기며 닿는 높이를 재니 −3 ~ −9 mm는 평평했다. 4.5 mm 옮기면 두 팔 모양 모두
# 띠 양 끝에서 5 mm 넘게 떨어진다 (5 mm면 모형에서 손목 몸통이 게이지 귀의 여유 10 mm를 0.1 mm 넘는다). 캘리브레이션
# 뒤에는 0으로 되돌려 다시 본다
OLD_GAUGE_AIM_SHIFT = 4.5
OLD_GAUGE_AIM_H = OLD_GAUGE_TOUCH_H - OLD_GAUGE_AIM_SHIFT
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
            "눈금판": cyl_z(OLD_GAUGE_DIAL_D / 2, dial, dial + OLD_GAUGE_DIAL_D, x, y),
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
        tool = (0.0, OLD_GAUGE_AIM_H, zup * gp.HOUSE_HW)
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
    if args[:1] == ["poses"]:
        # poses <층> <파일> [틈 mm] [x mm y mm 돌림 °] [tops=<낮은 층>-<높은 층>]
        rest = [a for a in args[1:] if not a.startswith("tops=")]
        span = next((a.removeprefix("tops=") for a in args[1:] if a.startswith("tops=")), None)
        tops = (
            []
            if span is None
            else list(range(int(span.split("-")[0]), int(span.split("-")[1]) + 1))
        )
        gap = float(rest[2]) if len(rest) > 2 else 0.0
        t = replace(TOWER, gap=gap)
        if len(rest) > 5:
            t = Tower(float(rest[3]), float(rest[4]), float(rest[5]) * DEG, gap)
        export_poses(t, int(rest[0]), Path(rest[1]), tops)
        return
    t = TOWER
    if len(args) >= 4:
        t = Tower(float(args[1]), float(args[2]), float(args[3]) * DEG)
    commands: dict[str, Callable[[], None]] = {
        "at": lambda: report(evaluate(t)),
        "views": lambda: print_views(t),
        "pushview": lambda: print_push_view(t),
        "pick": lambda: print_pick(t),
        "wait": lambda: print_wait(t),
        "budget": lambda: print_budget(t),
        "check": lambda: print_check(t),
        "bench": lambda: print_bench(t),
        "oldgauge": lambda: print_old_gauge(t),
    }
    commands[args[0] if args else "at"]()


if __name__ == "__main__":
    main()
