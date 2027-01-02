"""손목 카메라 캘리브레이션 (docs/decisions/0049-wrist-camera-calibration.md, 0018, 0012): 책상 위 보드를 여러 방향과
거리에서 보는 관절 각, 그 자세를 도는 순서 파일, 풀이를 미리 시험할 설계 값을 낸다.

    uv run python -m horibot_design.studies.calibration plan [거리 m …]   # 기본 0.30 0.375 0.45
    uv run python -m horibot_design.studies.calibration paths            # 자세를 고르고 길을 찾아 순서 파일을 쓴다
    uv run python -m horibot_design.studies.calibration script           # 찾은 길로 순서 파일만 다시 쓴다

build/calibration/plan.json에 쓴다:
- poses: 보드 무늬의 네 귀와 칸 모서리가 모두 사진의 트인 창(그리퍼가 가리지 않는 쪽, 아래 WINDOW) 안에 들고 부딪히지
  않는 자세. J6은 0°이고 손가락 폭은 가림과 상관없다 (아래 가림). 자세마다 사진에 보일 칸 모서리 화소도 남긴다.
- camera_in_link5: 링크 5 좌표에서 본 D405 컬러 그림의 좌표 (왼쪽 센서, OpenCV 축: x 오른쪽, y 아래, z 광축) [m].
- board: 보드 사양과 베이스 좌표에서 본 보드 좌표 (OpenCV ChArUco 보드의 축, 칸 모서리 0번이 (칸, 칸, 0)) [m].
- camera: 렌즈 값 (카메라가 낸 공장 값, 아래 LENS)과 트인 창.
- check_poses: 젠가에서 미는 자세 몇 개 (풀이의 영점 어긋남이 미는 자세의 높이에 얼마나 남는지 본다).
- inputs: 이 계획을 낸 코드와 값의 지문. paths는 지문이 같으면 계획을 다시 셈하지 않는다.

가림 (2026-12-02 첫 판, 기록 records/camera/2026-12-02_112335_d405-view-hori2): 그리퍼의 랙 집이 화면 왼쪽을 x 654화소
(1280 × 720)까지 위에서 아래로 곧게 가린다. 버티기 26개의 사진에서 화소마다 밝기가 바뀌지 않는 곳으로 쟀다. 손가락을
열든 닫든 같고(같은 홈 자세의 두 사진), J6을 돌리면 더 가린다 (설계 형상의 광선, 90°에서 896). 첫 판은 광축을 보드
가운데에 겨눠 보드의 반이 가림 뒤에 있었다. 그래서 보드를 트인 창의 가운데로 겨눈다.

카메라 캘리브레이션 모듈의 preview가 이 파일로 자세마다 사진에 보일 보드와 가림을 그리고(사람이 팔을 움직이기 전에
본다), simulate가 가짜 사진을 만들어 자세 묶음이 J2·J3·J4의 남은 영점 어긋남을 가르는지 본다. 설계 코드는 그 모듈을
부르지 않고 파일로만 잇는다 (0007의 경계).

순서(data/scripts/calibration/wrist-d405.toml, 0049의 재는 날): 사람이 시작을 누르면 쉬는 자세에서 서보가 식었는지 보고
떠나, 찍을 자세를 홈 자세에서 가까운 차례로 돌며 자세마다 버틴다. 홈 자세에서 처음과 보드 뒤에 버티고 쉬는 자세로
돌아간다. 그리퍼는 켜지 않는다 (손가락은 닫힌 채다). 사람은 시작과 끝에만 누른다: 손가락 사진(흰 종이)과 그리퍼 폭
재기(40 mm 상자)는 사람이 중간에 손을 대야 해서 따로 한다. 첫 보드 자세에서는 길게 버틴다: 그동안 PC의 지켜보기
(horibot_camera_calibration.watch)가 사진에서 칸 모서리가 다 보이는지 보고, 아니면 순서를 세운다. 사진을 고를 버티기
단계에는 `# 사진: …` 주석을 단다: 실행 기록(meta.json)에 순서 파일이 그대로 남아, 풀이
(horibot_camera_calibration.wrist)가 거기서 단계마다 무엇을 찍었는지 읽는다.
길은 로봇 모듈의 길 찾기(crates/robot-module, 0046)가 보드를 MARGIN 넘게, 손가락은 어느 폭이든(swept) 비켜 찾는다.
답(data/scripts/calibration/paths.json)을 레포에 두고 순서 파일을 그 경유 자세로 만든다.
"""

from __future__ import annotations

import functools
import hashlib
import itertools
import json
import math
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np

from horibot_design import scene as sc
from horibot_design.parts.shapes import box, solid
from horibot_design.robot import Robot, link_poses
from horibot_design.studies import cameras as cm
from horibot_design.studies import jenga as jg
from horibot_design.studies import packaging as pk
from horibot_design.studies import ur_arm as ua
from horibot_design.values import REPO_ROOT

if TYPE_CHECKING:
    from build123d import Compound

PLAN = REPO_ROOT / "build" / "calibration" / "plan.json"
# 보드 가운데에서 렌즈까지 [m]: 30 cm부터다. 25 cm에서는 보드 무늬(175 × 125 mm)가 455 × 325화소라 트인 창(506 × 600)에
# 세로로 길게 놓일 때만 든다
DISTANCES = (0.30, 0.375, 0.45)
# 보드: 7 × 5칸, 칸 25 mm, 마커 18 mm, DICT_4X4_50, 포맥스 5T에 무광 유포지 (hardware.md)
BOARD = {"cols": 7, "rows": 5, "square_m": 0.025, "marker_m": 0.018, "dictionary": "DICT_4X4_50"}
BOARD_TOP = 0.005  # 책상에서 보드 윗면 [m] (포맥스 5T, 캘리퍼스로 4.91 mm)


@dataclass(frozen=True, eq=False)
class Placement:
    """보드를 놓은 자리: 무늬 가운데 [m]와 보드 좌표의 축 (행렬의 열이 칸 열 x, 칸 행 y, 보드 속 z. 무늬는 -z 쪽을
    본다, board_in_base), 장면 이름과 파일 이름, 같이 놓는 받침 상자들 (이름, 가운데 [mm], 크기 [mm], 상자 좌표의 축:
    행렬의 열이 상자의 x, y, z)."""

    name: str
    center: tuple[float, float, float]
    axes: tuple[tuple[float, float, float], ...]
    scene: str
    stands: tuple[
        tuple[str, tuple[float, ...], tuple[float, ...], tuple[tuple[float, ...], ...]], ...
    ] = ()
    margin: float | None = None  # 길이 보드와 받침을 비킬 거리 [mm]. None이면 MARGIN

    def scene_margin(self) -> float:
        return MARGIN if self.margin is None else self.margin

    def rotation(self) -> np.ndarray:
        return np.asarray(self.axes, dtype=np.float64)

    def outward(self) -> np.ndarray:
        """무늬가 보는 쪽 (보드 밖)."""
        return -self.rotation()[:, 2]

    def scene_file(self) -> Path:
        return REPO_ROOT / "build" / "scenes" / f"{self.scene}.json"


# 셋째·넷째 판과 확인 판의 보드: 책상에 누웠고 긴 쪽(7칸)이 책상 앞뒤(x)를 따른다 (cameras.board_corners_on_desk와 같다)
FLAT = Placement(
    "손목 D405 캘리브레이션 (보드)",
    (cm.CAL_BOARD[0], cm.CAL_BOARD[1], BOARD_TOP),
    ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, -1.0)),
    "calibration",
)
# D405 컬러 1280×720 (0039: 1280×720 5장 모드)의 렌즈 값: hori2의 카메라가 낸 공장 값 (2026-12-02 기록의 meta.json).
# 왜곡 계수는 OpenCV의 것과 같은 뜻이다 (k1, k2, p1, p2, k3: hori2의 librealsense로 확인, 2026-12-02)
IMAGE = (1280, 720)
LENS = {"fx": 649.747, "fy": 648.100, "cx": 632.671, "cy": 359.595}
LENS_COEFFS = (-0.052516, 0.059577, -0.000246, 0.000545, -0.019824)
# 그리퍼가 가리는 화면 왼쪽의 끝 [화소] (잰 값, 위 가림)과 트인 창의 여유 [화소]. 여유는 설계 모형이 보드 모서리의
# 화소를 틀리게 맞힌 크기(첫 판 24자세에서 가운데 17, 가장 큰 36)의 1.5배쯤이다: 영점과 카메라 기울기가 틀린 몫이다
# 새 받침(2026-12-03, 카메라 자리 ③)의 가림 끝은 설계 형상의 광선(J6 0°, 손가락 닫음)으로 본 가장 큰 값 452화소다
# (위아래 끝은 308). 받침을 단 뒤 ±5° 판의 사진(2026-12-03)으로 재니 몸통 끝 307, 손가락 끝 440화소쯤이라 설계 값이
# 12화소 넉넉해 그대로 둔다 (옛 받침에서는 설계 642 ~ 644, 실측 654로 설계가 10화소 작게 봤다)
OCCLUDED_PX = 452.0
WINDOW_MARGIN_PX = 60.0
# 트인 창 (x0, y0, x1, y1) [화소]: 보드 무늬의 네 귀가 다 이 안에 들어야 한다
WINDOW = (
    OCCLUDED_PX + WINDOW_MARGIN_PX,
    WINDOW_MARGIN_PX,
    IMAGE[0] - WINDOW_MARGIN_PX,
    IMAGE[1] - WINDOW_MARGIN_PX,
)
# 보드 가운데를 겨누는 화소 (차례대로 해 보고 처음 되는 것을 쓴다): 트인 곳(가림 끝 ~ 화면 오른쪽 끝)의 가운데, 그리고
# 그 둘레. 가운데로는 팔이 닿지 않거나 보드가 창을 벗어나는 방향 몇이 둘레로 겨누면 된다
AIM_PX = ((866.0, 360.0), (800.0, 360.0), (866.0, 280.0), (866.0, 440.0), (940.0, 360.0))
# 보드 면에서 올려본 각 [°] (곧게 내려다보는 90°는 따로 한 방향)
ELEVATIONS = (75, 65, 50, 40)
# 자세를 찾을 때의 시작 각 [°] (J1 ~ J5, J6은 0°): 홈 자세와 같은 팔 모양(J3 +, J5 +)만. 카메라는 J6 앞에 있어 J6은
# 사진과 상관없다
AIM_SEEDS = tuple(
    itertools.product((-30, 0, 30), (-20, 20, 50), (40, 80, 115), (140, 190), (60, 110))
)
# 풀이를 볼 젠가의 미는 자세 (studies/jenga.py의 대표 동작): (층, 자리, 미는 쪽)
CHECK_PUSHES = ((4, 0, -1), (5, -1, -1), (9, 0, 1), (14, 1, 1))
# 관절마다 혼자 돌리기 (0049 결정 3): (이름표, 돌리는 관절(0부터), 기준 자세 [°] J1 ~ J6). 기준 자세는 새 받침의 트인
# 창에 보드가 들고 그 관절을 넓게 돌릴 수 있는 자리로 골랐다 (2026-12-03 탐색: J1 ~ J3을 5° 격자로, 설치 설정의 벽
# (J1 축 뒤 211 mm)에서 링크 원점과 카메라가 60 mm 넘게 떨어진 자세만. plan()의 부딪힘 검사에는 벽이 없다).
# - J1, J4, J5 ①: ±5° 판의 기준 자세 (J4·J5가 2026-12-02 헐거움 판과 같다).
# - J2·J3: 편 팔(J3 20°)과 접은 팔(J3 110°). 팔 무게가 J2·J3에 거는 몫이 달라, 휨이 있으면 두 비가 다르다.
# - J5 ②: 이음매가 무게로 비틀리면 비의 어긋남은 J5를 돌릴 때 J5에 걸리는 무게 토크가 바뀌는 빠르기(dτ/dθ5)를 따른다
#   (어긋남 = −(dτ/dθ5)/k). ①은 +0.0018 N·m/°다. 보드가 책상에 있어 부호가 반대인 자세는 없다 (J4 15°, J5 9각,
#   J1 ~ J3 5° 격자로 찾았다). 그래서 ②는 그 빠르기가 ①의 22%인 자세(J5 −60° 둘레)다: 비틀림이면 ②의 비가 1에 가깝고,
#   센서 몫이면 J5 각에 따른 꼴로 정해진다. 둘을 더 가르는 것은 여러 방향 사진 사이의 무게 토크 차이다 (0049 결정 2의
#   무게에 비례해 휘는 몫).
PM5_BASE = (20.0, -10.0, 105.0, 150.86, 87.36, 0.0)
SWEEP_BASES: tuple[tuple[str, int, tuple[float, ...]], ...] = (
    ("돌리기 J1", 0, PM5_BASE),
    ("돌리기 J2 편 팔", 1, (35.0, -10.0, 20.0, 225.0, 87.36, 0.0)),
    ("돌리기 J3 편 팔", 2, (35.0, -10.0, 20.0, 225.0, 87.36, 0.0)),
    ("돌리기 J2 접은 팔", 1, (20.0, -20.0, 110.0, 150.0, 87.36, 0.0)),
    ("돌리기 J3 접은 팔", 2, (20.0, -20.0, 110.0, 150.0, 87.36, 0.0)),
    ("돌리기 J4", 3, PM5_BASE),
    ("돌리기 J5 ①", 4, PM5_BASE),
    ("돌리기 J5 ②", 4, (-40.0, 60.0, 35.0, 75.0, -60.0, 0.0)),
)
SWEEP_STEP = 2.5  # 혼자 돌리기의 걸음 [°]
SWEEP_MAX = 30.0  # 기준에서 한쪽으로 이만큼까지만 돌린다 [°]


def views(distances: tuple[float, ...]) -> list[tuple[str, np.ndarray]]:
    """렌즈 자리: 보드 가운데에서 거리마다, 보드 면에서 올려본 각 90°와 ELEVATIONS, 방위 8개. 방위 0°는 렌즈가 보드보다
    로봇에서 먼 쪽(바깥), 180°는 로봇 쪽이다."""
    b = np.array([*cm.CAL_BOARD, BOARD_TOP])
    out = []
    for dist in distances:
        for el, az in [(90, 0), *itertools.product(ELEVATIONS, range(0, 360, 45))]:
            u = np.array(
                [
                    math.cos(math.radians(el)) * math.cos(math.radians(az)),
                    math.cos(math.radians(el)) * math.sin(math.radians(az)),
                    math.sin(math.radians(el)),
                ]
            )
            out.append((f"d{dist * 100:.0f} 올려본 각{el} 방위{az}", b + u * dist))
    return out


def board_in_base(placement: Placement = FLAT) -> np.ndarray:
    """베이스 좌표에서 본 보드 좌표 (4 × 4, m). ChArUco 보드의 축은 x가 칸 열, y가 칸 행, z가 보드 속이다:
    책상에 누운 보드를 위에서 보면 z가 아래를 본다 (FLAT). 가짜 사진과 찍을 자세 고르기만 이 값을 쓴다: 풀이는
    사진에서 처음 값을 낸다."""
    s = BOARD["square_m"]
    R = placement.rotation()
    x_b, y_b = R[:, 0], R[:, 1]
    center = np.asarray(placement.center, dtype=np.float64)
    origin = center - x_b * BOARD["cols"] * s / 2 - y_b * BOARD["rows"] * s / 2
    T = np.eye(4)
    T[:3, :3] = np.column_stack([x_b, y_b, np.cross(x_b, y_b)])
    T[:3, 3] = origin
    return T


def camera_in_link5(c: ua.Concept) -> np.ndarray:
    """링크 5 좌표에서 본 D405의 컬러 그림 좌표 (OpenCV 축, 4 × 4, m). 원점은 왼쪽 센서다 (ur_arm.color_frame). 설계의
    카메라 좌표는 x가 카메라 윗면 쪽이라, 화면 아래(y)는 그 반대, 화면 오른쪽(x)은 y × z = 설계의 y다."""
    origin, rot = ua.color_frame(c)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([rot[:, 1], -rot[:, 0], rot[:, 2]])
    T[:3, 3] = origin
    return T


def arm_shape(robot: Robot, q: np.ndarray) -> tuple[bool, bool, bool]:
    """팔 모양 (어깨, 팔꿈치, 손목): 손목(링크 5 원점)이 J1이 보는 쪽 앞에 있는지, J3 > 0, J5 > 0. 같은 손목 자리를
    잡는 해는 이 셋이 다른 여덟 갈래로 나뉜다 (UR식 팔)."""
    wrist = link_poses(robot, q)[4][:3, 3]
    ahead = float(wrist[0] * math.cos(q[0]) + wrist[1] * math.sin(q[0])) > 0.0
    return ahead, bool(q[2] > 0.0), bool(q[4] > 0.0)


def lens_matrix() -> np.ndarray:
    return np.array([[LENS["fx"], 0.0, LENS["cx"]], [0.0, LENS["fy"], LENS["cy"]], [0.0, 0.0, 1.0]])


def board_points(placement: Placement = FLAT) -> tuple[np.ndarray, np.ndarray]:
    """베이스 좌표에서 본 보드 무늬의 네 귀 (4, 3)와 칸 모서리 (24, 3) [m]. 칸 모서리의 차례는 OpenCV의 번호다."""
    s = BOARD["square_m"]
    cols, rows = BOARD["cols"], BOARD["rows"]
    T = board_in_base(placement)
    outer = np.array([(x * s, y * s, 0.0) for x, y in ((0, 0), (cols, 0), (cols, rows), (0, rows))])
    inner = np.array(
        [((j + 1) * s, (r + 1) * s, 0.0) for r in range(rows - 1) for j in range(cols - 1)]
    )
    return outer @ T[:3, :3].T + T[:3, 3], inner @ T[:3, :3].T + T[:3, 3]


def pixels(
    robot: Robot, X: np.ndarray, q: np.ndarray, points: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """자세 q에서 베이스 좌표의 점들이 사진에 보일 화소 (n, 2)와 카메라에서의 깊이 (n,) [m]. 왜곡은 넣지 않는다
    (화면 가장자리에서 7화소쯤이고 창의 여유가 덮는다)."""
    camera = link_poses(robot, q)[4] @ X
    p = (points - camera[:3, 3]) @ camera[:3, :3]
    K = lens_matrix()
    px = p[:, :2] / p[:, 2:3] * np.array([K[0, 0], K[1, 1]]) + np.array([K[0, 2], K[1, 2]])
    return px, p[:, 2]


def in_window(px: np.ndarray, depth: np.ndarray) -> bool:
    """화소가 모두 트인 창 안이고 카메라 앞인지."""
    x0, y0, x1, y1 = WINDOW
    return bool(
        (depth > 0.05).all()
        and (px[:, 0] >= x0).all()
        and (px[:, 0] <= x1).all()
        and (px[:, 1] >= y0).all()
        and (px[:, 1] <= y1).all()
    )


def sweep_angles(
    robot: Robot, X: np.ndarray, scene: pk.Scene, outer: np.ndarray, base: np.ndarray, j: int
) -> list[float]:
    """기준 자세 base [rad]에서 관절 j를 SWEEP_STEP씩 양쪽으로 돌려, 보드 네 귀가 트인 창에 남고 부딪히지 않으며 관절
    범위 안인 데까지 (SWEEP_MAX 안): 찍을 각 [rad], 오르는 차례."""
    lo_lim, hi_lim = robot.lower[j], robot.upper[j]
    found = [float(base[j])]
    for sign in (-1.0, 1.0):
        k = 1
        while k * SWEEP_STEP <= SWEEP_MAX + 1e-9:
            q = base.copy()
            q[j] = base[j] + sign * math.radians(k * SWEEP_STEP)
            if not lo_lim <= q[j] <= hi_lim:
                break
            px, depth = pixels(robot, X, q, outer)
            if not in_window(px, depth) or pk.collisions(pk.hits(scene, q)):
                break
            found.append(float(q[j]))
            k += 1
    return sorted(found)


def sweeps(robot: Robot, X: np.ndarray, scene: pk.Scene, outer: np.ndarray) -> list[dict]:
    """혼자 돌리기 (SWEEP_BASES): 기준 자세에서 보드가 창에 들지 않거나 부딪히면 멈춘다. 찍을 각이 셋보다 적으면 뺀다."""
    out = []
    for label, j, base_deg in SWEEP_BASES:
        base = np.radians(np.asarray(base_deg, dtype=np.float64))
        px, depth = pixels(robot, X, base, outer)
        if not in_window(px, depth) or pk.collisions(pk.hits(scene, base)):
            raise RuntimeError(f"{label}: 기준 자세에서 보드가 트인 창에 없거나 부딪힌다")
        angles = sweep_angles(robot, X, scene, outer, base, j)
        if len(angles) < 3:
            continue
        out.append({"label": label, "joint": j, "base_rad": base.tolist(), "angles_rad": angles})
    return out


def plan(distances: tuple[float, ...] = DISTANCES) -> dict:
    c = ua.Concept()
    # 손가락은 닫은 채 돈다 (가림과 상관없어 그리퍼를 켜지 않는다). 길은 로봇 모듈이 어느 폭이든 비켜 찾는다
    robot, prims = ua.build(c, ua.gripper(0.0))
    X = camera_in_link5(c)
    scene = pk.build_scene(robot, prims)
    target = np.array([*cm.CAL_BOARD, BOARD_TOP])
    outer, inner = board_points()
    # 광선 검사: 보드 면에서 1 mm 띄운다
    lifted = np.vstack([outer, inner]) + np.array([0.0, 0.0, 0.001])
    home = jg.named_poses()["home"]
    shape = arm_shape(robot, home)
    K = lens_matrix()
    rays = [np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0]) for u, v in AIM_PX]
    grid = [np.radians(np.array([*s, 0.0], float)) for s in AIM_SEEDS]
    poses, missed = [], []
    found: list[np.ndarray] = []  # 앞 방향들에서 고른 해: 이웃 방향의 시작 각으로 먼저 쓴다
    for label, eye in views(distances):
        chosen = None
        why = "관절 범위 안에 같은 팔 모양의 해가 없다"
        seeds = [home, *found[::-1], *grid]
        for ray in rays:
            # 홈 자세와 팔 모양이 같은 해만, 홈 자세에 가까운 것부터 본다 (어깨를 뒤로 넘긴 해와 손목을 뒤집은 해가
            # 섞이면 자세 사이에 J1이 150° 도는 길이 나온다, 2026-12-02)
            candidates = [
                q
                for q in cm.aim_ray(robot, X, eye, target, ray, seeds)
                if arm_shape(robot, q) == shape
            ]
            for q in sorted(candidates, key=lambda q: float(np.abs(q - home).max())):
                if pk.collisions(pk.hits(scene, q)):
                    why = "부딪힌다"
                    continue
                px_outer, depth = pixels(robot, X, q, outer)
                if not in_window(px_outer, depth):
                    why = "보드가 트인 창을 벗어난다"
                    continue
                # 설계 형상의 광선으로도 본다 (그리퍼 말고 팔의 다른 곳이 가리는지). 눈은 카메라 좌표의 원점이다
                camera = link_poses(robot, q)[4] @ X
                if not cm.unblocked(scene, q, camera[:3, 3], lifted, "link5").all():
                    why = "설계 형상이 보드를 가린다"
                    continue
                chosen = q
                break
            if chosen is not None:
                break
        if chosen is None:
            missed.append(f"{label} ({why})")
        else:
            found.append(chosen)
            px, _ = pixels(robot, X, chosen, inner)
            px_outer, _ = pixels(robot, X, chosen, outer)
            poses.append(
                {
                    "label": label,
                    "q_rad": [float(v) for v in chosen],
                    "corners_px": np.round(px, 1).tolist(),
                    "outline_px": np.round(px_outer, 1).tolist(),
                }
            )
    sc_ = jg.Scenes(jg.TOWER)
    checks = []
    for layer, i, sign in CHECK_PUSHES:
        path = jg.push_ok(sc_, layer, i, sign)
        if path is not None:
            checks.append(
                {"label": f"밀기 {layer}층 자리 {i:+d}", "q_rad": [float(v) for v in path[-1]]}
            )
    return {
        "inputs": fingerprint(distances),
        "board": {**BOARD, "board_in_base": board_in_base().tolist()},
        "camera_in_link5": X.tolist(),
        "camera": {
            "width": IMAGE[0],
            "height": IMAGE[1],
            **LENS,
            "coeffs": list(LENS_COEFFS),
            "assumed": False,
            "occluded_px": OCCLUDED_PX,
            "window_px": list(WINDOW),
        },
        "poses": poses,
        "missed": missed,
        "sweeps": sweeps(robot, X, scene, outer),
        "check_poses": checks,
    }


def fingerprint(distances: tuple[float, ...] = DISTANCES) -> str:
    """계획의 입력 지문: 불러온 설계 코드, params/, 로봇 설정과 설치 설정의 내용, 거리. 같으면 계획도 같다."""
    files = {Path(__file__)}  # 명령으로 띄우면 이 파일은 __main__이라 아래 목록에 없다
    for name, module in list(sys.modules.items()):
        source = getattr(module, "__file__", None)
        if name.startswith("horibot_design") and source:
            files.add(Path(source))
    files |= {p for p in (REPO_ROOT / "params").rglob("*") if p.is_file()}
    files |= {REPO_ROOT / "data" / "robot.toml", REPO_ROOT / "data" / "installation.toml"}
    h = hashlib.sha256(repr(tuple(distances)).encode())
    for path in sorted(files):
        h.update(path.name.encode())
        h.update(path.read_bytes())
    return h.hexdigest()[:16]


def plan_cached(distances: tuple[float, ...] = DISTANCES) -> dict:
    """PLAN의 지문이 지금 입력과 같으면 그 계획을, 아니면 다시 셈한 계획을 준다."""
    if PLAN.exists():
        body = json.loads(PLAN.read_text(encoding="utf-8"))
        if body.get("inputs") == fingerprint(distances):
            print(f"{PLAN.relative_to(REPO_ROOT).as_posix()}: 입력이 같아 다시 셈하지 않는다")
            return body
    return plan(distances)


def write_plan(body: dict) -> None:
    PLAN.parent.mkdir(parents=True, exist_ok=True)
    PLAN.write_text(json.dumps(body, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print(
        f"{Path(PLAN).relative_to(REPO_ROOT).as_posix()}: 자세 {len(body['poses'])}개 "
        f"(못 쓴 방향 {len(body['missed'])}개), 미는 자세 {len(body['check_poses'])}개"
    )
    for label in body["missed"]:
        print(f"  - 못 씀: {label}")


# ---- 재는 날의 순서 (0049) ------------------------------------------------------------------------
SCRIPTS = REPO_ROOT / "data" / "scripts" / "calibration"
SCRIPT_FILE = SCRIPTS / "wrist-d405.toml"
PATHS_FILE = SCRIPTS / "paths.json"
SWEEPS_FILE = SCRIPTS / "sweeps.json"  # 혼자 돌리기 (plan의 sweeps): script가 찾은 길과 같이 읽는다
SCENE_FILE = REPO_ROOT / "build" / "scenes" / "calibration.json"
QUERIES_FILE = REPO_ROOT / "build" / "paths" / "calibration.json"
MODEL_FILE = REPO_ROOT / "build" / "robot-model.json"
# 보드 바깥 (x: 책상 앞뒤, y: 책상 폭) [mm]: 200 × 150 mm이고 긴 쪽(칸 7개, 175 mm)이 책상 앞뒤를 따른다 (board_in_base,
# cameras.board_corners_on_desk와 같다. 책상 폭을 따라 두면 이 자리에서 책상 옆 끝을 넘는다). 칸 무늬가 가운데에 있다고
# 본다 (가정, 길 찾기의 여유가 덮는다)
BOARD_OUTER = (200.0, 150.0)  # (x, y) [mm]
# 길에서 팔과 보드 사이에 둘 여유 [mm]: 보드는 팔과 선이 아예 닿지 않아야 한다 (사용자, 2026-12-02). 늘어진 선은
# 모형에 없어 3 cm를 둔다
MARGIN = 30.0
SPEED = 50.0  # 순서의 빠르기 [%] (실행 루프 한계의 반, 정밀도 재기와 같다)
COOL_C = 40  # 떠나기 전에 쉬는 자세에서 가장 뜨거운 서보가 이 온도 [°C] 아래로 식기를 기다린다 (0012와 같다)
# 보드 자세와 홈 자세에서 버티기 [s]: D405 1280×720은 초당 5장이라 20장쯤 받고, 멈춘 뒤 흔들림이 가라앉은 장을 고른다
# (첫 판은 3초였고 버티기 둘에서 모서리가 2화소 흔들렸다)
HOLD_S = 4.0
# 첫 보드 자세의 버티기 [s]: 지켜보기가 사진을 보고 세울지 정할 시간
FIRST_HOLD_S = 10.0
START_PAUSE = "보드를 놓았고 D405 화면 보기와 지켜보기를 띄웠으면 (다음에 쉬는 자세에서 떠난다)"
PHOTO = "# 사진: "  # 사진을 고를 버티기 단계의 주석 머리 (풀이가 실행 기록의 순서에서 읽는다)
FIRST_PATH = "쉬는 자세 → 홈"
BOARD_BACK = "보드 → 홈"
SWEEP = "돌리기"  # 혼자 돌리기의 기준 자세 이름표 앞머리 (0049 결정 3)
SWEEP_JOIN = " + "  # 기준 자세가 같은 돌리기를 한 자리의 이름표로 묶는 사이


def sweep_steps(sweep: dict[str, Any]) -> list[tuple[np.ndarray, str | None]]:
    """혼자 돌리기 하나의 움직임 (기준 자세에서 시작해 기준 자세로 끝난다): (관절 각 [rad], 사진 이름표 또는 None).

    관절 하나를 가장 낮은 각으로 내린 뒤 한 걸음씩 올라가며 찍고(위로), 가장 높은 각에서 한 걸음씩 내려오며 찍는다
    (아래로). 가운데 각은 두 방향에서 다가가 찍혀, 헐거움 몫을 따로 본다. 가장 낮은 각은 내려올 때만, 가장 높은 각은
    올라갈 때만 찍는다 (반대 방향에서 막 와서 섰다)."""
    j = int(sweep["joint"])
    base = np.asarray(sweep["base_rad"], dtype=np.float64)
    angles = [float(a) for a in sweep["angles_rad"]]

    def at(a: float) -> np.ndarray:
        q = base.copy()
        q[j] = a
        return q

    name = sweep["label"]
    out: list[tuple[np.ndarray, str | None]] = [(at(angles[0]), None)]
    for a in angles[1:]:
        out.append((at(a), f"{name} 위로 {math.degrees(a):+.1f}"))
    for a in reversed(angles[:-1]):
        out.append((at(a), f"{name} 아래로 {math.degrees(a):+.1f}"))
    out.append((base, None))
    return out


def board_shape(placement: Placement = FLAT) -> Compound:
    """놓은 보드 (베이스 좌표, mm): 바깥 BOARD_OUTER, 두께는 무늬 면에서 보드 속으로 BOARD_TOP. 누운 보드(FLAT)는
    plan()의 보드 가운데와 윗면 높이다."""
    if placement is FLAT:
        cx, cy = (v * 1e3 for v in cm.CAL_BOARD)
        hx, hy = BOARD_OUTER[0] / 2, BOARD_OUTER[1] / 2
        return box(cx - hx, cx + hx, cy - hy, cy + hy, 0.0, BOARD_TOP * 1e3)
    R = placement.rotation()
    thick = BOARD_TOP * 1e3
    center = np.asarray(placement.center, dtype=np.float64) * 1e3 + R[:, 2] * thick / 2
    return oriented_box(center, (BOARD_OUTER[0], BOARD_OUTER[1], thick), R)


def oriented_box(center: np.ndarray, size: tuple[float, ...], axes: np.ndarray) -> Compound:
    """가운데 [mm], 크기 (x, y, z) [mm], 상자 좌표의 축(행렬의 열이 x, y, z)으로 놓은 상자 (베이스 좌표, mm)."""
    from build123d import Location, Plane

    sx, sy, sz = (float(v) / 2 for v in size)
    plane = Plane(
        origin=tuple(float(v) for v in center),
        x_dir=tuple(float(v) for v in axes[:, 0]),
        z_dir=tuple(float(v) for v in axes[:, 2]),
    )
    return solid(box(-sx, sx, -sy, sy, -sz, sz).moved(Location(plane)))


def tour(poses: list[tuple[str, np.ndarray]], start: np.ndarray) -> list[tuple[str, np.ndarray]]:
    """찍을 자세를 start에서 가까운 차례로: 다음은 가장 많이 도는 관절의 각이 가장 작은 자세 (관절이 같이 서서 움직이는
    시간이 그 관절로 정해진다). 같으면 plan의 차례가 앞인 것."""
    left = list(poses)
    out = []
    here = start
    while left:
        k = min(range(len(left)), key=lambda i: float(np.abs(left[i][1] - here).max()))
        label, q = left.pop(k)
        out.append((label, q))
        here = q
    return out


def _deg(q: np.ndarray) -> list[float]:
    return [round(math.degrees(float(v)), 4) for v in q]


def _angles(q: np.ndarray) -> str:
    return "{ " + ", ".join(f"j{k + 1} = {math.degrees(a):.2f}" for k, a in enumerate(q)) + " }"


def queries(body: dict) -> list[dict[str, Any]]:
    """길 찾기에 물을 길 (차례대로): 쉬는 자세 → 홈, 홈에서 보드 자세를 차례로, 마지막 보드 자세 → 홈. 물음 이름은 가는
    곳이다. 쉬는 자세로 돌아가는 길은 첫 길을 거꾸로 간다."""
    named = jg.named_poses()
    poses = [(p["label"], np.asarray(p["q_rad"], dtype=np.float64)) for p in body["poses"]]
    # 혼자 돌리기는 기준 자세로 간다: 돌리는 동안은 관절 하나만 움직여 길을 묻지 않는다 (순서 시험이 부딪힘을 본다).
    # 기준 자세가 같은 돌리기는 한 번 가서 차례로 한다 (같은 자리로 가는 길은 길이 0이라 길 찾기가 곧은 길로 보지 않는다)
    stops: dict[tuple[float, ...], list[str]] = {}
    for s in body.get("sweeps", []):
        key = tuple(float(v) for v in np.round(np.asarray(s["base_rad"]), 9))
        stops.setdefault(key, []).append(s["label"])
    poses += [(SWEEP_JOIN.join(labels), np.asarray(key)) for key, labels in stops.items()]
    out: list[dict[str, Any]] = [{"name": FIRST_PATH, "from": "rest", "to": "home"}]
    here: str | list[float] = "home"
    for k, (label, q) in enumerate(tour(poses, named["home"]), 1):
        out.append({"name": f"보드 {k:02d} {label}", "from": here, "to": _deg(q)})
        here = _deg(q)
    out.append({"name": BOARD_BACK, "from": here, "to": "home"})
    return out


def _cargo(*args: str) -> int:
    return subprocess.run(["cargo", *args], cwd=REPO_ROOT, check=False).returncode


def _robot_module(
    command: str, queries_file: Path, out: Path, scene_file: Path = SCENE_FILE
) -> int:
    """로봇 모듈의 path나 check를 장면과 로봇 모델 파일로 돌린다 (손가락은 어느 폭이든). 끝 코드 2는 돌리지 못한 것."""
    code = _cargo(
        *("run", "-q", "--release", "-p", "horibot-robot-module", "--", command),
        *("--model", str(MODEL_FILE), "--scene", str(scene_file)),
        *("--fingers", "swept", "--queries", str(queries_file), "--out", str(out)),
    )
    if code == 2:
        raise RuntimeError(f"로봇 모듈의 {command}를 돌리지 못했다")
    return code


def prepare(placement: Placement = FLAT) -> None:
    """로봇 모델 파일(컨트롤러가 레포의 로봇 설정과 설치 설정으로 쓴다)과 장면(보드와 받침)을 쓴다."""
    if _cargo("run", "-q", "-p", "horibot-controller", "--", "model", "--out", str(MODEL_FILE)):
        raise RuntimeError("로봇 모델 파일을 쓰지 못했다")
    margin = placement.scene_margin()
    objects = [sc.SceneObject("보드", board_shape(placement), margin)]
    for name, center, size, axes in placement.stands:
        shape = oriented_box(np.asarray(center), size, np.asarray(axes, dtype=np.float64))
        objects.append(sc.SceneObject(name, shape, margin))
    sc.write(placement.scene_file(), placement.name, objects)


def blocked(body: dict) -> dict[str, str]:
    """찍을 자세 가운데 로봇 모듈의 검사(컨트롤러와 같은 형상: 로봇 자신, 책상, 설치 설정의 벽, 보드)가 막는 것: 이름 →
    까닭. plan()의 설계 검사에는 설치 설정의 안전 평면이 없다 (2026-12-02 d45 올려본 각50 방위180이 벽에 걸렸다)."""
    poses = [
        {
            "name": p["label"],
            "from": _deg(np.asarray(p["q_rad"])),
            "to": _deg(np.asarray(p["q_rad"])),
        }
        for p in body["poses"]
    ]
    asked = QUERIES_FILE.with_name("calibration-poses.json")
    answered = QUERIES_FILE.with_name("calibration-poses-answers.json")
    asked.parent.mkdir(parents=True, exist_ok=True)
    asked.write_text(json.dumps({"queries": poses}, ensure_ascii=False), encoding="utf-8")
    _robot_module("check", asked, answered)
    answers = json.loads(answered.read_text(encoding="utf-8"))["answers"]
    return {a["name"]: a["error"] or a["what"] for a in answers if not a["ok"]}


def find_paths(body: dict) -> bool:
    """로봇 모듈의 길 찾기로 순서의 길을 찾아 PATHS_FILE에 쓴다 (prepare 뒤에). 모든 길을 찾았으면 참."""
    QUERIES_FILE.parent.mkdir(parents=True, exist_ok=True)
    QUERIES_FILE.write_text(
        json.dumps({"queries": queries(body)}, ensure_ascii=False), encoding="utf-8"
    )
    SCRIPTS.mkdir(parents=True, exist_ok=True)
    code = _robot_module("path", QUERIES_FILE, PATHS_FILE)
    planned.cache_clear()
    print(f"썼다: {PATHS_FILE.relative_to(REPO_ROOT).as_posix()}")
    return code == 0


@functools.cache
def planned() -> dict[str, Any]:
    """찾은 길 (PATHS_FILE): 장면 이름과, 물음 이름마다 경유 자세 [rad] (시작과 끝을 넣는다, 물은 차례). 찾지 못한
    길이 있으면 멈춘다."""
    data = json.loads(PATHS_FILE.read_text(encoding="utf-8"))
    paths: dict[str, list[np.ndarray]] = {}
    for a in data["answers"]:
        if not a["ok"]:
            raise RuntimeError(f"찾지 못한 길이 있다: {a['name']}: {a['error'] or a['what']}")
        paths[a["name"]] = [np.radians(np.asarray(w, dtype=np.float64)) for w in a["waypoints_deg"]]
    return {"scene": data["scene"], "paths": paths}


def _boards(paths: dict[str, list[np.ndarray]]) -> list[str]:
    return [n for n in paths if n.startswith("보드 ") and n != BOARD_BACK]


def path_problems() -> list[str]:
    """찾은 길이 순서의 틀과 맞지 않는 곳: 쉬는 자세 → 홈은 쉬는 자세 위를 거쳐 홈으로 가는 정해진 길(0037), 홈에서 보드 자세를
    곧은 길로 이어 홈으로. 이름 붙은 자세는 지금 로봇 설정과 0.01° 안에서 같다. 보드 자세가 지금 plan()과 같은지는
    plan_problems가 본다."""
    paths: dict[str, list[np.ndarray]] = planned()["paths"]
    named = jg.named_poses()
    problems = []

    def near(a: np.ndarray, b: np.ndarray) -> bool:
        return float(np.degrees(np.abs(a - b)).max()) <= 0.01

    for name in (FIRST_PATH, BOARD_BACK):
        if name not in paths:
            problems.append(f"{name}: 길이 없다")
    if problems:
        return problems
    first = paths[FIRST_PATH]
    if not (near(first[0], named["rest"]) and near(first[-1], named["home"])):
        problems.append(f"{FIRST_PATH}: 쉬는 자세에서 홈 자세로 가지 않는다")
    if len(first) != 3 or not near(first[1], named["rest_above"]):
        problems.append(
            f"{FIRST_PATH}: 쉬는 자세 위를 거쳐 홈 자세로 곧게 가는 길이 아니다 (경유 {len(first)})"
        )
    boards = _boards(paths)
    if not boards:
        problems.append("보드 자세가 없다")
    here = named["home"]
    for name in [*boards, BOARD_BACK]:
        if not near(paths[name][0], here):
            problems.append(f"{name}: 앞 길이 끝난 자리에서 시작하지 않는다")
        if len(paths[name]) != 2:
            problems.append(f"{name}: 곧은 길이 아니다 (경유 {len(paths[name])})")
        here = paths[name][-1]
    if not near(here, named["home"]):
        problems.append(f"{BOARD_BACK}: 홈 자세에서 끝나지 않는다")
    return problems


def bent() -> list[str]:
    """찾은 길(PATHS_FILE) 가운데 곧지 않거나 못 찾은 보드 길이 가는 자세의 이름표 (앞에서부터 처음 하나만: 그 자세를
    빼면 뒤의 길이 달라진다). 길은 넓고 단순해야 한다 (사용자, 2026-12-02): 돌아가야 닿는 자세는 쓰지 않는다."""
    data = json.loads(PATHS_FILE.read_text(encoding="utf-8"))
    for a in data["answers"]:
        name = a["name"]
        if not name.startswith("보드 ") or name == BOARD_BACK:
            continue
        if not a["ok"] or len(a["waypoints_deg"]) != 2:
            return [name.split(" ", 2)[2]]
    return []


def plan_problems(body: dict) -> list[str]:
    """찾은 길의 보드 자세가 plan(body)과 같은지 (고른 자세나 차례가 바뀌었으면 paths를 다시 돌린다)."""
    paths: dict[str, list[np.ndarray]] = planned()["paths"]
    want = {q["name"]: q["to"] for q in queries(body)}
    problems = []
    for name, to in want.items():
        if isinstance(to, str):
            continue
        way = paths.get(name)
        if way is None:
            problems.append(f"{name}: 길이 없다")
        elif float(np.abs(np.degrees(way[-1]) - np.asarray(to)).max()) > 0.01:
            problems.append(f"{name}: 자세가 다르다")
    extra = sorted(set(_boards(paths)) - set(want))
    problems += [f"{name}: 지금 고른 자세에 없다" for name in extra]
    return problems


def script_text() -> str:
    """재는 날의 캘리브레이션 순서 (실행 명령의 순서 파일, crates/controller/src/runner.rs). 길은 찾은 길이다."""
    problems = path_problems()
    if problems:
        raise RuntimeError(
            "찾은 길이 순서의 틀과 맞지 않는다 (paths를 다시 돌린다): " + "; ".join(problems)
        )
    found = planned()
    paths: dict[str, list[np.ndarray]] = found["paths"]
    named = jg.named_poses()
    boards = _boards(paths)
    cx, cy = (v * 1e3 for v in cm.CAL_BOARD)
    lines = [
        "# 손목 D405 캘리브레이션 (docs/decisions/0049): 보드 사진과 홈 자세 사진",
        f"# 보드(ChArUco 7 × 5칸)는 가운데가 베이스에서 앞으로 {cx:.0f} mm, 옆으로 {cy:.0f} mm에 오게 책상에 눕힌다.",
        "# 쉬는 자세에서 서보가 식었는지 보고 떠나, 보드를 보는 자세 "
        f"{len(boards)}개를 돌며 {HOLD_S:g}초씩 버틴다 (첫 자세는 {FIRST_HOLD_S:g}초: 지켜보기가 사진을 본다).",
        "# 홈 자세에서 처음과 보드 뒤에 버티고 쉬는 자세로 간다. 그리퍼는 켜지 않는다 (손가락은 닫힌 채다).",
        "# 보드는 화면의 오른쪽(그리퍼가 가리지 않는 쪽)에 다 보여야 한다: PC의 지켜보기가 본다",
        "# (uv run python -m horibot_camera_calibration.watch <D405 기록 폴더>).",
        "# D405 화면 보기(tools/d405_view.py, 1280×720 5장)가 내내 저장하고, 풀이(horibot_camera_calibration.wrist)가",
        f"# '{PHOTO.strip()}' 주석을 단 버티기 단계 동안의 사진을 고른다 (실행 기록에 이 파일이 그대로 남는다).",
        "# 사람은 시작과, 끝에 팔이 쉬는 자리에 앉았을 때만 누른다. 움직이거나 버티는 동안 B(Enter)를 누르면 그 자리에",
        "# 서고 순서를 끝낸다.",
        "# 길은 로봇 모듈의 길 찾기가 보드를 "
        f"{MARGIN:g} mm 넘게, 손가락은 어느 폭이든 비켜 찾았다 (paths.json, {found['scene']}).",
        "# 쉬는 자세에서는 J2만 세워 떠나고 앉는다 (0037).",
        "# 이 파일은 코드로 만들었다: uv run python -m horibot_design.studies.calibration script",
        'name = "손목 D405 캘리브레이션"',
        'joints = ["j1", "j2", "j3", "j4", "j5", "j6"]',
        f"speed_percent = {SPEED:g}",
        'start = "rest"',
        "",
    ]

    def step(body: str) -> None:
        lines.extend(["[[steps]]", body])

    def go(name: str, back: bool = False) -> None:
        """찾은 길 하나를 간다 (back이면 거꾸로): 시작 다음의 경유 자세마다 움직이기. 이름 붙은 자세는 이름으로 쓴다."""
        way = paths[name][::-1] if back else paths[name]
        for q in way[1:]:
            label = next((k for k, v in named.items() if float(np.abs(v - q).max()) < 1e-5), None)
            step(f'move = "{label}"' if label else f"move = {_angles(q)}")

    def photo(seconds: float, what: str) -> None:
        step(f"hold_s = {seconds:g} {PHOTO}{what}")

    step(f'pause = "{START_PAUSE}"')
    step(
        f"cool_c = {COOL_C} # 가장 뜨거운 서보가 {COOL_C}°C 아래로 식기를 기다린다 (이미 아래면 바로 간다)"
    )
    go(FIRST_PATH)
    photo(HOLD_S, "홈 처음")
    lines.append("")
    by_label = (
        {s["label"]: s for s in json.loads(SWEEPS_FILE.read_text(encoding="utf-8"))}
        if SWEEPS_FILE.exists()
        else {}
    )
    lines.append(
        f"# 보드 자세 {len(boards)}개 (홈 자세에서 가까운 차례). '{SWEEP}'은 관절 하나만 {SWEEP_STEP:g}°씩 올리며 찍고 "
        "내리며 다시 찍는다 (0049 결정 3)"
    )
    for k, name in enumerate(boards):
        go(name)
        group = [by_label[s] for s in name.split(" ", 2)[2].split(SWEEP_JOIN) if s in by_label]
        if not group:
            photo(FIRST_HOLD_S if k == 0 else HOLD_S, name)
            continue
        if k == 0:
            photo(FIRST_HOLD_S, f"{name} 기준")
        for sweep in group:
            for q, what in sweep_steps(sweep):
                step(f"move = {_angles(q)}")
                if what is not None:
                    photo(HOLD_S, f"보드 {what}")
    go(BOARD_BACK)
    photo(HOLD_S, "홈 보드 뒤")
    # 손가락 사진(흰 종이)과 그리퍼 폭(40 mm 상자)은 사람이 중간에 손을 대야 해서 이 순서에 없다: 사람은 시작과
    # 끝에만 누른다 (사용자, 2026-12-02). 따로 순서를 만들 때 자세와 길을 같이 정한다
    lines.append("")
    go(FIRST_PATH, back=True)
    step('pause = "팔이 쉬는 자리에 앉았으면 (다음에 토크를 끈다)"')
    step("release = true")
    return "\n".join(lines) + "\n"


def write_script() -> None:
    SCRIPT_FILE.parent.mkdir(parents=True, exist_ok=True)
    SCRIPT_FILE.write_text(script_text(), encoding="utf-8", newline="\n")
    print(f"썼다: {SCRIPT_FILE.relative_to(REPO_ROOT).as_posix()}")


def main(argv: list[str]) -> int:
    command = argv[0] if argv else ""
    if command == "plan":
        write_plan(plan(tuple(float(v) for v in argv[1:]) or DISTANCES))
        return 0
    if command == "paths":
        body = plan_cached()
        prepare()
        bad = blocked(body)
        body["poses"] = [p for p in body["poses"] if p["label"] not in bad]
        body["missed"] += [f"{label} (로봇 모듈의 검사: {why})" for label, why in bad.items()]
        # 곧은 길로 못 가는 자세는 빼고 다시 찾는다 (남은 자세의 차례가 바뀌어 길도 바뀐다)
        for _ in range(6):
            write_plan(body)
            found_all = find_paths(body)
            dropped = bent()
            if not dropped:
                break
            labels = {s for label in dropped for s in label.split(SWEEP_JOIN)}
            body["poses"] = [p for p in body["poses"] if p["label"] not in labels]
            body["sweeps"] = [s for s in body.get("sweeps", []) if s["label"] not in labels]
            body["missed"] += [f"{label} (곧은 길로 못 간다)" for label in sorted(labels)]
        else:
            return 1
        if not found_all:
            return 1
        kept = {
            label
            for n in _boards(planned()["paths"])
            for label in n.split(" ", 2)[2].split(SWEEP_JOIN)
        }
        SWEEPS_FILE.write_text(
            json.dumps(
                [s for s in body.get("sweeps", []) if s["label"] in kept],
                ensure_ascii=False,
                indent=1,
            )
            + "\n",
            encoding="utf-8",
        )
        write_script()
        return 0
    if command == "script":
        write_script()
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
