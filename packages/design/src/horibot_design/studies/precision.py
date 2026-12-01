"""정밀도 재기(0012)의 자리: 옛 게이지 받침에 꽂은 다이얼 게이지, 그 눈금판을 찍는 셀 카메라(게이지 기둥 위)와 팔.

받침의 자리와 팔의 자세(들어옴, 밑, 재기)는 studies/jenga.py의 oldgauge가 정한다. 여기서는 그 둘레에 놓는 것을 본다.

- 다이얼 게이지 Mitutoyo 2046A의 모형: 줄기, 바늘, 눈금판 몸통을 자리에 놓는다. 눈금판은 게이지를 줄기 둘레로 돌려
  카메라 쪽(로봇의 오른쪽, -y)을 보게 꽂는다. 팔은 게이지 왼쪽(+y)에서 들어와 그 쪽은 비어 있어야 한다.
- 셀 카메라: 받침(parts/cell_camera)을 모니터에서 들어 게이지 기둥 위에 끼운다. 기둥은 책상 앞 가장자리에서 게이지
  오른쪽에 서고, 카메라는 좌우 0°, 위아래 0°로 눈금판을 곧게 본다.
- 팔의 설계 형상과 카메라·기둥·클램프 사이의 틈을 재는 자세마다 본다.
- 재는 순서(data/scripts/precision/height.toml)를 만든다: 쉬는 자세에서 떠나 팔 모양 ①과 ②를 10번씩 번갈아 세 묶음씩
  누르고, 묶음 사이에 쉬는 자세에서 식힌다. 누를 때마다 먼 자세에서 들어옴, 밑, 재기로 같은 길을 온다.
- 순서의 길은 로봇 모듈의 길 찾기(crates/robot-module, docs/decisions/0046)가 받침·게이지·기둥·카메라·바늘을 MARGIN
  넘게 비켜 찾는다: 장면 파일을 쓰고 길 찾기를 불러, 답(data/scripts/precision/paths.json)을 레포에 두고 순서 파일을 그
  답의 경유 자세로 만든다. 받침과 기둥을 놓은 뒤에는 캘리퍼스로 잰 두 거리만큼 장면을 옮겨 길을 다시 찾는다. 팔과
  책상, 벽, 팔 자신은 길 찾기와 컨트롤러의 부딪힘 검사가 같은 형상으로 본다 (crates/controller/tests/scripts.rs).

    uv run python -m horibot_design.studies.precision                       # 자리와 자세의 틈
    uv run python -m horibot_design.studies.precision paths [잰 거리 둘]      # 길을 찾고 순서 파일을 쓴다
    uv run python -m horibot_design.studies.precision script                # 찾은 길로 순서 파일만 다시 쓴다

잰 거리 둘은 작업 안내의 캘리퍼스 거리다: 받침에 가까운 책상 옆 끝 → 받침 발 옆면, 받침 발 → 기둥 발 [mm].
"""

from __future__ import annotations

import functools
import json
import math
import subprocess
import sys
from dataclasses import dataclass
from typing import Any

import numpy as np
from build123d import Compound, Location, Pos, Rot

from horibot_design import placement as pl
from horibot_design import scene as sc
from horibot_design.parts import cell_camera as cc
from horibot_design.parts import gripper as gp
from horibot_design.parts import joint_test as jt
from horibot_design.parts.shapes import box, cyl_y, cyl_z, far_apart, solid
from horibot_design.studies import jenga as jg
from horibot_design.studies.packaging import Z
from horibot_design.values import REPO_ROOT

# ---- 다이얼 게이지 Mitutoyo 2046A (미츠토요 자료: 줄기, 바늘, 눈금판 지름은 parts/joint_test.py의 값) ----
DIAL_D = jg.OLD_GAUGE_DIAL_D  # 눈금판(테) 지름 57
DIAL_DEPTH = 22.0  # 몸통 앞뒤 두께 (가정: 사진 어림. 줄기 축이 몸통 가운데에 있다고 본다)
DIAL_FACE_D = 50.0  # 눈금 면 지름 (가정)
DIAL_Z = (
    jg.OLD_GAUGE_CLAMP_TOP + 6.0 + DIAL_D / 2
)  # 눈금판 가운데 높이 (책상 위): oldgauge의 자리 모형과 같다
CAP_D, CAP_H = 6.0, 9.0  # 몸통 위 바늘 머리 (가정)
NEEDLE_D = 4.8  # 바늘 굵기 (가정)
CONTACT_D = 6.0  # 바늘 끝 접촉점 (가정)

# ---- 카메라 ----
# 렌즈 끝에서 눈금판 앞면까지 [mm]: 쉬는 자세에서 J2만 세워 떠날 때(0037) 닫은 손가락과 그리퍼가 기둥에서 8.8 mm
# 남는다 (로봇 모듈의 check. 100 mm면 6.5 mm, 95 mm면 2.4 mm이고 80 ~ 90 mm에서는 손가락이 기둥에 닿는다). 화면에
# 눈금판이 다 들어오고(아래 FOV), 렌즈를 돌려 초점을 맞춘다
WORKING = 105.0
# 카메라가 화면에 담는 반각 [°] (가로, 세로): 판매처는 가로 102°라고 하고 써 본 사람은 75°쯤이라고 해서 좁은 쪽으로 본다.
# 세로는 1280 × 720(16:9) 기준
FOV_HALF = (37.5, math.degrees(math.atan(math.tan(math.radians(37.5)) * 720 / 1280)))
SPOT = 0  # oldgauge의 재는 자리 (둘 다 같은 받침 자리이고 팔 모양만 다르다)


@functools.cache
def spots() -> tuple[jg.OldGaugeSpot, ...]:
    """oldgauge의 재는 자리: 팔 모양 ①(J3 +)과 ②(J3 -). 받침 자리는 같다."""
    out = []
    for _name, edge, s, elbow in jg.OLD_GAUGE_SPOTS:
        spot = jg.old_gauge_spot(jg.TOWER, edge, s, elbow)
        if spot is None:
            raise RuntimeError(f"게이지 자세를 풀지 못했다: {edge} {elbow}")
        out.append(spot)
    return tuple(out)


def gauge_axis() -> tuple[float, float]:
    x, y = spots()[SPOT].axis_xy
    return float(x), float(y)


@functools.cache
def gauge(pressed: float = 0.0) -> dict[str, Compound]:
    """다이얼 게이지 (베이스 좌표, mm). 눈금판은 -y(로봇 오른쪽, 카메라 쪽)를 본다. pressed는 바늘이 눌린 길이다."""
    x, y = gauge_axis()
    top, end = jg.OLD_GAUGE_CLAMP_TOP, jg.OLD_GAUGE_STEM_END
    tip = jg.OLD_GAUGE_TIP + pressed
    half = DIAL_DEPTH / 2
    body = cyl_y(DIAL_D / 2, y - half, y + half, x=x, z=DIAL_Z)
    face = cyl_y(DIAL_FACE_D / 2, y - half - 0.6, y - half + 0.01, x=x, z=DIAL_Z)
    # 긴 바늘(눈금판 가운데에서 위로): 그림용
    hand = box(x - 0.6, x + 0.6, y - half - 1.4, y - half - 0.6, DIAL_Z - 3.0, DIAL_Z + 21.0)
    cap = cyl_z(CAP_D / 2, DIAL_Z + DIAL_D / 2 - 1.0, DIAL_Z + DIAL_D / 2 + CAP_H, x, y)
    return {
        "몸통": solid(body + cap),
        "눈금 면": solid(face),
        "긴 바늘": solid(hand),
        "줄기": cyl_z(jt.GAUGE_STEM_D / 2, end, top + 1.0, x, y),
        "바늘": solid(
            cyl_z(NEEDLE_D / 2, tip + CONTACT_D / 2, end, x, y)
            + cyl_z(CONTACT_D / 2, tip, tip + CONTACT_D, x, y)
        ),
    }


def lens_reach() -> float:
    """좌우 축에서 렌즈 끝까지 [mm] (위아래 0°, 받침 좌표의 -y 쪽)."""
    p = cc.Pose(pan=0.0, tilt=0.0, x=0.0)
    cam = cc.frame_location(p) * cc.camera()
    return -cam.bounding_box().min.Y


@functools.cache
def tower_location() -> Location:
    """게이지 기둥 좌표 → 베이스 좌표. 기둥의 -y(집게 턱 쪽)가 베이스 +y(게이지 쪽)를 본다: z축 둘레 180°."""
    x, y = gauge_axis()
    face_y = y - DIAL_DEPTH / 2
    pan_y = face_y - WORKING - lens_reach()
    return Location(Pos(x, pan_y + cc.PAN_Y, cc.TOWER_H) * Rot(0, 0, 180))


def tower_clamp() -> Compound:
    """기둥 발을 무는 플라스틱 C 클램프 자리 (기둥 좌표, 어림 상자): 위 턱과 책상 가장자리 밖의 등.
    studies/jenga의 옛 받침 클램프 어림과 같은 크기다."""
    px, py = cc.TOWER_CLAMP_PAD
    foot_top = -cc.TOWER_H + cc.TOWER_FOOT_T
    edge = -cc.TOWER_EDGE
    jaw = box(edge - 15.0, px + 15.0, py - 15.0, py + 15.0, foot_top, foot_top + 22.0)
    back = box(edge - 30.0, edge - 15.0, py - 15.0, py + 15.0, -cc.TOWER_H - 60.0, foot_top + 22.0)
    return solid(jaw + back)


@functools.cache
def rig() -> dict[str, Compound]:
    """기둥, 클램프, 기둥 위에 끼운 셀 카메라 받침과 카메라 (베이스 좌표, mm). 카메라는 좌우 0°, 위아래 0°."""
    loc = tower_location()
    angle, _ = cc.back_leg_contact(against=cc.gauge_tower())
    p = cc.Pose(pan=0.0, tilt=0.0, leg=angle, x=0.0)
    head = cc.head_location(p)
    fl = cc.frame_location(p)
    return {
        "기둥": solid(loc * cc.gauge_tower()),
        "클램프": solid(loc * tower_clamp()),
        "집게": solid(loc * cc.seat()),
        "뒤 다리": solid(loc * cc.back_leg(angle)),
        "U자 받침": solid(loc * (head * cc.yoke())),
        "카메라 판": solid(loc * (head * (fl * cc.frame()))),
        "카메라": solid(loc * (head * (fl * cc.camera()))),
    }


def rig_camera_pieces() -> dict[str, Compound]:
    """기둥 위 카메라를 색이 다른 조각으로 (베이스 좌표): 기판, 렌즈, 선 단자."""
    loc = tower_location()
    p = cc.Pose(pan=0.0, tilt=0.0, x=0.0)
    at = loc * (cc.head_location(p) * cc.frame_location(p))
    s = cc.PCB / 2
    pcb = box(-s, s, -s, s, cc.PCB_Z, cc.PCB_Z + cc.PCB_T)
    top = cc.PCB_Z + cc.PCB_T
    seat = cc.LENS_SEAT / 2
    lens = box(-seat, seat, -seat, seat, top, top + cc.LENS_SEAT_H) + cyl_z(
        cc.LENS_D / 2, top + cc.LENS_SEAT_H, top + cc.LENS_SEAT_H + cc.LENS_L
    )
    return {
        "기판": solid(at * pcb),
        "렌즈": solid(at * solid(lens)),
        "선 단자": solid(at * cc.connector()),
    }


def lens_tip() -> np.ndarray:
    """렌즈 끝 가운데 (베이스 좌표, mm)."""
    bb = rig()["카메라"].bounding_box()
    x, _ = gauge_axis()
    return np.array([x, bb.max.Y, DIAL_Z])


@functools.cache
def _arm_parts() -> tuple[pl.ArmPart, ...]:
    """설계 형상의 팔, 손가락은 닫았다 (재는 동안)."""
    return jg._real_parts(0.0)


def arm_gaps(q: np.ndarray, shapes: dict[str, Compound], reach: float = 40.0) -> tuple[float, str]:
    """자세 q에서 팔의 설계 형상(링크 2부터)과 shapes 사이 가장 작은 틈 [mm]과 그 짝 (reach 넘으면 넘음)."""
    name, (d, part) = min(_gaps_each(q, shapes, reach).items(), key=lambda kv: kv[1][0])
    return (d, f"{part} / {name}") if not math.isinf(d) else (math.inf, "")


def _gaps_each(
    q: np.ndarray, shapes: dict[str, Compound], reach: float
) -> dict[str, tuple[float, str]]:
    """shapes의 이름마다 (팔과의 가장 작은 틈 [mm], 그 팔 부품). reach 넘게 떨어지면 (inf, "")."""
    each = {name: (math.inf, "") for name in shapes}
    for part, shape in pl.place(_arm_parts(), q):
        if part.link < 2:
            continue
        for name, s in shapes.items():
            if far_apart(shape, s, reach):
                continue
            d = shape.distance_to(s)
            if d < each[name][0]:
                each[name] = (d, part.name)
    return each


# ---- 받침과 기둥을 놓는 자리 ---------------------------------------------------------------------
PLACE_TOL = 5.0  # 받침 발 옆면을 놓을 띠의 반폭 [mm] (작업 안내의 초록 띠). 놓은 뒤 잰 자리로 길을 다시 찾는다


def bracket_clamp() -> Compound:
    """옛 게이지 받침의 발을 무는 플라스틱 C 클램프 자리 (받침 좌표, 어림 상자): 위 턱과, 책상 가장자리 밖의 등."""
    z0, z1 = jt.GAUGE_CLAMP_FOOT_PAD[1] - 15.0, jt.GAUGE_CLAMP_FOOT_PAD[1] + 15.0
    foot_top = jt.X_DESK + jt.GAUGE_FOOT_T
    jaw = box(
        foot_top, foot_top + 22.0, jt.EDGE_Y - 15.0, jt.GAUGE_CLAMP_FOOT_PAD[0] + 15.0, z0, z1
    )
    back = box(jt.X_DESK - 60.0, foot_top + 22.0, jt.EDGE_Y - 30.0, jt.EDGE_Y - 15.0, z0, z1)
    return solid(jaw + back)


def _feet_y(shape: Compound) -> tuple[float, float]:
    """책상 면 가까이(2 ~ 4 mm)에서 자른 발의 y 범위: 책상 가장자리를 따라 본 발의 옆면 둘 [mm]."""
    bb = (shape & box(100.0, 300.0, -300.0, 300.0, 2.0, 4.0)).bounding_box()
    return bb.min.Y, bb.max.Y


@dataclass(frozen=True)
class Feet:
    """설계 자리의 받침 발과 기둥 발: 책상 가장자리를 따라 본 옆면 둘의 y [mm]."""

    bracket: tuple[float, float]
    tower: tuple[float, float]

    @property
    def to_bracket(self) -> float:
        """캘리퍼스로 잴 거리: 받침에 가까운 책상 옆 끝 → 받침 발 옆면 [mm]."""
        return jg.DESK_Y[1] - self.bracket[1]

    @property
    def to_tower(self) -> float:
        """캘리퍼스로 잴 거리: 받침 발 → 기둥 발 [mm]."""
        return self.bracket[0] - self.tower[1]

    def offsets(self, to_bracket: float, to_tower: float) -> tuple[float, float]:
        """잰 두 거리로 받침 쪽과 기둥 쪽이 설계 자리에서 옮겨진 거리 (y, mm)."""
        bracket_dy = self.to_bracket - to_bracket
        return bracket_dy, bracket_dy + self.to_tower - to_tower


@functools.cache
def feet() -> Feet:
    return Feet(_feet_y(spots()[SPOT].place(jt.gauge_bracket())), _feet_y(rig()["기둥"]))


@functools.cache
def obstacles() -> tuple[dict[str, Compound], Compound]:
    """(받침, 받침 클램프, 게이지(바늘 빼고), 기둥과 클램프와 그 위 카메라 받침, 안 눌린 바늘) (베이스 좌표)."""
    spot = spots()[SPOT]
    g = gauge(0.0)
    shapes = {
        "받침": spot.place(jt.gauge_bracket()),
        "받침 클램프": spot.place(bracket_clamp()),
        "게이지": solid(g["몸통"] + g["줄기"]),
        **{("기둥 클램프" if k == "클램프" else k): v for k, v in rig().items()},
    }
    return shapes, g["바늘"]


# ---- 재는 순서 (0012) -----------------------------------------------------------------------------
SCRIPT_FILE = REPO_ROOT / "data" / "scripts" / "precision" / "height.toml"
# 들어옴에서 먼 자세까지 [mm] (베이스 좌표): 로봇 쪽으로, 게이지에서 먼 쪽으로, 위로. 관절이 15 ~ 18° 움직인다
FAR_SHIFT = np.array([-60.0, 30.0, 90.0])
PRESSES = 10  # 묶음마다 누르는 번수 (0012: 10번마다 식힌다)
# 묶음마다 팔 모양: ①과 ②를 번갈아 모양마다 30번 (시간과 열이 두 모양에 고르게 든다)
BLOCK_SHAPES = (0, 1, 0, 1, 0, 1)
# 누른 채 버티기 [s]: 멈춘 뒤 자리 잡는 동안까지 사진에 담는다 (J4가 지나쳐 선 뒤 5.5초 만에 돌아온 적이 있다, 0042)
HOLD_S = 6.0
COOL_C = 40  # 묶음 사이에 쉬는 자세에서 식힐 온도 [°C] (0012)
SPEED = 50.0  # 순서의 빠르기 [%]: 먼 자세 ↔ 들어옴, 이름 붙은 자세 사이 (실행 루프 한계의 반)
SPEED_NEAR = 25.0  # 들어옴 ↔ 밑, 재기 → 밑
SPEED_PRESS = 10.0  # 밑 → 재기: 바늘을 누르는 마지막 움직임
SPEED_FIRST = 3.0  # 팔 모양마다 처음 누름 (사람이 지켜본다)
FIRST_PAUSE = "바늘 끝이 그리퍼 윗면(랙 집) 가운데 바로 위에 있으면 (다음에 천천히 누른다)"

# ---- 순서의 길 (로봇 모듈의 길 찾기) ----
MARGIN = 5.0  # 길에서 팔과 받침·게이지·기둥·카메라·바늘 사이에 둘 여유 [mm]. 들어옴 → 밑 → 재기는 바늘을 빼고 본다
FINGERS_MM = 0.0  # 길을 찾는 손가락 열림 폭: 순서는 쉬는 자세에서 손가락을 닫고 떠난다
SCENE_FILE = REPO_ROOT / "build" / "scenes" / "precision.json"
MODEL_FILE = REPO_ROOT / "build" / "robot-model.json"
QUERIES_FILE = REPO_ROOT / "build" / "paths" / "precision.json"
PATHS_FILE = REPO_ROOT / "data" / "scripts" / "precision" / "paths.json"
# 받침 쪽 물체 (나머지는 기둥 쪽): 놓은 뒤 잰 자리로 따로 옮긴다
BRACKET_SIDE = ("받침", "받침 클램프", "게이지", "바늘")
# 곧은 길이어야 하는 물음 (바늘을 누르는 길)
PRESS_PATHS = ("들어옴 → 밑", "밑 → 재기")


@functools.cache
def far_poses() -> tuple[np.ndarray, ...]:
    """팔 모양마다 먼 자세 [rad]: 들어옴에서 FAR_SHIFT만큼 옮긴 자리. 도구 방향과 팔꿈치(J3)의 부호가 들어옴과 같고,
    들어옴에 가장 가까운 해다. 누를 때마다 여기서 출발해 같은 길로 온다."""
    h = jg.arm(0.0, 0.0)
    scene = jg.scene_of(h, jg.tower_prims(jg.TOWER, 0))
    out = []
    for (_name, _edge, _s, elbow), spot in zip(jg.OLD_GAUGE_SPOTS, spots(), strict=True):
        F = spot.frame
        d = F[:3, 2]
        touch = np.array([F[0, 3], F[1, 3], jg.OLD_GAUGE_TOOL_H + gp.HOUSE_HW])
        entry = touch - d * 30.0 - jg.UP * 8.0
        q_entry = spot.poses["들어옴"]
        found = None
        for xs in (1, -1):  # old_gauge_spot과 같은 도구 방향을 고른다
            x_t = xs * np.cross(Z, d)
            zup = 1.0 if (-np.cross(d, x_t))[2] > 0 else -1.0
            tool = (0.0, jg.OLD_GAUGE_TOUCH_H, zup * gp.HOUSE_HW)
            same = jg.free(h, scene, jg.flange_pose(entry, x_t, d, tool))
            if not any(float(np.abs(q - q_entry).max()) < 1e-6 for q in same):
                continue
            target = jg.flange_pose(entry + FAR_SHIFT, x_t, d, tool)
            sols = [q for q in jg.free(h, scene, target) if q[2] * elbow > 0]
            if sols:
                found = min(sols, key=lambda q: float(np.abs(q - q_entry).max()))
        if found is None:
            raise RuntimeError(f"먼 자세를 풀지 못했다: 팔꿈치 {elbow}")
        out.append(found)
    return tuple(out)


def _angles(q: np.ndarray) -> str:
    return "{ " + ", ".join(f"j{k + 1} = {math.degrees(a):.2f}" for k, a in enumerate(q)) + " }"


def _deg(q: np.ndarray) -> list[float]:
    return [round(math.degrees(float(v)), 4) for v in q]


def scene_objects(bracket_dy: float = 0.0, tower_dy: float = 0.0) -> list[sc.SceneObject]:
    """길 찾기의 장면: 받침 쪽과 기둥 쪽을 설계 자리에서 책상 가장자리를 따라(y) 옮겨 놓는다 [mm]."""
    shapes, needle = obstacles()
    return [
        sc.SceneObject(
            name, shape, MARGIN, (0.0, bracket_dy if name in BRACKET_SIDE else tower_dy, 0.0)
        )
        for name, shape in {**shapes, "바늘": needle}.items()
    ]


def queries() -> list[dict[str, Any]]:
    """길 찾기에 물을 길. 오가는 두 쪽은 같은 길을 거꾸로 간다. 들어옴 → 밑 → 재기는 바늘을 누르는 곧은 길이다."""
    out: list[dict[str, Any]] = [{"name": "쉬는 자세 → 홈", "from": "rest", "to": "home"}]
    for n, (spot, far) in enumerate(zip(spots(), far_poses(), strict=True)):
        p, tag = spot.poses, "①②"[n]
        entry, below, press = _deg(p["들어옴"]), _deg(p["밑"]), _deg(p["재기"])
        out += [
            {"name": f"{tag} 홈 → 먼 자세", "from": "home", "to": _deg(far)},
            {"name": f"{tag} 먼 자세 → 들어옴", "from": _deg(far), "to": entry},
            {"name": f"{tag} 들어옴 → 밑", "from": entry, "to": below, "ignore": ["바늘"]},
            {"name": f"{tag} 밑 → 재기", "from": below, "to": press, "ignore": ["바늘"]},
        ]
    return out


def find_paths(bracket_dy: float = 0.0, tower_dy: float = 0.0) -> bool:
    """장면을 쓰고 로봇 모듈의 길 찾기로 순서의 길을 찾아 PATHS_FILE에 쓴다. 로봇 모델 파일은 컨트롤러가 레포의 로봇
    설정과 설치 설정으로 다시 쓴다. 모든 길을 찾았으면 참."""

    def cargo(*args: str) -> int:
        return subprocess.run(["cargo", *args], cwd=REPO_ROOT, check=False).returncode

    if cargo("run", "-q", "-p", "horibot-controller", "--", "model", "--out", str(MODEL_FILE)):
        raise RuntimeError("로봇 모델 파일을 쓰지 못했다")
    name = f"정밀도 재기 (받침 {bracket_dy:+.1f} mm, 기둥 {tower_dy:+.1f} mm 옮긴 자리)"
    sc.write(SCENE_FILE, name, scene_objects(bracket_dy, tower_dy))
    QUERIES_FILE.parent.mkdir(parents=True, exist_ok=True)
    QUERIES_FILE.write_text(
        json.dumps({"queries": queries()}, ensure_ascii=False), encoding="utf-8"
    )
    code = cargo(
        *("run", "-q", "--release", "-p", "horibot-robot-module", "--", "path"),
        *("--model", str(MODEL_FILE), "--scene", str(SCENE_FILE)),
        *("--fingers", f"{FINGERS_MM:g}", "--queries", str(QUERIES_FILE), "--out", str(PATHS_FILE)),
    )
    planned.cache_clear()
    if code == 2:
        raise RuntimeError("길 찾기를 돌리지 못했다")
    print(f"썼다: {PATHS_FILE.relative_to(REPO_ROOT).as_posix()}")
    return code == 0


@functools.cache
def planned() -> dict[str, Any]:
    """찾은 길 (PATHS_FILE): 장면 이름과, 물음 이름마다 경유 자세 [rad] (시작과 끝을 넣는다)."""
    data = json.loads(PATHS_FILE.read_text(encoding="utf-8"))
    paths: dict[str, list[np.ndarray]] = {}
    for a in data["answers"]:
        if not a["ok"]:
            raise RuntimeError(f"찾지 못한 길이 있다: {a['name']}: {a['error'] or a['what']}")
        paths[a["name"]] = [np.radians(np.asarray(w, dtype=np.float64)) for w in a["waypoints_deg"]]
    return {"scene": data["scene"], "paths": paths}


def path_problems() -> list[str]:
    """찾은 길이 지금 물음과 맞지 않는 곳: 물음마다 길이 있고, 시작과 끝이 지금 자세와 0.01° 안에서 같고, 누르는 길은
    곧다. 자세나 로봇 설정이 바뀌면 paths를 다시 돌린다."""
    paths = planned()["paths"]
    named = jg.named_poses()
    problems = []
    for q in queries():
        way = paths.get(q["name"])
        if way is None:
            problems.append(f"{q['name']}: 길이 없다")
            continue
        for end, pose in (("시작", q["from"]), ("끝", q["to"])):
            want = named[pose] if isinstance(pose, str) else np.radians(pose)
            got = way[0] if end == "시작" else way[-1]
            if np.degrees(np.abs(got - want)).max() > 0.01:
                problems.append(f"{q['name']}: {end} 자세가 다르다")
        if q["name"].endswith(PRESS_PATHS) and len(way) != 2:
            problems.append(f"{q['name']}: 바늘을 누르는 길이 곧지 않다")
    return problems


def script_text() -> str:
    """재는 순서 (실행 명령의 순서 파일, crates/controller/src/runner.rs). 길은 찾은 길(PATHS_FILE)이다."""
    problems = path_problems()
    if problems:
        raise RuntimeError(
            "찾은 길이 지금 자세와 맞지 않는다 (paths를 다시 돌린다): " + "; ".join(problems)
        )
    found = planned()
    paths: dict[str, list[np.ndarray]] = found["paths"]
    named = jg.named_poses()
    _x, y = gauge_axis()
    lines = [
        "# 정밀도 재기: 높이 반복 정밀도 (docs/decisions/0012)",
        f"# 옛 게이지 받침을 책상 앞 가장자리, 로봇 왼쪽 {y:.0f} mm에 물고, 다이얼 게이지 바늘을 그리퍼 윗면(랙 집)으로",
        "# 5 mm 누른다. 팔 모양 ①(J3 +)과 ②(J3 -)를 10번씩 번갈아 세 묶음씩, 모양마다 30번 누른다. 누를 때마다 먼",
        "# 자세에서 들어옴(재는 자리보다 30 mm 뒤, 8 mm 밑), 밑, 재기로 같은 길을 오고, 재기에서 "
        f"{HOLD_S:g}초 버틴다.",
        "# 셀 카메라가 게이지 기둥 위에서 눈금판을 찍고, 재기 버티기 단계 동안의 사진에서 바늘을 읽는다.",
        f"# 묶음 사이에 쉬는 자세에서 가장 뜨거운 서보가 {COOL_C}°C 아래로 식기를 기다린다. 손가락은 처음에 닫는다.",
        "# 사람은 시작, 처음 누르기 전(팔이 바늘 끝 3 mm 밑에 선다), 끝에 아래팔이 선반에 앉았을 때만 누른다. 움직이거나",
        "# 버티는 동안 B(Enter)를 누르면 그 자리에 서고 순서를 끝낸다.",
        "# 길은 로봇 모듈의 길 찾기가 받침·게이지·기둥·카메라·바늘을 "
        f"{MARGIN:g} mm 넘게 비켜 찾았다 (paths.json, {found['scene']}).",
        "# 쉬는 자세에서는 J2만 세워 떠나고 앉는다 (0037).",
        "# 이 파일은 코드로 만들었다: uv run python -m horibot_design.studies.precision script",
        'name = "정밀도 재기 (높이)"',
        'joints = ["j1", "j2", "j3", "j4", "j5", "j6"]',
        f"speed_percent = {SPEED:g}",
        'start = "rest"',
        "",
    ]

    def step(body: str) -> None:
        lines.extend(["[[steps]]", body])

    def go(name: str, back: bool = False, speed: float | None = None) -> None:
        """찾은 길 하나를 간다 (back이면 거꾸로): 시작 다음의 경유 자세마다 움직이기. 이름 붙은 자세는 이름으로 쓴다."""
        way = paths[name][::-1] if back else paths[name]
        for q in way[1:]:
            label = next((k for k, v in named.items() if float(np.abs(v - q).max()) < 1e-5), None)
            lines.append("[[steps]]")
            lines.append(f'move = "{label}"' if label else f"move = {_angles(q)}")
            if speed is not None:
                lines.append(f"speed_percent = {speed:g}")

    step("grip = 0.0 # 손가락을 닫고 떠난다 (길은 닫은 손가락으로 찾았다)")
    go("쉬는 자세 → 홈")
    pressed = [0, 0]  # 팔 모양마다 누른 번수
    for b, n in enumerate(BLOCK_SHAPES):
        tag = "①②"[n]
        lines.append("")
        lines.append(f"# 묶음 {b + 1}: 팔 모양 {tag} {PRESSES}번")
        go(f"{tag} 홈 → 먼 자세")
        for _ in range(PRESSES):
            first = pressed[n] == 0
            pressed[n] += 1
            lines.append(f"# {tag} {pressed[n]}번째 누름" + (" (처음: 천천히)" if first else ""))
            go(f"{tag} 먼 자세 → 들어옴")
            go(f"{tag} 들어옴 → 밑", speed=SPEED_NEAR)
            if first and sum(pressed) == 1:
                step(f'pause = "{FIRST_PAUSE}"')
            go(f"{tag} 밑 → 재기", speed=SPEED_FIRST if first else SPEED_PRESS)
            step(f"hold_s = {HOLD_S:g}")
            go(f"{tag} 밑 → 재기", back=True, speed=SPEED_NEAR)
            go(f"{tag} 들어옴 → 밑", back=True, speed=SPEED_NEAR)
            go(f"{tag} 먼 자세 → 들어옴", back=True)
        go(f"{tag} 홈 → 먼 자세", back=True)
        lines.append("")
        if b < len(BLOCK_SHAPES) - 1:
            lines.append(
                f"# 식히기: 쉬는 자세에서 가장 뜨거운 서보가 {COOL_C}°C 아래로 식기를 기다린다 (이미 아래면 바로 간다)"
            )
            go("쉬는 자세 → 홈", back=True)
            step(f"cool_c = {COOL_C}")
            go("쉬는 자세 → 홈")
    go("쉬는 자세 → 홈", back=True)
    step('pause = "아래팔이 선반에 앉았으면 (다음에 토크를 끈다)"')
    step("release = true")
    return "\n".join(lines) + "\n"


def write_script() -> None:
    SCRIPT_FILE.parent.mkdir(parents=True, exist_ok=True)
    SCRIPT_FILE.write_text(script_text(), encoding="utf-8", newline="\n")
    print(f"썼다: {SCRIPT_FILE.relative_to(REPO_ROOT).as_posix()}")


def report() -> None:
    x, y = gauge_axis()
    tip = lens_tip()
    face_y = y - DIAL_DEPTH / 2
    dist = face_y - tip[1]
    half_deg = math.degrees(math.atan(DIAL_D / 2 / dist))
    axis_z = cc.TOWER_H + cc.PLATE_T + cc.TILT_Z
    print(
        f"## 게이지 기둥과 셀 카메라: 게이지 줄기 축 ({x:.0f}, {y:.0f}) mm, 눈금판 가운데 높이 {DIAL_Z:.1f} mm"
    )
    loc = tower_location()
    print(
        f"- 기둥 가운데 ({loc.position.X:.1f}, {loc.position.Y - cc.MON_TOP_T / 2:.1f}) mm, 윗면 {cc.TOWER_H:.1f} mm, "
        f"책상 앞 가장자리({jg.DESK_X[1]:.0f})까지 발이 온다: {loc.position.X + cc.TOWER_EDGE:.1f}"
    )
    print(
        f"- 카메라 광축 높이 {axis_z:.1f} mm (눈금판 가운데와 {axis_z - DIAL_Z:+.1f}), 렌즈 끝 y {tip[1]:.1f}, "
        f"눈금판 앞면까지 {dist:.1f} mm"
    )
    print(
        f"- 눈금판 반지름이 보이는 각 {half_deg:.1f}° (카메라 반각 가로 {FOV_HALF[0]:.1f}°, 세로 {FOV_HALF[1]:.1f}°, "
        "좁은 쪽 어림)"
    )
    f = feet()
    print(
        f"- 캘리퍼스로 잴 거리: 책상 옆 끝 ↔ 받침 발 {f.to_bracket:.1f} mm, 받침 발 ↔ 기둥 발 {f.to_tower:.1f} mm"
    )
    shapes = rig()
    for n, spot in enumerate(spots()):
        for pose, q in spot.poses.items():
            d, pair = arm_gaps(q, shapes)
            gap = "40 넘음" if math.isinf(d) else f"{d:.1f} ({pair})"
            print(f"- 팔 모양 {'①②'[n]} {pose}: 팔과 기둥·카메라·클램프 사이 {gap}")


if __name__ == "__main__":
    command = sys.argv[1] if len(sys.argv) > 1 else "report"
    if command == "script":
        write_script()
    elif command == "paths":
        measured = [float(a) for a in sys.argv[2:]]
        if len(measured) not in (0, 2):
            sys.exit(
                "paths에는 잰 거리 둘(책상 옆 끝 ↔ 받침 발, 받침 발 ↔ 기둥 발 [mm])을 주거나 주지 않는다"
            )
        offsets = feet().offsets(*measured) if measured else (0.0, 0.0)
        ok = find_paths(*offsets)
        if ok:
            write_script()
        sys.exit(0 if ok else 1)
    elif command == "report":
        report()
    else:
        sys.exit(f"모르는 명령: {command} (report, paths, script)")
