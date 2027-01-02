"""정밀도 재기(0012)의 자리: 옛 게이지 받침에 꽂은 다이얼 게이지, 그 눈금판을 찍는 셀 카메라(게이지 기둥 위)와 팔.

받침의 자리와 팔의 자세(들어옴, 밑, 재기)는 studies/jenga.py의 oldgauge가 정한다. 여기서는 그 둘레에 놓는 것을 본다.

- 다이얼 게이지 Mitutoyo 2046A의 모형: 줄기, 바늘, 눈금판 몸통을 자리에 놓는다. 눈금판은 게이지를 줄기 둘레로 돌려
  카메라 쪽(로봇의 오른쪽, -y)을 보게 꽂는다. 팔은 게이지 왼쪽(+y)에서 들어와 그 쪽은 비어 있어야 한다.
- 셀 카메라: 받침(parts/cell_camera)을 모니터에서 들어 게이지 기둥 위에 끼운다. 기둥은 책상 앞 가장자리의 오른쪽 끝
  (-y)에 서고(발 바깥 옆면이 책상 끝에서 TOWER_EDGE_GAP), 카메라는 좌우 0°, 위아래 0°로 눈금판을 30 cm쯤에서 곧게
  본다. 쉬는 자세의 손은 받침과 기둥 사이에 있다: 처음에는 기둥을 손 바로 앞(카메라 ↔ 눈금판 105 mm)에 뒀더니 쉬는
  자세에서 떠나는 길이 기둥을 돌아 나가야 했다 (2026-12-02).
- 팔의 설계 형상과 카메라·기둥·클램프 사이의 틈을 재는 자세마다 본다.
- 재는 순서(data/scripts/precision/height.toml)를 만든다: 쉬는 자세에서 떠나 팔 모양 ①과 ②를 10번씩 한 묶음씩
  누르고, 묶음 사이에 쉬는 자세에서 식힌다. 누를 때마다 먼 자세에서 들어옴, 밑, 재기로 같은 길을 온다.
- 순서의 길은 넓고 단순하게 간다 (사용자, 2026-12-02: 늘어진 서보 선과 D405 선은 모형에 없다). 길은 둘로 나뉜다:
  - 옮겨 가는 길 (쉬는 자세 → 대기 자세 → 먼 자세): 받침·게이지·기둥·카메라·바늘에서 TRANSIT_MARGIN(30 mm) 넘게
    떨어진 곧은 길만 쓴다. 쉬는 자세에서는 쉬는 자세 위를 거쳐(0037) 대기 자세로 곧게 간다. 대기 자세는 홈 자세에서 J1만
    돌린 자세다: 홈 자세는 손목 1이 게이지 몸통에서 29 mm다.
  - 다가가는 구간 (먼 자세 → 들어옴 → 밑 → 재기): 바늘을 누르러 가는 길이라 3 cm를 둘 수 없다. MARGIN(5 mm, 사진으로
    어림한 게이지 몸통과 귀는 10 mm)으로 보고 느리게 간다.
  로봇 모듈의 길 찾기(crates/robot-module, docs/decisions/0046)에 장면 파일 둘(여유가 다르다)로 물어, 답
  (data/scripts/precision/paths.json)을 레포에 두고 순서 파일을 그 답의 경유 자세로 만든다. 받침과 기둥을 놓은 뒤에는
  캘리퍼스로 잰 두 거리만큼 장면을 옮겨 길을 다시 찾는다. 팔과 책상, 벽, 팔 자신은 길 찾기와 컨트롤러의 부딪힘 검사가
  같은 형상으로 본다 (crates/controller/tests/scripts.rs).

    uv run python -m horibot_design.studies.precision                       # 자리와 자세의 틈
    uv run python -m horibot_design.studies.precision paths [잰 거리 둘]      # 길을 찾고 순서 파일을 쓴다
    uv run python -m horibot_design.studies.precision script                # 찾은 길로 순서 파일만 다시 쓴다

재기 자세는 실물에서 가르친 자세를 쓴다 (data/scripts/precision/taught.json, tools/dial_teach.py가 쓴다): 2026-12-02 첫
판은 계산한 재기 자세에서 재는 면이 바늘 끝보다 8 mm쯤 낮아 닿지 못했다. 파일이 없거나 쓸 수 없으면(시험용, 멈춘
가르치기, 다른 자리에서 가르친 것, 계획한 재기 자세에서 너무 먼 것) 계산한 자세를 쓰고 까닭을 알린다 (taught).

잰 거리 둘은 캘리퍼스 거리다: 받침에 가까운 책상 옆 끝(+y) → 받침 발 옆면, 기둥에 가까운 책상 옆 끝(-y) → 기둥 발
바깥 옆면 [mm].
"""

from __future__ import annotations

import functools
import json
import math
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from build123d import Compound, Location, Pos, Rot

from horibot_design import placement as pl
from horibot_design import scene as sc
from horibot_design.parts import cell_camera as cc
from horibot_design.parts import gripper as gp
from horibot_design.parts import joint_test as jt
from horibot_design.parts.shapes import box, cyl_y, cyl_z, far_apart, solid
from horibot_design.robot import link_poses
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
# 뒤 귀: 몸통 뒤 뚜껑에서 +y(팔이 들어오는 쪽)로 나온 구멍 뚫린 판. 놓은 게이지의 옆 사진(2026-12-02)에서 눈금판 지름
# 57 mm를 자로 삼아 어림했다: 줄기 축에서 뒤 뚜껑 +15, 귀 끝 +32, 귀 높이 17 mm, 눈금판 가운데 높이. 재지 않아서
# 넉넉히 잡는다 (가정)
DIAL_BACK = 17.0  # 줄기 축에서 뒤 뚜껑까지 (사진 어림 15 + 2)
LUG_END = 35.0  # 줄기 축에서 귀 끝까지 (사진 어림 32 + 3)
LUG_H = 20.0  # 귀 높이 (사진 어림 17 + 3)
LUG_T = 8.0  # 귀 두께 (x): 사진에서 안 보여 넉넉히

# ---- 카메라 ----
# 렌즈 끝에서 눈금판 앞면까지 [mm]: 기둥 발의 바깥 옆면이 책상 오른쪽 끝(-y)에서 TOWER_EDGE_GAP(10 mm)에 오는 값이다
# (report가 찍는다). 이 자리에서 쉬는 자세 ↔ 대기 자세 길과 기둥·카메라 사이가 6 cm 넘는다. 20 cm 자리에서는 손목이
# 뒤집히는 동안 J6 집과 D405가 카메라 높이를 지나 닿았다 (2026-12-02). 30 cm에서 눈금판 지름이 190화소쯤, 0.01 mm
# 한 칸이 4 ~ 5화소다 (1280 × 720, 20 cm에서 284화소였던 것에서 어림: 놓은 뒤 사진으로 확인한다)
WORKING = 296.4
TOWER_EDGE_GAP = 10.0  # 기둥 발 바깥 옆면 ↔ 책상 오른쪽 끝 [mm] (놓을 자리, 캘리퍼스로 잰다)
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
    body = cyl_y(DIAL_D / 2, y - half, y + DIAL_BACK, x=x, z=DIAL_Z)
    lug = box(
        x - LUG_T / 2,
        x + LUG_T / 2,
        y + DIAL_BACK - 0.01,
        y + LUG_END,
        DIAL_Z - LUG_H / 2,
        DIAL_Z + LUG_H / 2,
    )
    face = cyl_y(DIAL_FACE_D / 2, y - half - 0.6, y - half + 0.01, x=x, z=DIAL_Z)
    # 긴 바늘(눈금판 가운데에서 위로): 그림용
    hand = box(x - 0.6, x + 0.6, y - half - 1.4, y - half - 0.6, DIAL_Z - 3.0, DIAL_Z + 21.0)
    cap = cyl_z(CAP_D / 2, DIAL_Z + DIAL_D / 2 - 1.0, DIAL_Z + DIAL_D / 2 + CAP_H, x, y)
    return {
        "몸통": solid(body + cap),
        "귀": lug,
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
        """받침 발 → 기둥 발 [mm] (캘리퍼스로는 못 재는 거리다. 참고)."""
        return self.bracket[0] - self.tower[1]

    @property
    def tower_to_edge(self) -> float:
        """캘리퍼스로 잴 거리: 기둥에 가까운 책상 옆 끝(-y) → 기둥 발 바깥 옆면 [mm]."""
        return self.tower[0] - jg.DESK_Y[0]

    def offsets(self, to_bracket: float, tower_to_edge: float) -> tuple[float, float]:
        """잰 두 거리로 받침 쪽과 기둥 쪽이 설계 자리에서 옮겨진 거리 (y, mm)."""
        return self.to_bracket - to_bracket, tower_to_edge - self.tower_to_edge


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
        "게이지": g["몸통"],
        "게이지 귀": g["귀"],
        "게이지 줄기": g["줄기"],
        **{("기둥 클램프" if k == "클램프" else k): v for k, v in rig().items()},
    }
    return shapes, g["바늘"]


# ---- 재는 순서 (0012) -----------------------------------------------------------------------------
SCRIPT_FILE = REPO_ROOT / "data" / "scripts" / "precision" / "height.toml"
# 들어옴에서 먼 자세까지 [mm]: 다가가는 방향의 뒤로 곧게 물린다 (관절이 33°까지 움직인다). 80 mm는 팔이 닿지 않는다.
# 전에는 로봇 쪽으로 60, 옆으로 30, 위로 90 mm 옮긴 자리였는데, 손이 눈금판 옆으로 올라가 랙 집이 게이지 귀에서
# 19 mm였고 들어옴까지 굽은 길이 나왔다 (2026-12-02)
FAR_BACK = 60.0
PRESSES = 10  # 묶음마다 누르는 번수 (0012: 10번마다 식힌다)
# 묶음마다 팔 모양: 모양마다 10번 (사용자, 2026-12-02). 0012가 따른 산업 표준(ISO 9283)의 30번은 이 팔에 필요한
# 수가 아니다: 반복 정밀도가 0.1 mm쯤인지 0.5 mm쯤인지를 목표(0.7 mm)와 견주는 데는 10번이면 되고, 30번씩은 서보
# 온도 때문에 묶음 사이 식히기를 다섯 번 넣어 판이 2시간 가까이 된다
BLOCK_SHAPES = (0, 1)
# 누른 채 버티기 [s]: 멈춘 뒤 자리 잡는 동안까지 사진에 담는다 (J4가 지나쳐 선 뒤 5.5초 만에 돌아온 적이 있다, 0042)
HOLD_S = 6.0
COOL_C = 40  # 묶음 사이에 쉬는 자세에서 식힐 온도 [°C] (0012)
# 묶음 사이에 식히기 단계 앞에서 쉬는 자세로 버티는 시간 [s]. 2026-12-02: 10번 누르는 묶음에 J2·J3이 3.5°C 오르고
# (아침 판, 32 → 40°C에 두 묶음), 토크를 켠 채 쉬는 자세에서는 44°C에서 1분에 0.3°C쯤만 식는다. 식히기 단계는 2분
# 동안 1°C도 안 식으면 이어 가서, 묶음마다 온도가 쌓여 알림 기준(45°C)에 닿으면 재기 버티기가 잘린다. 그래서 한 묶음에
# 오른 만큼을 정해진 시간으로 식힌다
COOL_HOLD_S = 600.0
SPEED = 50.0  # 순서의 빠르기 [%]: 먼 자세 ↔ 들어옴, 이름 붙은 자세 사이 (실행 루프 한계의 반)
SPEED_NEAR = 25.0  # 들어옴 ↔ 밑, 재기 → 밑
SPEED_PRESS = 10.0  # 밑 → 재기: 바늘을 누르는 마지막 움직임
SPEED_FIRST = 3.0  # 팔 모양마다 처음 누름 (셀 카메라의 지켜보기가 본다. 사람은 누르지 않는다)
START_PAUSE = "받침과 기둥을 놓고 재서 길을 다시 찾았고 셀 카메라 기록을 띄웠으면 (다음에 쉬는 자세에서 떠난다)"
# 대기 자세: 홈 자세에서 J1만 이만큼 돌린 자세 [°]. 묶음마다 여기서 먼 자세로 가고 돌아온다. 홈 자세(0°)는 손목 1
# 뒷덮개가 게이지 몸통에서 29 mm다. -25°에서 받침 쪽과 기둥 쪽이 비슷하게 남는다 (report가 찍는다)
STANDBY_J1 = -25.0

# ---- 순서의 길 (로봇 모듈의 길 찾기) ----
# 다가가는 구간(먼 자세 → 들어옴 → 밑 → 재기)에서 팔과 받침·게이지·바늘 사이에 둘 여유 [mm]. 들어옴 → 밑 → 재기는
# 바늘을 빼고 본다. 게이지 몸통과 뒤 귀는 사진으로 어림한 모양이라 여유를 더 둔다
MARGIN = 5.0
WIDE = ("게이지", "게이지 귀")
WIDE_MARGIN = 10.0
# 쉬는 자세 ↔ 대기 자세 길에서 팔과 모든 물체 사이에 둘 여유 [mm] (사용자, 2026-12-02)
TRANSIT_MARGIN = 30.0
# 대기 자세 ↔ 먼 자세 길의 여유 [mm]: 3 cm를 둘 수 없다. 재는 팔 모양(어깨를 뒤로 넘겨 게이지 위로 뻗는다)에서는 위팔
# 끝 집의 뒷덮개가 받침과 게이지 몸통에서 22 ~ 27 mm다 (먼 자세에서 27 mm, 설계 형상). 그 안에서 가장 크게 둔다
FAR_MARGIN = 25.0
FINGERS_MM = 0.0  # 길을 찾는 손가락 열림 폭: 순서는 쉬는 자세에서 손가락을 닫고 떠난다
SCENE_FILE = REPO_ROOT / "build" / "scenes" / "precision.json"  # 다가가는 구간의 장면
TRANSIT_SCENE_FILE = (
    REPO_ROOT / "build" / "scenes" / "precision-transit.json"
)  # 쉬는 자세 ↔ 대기 자세
FAR_SCENE_FILE = REPO_ROOT / "build" / "scenes" / "precision-far.json"  # 대기 자세 ↔ 먼 자세
# 관절 각 보정을 뺀 로봇 모델 파일: 이 순서는 서보 각으로 적어서(servo = true) 길도 서보 각의 모형으로 찾는다.
# 보정한 모형으로 길을 다시 찾을 때 build/robot-model.json으로 돌리고 servo를 뗀다 (docs/status.md)
MODEL_FILE = REPO_ROOT / "build" / "robot-model-servo.json"
QUERIES_FILE = REPO_ROOT / "build" / "paths" / "precision.json"
PATHS_FILE = REPO_ROOT / "data" / "scripts" / "precision" / "paths.json"
# 받침 쪽 물체 (나머지는 기둥 쪽): 놓은 뒤 잰 자리로 따로 옮긴다
BRACKET_SIDE = ("받침", "받침 클램프", "게이지", "게이지 귀", "게이지 줄기", "바늘")
# 곧은 길이어야 하는 물음 (바늘을 누르는 길)
PRESS_PATHS = ("들어옴 → 밑", "밑 → 재기")
# ---- 가르친 재기 자세 (tools/dial_teach.py) ----
TAUGHT_FILE = REPO_ROOT / "data" / "scripts" / "precision" / "taught.json"
TAUGHT_SCENE_FILE = REPO_ROOT / "build" / "scenes" / "precision-taught.json"
# 가르친 누른 자세를 받는 폭: 계획한 재기 자세의 플랜지 자리에서 옆으로, 위로, 아래로 [mm]. 가르치기는 밑에서 곧게 위로만
# 움직이니 옆으로는 거의 같아야 한다. 계획한 재기 자세는 밑에서 8 mm 위다 (닿는 자리 3 mm + 누름 5 mm). 가르치기는
# 밑에서 0 ~ 16 mm에서 닿고 5 mm 더 누르니, 누른 자세는 계획보다 3 mm 아래에서 13 mm 위까지다. 벗어나면 쓰지 않는다
# (잘못 가르쳤거나 다른 길의 자세다)
TAUGHT_SIDE = 3.0
TAUGHT_UP = 14.0
TAUGHT_DOWN = 4.0
TAUGHT_BOTTOM_DEG = 0.5  # 가르치기가 선 밑의 자세가 계획한 밑과 이만큼 안에서 같아야 한다 [°]
PLANNED_TOUCH = 3.0  # 계획에서 밑부터 바늘에 닿기까지 [mm]: 밑은 재기 자세의 8 mm 밑이고, 재기는 바늘을 5 mm 누른다
TAUGHT_PRESS = (
    5.0  # 가르치기가 닿기 시작한 높이에서 더 누른 깊이 [mm] (tools/dial_teach.py의 PRESS_MM)
)
# 밑 → 가르친 재기 길을 로봇 모듈로 볼 때의 여유 [mm]. 가르친 자세는 실물에서 닿은 자리라, 모형이 틀린 만큼(2026-12-02
# 13 mm쯤) 모형 안에서는 팔이 게이지 쪽으로 들어가 보인다. 그래서 이 길은 받침 쪽 물체를 실물이 닿기 시작한 높이와 계획
# (PLANNED_TOUCH)의 차만큼 올린 장면에서 본다 (닿는 자리에서 모형과 실물을 맞춘다). 다가가는 구간의 여유(5, 게이지 10)를
# 쓰지 못한다: 모형의 다른 어긋남(옆으로, 기울기)은 맞추지 않으니 겹치지만 않는지 본다
TAUGHT_MARGIN = 2.0
FIRST_PATH = "쉬는 자세 → 대기"
FAR_PATH = "대기 → 먼 자세"


def standby() -> np.ndarray:
    """대기 자세 [rad]: 홈 자세에서 J1만 STANDBY_J1로."""
    q = jg.named_poses()["home"].copy()
    q[0] = math.radians(STANDBY_J1)
    return q


@functools.cache
def far_poses() -> tuple[np.ndarray, ...]:
    """팔 모양마다 먼 자세 [rad]: 들어옴에서 다가가는 방향의 뒤로 FAR_BACK만큼 물린 자리. 도구 방향과 팔꿈치(J3)의 부호가 들어옴과 같고,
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
            tool = (0.0, jg.OLD_GAUGE_AIM_H, zup * gp.HOUSE_HW)
            same = jg.free(h, scene, jg.flange_pose(entry, x_t, d, tool))
            if not any(float(np.abs(q - q_entry).max()) < 1e-6 for q in same):
                continue
            target = jg.flange_pose(entry - d * FAR_BACK, x_t, d, tool)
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


def scene_objects(
    bracket_dy: float = 0.0,
    tower_dy: float = 0.0,
    margin: float | None = None,
    bracket_dz: float = 0.0,
) -> list[sc.SceneObject]:
    """길 찾기의 장면: 받침 쪽과 기둥 쪽을 설계 자리에서 책상 가장자리를 따라(y) 옮겨 놓는다 [mm]. margin을 주면 모든
    물체에 그 여유를 두고 (옮겨 가는 길), 주지 않으면 다가가는 구간의 여유다 (MARGIN, 게이지 몸통과 귀는 WIDE_MARGIN).
    bracket_dz는 받침 쪽을 위로 올리는 높이다 (가르친 재기 길, Taught.lift)."""
    shapes, needle = obstacles()

    def room(name: str) -> float:
        if margin is not None:
            return margin
        return WIDE_MARGIN if name in WIDE else MARGIN

    return [
        sc.SceneObject(
            name,
            shape,
            room(name),
            (0.0, bracket_dy, bracket_dz) if name in BRACKET_SIDE else (0.0, tower_dy, 0.0),
        )
        for name, shape in {**shapes, "바늘": needle}.items()
    ]


def transit_queries() -> list[dict[str, Any]]:
    """쉬는 자세 → 대기 자세 (돌아올 때는 같은 길을 거꾸로 간다)."""
    return [{"name": FIRST_PATH, "from": "rest", "to": _deg(standby())}]


def far_queries() -> list[dict[str, Any]]:
    """팔 모양마다 대기 자세 → 먼 자세."""
    wait = _deg(standby())
    return [
        {"name": f"{'①②'[n]} {FAR_PATH}", "from": wait, "to": _deg(far)}
        for n, far in enumerate(far_poses())
    ]


@dataclass(frozen=True)
class Taught:
    """가르친 재기 자세: 팔 모양 이름표(①, ②) → 누른 자세 [rad]. contact는 그 팔 모양이 밑에서 닿기 시작한 높이
    [mm]다. notes는 쓰거나 쓰지 않는 까닭 (사람이 읽는다)."""

    press: dict[str, np.ndarray] = field(default_factory=dict)
    notes: tuple[str, ...] = ()
    taught_at: str = ""
    contact: dict[str, float] = field(default_factory=dict)

    def lift(self) -> float:
        """가르친 재기 길을 볼 때 받침 쪽을 올리는 높이 [mm]: 닿기 시작한 높이가 가장 낮은 팔 모양과 계획의 차."""
        return min(self.contact.values(), default=PLANNED_TOUCH) - PLANNED_TOUCH


def _flange_mm(q: np.ndarray) -> np.ndarray:
    """자세 q의 플랜지 자리 (베이스 좌표, mm)."""
    robot = jg.arm(0.0, 0.0).robot
    return (link_poses(robot, q)[-1] @ robot.T_last_flange)[:3, 3] * 1e3


def taught(path: Path | None = None, scene: str | None = None) -> Taught:
    """가르친 재기 자세를 읽어 쓸 수 있는 것만 준다. path는 기본 TAUGHT_FILE이다. scene은 견줄 장면 이름이다: 주지
    않으면 기본 파일은 찾은 길(PATHS_FILE)의 장면 이름과 견주고, 다른 파일은 견주지 않는다.

    쓰지 않는 경우: 파일이 없다, 시험용이다(`fake_contact_mm`), 가르치기가 멈췄다(`stopped`), 다른 자리에서 가르쳤다
    (장면 이름이 다르다: 받침을 다시 놓았다), 팔 모양에 누른 자세가 없다, 밑의 자세가 계획과 다르다, 누른 자세가 계획한
    재기 자세에서 TAUGHT_SIDE·TAUGHT_UP·TAUGHT_DOWN을 벗어난다."""
    if path is None:
        path = TAUGHT_FILE
        if scene is None and PATHS_FILE.exists():
            scene = json.loads(PATHS_FILE.read_text(encoding="utf-8")).get("scene")
    if not path.exists():
        return Taught(notes=("가르친 재기 자세가 없다 (계산한 재기 자세를 쓴다)",))
    return _taught(path, path.stat().st_mtime_ns, scene)


@functools.cache
def _taught(path: Path, _changed: int, scene: str | None) -> Taught:
    """taught의 속: 파일이 바뀌었을 때만 다시 읽는다 (_changed는 고친 때)."""
    data = json.loads(path.read_text(encoding="utf-8"))
    name = path.name
    if data.get("fake_contact_mm") is not None:
        return Taught(notes=(f"{name}은 시험용이다 (fake_contact_mm): 쓰지 않는다",))
    if data.get("stopped"):
        return Taught(notes=(f"{name}의 가르치기는 멈췄다 ({data['stopped']}): 쓰지 않는다",))
    if scene is not None and data.get("scene") != scene:
        return Taught(
            notes=(
                f"{name}은 다른 자리에서 가르쳤다 ({data.get('scene')}, 지금 {scene}): 쓰지 않는다",
            )
        )
    press: dict[str, np.ndarray] = {}
    contact: dict[str, float] = {}
    notes = []
    for n, spot in enumerate(spots()):
        tag = "①②"[n]
        shape = (data.get("shapes") or {}).get(tag) or {}
        if "press_deg" not in shape or "bottom_deg" not in shape:
            notes.append(f"{tag}: 가르친 누른 자세가 없다 (계산한 재기 자세를 쓴다)")
            continue
        q = np.radians(np.asarray(shape["press_deg"], dtype=np.float64))
        bottom = np.radians(np.asarray(shape["bottom_deg"], dtype=np.float64))
        off = float(np.degrees(np.abs(bottom - spot.poses["밑"])).max())
        if off > TAUGHT_BOTTOM_DEG:
            notes.append(f"{tag}: 가르치기가 선 밑의 자세가 계획과 {off:.2f}° 다르다: 쓰지 않는다")
            continue
        d = _flange_mm(q) - _flange_mm(spot.poses["재기"])
        side = float(np.hypot(d[0], d[1]))
        if side > TAUGHT_SIDE or not -TAUGHT_DOWN <= d[2] <= TAUGHT_UP:
            notes.append(
                f"{tag}: 가르친 누른 자세가 계획한 재기 자세에서 옆으로 {side:.1f} mm, 위로 {d[2]:+.1f} mm다 "
                f"(받는 폭: 옆 {TAUGHT_SIDE:g}, 위 {TAUGHT_UP:g}, 아래 {TAUGHT_DOWN:g}): 쓰지 않는다"
            )
            continue
        press[tag] = q
        if "press_above_bottom_mm" in shape:
            contact[tag] = float(shape["press_above_bottom_mm"]) - TAUGHT_PRESS
        notes.append(
            f"{tag}: 가르친 누른 자세를 쓴다 (계획한 재기 자세보다 위로 {d[2]:+.1f} mm, 옆으로 {side:.1f} mm, "
            f"밑에서 닿기까지 {shape.get('touch_above_bottom_mm', '?')} mm)"
        )
    return Taught(press, tuple(notes), str(data.get("taught_at", "")), contact)


def approach_queries(used: dict[str, np.ndarray] | None = None) -> list[dict[str, Any]]:
    """다가가는 구간의 물음. 들어옴 → 밑 → 재기는 바늘을 누르는 곧은 길이다. 재기 자세를 가르친 팔 모양(used, 기본은
    taught())의 밑 → 재기는 taught_queries가 따로 묻는다."""
    used = taught().press if used is None else used
    out: list[dict[str, Any]] = []
    for n, (spot, far) in enumerate(zip(spots(), far_poses(), strict=True)):
        p, tag = spot.poses, "①②"[n]
        entry, below, press = _deg(p["들어옴"]), _deg(p["밑"]), _deg(p["재기"])
        out += [
            {"name": f"{tag} 먼 자세 → 들어옴", "from": _deg(far), "to": entry},
            {"name": f"{tag} 들어옴 → 밑", "from": entry, "to": below, "ignore": ["바늘"]},
        ]
        if tag not in used:
            out.append({"name": f"{tag} 밑 → 재기", "from": below, "to": press, "ignore": ["바늘"]})
    return out


def taught_queries(used: dict[str, np.ndarray] | None = None) -> list[dict[str, Any]]:
    """재기 자세를 가르친 팔 모양의 밑 → 재기 (가르친 누른 자세로)."""
    used = taught().press if used is None else used
    return [
        {
            "name": f"{'①②'[n]} 밑 → 재기",
            "from": _deg(spot.poses["밑"]),
            "to": _deg(used["①②"[n]]),
            "ignore": ["바늘"],
        }
        for n, spot in enumerate(spots())
        if "①②"[n] in used
    ]


def queries() -> list[dict[str, Any]]:
    """길 찾기에 물을 길 모두 (쉬는 자세 ↔ 대기, 대기 ↔ 먼 자세, 다가가는 구간, 가르친 재기)."""
    return [*transit_queries(), *far_queries(), *approach_queries(), *taught_queries()]


def find_paths(bracket_dy: float = 0.0, tower_dy: float = 0.0) -> bool:
    """장면 둘을 쓰고 로봇 모듈의 길 찾기로 순서의 길을 찾아 PATHS_FILE에 쓴다. 로봇 모델 파일은 컨트롤러가 레포의 로봇
    설정과 설치 설정으로 다시 쓴다. 모든 길을 찾았으면 참."""

    def cargo(*args: str) -> int:
        return subprocess.run(["cargo", *args], cwd=REPO_ROOT, check=False).returncode

    if cargo(
        *("run", "-q", "-p", "horibot-controller", "--", "model"),
        *("--calibration", "none", "--out", str(MODEL_FILE)),
    ):
        raise RuntimeError("로봇 모델 파일을 쓰지 못했다")
    where = f"받침 {bracket_dy:+.1f} mm, 기둥 {tower_dy:+.1f} mm 옮긴 자리"
    asked: list[tuple[str, Path, float | None, list[dict[str, Any]], float]] = [
        (
            f"쉬는 자세 ↔ 대기 (여유 {TRANSIT_MARGIN:g})",
            TRANSIT_SCENE_FILE,
            TRANSIT_MARGIN,
            transit_queries(),
            0.0,
        ),
        (f"대기 ↔ 먼 자세 (여유 {FAR_MARGIN:g})", FAR_SCENE_FILE, FAR_MARGIN, far_queries(), 0.0),
    ]
    # 가르친 재기 자세는 지금 찾는 자리(장면 이름)에서 가르친 것만 쓴다
    learned = taught(scene=f"정밀도 재기 ({where})")
    for note in learned.notes:
        print(f"- 가르친 재기 자세: {note}")
    asked.append(("다가가는 구간", SCENE_FILE, None, approach_queries(learned.press), 0.0))
    if learned.press:
        lift = learned.lift()
        asked.append(
            (
                f"가르친 재기 (모형 여유 {TAUGHT_MARGIN:g}, 받침 쪽을 실물이 닿은 높이로 {lift:+.1f} mm)",
                TAUGHT_SCENE_FILE,
                TAUGHT_MARGIN,
                taught_queries(learned.press),
                lift,
            )
        )
    answers: list[dict[str, Any]] = []
    body: dict[str, Any] = {}
    ok = True
    for kind, scene_file, margin, asked_queries, dz in asked:
        sc.write(
            scene_file,
            f"정밀도 재기: {kind} ({where})",
            scene_objects(bracket_dy, tower_dy, margin, dz),
        )
        queries_file = QUERIES_FILE.with_name(f"{scene_file.stem}-queries.json")
        answers_file = queries_file.with_name(queries_file.stem + "-answers.json")
        queries_file.parent.mkdir(parents=True, exist_ok=True)
        queries_file.write_text(
            json.dumps({"queries": asked_queries}, ensure_ascii=False), encoding="utf-8"
        )
        code = cargo(
            *("run", "-q", "--release", "-p", "horibot-robot-module", "--", "path"),
            *("--model", str(MODEL_FILE), "--scene", str(scene_file)),
            *("--fingers", f"{FINGERS_MM:g}", "--queries", str(queries_file)),
            *("--out", str(answers_file)),
        )
        if code == 2:
            raise RuntimeError("길 찾기를 돌리지 못했다")
        ok = ok and code == 0
        part = json.loads(answers_file.read_text(encoding="utf-8"))
        for a in part["answers"]:
            a["margin"] = kind
        answers += part["answers"]
        body = body or {k: v for k, v in part.items() if k not in ("answers", "scene")}
    body["scene"] = f"정밀도 재기 ({where})"
    body["answers"] = answers
    PATHS_FILE.write_text(json.dumps(body, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    planned.cache_clear()
    print(f"썼다: {PATHS_FILE.relative_to(REPO_ROOT).as_posix()}")
    return ok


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
    """찾은 길이 지금 물음과 맞지 않는 곳: 물음마다 길이 있고, 시작과 끝이 지금 자세와 0.01° 안에서 같고, 옮겨 가는 길과
    누르는 길은 곧다 (쉬는 자세에서는 쉬는 자세 위를 거쳐 대기 자세로 곧게). 자세나 로봇 설정이 바뀌면 paths를 다시 돌린다."""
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
        if (
            q["name"].endswith(PRESS_PATHS) and len(way) != 2
        ):  # 가르친 재기 자세로 가는 길도 곧아야 한다
            problems.append(f"{q['name']}: 바늘을 누르는 길이 곧지 않다")
        if q["name"].endswith(FAR_PATH) and len(way) != 2:
            problems.append(f"{q['name']}: 옮겨 가는 길이 곧지 않다 (경유 {len(way)})")
        if q["name"] == FIRST_PATH:
            above = named["rest_above"]
            if len(way) != 3 or np.degrees(np.abs(way[1] - above)).max() > 0.01:
                problems.append(
                    f"{FIRST_PATH}: 쉬는 자세 위를 거쳐 대기 자세로 곧게 가는 길이 아니다 (경유 {len(way)})"
                )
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
        f"# 5 mm 누른다. 팔 모양 ①(J3 +)과 ②(J3 -)를 {PRESSES}번씩 {len(BLOCK_SHAPES)}묶음, 모양마다 "
        f"{PRESSES * BLOCK_SHAPES.count(0)}번 누른다. 누를 때마다 먼",
        "# 자세에서 들어옴(재는 자리보다 30 mm 뒤, 8 mm 밑), 밑, 재기로 같은 길을 오고, 재기에서 "
        f"{HOLD_S:g}초 버틴다.",
        "# 셀 카메라가 게이지 기둥 위에서 눈금판을 찍고, 재기 버티기 단계 동안의 사진에서 바늘을 읽는다.",
        f"# 묶음 사이에 쉬는 자세에서 {COOL_HOLD_S / 60:g}분 버틴 뒤 가장 뜨거운 서보가 {COOL_C}°C 아래로 식기를 "
        "기다린다. 손가락은 처음에 닫는다.",
        "# 사람은 시작과, 끝에 팔이 쉬는 자리에 앉았을 때만 누른다. 움직이거나 버티는 동안 B(Enter)를 누르면 그 자리에",
        "# 서고 순서를 끝낸다. 팔 모양마다 처음 누름은 천천히 한다 (셀 카메라의 지켜보기가 본다).",
        "# 길: 쉬는 자세에서 J2만 세워(0037) 대기 자세(홈 자세에서 J1 "
        f"{STANDBY_J1:g}°)로 곧게 간다 (받침·게이지·기둥·카메라에서 {TRANSIT_MARGIN:g} mm 넘게).",
        f"# 대기 자세에서 먼 자세(들어옴의 {FAR_BACK:g} mm 뒤)로 곧게 간다 (여유 {FAR_MARGIN:g} mm: 재는 팔 모양에서는 위팔 끝 집이",
        f"# 받침과 게이지에서 3 cm 안에 든다). 먼 자세부터는 다가가는 구간이다 (여유 {MARGIN:g} mm, 느리게).",
        f"# 로봇 모듈의 길 찾기가 찾았다 (paths.json, {found['scene']}).",
        *(
            [
                "# 재기 자세는 실물에서 가르친 자세다 (taught.json, "
                f"{taught().taught_at}: 팔 모양 {', '.join(sorted(taught().press))}).",
            ]
            if taught().press
            else ["# 재기 자세는 계산한 자세다 (가르친 자세가 없다: tools/dial_teach.py)."]
        ),
        "# 이 파일은 코드로 만들었다: uv run python -m horibot_design.studies.precision script",
        "# 각은 모두 서보 각이다 (servo = true, 0049의 5): 재기 자세는 실물에서 가르쳤고 길은 보정 전 모형으로 찾아 실물에서",
        "# 돌렸다. 관절 각 보정을 켜도 서보가 2026-12-02 판과 같은 각으로 간다. 보정한 모형으로 길을 다시 찾으면 뗀다",
        'name = "정밀도 재기 (높이)"',
        'joints = ["j1", "j2", "j3", "j4", "j5", "j6"]',
        f"speed_percent = {SPEED:g}",
        'start = "rest"',
        "servo = true",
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

    step(f'pause = "{START_PAUSE}"')
    step("grip = 0.0 # 손가락을 닫고 떠난다 (길은 닫은 손가락으로 찾았다)")
    go(FIRST_PATH)
    pressed = [0, 0]  # 팔 모양마다 누른 번수
    for b, n in enumerate(BLOCK_SHAPES):
        tag = "①②"[n]
        lines.append("")
        lines.append(f"# 묶음 {b + 1}: 팔 모양 {tag} {PRESSES}번")
        go(f"{tag} {FAR_PATH}")
        for _ in range(PRESSES):
            first = pressed[n] == 0
            pressed[n] += 1
            lines.append(f"# {tag} {pressed[n]}번째 누름" + (" (처음: 천천히)" if first else ""))
            go(f"{tag} 먼 자세 → 들어옴", speed=SPEED_NEAR)
            go(f"{tag} 들어옴 → 밑", speed=SPEED_NEAR)
            go(f"{tag} 밑 → 재기", speed=SPEED_FIRST if first else SPEED_PRESS)
            # 눈금 읽기(tools/dial_read.py)가 이 주석으로 재기 버티기의 사진을 고른다 (캘리브레이션 순서와 같은 꼴)
            step(f"hold_s = {HOLD_S:g} # 사진: {tag} {pressed[n]}번째 누름")
            go(f"{tag} 밑 → 재기", back=True, speed=SPEED_NEAR)
            go(f"{tag} 들어옴 → 밑", back=True, speed=SPEED_NEAR)
            go(f"{tag} 먼 자세 → 들어옴", back=True, speed=SPEED_NEAR)
        go(f"{tag} {FAR_PATH}", back=True)
        lines.append("")
        if b < len(BLOCK_SHAPES) - 1:
            lines.append(
                f"# 식히기: 쉬는 자세에서 가장 뜨거운 서보가 {COOL_C}°C 아래로 식기를 기다린다 (이미 아래면 바로 간다)"
            )
            go(FIRST_PATH, back=True)
            step(
                f"hold_s = {COOL_HOLD_S:g} # 식히기: 정해진 시간 (식히기 단계는 2분 동안 덜 식으면 넘어간다)"
            )
            step(f"cool_c = {COOL_C}")
            go(FIRST_PATH)
    go(FIRST_PATH, back=True)
    step('pause = "팔이 쉬는 자리에 앉았으면 (다음에 토크를 끈다)"')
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
        f"- 캘리퍼스로 잴 거리: 책상 옆 끝(+y) ↔ 받침 발 {f.to_bracket:.1f} mm, 책상 옆 끝(-y) ↔ 기둥 발 바깥 옆면 "
        f"{f.tower_to_edge:.1f} mm (놓을 자리 {TOWER_EDGE_GAP:g}). 참고: 받침 발 ↔ 기둥 발 {f.to_tower:.1f} mm"
    )
    for note in taught().notes:
        print(f"- 가르친 재기 자세: {note}")
    everything, _needle = obstacles()
    for name, q in (("홈", jg.named_poses()["home"]), (f"대기 (J1 {STANDBY_J1:g}°)", standby())):
        d, pair = arm_gaps(q, everything, 150.0)
        gap = "150 넘음" if math.isinf(d) else f"{d:.1f} ({pair})"
        print(f"- {name} 자세: 팔과 받침·게이지·기둥·카메라 사이 {gap}")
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
                "paths에는 잰 거리 둘(책상 옆 끝(+y) ↔ 받침 발, 책상 옆 끝(-y) ↔ 기둥 발 바깥 옆면 [mm])을 주거나 "
                "주지 않는다"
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
