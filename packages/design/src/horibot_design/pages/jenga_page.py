"""젠가 3D 페이지: 책상 위의 탑과 집는 자리, 팔이 블록을 집고, 쌓고, 보고, 밀고, 빼고, 탑 위에 놓는 자세 (jenga 0001).

틀 jenga_page.html의 __DATA__ 자리에 데이터를 넣는다. 팔 형상은 팔 전체 페이지(arm_page.arm_variant)와 같은 검토
모델이고, 자세는 젠가 검토(studies/jenga.py)가 푼 관절 각이다. 블록은 설계 형상(parts/jenga.py)을 삼각형으로 나눠
넣는다. 좌표는 베이스 좌표 mm(x 앞, y 왼쪽, z 위)이고, 블록 행렬은 블록 밑면 가운데를 원점으로 x가 길이, z가 위다.

장면마다 탑에 놓인 블록(층, 자리), 집는 자리에 놓인 블록, 움직이는 블록 하나와 단계들이 있다. 단계마다 관절 각,
손가락 열림 폭, 움직이는 블록의 자리(베이스 좌표 행렬이거나, 그리퍼가 문 채면 c = True)가 있다. 문 블록은 장면의
rel(플랜지 좌표에서 본 블록 행렬)로 플랜지를 따라간다. 무는 단계와 놓는 단계는 관절 각이 같아서 블록이 튀지 않는다.

앞의 장면들은 확인받을 제안이다: 블록 모양(양 끝면에만 펜으로 칠할 세로 홈)과, 정밀도 재기(0012)에 그대로 쓸 옛 관절
시험대의 게이지 받침(parts/joint_test.gauge_bracket, studies/jenga.py의 old_gauge_spot): 놓는 자리(줄기가 들 띠와
잰 거리, studies/precision.py의 PLACE_TOL)와 팔 모양 둘. 받침, 클램프 자리, 게이지는 extras에 베이스 좌표의
삼각형으로 넣고, 장면의 extra(늘 보임)와 단계의 x(그 단계에만 보임: 눌린 바늘과 안 눌린 바늘)로 보인다. 장면의
tags는 그 장면에만 보이는 이름표, cam은 "가까이" 시점의 카메라 자리다.

    uv run python -m horibot_design.pages.jenga_page          # build/pages/jenga.html
"""

from __future__ import annotations

import json
import math

import numpy as np
from build123d import Compound

from horibot_design.pages import HERE, OUT_DIR
from horibot_design.pages import arm_page as ap
from horibot_design.parts import jenga as jb
from horibot_design.parts import joint_test as jt
from horibot_design.parts.shapes import box, solid
from horibot_design.statics import frame_poses
from horibot_design.studies import jenga as jg
from horibot_design.studies import precision as pr
from horibot_design.studies import ur_arm
from horibot_design.studies import ur_compare as uc
from horibot_design.studies.packaging import DEG, MM, Z

WAIT_DEG = (-90.0, 5.0, 0.0, 200.0, 90.0, 0.0)  # 사람 차례의 대기 자세 (jenga 0001)
PICK = (170.0, -165.0, 20.0)  # 집는 블록의 자리 x, y [mm]와 돌아간 각 [°] (집는 자리 안의 보기)
LOOSE = (
    (115.0, -120.0, 90.0),
    (225.0, -120.0, 90.0),
    (170.0, -215.0, 0.0),
)  # 집는 자리에 놓인 다른 블록
PICK_ZONE = ((100.0, 240.0), (-235.0, -95.0))  # 집는 자리 x, y 범위 [mm] (jenga 0001)
GROOVE_OPEN = round(2 * jb.grasp_x(), 1)  # 홈을 잡은 열림 폭 (10 mm)
HOLD_OPEN = jb.THICK  # 나온 끝의 위아래를 문 열림 폭


def _r(v: object, nd: int = 3) -> list[float]:
    return [round(float(x), nd) for x in np.asarray(v, float).ravel()]


def _flange_mm(h: uc.Hori, q: np.ndarray) -> np.ndarray:
    """자세 q의 플랜지 좌표 (베이스 좌표 mm)."""
    T = np.array(frame_poses(h.robot, q)[-1], dtype=float)
    T[:3, 3] /= MM
    return T


def _pose(rot: np.ndarray, at: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rot
    T[:3, 3] = at
    return T


def tower_block(t: jg.Tower, layer: int, i: int, shift: float = 0.0) -> np.ndarray:
    """탑 블록 (층, 자리)의 행렬. shift는 블록 길이 방향(axis)으로 옮긴 거리 [mm]다."""
    a = t.axis(layer)
    at = t.block(layer, i) + a * shift - np.array([0.0, 0.0, jg.BLOCK_T / 2])
    return _pose(np.column_stack([a, t.across(layer), Z]), at)


def desk_block(x: float, y: float, yaw_deg: float) -> np.ndarray:
    """책상에 놓인 블록 (홈이 위)."""
    c, s = math.cos(yaw_deg * DEG), math.sin(yaw_deg * DEG)
    return _pose(np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]), np.array([x, y, 0.0]))


def _step(q: np.ndarray, opening: float, block: np.ndarray | None, carried: bool, cap: str) -> dict:
    return {
        "q": [round(float(a), 5) for a in q],
        "open": round(float(opening), 1),
        "w": _r(block) if block is not None else None,
        "c": carried,
        "cap": cap,
    }


def _layers(upto: int, skip: tuple[int, int] | None = None) -> list[list[int]]:
    return [[k, i] for k in range(1, upto + 1) for i in (-1, 0, 1) if (k, i) != skip]


def _need(path: list[np.ndarray] | None, what: str) -> list[np.ndarray]:
    if path is None:
        raise RuntimeError(f"젠가 페이지의 자세를 풀지 못했다: {what}")
    return path


def scenes(t: jg.Tower = jg.TOWER) -> list[dict]:
    sc = jg.Scenes(t)
    out: list[dict] = []
    loose = [_r(desk_block(*b)) for b in LOOSE]

    # 사람 차례
    wait = np.radians(WAIT_DEG)
    out.append(
        {
            "key": "wait",
            "title": "사람 차례: 비켜서 기다리기",
            "text": "사람 차례에는 팔이 탑 반대쪽으로 돌아 곧게 서서 기다려요. 서보 힘은 정격의 7% 아래예요 (홈 자세는 49%). "
            "사람이 손을 빼고 게임패드로 알리기 전에는 움직이지 않아요.",
            "tower": _layers(jg.LAYERS),
            "loose": loose,
            "steps": [_step(wait, 16.0, None, False, "대기 자세 (−90, 5, 0, 200, 90, 0)°")],
            "rel": None,
            "view": "all",
        }
    )

    # 처음 쌓기: 집기
    h = jg.arm(jg.OPEN_GROOVE, jg.BLOCK_G)
    x, y, yaw = PICK
    scene = jg.scene_of(h, jg.tower_prims(t, 7))
    above, at = _need(
        jg.chain(h, [(scene, jg.pick_pose(x, y, yaw * DEG, lift)) for lift in (25.0, 0.0)]),
        "집기",
    )
    block = desk_block(x, y, yaw)
    rel = np.linalg.inv(_flange_mm(h, at)) @ block
    out.append(
        {
            "key": "pick",
            "title": "처음 쌓기 ① 집기",
            "text": "사람이 집는 자리에 홈이 위로 오게 놓은 블록을 집어요. 닫은 손가락 끝을 홈에 넣고 벌려서 잡아요. "
            "블록은 어느 방향으로 놓여도 돼요.",
            "tower": _layers(7),
            "loose": loose,
            "steps": [
                _step(above, 0.0, block, False, "홈 위 25 mm"),
                _step(at, 0.0, block, False, "손가락 끝이 홈 안"),
                _step(at, GROOVE_OPEN, None, True, f"벌려서 잡음 (열림 {GROOVE_OPEN:.0f} mm)"),
                _step(above, GROOVE_OPEN, None, True, "들어 올림"),
            ],
            "rel": _r(rel),
            "view": "hand",
        }
    )

    # 처음 쌓기: 놓기 (13층 탑은 39개 모두 위에서 내려놓는다. 15층이면 15층 왼쪽 끝 하나만 옆에서 넣어야 했다)
    for key, layer, i, title, text in (
        (
            "stack",
            8,
            0,
            "처음 쌓기 ② 탑에 놓기",
            "블록 밑이 아래층에서 12 mm 뜬 자리에서 곧게 내려놓아요. "
            f"{jg.LAYERS}층 {jg.LAYERS * 3}개 다 이렇게 쌓을 수 있어요.",
        ),
    ):
        found = jg.stack_ok(sc, layer, i)
        if found is None:
            raise RuntimeError(f"젠가 페이지의 자세를 풀지 못했다: 쌓기 {layer}층 {i}")
        how, (first, at) = found
        block = tower_block(t, layer, i)
        rel = np.linalg.inv(_flange_mm(h, at)) @ block
        first_cap = "아래층 위 12 mm" if how == "위" else "옆 30 mm, 위 3 mm"
        out.append(
            {
                "key": key,
                "title": title,
                "text": text,
                "tower": _layers(layer - 1),
                "loose": loose,
                "steps": [
                    _step(first, GROOVE_OPEN, None, True, first_cap),
                    _step(at, GROOVE_OPEN, None, True, "놓을 자리"),
                    _step(at, 0.0, block, False, "손가락을 닫아 놓음"),
                ],
                "rel": _r(rel),
                "view": "tower",
            }
        )

    # 보기, 밀기, 잡아 빼기 (9층 가운데, + 쪽으로)
    layer, i, sign = 9, 0, 1
    budget = jg.push_budget(t, layer, i, sign)
    if budget is None or "q_look" not in budget:
        raise RuntimeError("젠가 페이지의 자세를 풀지 못했다: 보기")
    out.append(
        {
            "key": "look",
            "title": "빼기 ① 끝면 보기",
            "text": "밀기 직전에 D405로 밀 블록의 끝면을 봐요 (16 cm 앞). 밀 때는 그리퍼 몸통이 카메라 앞을 가려서, "
            "보고 나서 보지 않고 밀어요. 이렇게 하면 미는 손가락 끝의 높이 오차가 1.3~1.45 mm로, 위아래 틈 2.5 mm 안에 들어요.",
            "tower": _layers(jg.LAYERS),
            "loose": [],
            "steps": [_step(budget["q_look"], jg.OPEN_PUSH, None, False, "9층 끝면을 봄")],
            "rel": None,
            "view": "tower",
            "fov": True,
        }
    )
    push = _need(jg.push_ok(sc, layer, i, sign), "밀기")
    depths = (0.0, 0.0, jg.PUSH_DEPTH / 2, jg.PUSH_DEPTH)
    caps = (
        "끝면 앞 30 mm",
        "끝면에 닿음",
        f"{jg.PUSH_DEPTH / 2:.0f} mm 밈",
        f"{jg.PUSH_DEPTH:.0f} mm 밈",
    )
    out.append(
        {
            "key": "push",
            "title": "빼기 ② 손가락 하나로 밀기",
            "text": "손가락을 다 벌리고 한 손가락만 블록 자리로 넣어 38 mm 밀어요. 다른 손가락은 탑 옆 밖에 있어요. "
            "블록이 걸리면 서보 부하로 알아채요.",
            "tower": _layers(jg.LAYERS, skip=(layer, i)),
            "loose": [],
            "steps": [
                _step(q, jg.OPEN_PUSH, tower_block(t, layer, i, sign * d), False, cap)
                for q, d, cap in zip(push, depths, caps, strict=True)
            ],
            "rel": None,
            "view": "tower",
        }
    )
    hs = jg.arm(jg.OPEN_SIDE, jg.BLOCK_G)
    before, grab, pulled = _need(jg.side_grab_ok(sc, layer, i, sign), "잡아 빼기")
    stub = tower_block(t, layer, i, sign * jg.PUSH_DEPTH)
    rel = np.linalg.inv(_flange_mm(hs, grab)) @ stub
    out.append(
        {
            "key": "grab",
            "title": "빼기 ③ 나온 끝을 물어 빼기",
            "text": "반대편으로 38 mm 나온 끝을 옆에서 위아래로 물고, 블록 길이 방향으로 마저 빼요. "
            "로봇은 4~14층의 33자리 가운데 32자리를 뺄 수 있어요.",
            "tower": _layers(jg.LAYERS, skip=(layer, i)),
            "loose": [],
            "steps": [
                _step(before, jg.OPEN_SIDE, stub, False, "물기 전 (50 mm 뒤)"),
                _step(grab, jg.OPEN_SIDE, stub, False, "나온 끝을 사이에 둠"),
                _step(grab, HOLD_OPEN, None, True, "위아래로 묾"),
                _step(pulled, HOLD_OPEN, None, True, "마저 뺌"),
            ],
            "rel": _r(rel),
            "view": "tower",
        }
    )

    # 탑 위에 놓기
    found_top = jg.top_place_ok(sc, jg.LAYERS)
    if found_top is None:
        raise RuntimeError("젠가 페이지의 자세를 풀지 못했다: 탑 위에 놓기")
    ti, tsign, eta = found_top
    full = sc.get(hs, ("full", jg.LAYERS), lambda: jg.tower_prims(t, jg.LAYERS))
    above, at = _need(
        jg.chain(hs, [(full, T) for T in jg.top_place_poses(t, jg.LAYERS, ti, tsign, eta)]),
        "탑 위에 놓기",
    )
    top_layer = jg.LAYERS + 1
    placed = tower_block(t, top_layer, ti, tsign * jg.OVERHANG)
    rel = np.linalg.inv(_flange_mm(hs, at)) @ placed
    out.append(
        {
            "key": "top",
            "title": "빼기 ④ 탑 위에 놓기",
            "text": "문 그대로 탑 위로 옮겨, 문 끝이 탑 밖으로 35 mm 나오게 놓아요 (받치는 길이 40 mm). "
            "탑이 32층이 될 때까지 이렇게 놓을 자세가 있어요. 사람은 세우든 비스듬히든 자유롭게 놓아요.",
            "tower": _layers(jg.LAYERS, skip=(layer, i)),
            "loose": [],
            "steps": [
                _step(above, HOLD_OPEN, None, True, "놓을 자리 위 20 mm"),
                _step(at, HOLD_OPEN, None, True, "놓을 자리"),
                _step(at, jg.OPEN_SIDE, placed, False, "손가락을 벌려 놓음"),
            ],
            "rel": _r(rel),
            "view": "tower",
        }
    )

    # 쓰지 않는 것: 홈 자세, 3층
    home = jg.named_poses()["home"]
    out.append(
        {
            "key": "home",
            "title": "쓰지 않아요: 홈 자세",
            "text": "젠가 중에 홈 자세로 가면 D405가 탑에 닿아요 (J1을 −20° 넘게 돌리면 떨어져요). "
            "그래서 탑이 있는 동안에는 조그의 홈 버튼을 쓰지 않고, 젠가 프로그램은 카메라로 본 탑을 부딪힘 검사에 넣어요.",
            "tower": _layers(jg.LAYERS),
            "loose": [],
            "steps": [_step(home, 16.0, None, False, "홈 자세 (0, 15, 110, 145, 90, 0)°")],
            "rel": None,
            "view": "tower",
            "warn": True,
        }
    )
    prims = [
        p
        for p in jg.tower_prims(t, jg.LAYERS, stub=(3, -1, -jg.PUSH_DEPTH))
        if p.name != "desk_guard"
    ]
    sols = jg.free(hs, jg.scene_of(hs, prims), jg.side_grab_poses(t, 3, -1, -1, 1)[1])
    if not sols:
        raise RuntimeError("젠가 페이지의 자세를 풀지 못했다: 3층 옆에서 잡기")
    low3 = min(sols, key=lambda q: float(hs.torque(q)[1:].max()))
    out.append(
        {
            "key": "layer3",
            "title": "쓰지 않아요: 3층 빼기",
            "text": "3층은 블록 가운데가 책상에서 45 mm예요. 나온 끝을 옆에서 위아래로 물면 그리퍼 몸통(손가락이 벌어지는 쪽 "
            "88.6 mm)이 세로로 서서, 몸통 끝이 책상에서 0.7 mm밖에 안 떠요. 3 mm는 남겨야 해요. 위에서 무는 자세도 없어서, "
            "로봇은 1~3층을 빼지 않아요.",
            "tower": _layers(jg.LAYERS, skip=(3, -1)),
            "loose": [],
            "steps": [
                _step(
                    low3,
                    jg.OPEN_SIDE,
                    tower_block(t, 3, -1, -jg.PUSH_DEPTH),
                    False,
                    "몸통 끝이 책상에서 0.7 mm",
                )
            ],
            "rel": None,
            "view": "low",
            "warn": True,
        }
    )
    return out


def block_scene() -> dict:
    """제안하는 블록 모양을 가까이 보는 장면 (팔은 대기 자세)."""
    x, y, yaw = PICK
    end = desk_block(x, y, yaw) @ np.array([jb.LENGTH / 2, 0.0, jb.THICK / 2, 1.0])
    out_dir = np.array([math.cos(yaw * DEG), math.sin(yaw * DEG), 0.0])
    side = np.array([-math.sin(yaw * DEG), math.cos(yaw * DEG), 0.0])
    eye = end[:3] + out_dir * 110.0 - side * 80.0 + np.array([0.0, 0.0, 70.0])
    return {
        "key": "block",
        "title": "블록 모양 (제안)",
        "text": "25 × 75 × 18 mm, 흰색 PLA (Standard, 12.6 g쯤). 윗면 가운데 홈(18 × 14 mm)에 그리퍼가 손가락을 넣고 "
        "벌려 집어요. 열두 모서리는 0.8 mm 깎아요. 양 끝면에만 얕은 세로 홈 넷(폭 1.2, 깊이 0.4 mm, 간격이 서로 "
        "다름)을 내고, 그 홈만 펜으로 까맣게 칠해요 (그림의 검은 줄). 밀기 직전에 카메라가 이 줄로 끝면까지 거리를 재요. "
        "끝면은 탑 안에서 다른 블록에 닿지 않아 잉크가 닳지 않고, 서로 닿는 면은 매끈해서 젠가 느낌은 그대로예요.",
        "tower": _layers(7),
        "loose": [_r(desk_block(*b)) for b in LOOSE] + [_r(desk_block(x, y, yaw))],
        "steps": [_step(np.radians(WAIT_DEG), 16.0, None, False, "끝면의 검은 줄 넷")],
        "rel": None,
        "view": "near",
        "cam": {"pos": _r(eye, 1), "target": _r(end[:3], 1)},
    }


def _bar(y0: float, y1: float, z: float, x: float) -> Compound:
    """책상 앞면 위의 치수선: y0 ~ y1, 높이 z, 끝마다 세로 눈금."""
    lo, hi = min(y0, y1), max(y0, y1)
    line = box(x, x + 1.2, lo, hi, z - 0.7, z + 0.7)
    for y in (lo, hi):
        line += box(x, x + 1.2, y - 0.7, y + 0.7, z - 6.0, z + 6.0)
    return solid(line)


def placement_scene(spot: jg.OldGaugeSpot, fixed: list[str]) -> tuple[dict, dict[str, dict]]:
    """게이지 받침과 기둥을 놓는 자리 (0012): 캘리퍼스로 잴 거리(studies/precision.py의 feet: 받침에 가까운 책상 옆
    끝 → 받침 발 옆면, 기둥에 가까운 책상 옆 끝 → 기둥 발 바깥 옆면), 받침 발 옆면이 들어야 할 띠(±PLACE_TOL), 렌즈
    끝에서 눈금판까지. 두 발의 앞 끝은 책상 앞 가장자리에 맞춘다. 팔은 쉬는 자세에서 순서의 길(찾은 길의 경유 자세)로
    대기 자세를 거쳐 처음 누르기 전 멈춤(밑)까지 간다."""
    x, y = spot.axis_xy
    edge, corner, far_end = jg.DESK_X[1], jg.DESK_Y[1], jg.DESK_Y[0]
    tol = pr.PLACE_TOL
    tip = pr.lens_tip()
    face_y = y - pr.DIAL_DEPTH / 2
    feet = pr.feet()
    (bracket_lo, bracket_hi), (tower_lo, tower_hi) = feet.bracket, feet.tower
    to_bracket, to_tower = feet.to_bracket, feet.to_tower
    back = x - 44.0
    meshes = {
        "place-band": {
            **_mesh(
                solid(
                    box(back, edge + 1.0, bracket_hi - tol, bracket_hi + tol, 0.0, 14.0)
                    + box(edge, edge + 1.0, bracket_hi - tol, bracket_hi + tol, -40.0, 0.0)
                )
            ),
            "c": "ok",
        },
        "place-dims": {
            **_mesh(
                solid(
                    _bar(bracket_hi, corner, -31.0, edge + 0.3)
                    + _bar(far_end, tower_lo, -31.0, edge + 0.3)
                    + _bar(tower_hi, bracket_lo, -10.0, edge + 0.3)
                    + box(x - 0.5, x + 0.5, tip[1], face_y, pr.DIAL_Z - 0.5, pr.DIAL_Z + 0.5)
                )
            ),
            "c": "ink",
        },
    }
    paths = pr.planned()["paths"]
    way = [
        *paths["쉬는 자세 → 대기"],
        *paths["① 대기 → 먼 자세"][1:],
        *paths["① 먼 자세 → 들어옴"][1:],
        *paths["① 들어옴 → 밑"][1:],
    ]
    steps = [
        _step(way[0], 0.0, None, False, "놓을 때: 팔은 쉬는 자세 (손가락은 닫음)"),
        *(
            _step(
                q, 0.0, None, False, f"순서의 길 {k + 1}/{len(way) - 2}: 받침·기둥·카메라를 비켜 감"
            )
            for k, q in enumerate(way[1:-1])
        ),
        _step(
            way[-1], 0.0, None, False, "처음 누르기 전 멈춤: 바늘 끝이 그리퍼 윗면 가운데 3 mm 위"
        ),
    ]
    tags = [
        {
            "p": _r([edge + 2.0, corner - 25.0, -31.0], 1),
            "t": f"책상 옆 끝 ↔ 받침 발 {to_bracket:.0f} mm",
        },
        {
            "p": _r([edge + 2.0, (far_end + tower_lo) / 2, -31.0], 1),
            "t": f"책상 옆 끝 ↔ 기둥 발 바깥 옆면 {feet.tower_to_edge:.0f} mm",
        },
        {
            "p": _r([edge + 2.0, (tower_hi + bracket_lo) / 2, -10.0], 1),
            "t": f"참고: 받침 발 ↔ 기둥 발 {to_tower:.0f} mm",
        },
        {
            "p": _r([edge + 1.0, bracket_hi, 14.0], 1),
            "t": f"받침 발 옆면: 초록 띠 안 ({to_bracket - tol:.0f} ~ {to_bracket + tol:.0f} mm)",
        },
        {
            "p": _r([x, (tip[1] + face_y) / 2, pr.DIAL_Z + 1.0], 1),
            "t": f"렌즈 끝 ↔ 눈금판 {face_y - tip[1]:.0f} mm",
        },
        {
            "p": _r([edge, (tower_lo + tower_hi) / 2, 4.0], 1),
            "t": "두 발의 앞 끝 = 책상 앞 가장자리",
        },
    ]
    scene = {
        "key": "gauge-place",
        "title": "게이지 받침과 기둥: 놓는 자리",
        "text": "캘리퍼스로 잴 거리예요. 받침과 기둥은 둘 다 발의 앞 끝을 책상 앞 가장자리에 맞춰요. 받침은 받침에 "
        f"가까운 책상 옆 끝에서 받침 발 옆면까지 {to_bracket:.0f} mm예요. 초록 띠 안({to_bracket - tol:.0f} ~ "
        f"{to_bracket + tol:.0f} mm)이면 돼요: 띠 안 어디에 놓아도 바늘이 같은 높이의 평평한 면을 눌러요. 기둥은 "
        f"반대쪽 책상 옆 끝에서 기둥 발 바깥 옆면까지 {feet.tower_to_edge:.0f} mm예요: 렌즈 끝에서 눈금판까지 "
        f"{face_y - tip[1]:.0f} mm가 되고, 카메라가 눈금판을 곧게 봐요. 초점은 렌즈를 돌려 맞춰요. 놓은 뒤 두 거리를 "
        "재서 알려 주세요: 놓인 자리로 길을 다시 찾아, 팔이 옮겨 갈 때는 받침·게이지·기둥·카메라와 "
        f"{pr.TRANSIT_MARGIN:g} mm 넘게, 바늘에 다가갈 때는 {pr.MARGIN:g} mm 넘게 떨어져 지나가게 해요. 처음 누르기 "
        "전에 팔이 바늘 끝 밑에 멈추면, 바늘이 그리퍼 윗면 가운데 위에 오는지 봐요.",
        "tower": [],
        "loose": [],
        "steps": steps,
        "rel": None,
        "view": "near",
        "extra": [*fixed, *meshes],
        "tags": tags,
        "cam": {
            "pos": _r(np.array([edge + 650.0, y + 10.0, 520.0]), 1),
            "target": _r(np.array([edge - 55.0, y - 20.0, 105.0]), 1),
        },
    }
    return scene, meshes


def gauge_scenes(t: jg.Tower) -> tuple[list[dict], dict[str, dict]]:
    """다이얼 게이지 받침 장면 둘 (0012)과 그 형상: 옛 관절 시험대의 받침을 그대로 쓴다. 재는 동안 탑은 치운다."""
    scenes_out: list[dict] = []
    meshes: dict[str, dict] = {}
    place: dict | None = None
    bracket = jt.gauge_bracket()
    titles = ("게이지 받침: 팔 모양 ①", "게이지 받침: 팔 모양 ②")
    caps = {
        "들어옴": "재는 자리보다 30 mm 뒤, 8 mm 낮게 들어옴 (손가락은 닫음)",
        "밑": "재는 자리 바로 밑 (바늘 끝과 3 mm)",
        "재기": "곧게 올라와 그리퍼 몸통 윗면이 바늘을 5 mm 누름",
    }
    for n, (_name, edge, s, elbow) in enumerate(jg.OLD_GAUGE_SPOTS):
        spot = jg.old_gauge_spot(t, edge, s, elbow)
        if spot is None:
            raise RuntimeError(f"젠가 페이지의 자세를 풀지 못했다: 게이지 {edge} {elbow}")
        meshes[f"stand-{edge}"] = {**_mesh(spot.place(bracket)), "c": "white"}
        meshes[f"clamp-{edge}"] = {**_mesh(spot.place(pr.bracket_clamp())), "c": "clamp"}
        # 다이얼 게이지: 눈금판이 로봇 오른쪽(카메라 쪽)을 본다 (studies/precision)
        colors = {
            "몸통": "gauge",
            "눈금 면": "white",
            "긴 바늘": "ink",
            "줄기": "metal",
            "귀": "gauge",
        }
        for pressed, tag in ((0.0, "free"), (5.0, "pressed")):
            for k, v in pr.gauge(pressed).items():
                if k != "바늘" and tag == "free":
                    meshes[f"gauge-{edge}-{k}"] = {**_mesh(v), "c": colors[k]}
                elif k == "바늘":
                    meshes[f"needle-{edge}-{tag}"] = {**_mesh(v), "c": "metal"}
        # 셀 카메라: 받침을 모니터에서 들어 게이지 기둥 위에 끼워 눈금판을 찍는다
        rig = {k: v for k, v in pr.rig().items() if k != "카메라"}
        for k, v in rig.items():
            meshes[f"cam-{k}"] = {**_mesh(v), "c": "clamp" if k == "클램프" else "white"}
        piece_colors = {"기판": "servo", "렌즈": "lens", "선 단자": "white"}
        for k, v in pr.rig_camera_pieces().items():
            meshes[f"cam-{k}"] = {**_mesh(v), "c": piece_colors[k]}
        fixed = [
            f"stand-{edge}",
            f"clamp-{edge}",
            *(f"gauge-{edge}-{k}" for k in colors),
            *(f"cam-{k}" for k in (*rig, *piece_colors)),
        ]
        steps = []
        for pose, q in spot.poses.items():
            st = _step(q, 0.0, None, False, caps.get(pose, pose))
            st["x"] = [f"needle-{edge}-pressed" if pose == "재기" else f"needle-{edge}-free"]
            steps.append(st)
        x, y = spot.axis_xy
        h = jg.arm(0.0, 0.0)
        load = max(float(h.torque(q)[1:].max()) for q in spot.poses.values())
        cam_gap = min(pr.arm_gaps(q, pr.rig())[0] for q in spot.poses.values())
        tip = pr.lens_tip()
        working = y - pr.DIAL_DEPTH / 2 - tip[1]
        scenes_out.append(
            {
                "key": f"gauge-{n + 1}",
                "title": titles[n],
                "text": "정밀도 재기(0012)는 11-10에 뽑아 둔 옛 게이지 받침을 그대로 써요 (새로 뽑지 않아요). 받침 발을 "
                f"가진 플라스틱 클램프로 책상 앞 가장자리, 로봇 왼쪽으로 {y:.0f} mm 자리에 한 번만 물어요 (주황 반투명 "
                "상자가 클램프 자리, 어림). 같은 바늘 자리를 팔꿈치를 꺾는 쪽이 다른 두 팔 모양으로 눌러, 그리퍼 몸통 "
                f"윗면의 높이가 몇 번 돌아와도 같은지 다이얼 게이지로 30번씩 재요. 서보 힘은 정격의 {load:.2f}배로, 탑을 "
                "미는 자세 가운데 무거운 쪽과 비슷해요. 게이지를 세로 집게에 끝까지 꽂고 M3 × 10 나사로 잡으면, 8층 "
                "블록을 미는 높이에서 바늘이 5 mm 눌려요. 눈금판은 로봇 오른쪽을 보게 돌려 꽂아요. 셀 카메라 받침을 "
                "모니터에서 들어 게이지 기둥 위에 끼우면 카메라가 눈금판 가운데 높이에서 "
                f"{working:.0f} mm 앞에서 곧게 봐요. 기둥 발은 남은 플라스틱 클램프로 책상 앞 가장자리에 물어요. 팔은 "
                f"게이지 왼쪽에서 들어와서 기둥·카메라와 {cam_gap:.0f} mm 넘게 떨어져요. 잴 때는 손가락을 닫고, 탑은 "
                "치워요.",
                "tower": [],
                "loose": [],
                "steps": steps,
                "rel": None,
                "view": "near",
                "extra": fixed,
                "cam": {
                    "pos": _r(np.array([x, y, 0.0]) + np.array([470.0, -430.0, 420.0]), 1),
                    "target": _r(np.array([x, y, 120.0]), 1),
                },
            }
        )
        if n == 0:
            place, place_meshes = placement_scene(spot, [*fixed, f"needle-{edge}-free"])
            meshes.update(place_meshes)
    if place is None:
        raise RuntimeError("게이지 받침을 놓는 장면을 만들지 못했다")
    scenes_out.insert(0, place)
    return scenes_out, meshes


def _mesh(shape: Compound) -> dict:
    verts, tris = shape.tessellate(0.1, 0.3)
    return {
        "v": [round(c, 2) for v in verts for c in (v.X, v.Y, v.Z)],
        "i": [k for tri in tris for k in tri],
    }


def block_mesh() -> dict:
    """블록 설계 형상의 삼각형 (밑면 가운데가 원점, mm)과, 펜으로 칠한 홈을 보일 검은 띠 [가운데 xyz, 크기 xyz]."""
    verts, tris = jb.block().tessellate(0.05, 0.25)
    w, d = jb.GROOVE
    ink = [
        [s * (jb.LENGTH / 2 - d + 0.05), y, jb.THICK / 2, 0.1, w, jb.THICK - 2 * jb.EDGE]
        for y in jb.END_MARK_Y
        for s in (1, -1)
    ]
    return {
        "v": [round(c, 2) for v in verts for c in (v.X, v.Y, v.Z)],
        "i": [k for tri in tris for k in tri],
        "ink": ink,
    }


def arm_data() -> dict:
    """팔 (팔 전체 페이지와 같은 검토 모델)과 따로 움직이는 손가락. 돌림판 페이지도 같이 쓴다."""
    c = ur_arm.Concept()
    arm = ap.arm_variant(c, {"fov": [84, 58]})
    arm["prims"] = [p for p in arm["prims"] if not p["n"].startswith("finger")]
    fingers = []
    for p in jg.arm(0.0, 0.0).prims:
        if p.name.startswith("finger"):
            d = ap._prim(p)
            if d is not None:
                d["sg"] = 1 if p.name.startswith("finger+") else -1
                fingers.append(d)
    arm["fingers"] = fingers
    # D405 눈 보기 (페이지의 "D405 눈"): 컬러 눈 자리와 카메라 좌표는 표식 보이기 검사(studies/jenga_tool_view)와 같은
    # studies/jenga.eyes의 것이다. 넓은 시야(가로)는 두 눈이 늘어선 쪽(J6 축에서 멀어지는 쪽), 좁은 시야(세로)는 카메라
    # 윗면 쪽이다
    color, _right, rot = jg._eyes_in_link5()
    arm["cam"]["eye"] = {
        "at": [round(float(v) / MM, 2) for v in color],
        "up": [round(float(v), 4) for v in rot[:, 0]],
        "right": [round(float(v), 4) for v in rot[:, 1]],
        "axis": [round(float(v), 4) for v in rot[:, 2]],
    }
    return arm


def page_data() -> dict:
    arm = arm_data()
    t = jg.TOWER
    gauge, extras = gauge_scenes(t)
    return {
        "arm": arm,
        "desk": {"x": list(jg.DESK_X), "y": list(jg.DESK_Y), "wall": jg.WALL_X},
        "tower": {"x": t.x, "y": t.y, "yaw": round(t.yaw / DEG, 2), "half": jg.BLOCK_L / 2},
        "pick": {"x": list(PICK_ZONE[0]), "y": list(PICK_ZONE[1])},
        "block": block_mesh(),
        "blocks": {
            f"{k},{i}": _r(tower_block(t, k, i))
            for k in range(1, jg.LAYERS + 2)
            for i in (-1, 0, 1)
        },
        "extras": extras,
        "scenes": [block_scene(), *gauge, *scenes(t)],
    }


def render() -> str:
    template = (HERE / "jenga_page.html").read_text(encoding="utf-8")
    data = json.dumps(page_data(), ensure_ascii=False, separators=(",", ":"))
    return template.replace("__DATA__", data)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    out = OUT_DIR / "jenga.html"
    out.write_text(render(), encoding="utf-8", newline="\n")
    print(f"썼다: {out} ({out.stat().st_size / 1000:.0f} kB)")


if __name__ == "__main__":
    main()
