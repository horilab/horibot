"""젠가 3D 페이지: 책상 위의 탑과 집는 자리, 팔이 블록을 집고, 쌓고, 보고, 밀고, 빼고, 탑 위에 놓는 자세 (0045).

틀 jenga_page.html의 __DATA__ 자리에 데이터를 넣는다. 팔 형상은 팔 전체 페이지(arm_page.arm_variant)와 같은 검토
모델이고, 자세는 젠가 검토(studies/jenga.py)가 푼 관절 각이다. 블록은 설계 형상(parts/jenga.py)을 삼각형으로 나눠
넣는다. 좌표는 베이스 좌표 mm(x 앞, y 왼쪽, z 위)이고, 블록 행렬은 블록 밑면 가운데를 원점으로 x가 길이, z가 위다.

장면마다 탑에 놓인 블록(층, 자리), 집는 자리에 놓인 블록, 움직이는 블록 하나와 단계들이 있다. 단계마다 관절 각,
손가락 열림 폭, 움직이는 블록의 자리(베이스 좌표 행렬이거나, 그리퍼가 문 채면 c = True)가 있다. 문 블록은 장면의
rel(플랜지 좌표에서 본 블록 행렬)로 플랜지를 따라간다. 무는 단계와 놓는 단계는 관절 각이 같아서 블록이 튀지 않는다.

앞의 세 장면은 확인받을 제안이다: 블록 모양(양 끝면에만 펜으로 칠할 세로 홈)과, 정밀도 재기(0012)에 그대로 쓸 옛 관절
시험대의 게이지 받침(parts/joint_test.gauge_bracket, studies/jenga.py의 old_gauge_spot). 받침, 클램프 자리, 게이지는
extras에 베이스 좌표의 삼각형으로 넣고, 장면의 extra(늘 보임)와 단계의 x(그 단계에만 보임: 눌린 바늘과 안 눌린
바늘)로 보인다. 장면의 cam은 "가까이" 시점의 카메라 자리다.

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
from horibot_design.studies import ur_arm
from horibot_design.studies import ur_compare as uc
from horibot_design.studies.packaging import DEG, MM, Z

WAIT_DEG = (-90.0, 5.0, 0.0, 200.0, 90.0, 0.0)  # 사람 차례의 대기 자세 (0045)
PICK = (170.0, -165.0, 20.0)  # 집는 블록의 자리 x, y [mm]와 돌아간 각 [°] (집는 자리 안의 보기)
LOOSE = (
    (115.0, -120.0, 90.0),
    (225.0, -120.0, 90.0),
    (170.0, -215.0, 0.0),
)  # 집는 자리에 놓인 다른 블록
PICK_ZONE = ((100.0, 240.0), (-235.0, -95.0))  # 집는 자리 x, y 범위 [mm] (0045)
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

    # 처음 쌓기: 놓기 (위에서, 옆에서)
    for key, layer, i, title, text in (
        (
            "stack",
            8,
            0,
            "처음 쌓기 ② 탑에 놓기",
            "블록 밑이 아래층에서 12 mm 뜬 자리에서 곧게 내려놓아요. 45개 다 이렇게 쌓을 수 있어요 (한 개만 아래처럼 옆에서).",
        ),
        (
            "stack-side",
            15,
            1,
            "처음 쌓기 ③ 15층 왼쪽 끝",
            "맨 위 15층의 왼쪽 끝 블록 하나만 위에서 내려놓는 자세가 없어요. 옆 30 mm, 위 3 mm에서 옆으로 들어와 놓아요. "
            "그래서 그 층의 가운데 블록보다 먼저 놓아요.",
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


def _old_clamp() -> Compound:
    """옛 게이지 받침의 발을 무는 플라스틱 C 클램프 자리 (받침 좌표, 어림 상자): 위 턱과, 책상 가장자리 밖의 등."""
    z0, z1 = jt.GAUGE_CLAMP_FOOT_PAD[1] - 15.0, jt.GAUGE_CLAMP_FOOT_PAD[1] + 15.0
    foot_top = jt.X_DESK + jt.GAUGE_FOOT_T
    jaw = box(
        foot_top, foot_top + 22.0, jt.EDGE_Y - 15.0, jt.GAUGE_CLAMP_FOOT_PAD[0] + 15.0, z0, z1
    )
    back = box(jt.X_DESK - 60.0, foot_top + 22.0, jt.EDGE_Y - 30.0, jt.EDGE_Y - 15.0, z0, z1)
    return solid(jaw + back)


def gauge_scenes(t: jg.Tower) -> tuple[list[dict], dict[str, dict]]:
    """다이얼 게이지 받침 장면 둘 (0012)과 그 형상: 옛 관절 시험대의 받침을 그대로 쓴다. 재는 동안 탑은 치운다."""
    scenes_out: list[dict] = []
    meshes: dict[str, dict] = {}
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
        meshes[f"clamp-{edge}"] = {**_mesh(spot.place(_old_clamp())), "c": "clamp"}
        for pressed, tag in ((0.0, "free"), (5.0, "pressed")):
            for k, v in spot.gauge(pressed).items():
                if k != "바늘" and tag == "free":
                    meshes[f"gauge-{edge}-{k}"] = {**_mesh(v), "c": "gauge"}
                elif k == "바늘":
                    meshes[f"needle-{edge}-{tag}"] = {**_mesh(v), "c": "metal"}
        fixed = [f"stand-{edge}", f"clamp-{edge}", f"gauge-{edge}-줄기", f"gauge-{edge}-눈금판"]
        steps = []
        for pose, q in spot.poses.items():
            st = _step(q, 0.0, None, False, caps.get(pose, pose))
            st["x"] = [f"needle-{edge}-pressed" if pose == "재기" else f"needle-{edge}-free"]
            steps.append(st)
        x, y = spot.axis_xy
        h = jg.arm(0.0, 0.0)
        load = max(float(h.torque(q)[1:].max()) for q in spot.poses.values())
        scenes_out.append(
            {
                "key": f"gauge-{n + 1}",
                "title": titles[n],
                "text": "정밀도 재기(0012)는 11-10에 뽑아 둔 옛 게이지 받침을 그대로 써요 (새로 뽑지 않아요). 받침 발을 "
                f"가진 플라스틱 클램프로 책상 앞 가장자리, 로봇 왼쪽으로 {y:.0f} mm 자리에 한 번만 물어요 (주황 반투명 "
                "상자가 클램프 자리, 어림). 같은 바늘 자리를 팔꿈치를 꺾는 쪽이 다른 두 팔 모양으로 눌러, 그리퍼 몸통 "
                f"윗면의 높이가 몇 번 돌아와도 같은지 다이얼 게이지로 30번씩 재요. 서보 힘은 정격의 {load:.2f}배로, 탑을 "
                "미는 자세 가운데 무거운 쪽과 비슷해요. 게이지를 세로 집게에 끝까지 꽂고 M3 × 10 나사로 잡으면, 8층 "
                "블록을 미는 높이에서 바늘이 5 mm 눌려요. 회색 원통은 게이지 눈금판이 돌아가도 차지할 자리예요. 잴 때는 "
                "손가락을 닫고, 탑은 치워요.",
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
    return scenes_out, meshes


def _mesh(shape: Compound) -> dict:
    verts, tris = shape.tessellate(0.1, 0.3)
    return {
        "v": [round(c, 2) for v in verts for c in (v.X, v.Y, v.Z)],
        "i": [k for tri in tris for k in tri],
    }


BLOCK_MARKS: jb.Marks = "ends"  # 제안하는 블록: 양 끝면에만 세로 홈 (parts/jenga.py의 END_MARK_Y)


def block_mesh() -> dict:
    """블록 설계 형상의 삼각형 (밑면 가운데가 원점, mm)과, 펜으로 칠한 홈을 보일 검은 띠 [가운데 xyz, 크기 xyz]."""
    verts, tris = jb.block(marks=BLOCK_MARKS).tessellate(0.05, 0.25)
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


def page_data() -> dict:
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
