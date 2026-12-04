"""손목 D405 캘리브레이션 확인 판 (docs/decisions/0049의 재는 날 3): 관절 각 보정을 넣은 뒤, 풀이에 쓰지 않은 방향에서
보드를 찍어 보정한 모형이 맞히는지 본다.

보드(ChArUco 7 × 5칸)는 셋째·넷째 판 자리에 누운 그대로다. 그 판들의 풀이가 낸 보드 자리를 새 사진들이 다시 맞히는지(같은
보드를 같은 자리로 보는지)가 판정이다. 렌즈 자리는 풀이에 쓴 방향(거리 30·37.5·45 cm, 방위 45°마다) 사이에서 고른다:
거리 DISTANCES, 올려본 각 ELEVATIONS, 방위 AZIMUTHS. 팔 모양 둘로 찍는다: 어깨 앞(홈과 같은 팔 모양)과 어깨 뒤(젠가의
미는·보는 자세 둘레의 팔 모양: 무게 토크의 부호가 반대다).

자세마다 로봇 모듈 길 찾기의 precise 물음으로 선다: J1 ~ J5 −4°에서 곧게 다가가는 같은 마지막 움직임 (0049의 운용 규칙).
J3 헌팅 띠와 J2 틈 띠에 드는 자세는 쓰지 않는다. 설계 검사는 넷째 판과 같다 (calibration_torque.pose_problem: 벽·책상
여유, 부딪힘, 보드가 트인 창에 들고 설계 형상이 가리지 않는지). 다가가기 전 자세도 같은 검사를 지나야 한다.

순서: 쉬는 자세 → 홈(사진) → 어깨 앞 구간 → 홈(사진) → 어깨 뒤 구간 → 홈(사진) → 쉬는 자세. 사람은 시작과 끝에만 누른다.

    uv run python -m horibot_design.studies.calibration_check paths   # 자세를 고르고 길을 찾아 순서 파일을 쓴다
    uv run python -m horibot_design.studies.calibration_check script  # 찾은 길로 순서 파일만 다시 쓴다
"""

from __future__ import annotations

import functools
import itertools
import json
import math
import sys
from typing import Any

import numpy as np

from horibot_design.studies import calibration as cal
from horibot_design.studies import calibration_torque as ct
from horibot_design.studies import cameras as cm
from horibot_design.studies import jenga as jg
from horibot_design.values import REPO_ROOT

SCRIPT_FILE = cal.SCRIPTS / "check-d405.toml"
PATHS_FILE = cal.SCRIPTS / "check-paths.json"
QUERIES_FILE = REPO_ROOT / "build" / "paths" / "calibration-check.json"
DISTANCES = (0.34, 0.41)  # 렌즈에서 보드 가운데까지 [m]: 풀이에 쓴 30·37.5·45 cm 사이
ELEVATIONS = (70, 55, 45)  # 보드 면에서 올려본 각 [°]: 풀이에 쓴 75·65·50·40° 사이
AZIMUTHS = tuple(22.5 + 45.0 * k for k in range(8))  # 방위 [°]: 풀이에 쓴 45°마다의 사이
PER_SEGMENT = 10  # 구간마다 찍을 자세 수
APPROACH_DEG = 4.0  # 로봇 모듈 precise의 다가가기 전 자리: J1 ~ J5를 이만큼 빼고 곧게 온다
J3_HUNTING_NM = 0.10  # |τ3|가 이 밑이면 J3이 헌팅한다 (0049의 운용 규칙)
J2_GAP_NM = (-0.15, 0.25)  # τ2가 이 사이면 J2의 틈 띠다
AHEAD, BACK = ct.AHEAD, ct.BACK
FIRST_PATH = cal.FIRST_PATH
START_PAUSE = (
    "보드가 셋째·넷째 판 자리에 그대로 있고 D405 화면 보기를 띄웠으면 (다음에 쉬는 자세에서 떠난다)"
)


def views() -> list[tuple[str, np.ndarray]]:
    """렌즈 자리: 보드 가운데에서 거리마다, 올려본 각과 방위마다 (cal.views와 같은 뜻의 방위)."""
    b = np.array([*cm.CAL_BOARD, cal.BOARD_TOP])
    out = []
    for dist, el, az in itertools.product(DISTANCES, ELEVATIONS, AZIMUTHS):
        u = np.array(
            [
                math.cos(math.radians(el)) * math.cos(math.radians(az)),
                math.cos(math.radians(el)) * math.sin(math.radians(az)),
                math.sin(math.radians(el)),
            ]
        )
        out.append((f"d{dist * 100:.0f} 올려본 각{el} 방위{az:g}", b + u * dist))
    return out


def band_problem(q: np.ndarray) -> str | None:
    """정밀하게 서면 안 되는 띠 (0049의 운용 규칙, 설계 무게 모형의 버팀 토크)."""
    tau = ct.torques(q)
    if abs(float(tau[2])) < J3_HUNTING_NM:
        return f"J3 버팀 토크 {tau[2] * 1e3:+.0f} mN·m가 헌팅 띠 안이다"
    if J2_GAP_NM[0] < float(tau[1]) < J2_GAP_NM[1]:
        return f"J2 버팀 토크 {tau[1] * 1e3:+.0f} mN·m가 틈 띠 안이다"
    return None


def approach(q: np.ndarray) -> np.ndarray:
    """precise의 다가가기 전 자리."""
    pre = q.copy()
    pre[:5] -= math.radians(APPROACH_DEG)
    return pre


def usable(q: np.ndarray) -> str | None:
    """찍을 자세로 쓸 수 없는 까닭 (없으면 None): 설계 검사, 띠, 다가가기 전 자리의 관절 범위와 검사."""
    d = ct.design()
    why = ct.pose_problem(q, True) or band_problem(q)
    if why:
        return why
    pre = approach(q)
    if not ((pre >= d.robot.lower) & (pre <= d.robot.upper)).all():
        return "다가가기 전 자리가 관절 범위 밖이다"
    why = ct.pose_problem(pre, False)
    return f"다가가기 전 자리: {why}" if why else None


def is_back(q: np.ndarray) -> bool:
    """어깨를 뒤로 넘긴 팔 모양 (손목이 J1이 보는 쪽 뒤에 있다)."""
    return not cal.arm_shape(ct.design().robot, q)[0]


@functools.cache
def candidates() -> dict[str, list[tuple[str, np.ndarray]]]:
    """구간마다 렌즈 자리 하나에 자세 하나: 쓸 수 있는 해 가운데 구간의 기준(어깨 앞은 홈, 어깨 뒤는 넷째 판의 중심)에
    가장 가까운 것."""
    d = ct.design()
    home = jg.named_poses()["home"]
    home_shape = cal.arm_shape(d.robot, home)
    hub = np.radians(np.asarray(ct.SWEEPS_BACK[0].base_deg, dtype=np.float64))
    back_seeds = [hub] + [
        np.radians(np.asarray(p, dtype=np.float64)) for ps in ct.BACK_POSES.values() for p in ps
    ]
    grid = [np.radians(np.array([*s, 0.0], float)) for s in cal.AIM_SEEDS]
    K = cal.lens_matrix()
    rays = [
        np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0]) for u, v in cal.AIM_PX
    ]
    target = np.array([*cm.CAL_BOARD, cal.BOARD_TOP])
    out: dict[str, list[tuple[str, np.ndarray]]] = {AHEAD: [], BACK: []}
    found: dict[str, list[np.ndarray]] = {AHEAD: [], BACK: []}
    for label, eye in views():
        sols: list[np.ndarray] = []
        seeds = [home, *found[AHEAD][::-1], *back_seeds, *found[BACK][::-1], *grid]
        for ray in rays:
            sols += cm.aim_ray(d.robot, d.X, eye, target, ray, seeds)
        for segment, reference in ((AHEAD, home), (BACK, hub)):
            if segment == AHEAD:
                pool = [q for q in sols if cal.arm_shape(d.robot, q) == home_shape]
            else:
                pool = [q for q in sols if is_back(q)]
            for q in sorted(pool, key=lambda q: float(np.abs(q - reference).max())):
                if usable(q) is None:
                    out[segment].append((label, q))
                    found[segment].append(q)
                    break
    return out


def spread(
    items: list[tuple[str, np.ndarray]], start: np.ndarray, n: int
) -> list[tuple[str, np.ndarray]]:
    """관절 공간에서 서로 먼 n개: start에 가장 가까운 것부터, 고른 것들과 가장 먼 것을 하나씩 더한다."""
    left = list(items)
    if not left:
        return []
    first = min(left, key=lambda it: float(np.abs(it[1] - start).max()))
    chosen = [first]
    left.remove(first)
    while left and len(chosen) < n:
        best = max(left, key=lambda it: min(float(np.abs(it[1] - c[1]).max()) for c in chosen))
        chosen.append(best)
        left.remove(best)
    return chosen


def model_poses() -> dict[str, np.ndarray]:
    """로봇 모델 파일(관절 각 보정을 단 실제 관절 각)의 이름 붙은 자세. 길 찾기의 경유 자세를 이름으로 적을 때 쓴다."""
    data = json.loads(cal.MODEL_FILE.read_text(encoding="utf-8"))
    return {k: np.asarray(v, dtype=np.float64) for k, v in data["poses_rad"].items()}


def queries(segments: dict[str, list[tuple[str, np.ndarray]]]) -> list[dict[str, Any]]:
    """쉬는 자세 → 홈, 구간마다 홈에서 자세를 차례로 (precise) 들러 홈으로."""
    out: list[dict[str, Any]] = [{"name": FIRST_PATH, "from": "rest", "to": "home"}]
    for segment, poses in segments.items():
        if not poses:
            continue
        here: str | list[float] = "home"
        for k, (label, q) in enumerate(poses, 1):
            out.append(
                {
                    "name": f"{segment} {k:02d} {label}",
                    "from": here,
                    "to": cal._deg(q),
                    "precise": True,
                }
            )
            here = cal._deg(q)
        out.append({"name": f"{segment} → 홈", "from": here, "to": "home"})
    return out


@functools.cache
def planned() -> dict[str, Any]:
    """찾은 길 (PATHS_FILE): 물음 이름마다 경유 자세 [rad]와 고른 자세. 찾지 못한 길이 있으면 멈춘다."""
    data = json.loads(PATHS_FILE.read_text(encoding="utf-8"))
    paths: dict[str, list[np.ndarray]] = {}
    for a in data["answers"]:
        if not a["ok"]:
            raise RuntimeError(f"찾지 못한 길이 있다: {a['name']}: {a['error'] or a['what']}")
        paths[a["name"]] = [np.radians(np.asarray(w, dtype=np.float64)) for w in a["waypoints_deg"]]
    return {"scene": data["scene"], "paths": paths, "plan": data.get("plan", {})}


def answer_problem(answer: dict[str, Any]) -> str | None:
    """찾은 길 하나가 쓸 수 없는 까닭: 못 찾았다, precise 알림(띠)이 났다, 길에서 벽·책상 여유가 모자란다."""
    if not answer["ok"]:
        return str(answer["error"] or answer["what"])
    if answer.get("notes"):
        return "; ".join(answer["notes"])
    way = [np.radians(np.asarray(w, dtype=np.float64)) for w in answer["waypoints_deg"]]
    return ct.path_clearance(way, desk=True)


def paths_command() -> int:
    cal.prepare()
    found = candidates()
    home = jg.named_poses()["home"]
    hub = np.radians(np.asarray(ct.SWEEPS_BACK[0].base_deg, dtype=np.float64))
    segments = {
        AHEAD: cal.tour(spread(found[AHEAD], home, PER_SEGMENT), home),
        BACK: cal.tour(spread(found[BACK], hub, PER_SEGMENT), home),
    }
    dropped: list[str] = []
    for _ in range(30):
        QUERIES_FILE.parent.mkdir(parents=True, exist_ok=True)
        QUERIES_FILE.write_text(
            json.dumps({"queries": queries(segments)}, ensure_ascii=False), encoding="utf-8"
        )
        cal._robot_module("path", QUERIES_FILE, PATHS_FILE)
        planned.cache_clear()
        answers = json.loads(PATHS_FILE.read_text(encoding="utf-8"))["answers"]
        bad = None
        for a in answers:
            if a["name"] == FIRST_PATH:
                continue
            why = answer_problem(a)
            if why:
                bad = (a["name"], why)
                break
        if bad is None:
            break
        name, why = bad
        segment = AHEAD if name.startswith(AHEAD) else BACK
        poses = segments[segment]
        if name.endswith("→ 홈"):
            label = poses[-1][0]
        else:
            label = name.split(" ", 3)[3]
        dropped.append(f"{segment}: {label} ({why})")
        segments[segment] = cal.tour([p for p in poses if p[0] != label], home)
    else:
        print("길을 다 찾지 못했다")
        return 1
    data = json.loads(PATHS_FILE.read_text(encoding="utf-8"))
    data["plan"] = {
        segment: [{"label": label, "deg": cal._deg(q)} for label, q in poses]
        for segment, poses in segments.items()
    }
    data["dropped"] = dropped
    PATHS_FILE.write_text(json.dumps(data, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    planned.cache_clear()
    for line in dropped:
        print(f"  - 뺐다: {line}")
    print(
        f"고른 자세: {AHEAD} {len(segments[AHEAD])}, {BACK} {len(segments[BACK])} "
        f"(렌즈 자리 후보 {len(views())}개에서 쓸 수 있던 것 {AHEAD} {len(found[AHEAD])}, {BACK} {len(found[BACK])})"
    )
    write_script()
    return 0


def script_text() -> str:
    """확인 판의 순서 (실행 명령의 순서 파일, crates/controller/src/runner.rs)."""
    found = planned()
    paths: dict[str, list[np.ndarray]] = found["paths"]
    plan: dict[str, list[dict[str, Any]]] = found["plan"]
    named = model_poses()
    cx, cy = (v * 1e3 for v in cm.CAL_BOARD)
    count = sum(len(v) for v in plan.values())
    lines = [
        "# 손목 D405 캘리브레이션 확인 판 (docs/decisions/0049의 재는 날 3): 관절 각 보정을 넣은 뒤 풀이에 쓰지 않은 방향에서",
        f"# 보드를 찍는다. 보드(ChArUco 7 × 5칸)는 셋째·넷째 판 자리 그대로다 (가운데가 베이스에서 앞으로 {cx:.0f} mm, 옆으로 {cy:.0f} mm).",
        f"# 어깨 앞과 어깨 뒤 팔 모양으로 자세 {count}개를 홈에서 떠나 홈으로 돈다. 자세마다 J1 ~ J5 −{APPROACH_DEG:g}°에서 곧게 다가간다",
        "# (로봇 모듈 길 찾기의 precise, 0049의 운용 규칙). J3 헌팅 띠와 J2 틈 띠의 자세는 쓰지 않았다.",
        f"# 사진 버티기는 {cal.HOLD_S:g}초다 (첫 자세는 {cal.FIRST_HOLD_S:g}초). 그리퍼는 켜지 않는다 (손가락은 닫힌 채다).",
        "# D405 화면 보기(tools/d405_view.py)가 내내 저장하고, 분석이 "
        f"'{cal.PHOTO.strip()}' 주석을 단 버티기 단계 동안의 사진을 고른다.",
        "# 사람은 시작과, 끝에 아래팔이 선반에 앉았을 때만 누른다.",
        f"# 길은 로봇 모듈의 길 찾기가 보드를 {cal.MARGIN:g} mm 넘게, 손가락은 어느 폭이든 비켜 찾았다 "
        f"(check-paths.json, {found['scene']}). 링크 원점과 카메라는 벽에서 {ct.WALL_CLEAR_MM:g} mm, "
        f"책상에서 {ct.DESK_CLEAR_MM:g} mm 넘게 떨어진다.",
        "# 이 파일은 코드로 만들었다: uv run python -m horibot_design.studies.calibration_check script",
        'name = "손목 D405 캘리브레이션 확인 판"',
        'joints = ["j1", "j2", "j3", "j4", "j5", "j6"]',
        f"speed_percent = {cal.SPEED:g}",
        'start = "rest"',
        "",
    ]

    def step(body: str) -> None:
        lines.extend(["[[steps]]", body])

    def go(name: str, back: bool = False) -> None:
        way = paths[name][::-1] if back else paths[name]
        for q in way[1:]:
            label = next((k for k, v in named.items() if float(np.abs(v - q).max()) < 1e-5), None)
            step(f'move = "{label}"' if label else f"move = {cal._angles(q)}")

    def photo(seconds: float, what: str) -> None:
        step(f"hold_s = {seconds:g} {cal.PHOTO}{what}")

    step(f'pause = "{START_PAUSE}"')
    step(
        f"cool_c = {cal.COOL_C} # 가장 뜨거운 서보가 {cal.COOL_C}°C 아래로 식기를 기다린다 (이미 아래면 바로 간다)"
    )
    go(FIRST_PATH)
    photo(cal.FIRST_HOLD_S, "홈 처음")
    for segment, poses in plan.items():
        if not poses:
            continue
        lines += ["", f"# {segment} 구간: 자세 {len(poses)}개 (홈에서 가까운 차례)"]
        for k, pose in enumerate(poses, 1):
            name = f"{segment} {k:02d} {pose['label']}"
            go(name)
            photo(cal.HOLD_S, f"보드 확인 {name}")
        go(f"{segment} → 홈")
        photo(cal.HOLD_S, f"홈 {segment} 뒤")
    lines.append("")
    go(FIRST_PATH, back=True)
    step('pause = "아래팔이 선반에 앉았으면 (다음에 토크를 끈다)"')
    step("release = true")
    return "\n".join(lines) + "\n"


def write_script() -> None:
    SCRIPT_FILE.parent.mkdir(parents=True, exist_ok=True)
    SCRIPT_FILE.write_text(script_text(), encoding="utf-8", newline="\n")
    holds = SCRIPT_FILE.read_text(encoding="utf-8").count(cal.PHOTO)
    print(f"썼다: {SCRIPT_FILE.relative_to(REPO_ROOT).as_posix()} (사진 버티기 {holds}번)")


def main(argv: list[str]) -> int:
    command = argv[0] if argv else ""
    if command == "paths":
        return paths_command()
    if command == "script":
        write_script()
        return 0
    print(__doc__)
    return 2


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
