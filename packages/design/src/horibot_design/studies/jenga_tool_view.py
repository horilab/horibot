"""휘는 손끝의 표식이 D405 컬러 눈에 보이는지 (jenga 갈래 007).

2026-12-15 사용자: "또 만들어놨더니 안보여요 이러는거 아니지?", "그리퍼 즉 J6 회전하고 이러면 아 이건 생각 못했습니다
안보입니다 이럴거 같은데...". D405는 링크 5(J6 몸통)에, 도구는 링크 6(그리퍼)에 달려 있어 둘의 상대 자리는 J6 각 하나로만
정해진다. 그래서 팔의 다른 관절과 상관없이 J6마다 표식(parts/jenga_tools.mark_set)을 하나하나 본다.

- 화면 안: 컬러 눈의 시야(studies/jenga.FOV_HALF: 84° × 58°에서 3°씩 뺀 값) 안이고, 거리가 studies/jenga.VIEW_RANGE 안.
- 가림 없음: 컬러 눈에서 표식까지의 시선이 도구 형상(parts/jenga_tools.flex_tip)에도, 팔과 그리퍼(검토 형상, 카메라가
  달린 링크 5는 뺌)에도 막히지 않는다. 탑과 책상은 보지 않는다 (밀 때 표식은 탑 면보다 카메라 쪽에 있다).
- 비스듬함: 표식 면의 법선과 시선 사이가 INCIDENCE_MAX 안.
- 흔들기: 도구를 머리 윗면 가운데에서 SHAKE_MM 옮기거나 SHAKE_DEG 돌린 열두 자세(쥔 자리와 카메라 받침의 오차)에서도
  위 셋이 맞아야 그 표식이 보인다고 친다.
- 읽힘: 덩이 표식이 도구 축(머리 쪽)으로 1 mm 움직일 때 화면에서 MIN_SHIFT_PX 넘게 움직인다.

휨은 한 벌(같은 face의 틀 표식과 덩이 표식)이 다 보여야 읽는다. REQUIRED_J6의 각마다 다 보이는 벌이 하나는 있어야 한다.

    uv run python -m horibot_design.studies.jenga_tool_view      # 도구마다 J6 한 바퀴의 표와 못 미치는 곳
"""

from __future__ import annotations

import functools
import math
from dataclasses import dataclass

import mujoco
import numpy as np

from horibot_design.parts import jenga_tools as tools
from horibot_design.statics import frame_poses
from horibot_design.studies import jenga as jg
from horibot_design.studies import packaging as pk
from horibot_design.studies import ur_compare as uc
from horibot_design.studies.packaging import MM

INCIDENCE_MAX = 60.0  # 표식 면의 법선과 시선 사이 각의 상한 [°] (보기 한계 VIEW_INCIDENCE 65°보다 좁게: 가는 홈 표식)
SHAKE_MM = 2.0  # 흔들기: 도구를 옮기는 양 [mm]
SHAKE_DEG = 2.0  # 흔들기: 도구를 돌리는 양 [°]
MIN_SHIFT_PX = 2.0  # 1 mm 휨이 화면에서 움직이는 양의 하한 [화소]
# 밀기·눈금 자세에 쓰는 J6 [°]: 0° 둘레와, 반대 면 표식을 쓰는 180° 둘레
REQUIRED_J6 = ((-20.0, 20.0), (160.0, 200.0))
J6_STEP = 5.0
HOLD_OPEN = 10.0  # 홈 안에서 벌린 손가락 폭 [mm] (블록 홈 잡기와 같다)
TOOL_G = 25.0  # 도구 무게 [g] (팔 모형의 짐)
IMAGE = (1280, 720)  # 컬러 영상 [화소]
FOV_SPEC = (87.0, 58.0)  # 화소 셈에 쓰는 시야 [°] (D405 컬러 1280 × 720)
MARK_LIFT = 0.3  # 시선의 끝을 표식 면에서 법선 쪽으로 띄우는 양 [mm]


@dataclass(frozen=True)
class MarkView:
    """J6 하나에서 표식 하나: 흔든 자세까지 다 보이는지와, 흔들지 않은 자세의 값."""

    mark: tools.Mark
    seen: bool
    why: str  # 안 보이는 까닭 (흔든 자세에서만 걸리면 그 자세 이름을 붙인다)
    incidence: float  # [°]
    dist: float  # 컬러 눈에서 표식까지 [mm]
    px: tuple[float, float]  # 화면 자리 [화소] (가로, 세로)
    shift_px: float  # 표식이 도구 +z로 1 mm 움직일 때 화면에서 움직이는 양 [화소]


@functools.cache
def _arm() -> tuple[uc.Hori, pk.Scene]:
    h = jg.arm(HOLD_OPEN, TOOL_G)
    return h, jg.scene_of(h, [])


@functools.cache
def _tool_tris(leaf: float) -> np.ndarray:
    """도구 형상의 삼각형 (n, 3, 3), 도구 좌표 [mm]."""
    verts, tris = tools.flex_tip(leaf).tessellate(0.05, 0.3)
    v = np.array([[p.X, p.Y, p.Z] for p in verts])
    return v[np.array(tris)]


def _rot(axis: int, deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    i, j = [k for k in range(3) if k != axis]
    R = np.eye(4)
    R[i, i], R[i, j], R[j, i], R[j, j] = c, -s, s, c
    return R


@functools.cache
def shakes() -> tuple[tuple[str, np.ndarray], ...]:
    """흔들지 않은 자세와 흔든 열두 자세 (도구 좌표에서 곱한다: T @ P)."""
    out: list[tuple[str, np.ndarray]] = [("", np.eye(4))]
    for axis, name in enumerate("xyz"):
        for sign in (1.0, -1.0):
            P = np.eye(4)
            P[axis, 3] = sign * SHAKE_MM
            out.append((f"{name}{sign * SHAKE_MM:+g}mm", P))
            out.append((f"{name}축{sign * SHAKE_DEG:+g}°", _rot(axis, sign * SHAKE_DEG)))
    return tuple(out)


def _ray_blocked(orig: np.ndarray, dirn: np.ndarray, tris: np.ndarray, tmax: float) -> bool:
    """orig에서 dirn(단위) 쪽으로 tmax 안에 삼각형이 있나 (Möller–Trumbore)."""
    v0 = tris[:, 0]
    e1, e2 = tris[:, 1] - v0, tris[:, 2] - v0
    p = np.cross(dirn, e2)
    det = (e1 * p).sum(1)
    ok = np.abs(det) > 1e-12
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    s = orig - v0
    u = (s * p).sum(1) * inv
    q = np.cross(s, e1)
    v = (q * dirn).sum(1) * inv
    t = (e2 * q).sum(1) * inv
    return bool((ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-6) & (t < tmax)).any())


def _focal() -> tuple[float, float]:
    w, h = IMAGE
    return (w / 2) / math.tan(math.radians(FOV_SPEC[0] / 2)), (h / 2) / math.tan(
        math.radians(FOV_SPEC[1] / 2)
    )


def _pixel(eye: np.ndarray, rot: np.ndarray, p: np.ndarray) -> tuple[float, float]:
    c = (p - eye) @ rot  # 열: 세로(윗면 쪽), 가로(J6 축에서 멀어지는 쪽), 광축
    fx, fy = _focal()
    return IMAGE[0] / 2 + fx * c[1] / c[2], IMAGE[1] / 2 + fy * c[0] / c[2]


def pose(j6_deg: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """J6 = j6_deg일 때 (도구 좌표 → 베이스 좌표 [mm], 컬러 눈 [mm], 카메라 좌표 열). 다른 관절은 0이다 (상대 자리는
    J6만으로 정해진다)."""
    h, scene = _arm()
    q = np.zeros(scene.model.nq)
    q[5] = math.radians(j6_deg)
    F = np.array(frame_poses(h.robot, q)[-1], dtype=float)
    F[:3, 3] /= MM
    color, _right, rot = jg.eyes(h, q)
    return F @ tools.flange_t_tool(), np.asarray(color) / MM, np.asarray(rot)


def _why(
    eye: np.ndarray,
    rot: np.ndarray,
    T: np.ndarray,
    tris: np.ndarray,
    mark: tools.Mark,
    scene: pk.Scene,
    link5: int,
) -> tuple[str, float, float]:
    """도구 자세 T에서 표식 하나가 안 보이는 까닭 ("" 이면 보인다), 가운데의 비스듬함 [°]와 거리 [mm]. 가운데와 양
    끝(at ± half)을 다 본다."""
    n = T[:3, :3] @ np.asarray(mark.normal, float)
    at, half = np.asarray(mark.at, float), np.asarray(mark.half, float)
    center: tuple[float, float] = (0.0, 0.0)
    oblique = ""  # 비스듬함은 가림을 다 본 뒤에 낸다 (가림이 더 큰 까닭)
    for s, where in ((0.0, ""), (1.0, " (끝)"), (-1.0, " (끝)")):
        p = (T @ np.array([*(at + s * half), 1.0]))[:3] + n * MARK_LIFT
        v = p - eye
        dist = float(np.linalg.norm(v))
        u = v / dist
        inc = math.degrees(math.acos(float(np.clip(-u @ n, -1.0, 1.0))))
        if not s:
            center = (inc, dist)
        c = v @ rot
        why = ""
        if c[2] <= 0:
            why = "카메라 뒤"
        elif (
            abs(math.atan2(c[1], c[2])) > jg.FOV_HALF[0]
            or abs(math.atan2(c[0], c[2])) > jg.FOV_HALF[1]
        ):
            why = "화면 밖"
        elif not jg.VIEW_RANGE[0] <= dist * MM <= jg.VIEW_RANGE[1]:
            why = f"거리 {dist:.0f} mm"
        elif inc > 90.0:
            why = "뒷면"
        elif _ray_blocked(eye, u, tris, dist - MARK_LIFT - 0.2):
            why = "도구에 가림"
        else:
            geomid = np.zeros(1, dtype=np.int32)
            frac = mujoco.mj_ray(scene.model, scene.data, eye * MM, v * MM, None, 1, link5, geomid)
            if 0 <= frac < 0.999:
                name = mujoco.mj_id2name(scene.model, mujoco.mjtObj.mjOBJ_GEOM, int(geomid[0]))
                why = f"{name}에 가림"
            elif inc > INCIDENCE_MAX and not oblique:
                oblique = "비스듬" + where
        if why:
            return why + where, *center
    return oblique, *center


def views(leaf: float, j6_deg: float, shake: bool = True) -> list[MarkView]:
    """J6 = j6_deg에서 표식마다 (shake면 흔든 열두 자세까지 다 보여야 seen)."""
    _h, scene = _arm()
    T0, eye, rot = pose(j6_deg)
    q = np.zeros(scene.model.nq)
    q[5] = math.radians(j6_deg)
    scene.data.qpos[:] = q
    mujoco.mj_forward(scene.model, scene.data)
    link5 = mujoco.mj_name2id(scene.model, mujoco.mjtObj.mjOBJ_BODY, "link5")
    tris0 = _tool_tris(leaf)
    marks = tools.mark_set(leaf)
    found: list[dict[str, str]] = [{} for _ in marks]  # 표식마다 까닭 → 처음 걸린 자세
    nominal: list[tuple[float, float]] = []
    for label, P in shakes() if shake else shakes()[:1]:
        T = T0 @ P
        tris = tris0 @ T[:3, :3].T + T[:3, 3]
        for k, mark in enumerate(marks):
            why, inc, dist = _why(eye, rot, T, tris, mark, scene, link5)
            if not label:
                nominal.append((inc, dist))
            if why:
                found[k].setdefault(why, label)
    whys = [
        ", ".join(
            (f"비스듬 {nominal[k][0]:.0f}°" if r == "비스듬" and not lab else r)
            + (f" ({lab})" if lab else "")
            for r, lab in found[k].items()
        )
        for k in range(len(marks))
    ]
    out = []
    for k, mark in enumerate(marks):
        n = T0[:3, :3] @ np.asarray(mark.normal, float)
        p = (T0 @ np.array([*mark.at, 1.0]))[:3] + n * MARK_LIFT
        p1 = p + T0[:3, 2]  # 도구 +z(머리 쪽)로 1 mm
        a, b = _pixel(eye, rot, p), _pixel(eye, rot, p1)
        shift = math.hypot(b[0] - a[0], b[1] - a[1])
        why = whys[k]
        if not why and mark.part == "mover" and shift < MIN_SHIFT_PX:
            why = f"1 mm 휨이 {shift:.1f}화소"
        out.append(MarkView(mark, not why, why, nominal[k][0], nominal[k][1], a, shift))
    return out


def readable(leaf: float, j6_deg: float) -> str | None:
    """J6 = j6_deg에서 휨을 읽을 수 있는 벌 (다 보이는 face), 없으면 None."""
    by_face: dict[str, list[MarkView]] = {}
    for mv in views(leaf, j6_deg):
        by_face.setdefault(mv.mark.face, []).append(mv)
    for face, mvs in by_face.items():
        parts = {mv.mark.part for mv in mvs}
        if {"frame", "mover"} <= parts and all(mv.seen for mv in mvs):
            return face
    return None


def required_angles() -> list[float]:
    out: list[float] = []
    for lo, hi in REQUIRED_J6:
        n = round((hi - lo) / J6_STEP)
        out += [lo + k * J6_STEP for k in range(n + 1)]
    return out


def failures(leaf: float) -> list[str]:
    """REQUIRED_J6에서 휨을 읽을 벌이 없는 J6와 표식마다의 까닭."""
    bad = []
    for j6 in required_angles():
        if readable(leaf, j6) is None:
            whys = [
                f"{mv.mark.face}/{mv.mark.part}: {mv.why}" for mv in views(leaf, j6) if not mv.seen
            ]
            bad.append(f"J6 {j6:+.0f}°: " + ", ".join(whys))
    return bad


def main() -> None:
    for leaf in tools.VARIANTS:
        print(f"\n## 휘는 손끝 (판 길이 {leaf:g} mm)")
        for mv in views(leaf, 0.0):
            print(
                f"J6 0°, {mv.mark.face}/{mv.mark.part} {mv.mark.at}: 화면 ({mv.px[0]:.0f}, {mv.px[1]:.0f}),"
                f" 거리 {mv.dist:.0f} mm, 비스듬 {mv.incidence:.0f}°, 1 mm 휨 {mv.shift_px:.1f}화소,"
                f" {'보임' if mv.seen else '안 보임: ' + mv.why}"
            )
        seen = [j6 for j6 in range(-180, 180, 5) if readable(leaf, float(j6)) is not None]
        print(f"휨을 읽는 J6 (5° 간격): {seen}")
        bad = failures(leaf)
        print(f"필요한 J6 {REQUIRED_J6}에서 못 읽는 곳 {len(bad)}개")
        for line in bad:
            print("  " + line)


if __name__ == "__main__":
    main()
