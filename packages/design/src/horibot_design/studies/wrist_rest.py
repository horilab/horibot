"""손목 받침을 쉬는 자세의 팔 밑에 놓고 보는 검토 (0037, parts/wrist_rest.py).

- 놓는 자리: 쉬는 자세의 손목 2 원통(J6 집) 밑. 받침의 x를 원통 축에 맞추고, 받침 면을 원통에 닿을 때까지 올린다.
  쉬는 자세의 J5(17.5°) 때문에 원통 축이 수평에서 조금 기울어, 받침 면의 한쪽 끝에 닿는다.
  늘어진 손목의 J4는 도구에 따라 다르므로(studies/rest_pose.py의 hang_j4) 평행 그리퍼를 단 때와 도구가 없을 때를
  다 본다.
- 틈: 받침이 원통에만 닿는지. 토크 없는 J6가 돌 몫으로 J6를 한 바퀴 돌리고, 손으로 놓는 자리가 어긋날 몫으로
  받침을 축 방향 ±2 mm, 옆으로 ±5 mm 옮겨 본다.
- 깜빡 두고 켰을 때: 쉬는 자세에서 시작하는 순서 파일은 모두 쉬는 자세 위(J2를 10° 세우고 J5를 0°로 되돌린 자세)로 먼저 간다
  (data/scripts/). 받침을 둔 채 그 길을 가면 팔이 받침에 걸리는지 본다.
- 받침이 받는 무게: J4가 헛돌 때(토크도 마찰도 없이 매달린 손목) 받침을 올린 높이마다 받침이 받는 힘. 닿기만
  해서는 받는 힘이 0이고, 올린 만큼 받는다. J4의 마찰이 손목을 붙들면(2026-11-28에 본 것) 손목이 돌지 않아 더
  적게 올려도 받는다.

    uv run python -m horibot_design.studies.wrist_rest
"""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np
from build123d import Compound

from horibot_design import placement as pl
from horibot_design.parts import joint as j
from horibot_design.parts import rest_shelf as rs
from horibot_design.parts import wrist_rest as wr
from horibot_design.parts.shapes import far_apart, solid
from horibot_design.robot import Mat
from horibot_design.statics import GRAVITY, holding_torques
from horibot_design.studies import rest_pose as rp

Pose = tuple[float, float, float, float, float, float]

GAP = 2.0  # 받침과 원통 아닌 것 사이 [mm] (0017의 움직이는 틈)
J6_TURN = tuple(float(a) for a in range(-150, 181, 30))  # 토크 없는 J6가 돌 몫 [°]
# 손으로 놓는 자리가 어긋날 몫 (받침의 x, y) [mm]: 축 방향은 뒷덮개 테와 플랜지 원판 사이에 눈으로 맞추고, 옆은
# 받침 면(폭 24)의 가운데 둘레에 원통 밑이 오면 된다
SHIFTS = ((0.0, 0.0), (2.0, 0.0), (-2.0, 0.0), (0.0, 5.0), (0.0, -5.0))
WRIST = ("손목 1", "손목 2", "D405", "그리퍼")  # 받침 가까이 오는 묶음 (placement의 이름)
LEAVE_LIMIT = 12.0  # 떠나는 길에서 틈을 재는 한도 [mm]
DRUM = "손목 2/손목 몸통"  # 받침이 닿는 것
# 원통의 밑줄이 받침 면 위를 지나는 범위 (받침의 x): 뒷덮개 쪽 끝 홈(기둥 자리)부터 낮춘 면 앞까지
PAD_SPAN = (-wr.NOTCH[0], wr.PAD_END)
# 받침 면으로 받는 원통 축의 기울기 한도 (sin): 쉬는 자세에서 그리퍼를 달면 0.028, 도구 없이 0.082다
TILT_MAX = 0.1


def rest_pose(tool: bool = True) -> Pose:
    """늘어진 손목의 쉬는 자세 (운동학 각 [°]): J4는 도구에 따라 매달려 서는 각이다."""
    (hang,) = rp.hang_j4(tool)
    return (rs.REST_J1, rs.REST_J2, rs.REST_J3, hang, rs.REST_J5, rs.REST_J6)


def drum_bottom(q_deg: Sequence[float], shift: tuple[float, float] = (0.0, 0.0)) -> float:
    """자세 q에서 받침 면이 닿는 원통의 가장 낮은 곳의 높이 (책상에서) [mm].

    쉬는 자세의 원통 축은 수평에서 조금 기운다 (J5를 17.5° 돌려 둔다: 그리퍼를 달면 1.6°, 도구 없이 4.7°). 그래서
    원통의 밑줄(축에 수직인 아래 방향으로 반지름만큼)이 받침 면 위를 지나는 범위(PAD_SPAN)의 낮은 끝에서 닿는다.
    shift는 놓는 자리가 어긋난 몫이다 (받침의 x, y).
    """
    T6 = pl.frames_mm(np.radians(q_deg))["j6"]
    a = T6[:3, 1]
    flat = float(np.hypot(a[0], a[1]))  # 축의 수평 몫 (기운 각의 cos)
    # 축 방향 s의 밑줄은 수평으로 s·flat + R·a_z, 높이 z6 + s·a_z - R·flat에 있다
    ends = (wr.A0 + shift[0] + PAD_SPAN[0], wr.A0 + shift[0] + PAD_SPAN[1])
    return (
        float(T6[2, 3]) - j.R_DRUM * flat + min((h - j.R_DRUM * a[2]) * a[2] / flat for h in ends)
    )


def seat_frame(q_deg: Sequence[float], shift: tuple[float, float] = (0.0, 0.0)) -> Mat:
    """받침의 좌표를 베이스 좌표로 옮기는 변환 T_base_받침: 원통 축 바로 밑 책상 위, x가 원통 축(플랜지 쪽)을
    수평으로 눕힌 방향이다.

    shift는 놓는 자리가 어긋난 몫이다 (받침의 x, y).
    """
    T6 = pl.frames_mm(np.radians(q_deg))["j6"]
    axis = T6[:3, 1]
    if abs(axis[2]) > TILT_MAX:
        raise ValueError(f"원통 축이 받침 면으로 받기에 너무 기울었다: {axis}")
    x = np.array([axis[0], axis[1], 0.0])
    x /= np.linalg.norm(x)
    y = np.cross((0.0, 0.0, 1.0), x)
    origin = T6[:3, 3] + (wr.A0 + shift[0]) * x + shift[1] * y
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 3] = x, y, (origin[0], origin[1], 0.0)
    return T


def placed_rest(
    q_deg: Sequence[float], shift: tuple[float, float] = (0.0, 0.0), lift: float | None = None
) -> list[tuple[str, Compound]]:
    """받침을 자세 q의 원통 밑에 놓은 것 (베이스 좌표). lift를 주지 않으면 받침 면을 원통에 닿을 때까지 올린다."""
    up = wr.lift_for(drum_bottom(q_deg, shift)) if lift is None else lift
    spot = pl.location_of(seat_frame(q_deg, shift))
    return [(p.name, solid(p.shape.moved(spot))) for p in wr.parts(up)]


def scene(tool: bool = True) -> list[pl.ArmPart]:
    """팔의 모든 묶음과 책상·클램프 (나사도 넣는다). tool이 거짓이면 그리퍼를 뺀다."""
    parts = [*pl.arm_parts(), *pl.desk_parts()]
    return [p for p in parts if tool or not p.name.startswith("그리퍼/")]


def _nearest(
    rest: Sequence[tuple[str, Compound]], arm: Sequence[tuple[pl.ArmPart, Compound]], limit: float
) -> dict[str, tuple[float, str]]:
    """팔 부품마다 받침과의 가장 좁은 틈 [mm]과 그 받침 부품 (limit 아래만)."""
    out: dict[str, tuple[float, str]] = {}
    for part, shape in arm:
        for name, piece in rest:
            if far_apart(shape, piece, limit):
                continue
            d = shape.distance_to(piece)
            if d < limit and d < out.get(part.name, (limit, ""))[0]:
                out[part.name] = (d, name)
    return out


def gaps(
    tool: bool = True,
    shifts: Sequence[tuple[float, float]] = SHIFTS,
    j6s: Sequence[float] = J6_TURN,
    limit: float = 15.0,
) -> dict[str, tuple[float, str, str]]:
    """쉬는 자세에 놓은 받침과 팔·책상 쪽 부품 사이의 가장 좁은 틈: 부품 → (틈, 받침 부품, 그때의 사정).

    J6를 한 바퀴 돌리고 받침을 shifts만큼 어긋나게 놓은 것 가운데 가장 좁은 값이다. limit 아래만 낸다.
    """
    q = rest_pose(tool)
    parts = scene(tool)
    turning = [p for p in parts if p.frame in ("j6_out", "flange")]
    still = [p for p in parts if p.frame not in ("j6_out", "flange")]
    out: dict[str, tuple[float, str, str]] = {}

    def take(found: dict[str, tuple[float, str]], note: str) -> None:
        for name, (d, piece) in found.items():
            if d < out.get(name, (1e9, "", ""))[0]:
                out[name] = (d, piece, note)

    fixed = pl.place(still, np.radians(q))
    for shift in shifts:
        rest = placed_rest(q, shift)
        note = f"받침 어긋남 x {shift[0]:+.0f}, y {shift[1]:+.0f}"
        take(_nearest(rest, fixed, limit), note)
        for j6 in j6s:
            turned = pl.place(turning, np.radians((*q[:5], j6)))
            take(_nearest(rest, turned, limit), f"{note}, J6 {j6:+.0f}°")
    return out


def overlap(
    rest: Sequence[tuple[str, Compound]], arm: Sequence[tuple[pl.ArmPart, Compound]]
) -> dict[tuple[str, str], float]:
    """받침과 팔 부품이 겹친 부피 [mm³] (0.05 넘는 것만)."""
    out: dict[tuple[str, str], float] = {}
    for part, shape in arm:
        for name, piece in rest:
            if far_apart(shape, piece, 0.0) or shape.distance_to(piece) > 1e-6:
                continue
            v = solid(shape & piece).volume
            if v > 0.05:
                out[(part.name, name)] = v
    return out


def leave_path(start: Sequence[float], steps: int = 20) -> list[Pose]:
    """쉬는 자세 start에서 쉬는 자세 위로 곧게 가는 길의 자세들 (처음과 끝을 넣어 steps + 1개).

    전원을 켜면 서보는 지금 각을 붙들고, 순서의 첫 이동이 여섯 관절을 쉬는 자세 위의 각으로 같이 옮긴다.
    """
    q0, q1 = np.asarray(start, float), np.asarray(rs.REST_ABOVE_DEG, float)
    out: list[Pose] = []
    for k in range(steps + 1):
        a, b, c, d, e, f = (float(v) for v in q0 + (q1 - q0) * k / steps)
        out.append((a, b, c, d, e, f))
    return out


def leave(
    tool: bool = True, j6: float = 0.0, steps: int = 20, shift: tuple[float, float] = (0.0, 0.0)
) -> list[tuple[float, float, str, float]]:
    """받침을 깜빡 둔 채 쉬는 자세에서 쉬는 자세 위로 갈 때: 길의 자리마다 (J2가 선 각 [°], 받침과 손목 사이의
    가장 좁은 틈 [mm], 그 부품, 겹친 부피 [mm³]).

    받침은 처음 놓은 자리(shift만큼 어긋나게 놓았다)에 그대로 서 있다고 본다. 받침 면이 원통 밑에 닿아 있다.
    틈은 LEAVE_LIMIT까지만 잰다.
    """
    start = (*rest_pose(tool)[:5], j6)
    rest = placed_rest(start, shift)
    arm = [p for p in scene(tool) if p.name.split("/")[0] in WRIST]
    out: list[tuple[float, float, str, float]] = []
    for q in leave_path(start, steps):
        at = pl.place(arm, np.radians(q))
        near = _nearest(rest, at, LEAVE_LIMIT)
        name, (d, _piece) = min(
            near.items(), key=lambda kv: kv[1][0], default=("", (LEAVE_LIMIT, ""))
        )
        out.append((start[1] - q[1], d, name, sum(overlap(rest, at).values())))
    return out


def load_share(tool: bool = True, lifts: Sequence[float] = (0.0, 0.5, 1.0, 2.0, 3.0)) -> list[dict]:
    """J4가 헛돌 때(토크와 마찰이 없다) 받침을 원통 밑에서 lift만큼 더 올리면 받침이 받는 힘.

    손목은 J4 축에 매달린 진자다. 받침이 원통 밑을 위로 밀면 손목이 J4 둘레로 돌아 원통이 옆으로 비키며 올라가고,
    중력이 되돌리는 토크와 받침의 힘이 맞선다: 받침의 힘 × (J4 축에서 원통 축까지의 수평 거리) = 중력 토크.
    손목 무게는 J4 너머의 질량이다 (팔 전체 모델, studies/ur_arm.py).
    """
    robot, masses = rp.arm_masses(tool)
    weight = GRAVITY * sum(m.mass for m in masses if m.link >= 4)
    base = rest_pose(tool)

    def at(j4: float) -> tuple[float, float, float]:
        """J4 각에서: 원통 밑 높이, J4 축에서 원통 축까지의 수평 거리 [mm], 중력을 버티는 J4 토크 [N·m]."""
        q = (*base[:3], j4, *base[4:])
        frames = pl.frames_mm(np.radians(q))
        axis = frames["j4"][:3, 1]
        side = np.cross(axis, (0.0, 0.0, 1.0))
        arm = float((frames["j6"][:3, 3] - frames["j4"][:3, 3]) @ side)
        torque = float(holding_torques(robot, np.radians(q), masses)[3])
        return drum_bottom(q), arm, torque

    z0, _arm0, _t0 = at(base[3])
    grid = np.arange(base[3], base[3] - 60.0, -0.05)  # 올리면 J4가 범위 가운데 쪽으로 돈다
    table = [at(float(a)) for a in grid]
    heights = np.array([row[0] for row in table]) - z0
    out: list[dict] = []
    for lift in lifts:
        k = int(np.argmax(heights >= lift - 1e-9))
        _z, arm, torque = table[k]
        force = abs(torque) / (abs(arm) * 1e-3)
        out.append(
            {
                "올림 [mm]": lift,
                "J4가 도는 각 [°]": float(base[3] - grid[k]),
                "원통이 옆으로 가는 거리 [mm]": abs(arm) - abs(table[0][1]),
                "받침이 받는 힘 [N]": force,
                "손목 무게에서의 몫": force / weight,
                "손목 무게 [N]": weight,
            }
        )
    return out


def footprint(tool: bool = True) -> dict[str, float]:
    """받침의 바닥이 책상 위에 온전히 놓이는지와 도구 밑 자리: 바닥과 베이스 쪽 것들, 그리퍼 사이의 수평 거리 [mm]."""
    q = rest_pose(tool)
    rest = dict(placed_rest(q))
    body = rest["손목 받침 몸통"]
    placed = pl.place(scene(tool), np.radians(q))
    fixed = [(p, s) for p, s in placed if p.link <= 1 and not p.name.startswith("책상/책상")]
    near = min(((body.distance_to(s), p.name) for p, s in fixed), key=lambda v: v[0])
    out = {f"받침 몸통과 가장 가까운 베이스 쪽 것 ({near[1]})": near[0]}
    T = np.linalg.inv(seat_frame(q))
    grip = [s for p, s in placed if p.name.startswith("그리퍼/손가락")]
    if grip:
        # 손가락(도구 끝)이 받침의 좌표에서 시작하는 x: 스펀지는 그 밑에 놓는다
        xs = [float((T @ (v.X, v.Y, v.Z, 1.0))[0]) for s in grip for v in s.vertices()]
        out["받침 바닥의 플랜지 쪽 끝에서 손가락이 시작하는 자리까지 (축 방향)"] = (
            min(xs) - wr.BASE[0]
        )
    return out


def main() -> None:
    for label, tool in (("평행 그리퍼", True), ("도구 없이", False)):
        q = rest_pose(tool)
        bottom = drum_bottom(q)
        print(
            f"[{label}] 쉬는 자세의 J4 {q[3]:.1f}°: 원통 밑 {bottom:.2f} mm, 받침의 올림 "
            f"{wr.lift_for(bottom):.2f} mm (범위 0 ~ {wr.LIFT_MAX:.0f})"
        )
        print(
            f"  틈 [mm] (J6 한 바퀴, 받침 어긋남 {SHIFTS} 가운데 가장 좁은 값. 기준 {GAP:.0f} mm)"
        )
        for name, (d, piece, note) in sorted(gaps(tool).items(), key=lambda kv: kv[1][0]):
            print(f"    {name} ↔ {piece}: {d:.2f}  ({note})")
        for name, value in footprint(tool).items():
            print(f"  {name}: {value:.1f}")
        for j6, shift in ((0.0, (0.0, 0.0)), (90.0, (0.0, 5.0))):
            path = leave(tool, j6, shift=shift)
            worst = max(v for *_rest, v in path)
            first = next((lift for lift, d, _n, _v in path if d > GAP), float("nan"))
            later = min(
                ((d, n, lift) for lift, d, n, _v in path if lift >= 3.0), key=lambda v: v[0]
            )
            print(
                f"  깜빡 두고 쉬는 자세 위로 (J6 {j6:.0f}°에서, 받침 어긋남 y {shift[1]:+.0f}): 가장 크게 겹친 부피 "
                f"{worst:.2f} mm³, J2가 {first:.1f}° 서면 틈이 {GAP:.0f} mm를 넘고, 3° 뒤로 가장 좁은 틈은 "
                f"{later[0]:.1f} mm ({later[1]}, J2 {later[2]:.1f}°)"
            )
        print("  J4가 헛돌 때 받침이 받는 힘")
        for row in load_share(tool):
            print("    " + ", ".join(f"{k} {v:.2f}" for k, v in row.items()))


if __name__ == "__main__":
    main()
