"""가짜 사진으로 풀이를 본다 (재는 날 전에): 찍을 자세 묶음(설계 코드의 `studies.calibration plan`이 쓴
build/calibration/plan.json)과 로봇 모델 파일로, 정해 둔 영점 어긋남과 카메라·보드 자리에서 칸 모서리 화소를 만들고
잡음을 더해 푼다. 영점 어긋남을 얼마나 되찾는지와, 되찾은 값으로 고친 뒤 밀기 자세(젠가)에서 끝점 높이가 얼마나
남는지를 본다.

- 참값: J2, J3, J4 영점 어긋남은 ±MAX_DELTA_DEG 안에서 마구 고른다 (영점 핀 구멍의 출력 오차, 0012의 오차 예산).
  카메라 자리는 설계 자리에서 ±2 mm, ±1°, 보드는 손으로 놓은 자리라 ±5 mm, ±3° 옮긴다.
- 사진: 카메라 앞에 있고 화면 가장자리 10화소 안에 드는 칸 모서리만 보인다. 보드 뒤에서 본 사진은 뺀다.
- 풀이는 OpenCV의 처음 값에서 시작한다 (solve.initial). 렌즈 값은 참값과 같다고 보는 경우와, 공장 값이 0.5% 틀린 경우를
  본다.
- 끝점 높이: 컨트롤러가 되찾은 값으로 영점을 고친 뒤 남는 어긋남(참값 - 되찾은 값)으로, 밀기 자세에서 끝점의 높이가
  바뀌는 양이다. 통과 기준은 PASS_MM다 (0012: 젠가에 필요한 높이 반복 정밀도의 몫).

    uv run python -m horibot_camera_calibration.simulate [--plan <plan.json>] [--model <robot-model.json>]
        [--seeds 5] [--noise 0.3]
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from horibot_camera_calibration.board import Board
from horibot_camera_calibration.robot import Mat, RobotModel
from horibot_camera_calibration.solve import FIT_JOINTS, Intrinsics, View, project, solve

PLAN = Path("build/calibration/plan.json")
MODEL = Path("build/robot-model.json")
MAX_DELTA_DEG = 0.3  # 참값 영점 어긋남의 폭 [°]
NOISE_PX = 0.3  # 칸 모서리 화소 잡음의 표준 편차
EDGE_PX = 10.0  # 화면 가장자리에서 이만큼 안쪽만 보인다
MIN_CORNERS = 6
PASS_MM = 0.2  # 밀기 자세에서 남는 끝점 높이의 상한 [mm]


@dataclass(frozen=True)
class Plan:
    board: Board
    board_in_base: Mat
    camera_in_link5: Mat
    intrinsics: Intrinsics
    poses: list[tuple[str, Mat]]
    checks: list[tuple[str, Mat]]

    @classmethod
    def load(cls, path: Path) -> Plan:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        b, c = data["board"], data["camera"]
        return cls(
            board=Board(b["cols"], b["rows"], b["square_m"], b["marker_m"], b["dictionary"]),
            board_in_base=np.asarray(b["board_in_base"], dtype=np.float64),
            camera_in_link5=np.asarray(data["camera_in_link5"], dtype=np.float64),
            intrinsics=Intrinsics(c["fx"], c["fy"], c["cx"], c["cy"], c["width"], c["height"]),
            poses=[(p["label"], np.asarray(p["q_rad"], dtype=np.float64)) for p in data["poses"]],
            checks=[
                (p["label"], np.asarray(p["q_rad"], dtype=np.float64)) for p in data["check_poses"]
            ],
        )


def _nudge(T: Mat, rng: np.random.Generator, mm: float, deg: float, yaw_only: bool = False) -> Mat:
    """T 뒤에 작은 옮김과 돌림을 붙인다: 옮김은 축마다 ±mm, 돌림은 ±deg (yaw_only면 z축 둘레만, 옮김도 xy만)."""
    out = T.copy()
    if yaw_only:
        R = Rotation.from_euler("z", rng.uniform(-deg, deg), degrees=True).as_matrix()
        t = np.array([rng.uniform(-mm, mm), rng.uniform(-mm, mm), 0.0]) * 1e-3
    else:
        axis = rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        R = Rotation.from_rotvec(axis * np.radians(rng.uniform(-deg, deg))).as_matrix()
        t = rng.uniform(-mm, mm, size=3) * 1e-3
    step = np.eye(4)
    step[:3, :3], step[:3, 3] = R, t
    return out @ step


def views(
    plan: Plan,
    model: RobotModel,
    X: Mat,
    Z: Mat,
    delta: Mat,
    K: Mat,
    rng: np.random.Generator,
    noise: float,
) -> list[View]:
    """자세마다 보일 칸 모서리와 잡음 섞인 화소. 사진의 관절 각은 읽은 각이다 (실제 각 = 읽은 각 + delta)."""
    w, h = plan.intrinsics.width, plan.intrinsics.height
    out = []
    for _label, q in plan.poses:
        camera = model.link5(q, delta) @ X
        in_board = np.linalg.inv(Z) @ camera
        if in_board[2, 3] >= 0.0:  # 보드의 z는 보드 속을 본다: 카메라가 보드 앞(-z)에 있어야 보인다
            continue
        pixels, depth = project(model, plan.board, X, Z, delta, q, K)
        seen = (
            (depth > 0.05)
            & (pixels[:, 0] > EDGE_PX)
            & (pixels[:, 0] < w - EDGE_PX)
            & (pixels[:, 1] > EDGE_PX)
            & (pixels[:, 1] < h - EDGE_PX)
        )
        ids = np.flatnonzero(seen)
        if len(ids) < MIN_CORNERS:
            continue
        out.append(
            View(q, ids.astype(np.int64), pixels[ids] + rng.normal(0.0, noise, (len(ids), 2)))
        )
    return out


def tcp_height_error(model: RobotModel, q: Mat, residual: Mat) -> float:
    """영점을 고친 뒤 남은 어긋남 residual [rad]로 자세 q의 끝점 높이가 바뀌는 양 [mm]."""
    return float((model.tcp(q, residual)[2, 3] - model.tcp(q)[2, 3]) * 1e3)


def run(plan: Plan, model: RobotModel, seed: int, noise: float, fx_error: float) -> dict:
    rng = np.random.default_rng(seed)
    delta = np.zeros(6)
    delta[list(FIT_JOINTS)] = np.radians(
        rng.uniform(-MAX_DELTA_DEG, MAX_DELTA_DEG, len(FIT_JOINTS))
    )
    X = _nudge(plan.camera_in_link5, rng, 2.0, 1.0)
    Z = _nudge(plan.board_in_base, rng, 5.0, 3.0, yaw_only=True)
    true_k = plan.intrinsics
    K = np.array(
        [
            [true_k.fx * (1 + fx_error), 0.0, true_k.cx],
            [0.0, true_k.fy * (1 + fx_error), true_k.cy],
            [0.0, 0.0, 1.0],
        ]
    )
    seen = views(plan, model, X, Z, delta, K, rng, noise)
    sol = solve(model, plan.board, seen, plan.intrinsics)
    residual = delta - sol.delta
    heights = [abs(tcp_height_error(model, q, residual)) for _label, q in plan.checks]
    return {
        "views": sol.views,
        "points": sol.points,
        "rms_px": sol.rms_px,
        "delta_true_deg": np.degrees(delta[list(FIT_JOINTS)]),
        "delta_found_deg": np.degrees(sol.delta[list(FIT_JOINTS)]),
        "camera_error_mm": float(np.linalg.norm(sol.camera_in_link5[:3, 3] - X[:3, 3]) * 1e3),
        "height_mm": max(heights),
        "std": sol.std,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="가짜 사진으로 캘리브레이션 풀이를 본다")
    parser.add_argument("--plan", type=Path, default=PLAN)
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--noise", type=float, default=NOISE_PX)
    args = parser.parse_args()
    plan = Plan.load(args.plan)
    model = RobotModel.load(args.model)
    joints = ", ".join(f"J{j + 1}" for j in FIT_JOINTS)
    worst = 0.0
    for title, fx_error in (("렌즈 값이 맞을 때", 0.0), ("렌즈 값이 0.5% 틀릴 때", 0.005)):
        print(
            f"## {title}: 자세 {len(plan.poses)}개, 화소 잡음 {args.noise:g}, 영점 참값 ±{MAX_DELTA_DEG:g}° ({joints})"
        )
        for seed in range(args.seeds):
            r = run(plan, model, seed, args.noise, fx_error)
            found = ", ".join(
                f"{t:+.3f}→{f:+.3f}"
                for t, f in zip(r["delta_true_deg"], r["delta_found_deg"], strict=True)
            )
            print(
                f"- 씨앗 {seed}: 사진 {r['views']}장, 모서리 {r['points']}개, 남은 화소 {r['rms_px']:.2f}, "
                f"영점 [°] {found}, 카메라 자리 {r['camera_error_mm']:.2f} mm, "
                f"밀기 자세 끝점 높이 {r['height_mm']:.3f} mm"
            )
            if fx_error == 0.0:
                worst = max(worst, r["height_mm"])
    print(
        f"- 기준: 렌즈 값이 맞을 때 밀기 자세 끝점 높이 {PASS_MM:g} mm 안 → {'지난다' if worst <= PASS_MM else '못 지난다'}"
    )
    # J5는 카메라 자리와, J1은 보드 방향과 같이 움직여 사진으로 가르지 못한다: 그 몫은 영점 핀과 게이지 재기가 본다
    for j, deg in ((4, 0.3),):
        d = np.zeros(6)
        d[j] = np.radians(deg)
        h = max(abs(tcp_height_error(model, q, d)) for _label, q in plan.checks)
        print(
            f"- 참고: J{j + 1} 영점이 {deg:g}° 어긋나면 밀기 자세 끝점 높이가 {h:.2f} mm까지 바뀐다 (사진으로 못 푼다)"
        )


if __name__ == "__main__":
    main()
