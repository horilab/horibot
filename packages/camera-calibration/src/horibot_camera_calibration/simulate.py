"""가짜 사진으로 풀이를 본다 (재는 날 전에): 찍을 자세 묶음(설계 코드의 `studies.calibration plan`이 쓴
build/calibration/plan.json)과 로봇 모델 파일로, 정해 둔 영점 어긋남과 카메라·보드 자리에서 칸 모서리 화소를 만들고
잡음을 더해 푼다. 영점 어긋남을 얼마나 되찾는지와, 되찾은 값으로 고친 뒤 밀기 자세(젠가)에서 끝점 높이가 얼마나
남는지를 본다.

가짜 사진은 실물처럼 만든다. 첫 판(2026-12-02)은 가림도 모형 오차도 없는 가짜 사진으로 기준을 지났고, 실물에서는
그리퍼가 화면의 왼쪽 절반을 가려 풀지 못했다.
- 가림: 그리퍼가 가리는 화면 왼쪽(계획의 `occluded_px`, 첫 판의 사진에서 잰 값)과 그 끝에서 OCCLUSION_LOSS_PX 안의
  칸 모서리는 찾지 못한다 (옆 마커가 가려 모서리를 못 낸다: 첫 판은 끝 654에서 x 683부터 찾혔다). 화면 가장자리
  EDGE_PX 안도 못 찾는다.
- 참값: 영점 어긋남은 J2 ~ J4가 ±MAX_DELTA_DEG, 사진으로 못 푸는 J1·J5도 ±OTHER_DELTA_DEG 어긋나 있다 (그 몫은 보드
  방향과 카메라 자리에 섞인다). 카메라 자리는 설계에서 ±CAMERA_NUDGE, 보드는 손으로 놓은 자리라 ±BOARD_NUDGE. 이
  폭에서 설계 모형이 칸 모서리 화소를 틀리는 크기가 첫 판의 실물(가운데 17, 가장 큰 36화소)과 비슷하다 (돌리면 찍는다).
  폭을 두 배로 한 경우도 본다 (자세 묶음이 모형 오차에 얼마나 버티는지).
- 읽은 각: 사진마다 관절 여섯이 ±READ_NOISE_DEG 다르게 서 있다 (백래시: 읽은 각과 실제 각의 차).
- 왜곡: 계획의 공장 왜곡 계수로 화소를 휘고(distort, OpenCV의 식), 풀이 쪽과 같은 함수(wrist.straighten)로 편다.
- 못 쓰는 사진: 모서리가 한 줄로만 보이는 사진을 일부러 섞는다 (풀이가 걸러 내는지).
- 보드 면: 풀이에는 "보드가 책상에 누워 있다"는 조건(solve.Desk, 계획의 보드 윗면 높이)을 준다. 참값의 보드는 그
  높이에서 ±BOARD_LIFT만큼 뜨고 기울어 있다.
- 풀이는 OpenCV의 처음 값에서 시작한다 (solve.initial). 렌즈 값은 참값과 같다고 보는 경우와, 공장 값이 0.5% 틀린 경우를
  본다.
- 끝점 높이: 컨트롤러가 되찾은 값으로 영점을 고친 뒤 남는 어긋남(J2 ~ J4의 참값 - 되찾은 값)으로, 밀기 자세에서 끝점의
  높이가 바뀌는 양이다. 통과 기준은 PASS_MM다 (0012: 젠가에 필요한 높이 반복 정밀도의 몫).

    uv run python -m horibot_camera_calibration.simulate [--plan <plan.json>] [--model <robot-model.json>]
        [--seeds 5] [--noise 0.5]
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from horibot_camera_calibration.board import Board
from horibot_camera_calibration.robot import Mat, RobotModel
from horibot_camera_calibration.solve import FIT_JOINTS, Desk, Intrinsics, View, project, solve
from horibot_camera_calibration.wrist import straighten

PLAN = Path("build/calibration/plan.json")
MODEL = Path("build/robot-model.json")
MAX_DELTA_DEG = 1.5  # 참값 영점 어긋남의 폭 [°] (J2 ~ J4)
OTHER_DELTA_DEG = 1.0  # 사진으로 못 푸는 J1·J5의 참값 영점 어긋남의 폭 [°]
CAMERA_NUDGE = (5.0, 1.5)  # 카메라 자리가 설계에서 벗어난 폭 [mm, °]
BOARD_NUDGE = (5.0, 3.0)  # 보드가 놓인 자리가 계획에서 벗어난 폭 [mm, °] (책상 면 안에서)
BOARD_LIFT = (
    0.3,
    0.1,
)  # 보드 윗면이 잰 높이와 책상 면에서 벗어난 폭 [mm, °] (두께 오차, 휨, 책상과 J1 축의 직각)
READ_NOISE_DEG = 0.1  # 사진마다 실제 각이 읽은 각에서 벗어난 폭 [°] (백래시)
NOISE_PX = 0.5  # 칸 모서리 화소 잡음의 표준 편차
EDGE_PX = 10.0  # 화면 가장자리에서 이만큼 안쪽만 보인다
OCCLUSION_LOSS_PX = 30.0  # 가림 끝에서 이만큼 안의 칸 모서리는 찾지 못한다
MIN_CORNERS = 6
PASS_MM = 0.2  # 밀기 자세에서 남는 끝점 높이의 상한 [mm]
OCCLUDER_GRAY = 60  # 가짜 사진에서 그리퍼가 가린 곳의 밝기


@dataclass(frozen=True)
class Plan:
    board: Board
    board_in_base: Mat
    camera_in_link5: Mat
    intrinsics: Intrinsics
    poses: list[tuple[str, Mat]]
    checks: list[tuple[str, Mat]]
    occluded_px: float = 0.0  # 그리퍼가 가리는 화면 왼쪽의 끝 [화소] (없으면 0)
    coeffs: Mat | None = None  # 공장 왜곡 계수 (OpenCV의 k1, k2, p1, p2, k3)

    @classmethod
    def load(cls, path: Path) -> Plan:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        b, c = data["board"], data["camera"]
        coeffs = c.get("coeffs")
        return cls(
            board=Board(b["cols"], b["rows"], b["square_m"], b["marker_m"], b["dictionary"]),
            board_in_base=np.asarray(b["board_in_base"], dtype=np.float64),
            camera_in_link5=np.asarray(data["camera_in_link5"], dtype=np.float64),
            intrinsics=Intrinsics(c["fx"], c["fy"], c["cx"], c["cy"], c["width"], c["height"]),
            poses=[(p["label"], np.asarray(p["q_rad"], dtype=np.float64)) for p in data["poses"]],
            checks=[
                (p["label"], np.asarray(p["q_rad"], dtype=np.float64)) for p in data["check_poses"]
            ],
            occluded_px=float(c.get("occluded_px", 0.0)),
            coeffs=None if coeffs is None else np.asarray(coeffs, dtype=np.float64),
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


def distort(pixels: Mat, K: Mat, coeffs: Mat | None) -> Mat:
    """왜곡 없는 화소 (n, 2)를 사진의 화소로 휜다: OpenCV의 식 (k1, k2, p1, p2, k3). wrist.straighten의 거꾸로다."""
    if coeffs is None or len(pixels) == 0:
        return pixels
    k1, k2, p1, p2, k3 = (float(v) for v in coeffs[:5])
    x = (pixels[:, 0] - K[0, 2]) / K[0, 0]
    y = (pixels[:, 1] - K[1, 2]) / K[1, 1]
    r2 = x * x + y * y
    radial = 1.0 + k1 * r2 + k2 * r2**2 + k3 * r2**3
    xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    return np.column_stack([xd * K[0, 0] + K[0, 2], yd * K[1, 1] + K[1, 2]])


@dataclass(frozen=True)
class Truth:
    """가짜 사진의 참값: 영점 어긋남 (6,) [rad], 카메라 자리, 보드 자리."""

    delta: Mat
    X: Mat
    Z: Mat


def truth(plan: Plan, rng: np.random.Generator, scale: float = 1.0) -> Truth:
    """참값을 마구 고른다 (scale은 폭에 곱한다)."""
    delta = np.zeros(6)
    delta[list(FIT_JOINTS)] = np.radians(
        rng.uniform(-MAX_DELTA_DEG, MAX_DELTA_DEG, len(FIT_JOINTS)) * scale
    )
    for j in (0, 4):
        delta[j] = np.radians(rng.uniform(-OTHER_DELTA_DEG, OTHER_DELTA_DEG) * scale)
    X = _nudge(plan.camera_in_link5, rng, CAMERA_NUDGE[0] * scale, CAMERA_NUDGE[1] * scale)
    Z = _nudge(
        plan.board_in_base, rng, BOARD_NUDGE[0] * scale, BOARD_NUDGE[1] * scale, yaw_only=True
    )
    # 책상 면에서 조금 뜨고 기운다 (풀이의 보드 면 조건은 이 몫만큼 틀린 조건이다)
    angle = rng.uniform(0.0, 2.0 * np.pi)
    tilt = np.radians(rng.uniform(-BOARD_LIFT[1], BOARD_LIFT[1]) * scale)
    lean = np.eye(4)
    lean[:3, :3] = Rotation.from_rotvec(
        np.array([np.cos(angle), np.sin(angle), 0.0]) * tilt
    ).as_matrix()
    lean[2, 3] = rng.uniform(-BOARD_LIFT[0], BOARD_LIFT[0]) * scale * 1e-3
    Z = lean @ Z
    return Truth(delta, X, Z)


def seen_corners(plan: Plan, pixels: Mat, depth: Mat) -> NDArray[np.bool_]:
    """사진의 화소 가운데 찾을 수 있는 칸 모서리: 카메라 앞, 화면 안, 그리퍼가 가리는 곳과 그 끝 둘레 밖."""
    w, h = plan.intrinsics.width, plan.intrinsics.height
    left = max(EDGE_PX, plan.occluded_px + OCCLUSION_LOSS_PX if plan.occluded_px > 0 else 0.0)
    return (
        (depth > 0.05)
        & (pixels[:, 0] > left)
        & (pixels[:, 0] < w - EDGE_PX)
        & (pixels[:, 1] > EDGE_PX)
        & (pixels[:, 1] < h - EDGE_PX)
    )


def views(
    plan: Plan,
    model: RobotModel,
    true: Truth,
    K: Mat,
    rng: np.random.Generator,
    noise: float,
) -> tuple[list[View], list[float]]:
    """자세마다 보일 칸 모서리와 잡음 섞인 화소, 그리고 설계 모형(계획의 카메라·보드 자리, 영점 0)이 그 모서리 화소를
    틀린 크기 [화소, 자세마다 가운데 값]. 사진의 관절 각은 읽은 각이다 (실제 각 = 읽은 각 + 영점 어긋남 + 백래시)."""
    out, errors = [], []
    K0 = plan.intrinsics.matrix()
    for _label, q in plan.poses:
        slack = np.radians(rng.uniform(-READ_NOISE_DEG, READ_NOISE_DEG, 6))
        actual = true.delta + slack
        camera = model.link5(q, actual) @ true.X
        in_board = np.linalg.inv(true.Z) @ camera
        if in_board[2, 3] >= 0.0:  # 보드의 z는 보드 속을 본다: 카메라가 보드 앞(-z)에 있어야 보인다
            continue
        flat, depth = project(model, plan.board, true.X, true.Z, actual, q, K)
        pixels = distort(flat, K, plan.coeffs)
        ids = np.flatnonzero(seen_corners(plan, pixels, depth))
        if len(ids) == 0:
            continue
        guess, _ = project(
            model, plan.board, plan.camera_in_link5, plan.board_in_base, np.zeros(6), q, K0
        )
        errors.append(float(np.median(np.linalg.norm(guess[ids] - flat[ids], axis=1))))
        found = pixels[ids] + rng.normal(0.0, noise, (len(ids), 2))
        out.append(View(q, ids.astype(np.int64), straighten(found, K0, plan.coeffs)))
    return out, errors


def one_row(plan: Plan, view: View) -> View:
    """사진에서 칸 모서리 한 줄만 남긴 것 (가림 끝에 걸려 한 줄만 보인 사진: 풀이가 걸러야 한다)."""
    row = view.ids // (plan.board.cols - 1)
    keep = row == np.bincount(row).argmax()
    return View(view.q, view.ids[keep], view.pixels[keep])


def tcp_height_error(model: RobotModel, q: Mat, residual: Mat) -> float:
    """영점을 고친 뒤 남은 어긋남 residual [rad]로 자세 q의 끝점 높이가 바뀌는 양 [mm]."""
    return float((model.tcp(q, residual)[2, 3] - model.tcp(q)[2, 3]) * 1e3)


def desk_of(plan: Plan) -> Desk:
    """풀이에 줄 보드 면 조건: 계획의 보드 윗면 높이."""
    return Desk(top=float(plan.board_in_base[2, 3]))


def run(
    plan: Plan,
    model: RobotModel,
    seed: int,
    noise: float,
    fx_error: float,
    scale: float = 1.0,
    desk: bool = True,
) -> dict:
    rng = np.random.default_rng(seed)
    true = truth(plan, rng, scale)
    true_k = plan.intrinsics
    K = np.array(
        [
            [true_k.fx * (1 + fx_error), 0.0, true_k.cx],
            [0.0, true_k.fy * (1 + fx_error), true_k.cy],
            [0.0, 0.0, 1.0],
        ]
    )
    seen, errors = views(plan, model, true, K, rng, noise)
    full = sum(len(v.ids) == len(plan.board.corners()) for v in seen)
    # 한 줄만 보인 사진 둘을 섞는다: 풀이가 멈추지 않고 걸러야 한다
    mixed = [*seen, *(one_row(plan, v) for v in seen[:2])]
    sol = solve(model, plan.board, mixed, plan.intrinsics, desk=desk_of(plan) if desk else None)
    residual = np.zeros(6)
    fit = list(FIT_JOINTS)
    residual[fit] = true.delta[fit] - sol.delta[fit]
    heights = [abs(tcp_height_error(model, q, residual)) for _label, q in plan.checks]
    return {
        "views": sol.views,
        "skipped": sol.skipped,
        "full": full,
        "points": sol.points,
        "rms_px": sol.rms_px,
        "delta_true_deg": np.degrees(true.delta[fit]),
        "delta_found_deg": np.degrees(sol.delta[fit]),
        "camera_error_mm": float(np.linalg.norm(sol.camera_in_link5[:3, 3] - true.X[:3, 3]) * 1e3),
        "height_mm": max(heights),
        "model_error_px": (float(np.median(errors)), float(np.max(errors))) if errors else None,
        "std": sol.std,
    }


def render(
    board: Board, K: Mat, to_camera: Mat, size: tuple[int, int], occluded_px: float = 0.0
) -> NDArray[np.uint8]:
    """카메라에서 본 보드(to_camera: 보드 → 카메라, 4 × 4)를 그린 컬러 사진. 보드 밖은 책상 회색이고, 그리퍼가 가리는
    화면 왼쪽(occluded_px까지)은 어둡게 덮는다."""
    pps, margin = 60, 30  # 보드 그림의 칸당 화소와 테두리
    picture = board.image(pps, margin)
    # 보드 그림 화소 → 보드 좌표 [m] → 사진 화소
    to_board = np.array(
        [
            [board.square / pps, 0.0, -margin * board.square / pps],
            [0.0, board.square / pps, -margin * board.square / pps],
            [0.0, 0.0, 1.0],
        ]
    )
    plane = K @ np.column_stack([to_camera[:3, 0], to_camera[:3, 1], to_camera[:3, 3]])
    H = plane @ to_board
    gray = cv2.warpPerspective(
        picture, H, size, flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=150
    )
    if occluded_px > 0:
        gray[:, : round(occluded_px)] = OCCLUDER_GRAY
    return np.asarray(cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR), dtype=np.uint8)


def write_records(
    plan: Plan, model: RobotModel, script: Path, robot_toml: Path, out: Path, seed: int = 0
) -> dict[str, Any]:
    """순서 파일을 돈 가짜 실행 기록과 D405 기록을 쓴다 (풀이 도구 wrist와 지켜보기 watch를 끝에서 끝까지 본다).

    - 실행 기록: 쉬는 자세에서 순서대로 움직이기는 가장 많이 도는 관절이 15°/s로 곧게, 버티기는 그 시간만큼, 멈춤과
      그리퍼는 2초, 식히기는 0.5초. 100 Hz 박자마다 관절 서보 값(읽은 각, 반올림)을 남긴다.
    - D405 기록: 처음부터 끝까지 초당 5장. 실제 관절 각 = 읽은 각 + 영점 어긋남(truth)으로 보드를 그리고, 그리퍼가
      가리는 화면 왼쪽을 덮는다. 카메라와 보드는 설계 자리에서 run()처럼 옮긴다. 왜곡은 넣지 않는다 (렌즈 값에 0을 쓴다).
    돌려주는 것: 참값 (영점 어긋남 [°]).
    """
    import tomllib

    rng = np.random.default_rng(seed)
    true = truth(plan, rng)
    K = plan.intrinsics.matrix()
    size = (plan.intrinsics.width, plan.intrinsics.height)
    robot = tomllib.loads(robot_toml.read_text(encoding="utf-8"))
    text = script.read_text(encoding="utf-8")
    steps = tomllib.loads(text)["steps"]
    names = ("j1", "j2", "j3", "j4", "j5", "j6")
    step_rad = 2 * np.pi / 4096

    def raw_of(q: Mat) -> list[int]:
        out_raw = []
        for k, name in enumerate(names):
            c = robot["joints"][name]
            value = c["zero_raw"] + c["direction"] * (q[k] - np.radians(c["pin_deg"])) / step_rad
            out_raw.append(round(float(value)))
        return out_raw

    def read_of(raw: list[int]) -> Mat:
        return np.array(
            [
                np.radians(robot["joints"][name]["pin_deg"])
                + robot["joints"][name]["direction"]
                * (r - robot["joints"][name]["zero_raw"])
                * step_rad
                for name, r in zip(names, raw, strict=True)
            ]
        )

    run_dir, cam_dir = out / "run", out / "camera"
    for d in (run_dir, cam_dir):
        d.mkdir(parents=True, exist_ok=True)
        for old in d.iterdir():
            old.unlink()
    t0 = 1_800_000_000.0
    q = model.poses["rest"].copy()
    t = 0.0
    dt = 0.01
    rows: list[tuple[float, str, list[int]]] = []
    for number, step in enumerate(steps, 1):
        label = f"{number}-{next(iter(step))}"
        if "move" in step:
            target = q.copy()
            if isinstance(step["move"], str):
                target = model.poses[step["move"]].copy()
            else:
                for name, deg in step["move"].items():
                    target[names.index(name)] = np.radians(deg)
            seconds = max(float(np.degrees(np.abs(target - q)).max()) / 15.0, dt)
            ticks = int(np.ceil(seconds / dt))
            for k in range(1, ticks + 1):
                rows.append((t + k * dt, label, raw_of(q + (target - q) * k / ticks)))
            t += ticks * dt
            q = target
            continue
        seconds = float(step.get("hold_s", 2.0 if ("pause" in step or "grip" in step) else 0.5))
        ticks = int(np.ceil(seconds / dt))
        raw = raw_of(q)
        for k in range(1, ticks + 1):
            rows.append((t + k * dt, label, raw))
        t += ticks * dt
    # 사진: 처음부터 끝까지 0.2초마다 (실물의 화면 보기처럼 움직이는 동안에도 찍힌다)
    times = np.array([row[0] for row in rows])
    frames = []
    last: tuple[list[int], NDArray[np.uint8]] | None = None
    for when in np.arange(0.1, t, 0.2):
        raw = rows[min(int(np.searchsorted(times, when)), len(rows) - 1)][2]
        if last is None or last[0] != raw:
            camera = model.link5(read_of(raw), true.delta) @ true.X
            to_camera = np.linalg.inv(camera) @ true.Z
            last = (raw, render(plan.board, K, to_camera, size, plan.occluded_px))
        name = f"{round((t0 + when) * 1000)}_color.jpg"
        noisy = np.clip(last[1] + rng.normal(0, 2.0, last[1].shape), 0, 255).astype(np.uint8)
        cv2.imwrite(str(cam_dir / name), noisy, [cv2.IMWRITE_JPEG_QUALITY, 90])
        frames.append((t0 + when, name))
    with (run_dir / "samples.csv").open("w", encoding="utf-8", newline="") as f:
        f.write("t_s,step," + ",".join(f"{name}_position" for name in names) + "\n")
        for when, label, raw in rows:
            f.write(f"{when:.3f},{label}," + ",".join(map(str, raw)) + "\n")
    (run_dir / "meta.json").write_text(
        json.dumps(
            {"t0_unix_s": t0, "script": text, "robot_toml": robot_toml.read_text(encoding="utf-8")},
            ensure_ascii=False,
        ),
        encoding="utf-8",
    )
    with (cam_dir / "frames.csv").open("w", encoding="utf-8", newline="") as f:
        f.write("captured,received,depth_no,color_no,seq,color,depth\n")
        for k, (when, name) in enumerate(frames):
            f.write(f"{when:.4f},{when:.4f},{k},{k},{k},{name},\n")
    i = plan.intrinsics
    (cam_dir / "meta.json").write_text(
        json.dumps(
            {
                "width": i.width,
                "height": i.height,
                "intrinsics": {
                    "color": {
                        "fx": i.fx,
                        "fy": i.fy,
                        "cx": i.cx,
                        "cy": i.cy,
                        "width": i.width,
                        "height": i.height,
                        "model": "none",
                        "coeffs": [0, 0, 0, 0, 0],
                    }
                },
            }
        ),
        encoding="utf-8",
    )
    return {
        "delta_deg": np.degrees(true.delta[list(FIT_JOINTS)]).tolist(),
        "frames": len(frames),
        "ticks": len(rows),
        "seconds": t,
    }


CASES = (
    ("실물 크기의 오차, 렌즈 값이 맞을 때", 1.0, 0.0),
    ("실물 크기의 오차, 렌즈 값이 0.5% 틀릴 때", 1.0, 0.005),
    ("오차 두 배, 렌즈 값이 맞을 때", 2.0, 0.0),
)


def main() -> int:
    parser = argparse.ArgumentParser(description="가짜 사진으로 캘리브레이션 풀이를 본다")
    parser.add_argument("--plan", type=Path, default=PLAN)
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--noise", type=float, default=NOISE_PX)
    parser.add_argument(
        "--records",
        type=Path,
        help="순서 파일을 돈 가짜 기록을 이 폴더에 쓰고 풀이 도구(wrist)로 끝에서 끝까지 푼다",
    )
    parser.add_argument(
        "--script", type=Path, default=Path("data/scripts/calibration/wrist-d405.toml")
    )
    args = parser.parse_args()
    plan = Plan.load(args.plan)
    model = RobotModel.load(args.model)
    if args.records is not None:
        from horibot_camera_calibration import wrist

        true = write_records(plan, model, args.script, Path("data/robot.toml"), args.records)
        print(
            f"## 가짜 기록: 박자 {true['ticks']}, 사진 {true['frames']}장, 순서 {true['seconds'] / 60:.1f}분 (멈춤 2초), "
            f"영점 참값 [°] {', '.join(f'{v:+.3f}' for v in true['delta_deg'])}"
        )
        wrist.report(
            wrist.RunRecord.load(args.records / "run"),
            wrist.CameraRecord.load(args.records / "camera"),
            model,
        )
        return 0
    joints = ", ".join(f"J{j + 1}" for j in FIT_JOINTS)
    worst = 0.0
    for title, scale, fx_error in CASES:
        print(
            f"## {title}: 자세 {len(plan.poses)}개, 가림 끝 {plan.occluded_px:g}화소, 화소 잡음 {args.noise:g}, "
            f"영점 참값 ±{MAX_DELTA_DEG * scale:g}° ({joints}), 읽은 각 ±{READ_NOISE_DEG:g}°"
        )
        for seed in range(args.seeds):
            r = run(plan, model, seed, args.noise, fx_error, scale)
            found = ", ".join(
                f"{t:+.3f}→{f:+.3f}"
                for t, f in zip(r["delta_true_deg"], r["delta_found_deg"], strict=True)
            )
            err = r["model_error_px"]
            print(
                f"- 씨앗 {seed}: 사진 {r['views']}장 (다 보인 것 {r['full']}, 걸러 낸 것 {r['skipped']}), "
                f"모서리 {r['points']}개, 모형 오차 {err[0]:.0f}/{err[1]:.0f}화소, 남은 화소 {r['rms_px']:.2f}, "
                f"영점 [°] {found}, 카메라 자리 {r['camera_error_mm']:.2f} mm, "
                f"밀기 자세 끝점 높이 {r['height_mm']:.3f} mm"
            )
            if scale == 1.0 and fx_error == 0.0:
                worst = max(worst, r["height_mm"])
    ok = worst <= PASS_MM
    print(
        f"- 기준: 실물 크기의 오차에서 렌즈 값이 맞을 때 밀기 자세 끝점 높이 {PASS_MM:g} mm 안 "
        f"(가장 나쁜 씨앗 {worst:.3f} mm) → {'지난다' if ok else '못 지난다'}"
    )
    print(
        "- 모형 오차는 설계 모형이 칸 모서리 화소를 틀린 크기다 (자세마다 가운데 값의 가운데/가장 큰). 첫 판 실물: 17/36"
    )
    # J5는 카메라 자리와, J1은 보드 방향과 같이 움직여 사진으로 가르지 못한다: 그 몫은 영점 핀과 게이지 재기가 본다
    for j, deg in ((4, 0.3),):
        d = np.zeros(6)
        d[j] = np.radians(deg)
        h = max(abs(tcp_height_error(model, q, d)) for _label, q in plan.checks)
        print(
            f"- 참고: J{j + 1} 영점이 {deg:g}° 어긋나면 밀기 자세 끝점 높이가 {h:.2f} mm까지 바뀐다 (사진으로 못 푼다)"
        )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
