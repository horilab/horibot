"""재는 날의 기록으로 손목 D405 캘리브레이션을 푼다 (docs/decisions/0049).

컨트롤러의 실행 기록(순서 파일, 박자마다 관절 값)과 D405 화면 보기의 기록(장마다 찍은 때, 컬러 사진, 카메라가 낸
렌즈 값)을 시각으로 맞춘다. 보드를 찍은 버티기마다 팔이 서 있던 동안의 사진에서 칸 모서리를 찾아 한꺼번에 푼다
(solve). 순서가 도는 중에도 그때까지의 기록으로 돈다 (보드를 치우기 전에 보드 사진이 쓸 만한지 본다).

    uv run python -m horibot_camera_calibration.wrist <실행 기록 폴더> <D405 기록 폴더>
        [--model build/robot-model.json] [--out build/calibration/<실행 기록 이름>.json] [--fit-intrinsics]

- 단계: 순서 파일의 버티기 단계 가운데 `# 사진: …` 주석이 달린 것 (studies/calibration.py가 단다). 실행 기록의
  meta.json에 순서 파일이 그대로 남고, samples.csv의 step 칸(`<번호>-hold`)이 그 단계의 박자다.
- 시각: 사진의 찍은 때(카메라 파이 시계의 유닉스 시각) − 실행 기록의 t0_unix_s = 실행 기록의 t_s. 두 파이는 시각
  서버에 맞춘다 (0039: 시계 오차 한도 1 ms 안).
- 고르기: 버티기 시작에서 SETTLE_S 뒤부터 끝 EDGE_S 앞까지 찍은 장 가운데, 그 앞뒤 STILL_S 동안 여섯 관절의 서보
  값이 모두 STILL_STEPS칸 안에 있던 장. 버티기마다 고른 장에서 찾은 칸 모서리 화소를 평균해 사진 한 장으로 보고,
  관절 값도 고른 장의 때에 읽은 값의 평균을 쓴다.
- 관절 각: 서보 값을 실행 기록에 남은 로봇 설정(robot.toml)의 영점으로 바꾼다 (컨트롤러의 Calibration::angle_at).
- 렌즈 값: D405 기록의 meta.json에 카메라가 낸 공장 값(컬러)을 쓴다. 없으면 멈춘다. 왜곡 계수가 0이 아니면 칸
  모서리 화소를 먼저 편다 (straighten).
- 쓰는 사진: 칸 모서리가 6개 이상이고 한 줄이 아닌 것 (solve.usable). 나머지는 까닭과 함께 알리고 뺀다.
- 홈 자세 사진: 보드가 보이면 버틴 때마다 PnP로 보드 자리를 내어 견준다 (같은 자세로 돌아왔을 때 화면이 얼마나
  같은가, 0042의 홈 자세 사진).
- 그리퍼 상자: 그 버티기 동안 읽은 그리퍼 열림 폭 (40 mm 상자를 쥔 값, 캘리퍼스 값과 견준다).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import tomllib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from numpy.typing import NDArray

from horibot_camera_calibration.board import Board
from horibot_camera_calibration.robot import Mat, RobotModel
from horibot_camera_calibration.solve import (
    FIT_JOINTS,
    Desk,
    Intrinsics,
    Solution,
    View,
    board_pnp,
    resampled,
    solve,
    spread,
    usable,
)

PHOTO = (
    "# 사진: "  # 순서 파일에서 사진을 고를 버티기 단계의 주석 머리 (studies/calibration.py의 PHOTO)
)
BOARD_NOTE = "보드 "  # 보드 사진 단계의 주석 앞머리
SETTLE_S = 0.8  # 버티기 시작에서 이만큼 지난 장부터 본다 (멈춘 뒤 흔들림)
EDGE_S = 0.2  # 버티기 끝 이만큼 앞까지 본다
STILL_S = 0.3  # 장의 앞뒤 이만큼 동안 관절이 서 있어야 한다
STILL_STEPS = 1  # 그동안 서보 값이 이 칸 안에서만 움직였다
RAD_PER_STEP = 2.0 * math.pi / 4096.0
JOINTS = ("j1", "j2", "j3", "j4", "j5", "j6")
GRIPPER = "gripper"
BOARD = Board()  # 가진 보드 (board.py): 7 × 5칸, 칸 25 mm, 마커 18 mm, DICT_4X4_50
# 책상에서 보드 윗면까지 [mm]: 보드 두께 (캘리퍼스, 2026-12-02). 풀이에 "보드는 책상에 누워 있다"는 조건으로 준다
BOARD_TOP_MM = 4.91


def photo_steps(script: str) -> dict[int, str]:
    """순서 파일에서 `# 사진: …` 주석이 달린 버티기 단계: 단계 번호(1부터, 실행 기록의 step 칸과 같다) → 주석."""
    out: dict[int, str] = {}
    n = 0
    for line in script.splitlines():
        text = line.strip()
        if text == "[[steps]]":
            n += 1
        elif n and text.startswith("hold_s") and PHOTO in text:
            out[n] = text.split(PHOTO, 1)[1].strip()
    return out


def joint_angle(calibration: dict[str, Any], raw: NDArray[np.float64]) -> NDArray[np.float64]:
    """서보 값 → 관절 각 [rad]: pin + direction × (raw − zero_raw) × 한 칸 (crates/controller의 Calibration)."""
    pin = math.radians(float(calibration["pin_deg"]))
    return (
        pin
        + float(calibration["direction"]) * (raw - float(calibration["zero_raw"])) * RAD_PER_STEP
    )


@dataclass
class RunRecord:
    """실행 기록 (records/run/<…>): 순서 파일, 박자마다 시각 [s], 단계, 관절 서보 값과 각."""

    folder: Path
    t0_unix_s: float
    script: str
    t: NDArray[np.float64]
    steps: list[str]
    raw: NDArray[np.float64]  # (n, 6)
    q: NDArray[np.float64]  # (n, 6) [rad]
    gripper_mm: (
        NDArray[np.float64] | None
    )  # (n,) 그리퍼 열림 폭 [mm] (그리퍼를 켜지 않은 순서면 None)

    @classmethod
    def load(cls, folder: Path) -> RunRecord:
        meta = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
        t0 = meta.get("t0_unix_s")
        if t0 is None:
            raise ValueError(
                f"{folder.name}: meta.json에 t0_unix_s가 없다 (시각을 남기기 전의 컨트롤러이거나 시작 전이다)"
            )
        robot = tomllib.loads(meta["robot_toml"])
        with (folder / "samples.csv").open(encoding="utf-8", newline="") as f:
            reader = csv.reader(f)
            header = next(reader)
            rows = [row for row in reader if len(row) == len(header)]
        column = {name: k for k, name in enumerate(header)}
        raw = np.array(
            [[float(row[column[f"{j}_position"]]) for j in JOINTS] for row in rows],
            dtype=np.float64,
        ).reshape(-1, 6)
        q = (
            np.column_stack(
                [joint_angle(robot["joints"][j], raw[:, k]) for k, j in enumerate(JOINTS)]
            )
            if len(rows)
            else np.zeros((0, 6))
        )
        gripper_mm = None
        if f"{GRIPPER}_position" in column and "gripper" in robot:
            g = robot["gripper"]
            graw = np.array([float(row[column[f"{GRIPPER}_position"]]) for row in rows])
            # 열림 폭 = 2 × 피니언 반지름 × 각 (닫혀 맞닿은 자리가 영점이다, crates/controller의 그리퍼)
            angle = float(g["direction"]) * (graw - float(g["zero_raw"])) * RAD_PER_STEP
            gripper_mm = 2.0 * float(g["pinion_radius_mm"]) * angle
        return cls(
            folder=folder,
            t0_unix_s=float(t0),
            script=meta["script"],
            t=np.array([float(row[column["t_s"]]) for row in rows]),
            steps=[row[column["step"]] for row in rows],
            raw=raw,
            q=q,
            gripper_mm=gripper_mm,
        )

    def window(self, step: int) -> tuple[float, float] | None:
        """단계(번호)가 돈 동안의 처음과 끝 박자 시각 [s] (아직 오지 않았으면 None)."""
        label = f"{step}-"
        at = [k for k, s in enumerate(self.steps) if s.startswith(label)]
        return (float(self.t[at[0]]), float(self.t[at[-1]])) if at else None

    def still(self, t: float) -> NDArray[np.bool_] | None:
        """시각 t의 앞뒤 STILL_S 동안 여섯 관절이 다 서 있었나 (그 박자들의 줄 표시). 서 있지 않았으면 None."""
        near = (self.t >= t - STILL_S) & (self.t <= t + STILL_S)
        if near.sum() < 2:
            return None
        spread = self.raw[near].max(axis=0) - self.raw[near].min(axis=0)
        return near if float(spread.max()) <= STILL_STEPS else None


@dataclass
class CameraRecord:
    """D405 화면 보기의 기록 (records/camera/<…>_d405-view-<파이>): 장마다 찍은 때 [유닉스 s]와 컬러 사진, 렌즈 값."""

    folder: Path
    captured: NDArray[np.float64]
    color: list[str]
    lens: dict[str, Any] | None

    @classmethod
    def load(cls, folder: Path) -> CameraRecord:
        captured, color = [], []
        with (folder / "frames.csv").open(encoding="utf-8", newline="") as f:
            for row in csv.DictReader(f):
                if row.get("captured") and row.get("color"):
                    captured.append(float(row["captured"]))
                    color.append(row["color"])
        meta_path = folder / "meta.json"
        meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
        lens = (meta.get("intrinsics") or {}).get("color")
        return cls(folder, np.array(captured), color, lens)

    def intrinsics(self) -> Intrinsics:
        if self.lens is None:
            raise ValueError(
                f"{self.folder.name}: meta.json에 카메라가 낸 렌즈 값이 없다 (렌즈 값을 싣기 전의 카메라 파이)"
            )
        k = self.lens
        return Intrinsics(k["fx"], k["fy"], k["cx"], k["cy"], int(k["width"]), int(k["height"]))

    def distortion(self) -> NDArray[np.float64] | None:
        """편 화소로 바꿀 왜곡 계수 (OpenCV 순서 k1, k2, p1, p2, k3). 다 0이면 None."""
        coeffs = np.asarray((self.lens or {}).get("coeffs") or [], dtype=np.float64)
        return None if coeffs.size == 0 or not np.any(np.abs(coeffs) > 0) else coeffs


@dataclass
class Hold:
    """사진을 찍은 버티기 하나: 단계 번호, 주석, 고른 장(실행 기록 시각, 파일), 관절 각의 평균 [rad]."""

    step: int
    note: str
    frames: list[tuple[float, Path]] = field(default_factory=list)
    q: Mat | None = None
    window: tuple[float, float] | None = None
    total: int = 0  # 버티기 안에 찍힌 장 (고르기 전)


def holds(run: RunRecord, camera: CameraRecord) -> list[Hold]:
    """사진을 찍은 버티기마다 팔이 서 있던 동안의 장."""
    t_cam = camera.captured - run.t0_unix_s
    out = []
    for step, note in sorted(photo_steps(run.script).items()):
        h = Hold(step, note, window=run.window(step))
        if h.window is not None:
            begin, end = h.window
            inside = np.flatnonzero((t_cam >= begin + SETTLE_S) & (t_cam <= end - EDGE_S))
            h.total = len(inside)
            rows = np.zeros(len(run.t), dtype=bool)
            for k in inside:
                near = run.still(float(t_cam[k]))
                if near is not None:
                    h.frames.append((float(t_cam[k]), camera.folder / camera.color[k]))
                    rows |= near
            if h.frames:
                h.q = run.q[rows].mean(axis=0)
        out.append(h)
    return out


def straighten(pixels: Mat, K: Mat, distortion: NDArray[np.float64] | None) -> Mat:
    """사진의 화소 (n, 2)를 왜곡 없는 화소로 편다. 왜곡을 다루는 곳은 여기와 simulate.distort 둘뿐이다.

    D405가 내는 컬러의 왜곡 계수(librealsense의 inverse_brown_conrady)는 OpenCV의 계수(k1, k2, p1, p2, k3)와 같은
    뜻이다: 편 점에 OpenCV의 식을 걸면 사진의 화소가 나온다. hori2의 pyrealsense2 2.59.2에서 같은 계수로
    rs2_project_point_to_pixel이 OpenCV의 식과 0.01화소 안에서 같았다 (2026-12-02)."""
    if distortion is None or len(pixels) == 0:
        return pixels
    out = cv2.undistortPoints(pixels.reshape(-1, 1, 2), K, distortion, P=K)
    return np.asarray(out, dtype=np.float64).reshape(-1, 2)


@dataclass
class BoardView:
    """버티기 하나의 보드 사진: 풀이에 넣는 사진, 장마다 같은 모서리 화소의 흔들림 [화소]."""

    hold: Hold
    view: View
    frames: int
    jitter_px: float


def board_view(
    hold: Hold,
    board: Board,
    K: Mat | None = None,
    distortion: NDArray[np.float64] | None = None,
    min_corners: int = 6,
) -> BoardView | None:
    """버티기의 장마다 칸 모서리를 찾아, 장 반 넘게에서 보인 모서리의 화소를 평균한다."""
    if hold.q is None:
        return None
    found: dict[int, list[NDArray[np.float64]]] = {}
    used = 0
    for _t, path in hold.frames:
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if image is None:
            continue
        ids, pixels = board.detect(np.asarray(image, dtype=np.uint8))
        if len(ids) == 0:
            continue
        if K is not None:
            pixels = straighten(pixels, K, distortion)
        used += 1
        for i, p in zip(ids, pixels, strict=True):
            found.setdefault(int(i), []).append(np.asarray(p, dtype=np.float64))
    keep = sorted(i for i, ps in found.items() if len(ps) * 2 > used)
    if used == 0 or len(keep) < min_corners:
        return None
    mean = np.array([np.mean(found[i], axis=0) for i in keep])
    jitter = max(
        float(np.max(np.linalg.norm(np.array(found[i]) - mean[n], axis=1)))
        for n, i in enumerate(keep)
    )
    return BoardView(hold, View(hold.q, np.array(keep, dtype=np.int64), mean), used, jitter)


def board_pose(view: View, board: Board, K: Mat) -> Mat | None:
    """사진 한 장에서 PnP로 낸 카메라에서 본 보드 (4 × 4, m). 모서리가 적거나 한 줄이면 None."""
    pose = board_pnp(board, view, K)
    if pose is None:
        return None
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = pose
    return T


def residuals_px(model: RobotModel, board: Board, sol: Solution, view: View) -> float:
    """풀이로 다시 투영한 칸 모서리와 사진의 어긋남 [화소, RMS]."""
    from horibot_camera_calibration.solve import project

    pixels, _ = project(
        model,
        board,
        sol.camera_in_link5,
        sol.board_in_base,
        np.zeros(6),
        sol.actual(view.q),
        sol.intrinsics.matrix(),
    )
    return float(np.sqrt(np.mean(np.sum((pixels[view.ids] - view.pixels) ** 2, axis=1))))


def report(
    run: RunRecord,
    camera: CameraRecord,
    model: RobotModel,
    fit_intrinsics: bool = False,
    board_top_mm: float | None = BOARD_TOP_MM,
) -> dict[str, Any]:
    """기록을 풀고 사람이 읽을 줄을 찍는다. 결과(풀이와 고른 사진)를 돌려준다. board_top_mm는 보드 면 조건의 높이다
    (None이면 조건 없이 푼다)."""
    K0 = camera.intrinsics()
    distortion = camera.distortion()
    all_holds = holds(run, camera)
    boards = [h for h in all_holds if h.note.startswith(BOARD_NOTE)]
    print(f"## 기록: 실행 {run.folder.name}, D405 {camera.folder.name}")
    print(
        f"- 사진 단계 {len(all_holds)}개 (보드 {len(boards)}), 돈 단계 {sum(h.window is not None for h in all_holds)}, "
        f"렌즈 값 fx {K0.fx:.1f} fy {K0.fy:.1f} cx {K0.cx:.1f} cy {K0.cy:.1f} ({K0.width}×{K0.height})"
        + (
            f", 왜곡 계수 {np.round(distortion, 4).tolist()}"
            if distortion is not None
            else ", 왜곡 0"
        )
    )
    views: list[BoardView] = []
    for h in boards:
        if h.window is None:
            continue
        bv = board_view(h, BOARD, K0.matrix(), distortion, min_corners=1)
        if bv is None:
            why = "서 있던 장 없음" if not h.frames else "보드를 못 찾음"
            print(f"  - 못 씀: {h.note} (찍힌 장 {h.total}, 서 있던 장 {len(h.frames)}: {why})")
            continue
        if not usable(BOARD, bv.view):
            print(
                f"  - 못 씀: {h.note} (칸 모서리 {len(bv.view.ids)}개, 좁은 쪽으로 퍼진 정도 "
                f"{spread(BOARD, bv.view.ids):.2f}칸: 적거나 한 줄로만 보인다)"
            )
            continue
        views.append(bv)
    out: dict[str, Any] = {
        "run": run.folder.name,
        "camera": camera.folder.name,
        "lens": camera.lens,
        "holds": [
            {"step": h.step, "note": h.note, "frames": len(h.frames), "total": h.total}
            for h in all_holds
        ],
    }
    if len(views) >= 3:
        desk = None if board_top_mm is None else Desk(top=board_top_mm * 1e-3)
        seen = [v.view for v in views]
        sol = solve(model, BOARD, seen, K0, fit_intrinsics=fit_intrinsics, desk=desk)
        spread_rad = resampled(model, BOARD, seen, K0, sol, desk)
        print(
            f"- 풀이: 사진 {sol.views}장, 모서리 {sol.points}개, 남은 화소 {sol.rms_px:.2f} (RMS)"
            + (" (렌즈 값도 풀었다)" if fit_intrinsics else " (렌즈 값은 공장 값)")
        )
        found = ", ".join(
            f"J{j + 1} {math.degrees(sol.delta[j]):+.3f}° ± {sol.std.get(f'J{j + 1} [°]', math.nan):.3f}"
            for j in FIT_JOINTS
        )
        print(f"- 영점 어긋남 (읽은 각에 더할 값, ± 야코비안의 표준 편차): {found}")
        print(
            "- 사진을 다시 뽑아 푼 흩어짐 (이쪽이 실제 오차에 가깝다): "
            + ", ".join(f"J{j + 1} ±{math.degrees(spread_rad[j]):.3f}°" for j in FIT_JOINTS)
            + (
                f" | 보드 면 조건: 윗면 {board_top_mm:g} mm, 기울기 0"
                if desk is not None
                else " | 보드 면 조건 없음"
            )
        )
        # 보드 좌표의 원점은 칸 무늬 면(보드 윗면)에 있다
        top_mm = float(sol.board_in_base[2, 3]) * 1e3
        print(
            f"- 보드 윗면 높이 {top_mm:.2f} mm (책상 0, 캘리퍼스로 잰 보드 두께와 견준다), "
            f"카메라 자리 표준 편차 {sol.std.get('X t [mm]', math.nan):.2f} mm"
        )
        worst = sorted(
            ((residuals_px(model, BOARD, sol, v.view), v) for v in views), key=lambda x: -x[0]
        )[:3]
        print(
            "- 어긋남이 큰 사진: "
            + ", ".join(f"{v.hold.note} {r:.2f}화소 (흔들림 {v.jitter_px:.2f})" for r, v in worst)
        )
        out["solution"] = {
            "camera_in_link5": sol.camera_in_link5.tolist(),
            "board_in_base": sol.board_in_base.tolist(),
            "delta_deg": [math.degrees(v) for v in sol.delta],
            "intrinsics": sol.intrinsics.__dict__,
            "rms_px": sol.rms_px,
            "views": sol.views,
            "points": sol.points,
            "std": sol.std,
            "resampled_std_deg": [math.degrees(v) for v in spread_rad],
            "board_top_mm": board_top_mm,
            "fit_intrinsics": fit_intrinsics,
        }
    else:
        print(f"- 풀이: 쓸 보드 사진이 {len(views)}장이라 풀지 않는다 (3장은 있어야 한다)")
    homes = [h for h in all_holds if h.note.startswith("홈")]
    poses = []
    for h in homes:
        bv = board_view(h, BOARD, K0.matrix(), distortion) if h.window is not None else None
        T = board_pose(bv.view, BOARD, K0.matrix()) if bv is not None else None
        if T is not None:
            poses.append((h.note, T))
    if len(poses) >= 2:
        ref_note, ref = poses[0]
        for note, T in poses[1:]:
            d = np.linalg.inv(ref) @ T
            angle = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(d[:3, :3]) - 1) / 2))))
            print(
                f"- 홈 자세 화면: {note}는 {ref_note}에서 보드가 {np.linalg.norm(d[:3, 3]) * 1e3:.2f} mm, {angle:.3f}° 옮겨 보였다"
            )
    box = next((h for h in all_holds if h.note == "그리퍼 상자"), None)
    if box is not None and box.window is not None and run.gripper_mm is not None:
        begin, end = box.window
        inside = (run.t >= begin) & (run.t <= end)
        width = float(np.median(run.gripper_mm[inside]))
        print(f"- 그리퍼 상자: 읽은 열림 폭 {width:.2f} mm (상자의 캘리퍼스 값과 견준다)")
        out["gripper_box_mm"] = width
    fingers = [h for h in all_holds if h.note.startswith("손가락")]
    if fingers:
        print(
            f"- 손가락 사진: 버티기 {len(fingers)}개, 서 있던 장 {sum(len(h.frames) for h in fingers)}장 "
            "(그리퍼 끝점 풀이는 실물 사진으로 만든다)"
        )
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="재는 날의 기록으로 손목 D405 캘리브레이션을 푼다")
    parser.add_argument("run", type=Path, help="실행 기록 폴더 (records/run/<…>)")
    parser.add_argument(
        "camera", type=Path, help="D405 기록 폴더 (records/camera/<…>_d405-view-<파이>)"
    )
    parser.add_argument("--model", type=Path, default=Path("build/robot-model.json"))
    parser.add_argument(
        "--out", type=Path, help="결과 파일 (기본 build/calibration/<실행 기록 이름>.json)"
    )
    parser.add_argument(
        "--fit-intrinsics", action="store_true", help="렌즈 값(fx, fy, cx, cy)도 같이 푼다"
    )
    parser.add_argument(
        "--board-top-mm",
        type=float,
        default=BOARD_TOP_MM,
        help="책상에서 보드 윗면까지 (보드 면 조건). 음수면 조건 없이 푼다",
    )
    args = parser.parse_args(argv)
    run = RunRecord.load(args.run)
    camera = CameraRecord.load(args.camera)
    model = RobotModel.load(args.model)
    top = args.board_top_mm if args.board_top_mm >= 0 else None
    result = report(run, camera, model, args.fit_intrinsics, top)
    out = args.out or Path("build/calibration") / f"{args.run.name}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print(f"썼다: {out.as_posix()}")
    return 0 if "solution" in result else 1


if __name__ == "__main__":
    raise SystemExit(main())
