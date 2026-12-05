"""손목 D405 캘리브레이션 확인 판의 분석 (docs/decisions/0049의 재는 날 3).

관절 각 보정(로봇 모델 파일)과 손-눈(data/wrist-camera.json)을 고친 채로, 풀이에 쓰지 않은 사진이 보드를 맞히는지 본다.

1. 버티기마다 칸 모서리를 찾는다 (wrist.board_view: 서 있던 장의 평균, 렌즈의 왜곡을 편다).
2. 읽은 각 → 실제 각: 로봇 모델 파일의 관절 각 보정 (컨트롤러와 같은 셈, correction.py).
3. 예측: 셋째·넷째 판이 푼 보드 자리로 칸 모서리를 투영해 사진과 견준다. 보드를 옮기지 않았으면 이것이 판정이다.
4. 이 판의 사진만으로 보드 자리를 다시 풀고 견준다. 보드를 옮겼어도 모형이 자세마다 같은 보드를 보는지 본다.
5. 화소 어긋남을 보드 자리의 mm로 바꾼다 (모서리마다 어긋남 × 깊이 ÷ 초점 거리). 판정 기준은 LIMIT_MM (0049의 4).

세운 보드 판(--standing, 젠가 탑 자리에 받침대로 세운 보드)에는 셋째·넷째 판의 보드 자리가 없다: 3을 건너뛰고, 4는 첫
사진에서 PnP로 낸 보드 자리에서 풀기 시작한다.

    uv run python -m horibot_camera_calibration.check <실행 기록 폴더> <D405 기록 폴더> [--model build/robot-model.json]
        [--standing]

로봇 모델 파일은 먼저 쓴다: cargo run -p horibot-controller -- model --out build/robot-model.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from scipy.optimize import least_squares

from horibot_camera_calibration.correction import Correction
from horibot_camera_calibration.robot import Mat, RobotModel
from horibot_camera_calibration.solve import LOSS_SCALE_PX, _params, _pose, project
from horibot_camera_calibration.wrist import (
    BOARD,
    BOARD_NOTE,
    CameraRecord,
    RunRecord,
    board_pose,
    board_view,
    holds,
)

ROOT = Path(__file__).resolve().parents[4]
REFERENCE = ROOT / "data" / "wrist-camera.json"
MODEL = ROOT / "build" / "robot-model.json"
OUT = ROOT / "build" / "calibration"
LIMIT_MM = 1.0  # 판정: 보드 자리의 어긋남 (젠가 미는 높이 오차의 카메라 몫, 0049의 4)


@dataclass
class Seen:
    """버티기 하나의 보드 사진: 칸 모서리 번호와 편 화소, 실제 관절 각 [rad], 장마다의 흔들림 [화소]."""

    note: str
    ids: np.ndarray
    pixels: np.ndarray
    q: np.ndarray
    jitter_px: float


def errors(model: RobotModel, X: Mat, Z: Mat, seen: Seen, K: Mat) -> tuple[Mat, Mat]:
    """보드 자리 Z로 투영한 칸 모서리 − 사진 (n, 2) [화소]와 카메라에서의 깊이 (n,) [m]."""
    pixels, depth = project(model, BOARD, X, Z, np.zeros(6), seen.q, K)
    return pixels[seen.ids] - seen.pixels, depth[seen.ids]


def miss(model: RobotModel, X: Mat, Z: Mat, seen: Seen, K: Mat) -> tuple[float, float]:
    """어긋남의 RMS: (화소, 보드 자리의 mm)."""
    e, depth = errors(model, X, Z, seen, K)
    squared = np.sum(e**2, axis=1)
    focal = (K[0, 0] + K[1, 1]) / 2
    mm = float(np.sqrt(np.mean(squared * (depth / focal) ** 2))) * 1e3
    return float(np.sqrt(np.mean(squared))), mm


def refit_board(model: RobotModel, X: Mat, seen: list[Seen], K: Mat, start: Mat) -> Mat:
    """손-눈과 관절 각 보정을 고친 채 보드 자리(6)만 모든 사진으로 다시 푼다. 풀이와 같이 soft L1로 튀는 모서리(천장
    불빛에 잘못 찾은 것)에 덜 끌린다."""

    def residual(p: Mat) -> Mat:
        Z = _pose(p)
        return np.concatenate([errors(model, X, Z, s, K)[0].ravel() for s in seen])

    result = least_squares(
        residual, _params(start), x_scale="jac", loss="soft_l1", f_scale=LOSS_SCALE_PX
    )
    return _pose(result.x)


def overall_mm(model: RobotModel, X: Mat, Z: Mat, seen: list[Seen], K: Mat) -> float:
    """모든 사진의 모든 칸 모서리를 합친 RMS [보드 자리의 mm]."""
    focal = (K[0, 0] + K[1, 1]) / 2
    squared = []
    for s in seen:
        e, depth = errors(model, X, Z, s, K)
        squared.append(np.sum(e**2, axis=1) * (depth / focal) ** 2)
    return float(np.sqrt(np.mean(np.concatenate(squared)))) * 1e3


def difference(a: Mat, b: Mat) -> tuple[float, float]:
    """두 자리의 차: (옮긴 거리 [mm], 돈 각 [°])."""
    d = np.linalg.inv(a) @ b
    angle = math.degrees(math.acos(max(-1.0, min(1.0, (float(np.trace(d[:3, :3])) - 1) / 2))))
    return float(np.linalg.norm(d[:3, 3])) * 1e3, angle


def board_surface(Z: Mat) -> tuple[float, float, float]:
    """보드 좌표의 무늬 면: (원점 높이 [mm], 법선이 x축 둘레로 기운 각, y축 둘레로 기운 각 [°]). 보드 좌표의 z는 보드
    속을 보므로 누운 보드의 법선(위쪽)은 −z다."""
    n = -Z[:3, 2]
    return (
        float(Z[2, 3]) * 1e3,
        math.degrees(math.atan2(-float(n[1]), float(n[2]))),
        math.degrees(math.atan2(float(n[0]), float(n[2]))),
    )


def segment_of(note: str) -> str:
    for name in ("어깨 앞", "어깨 뒤"):
        if name in note:
            return name
    return "그 밖"


def analyse(
    run: RunRecord,
    camera: CameraRecord,
    model: RobotModel,
    reference: dict[str, Any],
    standing: bool = False,
) -> dict[str, Any]:
    """기록을 보고 사람이 읽을 줄을 찍는다. 결과를 돌려준다. standing이면 셋째·넷째 판의 보드 자리와 견주지 않고, 첫
    사진의 보드 자리에서 풀기 시작한다."""
    correction = Correction.from_model(model)
    if correction is None:
        raise SystemExit(
            "로봇 모델 파일에 관절 각 보정이 없다 (보정 결과를 넣고 모델 파일을 다시 쓴다)"
        )
    X = np.asarray(reference["camera_in_link5"], dtype=np.float64)
    Z_ref = np.asarray(reference["board_in_base"], dtype=np.float64)
    K = camera.intrinsics().matrix()
    distortion = camera.distortion()
    all_holds = holds(run, camera)
    print(f"## 확인 판: 실행 {run.folder.name}, D405 {camera.folder.name}")
    seen: list[Seen] = []
    Z_start = None if standing else Z_ref
    for h in all_holds:
        if not h.note.startswith(BOARD_NOTE) or h.window is None:
            continue
        bv = board_view(h, BOARD, K, distortion)
        if bv is None:
            why = "서 있던 장 없음" if not h.frames else "보드를 못 찾음"
            print(f"  - 못 씀: {h.note} ({why})")
            continue
        q = correction.actual(bv.view.q)
        seen.append(Seen(h.note, bv.view.ids, bv.view.pixels, q, bv.jitter_px))
        if Z_start is None:
            T = board_pose(bv.view, BOARD, K)
            if T is not None:
                Z_start = model.link5(q) @ X @ T
    out: dict[str, Any] = {
        "run": run.folder.name,
        "camera": camera.folder.name,
        "limit_mm": LIMIT_MM,
        "standing": standing,
    }
    if len(seen) < 3 or Z_start is None:
        print(f"- 쓸 보드 사진이 {len(seen)}장이라 판정하지 않는다 (3장은 있어야 한다)")
        return out
    if standing:
        return analyse_standing(model, X, K, seen, Z_start, out)
    Z_fit = refit_board(model, X, seen, K, Z_start)
    moved_mm, moved_deg = difference(Z_ref, Z_fit)
    rows = []
    for s in seen:
        ref_px, ref_mm = miss(model, X, Z_ref, s, K)
        fit_px, fit_mm = miss(model, X, Z_fit, s, K)
        rows.append(
            {
                "note": s.note,
                "segment": segment_of(s.note),
                "corners": len(s.ids),
                "jitter_px": s.jitter_px,
                "reference_px": ref_px,
                "reference_mm": ref_mm,
                "refit_px": fit_px,
                "refit_mm": fit_mm,
            }
        )
    print(
        f"- 보드 사진 {len(seen)}장. 이 판으로 다시 푼 보드 자리는 셋째·넷째 판의 자리에서 "
        f"{moved_mm:.2f} mm, {moved_deg:.3f}° 다르다 (보드를 옮기지 않았으면 이것도 어긋남이다)"
    )
    top_mm, tilt_x, tilt_y = board_surface(Z_fit)
    print(
        f"- 다시 푼 보드 면 (책상 면): 무늬 면의 높이 {top_mm:.2f} mm, 기울기 x축 둘레 {tilt_x:+.2f}°, "
        f"y축 둘레 {tilt_y:+.2f}° (베이스 좌표, 누운 보드일 때만 뜻이 있다)"
    )
    out["board_surface"] = {"top_mm": top_mm, "tilt_x_deg": tilt_x, "tilt_y_deg": tilt_y}
    for segment in ("어깨 앞", "어깨 뒤", "그 밖"):
        part = [r for r in rows if r["segment"] == segment]
        if not part:
            continue
        ref = np.array([r["reference_mm"] for r in part])
        fit = np.array([r["refit_mm"] for r in part])
        print(
            f"- {segment} {len(part)}장: 셋째·넷째 판의 보드 자리로 가운데 {np.median(ref):.2f}, 가장 큰 "
            f"{ref.max():.2f} mm | 다시 푼 자리로 가운데 {np.median(fit):.2f}, 가장 큰 {fit.max():.2f} mm"
        )
    worst = sorted(rows, key=lambda r: -r["refit_mm"])[:3]
    print(
        "- 어긋남이 큰 사진 (다시 푼 자리): "
        + ", ".join(
            f"{r['note']} {r['refit_mm']:.2f} mm ({r['refit_px']:.2f}화소, 모서리 {r['corners']}개)"
            for r in worst
        )
    )
    ref_all = overall_mm(model, X, Z_ref, seen, K)
    fit_all = overall_mm(model, X, Z_fit, seen, K)
    ref_p90 = float(np.percentile([r["reference_mm"] for r in rows], 90))
    fit_p90 = float(np.percentile([r["refit_mm"] for r in rows], 90))
    print(
        f"- 판정 (모든 모서리의 RMS, 기준 {LIMIT_MM:g} mm): 셋째·넷째 판의 보드 자리로 {ref_all:.2f} mm "
        f"({'지남' if ref_all <= LIMIT_MM else '넘음'}, 사진의 90%가 {ref_p90:.2f} mm 안), 다시 푼 자리로 "
        f"{fit_all:.2f} mm ({'지남' if fit_all <= LIMIT_MM else '넘음'}, 사진의 90%가 {fit_p90:.2f} mm 안)"
    )
    out.update({"reference_rms_mm": ref_all, "refit_rms_mm": fit_all})
    out.update(
        {
            "board_moved_mm": moved_mm,
            "board_moved_deg": moved_deg,
            "board_refit": Z_fit.tolist(),
            "photos": rows,
        }
    )
    homes = []
    for h in all_holds:
        if not h.note.startswith("홈") or h.window is None:
            continue
        bv = board_view(h, BOARD, K, distortion)
        T = board_pose(bv.view, BOARD, K) if bv is not None else None
        if T is not None:
            homes.append((h.note, T))
    for note, T in homes[1:]:
        mm, deg = difference(homes[0][1], T)
        print(
            f"- 홈 자세 화면: {note}는 {homes[0][0]}에서 보드가 {mm:.2f} mm, {deg:.3f}° 옮겨 보였다"
        )
    return out


def analyse_standing(
    model: RobotModel, X: Mat, K: Mat, seen: list[Seen], Z_start: Mat, out: dict[str, Any]
) -> dict[str, Any]:
    """세운 보드 판의 판정: 이 판의 사진만으로 보드 자리를 풀고, 그 자리로 사진마다의 어긋남을 본다 (모형이 자세마다
    같은 보드를 같은 자리로 보는가). 푼 보드 자리도 알린다 (받침대를 둔 자리와 견준다)."""
    Z_fit = refit_board(model, X, seen, K, Z_start)
    rows = []
    for s in seen:
        fit_px, fit_mm = miss(model, X, Z_fit, s, K)
        rows.append(
            {
                "note": s.note,
                "corners": len(s.ids),
                "jitter_px": s.jitter_px,
                "refit_px": fit_px,
                "refit_mm": fit_mm,
            }
        )
    corners = BOARD.corners()
    center = Z_fit[:3, :3] @ corners.mean(axis=0) + Z_fit[:3, 3]
    n = -Z_fit[:3, 2]
    facing = math.degrees(math.atan2(float(n[1]), float(n[0])))
    tilt = math.degrees(math.asin(max(-1.0, min(1.0, float(n[2])))))
    moved_mm, moved_deg = difference(Z_start, Z_fit)
    print(
        f"- 보드 사진 {len(seen)}장. 다시 푼 보드: 무늬 가운데 ({center[0] * 1e3:.1f}, {center[1] * 1e3:.1f}, "
        f"{center[2] * 1e3:.1f}) mm, 무늬가 보는 방위 {facing:.1f}°, 하늘 쪽으로 젖힘 {tilt:+.1f}° "
        f"(첫 사진의 PnP에서 {moved_mm:.1f} mm, {moved_deg:.2f}° 옮겼다)"
    )
    worst = sorted(rows, key=lambda r: -r["refit_mm"])[:3]
    print(
        "- 어긋남이 큰 사진: "
        + ", ".join(
            f"{r['note']} {r['refit_mm']:.2f} mm ({r['refit_px']:.2f}화소, 모서리 {r['corners']}개)"
            for r in worst
        )
    )
    fit_all = overall_mm(model, X, Z_fit, seen, K)
    fit_p90 = float(np.percentile([r["refit_mm"] for r in rows], 90))
    print(
        f"- 판정 (모든 모서리의 RMS, 기준 {LIMIT_MM:g} mm): 다시 푼 자리로 {fit_all:.2f} mm "
        f"({'지남' if fit_all <= LIMIT_MM else '넘음'}, 사진의 90%가 {fit_p90:.2f} mm 안)"
    )
    out.update(
        {
            "refit_rms_mm": fit_all,
            "board_refit": Z_fit.tolist(),
            "board_center_mm": (center * 1e3).tolist(),
            "board_facing_deg": facing,
            "board_tilt_deg": tilt,
            "photos": rows,
        }
    )
    return out


def main(argv: list[str] | None = None) -> int:
    sys.stdout.reconfigure(encoding="utf-8")  # type: ignore[attr-defined]
    parser = argparse.ArgumentParser(description="손목 D405 캘리브레이션 확인 판의 분석")
    parser.add_argument("run", type=Path, help="실행 기록 폴더 (records/run/<…>)")
    parser.add_argument(
        "camera", type=Path, help="D405 기록 폴더 (records/camera/<…>_d405-view-<파이>)"
    )
    parser.add_argument(
        "--model", type=Path, default=MODEL, help="로봇 모델 파일 (관절 각 보정이 실린 것)"
    )
    parser.add_argument("--reference", type=Path, default=REFERENCE, help="손-눈과 보드 자리")
    parser.add_argument(
        "--standing",
        action="store_true",
        help="세운 보드 판: 셋째·넷째 판의 보드 자리와 견주지 않고 첫 사진의 보드 자리에서 풀기 시작한다",
    )
    args = parser.parse_args(argv)
    reference = json.loads(args.reference.read_text(encoding="utf-8"))
    out = analyse(
        RunRecord.load(args.run),
        CameraRecord.load(args.camera),
        RobotModel.load(args.model),
        reference,
        args.standing,
    )
    OUT.mkdir(parents=True, exist_ok=True)
    path = OUT / f"check-{args.run.name}.json"
    path.write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    print(f"썼다: {path.relative_to(ROOT).as_posix()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
