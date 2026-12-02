"""다이얼 게이지 눈금 읽기 (docs/decisions/0012의 높이 반복 정밀도): 셀 카메라(tools/cell_capture.py)의 사진에서 긴
바늘의 각을 읽어 mm로 바꾼다. 게이지는 Mitutoyo 2046A다: 긴 바늘 한 바퀴가 1 mm(눈금 100칸, 한 칸 0.01 mm)이고,
작은 바늘이 바퀴(mm)를 센다.

    uv run tools/dial_read.py <셀 카메라 기록 폴더> [--run <실행 기록 폴더>] [--count 12] [--show <그림 파일>]

- 눈금판 찾기: 사진 몇 장의 가운데 값 그림에서 가장 큰 원(허프 원)을 눈금판 테로 본다. 카메라와 게이지가 판 내내
  그대로라 한 번만 찾는다. 바늘의 축은 눈금판 가운데에 있다고 본다.
- 바늘 각: 눈금판 가운데를 중심으로 둥글게 편 그림(`cv2.warpPolar`, 0.1° 칸)에서 반지름 BAND 띠의 어두운 화소 몫이
  가장 큰 각이 긴 바늘이다. 글자, 로고, 작은 눈금판은 띠의 일부만 덮고 바늘은 띠 전체를 지난다. 이웃 칸의 어두움으로
  포물선을 맞춰 0.1°보다 잘게 읽는다. 각은 위(0 눈금)에서 시계 방향이고, mm = 각 / 360이다.
- 작은 바늘(몇 mm째)은 읽지 않는다: 누름 사이의 흩어짐이 1 mm보다 훨씬 작아서, 값들을 가운데 값에서 ±0.5 mm 안으로
  펴서 잇는다. 흩어짐이 0.5 mm에 가까우면 이 가정이 깨지니 그렇다고 알린다.
- `--run`: 실행 기록 순서 파일의 `# 사진: ① n번째 누름` 버티기마다 버티기 끝 LAST_S초 동안 찍은 사진을 읽어, 가운데
  값을 그 누름의 값으로 쓴다. 팔 모양마다 반복 정밀도(0012: 평균에서 각 값까지 거리의 평균 + 3σ)를 낸다. 시각은
  사진 파일 이름(카메라 파이 시계의 찍은 때 ms) − 실행 기록의 t0_unix_s다 (두 파이는 시각 서버에 맞춘다).
- `--run` 없이 주면 폴더의 사진을 고르게 `--count`장 골라 각과 mm를 찍는다 (눈금판을 잘 찾는지, 가만히 있는 바늘이
  흔들리지 않는지 본다). `--show`는 찾은 테와 바늘을 그린 그림을 쓴다: 사람이나 Claude가 눈으로 견준다.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np
from horibot_camera_calibration.wrist import RunRecord, photo_steps
from numpy.typing import NDArray

ANGLE_BINS = 3600  # 둥글게 편 그림의 각 칸 (0.1°)
BAND = (0.2, 0.75)  # 바늘을 찾는 반지름 띠 (테 반지름에 대한 몫): 축의 꼬리와 바깥 눈금·숫자를 뺀다
SMOOTH_BINS = 5  # 각 칸을 이만큼 이어 평균한다 (바늘 폭이 1~2°)
LAST_S = 1.5  # 누른 버티기의 끝 이만큼 동안의 사진을 읽는다 (멈춘 뒤 자리 잡은 값)
EDGE_S = 0.2  # 그 가운데 버티기 끝 이만큼은 뺀다
MM_PER_TURN = 1.0  # 긴 바늘 한 바퀴 [mm]
GRAY = np.uint8


def photos(folder: Path) -> list[tuple[float, Path]]:
    """폴더의 사진 (찍은 때 유닉스 시각 [s], 파일), 시각 차례. 파일 이름이 찍은 때 [ms]다."""
    out = []
    for path in folder.glob("*.jpg"):
        try:
            out.append((int(path.stem) / 1000.0, path))
        except ValueError:
            continue
    return sorted(out)


def gray(path: Path) -> NDArray[np.uint8]:
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise ValueError(f"사진을 읽지 못했다: {path}")
    return np.asarray(image, dtype=GRAY)


def find_dial(image: NDArray[np.uint8]) -> tuple[float, float, float]:
    """눈금판 테: (가운데 x, 가운데 y, 반지름) [화소]. 가장 큰 원을 쓴다."""
    h, w = image.shape
    short = min(h, w)
    circles = cv2.HoughCircles(
        cv2.medianBlur(image, 5),
        cv2.HOUGH_GRADIENT,
        dp=1.5,
        minDist=short,
        param1=120,
        param2=50,
        minRadius=int(
            0.08 * short
        ),  # 30 cm에서 눈금판이 짧은 변의 13% (95화소/720)라 0.12는 빠듯하다
        maxRadius=int(0.6 * short),
    )
    if circles is None:
        raise ValueError("눈금판(원)을 찾지 못했다: 카메라가 눈금판을 보는지, 초점이 맞는지 본다")
    cx, cy, r = max(circles[0], key=lambda c: float(c[2]))
    return float(cx), float(cy), float(r)


def needle_profile(
    image: NDArray[np.uint8], dial: tuple[float, float, float]
) -> NDArray[np.float64]:
    """각 칸마다 띠 안의 어두운 화소 몫 (0 ~ 1). 칸 k의 각은 위에서 시계 방향 k × 360 / ANGLE_BINS °다."""
    cx, cy, r = dial
    polar = cv2.warpPolar(image, (round(r), ANGLE_BINS), (cx, cy), r, cv2.WARP_POLAR_LINEAR)
    band = polar[:, int(BAND[0] * r) : int(BAND[1] * r)]
    # 눈금판 흰 바탕과 검은 바늘을 가르는 문턱: 띠 전체의 오츠
    threshold, _ = cv2.threshold(band, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    dark = (band < threshold).mean(axis=1).astype(np.float64)
    # warpPolar의 0번 줄은 +x(3시)이고 화면에서 시계 방향으로 돈다: 위(12시)가 0이 되게 돌린다
    dark = np.roll(dark, -3 * ANGLE_BINS // 4)
    kernel = np.ones(SMOOTH_BINS) / SMOOTH_BINS
    wrapped = np.concatenate([dark[-SMOOTH_BINS:], dark, dark[:SMOOTH_BINS]])
    return np.convolve(wrapped, kernel, mode="same")[SMOOTH_BINS:-SMOOTH_BINS]


def needle_angle(image: NDArray[np.uint8], dial: tuple[float, float, float]) -> tuple[float, float]:
    """긴 바늘의 각 [°, 위에서 시계 방향]과 그 각의 어두운 몫 (바늘이 또렷한지)."""
    profile = needle_profile(image, dial)
    k = int(np.argmax(profile))
    left, mid, right = profile[k - 1], profile[k], profile[(k + 1) % ANGLE_BINS]
    bend = left - 2 * mid + right
    shift = 0.5 * (left - right) / bend if bend < 0 else 0.0
    angle = ((k + shift) * 360.0 / ANGLE_BINS) % 360.0
    return angle, float(mid)


def to_mm(angle: float) -> float:
    """긴 바늘의 각 → 한 바퀴 안의 mm (0 ~ 1)."""
    return angle / 360.0 * MM_PER_TURN


def unwrap(values: list[float]) -> NDArray[np.float64]:
    """한 바퀴 안의 값들을 가운데 값에서 ±반 바퀴 안으로 편다."""
    v = np.asarray(values, dtype=np.float64)
    center = float(np.median(v))
    return center + (v - center + MM_PER_TURN / 2) % MM_PER_TURN - MM_PER_TURN / 2


def repeatability(values: NDArray[np.float64]) -> float:
    """0012의 반복 정밀도 (한 축): 평균에서 각 값까지 거리의 평균 + 3 × 그 거리들의 표준 편차."""
    distance = np.abs(values - values.mean())
    return float(distance.mean() + 3.0 * distance.std(ddof=1)) if len(values) > 1 else math.nan


def reference_dial(shots: list[tuple[float, Path]]) -> tuple[float, float, float]:
    """사진 몇 장의 가운데 값 그림에서 눈금판을 찾는다 (바늘이 움직여도 테는 그대로다)."""
    pick = [shots[int(i)][1] for i in np.linspace(0, len(shots) - 1, min(9, len(shots)))]
    stack = np.stack([gray(p) for p in pick])
    return find_dial(np.median(stack, axis=0).astype(GRAY))


def draw(path: Path, dial: tuple[float, float, float], angle: float, out: Path) -> None:
    """찾은 테(초록)와 바늘(빨강)을 그린 그림."""
    read = cv2.imread(str(path))
    if read is None:
        raise ValueError(f"사진을 읽지 못했다: {path}")
    image = np.asarray(read, dtype=GRAY)
    cx, cy, r = dial
    cv2.circle(image, (round(cx), round(cy)), round(r), (0, 200, 0), 2)
    for frac in BAND:
        cv2.circle(image, (round(cx), round(cy)), round(frac * r), (0, 200, 0), 1)
    a = math.radians(angle)
    tip = (round(cx + 0.9 * r * math.sin(a)), round(cy - 0.9 * r * math.cos(a)))
    cv2.line(image, (round(cx), round(cy)), tip, (0, 0, 255), 2)
    text = f"{angle:.2f} deg = {to_mm(angle):.4f} mm"
    cv2.putText(image, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
    cv2.putText(image, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.imwrite(str(out), image)


def flange_z(q: NDArray[np.float64]) -> float:
    """관절 각 q [rad]의 플랜지 높이 [mm] (설계 모형의 기구학)."""
    from horibot_design.robot import link_poses
    from horibot_design.studies import jenga as jg

    robot = jg.arm(0.0, 0.0).robot
    return float((link_poses(robot, q)[-1] @ robot.T_last_flange)[2, 3] * 1e3)


def with_turns(values: NDArray[np.float64], heights: NDArray[np.float64]) -> NDArray[np.float64]:
    """바늘 값(한 바퀴 안, mm)에 바퀴 수를 붙인다: 누름마다 바늘 값의 차이가 팔의 실제 높이(서보가 읽은 각의 끝점)
    차이와 가장 맞게. 누름 사이의 흩어짐이 반 바퀴를 넘어도 된다 (서보 한 칸의 높이 0.3 ~ 0.55 mm보다 잘게 맞는다)."""
    dz = heights - heights.mean()
    best: tuple[float, NDArray[np.float64]] | None = None
    for c in np.linspace(0.0, MM_PER_TURN, 200, endpoint=False):
        turned = values + MM_PER_TURN * np.round((dz + c - values) / MM_PER_TURN)
        miss = float(np.sum((turned - dz - c) ** 2))
        if best is None or miss < best[0]:
            best = (miss, turned)
    assert best is not None
    return best[1]


def read_holds(
    run: RunRecord, shots: list[tuple[float, Path]], dial: tuple[float, float, float]
) -> int:
    """누른 버티기마다 값을 읽고 팔 모양마다 반복 정밀도를 찍는다. 읽은 누름이 없으면 1."""
    times = np.array([t for t, _ in shots]) - run.t0_unix_s
    values: dict[str, list[float]] = {}
    heights: dict[str, list[float]] = {}
    for step, note in sorted(photo_steps(run.script).items()):
        window = run.window(step)
        if window is None:
            print(f"- {note}: 아직 돌지 않았다")
            continue
        # 버티기가 LAST_S보다 짧으면 읽지 않는다: 서보가 알림 기준 온도에 닿으면 버티기가 바로 끝나, 끝에서 LAST_S를
        # 거슬러 가면 누르러 들어오던 움직임의 사진이다
        if window[1] - window[0] < LAST_S:
            print(
                f"- {note}: 버티기가 {window[1] - window[0]:.1f}초로 짧다 (온도로 일찍 끝났다): 읽지 않는다"
            )
            continue
        # 끝 EDGE_S는 뺀다: 버티기가 끝나는 박자와 같은 때 찍힌 장은 다음 움직임이 섞일 수 있다 (wrist.EDGE_S와 같다)
        inside = np.flatnonzero((times >= window[1] - LAST_S) & (times <= window[1] - EDGE_S))
        if len(inside) == 0:
            print(f"- {note}: 그 동안 찍은 사진이 없다")
            continue
        read = [needle_angle(gray(shots[k][1]), dial) for k in inside]
        angles = unwrap([to_mm(a) for a, _ in read])
        value = float(np.median(angles))
        spread = float(angles.max() - angles.min()) if len(angles) > 1 else 0.0
        weakest = min(s for _, s in read)
        # 같은 때 서보가 읽은 관절 각의 가운데 값으로 팔의 실제 높이를 본다 (바퀴 수를 정한다)
        ticks = (run.t >= window[1] - LAST_S) & (run.t <= window[1] - EDGE_S)
        q = np.median(run.q[ticks], axis=0) if ticks.any() else run.q[run.t <= window[1]][-1]
        height = flange_z(q)
        print(
            f"- {note}: {value:.4f} mm (사진 {len(inside)}장, 장 사이 {spread * 1000:.1f} µm, 바늘 또렷함 "
            f"{weakest:.2f}, 팔 높이 {height:.2f} mm)"
        )
        values.setdefault(note.split()[0], []).append(value)
        heights.setdefault(note.split()[0], []).append(height)
    if not values:
        print("읽은 누름이 없다: 순서 파일에 `# 사진: ① n번째 누름` 버티기가 있는지 본다")
        return 1
    for shape, raw in values.items():
        z = np.array(heights[shape])
        v = with_turns(np.array(raw), z) if len(raw) > 1 else np.array(raw)
        dz = z - z.mean()
        print(
            f"## 팔 모양 {shape}: 누름 {len(v)}번. 게이지(바퀴는 팔 높이로): 표준 편차 "
            f"{v.std(ddof=1) * 1000:.1f} µm, 폭 {(v.max() - v.min()) * 1000:.1f} µm, 반복 정밀도 "
            f"{repeatability(v):.3f} mm. 서보가 읽은 팔 높이: 폭 {(z.max() - z.min()) * 1000:.1f} µm, "
            f"반복 정밀도 {repeatability(z):.3f} mm. 게이지 − 팔 높이: 폭 "
            f"{(np.ptp(v - dz)) * 1000:.1f} µm"
        )
        print("   누름마다 게이지 (평균에서): " + ", ".join(f"{(x - v.mean()):+.3f}" for x in v))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="다이얼 게이지 눈금 읽기 (셀 카메라 사진)")
    parser.add_argument(
        "camera", type=Path, help="셀 카메라 기록 폴더 (records/camera/<…>_cell-<파이>)"
    )
    parser.add_argument(
        "--run", type=Path, help="실행 기록 폴더 (records/run/<…>): 누른 버티기마다 읽는다"
    )
    parser.add_argument("--count", type=int, default=12, help="--run 없이 읽을 사진 수")
    parser.add_argument("--show", type=Path, help="찾은 테와 바늘을 그린 그림 (첫 사진)")
    args = parser.parse_args(argv)
    shots = photos(args.camera)
    if not shots:
        print(f"사진이 없다: {args.camera}")
        return 1
    dial = reference_dial(shots)
    h, w = gray(shots[0][1]).shape
    print(
        f"## 눈금판: 가운데 ({dial[0]:.1f}, {dial[1]:.1f}), 반지름 {dial[2]:.1f}화소 ({w}×{h}), "
        f"한 칸(0.01 mm)이 테에서 {2 * math.pi * dial[2] / 100:.1f}화소"
    )
    if args.show:
        angle, _ = needle_angle(gray(shots[0][1]), dial)
        draw(shots[0][1], dial, angle, args.show)
        print(f"그림: {args.show}")
    if args.run:
        return read_holds(RunRecord.load(args.run), shots, dial)
    picked = [shots[int(i)] for i in np.linspace(0, len(shots) - 1, min(args.count, len(shots)))]
    readings = []
    for _when, path in picked:
        angle, strength = needle_angle(gray(path), dial)
        readings.append(to_mm(angle))
        print(f"- {path.name}: {angle:7.2f}° = {to_mm(angle):.4f} mm (또렷함 {strength:.2f})")
    v = unwrap(readings)
    print(f"## {len(v)}장: 가운데 {np.median(v):.4f} mm, 폭 {(v.max() - v.min()) * 1000:.1f} µm")
    return 0


if __name__ == "__main__":
    sys.exit(main())
