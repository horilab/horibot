"""보드 사진 여러 장을 한꺼번에 푼다: 카메라가 링크 5에 붙은 자리, 보드가 베이스에 놓인 자리, 관절 영점의 남은 어긋남.

칸 모서리 c(보드 좌표)가 사진 i에 보이는 화소 = 투영(K, (T5(q_i + δ) · X)⁻¹ · Z · c)이다.
- X: 링크 5에서 본 카메라 (OpenCV 축: x 오른쪽, y 아래, z 광축). Z: 베이스에서 본 보드. 둘 다 회전 벡터 3 + 옮김 3.
- δ: 고른 관절만 푼다 (기본 J2, J3, J4). J1의 어긋남은 보드의 방향과, J5의 어긋남은 카메라 자리와 똑같이 움직여
  사진으로 가를 수 없다. J6 앞에 붙은 카메라라 J6은 사진에 나오지 않는다.
- 렌즈 값은 기본으로 고정한다 (카메라가 낸 공장 값). fit_intrinsics면 fx, fy, cx, cy도 푼다. 왜곡은 0으로 둔다.
- 처음 값: 사진마다 PnP로 보드 자리를 구해 OpenCV의 calibrateRobotWorldHandEye로 X, Z를 낸다. δ는 0에서 시작한다.
- 풀이는 scipy의 최소 제곱(화소 어긋남)이다. 값마다 표준 편차는 풀이 자리의 야코비안에서 낸다. 어긋남이 큰 모서리
  (가림 끝에서 잘못 찾은 것)가 풀이를 끌지 않게 soft_l1 손실을 쓴다 (LOSS_SCALE_PX).
- 보드가 놓인 면 (desk): 보드는 책상에 누워 있고 책상은 베이스의 xy 평면이다. 그래서 보드 윗면의 높이(잰 보드 두께)와
  기울기 0을 조건으로 더한다 (Desk: 높이와 기울기의 어긋남을 그 표준 편차로 나눠 화소 어긋남과 같이 줄인다). 이 조건이
  없으면 J2·J3·J4의 영점 어긋남이 보드의 높이·기울기와 서로 바꿔치기가 되어, 읽은 각이 사진마다 0.1°쯤 흔들릴 때
  영점이 0.2° 틀리게 풀린다 (가짜 사진, 자세 23개). 조건을 넣으면 그 몫이 준다 (simulate). 조건은 soft_l1에 넣지 않고
  두 제곱으로 센다: 넣으면 크게 어긋날 때 한 제곱으로 세져 약해지고, 모형에 빠진 몫을 보드가 기울어 떠안는다
  (2026-12-02 둘째 판에서 J5가 덜 도는 몫을 떠안아 1.9° 기운 채 풀렸다, 0049).
- 값의 흩어짐 (resampled): 야코비안에서 낸 표준 편차는 칸 모서리마다 어긋남이 따로 논다고 본 값이라, 사진 한 장의
  모서리가 같이 어긋날 때(그 사진에서 관절이 읽은 각과 조금 다르게 서 있을 때) 실제보다 2 ~ 3배 작게 나온다 (가짜
  사진). 그래서 사진을 다시 뽑아(같은 장수, 겹쳐 뽑기) 여러 번 풀어 영점 어긋남이 흩어진 폭도 낸다.
- 쓰는 사진: 칸 모서리가 MIN_CORNERS개 이상이고 두 방향으로 퍼져 있는 것만 (usable). 모서리가 한 줄로만 보이면 보드의
  자세가 정해지지 않아 PnP가 실패한다: 2026-12-02 첫 판에서 그리퍼가 화면의 왼쪽 절반을 가려 한 줄만 보인 사진 둘에서
  OpenCV가 오류를 내고 풀이가 멈췄다.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass, field

import cv2
import numpy as np
from numpy.typing import NDArray
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from horibot_camera_calibration.board import Board
from horibot_camera_calibration.robot import Mat, RobotModel

# 영점 어긋남을 푸는 관절의 기본 (0부터: J2, J3, J4)
FIT_JOINTS = (1, 2, 3)
# 한 사진에 칸 모서리가 이보다 적게 보이면 쓰지 않는다
MIN_CORNERS = 6
# 보인 칸 모서리가 좁은 쪽으로 퍼진 정도(가운데에서 그 쪽으로의 거리의 제곱 평균 제곱근)가 칸 크기의 이 몫보다 작으면
# 한 줄로 보고 쓰지 않는다. 한 줄이면 0, 고르게 두 줄이면 0.5, 한 줄에 여섯과 옆 줄에 하나면 0.35다
MIN_SPREAD = 0.3
# soft_l1 손실의 눈금 [화소]: 이보다 큰 어긋남은 덜 센다
LOSS_SCALE_PX = 2.0


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def matrix(self) -> Mat:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])


@dataclass(frozen=True)
class Desk:
    """보드가 누운 면의 조건: 베이스 좌표에서 보드 윗면(칸 무늬 면)의 높이 [m]와 그 표준 편차, 기울기의 표준 편차 [rad].
    보드 좌표의 z는 보드 속(아래)을 본다."""

    top: float
    top_std: float = 0.0005  # 보드 두께를 잰 오차, 책상과 베이스 바닥의 높이 차
    tilt_std: float = (
        0.002  # 책상 면과 J1 축의 직각에서 벗어난 각 (0012의 오차 예산: 0.09°), 보드의 휨
    )


@dataclass(frozen=True)
class View:
    """사진 한 장: 찍을 때 읽은 관절 각 [rad], 보인 칸 모서리 번호와 화소 자리."""

    q: Mat
    ids: NDArray[np.int64]
    pixels: Mat


@dataclass(frozen=True)
class AngleModel:
    """관절마다 각 보정의 꼴 (0049 결정 2): 실제 각 = 읽은 각 + δ + (s − 1)·u + a·sin u + b·(cos u − 1), u = 읽은 각 − 핀.

    δ는 영점 어긋남(offset의 관절), s는 비(scale의 관절), a와 b는 한 바퀴 주기 항(harmonic의 관절)이다. 비와 주기 항은
    핀 자리(u = 0)에서 0이라, 영점을 풀지 않는 J1·J5도 핀 자리의 각은 그대로다 (0049 결정 1). 관절 번호는 0부터다."""

    pins: tuple[float, ...] = (0.0,) * 6  # 핀 자리 [rad] (로봇 설정의 pin_deg)
    offset: tuple[int, ...] = FIT_JOINTS
    scale: tuple[int, ...] = ()
    harmonic: tuple[int, ...] = ()

    def size(self) -> int:
        return len(self.offset) + len(self.scale) + 2 * len(self.harmonic)

    def names(self) -> list[str]:
        """값마다 이름 (std의 열쇠): "J2 [°]", "J5 비", "J5 sin [°]", "J5 cos [°]"."""
        return (
            [f"J{j + 1} [°]" for j in self.offset]
            + [f"J{j + 1} 비" for j in self.scale]
            + [n for j in self.harmonic for n in (f"J{j + 1} sin [°]", f"J{j + 1} cos [°]")]
        )

    def actual(self, q: Mat, p: Mat) -> Mat:
        """읽은 각 q (6,) [rad]에 값 p를 넣은 실제 각. p는 차례대로 δ, s − 1, (a, b)다."""
        out = np.array(q, dtype=np.float64)
        u = out - np.asarray(self.pins, dtype=np.float64)
        k = 0
        for j in self.offset:
            out[j] += p[k]
            k += 1
        for j in self.scale:
            out[j] += p[k] * u[j]
            k += 1
        for j in self.harmonic:
            out[j] += p[k] * np.sin(u[j]) + p[k + 1] * (np.cos(u[j]) - 1.0)
            k += 2
        return out


@dataclass
class Solution:
    camera_in_link5: Mat
    board_in_base: Mat
    delta: Mat  # (6,) [rad], 영점을 풀지 않은 관절은 0 (각 보정의 δ 몫)
    intrinsics: Intrinsics
    rms_px: float
    views: int
    points: int
    skipped: int = 0  # 쓰지 않은 사진 (모서리가 적거나 한 줄로만 보인다)
    # 값마다 표준 편차: "X t [mm]", "X r [°]", "Z t [mm]", "Z r [°]", "J2 [°]", "J5 비" …
    std: dict[str, float] = field(default_factory=dict)
    angles: AngleModel = field(default_factory=AngleModel)
    angle_params: Mat = field(default_factory=lambda: np.zeros(0))  # angles.actual의 p

    def actual(self, q: Mat) -> Mat:
        """읽은 각 [rad]에서 이 풀이의 각 보정을 넣은 실제 각."""
        if self.angle_params.size == 0:
            return np.asarray(q, dtype=np.float64) + self.delta
        return self.angles.actual(q, self.angle_params)

    def scale(self) -> Mat:
        """관절마다 비 s (6,): 풀지 않은 관절은 1."""
        out = np.ones(6)
        k = len(self.angles.offset)
        for j in self.angles.scale:
            out[j] = 1.0 + float(self.angle_params[k])
            k += 1
        return out


def _loss(squared: int) -> Callable[[Mat], Mat]:
    """화소 어긋남에는 soft_l1, 끝의 squared개(보드 면 조건)는 두 제곱 그대로인 손실. scipy least_squares의 꼴: z는
    (어긋남 / f_scale)²이고 (값, 1차 미분, 2차 미분)을 낸다."""

    def loss(z: Mat) -> Mat:
        rho = np.empty((3, z.size))
        t = 1.0 + z
        rho[0] = 2.0 * (np.sqrt(t) - 1.0)
        rho[1] = 1.0 / np.sqrt(t)
        rho[2] = -0.5 * t**-1.5
        if squared:
            rho[0, -squared:] = z[-squared:]
            rho[1, -squared:] = 1.0
            rho[2, -squared:] = 0.0
        return rho

    return loss


def _pose(params: Mat) -> Mat:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(params[:3]).as_matrix()
    T[:3, 3] = params[3:6]
    return T


def _params(T: Mat) -> Mat:
    return np.concatenate([Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]])


def spread(board: Board, ids: NDArray[np.int64]) -> float:
    """보인 칸 모서리가 좁은 쪽으로 퍼진 정도: 가운데에서 그 쪽으로의 거리의 제곱 평균 제곱근 / 칸 크기."""
    if len(ids) < 2:
        return 0.0
    points = board.corners()[ids][:, :2]
    values = np.linalg.svd(points - points.mean(axis=0), compute_uv=False)
    return float(values[-1] / np.sqrt(len(ids)) / board.square)


def usable(board: Board, view: View) -> bool:
    """풀이에 쓸 수 있는 사진인지: 칸 모서리가 MIN_CORNERS개 이상이고 한 줄이 아니다."""
    return len(view.ids) >= MIN_CORNERS and spread(board, view.ids) >= MIN_SPREAD


def board_pnp(board: Board, view: View, K: Mat) -> tuple[Mat, Mat] | None:
    """사진 한 장의 PnP: 카메라에서 본 보드의 (회전 행렬, 옮김 (3,)). 쓸 수 없는 사진이거나 OpenCV가 못 풀면 None."""
    if not usable(board, view):
        return None
    try:
        ok, rvec, tvec = cv2.solvePnP(board.corners()[view.ids], view.pixels, K, None)
    except cv2.error:
        return None
    if not ok:
        return None
    rotation = np.asarray(cv2.Rodrigues(rvec)[0], dtype=np.float64)
    return rotation, np.asarray(tvec, dtype=np.float64).ravel()


def project(
    model: RobotModel, board: Board, X: Mat, Z: Mat, delta: Mat, q: Mat, K: Mat
) -> tuple[Mat, Mat]:
    """보드의 모든 칸 모서리가 사진에 보일 자리: (화소 (n, 2), 카메라에서의 깊이 (n,))."""
    camera = model.link5(q, delta) @ X
    to_camera = np.linalg.inv(camera) @ Z
    c = board.corners()
    p = c @ to_camera[:3, :3].T + to_camera[:3, 3]
    uv = p[:, :2] / p[:, 2:3]
    pixels = uv * np.array([K[0, 0], K[1, 1]]) + np.array([K[0, 2], K[1, 2]])
    return pixels, p[:, 2]


def initial(
    model: RobotModel, board: Board, views: Sequence[View], intrinsics: Intrinsics
) -> tuple[Mat, Mat]:
    """처음 값 (X, Z): 사진마다 PnP, 그다음 로봇·보드·손-눈을 한 번에 (OpenCV, Shah)."""
    K = intrinsics.matrix()
    r_w2c, t_w2c, r_b2g, t_b2g = [], [], [], []
    for v in views:
        pose = board_pnp(board, v, K)
        if pose is None:
            continue
        r_w2c.append(pose[0])
        t_w2c.append(pose[1].reshape(3, 1))
        T5 = model.link5(v.q)
        R = T5[:3, :3].T
        r_b2g.append(R)
        t_b2g.append((-R @ T5[:3, 3]).reshape(3, 1))
    if len(r_w2c) < 3:
        raise ValueError(f"보드가 보인 사진이 {len(r_w2c)}장뿐이다 (3장은 있어야 한다)")
    r_b2w, t_b2w, r_g2c, t_g2c = cv2.calibrateRobotWorldHandEye(r_w2c, t_w2c, r_b2g, t_b2g)
    base_to_board = np.eye(4)
    base_to_board[:3, :3], base_to_board[:3, 3] = r_b2w, t_b2w.ravel()
    link5_to_camera = np.eye(4)
    link5_to_camera[:3, :3], link5_to_camera[:3, 3] = r_g2c, t_g2c.ravel()
    return np.linalg.inv(link5_to_camera), np.linalg.inv(base_to_board)


def resampled(
    model: RobotModel,
    board: Board,
    views: Sequence[View],
    intrinsics: Intrinsics,
    solution: Solution,
    desk: Desk | None = None,
    fit_joints: Sequence[int] = FIT_JOINTS,
    rounds: int = 20,
    seed: int = 0,
    angles: AngleModel | None = None,
) -> Mat:
    """사진을 다시 뽑아(겹쳐 뽑기) rounds번 푼 각 보정 값의 표준 편차 (angles.size(),) [rad, 비는 그대로]. angles가
    없으면 fit_joints의 영점만 풀고 (6,)의 영점 어긋남 표준 편차를 낸다. 처음 값은 solution이다."""
    used = [v for v in views if usable(board, v)]
    rng = np.random.default_rng(seed)
    start = (solution.camera_in_link5, solution.board_in_base)
    found = []
    for _ in range(rounds):
        pick = [used[i] for i in rng.integers(0, len(used), len(used))]
        sol = solve(
            model, board, pick, intrinsics, fit_joints, start=start, desk=desk, angles=angles
        )
        found.append(sol.delta if angles is None else sol.angle_params)
    return np.std(np.array(found), axis=0)


def solve(
    model: RobotModel,
    board: Board,
    views: Sequence[View],
    intrinsics: Intrinsics,
    fit_joints: Sequence[int] = FIT_JOINTS,
    fit_intrinsics: bool = False,
    start: tuple[Mat, Mat] | None = None,
    desk: Desk | None = None,
    angles: AngleModel | None = None,
) -> Solution:
    """사진을 한꺼번에 푼다. start는 처음 값 (X, Z)이고, 없으면 OpenCV로 낸다. desk는 보드가 누운 면의 조건이다.
    angles는 관절마다 각 보정의 꼴이고, 없으면 fit_joints의 영점만 푼다."""
    used = [v for v in views if usable(board, v)]
    X0, Z0 = start if start is not None else initial(model, board, used, intrinsics)
    angles = angles if angles is not None else AngleModel(offset=tuple(fit_joints))
    n_ang = angles.size()
    corners = board.corners()
    k0 = np.array([intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy])

    def unpack(x: Mat) -> tuple[Mat, Mat, Mat, Mat]:
        X, Z = _pose(x[0:6]), _pose(x[6:12])
        p = x[12 : 12 + n_ang]
        k = x[12 + n_ang :] if fit_intrinsics else k0
        K = np.array([[k[0], 0.0, k[2]], [0.0, k[1], k[3]], [0.0, 0.0, 1.0]])
        return X, Z, p, K

    def residual(x: Mat) -> Mat:
        X, Z, ang, K = unpack(x)
        out = []
        for v in used:
            camera = model.link5(angles.actual(v.q, ang)) @ X
            to_camera = np.linalg.inv(camera) @ Z
            p = corners[v.ids] @ to_camera[:3, :3].T + to_camera[:3, 3]
            uv = p[:, :2] / p[:, 2:3]
            pixels = uv * np.array([K[0, 0], K[1, 1]]) + np.array([K[0, 2], K[1, 2]])
            out.append((pixels - v.pixels).ravel())
        if desk is not None:
            # 보드 윗면의 높이, 보드 면의 법선(보드 z, 아래를 본다)이 베이스 z에서 기운 두 성분
            out.append(
                np.array(
                    [
                        (Z[2, 3] - desk.top) / desk.top_std,
                        Z[0, 2] / desk.tilt_std,
                        Z[1, 2] / desk.tilt_std,
                    ]
                )
            )
        return np.concatenate(out)

    x0 = np.concatenate([_params(X0), _params(Z0), np.zeros(n_ang), k0 if fit_intrinsics else []])
    result = least_squares(
        residual,
        x0,
        method="trf",
        x_scale="jac",
        # scipy는 손실 함수도 받는데 타입 정의에는 이름(str)만 있다
        loss=_loss(3 if desk is not None else 0),  # pyright: ignore[reportArgumentType]
        f_scale=LOSS_SCALE_PX,
    )
    X, Z, p, K = unpack(result.x)
    delta = np.zeros(6)
    delta[list(angles.offset)] = p[: len(angles.offset)]
    r = result.fun
    m, n = len(r), len(result.x)
    pixel_terms = r[:-3] if desk is not None else r
    rms = float(np.sqrt(np.mean(pixel_terms**2)))
    std: dict[str, float] = {}
    if m > n:
        s2 = float(r @ r) / (m - n)
        try:
            cov = np.linalg.inv(result.jac.T @ result.jac) * s2
            sd = np.sqrt(np.clip(np.diag(cov), 0.0, None))
            std["X r [°]"] = float(np.degrees(np.linalg.norm(sd[0:3])))
            std["X t [mm]"] = float(np.linalg.norm(sd[3:6]) * 1e3)
            std["Z r [°]"] = float(np.degrees(np.linalg.norm(sd[6:9])))
            std["Z t [mm]"] = float(np.linalg.norm(sd[9:12]) * 1e3)
            for i, name in enumerate(angles.names()):
                value = sd[12 + i]
                std[name] = float(value if name.endswith("비") else np.degrees(value))
        except np.linalg.LinAlgError:
            pass
    fitted = (
        Intrinsics(K[0, 0], K[1, 1], K[0, 2], K[1, 2], intrinsics.width, intrinsics.height)
        if fit_intrinsics
        else intrinsics
    )
    return Solution(
        camera_in_link5=X,
        board_in_base=Z,
        delta=delta,
        intrinsics=fitted,
        rms_px=rms,
        views=len(used),
        points=len(pixel_terms) // 2,
        skipped=len(views) - len(used),
        std=std,
        angles=angles,
        angle_params=np.array(p, dtype=np.float64),
    )
