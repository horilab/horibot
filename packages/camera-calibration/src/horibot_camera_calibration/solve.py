"""보드 사진 여러 장을 한꺼번에 푼다: 카메라가 링크 5에 붙은 자리, 보드가 베이스에 놓인 자리, 관절 영점의 남은 어긋남.

칸 모서리 c(보드 좌표)가 사진 i에 보이는 화소 = 투영(K, (T5(q_i + δ) · X)⁻¹ · Z · c)이다.
- X: 링크 5에서 본 카메라 (OpenCV 축: x 오른쪽, y 아래, z 광축). Z: 베이스에서 본 보드. 둘 다 회전 벡터 3 + 옮김 3.
- δ: 고른 관절만 푼다 (기본 J2, J3, J4). J1의 어긋남은 보드의 방향과, J5의 어긋남은 카메라 자리와 똑같이 움직여
  사진으로 가를 수 없다. J6 앞에 붙은 카메라라 J6은 사진에 나오지 않는다.
- 렌즈 값은 기본으로 고정한다 (카메라가 낸 공장 값). fit_intrinsics면 fx, fy, cx, cy도 푼다. 왜곡은 0으로 둔다.
- 처음 값: 사진마다 PnP로 보드 자리를 구해 OpenCV의 calibrateRobotWorldHandEye로 X, Z를 낸다. δ는 0에서 시작한다.
- 풀이는 scipy의 최소 제곱(화소 어긋남)이다. 값마다 표준 편차는 풀이 자리의 야코비안에서 낸다.
"""

from __future__ import annotations

from collections.abc import Sequence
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
class View:
    """사진 한 장: 찍을 때 읽은 관절 각 [rad], 보인 칸 모서리 번호와 화소 자리."""

    q: Mat
    ids: NDArray[np.int64]
    pixels: Mat


@dataclass
class Solution:
    camera_in_link5: Mat
    board_in_base: Mat
    delta: Mat  # (6,) [rad], 풀지 않은 관절은 0
    intrinsics: Intrinsics
    rms_px: float
    views: int
    points: int
    # 값마다 표준 편차: "X t [mm]", "X r [°]", "Z t [mm]", "Z r [°]", "J2 [°]" …
    std: dict[str, float] = field(default_factory=dict)


def _pose(params: Mat) -> Mat:
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(params[:3]).as_matrix()
    T[:3, 3] = params[3:6]
    return T


def _params(T: Mat) -> Mat:
    return np.concatenate([Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]])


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
    corners = board.corners()
    r_w2c, t_w2c, r_b2g, t_b2g = [], [], [], []
    for v in views:
        ok, rvec, tvec = cv2.solvePnP(corners[v.ids], v.pixels, K, None)
        if not ok:
            continue
        r_w2c.append(cv2.Rodrigues(rvec)[0])
        t_w2c.append(tvec.reshape(3, 1))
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


def solve(
    model: RobotModel,
    board: Board,
    views: Sequence[View],
    intrinsics: Intrinsics,
    fit_joints: Sequence[int] = FIT_JOINTS,
    fit_intrinsics: bool = False,
    start: tuple[Mat, Mat] | None = None,
) -> Solution:
    """사진을 한꺼번에 푼다. start는 처음 값 (X, Z)이고, 없으면 OpenCV로 낸다."""
    used = [v for v in views if len(v.ids) >= MIN_CORNERS]
    X0, Z0 = start if start is not None else initial(model, board, used, intrinsics)
    fit_joints = tuple(fit_joints)
    corners = board.corners()
    k0 = np.array([intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy])

    def unpack(x: Mat) -> tuple[Mat, Mat, Mat, Mat]:
        X, Z = _pose(x[0:6]), _pose(x[6:12])
        delta = np.zeros(6)
        delta[list(fit_joints)] = x[12 : 12 + len(fit_joints)]
        k = x[12 + len(fit_joints) :] if fit_intrinsics else k0
        K = np.array([[k[0], 0.0, k[2]], [0.0, k[1], k[3]], [0.0, 0.0, 1.0]])
        return X, Z, delta, K

    def residual(x: Mat) -> Mat:
        X, Z, delta, K = unpack(x)
        out = []
        for v in used:
            camera = model.link5(v.q, delta) @ X
            to_camera = np.linalg.inv(camera) @ Z
            p = corners[v.ids] @ to_camera[:3, :3].T + to_camera[:3, 3]
            uv = p[:, :2] / p[:, 2:3]
            pixels = uv * np.array([K[0, 0], K[1, 1]]) + np.array([K[0, 2], K[1, 2]])
            out.append((pixels - v.pixels).ravel())
        return np.concatenate(out)

    x0 = np.concatenate(
        [_params(X0), _params(Z0), np.zeros(len(fit_joints)), k0 if fit_intrinsics else []]
    )
    result = least_squares(residual, x0, method="trf", x_scale="jac")
    X, Z, delta, K = unpack(result.x)
    r = result.fun
    m, n = len(r), len(result.x)
    rms = float(np.sqrt(np.mean(r**2)))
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
            for i, j in enumerate(fit_joints):
                std[f"J{j + 1} [°]"] = float(np.degrees(sd[12 + i]))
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
        points=m // 2,
        std=std,
    )
