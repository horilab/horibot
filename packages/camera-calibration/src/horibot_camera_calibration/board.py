"""ChArUco 보드: 칸 모서리의 자리와 사진에서 칸 모서리 찾기.

가진 보드는 7 × 5칸, 칸 25 mm, 마커 18 mm, DICT_4X4_50이다 (docs/hardware.md). 보드 좌표는 OpenCV의 것이다:
칸 모서리 i번은 (열 j + 1, 행 r + 1) × 칸 크기 자리에 있고 (i = r × (열 수 − 1) + j), z는 보드 속을 본다.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
from numpy.typing import NDArray


@dataclass(frozen=True)
class Board:
    cols: int = 7
    rows: int = 5
    square: float = 0.025  # [m]
    marker: float = 0.018  # [m]
    dictionary: str = "DICT_4X4_50"

    def corners(self) -> NDArray[np.float64]:
        """칸 모서리 ((열 수 − 1) × (행 수 − 1), 3) [m], 보드 좌표."""
        return np.array(
            [
                ((j + 1) * self.square, (r + 1) * self.square, 0.0)
                for r in range(self.rows - 1)
                for j in range(self.cols - 1)
            ]
        )

    def charuco(self) -> cv2.aruco.CharucoBoard:
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dictionary))
        return cv2.aruco.CharucoBoard((self.cols, self.rows), self.square, self.marker, d)

    def detect(self, image: NDArray[np.uint8]) -> tuple[NDArray[np.int64], NDArray[np.float64]]:
        """사진(컬러나 회색)에서 칸 모서리를 찾는다: (모서리 번호 (n,), 화소 자리 (n, 2)). 못 찾으면 빈 배열."""
        gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        detector = cv2.aruco.CharucoDetector(self.charuco())
        corners, ids, _, _ = detector.detectBoard(gray)
        if ids is None or corners is None or len(ids) == 0:
            return np.zeros(0, dtype=np.int64), np.zeros((0, 2))
        return ids.reshape(-1).astype(np.int64), corners.reshape(-1, 2).astype(np.float64)

    def image(self, pixels_per_square: int = 100, margin: int = 50) -> NDArray[np.uint8]:
        """보드 그림 (시험에 쓴다)."""
        size = (
            self.cols * pixels_per_square + 2 * margin,
            self.rows * pixels_per_square + 2 * margin,
        )
        return np.asarray(self.charuco().generateImage(size, marginSize=margin), dtype=np.uint8)
