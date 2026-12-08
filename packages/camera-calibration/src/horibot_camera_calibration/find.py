"""장에서 표적 찾기 (docs/decisions/0054의 4의 `find_target`): 버스로 받은 흐름을 사진으로 바꿔 보드의 칸 모서리를
찾는다. 찾는 셈은 지금 도구(wrist.py, board.py)와 같다.

- 흐름의 꼴은 카메라가 낸 그대로다: 컬러 YUYV와 왼쪽 눈 영상 UYVY는 OpenCV로 BGR로 바꾸고, 기록 재생의 BGR8과 셀
  카메라의 JPEG도 받는다. 깊이(Z16)에서는 찾지 않는다.
- 모서리 화소는 사진 그대로다 (왜곡을 펴지 않는다). 펴는 것은 렌즈 값을 아는 쪽이 한다 (wrist.straighten).
"""

from __future__ import annotations

import cv2
import numpy as np
from horibot_bus import bus
from horibot_bus.camera import Plane
from numpy.typing import NDArray

from horibot_camera_calibration.board import Board

BOARD = Board()  # 가진 보드: 7 × 5칸, 칸 25 mm, 마커 18 mm, DICT_4X4_50


class NotAnImage(ValueError):
    """사진으로 바꿀 수 없는 흐름 (깊이 등)."""


def image_of(plane: Plane) -> NDArray[np.uint8]:
    """흐름 하나 → BGR 사진 (높이, 너비, 3)."""
    head = plane.head
    data = np.frombuffer(plane.data, dtype=np.uint8)
    if head.format == bus.PixelFormat.yuyv:
        return np.asarray(
            cv2.cvtColor(data.reshape(head.height, head.width, 2), cv2.COLOR_YUV2BGR_YUYV),
            dtype=np.uint8,
        )
    if head.format == bus.PixelFormat.uyvy:
        return np.asarray(
            cv2.cvtColor(data.reshape(head.height, head.width, 2), cv2.COLOR_YUV2BGR_UYVY),
            dtype=np.uint8,
        )
    if head.format == bus.PixelFormat.bgr8:
        return data.reshape(head.height, head.width, 3)
    if head.format == bus.PixelFormat.jpeg:
        decoded = cv2.imdecode(data, cv2.IMREAD_COLOR)
        if decoded is None:
            raise NotAnImage(f"{head.stream}: JPEG를 풀지 못했다")
        return np.asarray(decoded, dtype=np.uint8)
    raise NotAnImage(f"{head.stream}: {head.format}는 사진이 아니다")


def find_board(
    image: NDArray[np.uint8], board: Board = BOARD
) -> tuple[list[int], list[list[float]]]:
    """사진에서 보드의 칸 모서리: (번호, 화소 [x, y]). 못 찾으면 둘 다 비었다."""
    ids, pixels = board.detect(image)
    return [int(i) for i in ids], [[float(x), float(y)] for x, y in pixels]
