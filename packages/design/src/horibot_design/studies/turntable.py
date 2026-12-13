"""젠가 돌림판 한 벌을 책상에 놓은 배치: 받침 띠의 길이, 고정 카메라 둘의 자리 후보, 로봇 장면에 넣을 물체.

부품 형상은 parts/turntable.py에 있고 돌림판 좌표(판 축이 원점, x 앞, y 왼쪽)다. 여기서는 탑 자리(jenga 검토의 TOWER)에
놓아 로봇 베이스 좌표로 옮기고, 카메라를 어디에 둘지 화각마다 셈한다.

- 화각은 실물로 쟀다 (2026-12-13, 거리를 잰 A4 종이): 셀 카메라 Innomaker U20CAM-720P는 긴 변 74° (±4°, 1280 × 720),
  HBVCAM은 긴 변 54° (50.6 ~ 57.9°, 1280 × 800)다. 둘 다 긴 변을 세로로 세워 단다 (탑이 세로로 길다).
- 카메라 1 (cam_back): 셀 카메라. 뒤 판의 기둥에서 탑의 뒷면(-x)을 정면으로 본다. 로봇이 -y에서 +y로 미니 미는 방향이
  화면의 좌우다. 책상에서 16층 꼭대기까지 한 장에 들려면 렌즈가 탑 면에서 226 mm라, 책상 뒤 가장자리 밖으로 33 mm
  나간다 (벽까지 151 mm). HBVCAM은 334 mm가 들어 뒤에 둘 수 없다.
- 카메라 2는 HBVCAM이고, 민 블록이 나오는 면(+y)의 끝을 본다 (2026-12-13: 미는 쪽 끝은 손가락이 가리고, 가운데
  블록은 옆면이 이웃에 가려 움직임이 양 끝에서만 보인다). 두 안을 그린다. 잣대는 exit_view다.
  - (가) cam_exit: 책상 왼쪽 끝 밖으로 95 mm, 뒤 판 옆에서 끝면을 48° 비스듬히 본다. 미는 3 ~ 12층의 끝면이 다 들고,
    블록이 1 mm 나오면 화면에서 4.1화소 움직인다. 기둥은 뒤 판 왼쪽 끝의 너트 둘에 선다.
  - (나) cam_high("left"): 책상 왼쪽 끝의 높은 기둥(렌즈 480 mm)에서 내려다본다. 책상 안에 서고 탑 윗면도 다 보지만
    (탑 방향, 맨 위층 놓기, 사람 손), 끝면은 82°로 스쳐 봐서 무늬를 읽지 못하고 나온 끝의 윗모습만 본다 (1 mm에 3.4화소).
  - 견준 것: 끝면을 정면으로 보는 팔(cam_out)은 탑 전체를 담으려면 책상 밖으로 276 mm 나가야 하고, 블록이 카메라
    쪽으로 다가올 뿐이라 1 mm에 0.1화소밖에 안 움직인다. 뒤 기둥을 높인 것(cam_high("back"))은 끝면이 안 보인다.
    뒤 카메라(카메라 1)도 탑 면 밖으로 나온 끝의 옆모습은 본다 (1 mm에 3.2화소, 끝면은 안 보인다).
- 로봇 면은 -y로 둔다. -x로 바꾸면 나오는 면이 +x(사람 쪽, 책상 72 mm)가 되고, 미는 방향에 수직인 옆면(±y)을 볼
  카메라가 책상 가운데(팔이 다니는 길)나 왼쪽 끝 57 mm에 서야 하며, 받침 띠와 뒤 기둥이 로봇 면을 막는다. 닿는 블록은
  -x가 36개 가운데 31개, -y가 29개로 비슷하다 (reach).
- 기둥과 팔은 배치를 보는 모형이다 (네모 기둥과 팔, 카메라 머리 덩어리). 뽑을 형상은 자리를 고른 뒤에 그린다.

    uv run python -m horibot_design.studies.turntable            # 배치의 숫자
    uv run python -m horibot_design.studies.turntable scene      # 장면 파일 build/scenes/turntable.json
    uv run python -m horibot_design.studies.turntable reach [-y|-x] [판 높이]  # 판 위 탑에서 로봇 면으로 되는 층 (몇 분)
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from build123d import Compound, Pos

from horibot_design import scene as scn
from horibot_design.parts import turntable as tt
from horibot_design.parts.shapes import box, cyl_z, solid
from horibot_design.studies import jenga as jg

SCENE_FILE = scn.SCENES / "turntable.json"
SCENE_MARGIN = 3.0  # 팔과 물체 사이에 둘 여유 [mm] (jenga의 장면 여유와 같다)
SEE_LAYERS = jg.LAYERS + 3  # 한 장에 담을 층 수 (13층에 더 쌓일 3층)
SEE_Z = (
    0.0,
    tt.PLATE_TOP + jg.BLOCK_T * SEE_LAYERS,
)  # 담을 높이: 책상(안 도는 기준)부터 꼭대기까지
SEE_HALF = tt.TOWER_HALF + jg.PUSH_DEPTH + 5.0  # 담을 반폭: 탑 면과 밀려 나온 블록
SEE_PAD = 5.0  # 담을 높이의 위아래에 두는 여유 [mm] (화면 끝에 꼭 맞추지 않는다)
PILLAR = 20.0  # 기둥과 팔의 굵기 (모형)
HEAD = (36.0, 36.0, 24.0)  # 카메라 머리 덩어리 (카메라 판과 U자 받침): 가로, 세로, 앞뒤 (모형)
DESK_INSET = 12.0  # 기둥 발 가운데가 책상 끝에서 들어온 거리
HIGH = 480.0  # (나) 높은 카메라의 렌즈 높이 [mm]: 16층 탑 꼭대기(330)에서 150 위
BESIDE = 55.0  # 책상 왼쪽 끝의 기둥이 탑 가운데 선에서 뒤로 비킨 거리 (+y로 밀려 나오는 블록의 길을 비운다)


@dataclass(frozen=True)
class Lens:
    """카메라의 화각: 긴 변 쪽 화각 [°]과 장의 긴 변, 짧은 변 [화소]."""

    name: str
    fov: float
    image: tuple[float, float]

    @property
    def focal_px(self) -> float:
        return self.image[0] / 2 / math.tan(math.radians(self.fov) / 2)

    def half_angles(self, portrait: bool = True) -> tuple[float, float]:
        """화면의 좌우 반각, 위아래 반각 [rad]. portrait면 긴 변이 세로다."""
        long_ = math.radians(self.fov) / 2
        short = math.atan(math.tan(long_) * self.image[1] / self.image[0])
        return (short, long_) if portrait else (long_, short)


# 2026-12-13 실물로 잰 값 (jenga 갈래 006의 log.md): 거리를 잰 A4 종이가 장에 찍힌 크기로 셈했다
CELL = Lens("셀 카메라", 74.0, (1280.0, 720.0))  # Innomaker U20CAM-720P: 긴 변 74° (±4°)
HBV = Lens("HBVCAM", 54.0, (1280.0, 800.0))  # 긴 변 54° (50.6 ~ 57.9°)


@dataclass(frozen=True)
class Layout:
    """책상 위의 자리 (로봇 베이스 좌표 mm): 판 축이 선 곳. 띠는 -x로 책상 뒤 가장자리까지 간다."""

    x: float = jg.TOWER.x
    y: float = jg.TOWER.y

    @property
    def edge(self) -> float:
        """판 축에서 책상 뒤 가장자리까지 [mm] (받침 띠의 길이를 정한다)."""
        return self.x - jg.DESK_X[0]

    @property
    def desk(self) -> tuple[tuple[float, float], tuple[float, float]]:
        """돌림판 좌표로 본 책상의 x 범위, y 범위."""
        return (
            (jg.DESK_X[0] - self.x, jg.DESK_X[1] - self.x),
            (jg.DESK_Y[0] - self.y, jg.DESK_Y[1] - self.y),
        )

    def to_base(self, shape: Compound) -> Compound:
        """돌림판 좌표의 형상을 로봇 베이스 좌표로."""
        return solid(Pos(self.x, self.y, 0.0) * shape)


def view_distance(lens: Lens, portrait: bool = True) -> float:
    """탑 면을 정면으로, 가운데 높이에서 수평으로 볼 때 SEE_Z와 SEE_HALF가 다 드는 렌즈 ↔ 탑 면 거리 [mm]."""
    side, up = lens.half_angles(portrait)
    return max(((SEE_Z[1] - SEE_Z[0]) / 2 + SEE_PAD) / math.tan(up), SEE_HALF / math.tan(side))


@dataclass(frozen=True)
class Cam:
    """고정 카메라 하나 (돌림판 좌표): 렌즈 자리, 보는 점, 화각, 기둥 발의 자리, 세워 달았는지."""

    name: str
    pos: tuple[float, float, float]
    aim: tuple[float, float, float]
    lens: Lens
    foot: tuple[float, float]
    portrait: bool = True

    def axes(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """보는 쪽, 화면 오른쪽, 화면 위 (단위 벡터)."""
        f = np.asarray(self.aim, float) - np.asarray(self.pos, float)
        f = f / np.linalg.norm(f)
        r = np.cross(f, jg.UP)
        r = r / np.linalg.norm(r)
        return f, r, np.cross(r, f)

    def frustum(self, depth: float) -> np.ndarray:
        """보이는 뿔: 렌즈와 depth 앞의 네 모서리 (5 × 3). 3D 페이지가 선으로 그린다."""
        f, r, u = self.axes()
        side, up = self.lens.half_angles(self.portrait)
        p = np.asarray(self.pos, float)
        a, b = depth * math.tan(side), depth * math.tan(up)
        return np.array([p] + [p + depth * f + sx * a * r + sy * b * u for sx, sy in _CORNERS])

    def project(self, point: tuple[float, float, float]) -> tuple[float, float, float]:
        """점을 화면에: 가운데에서 오른쪽, 위 [화소]와 렌즈 앞 거리 [mm]."""
        f, r, u = self.axes()
        v = np.asarray(point, float) - np.asarray(self.pos, float)
        z = float(v @ f)
        k = self.lens.focal_px
        return k * float(v @ r) / z, k * float(v @ u) / z, z

    def sees(self, point: tuple[float, float, float]) -> bool:
        x, y, z = self.project(point)
        long_, short = self.lens.image
        wide, tall = (short, long_) if self.portrait else (long_, short)
        return z > 0 and abs(x) <= wide / 2 and abs(y) <= tall / 2


_CORNERS = ((1, 1), (-1, 1), (-1, -1), (1, -1))
FACES = {"-x": (-1.0, 0.0), "+x": (1.0, 0.0), "+y": (0.0, 1.0), "-y": (0.0, -1.0)}


def _mid() -> float:
    return (SEE_Z[0] + SEE_Z[1]) / 2


def _clamp(v: float, lo: float, hi: float) -> float:
    return min(max(v, lo), hi)


def back_foot(lay: Layout | None = None) -> tuple[float, float]:
    """뒤 판 위 기둥 발의 자리: 맨 뒤의 너트 두 줄 사이. 보드 통의 뚜껑을 -x로 밀어 빼는 길(뚜껑 길이만큼)을 비운다."""
    lay = lay or Layout()
    rows = sorted({-lay.edge + dx for dx, _ in tt.PILLAR_NUTS})
    return (rows[0] + 4.0, 0.0)


def cam_back(lens: Lens = CELL, lay: Layout | None = None) -> Cam:
    """카메라 1: 뒷면(-x)을 정면으로 본다. 기둥은 뒤 판에 서고 팔이 렌즈 자리까지 뒤로 내민다."""
    lay = lay or Layout()
    x = -(tt.TOWER_HALF + view_distance(lens))
    aim = (-tt.TOWER_HALF, 0.0, _mid())
    return Cam(f"뒤 ({lens.name})", (x, 0.0, _mid()), aim, lens, back_foot(lay))


def cam_out(
    lens: Lens = HBV, face: str = "+y", reach: float | None = None, lay: Layout | None = None
) -> Cam:
    """카메라 2 (가): face 면을 정면으로 본다. 기둥은 책상 끝 안쪽에 서고 팔이 밖으로 내민다. reach를 주지 않으면 탑
    전체(SEE_Z)가 드는 거리에 두고, 주면 렌즈가 책상 끝 밖으로 그만큼만 나간다 (보이는 높이는 face_view가 낸다)."""
    lay = lay or Layout()
    nx, ny = FACES[face]
    (x0, x1), (y0, y1) = lay.desk
    if reach is None:
        d = tt.TOWER_HALF + view_distance(lens)
    else:
        d = (x1 if nx > 0 else -x0 if nx < 0 else y1 if ny > 0 else -y0) + reach
    foot = (
        _clamp(nx * d, x0 + DESK_INSET, x1 - DESK_INSET),
        _clamp(ny * d, y0 + DESK_INSET, y1 - DESK_INSET),
    )
    aim = (nx * tt.TOWER_HALF, ny * tt.TOWER_HALF, _mid())
    return Cam(f"밖 {face} ({lens.name})", (nx * d, ny * d, _mid()), aim, lens, foot)


def cam_high(
    lens: Lens = HBV, where: str = "left", height: float = HIGH, lay: Layout | None = None
) -> Cam:
    """카메라 2 (나): 높은 기둥에서 탑 위를 내려다본다. where가 "left"면 책상 왼쪽 끝(+y)의 기둥에서 탑 위와 왼쪽 면을,
    "back"이면 뒤 판의 기둥을 높여 탑 위와 뒷면을 본다. 16층 탑 윗면의 먼 모서리와 보는 면의 맨 아래가 화면의 위아래
    가운데에 오게 겨눈다."""
    lay = lay or Layout()
    if where == "left":
        y = lay.desk[1][1] - DESK_INSET
        pos, foot = np.array([0.0, y, height]), (-BESIDE, y)
        far, near = np.array([0.0, -tt.TOWER_HALF, SEE_Z[1]]), np.array([0.0, tt.TOWER_HALF, 0.0])
    else:
        foot = back_foot(lay)
        pos = np.array([foot[0], 0.0, height])
        far, near = np.array([tt.TOWER_HALF, 0.0, SEE_Z[1]]), np.array([-tt.TOWER_HALF, 0.0, 0.0])
    ends = [far - pos, near - pos]
    mid = ends[0] / np.linalg.norm(ends[0]) + ends[1] / np.linalg.norm(ends[1])
    aim = pos + mid / np.linalg.norm(mid) * 200.0
    name = "높이, 왼쪽 끝" if where == "left" else "높이, 뒤 기둥"
    return Cam(
        f"{name} ({lens.name})",
        (float(pos[0]), float(pos[1]), float(pos[2])),
        (float(aim[0]), float(aim[1]), float(aim[2])),
        lens,
        foot,
    )


def top_view(cam: Cam, layers: int) -> dict[str, float]:
    """layers층 탑의 윗면을 어떻게 보는지: 윗면 네 모서리와 +y로 밀려 나온 끝이 화면에 드는 몫, 윗면을 내려다보는 각,
    윗면 가운데에서 1 mm가 몇 화소인지 (가로 쪽)."""
    z = tt.PLATE_TOP + jg.BLOCK_T * layers
    h = tt.TOWER_HALF
    pts = [(sx * h, sy * h, z) for sx in (1, -1) for sy in (1, -1)]
    pts += [(sx * h, h + jg.PUSH_DEPTH, z - jg.BLOCK_T) for sx in (1, -1)]
    ray = np.array([0.0, 0.0, z]) - np.asarray(cam.pos, float)
    down = math.degrees(math.asin(min(1.0, abs(float(ray[2])) / float(np.linalg.norm(ray)))))
    return {
        "윗면 모서리와 나온 끝이 드는 몫": sum(cam.sees(p) for p in pts) / len(pts),
        "윗면을 내려다보는 각 [°]": down,
        "윗면 가운데에서 1 mm [화소]": cam.lens.focal_px / cam.project((0.0, 0.0, z))[2],
    }


def cam_exit(
    lens: Lens = HBV,
    out: float = 95.0,
    back: float = 170.0,
    lay: Layout | None = None,
) -> Cam:
    """카메라 2 (가): 민 블록이 나오는 면(+y)의 끝면을 비스듬히 본다. 렌즈는 책상 왼쪽 끝 밖으로 out, 탑 가운데 선에서 뒤로
    back이다 (사람이 앉는 앞쪽이 아니라 뒤 판 옆이다). 끝면을 정면이 아니라 옆에서 비스듬히 봐야, 블록이 나오는 움직임이
    화면에서 옆으로 보인다 (정면에서는 카메라 쪽으로 다가와 거의 안 움직인다). 기둥은 책상 왼쪽 끝 안쪽, 뒤 판 옆에 선다."""
    lay = lay or Layout()
    (x0, _x1), (_y0, y1) = lay.desk
    pos = (-back, y1 + out, _mid())
    foot = (_clamp(-back, x0 + DESK_INSET, -lay.edge + tt.REAR_DEPTH - DESK_INSET), y1 - DESK_INSET)
    return Cam(f"왼쪽 밖 비스듬히 ({lens.name})", pos, (0.0, tt.TOWER_HALF, _mid()), lens, foot)


PUSHED = (3, jg.LAYERS - 1)  # 로봇이 미는 층의 범위 (reach: 옆 블록 3층부터, 맨 위층 아래까지)


def exit_view(cam: Cam) -> dict[str, float]:
    """민 블록이 +y 면으로 나오는 것을 어떻게 보는지 (가운데 블록, PUSHED의 층마다).

    - 끝면이 보이는 층 수: 렌즈가 그 면의 앞쪽에 있고 끝면 가운데가 화면에 든다.
    - 끝면을 비스듬히 보는 각: 끝면의 법선(+y)과 시선 사이 (가운데 층). 90°에 가까우면 면의 무늬를 읽지 못한다.
    - 1 mm 나올 때 화면에서 움직이는 양: 끝면 가운데가 +y로 1 mm 갈 때 [화소] (보이는 층 가운데 가장 작은 값). 끝면이
      안 보이는 카메라는 탑 면 밖으로 나온 끝의 옆모습으로 읽는 값이다."""
    lo, hi = PUSHED
    seen, slide = 0, []
    front = cam.pos[1] > tt.TOWER_HALF
    for k in range(lo, hi + 1):
        z = tt.PLATE_TOP + jg.BLOCK_T * (k - 0.5)
        at = (0.0, tt.TOWER_HALF, z)
        if not cam.sees(at):
            continue
        seen += front
        a, b = cam.project(at), cam.project((0.0, tt.TOWER_HALF + 1.0, z))
        slide.append(math.hypot(b[0] - a[0], b[1] - a[1]))
    mid = tt.PLATE_TOP + jg.BLOCK_T * ((lo + hi) / 2 - 0.5)
    ray = np.asarray(cam.pos, float) - np.array([0.0, tt.TOWER_HALF, mid])
    angle = math.degrees(math.acos(float(ray[1]) / float(np.linalg.norm(ray))))
    return {
        "끝면이 보이는 층 수": float(seen),
        "미는 층 수": float(hi - lo + 1),
        "끝면을 비스듬히 보는 각 [°]": angle,
        "1 mm 나올 때 [화소]": min(slide) if slide else 0.0,
    }


def overhang(cam: Cam, lay: Layout | None = None) -> float:
    """렌즈가 책상 끝 밖으로 나간 거리 [mm] (안이면 0)."""
    (x0, x1), (y0, y1) = (lay or Layout()).desk
    x, y, _ = cam.pos
    return max(0.0, x0 - x, x - x1, y0 - y, y - y1)


def face_view(cam: Cam, face: str) -> dict[str, float]:
    """카메라가 face 면의 가운데 세로줄을 어떻게 보는지: 보이는 높이 범위, 맨 아래와 맨 위에서 면을 비스듬히 보는 각,
    세로 1 mm가 화면에서 몇 화소인지."""
    nx, ny = FACES[face]
    zs = np.arange(SEE_Z[0], SEE_Z[1] + 0.1, 2.0)
    seen = [float(z) for z in zs if cam.sees((nx * tt.TOWER_HALF, ny * tt.TOWER_HALF, float(z)))]
    out: dict[str, float] = {"보이는 가장 낮은 높이": min(seen), "보이는 가장 높은 높이": max(seen)}
    for label, z in (("아래", min(seen)), ("위", max(seen))):
        p = np.array([nx * tt.TOWER_HALF, ny * tt.TOWER_HALF, z])
        ray = p - np.asarray(cam.pos, float)
        cos = abs(float(ray @ np.array([nx, ny, 0.0]))) / float(np.linalg.norm(ray))
        out[f"{label}에서 면을 비스듬히 보는 각 [°]"] = math.degrees(math.acos(min(1.0, cos)))
        a = cam.project((float(p[0]), float(p[1]), z - 0.5))
        b = cam.project((float(p[0]), float(p[1]), z + 0.5))
        out[f"{label}에서 세로 1 mm [화소]"] = math.hypot(b[0] - a[0], b[1] - a[1])
    return out


def pillar(cam: Cam) -> Compound:
    """기둥, 팔, 카메라 머리의 모형 (돌림판 좌표). 기둥은 발에서 렌즈 높이까지 서고, 팔이 렌즈 뒤까지 수평으로 간다."""
    h = PILLAR / 2
    fx, fy = cam.foot
    x, y, z = cam.pos
    f, _r, _u = cam.axes()
    back = np.array([x, y, z]) - f * (HEAD[2] / 2 + 4.0)  # 머리의 가운데
    top = float(back[2])
    shape = box(fx - h, fx + h, fy - h, fy + h, 0.0, top + h)
    x0, x1 = sorted((fx, float(back[0])))
    y0, y1 = sorted((fy, float(back[1])))
    shape += box(x0 - h, x1 + h, y0 - h, y1 + h, top - h, top + h)
    r = math.hypot(HEAD[0], HEAD[1]) / 2
    shape += cyl_z(
        r, top - HEAD[2] / 2 - 8.0, top + HEAD[2] / 2 + 8.0, float(back[0]), float(back[1])
    )
    return solid(shape)


def placed(plate_az: float = 0.0, lay: Layout | None = None) -> list[tuple[str, Compound, bool]]:
    """3D 페이지에 놓을 것 (로봇 베이스 좌표): 이름, 형상, 뽑는 부품인지. 조립한 돌림판 한 벌과 클램프 둘(모형)이다.
    카메라 기둥은 pillar(cam)을 to_base로 옮겨 넣는다."""
    lay = lay or Layout()
    out = [(p.name, lay.to_base(p.shape), p.printed) for p in tt.assembly(plate_az, lay.edge)]
    for k, y in enumerate(tt.CLAMP_Y, start=1):
        out.append((f"클램프 {k} (가정 치수)", lay.to_base(tt.clamp(y, lay.edge)), False))
    return out


def scene_shapes(cams: tuple[Cam, ...] = (), lay: Layout | None = None) -> dict[str, Compound]:
    """로봇 장면에 넣을 물체 (돌림판 좌표). 길 찾기가 볼록 조각으로 나누므로 덩어리로 단순하게 준다: 돌림판은 턱까지
    감싼 원기둥, 받침의 귀와 잠금은 기둥 높이의 상자, 띠와 보드 통과 뒤 판은 상자다."""
    lay = lay or Layout()
    e = lay.edge
    hx0, hx1 = tt.ORB_X - tt.ORB[1] / 2 - 3.0, tt.ORB_X + tt.ORB[1] / 2 + 4.0
    c = math.cos(math.radians(tt.LOCK_AZ))
    lock0 = (tt.LOCK_POST[0] - tt.LOCK_HW) * c  # 잠금 기둥의 안쪽 모서리
    lock1 = (
        tt.PLATE_R + 1.0 + tt.LOCK_BOLT + tt.BOLT_HEAD[1] + 0.2 + tt.KNOB[0]
    ) * c  # 손잡이 바깥 모서리
    low = tt.CLIP_Z + tt.CLIP_T + tt.BOLT_HEAD[1] + 0.2  # 누름쇠 볼트 머리 위 (13.0)
    out = {
        "돌림판": cyl_z(tt.BEAD_R, 0.0, tt.PLATE_TOP),
        "잠금": box(lock0, lock1, lock0, lock1, 0.0, tt.LOCK_Z + tt.KNOB[0]),
        "누름쇠 귀": box(-10.0, tt.CLIP_POST[1], -tt.CLIP_POST_HW, tt.CLIP_POST[1], 0.0, low),
        "띠": box(-e, -20.0, -tt.STRAP_HW, tt.STRAP_HW, 0.0, low),
        "보드 통": box(hx0, hx1, -17.0, 17.0, 0.0, tt.TRAY_TOP),
        "뒤 판": box(-e - tt.HOOK[0], -e + tt.REAR_DEPTH, *tt.REAR_Y, 0.0, tt.REAR_T),
    }
    for cam in cams:
        out[f"카메라 기둥 ({cam.name})"] = pillar(cam)
    return {name: solid(shape) for name, shape in out.items()}


def scene_objects(cams: tuple[Cam, ...] = (), lay: Layout | None = None) -> list[scn.SceneObject]:
    """장면의 물체 (로봇 베이스 좌표로 옮겨 쓴다: 놓은 자리를 실측으로 바꿔도 다시 나누지 않는다)."""
    lay = lay or Layout()
    return [
        scn.SceneObject(name, shape, SCENE_MARGIN, (lay.x, lay.y, 0.0))
        for name, shape in scene_shapes(cams, lay).items()
    ]


def write_scene(path: Path = SCENE_FILE, lay: Layout | None = None) -> Path:
    """장면 파일을 쓴다 (돌림판 한 벌과 뒤 카메라 기둥. 탑은 jenga가 본 대로 따로 넣는다)."""
    return scn.write(path, "젠가 돌림판", scene_objects((cam_back(CELL, lay),), lay))


def robot_side_clear() -> dict[str, float]:
    """로봇 면(-y) 쪽이 비었는지 [mm]. 뒤 판(판 축에서 165 mm 넘게 뒤)은 따로 본다."""
    knob_top = tt.LOCK_Z + tt.KNOB[0]
    return {
        "받침이 -y로 가장 멀리 나온 곳 (판 반지름 35)": -tt.base().bounding_box().min.Y,
        "판 밖에서 가장 높은 곳 (잠금 손잡이)": knob_top,
        "판 윗면이 그보다 높은 만큼": tt.PLATE_TOP - knob_top,
        "뒤 판이 -y로 나온 곳 (판 축에서)": -tt.REAR_Y[0],
    }


def report() -> None:
    lay = Layout()
    (x0, x1), (y0, y1) = lay.desk
    print(
        f"판 축: 로봇 베이스 좌표 ({lay.x:.0f}, {lay.y:.0f}), 책상 뒤 가장자리까지 {lay.edge:.0f} mm"
    )
    print(f"돌림판 좌표로 본 책상: x {x0:.0f} ~ {x1:.0f}, y {y0:.0f} ~ {y1:.0f}")
    print(
        f"탑 면에서 책상 끝까지: 뒤 {-x0 - tt.TOWER_HALF:.0f}, 앞 {x1 - tt.TOWER_HALF:.0f}, "
        f"왼쪽 {y1 - tt.TOWER_HALF:.0f} mm"
    )
    print(
        f"한 장에 담을 것: 높이 {SEE_Z[0]:.0f} ~ {SEE_Z[1]:.0f} mm ({SEE_LAYERS}층 꼭대기), 반폭 {SEE_HALF:.0f} mm"
    )
    for name, value in robot_side_clear().items():
        print(f"  {name}: {value:.1f}")
    print(
        f"탑 전체를 정면으로 담는 렌즈 ↔ 탑 면 거리 (세워 달기): {CELL.name} {view_distance(CELL):.0f} mm, "
        f"{HBV.name} {view_distance(HBV):.0f} mm"
    )
    for cam, face in (
        (cam_back(CELL, lay), "-x"),
        (cam_out(HBV, "+y", lay=lay), "+y"),
        (cam_out(HBV, "+x", lay=lay), "+x"),
        (cam_out(HBV, "+y", 100.0, lay), "+y"),
        (cam_exit(HBV, lay=lay), "+y"),
        (cam_high(HBV, "left", lay=lay), "+y"),
        (cam_high(HBV, "back", lay=lay), "-x"),
    ):
        v = face_view(cam, face)
        x, y, z = cam.pos
        print(
            f"  {cam.name}: 렌즈 ({x:.0f}, {y:.0f}, {z:.0f}), 책상 밖으로 {overhang(cam, lay):.0f} mm, "
            f"{face} 면 {v['보이는 가장 낮은 높이']:.0f} ~ {v['보이는 가장 높은 높이']:.0f} mm 보임, "
            f"비스듬한 각 아래 {v['아래에서 면을 비스듬히 보는 각 [°]']:.0f}° 위 {v['위에서 면을 비스듬히 보는 각 [°]']:.0f}°, "
            f"세로 1 mm가 아래 {v['아래에서 세로 1 mm [화소]']:.1f} 위 {v['위에서 세로 1 mm [화소]']:.1f}화소"
        )
        e = exit_view(cam)
        print(
            f"    나오는 끝(+y): 끝면이 보이는 층 {e['끝면이 보이는 층 수']:.0f} / {e['미는 층 수']:.0f}, "
            f"비스듬한 각 {e['끝면을 비스듬히 보는 각 [°]']:.0f}°, 1 mm 나올 때 {e['1 mm 나올 때 [화소]']:.1f}화소"
        )
        for layers in (jg.LAYERS, SEE_LAYERS):
            t = top_view(cam, layers)
            print(
                f"    {layers}층 윗면: 모서리와 나온 끝 {t['윗면 모서리와 나온 끝이 드는 몫'] * 100:.0f}% 보임, "
                f"내려다보는 각 {t['윗면을 내려다보는 각 [°]']:.0f}°, 1 mm가 {t['윗면 가운데에서 1 mm [화소]']:.1f}화소"
            )


def raised_tower(
    layer: int, face: str = "-y", lay: Layout | None = None, top: float = tt.PLATE_TOP
) -> jg.Tower:
    """판 위의 탑을, layer층 블록의 끝면이 로봇 면(face)을 보게 돌려 놓은 것. 블록의 길이 방향이 로봇 면에서 탑 속으로
    가는 쪽이다. 판은 탑 면 안쪽의 네모 받침(반폭 = 판 반지름)으로 넣는다."""
    lay = lay or Layout()
    nx, ny = FACES[face]
    into = math.atan2(-ny, -nx)  # 로봇 면에서 탑 속으로 가는 방향
    yaw = into if layer % 2 else into - math.pi / 2
    return jg.Tower(lay.x, lay.y, yaw, base=top, pedestal=tt.PLATE_R)


def robot_face(
    face: str = "-y",
    layers: tuple[int, ...] = tuple(range(1, jg.LAYERS)),
    top: float = tt.PLATE_TOP,
) -> dict[tuple[int, int], str]:
    """판 위 탑의 블록 (층, 로봇이 볼 때의 자리)마다 로봇 면에서 되는 것: "밀기"(로봇 면에서 탑 속으로), "옆"·"위"(그 자리의
    블록이 로봇 면으로 나와 있을 때 나온 끝을 옆에서, 위에서 물기). 팔은 jenga 검토의 모델과 기준 그대로다 (관절 범위,
    부딪힘, 버팀 토크). 받침의 귀와 띠는 넣지 않았다 (판보다 낮고 로봇 면 밖이다)."""
    out: dict[tuple[int, int], str] = {}
    scenes: dict[float, jg.Scenes] = {}
    for k in layers:
        t = raised_tower(k, face, top=top)
        sc = scenes.setdefault(t.yaw, jg.Scenes(t))
        for i in (-1, 0, 1):
            ways = []
            if jg.push_ok(sc, k, i, 1) is not None:
                ways.append("밀기")
            if jg.side_grab_ok(sc, k, i, -1) is not None:
                ways.append("옆")
            if jg.top_grab_ok(sc, k, i, -1) is not None:
                ways.append("위")
            out[(k, i)] = " ".join(ways)
    return out


def removable(found: dict[tuple[int, int], str], layer: int, i: int) -> bool:
    """블록을 뺄 수 있는지: 판을 돌려 그 블록을 자리 p(i나 -i)에 두고 밀고, 180° 돌리면 블록이 자리 -p에서 로봇 면으로
    나온다. 거기서 문다."""
    return any(
        "밀기" in found[(layer, p)] and any(w in found[(layer, -p)] for w in ("옆", "위"))
        for p in {i, -i}
    )


def print_robot_face(face: str = "-y", top: float = tt.PLATE_TOP) -> None:
    print(
        f"판 윗면 {top:.0f} mm 위의 13층 탑, 로봇 면({face})에서 되는 것 (로봇이 볼 때의 자리 -1 · 0 · +1)"
    )
    found = robot_face(face, top=top)
    layers = sorted({k for k, _ in found})
    done = 0
    for k in layers:
        row = [found[(k, i)] for i in (-1, 0, 1)]
        can = [removable(found, k, i) for i in (-1, 0, 1)]
        done += sum(can)
        print(
            f"- {k:2d}층: "
            + " | ".join(f"{w or '안 됨':10s}" for w in row)
            + f" | 판을 돌려 뺄 수 있는 블록 {sum(can)}"
        )
    print(f"- 뺄 수 있는 블록: {3 * len(layers)}개 가운데 {done}개")
    sc = jg.Scenes(raised_tower(2, face, top=top))
    high = jg.LAYERS - 1
    while high < 24 and jg.top_place_ok(sc, high + 1) is not None:
        high += 1
    print(f"- 탑 위에 놓기: 탑이 {high}층일 때까지 (24층까지만 봤다)")


def main() -> None:
    if len(sys.argv) > 1 and sys.argv[1] == "scene":
        print(write_scene())
        return
    if len(sys.argv) > 1 and sys.argv[1] == "reach":
        face = sys.argv[2] if len(sys.argv) > 2 else "-y"
        print_robot_face(face, float(sys.argv[3]) if len(sys.argv) > 3 else tt.PLATE_TOP)
        return
    report()


if __name__ == "__main__":
    main()
