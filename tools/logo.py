"""호리봇 로고: 홈 자세를 로봇 오른쪽(-y)에서 본 그림 (docs/decisions/0019-ur-look.md의 로고).

관절 자리는 설계의 운동학(`values.load_robot`)에 로봇 설정의 홈 자세(`data/robot.toml`의 `home_deg`)를 넣어 낸다. 색은
실물을 따른다: 흰 관과 팔꿈치, 검은 베이스·어깨·손목 원통·그리퍼 (`horibot_design.model`의 흰 PLA, 검은 PLA). 관과
관절은 16화소에서도 보이게 실제보다 굵게 그리고, 그리퍼는 손가락 둘이 보이게 그린다.

판 없이 팔만 그리고, 팔 둘레에 테를 둘러 바탕과 가른다. 테는 밝은 바탕에서 검고 어두운 바탕에서 밝다. 바탕에 따라
바꿀 수 없는 그림(폰 홈 화면, ICO, GitHub 조직 그림)은 흰 판에 검은 테로 그린다. 쓰는 곳마다 판을 낸다:

- 펜던트 화면의 탭 아이콘: `pendant/app/public/favicon.svg`. 테 색은 브라우저의 밝게·어둡게를 따른다. 관 글자는 그
  크기에서 읽히지 않아 뺀다. `favicon.ico`(16, 32, 48화소)는 SVG를 읽지 못하는 브라우저 몫이라 흰 판이다.
- 펜던트 상태 띠의 로고: `pendant/app/src/screens/logo.svg` (탭 아이콘과 같은 그림). 화면에 바로 넣어 테 색을 화면의
  색 변수 `--logo-contour`(`pendant/app/src/index.css`)가 정한다. 화면 모드를 기기와 다르게 골라도 따라간다.
- 펜던트의 폰 홈 화면 아이콘: `pendant/app/public/apple-touch-icon.png`(180화소, 흰 판). 관 글자를 넣고, 모서리는 폰이
  둥글리므로 둥글리지 않는다.
- README 맨 위: `docs/logo.png`(밝은 바탕), `docs/logo-dark.png`(어두운 바탕). 512화소, 관 글자, 판 없음.
- GitHub 조직 그림: `build/logo/avatar.png`(512화소, 흰 판, 관 글자). 레포에 두지 않고 손으로 올린다.

PNG와 ICO는 PC의 크롬(없으면 엣지)을 헤드리스로 띄워 그린다. 홈 자세나 링크 길이를 바꾸면 다시 돌린다.

    uv run tools/logo.py
"""

from __future__ import annotations

import base64
import math
import subprocess
import sys
import tempfile
import tomllib
from pathlib import Path

import numpy as np
from PIL import Image

from horibot_design.guide.selftest import find_browser
from horibot_design.robot import flange_pose, link_poses
from horibot_design.values import load_robot

REPO = Path(__file__).resolve().parents[1]
PUBLIC = REPO / "pendant" / "app" / "public"
BAND = REPO / "pendant" / "app" / "src" / "screens" / "logo.svg"
DOCS = REPO / "docs"
AVATAR = REPO / "build" / "logo" / "avatar.png"
FONT = (
    REPO / "data" / "fonts" / "montserrat" / "Montserrat-ExtraBold.ttf"
)  # 실물 관 글자의 글꼴 (0019)

WHITE, SHADE, BLACK, HUB = "#f6f7f9", "#d5dbe5", "#23262b", "#3b4048"
DARK_CONTOUR = "#e9edf2"  # 어두운 바탕의 테 (밝은 바탕의 테는 BLACK)
PLATE = "#ffffff"
TUBE = 6.6  # 관 굵기 (실제 지름 40 mm면 5.0)
SCALE = 0.1258  # 아이콘 단위 / mm: 책상에서 팔꿈치 꼭대기까지가 64칸 가운데 50칸쯤
CONTOUR = 1.4  # 팔 둘레 테의 굵기 (둘레로 0.7칸)
ZOOM = 1.12  # 판이 없으면 64칸을 더 채운다


def side_view() -> dict[str, tuple[float, float]]:
    """홈 자세의 관절 자리를 옆(-y)에서 본 (x, z) [mm]."""
    settings = tomllib.loads((REPO / "data" / "robot.toml").read_text(encoding="utf-8"))
    q = np.radians(settings["poses"]["home_deg"])
    robot = load_robot()
    poses = link_poses(robot, q)
    at = {f"j{k + 1}": (T[0, 3] * 1000, T[2, 3] * 1000) for k, T in enumerate(poses)}
    flange = flange_pose(robot, q)
    at["flange"] = (flange[0, 3] * 1000, flange[2, 3] * 1000)
    return at


def num(v: float) -> str:
    return f"{v:.2f}".rstrip("0").rstrip(".")


def svg(
    at: dict[str, tuple[float, float]], letters: bool, plate: bool, rounded: bool = True
) -> str:
    """로고 SVG (64 × 64). 팔이 가운데에 오도록 베이스 발판의 왼끝에서 J4 원통의 오른끝까지의 가운데를 맞춘다.

    판이 없으면 테 색을 CSS 변수 `--logo-contour`가 정하고, 변수가 없으면(탭 아이콘) 밝게·어둡게를 따른다."""
    left, right = at["j2"][0] - 8.6 / SCALE, at["j4"][0] + 4.5 / SCALE

    def X(x: float) -> float:
        return 32 + (x - (left + right) / 2) * SCALE

    def Y(z: float) -> float:
        return 57.8 - z * SCALE

    j2x, j2y = X(at["j2"][0]), Y(at["j2"][1])
    j3x, j3y = X(at["j3"][0]), Y(at["j3"][1])
    j4x, j4y = X(at["j4"][0]), Y(at["j4"][1])
    j6x, flange = X(at["j6"][0]), Y(at["flange"][1])
    n = num
    # 판 (x, y, 너비, 높이, 모서리, 색)을 그리는 차례대로: 베이스(발판, 몸통, 흰 고리, 어깨 기둥), 손목(옆으로 누운 J5
    # 원통과 서 있는 J6 원통. J4에서 옆으로 비켜 아래팔 뒤에 있다), 플랜지와 그리퍼, 손가락 둘
    boxes = [
        (j2x - 8.6, 55.4, 17.2, 2.9, 1.2, BLACK),
        (j2x - 5.6, Y(100), 11.2, 56 - Y(100), 1.6, BLACK),
        (j2x - 5.9, Y(102) - 0.4, 11.8, 1.3, 0.6, WHITE),
        (j2x - 3.8, j2y, 7.6, Y(100) - j2y, 0, BLACK),
        (j6x, j4y - 3.2, j4x - j6x, 6.4, 0, SHADE),
        (j6x - 3.4, j4y - 3.6, 6.8, flange - (j4y - 3.6), 1, WHITE),
        (j6x - 4.2, flange, 8.4, 1.6, 0.5, BLACK),
        (j6x - 3.3, flange + 1.4, 6.6, 3.6, 0, BLACK),
        (j6x - 5.6, flange + 4.8, 11.2, 2.2, 0.6, BLACK),
        (j6x - 5.2, flange + 6.6, 2.2, 4.8, 0.6, BLACK),
        (j6x + 3, flange + 6.6, 2.2, 4.8, 0.6, BLACK),
    ]
    tubes = (((j2x, j2y), (j3x, j3y)), ((j3x, j3y), (j4x, j4y)))  # 위팔, 아래팔

    def box(x: float, y: float, w: float, h: float, r: float, fill: str | None) -> str:
        paint = f' fill="{fill}"' if fill else ""
        return f'<rect x="{n(x)}" y="{n(y)}" width="{n(w)}" height="{n(h)}" rx="{n(r)}"{paint}/>'

    def tube(
        a: tuple[float, float], b: tuple[float, float], width: float, color: str | None
    ) -> str:
        paint = f' stroke="{color}"' if color else ""
        return f'<line x1="{n(a[0])}" y1="{n(a[1])}" x2="{n(b[0])}" y2="{n(b[1])}"{paint} stroke-width="{n(width)}"/>'

    out = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 64 64" class="horibot-logo">']
    if plate:
        corner = "14" if rounded else "0"
        out += [f'<rect width="64" height="64" rx="{corner}" fill="{PLATE}"/>', "<g>"]
        contour = f'<g fill="{BLACK}" stroke="{BLACK}" stroke-width="{n(CONTOUR)}" stroke-linejoin="round">'
    else:
        rule = (
            ".horibot-logo .contour{{fill:var(--logo-contour,{0});stroke:var(--logo-contour,{0})}}"
        )
        out += [
            f"<style>{rule.format(BLACK)}@media (prefers-color-scheme:dark){{{rule.format(DARK_CONTOUR)}}}</style>",
            f'<g transform="translate(32 32) scale({n(ZOOM)}) translate(-32 -32)">',
        ]
        contour = f'<g class="contour" stroke-width="{n(CONTOUR)}" stroke-linejoin="round">'
    # 팔 둘레 테: 모든 부품을 테 색으로 한 번 굵게 그리고, 그 위에 다시 그려 바깥 둘레만 남긴다
    out.append(contour)
    out += [box(x, y, w, h, r, None) for x, y, w, h, r, _ in boxes]
    out += [tube(a, b, TUBE + 1 + CONTOUR, None) for a, b in tubes]
    out += [
        f'<circle cx="{n(x)}" cy="{n(y)}" r="{n(r)}"/>'
        for x, y, r in ((j2x, j2y, 4.9), (j3x, j3y, 4.5 + 0.55), (j4x, j4y, 4.5))
    ]
    out.append("</g>")
    out += [box(*b) for b in boxes]
    # 위팔과 아래팔: 흰 관, 뒤의 흰 손목과 가르는 얇은 테
    out += [
        tube(a, b, width, color)
        for color, width in ((BLACK, TUBE + 1), (WHITE, TUBE))
        for a, b in tubes
    ]
    if letters:
        font = 'font-family="Montserrat, Arial Black, sans-serif" font-weight="800" font-size="3.6"'
        for word, (a, b) in zip(("BOMI", "HORI"), tubes, strict=True):
            mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            angle = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
            out.append(
                f'<text x="{n(mx)}" y="{n(my)}" {font} fill="{BLACK}" text-anchor="middle" dominant-baseline="central" '
                f'transform="rotate({n(angle)} {n(mx)} {n(my)})">{word}</text>'
            )
    out += [
        # 관절: 어깨(J2, 검정), 팔꿈치(J3, 흰 원통에 검은 테), 손목 1(J4, 검정)
        f'<circle cx="{n(j2x)}" cy="{n(j2y)}" r="4.9" fill="{BLACK}"/>',
        f'<circle cx="{n(j2x)}" cy="{n(j2y)}" r="1.5" fill="{HUB}"/>',
        f'<circle cx="{n(j3x)}" cy="{n(j3y)}" r="4.5" fill="{WHITE}" stroke="{BLACK}" stroke-width="1.1"/>',
        f'<circle cx="{n(j3x)}" cy="{n(j3y)}" r="1.4" fill="{SHADE}"/>',
        f'<circle cx="{n(j4x)}" cy="{n(j4y)}" r="4.5" fill="{BLACK}"/>',
        f'<circle cx="{n(j4x)}" cy="{n(j4y)}" r="1.4" fill="{HUB}"/>',
        "</g>",
        "</svg>",
    ]
    return "\n".join(out) + "\n"


def render(browser: str, text: str, size: int, css: str = "") -> Image.Image:
    """SVG를 헤드리스 브라우저로 size × size 화소에 그린다 (그림 밖은 투명). 관 글자는 실물 글자와 같은 글꼴로
    그린다: SVG를 페이지에 바로 넣고 글꼴을 페이지에 싣는다 (img로 넣은 SVG는 글꼴 파일을 읽지 않는다). css는
    페이지에 더할 규칙이다 (어두운 바탕의 테 색 같은 것)."""
    font = base64.b64encode(FONT.read_bytes()).decode("ascii")
    markup = text.replace("<svg ", f'<svg width="{size}" height="{size}" ', 1)
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        page = folder / "logo.html"
        page.write_text(
            "<!doctype html><html><head><meta charset='utf-8'><style>"
            "@font-face{font-family:'Montserrat';font-weight:800;"
            f"src:url(data:font/ttf;base64,{font}) format('truetype')}}"
            f"html,body{{margin:0;background:transparent}}svg{{display:block}}{css}</style></head>"
            f"<body>{markup}</body></html>",
            encoding="utf-8",
        )
        shot = folder / "logo.png"
        subprocess.run(
            [
                browser,
                "--headless=new",
                "--disable-gpu",
                "--hide-scrollbars",
                "--default-background-color=00000000",
                "--force-device-scale-factor=1",
                "--virtual-time-budget=3000",
                f"--window-size={size},{size}",
                f"--screenshot={shot}",
                page.as_uri(),
            ],
            check=True,
            capture_output=True,
            timeout=60,
        )
        with Image.open(shot) as image:
            return image.convert("RGBA").crop((0, 0, size, size))


def shrink(image: Image.Image, size: int) -> Image.Image:
    return image.resize((size, size), Image.Resampling.LANCZOS)


def main() -> None:
    browser = find_browser()
    if browser is None:
        sys.exit("크롬이나 엣지가 없어 PNG와 ICO를 그리지 못한다")
    at = side_view()
    mark = svg(at, letters=False, plate=False)
    for path in (PUBLIC / "favicon.svg", BAND):
        path.write_text(mark, encoding="utf-8")
    tile = svg(at, letters=False, plate=True)
    icons = [shrink(render(browser, tile, 256), s) for s in (48, 32, 16)]
    icons[0].save(
        PUBLIC / "favicon.ico", sizes=[(48, 48), (32, 32), (16, 16)], append_images=icons[1:]
    )
    square = svg(at, letters=True, plate=True, rounded=False)
    shrink(render(browser, square, 720), 180).convert("RGB").save(PUBLIC / "apple-touch-icon.png")
    AVATAR.parent.mkdir(parents=True, exist_ok=True)
    shrink(render(browser, square, 1024), 512).convert("RGB").save(AVATAR)
    big = svg(at, letters=True, plate=False)
    shrink(render(browser, big, 1024), 512).save(DOCS / "logo.png")
    dark = f":root{{--logo-contour:{DARK_CONTOUR}}}"
    shrink(render(browser, big, 1024, dark), 512).save(DOCS / "logo-dark.png")
    joints = ", ".join(f"{k} ({x:.1f}, {z:.1f})" for k, (x, z) in at.items())
    print(f"홈 자세를 옆에서 본 자리 [mm]: {joints}")
    print(
        "썼다: pendant/app/public/favicon.svg, favicon.ico, apple-touch-icon.png, "
        "pendant/app/src/screens/logo.svg, docs/logo.png, docs/logo-dark.png, build/logo/avatar.png"
    )


if __name__ == "__main__":
    main()
