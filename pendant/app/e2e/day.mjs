// 펜던트 화면의 끝에서 끝까지 시험 (docs/decisions/0048-pendant-screen.md의 9).
//
// 시뮬레이션 서버, 가짜 카메라(카메라 파이와 같은 미리보기 코드), 컨트롤러 서비스(`serve --sim --pendant`, 카메라 둘의
// 주소만 가짜 카메라로 바꾼 설치 설정)를 띄우고, 헤드리스 크롬을 폰처럼(터치, 412 × 915) 열어
// 화면을 손가락으로 누르며 하루의 앞부분을 돌린다:
//   LTE처럼 느린 망에서 첫 화면과 3D 모양이 5초 안에 뜬다 → 허용 없이는 일어나기가 눌리지 않는다 → 허용을
//   누른 채 다른 손가락으로 일어나기 → 가다 허용을 떼면 길 위에 서고 까닭 카드가 뜬다 → 다시 누른 채 이어 가기 → 준비 → 조그(누르는 동안 가고 떼면 선다, 정밀은 한 걸음) → 홈 자세로
//   가기 → 자세 적어 두기 → 그리퍼 펴기와 잡기 → 관절 값 표 → 정지를 누르면 까닭 카드 → 넓은 배치에서 Space를
//   누른 채 D로 조그, Esc로 정지 → 허용을 누른 채 쉬러 가기 → 꺼짐 → 넓은 배치 → 컨트롤러가 꺼지면 끊김 띠와
//   흐린 팔. 그동안 한 번도 떨지 않는다 (떨림은 진짜 문제에만, 0048의 2). 3D는 조그하는 동안 팔을 따라 그리고, 조그
//   칸의 고름대로 화살표를 그린다. 보는 칸을 손목 카메라로 바꾸면 장이 오고, 넓은 배치는 오른쪽에 카메라 둘을 보인다.
// 크롬은 개발자 도구 규약(CDP)으로 몰고, Node에 든 웹소켓과 fetch만 쓴다 (새 꾸러미가 없다).
//
// 쓰는 것: 레포의 .venv(`uv sync`), cargo, PC에 깔린 크롬이나 엣지, 만든 화면(`corepack pnpm e2e`가 먼저 만든다).
//
//     node app/e2e/day.mjs [--shots <폴더>]     --shots를 주면 단계마다 화면을 PNG로 쓴다

import { spawn, spawnSync } from "node:child_process";
import { existsSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { createServer } from "node:net";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { createInterface } from "node:readline";
import { fileURLToPath } from "node:url";

const HERE = dirname(fileURLToPath(import.meta.url));
const REPO = resolve(HERE, "../../..");
const DIST = resolve(HERE, "../dist");
const WINDOWS = process.platform === "win32";
const PYTHON = join(REPO, WINDOWS ? ".venv/Scripts/python.exe" : ".venv/bin/python");
const BROWSERS = WINDOWS
  ? [
      "C:\\Program Files\\Google\\Chrome\\Application\\chrome.exe",
      "C:\\Program Files (x86)\\Google\\Chrome\\Application\\chrome.exe",
      "C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe",
      "C:\\Program Files\\Microsoft\\Edge\\Application\\msedge.exe",
    ]
  : ["/usr/bin/google-chrome", "/usr/bin/chromium", "/usr/bin/chromium-browser"];
/** 한 단계를 기다리는 상한 [ms]: 일어나기가 24초쯤, 쉬러 가기가 14초쯤이다 (0048의 2) */
const STEP_MS = 90_000;

/** LTE 어림: 내려받기 12 Mbps, 올리기 5 Mbps, 왕복 60 ms (CDP는 바이트/초) */
const LTE = {
  offline: false,
  latency: 60,
  downloadThroughput: (12e6 / 8) | 0,
  uploadThroughput: (5e6 / 8) | 0,
};
/** 첫 화면의 통과 기준 [ms] (0048의 5, 가정) */
const FIRST_SCREEN_MS = 5000;

const shotsArg = process.argv.indexOf("--shots");
const SHOTS = shotsArg > 0 ? resolve(process.argv[shotsArg + 1] ?? "") : undefined;

const children = [];
const temps = [];
/** 실패하면 그때의 화면을 남긴다 (--shots를 줬을 때) */
let shotOnFailure;
function cleanUp() {
  for (const child of children.reverse()) {
    try {
      child.kill();
    } catch {
      // 이미 끝났다
    }
  }
  for (const dir of temps) rmSync(dir, { recursive: true, force: true, maxRetries: 3 });
}

function log(text) {
  console.log(`${new Date().toISOString().slice(11, 23)} ${text}`);
}

function sleep(ms) {
  return new Promise((done) => setTimeout(done, ms));
}

function freePort() {
  return new Promise((done, fail) => {
    const server = createServer();
    server.on("error", fail);
    server.listen(0, "127.0.0.1", () => {
      const { port } = server.address();
      server.close(() => done(port));
    });
  });
}

/** 흐름(stdout, stderr)에서 맞는 줄이 나올 때까지 기다린다 */
function lineMatching(stream, pattern, ms, what) {
  return new Promise((done, fail) => {
    const lines = createInterface({ input: stream });
    const timer = setTimeout(
      () => fail(new Error(`${what}: ${ms / 1000}초 안에 준비되지 않았다`)),
      ms,
    );
    lines.on("line", (line) => {
      const found = pattern.exec(line);
      if (found) {
        clearTimeout(timer);
        done(found);
      }
    });
    lines.on("close", () => fail(new Error(`${what}: 준비되기 전에 끝났다`)));
  });
}

async function until(what, check, ms = STEP_MS) {
  const end = Date.now() + ms;
  let last;
  while (Date.now() < end) {
    try {
      last = await check();
      if (last) return last;
    } catch (error) {
      last = error;
    }
    await sleep(100);
  }
  throw new Error(`${what}: ${ms / 1000}초 안에 되지 않았다 (마지막 값: ${String(last)})`);
}

async function startSim(tmp) {
  if (!existsSync(PYTHON)) throw new Error(`${PYTHON}가 없다: 레포 뿌리에서 uv sync`);
  const model = join(tmp, "horibot.xml");
  const made = spawnSync(PYTHON, ["-m", "horibot_design.mjcf", "--out", model], {
    cwd: REPO,
    stdio: "ignore",
  });
  if (made.status !== 0) throw new Error("설계 MJCF를 쓰지 못했다");
  const sim = spawn(
    PYTHON,
    [
      "-m",
      "horibot_sim",
      "--port",
      "0",
      "--model",
      model,
      "--servos",
      join(REPO, "params/servos.toml"),
    ],
    { cwd: REPO, stdio: ["ignore", "pipe", "ignore"] },
  );
  children.push(sim);
  const [, port] = await lineMatching(sim.stdout, /^listening (\d+)/, 120_000, "시뮬레이션 서버");
  return `127.0.0.1:${port}`;
}

/** 가짜 카메라 (카메라 파이와 같은 미리보기 코드, horibot_camera.preview --fake): 주소 */
async function startCamera() {
  const port = await freePort();
  const camera = spawn(
    PYTHON,
    ["-m", "horibot_camera.preview", "--fake", "--host", "127.0.0.1", "--port", String(port)],
    {
      cwd: REPO,
      stdio: ["ignore", "pipe", "inherit"],
      env: { ...process.env, PYTHONIOENCODING: "utf-8" },
    },
  );
  children.push(camera);
  const [, url] = await lineMatching(camera.stdout, /(ws:\/\/\S+\/preview)/, 60_000, "가짜 카메라");
  return url;
}

/** 시험의 설치 설정: 레포의 처음 값에서 카메라 둘의 주소만 가짜 카메라로 바꾼다 */
function testInstallation(tmp, cameraUrl) {
  const text = readFileSync(join(REPO, "data/installation.toml"), "utf8");
  const start = text.indexOf("[[cameras]]");
  if (start < 0) throw new Error("data/installation.toml에 카메라가 없다");
  const cameras = [
    ["손목", "wrist", "hori2"],
    ["셀", "cell", "hori3"],
  ]
    .map(
      ([name, kind, host]) =>
        `[[cameras]]\nname = "${name}"\nkind = "${kind}"\nhost = "${host}"\nurl = "${cameraUrl}"\n`,
    )
    .join("\n");
  const path = join(tmp, "installation.toml");
  writeFileSync(path, `${text.slice(0, start)}${cameras}`);
  return path;
}

async function startController(sim, tmp, installation) {
  const built = spawnSync("cargo", ["build", "-q", "-p", "horibot-controller"], {
    cwd: REPO,
    stdio: "inherit",
  });
  if (built.status !== 0) throw new Error("컨트롤러를 빌드하지 못했다");
  const exe = join(
    REPO,
    "target",
    "debug",
    WINDOWS ? "horibot-controller.exe" : "horibot-controller",
  );
  const port = await freePort();
  const controller = spawn(
    exe,
    [
      "serve",
      "--sim",
      sim,
      "--listen",
      `127.0.0.1:${port}`,
      "--pendant",
      DIST,
      "--records",
      join(tmp, "records"),
      "--installation",
      installation,
    ],
    { cwd: REPO, stdio: ["ignore", "ignore", "inherit"] },
  );
  children.push(controller);
  const url = `http://127.0.0.1:${port}/`;
  await until("컨트롤러 서비스가 화면을 내기", async () => (await fetch(url)).ok, 120_000);
  return { controller, url };
}

/** 개발자 도구 규약(CDP)의 손님 하나 */
class Cdp {
  constructor(url) {
    this.socket = new WebSocket(url);
    this.nextId = 1;
    this.waiting = new Map();
    this.listeners = [];
    this.socket.onmessage = (message) => {
      const data = JSON.parse(String(message.data));
      if (data.id !== undefined) {
        const waiter = this.waiting.get(data.id);
        this.waiting.delete(data.id);
        if (data.error) waiter?.fail(new Error(`${waiter.method}: ${JSON.stringify(data.error)}`));
        else waiter?.done(data.result);
      } else {
        for (const listener of this.listeners) listener(data);
      }
    };
  }
  opened() {
    return new Promise((done, fail) => {
      this.socket.onopen = done;
      this.socket.onerror = () => fail(new Error("크롬의 개발자 도구에 붙지 못했다"));
    });
  }
  send(method, params = {}) {
    const id = this.nextId++;
    this.socket.send(JSON.stringify({ id, method, params }));
    return new Promise((done, fail) => this.waiting.set(id, { done, fail, method }));
  }
  async eval(expression) {
    const answer = await this.send("Runtime.evaluate", { expression, returnByValue: true });
    if (answer.exceptionDetails) throw new Error(answer.exceptionDetails.text);
    return answer.result.value;
  }
  close() {
    this.socket.close();
  }
}

async function openBrowser(tmp) {
  const exe = BROWSERS.find((path) => existsSync(path));
  if (!exe) throw new Error("크롬이나 엣지를 찾지 못했다");
  const profile = join(tmp, "browser");
  const browser = spawn(
    exe,
    [
      "--headless=new",
      "--remote-debugging-port=0",
      `--user-data-dir=${profile}`,
      "--no-first-run",
      "--no-default-browser-check",
      "--disable-extensions",
      // 3D(WebGL)를 GPU 없이 그린다: 헤드리스 크롬은 SwiftShader를 따로 허락해야 쓴다
      "--use-angle=swiftshader",
      "--enable-unsafe-swiftshader",
      "--window-size=412,915",
      "about:blank",
    ],
    { stdio: ["ignore", "ignore", "pipe"] },
  );
  children.push(browser);
  const [, endpoint] = await lineMatching(
    browser.stderr,
    /DevTools listening on (ws:\/\/\S+)/,
    30_000,
    "크롬",
  );
  const port = new URL(endpoint).port;
  const targets = await (await fetch(`http://127.0.0.1:${port}/json/list`)).json();
  const page = targets.find((target) => target.type === "page");
  if (!page) throw new Error("크롬에 열린 페이지가 없다");
  const cdp = new Cdp(page.webSocketDebuggerUrl);
  await cdp.opened();
  return cdp;
}

/**
 * 화면을 누르는 손: 손가락마다 번호가 있다 (CDP의 터치 이벤트). 누를 때는 닿아 있는 손가락을 다 적고(새 번호만
 * 누름이 된다), 뗄 때는 뗀 손가락만 적는다 (남은 손가락을 적으면 크롬은 그 손가락을 뗀다).
 */
class Hands {
  constructor(cdp) {
    this.cdp = cdp;
    this.down = new Map();
  }
  async center(testId) {
    return this.cdp.eval(`(() => {
      const box = document.querySelector('[data-testid="${testId}"]').getBoundingClientRect();
      return { x: box.x + box.width / 2, y: box.y + box.height / 2 };
    })()`);
  }
  points() {
    return [...this.down.entries()].map(([id, point]) => ({
      id,
      ...point,
      radiusX: 4,
      radiusY: 4,
    }));
  }
  async press(finger, testId) {
    this.down.set(finger, await this.center(testId));
    await this.cdp.send("Input.dispatchTouchEvent", {
      type: "touchStart",
      touchPoints: this.points(),
    });
  }
  async lift(finger) {
    const lifted = this.points().filter((point) => point.id === finger);
    this.down.delete(finger);
    await this.cdp.send("Input.dispatchTouchEvent", { type: "touchEnd", touchPoints: lifted });
  }
  async tap(finger, testId) {
    await this.press(finger, testId);
    await sleep(60);
    await this.lift(finger);
  }
}

/** 폰 크기 (세로) */
function narrowScreen(cdp) {
  return cdp.send("Emulation.setDeviceMetricsOverride", {
    width: 412,
    height: 915,
    deviceScaleFactor: 2,
    mobile: true,
  });
}

/** PC 크기 */
function wideScreen(cdp) {
  return cdp.send("Emulation.setDeviceMetricsOverride", {
    width: 1280,
    height: 800,
    deviceScaleFactor: 1,
    mobile: false,
  });
}

async function main() {
  if (!existsSync(join(DIST, "index.html")))
    throw new Error(`${DIST}에 화면이 없다: corepack pnpm build`);
  const tmp = mkdtempSync(join(tmpdir(), "pendant-e2e-"));
  temps.push(tmp);
  if (SHOTS) mkdirSync(SHOTS, { recursive: true });

  log("시뮬레이션 서버를 띄운다");
  const sim = await startSim(tmp);
  log("가짜 카메라를 띄운다");
  const cameraUrl = await startCamera();
  log(`컨트롤러 서비스를 띄운다 (시뮬레이션 ${sim})`);
  const { controller, url } = await startController(sim, tmp, testInstallation(tmp, cameraUrl));
  log("헤드리스 크롬을 폰처럼 연다");
  const cdp = await openBrowser(tmp);
  const errors = [];
  cdp.listeners.push((message) => {
    if (message.method === "Runtime.exceptionThrown") {
      errors.push(
        message.params.exceptionDetails.exception?.description ??
          message.params.exceptionDetails.text,
      );
    }
    if (message.method === "Runtime.consoleAPICalled" && message.params.type === "error") {
      errors.push(message.params.args.map((arg) => arg.value ?? arg.description).join(" "));
    }
  });
  await cdp.send("Runtime.enable");
  await cdp.send("Page.enable");
  // 떨림을 센다: 페이지가 뜨기 전에 navigator.vibrate를 바꿔 둔다
  await cdp.send("Page.addScriptToEvaluateOnNewDocument", {
    source: `window.__buzzes = 0;
      Object.defineProperty(navigator, "vibrate", {
        configurable: true,
        value: () => { window.__buzzes += 1; return true; },
      });`,
  });
  await narrowScreen(cdp);
  await cdp.send("Emulation.setTouchEmulationEnabled", { enabled: true, maxTouchPoints: 5 });
  await cdp.send("Emulation.setFocusEmulationEnabled", { enabled: true });
  // 첫 화면은 LTE처럼 느린 망에서 기억 없이 연다 (0048의 5의 통과 기준(가정): LTE에서 첫 화면 5초 안)
  await cdp.send("Network.enable");
  await cdp.send("Network.setCacheDisabled", { cacheDisabled: true });
  await cdp.send("Network.emulateNetworkConditions", LTE);
  const opened = Date.now();
  await cdp.send("Page.navigate", { url });

  const hands = new Hands(cdp);
  const text = (id) =>
    cdp.eval(`document.querySelector('[data-testid="${id}"]')?.textContent ?? null`);
  const attr = (id, name) =>
    cdp.eval(`document.querySelector('[data-testid="${id}"]')?.getAttribute("${name}") ?? null`);
  const pill = () => text("status-pill");
  const number = async (id) => Number.parseFloat((await text(id)) ?? "NaN");
  /** 조그 칸의 관절 각 [°] (관절 조그일 때) */
  const angle = (k) => number(`jog-value-${k}`);
  const effective = () =>
    until("허용이 받아짐", async () => (await attr("enable", "data-effective")) === "true");
  const KEYS = {
    Space: { key: " ", vk: 32 },
    KeyD: { key: "d", vk: 68 },
    Escape: { key: "Escape", vk: 27 },
  };
  /** PC 키 하나를 누르거나 뗀다 */
  const key = (type, code) =>
    cdp.send("Input.dispatchKeyEvent", {
      type,
      code,
      key: KEYS[code].key,
      windowsVirtualKeyCode: KEYS[code].vk,
      nativeVirtualKeyCode: KEYS[code].vk,
    });
  const shot = async (name) => {
    if (!SHOTS) return;
    const { data } = await cdp.send("Page.captureScreenshot", { format: "png" });
    writeFileSync(join(SHOTS, `${name}.png`), Buffer.from(data, "base64"));
  };
  const step = (what) => log(`- ${what}`);
  shotOnFailure = () => shot("fail");

  step("꺼짐 화면이 뜬다 (LTE처럼 느린 망에서: 허용 버튼과 3D가 5초 안)");
  await until("꺼짐", async () => (await pill()) === "꺼짐");
  await until("일어나기 버튼", async () => (await text("flow-action")) === "일어나기");
  const uiMs = Date.now() - opened;
  await until("3D 모양", async () => (await attr("viewer", "data-model")) === "ready");
  await until("3D에 팔을 그림", async () => (await attr("viewer", "data-drawn-j1")) !== null);
  const viewMs = Date.now() - opened;
  log(
    `  첫 화면 (LTE 어림): 상태와 허용 버튼 ${(uiMs / 1000).toFixed(1)}초, 3D ${(viewMs / 1000).toFixed(1)}초`,
  );
  if (uiMs > FIRST_SCREEN_MS || viewMs > FIRST_SCREEN_MS)
    throw new Error(`첫 화면이 ${FIRST_SCREEN_MS / 1000}초를 넘었다`);
  if ((await attr("viewer", "data-shapes")) !== "10") throw new Error("모양 파일을 다 읽지 못했다");
  await cdp.send("Network.emulateNetworkConditions", {
    offline: false,
    latency: 0,
    downloadThroughput: -1,
    uploadThroughput: -1,
  });
  await cdp.send("Network.setCacheDisabled", { cacheDisabled: false });
  if ((await cdp.eval("navigator.vibrate(1), window.__buzzes")) !== 1)
    throw new Error("떨림을 세지 못한다");
  await cdp.eval("window.__buzzes = 0");
  await shot("1-off");

  step("허용 없이는 일어나기가 눌리지 않는다");
  if ((await attr("flow-action", "disabled")) === null)
    throw new Error("허용 없이 일어나기가 눌린다");
  await hands.tap(2, "flow-action");
  await sleep(700);
  if ((await pill()) !== "꺼짐") throw new Error("허용 없이 일어났다");

  step("허용을 누르면 컨트롤러가 받고 조종권을 가져온다");
  await hands.press(1, "enable");
  await until("허용이 받아짐", async () => (await attr("enable", "data-effective")) === "true");
  await until("이 기기가 조종", async () => (await text("status-band")).includes("조종: 이 기기"));
  await shot("2-holding");

  step("허용을 누른 채 다른 손가락으로 일어나기");
  await until("일어나기가 눌림", async () => (await attr("flow-action", "disabled")) === null);
  await hands.tap(2, "flow-action");
  await until("일어나는 중", async () => (await pill()) === "일어나는 중");
  await sleep(3000);
  await shot("3-waking");

  step("가다 허용을 떼면 길 위에 서고 까닭 카드가 뜬다");
  await hands.lift(1);
  await until(
    "허용을 놓아 섬",
    async () => (await attr("reason-card", "data-kind")) === "enable_released",
  );
  await until("이어 가기 버튼", async () => (await text("flow-action")) === "일어나기 이어 가기");
  if ((await pill()) !== "일어나는 중") throw new Error(`놓은 뒤 흐름이 바뀌었다: ${await pill()}`);
  await shot("4-released");

  step("다시 누른 채 이어 가기 → 준비");
  await hands.press(1, "enable");
  await until("허용이 받아짐", async () => (await attr("enable", "data-effective")) === "true");
  await hands.tap(2, "flow-action");
  await until("준비", async () => (await pill()) === "준비");
  await hands.lift(1);
  await shot("5-ready");

  step("조그: 허용 없이는 −, +가 눌리지 않는다");
  if ((await attr("jog-0-plus", "disabled")) === null) throw new Error("허용 없이 조그가 눌린다");
  const start = await angle(0);

  if ((await attr("viewer", "data-arrows")) !== "joint/base")
    throw new Error(`3D의 조그 화살표: ${await attr("viewer", "data-arrows")}`);
  const drawnBefore = Number(await attr("viewer", "data-drawn-j1"));

  step("조그: 허용을 누른 채 J1 +를 누르는 동안 가고, 떼면 선다 (3D도 따라 그린다)");
  await hands.press(1, "enable");
  await effective();
  await hands.press(2, "jog-0-plus");
  await sleep(1500);
  await hands.lift(2);
  await until("J1이 갔다", async () => (await angle(0)) > start + 3);
  await until(
    "3D가 J1을 따라 그렸다",
    async () => Number(await attr("viewer", "data-drawn-j1")) > drawnBefore + 3,
  );
  await sleep(1200);
  const stopped = await angle(0);
  await sleep(500);
  if (Math.abs((await angle(0)) - stopped) > 0.2) throw new Error("떼었는데 계속 간다");
  await shot("6-jogged");

  step("3D: 직교로 바꾸면 화살표도 직교, 위에서 보기");
  await hands.tap(2, "jog-kind-cartesian");
  await until(
    "직교 화살표",
    async () => (await attr("viewer", "data-arrows")) === "cartesian/base",
  );
  await hands.tap(2, "view-top");
  await until("위에서 그렸다", async () => (await attr("viewer", "data-drawn-view")) === "top");
  await shot("6b-cartesian-top");
  // 팔이 서 있어도 고르면 바로 그린다
  await hands.tap(2, "view-camera");
  await until(
    "손목 카메라 쪽으로 그렸다",
    async () => (await attr("viewer", "data-drawn-view")) === "camera",
  );
  await shot("6c-camera");
  await hands.tap(2, "jog-kind-joint");
  await until("관절 화살표", async () => (await attr("viewer", "data-arrows")) === "joint/base");
  await hands.tap(2, "view-person");

  step("카메라: 보는 칸을 손목 카메라로 바꾸면 장이 오고, 3D로 돌아온다 (가짜 카메라)");
  await hands.tap(2, "seen-wrist");
  await until(
    "손목 카메라의 장",
    async () => Number(await attr("camera-wrist", "data-frames")) >= 3,
  );
  await until("늦음이 보인다", async () => (await attr("camera-wrist", "data-state")) === "live");
  await shot("6d-camera-wrist");
  await hands.tap(2, "seen-3d");
  await until("3D로 돌아왔다", async () => (await attr("viewer", "data-model")) === "ready");

  step("정밀: 크게 고르고 + 한 번이 한 걸음 (2°)");
  await hands.tap(2, "jog-mode-step");
  await hands.tap(2, "jog-step-large");
  const before = await angle(0);
  await hands.tap(2, "jog-0-plus");
  await until("한 걸음", async () => Math.abs((await angle(0)) - before - 2) < 0.3);
  await hands.tap(2, "jog-mode-move");

  step("자세: 허용을 누른 채 홈 자세로 가기");
  await hands.tap(2, "tab-poses");
  await until("가기가 눌림", async () => (await attr("pose-go-home", "disabled")) === null);
  await hands.tap(2, "pose-go-home");
  await hands.tap(2, "tab-jog");
  await until("홈 자세 (J1 0°)", async () => Math.abs(await angle(0)) < 0.3);
  await sleep(1000);

  step("자세: 지금 자세 적어 두기");
  await hands.tap(2, "tab-poses");
  await hands.tap(2, "pose-note");
  await until("적어 둔 값", async () => (await text("pose-noted"))?.includes("J1~J6 0.0 15.0"));
  await shot("7-noted");

  step("그리퍼: 펴기와 잡기 (잡을 것이 없어 다 닫힌다)");
  await hands.tap(2, "tab-gripper");
  await until("그리퍼 폭", async () => (await text("gripper-width")) !== null);
  await hands.tap(2, "gripper-open");
  await until("다 폈다", async () => (await number("gripper-width")) > 58);
  await hands.tap(2, "gripper-grasp");
  await until("다 닫혔다", async () => (await number("gripper-width")) < 2);
  await until("닿았다", async () => (await text("gripper-grip")) === "닿았다");
  await shot("8-gripper");

  step("상태: 관절 값 표");
  await hands.tap(2, "tab-status");
  await until("관절 값 표", async () => (await text("joint-table"))?.includes("J6"));
  await hands.lift(1);
  await shot("9-status");

  step("정지를 누르면 까닭 카드에 남는다");
  await hands.tap(3, "stop");
  await until("정지 까닭", async () => (await text("reason-card"))?.includes("정지를 눌렀다"));
  await shot("10-stopped");

  step("넓은 배치: Space를 누른 채 D를 누르는 동안 J1이 가고, Esc는 정지다");
  await wideScreen(cdp);
  await until("넓은 배치", async () => (await text("stop"))?.includes("Esc"));
  await until("넓은 배치의 3D", async () => (await attr("viewer", "data-model")) === "ready");
  const keyed = await angle(0);
  await key("keyDown", "Space");
  await effective();
  await key("keyDown", "KeyD");
  await sleep(1200);
  await key("keyUp", "KeyD");
  await key("keyUp", "Space");
  await until("J1이 갔다", async () => (await angle(0)) > keyed + 2);
  await key("keyDown", "Escape");
  await key("keyUp", "Escape");
  await until("Esc의 정지 까닭", async () =>
    (await text("reason-card"))?.includes("정지를 눌렀다"),
  );
  await shot("11-wide-keys");
  await narrowScreen(cdp);
  await until("좁은 배치", async () => !(await text("stop"))?.includes("Esc"));

  step("허용을 누른 채 쉬러 가기 → 꺼짐");
  await hands.press(1, "enable");
  await until("허용이 받아짐", async () => (await attr("enable", "data-effective")) === "true");
  await until("쉬러 가기 버튼", async () => (await text("flow-action")) === "쉬러 가기");
  await hands.tap(2, "flow-action");
  await until("쉬러 가는 중", async () => (await pill()) === "쉬러 가는 중");
  await until("꺼짐", async () => (await pill()) === "꺼짐");
  await hands.lift(1);
  await shot("12-rested");

  step("넓은 화면에서는 넓은 배치다 (왕복 시간이 보인다)");
  await wideScreen(cdp);
  await until("넓은 배치", async () => (await text("stop"))?.includes("Esc"));
  await until("왕복 시간", async () => /연결됨 \d+ ms/.test((await text("link-chip")) ?? ""));
  for (const kind of ["wrist", "cell"]) {
    await until(
      `오른쪽의 ${kind} 카메라`,
      async () => Number(await attr(`camera-${kind}`, "data-frames")) >= 3,
    );
  }
  await shot("13-wide");
  if (SHOTS) {
    // 어두운 모드의 3D 바탕 (흰 부품과 검은 부품이 다 보이는지는 그림으로 본다)
    await cdp.send("Emulation.setEmulatedMedia", {
      features: [{ name: "prefers-color-scheme", value: "dark" }],
    });
    await sleep(500);
    await shot("13b-wide-dark");
    await cdp.send("Emulation.setEmulatedMedia", { features: [] });
  }

  step("컨트롤러가 꺼지면 끊김 띠가 뜬다");
  controller.kill();
  await until("끊김 띠", async () => (await text("lost-bar"))?.includes("연결이 끊겼다"), 10_000);
  await until("3D의 팔을 흐리게", async () => (await attr("viewer", "data-dim")) === "true");
  await shot("14-lost");

  step("평소 조종에는 한 번도 떨지 않았다 (끊긴 뒤 1초가 지나도)");
  await sleep(1500);
  const buzzes = await cdp.eval("window.__buzzes");
  if (buzzes !== 0) throw new Error(`평소 조종에 ${buzzes}번 떨었다`);

  cdp.close();
  if (errors.length > 0) throw new Error(`페이지 오류:\n${errors.join("\n")}`);
}

try {
  await main();
  log("통과");
  cleanUp();
  process.exit(0);
} catch (error) {
  log(`실패: ${error instanceof Error ? error.message : String(error)}`);
  await shotOnFailure?.().catch(() => {});
  cleanUp();
  process.exit(1);
}
