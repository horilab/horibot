// 펜던트 화면의 끝에서 끝까지 시험 (docs/decisions/0048-pendant-screen.md의 9).
//
// 시뮬레이션 서버와 컨트롤러 서비스(`serve --sim --pendant`)를 띄우고, 헤드리스 크롬을 폰처럼(터치, 412 × 915) 열어
// 화면을 손가락으로 누르며 하루의 앞부분을 돌린다:
//   허용 없이는 일어나기가 눌리지 않는다 → 허용을 누른 채 다른 손가락으로 일어나기 → 가다 허용을 떼면 길 위에 서고
//   까닭 카드가 뜬다 → 다시 누른 채 이어 가기 → 준비 → 정지를 누르면 까닭 카드 → 허용을 누른 채 쉬러 가기 → 꺼짐
//   → 넓은 배치 → 컨트롤러가 꺼지면 끊김 띠. 그동안 한 번도 떨지 않는다 (떨림은 진짜 문제에만, 0048의 2).
// 크롬은 개발자 도구 규약(CDP)으로 몰고, Node에 든 웹소켓과 fetch만 쓴다 (새 꾸러미가 없다).
//
// 쓰는 것: 레포의 .venv(`uv sync`), cargo, PC에 깔린 크롬이나 엣지, 만든 화면(`corepack pnpm e2e`가 먼저 만든다).
//
//     node app/e2e/day.mjs [--shots <폴더>]     --shots를 주면 단계마다 화면을 PNG로 쓴다

import { spawn, spawnSync } from "node:child_process";
import { existsSync, mkdirSync, mkdtempSync, rmSync, writeFileSync } from "node:fs";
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

const shotsArg = process.argv.indexOf("--shots");
const SHOTS = shotsArg > 0 ? resolve(process.argv[shotsArg + 1] ?? "") : undefined;

const children = [];
const temps = [];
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

async function startController(sim, tmp) {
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

async function main() {
  if (!existsSync(join(DIST, "index.html")))
    throw new Error(`${DIST}에 화면이 없다: corepack pnpm build`);
  const tmp = mkdtempSync(join(tmpdir(), "pendant-e2e-"));
  temps.push(tmp);
  if (SHOTS) mkdirSync(SHOTS, { recursive: true });

  log("시뮬레이션 서버를 띄운다");
  const sim = await startSim(tmp);
  log(`컨트롤러 서비스를 띄운다 (시뮬레이션 ${sim})`);
  const { controller, url } = await startController(sim, tmp);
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
  await cdp.send("Emulation.setDeviceMetricsOverride", {
    width: 412,
    height: 915,
    deviceScaleFactor: 2,
    mobile: true,
  });
  await cdp.send("Emulation.setTouchEmulationEnabled", { enabled: true, maxTouchPoints: 5 });
  await cdp.send("Emulation.setFocusEmulationEnabled", { enabled: true });
  await cdp.send("Page.navigate", { url });

  const hands = new Hands(cdp);
  const text = (id) =>
    cdp.eval(`document.querySelector('[data-testid="${id}"]')?.textContent ?? null`);
  const attr = (id, name) =>
    cdp.eval(`document.querySelector('[data-testid="${id}"]')?.getAttribute("${name}") ?? null`);
  const pill = () => text("status-pill");
  const shot = async (name) => {
    if (!SHOTS) return;
    const { data } = await cdp.send("Page.captureScreenshot", { format: "png" });
    writeFileSync(join(SHOTS, `${name}.png`), Buffer.from(data, "base64"));
  };
  const step = (what) => log(`- ${what}`);

  step("꺼짐 화면이 뜬다");
  await until("꺼짐", async () => (await pill()) === "꺼짐");
  await until("일어나기 버튼", async () => (await text("flow-action")) === "일어나기");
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

  step("정지를 누르면 까닭 카드에 남는다");
  await hands.tap(3, "stop");
  await until("정지 까닭", async () => (await text("reason-card"))?.includes("정지를 눌렀다"));
  await shot("6-stopped");

  step("허용을 누른 채 쉬러 가기 → 꺼짐");
  await hands.press(1, "enable");
  await until("허용이 받아짐", async () => (await attr("enable", "data-effective")) === "true");
  await until("쉬러 가기 버튼", async () => (await text("flow-action")) === "쉬러 가기");
  await hands.tap(2, "flow-action");
  await until("쉬러 가는 중", async () => (await pill()) === "쉬러 가는 중");
  await until("꺼짐", async () => (await pill()) === "꺼짐");
  await hands.lift(1);
  await shot("7-rested");

  step("넓은 화면에서는 넓은 배치다");
  await cdp.send("Emulation.setDeviceMetricsOverride", {
    width: 1280,
    height: 800,
    deviceScaleFactor: 1,
    mobile: false,
  });
  await until("넓은 배치", async () => (await text("stop"))?.includes("Esc"));
  await shot("8-wide");

  step("컨트롤러가 꺼지면 끊김 띠가 뜬다");
  controller.kill();
  await until("끊김 띠", async () => (await text("lost-bar"))?.includes("연결이 끊겼다"), 10_000);
  await shot("9-lost");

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
  cleanUp();
  process.exit(1);
}
