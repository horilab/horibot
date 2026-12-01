// 펜던트 앱의 Vite 설정 (0048의 9).
// - 개발: `corepack pnpm dev`가 화면을 띄우고 `/api`(웹소켓)를 PC에서 띄운 컨트롤러 서비스(`serve --sim`)로 넘긴다.
// - 만들기: dist/에 쓰고, 글 파일마다 gzip으로 눌러 둔 것(.gz)을 옆에 둔다. 컨트롤러가 받는 쪽이 gzip을 받으면 그것을
//   낸다 (0048의 8). 이름에 해시가 든 파일은 assets/에 있다.
// - 3D 모양 파일 (0048의 5): 레포의 data/model/(설계 코드가 낸다)을 개발 서버는 `/model/`로 내고, 만들기는
//   dist/model/에 gzip과 같이 넣는다. 그래서 배포(dist를 판 폴더의 pendant/로)와 끝에서 끝까지 시험이 같은 파일을 쓴다.

import { existsSync, mkdirSync, readdirSync, readFileSync, writeFileSync } from "node:fs";
import { join, resolve } from "node:path";
import { gzipSync } from "node:zlib";

import tailwindcss from "@tailwindcss/vite";
import react from "@vitejs/plugin-react";
import { defineConfig, type Plugin } from "vite";

/** 컨트롤러 서비스의 API 주소 (serve의 기본 --listen) */
const CONTROLLER = process.env.HORIBOT_CONTROLLER ?? "http://127.0.0.1:5700";
/** 3D 모양 파일 (`uv run python -m horibot_design.model build`) */
const MODEL = resolve(import.meta.dirname, "../../data/model");
/** 모양 폴더에서 내는 파일: 목록과, 이름이 내용의 해시인 GLB */
const MODEL_FILE = /^(manifest\.json|[0-9a-f]{16}\.glb)$/;

function model(): Plugin {
  return {
    name: "horibot-model",
    configureServer(server) {
      server.middlewares.use("/model", (request, response, next) => {
        const name = decodeURIComponent((request.url ?? "").split("?")[0] ?? "").replace(
          /^\/+/,
          "",
        );
        const path = join(MODEL, name);
        if (!MODEL_FILE.test(name) || !existsSync(path)) {
          next();
          return;
        }
        response.setHeader(
          "Content-Type",
          name.endsWith(".json") ? "application/json" : "model/gltf-binary",
        );
        response.setHeader("Cache-Control", "no-cache");
        response.end(readFileSync(path));
      });
    },
    writeBundle(options) {
      const out = join(options.dir ?? "dist", "model");
      mkdirSync(out, { recursive: true });
      for (const name of readdirSync(MODEL)) {
        if (!MODEL_FILE.test(name)) continue;
        const data = readFileSync(join(MODEL, name));
        writeFileSync(join(out, name), data);
        writeFileSync(join(out, `${name}.gz`), gzipSync(data, { level: 9 }));
      }
    },
  };
}

function precompress(): Plugin {
  return {
    name: "horibot-precompress",
    apply: "build",
    writeBundle(options, bundle) {
      const dir = options.dir ?? "dist";
      for (const name of Object.keys(bundle)) {
        if (!/\.(js|css|html|svg|json)$/.test(name)) continue;
        const path = join(dir, name);
        writeFileSync(`${path}.gz`, gzipSync(readFileSync(path), { level: 9 }));
      }
    },
  };
}

export default defineConfig({
  plugins: [react(), tailwindcss(), precompress(), model()],
  server: {
    proxy: {
      "/api": { target: CONTROLLER, ws: true },
    },
  },
  build: {
    outDir: "dist",
    emptyOutDir: true,
    // 3D 코드(three, R3F)는 첫 화면 뒤에 따로 받는 덩어리라 크다 (view/ViewerSlot.tsx)
    chunkSizeWarningLimit: 1100,
  },
});
