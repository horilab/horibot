// 펜던트 앱의 Vite 설정 (0048의 9).
// - 개발: `corepack pnpm dev`가 화면을 띄우고 `/api`(웹소켓)를 PC에서 띄운 컨트롤러 서비스(`serve --sim`)로 넘긴다.
// - 만들기: dist/에 쓰고, 글 파일마다 gzip으로 눌러 둔 것(.gz)을 옆에 둔다. 컨트롤러가 받는 쪽이 gzip을 받으면 그것을
//   낸다 (0048의 8). 이름에 해시가 든 파일은 assets/에 있다.

import { readFileSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { gzipSync } from "node:zlib";

import tailwindcss from "@tailwindcss/vite";
import react from "@vitejs/plugin-react";
import { defineConfig, type Plugin } from "vite";

/** 컨트롤러 서비스의 API 주소 (serve의 기본 --listen) */
const CONTROLLER = process.env.HORIBOT_CONTROLLER ?? "http://127.0.0.1:5700";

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
  plugins: [react(), tailwindcss(), precompress()],
  server: {
    proxy: {
      "/api": { target: CONTROLLER, ws: true },
    },
  },
  build: {
    outDir: "dist",
    emptyOutDir: true,
  },
});
