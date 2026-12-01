import react from "@vitejs/plugin-react";
import { defineConfig } from "vitest/config";

export default defineConfig({
  plugins: [react()],
  test: {
    name: "scene",
    environment: "happy-dom",
    // 레포의 모양 파일을 푸는 시험이 meshopt 디코더(WebAssembly)를 띄운다
    testTimeout: 20_000,
  },
});
