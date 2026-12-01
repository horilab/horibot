// 뽑은 TypeScript 타입이 정의 파일(schema/horibot-api.json)에서 다시 뽑은 것과 같은지 본다. Python 타입은
// packages/bus/tests/test_api.py, 정의 파일은 crates/api/tests/schema.rs가 본다.

import { readFileSync } from "node:fs";

import { expect, test } from "vitest";

import { apiTypes } from "../scripts/api-types.mjs";

const read = (relative: string) => readFileSync(new URL(relative, import.meta.url), "utf8");

test("뽑은 타입이 정의 파일과 같다", async () => {
  const schema = read("../../../../schema/horibot-api.json");
  const written = read("../src/api.ts");
  expect(written, "`uv run tools/api_types.py`로 다시 만든다").toBe(await apiTypes(schema));
});

test("판이 정의 파일의 판과 같다", async () => {
  const schema = JSON.parse(read("../../../../schema/horibot-api.json")) as Record<string, unknown>;
  const { API_VERSION } = await import("../src/api");
  expect(API_VERSION).toBe(schema["x-api-version"]);
});
