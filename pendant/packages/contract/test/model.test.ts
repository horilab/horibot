// 모양 목록의 타입과 자세 계산 (0048의 5, 9): 레포의 모양 목록(data/model/manifest.json)을 읽을 수 있고 크기 목표 안인지,
// 자세 → 행렬이 맞는지.

import { existsSync, readFileSync } from "node:fs";

import { expect, test } from "vitest";

import { isModelManifest, poseMatrix, rotateVector, transformPoint } from "../src/model";

const MODEL = new URL("../../../../data/model/", import.meta.url);

test("레포의 모양 목록을 읽고, 링크마다 파일이 있고, 크기 목표 안이다", () => {
  const manifest: unknown = JSON.parse(readFileSync(new URL("manifest.json", MODEL), "utf8"));
  expect(isModelManifest(manifest)).toBe(true);
  if (!isModelManifest(manifest)) return;
  const names = manifest.shapes.map((shape) => shape.name);
  expect(names.slice(0, 7)).toEqual([
    "link0",
    "link1",
    "link2",
    "link3",
    "link4",
    "link5",
    "link6",
  ]);
  for (const shape of manifest.shapes) {
    expect(existsSync(new URL(shape.file, MODEL)), shape.file).toBe(true);
    expect(shape.file).toMatch(/^[0-9a-f]{16}\.glb$/);
  }
  // 손가락은 도구의 부품이고 열림 폭을 따라 서로 반대쪽으로 옮겨 간다
  const fingers = manifest.shapes.filter((shape) => shape.slide_mm_per_mm);
  expect(fingers).toHaveLength(2);
  const [a, b] = fingers.map((shape) => shape.slide_mm_per_mm ?? [0, 0, 0]);
  expect(a?.map((v, k) => v + (b?.[k] ?? 0))).toEqual([0, 0, 0].map(() => expect.closeTo(0, 6)));
  // 목표 (0048의 5, 어림): 2 MB, 삼각형 10만, 덩어리 30
  expect(manifest.bytes).toBeLessThanOrEqual(2_000_000);
  expect(manifest.triangles).toBeLessThanOrEqual(100_000);
  expect(manifest.meshes).toBeLessThanOrEqual(30);
});

test("꼴이 다르거나 칸이 빠진 목록은 받지 않는다", () => {
  expect(isModelManifest(null)).toBe(false);
  expect(isModelManifest({ format: 2, shapes: [], camera: {} })).toBe(false);
  expect(
    isModelManifest({ format: 1, shapes: [{ name: "link9", file: "a.glb", link: 9 }], camera: {} }),
  ).toBe(false);
});

test("자세를 행렬로: 사원수의 돌림과 mm 옮김", () => {
  const close = (v: number[], want: number[]) =>
    expect(v.map((x) => Math.round(x * 1e9) / 1e9 + 0)).toEqual(want);
  // z 둘레로 90°: x → y
  const s = Math.SQRT1_2;
  const m = poseMatrix({ xyz_mm: [10, 20, 30], quat_xyzw: [0, 0, s, s] });
  close(transformPoint(m, [1, 0, 0]), [10, 21, 30]);
  close(rotateVector(m, [0, 1, 0]), [-1, 0, 0]);
  // x 둘레로 180° (끝점이 아래를 보는 자세): z → -z, 옮김은 마지막 열
  const down = poseMatrix({ xyz_mm: [252.4, 0.3, 108.6], quat_xyzw: [1, 0, 0, 0] });
  close(rotateVector(down, [0, 0, 1]), [0, 0, -1]);
  close(down.slice(12, 15), [252.4, 0.3, 108.6]);
  // 단위가 아닌 사원수도 돌림만 남는다
  close(
    rotateVector(poseMatrix({ xyz_mm: [0, 0, 0], quat_xyzw: [0, 0, 2, 2] }), [1, 0, 0]),
    [0, 1, 0],
  );
});
