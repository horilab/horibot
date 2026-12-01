// 레포의 모양 파일 (data/model/, 0048의 5): 화면과 같은 읽개(GLTFLoader와 meshopt 디코더)로 풀리고, 파일마다
// 모양이 부딪힘 자료(data/collision/)의 같은 부품과 같은 링크 좌표에 있는지 본다. 모양 파일의 메시와 부딪힘 검사의
// 조각은 같은 설계 형상에서 따로 만들어서, 두 상자는 메시의 현 오차만큼 다를 수 있다.

import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";

import { isModelManifest, type ModelManifest } from "@horibot/contract";
import { Box3, Matrix4, Mesh, Vector3 } from "three";
import { describe, expect, test } from "vitest";

import { parseShape } from "../src/load";

// 시험 환경(happy-dom)의 URL은 Node의 것이 아니라서 경로로 읽는다
const REPO = join(dirname(fileURLToPath(import.meta.url)), "../../../..");
const read = (path: string) => readFileSync(join(REPO, path));
/** 두 상자의 차이 허용 [mm]: 모양 메시의 현 오차(0.5 mm)와 양자화 */
const TOLERANCE_MM = 1.0;

interface CollisionPart {
  name: string;
  frame: string;
  hardware: boolean;
  tool: string;
  slide: [number, number, number] | null;
  key: string;
}
interface CollisionManifest {
  frames: Record<string, { link: number; T_link_frame: number[][] }>;
  parts: CollisionPart[];
}

const manifest = JSON.parse(read("data/model/manifest.json").toString()) as ModelManifest;
const collision = JSON.parse(read("data/collision/parts.json").toString()) as CollisionManifest;

/** 행(4×4 배열) → three 행렬 */
function matrixOf(rows: number[][]): Matrix4 {
  return new Matrix4().set(...(rows.flat() as Parameters<Matrix4["set"]>));
}

/** 부딪힘 자료의 부품들을 링크 좌표에 놓은 조각 꼭짓점의 상자 */
function collisionBox(parts: CollisionPart[]): Box3 {
  const box = new Box3();
  const point = new Vector3();
  for (const part of parts) {
    const frame = collision.frames[part.frame];
    if (!frame) throw new Error(`틀이 없다: ${part.frame}`);
    const T = matrixOf(frame.T_link_frame);
    const data = JSON.parse(read(`data/collision/pieces/${part.key}.json`).toString()) as {
      pieces: number[][];
    };
    for (const piece of data.pieces) {
      for (let k = 0; k < piece.length; k += 3) {
        box.expandByPoint(
          point.set(piece[k] ?? 0, piece[k + 1] ?? 0, piece[k + 2] ?? 0).applyMatrix4(T),
        );
      }
    }
  }
  return box;
}

/** 모양 파일 하나가 맡는 부딪힘 자료의 부품 (나사·너트는 모양 파일에 없다) */
function partsOf(shape: ModelManifest["shapes"][number]): CollisionPart[] {
  return collision.parts.filter((part) => {
    const frame = collision.frames[part.frame];
    if (part.hardware || !frame || frame.link !== shape.link) return false;
    if (shape.slide_mm_per_mm) {
      if (part.tool !== "gripper" || !part.slide) return false;
      // 손가락은 링크 좌표의 옮김이 같은 부품끼리 한 파일이다
      const R = matrixOf(frame.T_link_frame).extractRotation(matrixOf(frame.T_link_frame));
      const moved = new Vector3(...part.slide).applyMatrix4(R);
      return moved.distanceTo(new Vector3(...shape.slide_mm_per_mm)) < 1e-6;
    }
    if (shape.tool) return part.tool === shape.tool && part.slide === null;
    return part.tool === "";
  });
}

describe("레포의 모양 파일", () => {
  test("모양 목록을 읽는다", () => {
    expect(isModelManifest(manifest)).toBe(true);
  });

  test.each(manifest.shapes.map((shape) => [shape.name, shape] as const))(
    "%s: 화면의 읽개로 풀리고 부딪힘 자료와 같은 자리에 있다",
    async (_name, shape) => {
      const data = read(`data/model/${shape.file}`);
      const object = await parseShape(
        data.buffer.slice(data.byteOffset, data.byteOffset + data.byteLength),
      );
      object.updateMatrixWorld(true);
      let triangles = 0;
      const box = new Box3();
      object.traverse((child) => {
        if (!(child instanceof Mesh)) return;
        const index = child.geometry.getIndex();
        triangles += (index ? index.count : child.geometry.getAttribute("position").count) / 3;
        // 책상 판은 부딪힘 자료에 없다 (안전 평면으로 본다)
        if (child.material.name !== "desk") box.expandByObject(child, true);
      });
      expect(triangles).toBe(shape.triangles);
      const want = collisionBox(partsOf(shape));
      expect(want.isEmpty(), "맞는 부딪힘 부품이 없다").toBe(false);
      for (const axis of ["x", "y", "z"] as const) {
        expect(box.min[axis], `${axis} 아래`).toBeCloseTo(want.min[axis], 0);
        expect(Math.abs(box.min[axis] - want.min[axis])).toBeLessThan(TOLERANCE_MM);
        expect(Math.abs(box.max[axis] - want.max[axis])).toBeLessThan(TOLERANCE_MM);
      }
    },
  );
});
