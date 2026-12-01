// 3D 모양 목록과 자세 계산 (0048의 5, 9): 설계 코드가 낸 모양 목록(`/model/manifest.json`, 원본은
// `uv run python -m horibot_design.model build`)의 타입과, API의 자세를 4×4 행렬로 바꾸는 계산.

import type { Pose } from "./api";

/** 모양 목록의 꼴 (horibot_design.model의 FORMAT) */
export const MODEL_FORMAT = 1;

/** 모양 파일 하나: 링크 하나, 도구의 몸통, 손가락 하나 */
export interface ModelShape {
  /** link0 ~ link6, gripper, finger1 … */
  name: string;
  /** 붙은 링크 (0은 베이스, k는 관절 k가 돌리는 링크) */
  link: number;
  /** 도구의 부품이면 그 도구 ("gripper") */
  tool?: string;
  /** 열림 폭 1 mm마다 옮겨 가는 양 [mm] (링크 좌표): 손가락만 있다 */
  slide_mm_per_mm?: [number, number, number];
  /** GLB 파일 이름 (내용의 해시) */
  file: string;
  triangles: number;
  /** 그리는 덩어리 수 (재료마다 하나) */
  meshes: number;
  bytes: number;
}

/** 모양 목록 */
export interface ModelManifest {
  format: number;
  units: "mm";
  /** 설계 지문 */
  source: string;
  triangles: number;
  meshes: number;
  bytes: number;
  /** 손목 카메라 렌즈 면의 가운데 (링크 좌표): z가 광축, x가 카메라 윗면 쪽 */
  camera: {
    name: string;
    link: number;
    xyz_mm: [number, number, number];
    quat_xyzw: [number, number, number, number];
  };
  shapes: ModelShape[];
}

/** 모양 목록으로 읽을 수 있는지 (꼴, 칸) */
export function isModelManifest(value: unknown): value is ModelManifest {
  if (typeof value !== "object" || value === null) return false;
  const manifest = value as Partial<ModelManifest>;
  return (
    manifest.format === MODEL_FORMAT &&
    Array.isArray(manifest.shapes) &&
    manifest.shapes.every(
      (shape) =>
        typeof shape.name === "string" &&
        typeof shape.file === "string" &&
        Number.isInteger(shape.link) &&
        shape.link >= 0 &&
        shape.link <= 6,
    ) &&
    typeof manifest.camera === "object"
  );
}

/** 4×4 행렬, 열 우선 (three의 Matrix4.fromArray와 같은 차례) */
export type Matrix16 = [
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
  number,
];

/** 자세(자리 [mm]와 단위 사원수 x, y, z, w) → 4×4 행렬 (열 우선, 옮김은 mm) */
export function poseMatrix(pose: Pick<Pose, "xyz_mm" | "quat_xyzw">): Matrix16 {
  const [x, y, z, w] = pose.quat_xyzw;
  const [tx, ty, tz] = pose.xyz_mm;
  // 단위 사원수가 아니어도 돌림만 남게 나눈다
  const n = x * x + y * y + z * z + w * w;
  const s = n > 0 ? 2 / n : 0;
  const xx = x * x * s;
  const yy = y * y * s;
  const zz = z * z * s;
  const xy = x * y * s;
  const xz = x * z * s;
  const yz = y * z * s;
  const wx = w * x * s;
  const wy = w * y * s;
  const wz = w * z * s;
  // prettier-ignore
  return [
    1 - yy - zz, xy + wz, xz - wy, 0,
    xy - wz, 1 - xx - zz, yz + wx, 0,
    xz + wy, yz - wx, 1 - xx - yy, 0,
    tx, ty, tz, 1,
  ];
}

/** 열 우선 4×4 행렬로 점을 옮긴다 */
export function transformPoint(
  m: Matrix16,
  p: readonly [number, number, number],
): [number, number, number] {
  return [
    m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12],
    m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
    m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14],
  ];
}

/** 열 우선 4×4 행렬로 방향을 돌린다 (옮김 없이) */
export function rotateVector(
  m: Matrix16,
  v: readonly [number, number, number],
): [number, number, number] {
  return [
    m[0] * v[0] + m[4] * v[1] + m[8] * v[2],
    m[1] * v[0] + m[5] * v[1] + m[9] * v[2],
    m[2] * v[0] + m[6] * v[1] + m[10] * v[2],
  ];
}
