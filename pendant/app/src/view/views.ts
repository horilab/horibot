// 3D의 보는 방향 넷 (0048의 5): 사람 자리, 옆, 위, 손목 카메라 쪽. 사람 자리와 옆과 위는 직교 조그의 베이스 기준
// 쪽(인사의 jog_base_axes: 오른쪽, 멀리, 위)에서 잡는다: 사람이 서는 쪽이 바뀌면 같이 바뀐다. 손목 카메라 쪽은
// 모양 목록의 카메라 자리(링크 좌표)를 그 링크의 자리에 얹어 팔을 따라간다.

import { poseMatrix, type Pose } from "@horibot/contract";
import type { Axes, Vec3 } from "@horibot/scene";

export type ViewName = "person" | "side" | "top" | "camera";

export const VIEW_LABEL: Record<ViewName, string> = {
  person: "사람",
  side: "옆",
  top: "위",
  camera: "카메라",
};

export const VIEWS: readonly ViewName[] = ["person", "side", "top", "camera"];

/** 보는 곳 [mm]: 베이스에서 사람 쪽으로 조금, 팔의 가운데 높이 */
const LOOK_AT_FORWARD_MM = -40;
const LOOK_AT_UP_MM = 190;

function add(...terms: [Vec3, number][]): Vec3 {
  const out: Vec3 = [0, 0, 0];
  for (const [v, s] of terms) {
    out[0] += v[0] * s;
    out[1] += v[1] * s;
    out[2] += v[2] * s;
  }
  return out;
}

/** 사람 자리, 옆, 위의 카메라 자리와 보는 곳 [mm] */
export function presetView(
  name: Exclude<ViewName, "camera">,
  axes: Axes,
): { position: Vec3; target: Vec3 } {
  const [right, forward, up] = axes;
  const target = add([forward, LOOK_AT_FORWARD_MM], [up, LOOK_AT_UP_MM]);
  switch (name) {
    case "person":
      // 사람의 눈: 멀리의 반대쪽에 서서 조금 내려다본다. 오른쪽으로 비켜 비스듬히 본다: 정면에서는 J2 ~ J4처럼
      // 사람을 보는 면에서 도는 관절의 화살표가 옆으로 누워 선이 된다
      return { position: add([target, 1], [forward, -620], [right, 340], [up, 320]), target };
    case "side":
      // 사람의 오른쪽에서 (조금 앞쪽에서)
      return { position: add([target, 1], [right, 720], [forward, -120], [up, 160]), target };
    case "top":
      // 위에서: 사람이 화면 아래에 오게 사람 쪽으로 조금 기울인다 (바로 위는 화면의 위아래가 정해지지 않는다)
      return { position: add([target, 1], [up, 820], [forward, -30]), target };
  }
}

/** 손목 카메라 쪽: 카메라 렌즈 자리(베이스 좌표 [mm])와 광축, 카메라 윗면 쪽. 링크 자리를 모르면 없다 */
export function cameraView(
  links: readonly Pose[] | undefined,
  camera: { link: number; xyz_mm: Vec3; quat_xyzw: [number, number, number, number] },
): { position: Vec3; look: Vec3; up: Vec3 } | undefined {
  const link = camera.link === 0 ? undefined : links?.[camera.link - 1];
  if (camera.link !== 0 && !link) return undefined;
  const base = link ? poseMatrix(link) : poseMatrix({ xyz_mm: [0, 0, 0], quat_xyzw: [0, 0, 0, 1] });
  const local = poseMatrix(camera);
  // base × local (열 우선)
  const m = new Array<number>(16).fill(0);
  for (let c = 0; c < 4; c += 1) {
    for (let r = 0; r < 4; r += 1) {
      let sum = 0;
      for (let k = 0; k < 4; k += 1) sum += (base[k * 4 + r] ?? 0) * (local[c * 4 + k] ?? 0);
      m[c * 4 + r] = sum;
    }
  }
  const column = (c: number): Vec3 => [m[c * 4] ?? 0, m[c * 4 + 1] ?? 0, m[c * 4 + 2] ?? 0];
  return { position: column(3), look: column(2), up: column(0) };
}
