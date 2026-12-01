// 3D 조각 (0048의 5): WebGL 없이 (@react-three/test-renderer) 놓인 자리를 본다. 팔은 상태의 링크 자리에, 손가락은
// 열림 폭만큼, 관절을 못 읽거나 상태가 끊기면 흐리게, 조그 화살표는 줄마다 그 축에, 안전 평면과 사람 자리.

import { poseMatrix, type ModelManifest, type Pose } from "@horibot/contract";
import ReactThreeTestRenderer from "@react-three/test-renderer";
import {
  BoxGeometry,
  Group,
  type Line,
  Matrix4,
  Mesh,
  type MeshBasicMaterial,
  MeshStandardMaterial,
  type Object3D,
  Quaternion,
  Vector3,
} from "three";
import { describe, expect, test } from "vitest";

import {
  Arm,
  type ArmModel,
  JOINT_LIFT_MM,
  JogArrows,
  NearLine,
  OPERATOR_MM,
  OperatorMark,
  planePatch,
  prepare,
  type SceneFrame,
} from "../src";

/** 링크 k: x로 k × 100 mm, z 둘레로 k × 30° */
const LINKS: Pose[] = [1, 2, 3, 4, 5, 6].map((k) => {
  const half = (k * Math.PI) / 12;
  return { xyz_mm: [k * 100, 0, 50], quat_xyzw: [0, 0, Math.sin(half), Math.cos(half)] };
});
const TCP: Pose = { xyz_mm: [250, 0, 100], quat_xyzw: [1, 0, 0, 0] };
const GEOMETRY = {
  joint_axes: [
    [0, 0, 1],
    [0, 1, 0],
    [0, 1, 0],
    [0, 1, 0],
    [0, 0, 1],
    [0, 1, 0],
  ] as [number, number, number][] as never,
  jog_base_axes: [
    [0, 1, 0],
    [-1, 0, 0],
    [0, 0, 1],
  ] as never,
};
const COLORS = ["#e5484d", "#30a46c", "#3e63dd", "#f76b15", "#8e4ec6", "#0d9b8a"];

function model(): ArmModel {
  const shape = (name: string, link: number, extra: object = {}) => {
    const group = new Group();
    group.add(
      new Mesh(new BoxGeometry(10, 10, 10), new MeshStandardMaterial({ color: "#ffffff" })),
    );
    return {
      name,
      link,
      file: `${name}.glb`,
      triangles: 12,
      meshes: 1,
      bytes: 1,
      object: prepare(group),
      ...extra,
    };
  };
  return {
    manifest: {} as ModelManifest,
    shapes: [
      ...[0, 1, 2, 3, 4, 5, 6].map((k) => shape(`link${k}`, k)),
      shape("gripper", 6, { tool: "gripper" }),
      shape("finger1", 6, { tool: "gripper", slide_mm_per_mm: [0, 0.5, 0] }),
    ],
  };
}

function named(root: Object3D, name: string): Object3D {
  const found = root.getObjectByName(name);
  if (!found) throw new Error(`없다: ${name}`);
  return found;
}

function colorOf(object: Object3D): string {
  let color = "";
  object.traverse((child) => {
    if (child instanceof Mesh)
      color = (child.material as MeshStandardMaterial).color.getHexString();
  });
  return color;
}

/** 행렬의 옮김과, +x를 돌린 쪽 */
function placeOf(matrix: Matrix4): { at: Vector3; x: Vector3 } {
  const at = new Vector3().setFromMatrixPosition(matrix);
  const x = new Vector3(1, 0, 0).applyQuaternion(new Quaternion().setFromRotationMatrix(matrix));
  return { at, x };
}

describe("팔", () => {
  test("링크 자리에 놓고, 손가락은 열림 폭만큼 옮긴다. 도구가 없으면 도구 모양을 그리지 않는다", async () => {
    const arm = model();
    // 처음에는 상태가 없다
    let now: SceneFrame | undefined = undefined;
    const r = await ReactThreeTestRenderer.create(<Arm model={arm} frame={() => now} />);
    await r.advanceFrames(1, 0.016);
    const root = r.scene.instance as Object3D;
    expect(named(root, "arm").visible, "한 번도 읽지 못했으면 그리지 않는다").toBe(false);

    now = { links: LINKS, gripperWidth: 40 };
    await r.advanceFrames(1, 0.016);
    expect(named(root, "arm").visible).toBe(true);
    expect(named(root, "link0").matrix.equals(new Matrix4())).toBe(true);
    for (let k = 1; k <= 6; k += 1) {
      const want = new Matrix4().fromArray(poseMatrix(LINKS[k - 1] as Pose));
      expect(named(root, `link${k}`).matrix.toArray()).toEqual(want.toArray());
    }
    // 손가락: 링크 6 자리에서 링크 좌표 (0, 0.5 × 40, 0) = (0, 20, 0)만큼
    const finger = new Vector3().setFromMatrixPosition(named(root, "finger1").matrix);
    const want = new Vector3(0, 20, 0).applyMatrix4(
      new Matrix4().fromArray(poseMatrix(LINKS[5] as Pose)),
    );
    expect(finger.distanceTo(want)).toBeLessThan(1e-9);

    await r.update(<Arm model={arm} frame={() => now} tool={false} />);
    expect(root.getObjectByName("gripper")).toBeUndefined();
    expect(root.getObjectByName("finger1")).toBeUndefined();
    await r.unmount();
  });

  test("관절을 못 읽으면 마지막 자세에 흐리게, 상태가 끊기면 흐리게, 돌아오면 제 색", async () => {
    const arm = model();
    let now: SceneFrame | undefined = { links: LINKS };
    const r = await ReactThreeTestRenderer.create(<Arm model={arm} frame={() => now} />);
    await r.advanceFrames(1, 0.016);
    const root = r.scene.instance as Object3D;
    const link3 = named(root, "link3");
    expect(colorOf(link3)).toBe("ffffff");
    const placed = link3.matrix.clone();

    now = {};
    await r.advanceFrames(1, 0.016);
    expect(colorOf(link3)).not.toBe("ffffff");
    expect(link3.matrix.equals(placed), "마지막 자세").toBe(true);
    expect(named(root, "arm").visible).toBe(true);

    now = { links: LINKS };
    await r.advanceFrames(1, 0.016);
    expect(colorOf(link3)).toBe("ffffff");

    await r.update(<Arm model={arm} frame={() => now} dim />);
    await r.advanceFrames(1, 0.016);
    expect(colorOf(link3)).not.toBe("ffffff");
    await r.unmount();
  });
});

describe("조그 화살표", () => {
  test("관절 조그: 관절마다 그 링크 원점(J1은 몸통 위로)에서 관절 축 둘레", async () => {
    const now: SceneFrame = { links: LINKS };
    const r = await ReactThreeTestRenderer.create(
      <JogArrows
        kind="joint"
        frame="base"
        geometry={GEOMETRY}
        source={() => now}
        colors={COLORS}
      />,
    );
    await r.advanceFrames(1, 0.016);
    const root = r.scene.instance as Object3D;
    for (let k = 0; k < 6; k += 1) {
      const holder = named(root, `jog-arrow-${k}`);
      expect(holder.visible).toBe(true);
      const link = new Matrix4().fromArray(poseMatrix(LINKS[k] as Pose));
      const axis = new Vector3(...(GEOMETRY.joint_axes as number[][])[k]!);
      const at = axis
        .clone()
        .multiplyScalar(JOINT_LIFT_MM[k] ?? 0)
        .applyMatrix4(link);
      const { at: drawn, x } = placeOf(holder.matrix);
      expect(drawn.distanceTo(at)).toBeLessThan(1e-9);
      // 화살표의 +x가 관절 축 (베이스 좌표로 돌린 것)
      const turned = axis.clone().applyQuaternion(new Quaternion().setFromRotationMatrix(link));
      expect(x.distanceTo(turned)).toBeLessThan(1e-9);
    }
    await r.unmount();
  });

  test("직교 조그: 끝점에서 쪽마다, 베이스 기준은 인사의 쪽, 도구 기준은 상태의 쪽, 없으면 숨긴다", async () => {
    let now: SceneFrame = {
      tcp: TCP,
      toolAxes: [
        [0, -1, 0],
        [1, 0, 0],
        [0, 0, 1],
      ],
    };
    const view = (frame: "base" | "tool") => (
      <JogArrows
        kind="cartesian"
        frame={frame}
        geometry={GEOMETRY}
        source={() => now}
        colors={COLORS}
      />
    );
    const r = await ReactThreeTestRenderer.create(view("base"));
    await r.advanceFrames(1, 0.016);
    const root = r.scene.instance as Object3D;
    const want = [
      [0, 1, 0],
      [-1, 0, 0],
      [0, 0, 1],
    ];
    for (let k = 0; k < 6; k += 1) {
      const { at, x } = placeOf(named(root, `jog-arrow-${k}`).matrix);
      expect(at.toArray()).toEqual([250, 0, 100]);
      expect(x.distanceTo(new Vector3(...(want[k % 3] as [number, number, number])))).toBeLessThan(
        1e-9,
      );
    }
    await r.update(view("tool"));
    await r.advanceFrames(1, 0.016);
    expect(
      placeOf(named(root, "jog-arrow-0").matrix).x.distanceTo(new Vector3(0, -1, 0)),
    ).toBeLessThan(1e-9);
    now = { tcp: TCP };
    await r.advanceFrames(1, 0.016);
    expect(named(root, "jog-arrow-0").visible, "도구 기준 쪽을 모른다").toBe(false);
    await r.unmount();
  });

  test("누르는 줄만 진하고, −를 누르면 거꾸로 그린다", async () => {
    const now: SceneFrame = { links: LINKS };
    const r = await ReactThreeTestRenderer.create(
      <JogArrows
        kind="joint"
        frame="base"
        geometry={GEOMETRY}
        source={() => now}
        colors={COLORS}
        pushed={{ row: 2, sign: -1 }}
      />,
    );
    await r.advanceFrames(1, 0.016);
    const root = r.scene.instance as Object3D;
    const opacity = (k: number) => {
      let value = 0;
      named(root, `jog-arrow-${k}`).traverse((child) => {
        if (child instanceof Mesh) value = (child.material as MeshBasicMaterial).opacity;
      });
      return value;
    };
    expect(opacity(2)).toBe(1);
    expect(opacity(0)).toBeLessThan(0.5);
    // 촉(원뿔)의 자리가 + 쪽의 끝과 거울이다: 굽은 화살표는 +x 둘레라 촉의 z가 반대
    const tipOf = (k: number) => {
      const tips: Vector3[] = [];
      named(root, `jog-arrow-${k}`).traverse((child) => {
        if (child instanceof Mesh && child.geometry.type === "ConeGeometry")
          tips.push(child.position.clone());
      });
      return tips[0] ?? new Vector3();
    };
    expect(tipOf(2).z).toBeLessThan(0);
    expect(tipOf(3).z).toBeGreaterThan(0);
    await r.unmount();
  });
});

describe("표시", () => {
  test("안전 평면: 책상은 팔 앞을 가운데로 한 네모, 벽은 책상 높이에서 위로", () => {
    const desk = planePatch({ name: "책상", normal: [0, 0, 1], offset_mm: 0 });
    const deskAt = new Vector3().setFromMatrixPosition(desk.matrix);
    expect(deskAt.z).toBeCloseTo(0.5, 9);
    expect(deskAt.x).toBeCloseTo(150, 9);
    const wall = planePatch({ name: "벽", normal: [1, 0, 0], offset_mm: -211 });
    const wallAt = new Vector3().setFromMatrixPosition(wall.matrix);
    expect(wallAt.x).toBeCloseTo(-210.5, 9);
    // 판의 세로(y)가 위를 보고, 아래 끝이 z 0이다
    const up = new Vector3(0, 1, 0).applyQuaternion(
      new Quaternion().setFromRotationMatrix(wall.matrix),
    );
    expect(up.z).toBeCloseTo(1, 9);
    expect(wallAt.z - wall.height / 2).toBeCloseTo(0, 9);
  });

  test("가까운 짝의 선은 두 점이 있을 때만, 두 점을 잇는다", async () => {
    let now: SceneFrame = {};
    const r = await ReactThreeTestRenderer.create(<NearLine source={() => now} />);
    await r.advanceFrames(1, 0.016);
    const root = r.scene.instance as Object3D;
    expect(named(root, "near").visible).toBe(false);
    now = {
      near: [
        [262.1, 18.2, 24.3],
        [262.1, 18.2, 0],
      ],
    };
    await r.advanceFrames(1, 0.016);
    const group = named(root, "near");
    expect(group.visible).toBe(true);
    const line = group.children[0] as Line;
    const position = line.geometry.getAttribute("position");
    expect([position.getZ(0), position.getZ(1)]).toEqual([expect.closeTo(24.3, 4), 0]);
    await r.unmount();
  });

  test("사람 자리: 베이스에서 멀리의 반대쪽, 팔 쪽을 본다", async () => {
    const r = await ReactThreeTestRenderer.create(<OperatorMark forward={[-1, 0, 0]} />);
    const mark = named(r.scene.instance as Object3D, "operator");
    expect(mark.position.toArray()).toEqual([OPERATOR_MM, expect.closeTo(0, 9), 1]);
    // 촉이 보는 쪽(제 +x)이 멀리(-x)다
    const look = new Vector3(1, 0, 0).applyEuler(mark.rotation);
    expect(look.x).toBeCloseTo(-1, 9);
    await r.unmount();
  });
});
