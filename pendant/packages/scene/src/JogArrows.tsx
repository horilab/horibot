// 조그 방향 화살표 (0048의 4, 5): 조그 칸의 여섯 줄마다 같은 색의 화살표. 밖에서 카메라로 볼 때는 사람이 선 쪽이
// 없어서, "왼쪽, 멀리" 같은 글보다 이 화살표를 믿게 한다. 화살표는 그 줄의 +가 가는 쪽이고, 누르는 줄은 진하게,
// 누른 쪽대로 그린다.
//
// - 관절 조그: 관절마다 그 링크의 원점을 지나는 관절 축 둘레의 굽은 화살표 (축은 인사의 joint_axes).
// - 직교 조그: 끝점에서 오른쪽·멀리·위로 곧은 화살표 셋과, 그 축 둘레로 끝점을 둔 채 돌리는 굽은 화살표 셋. 쪽은
//   베이스 기준이면 인사의 jog_base_axes, 도구 기준이면 상태의 tool_axes다 (화면이 쪽을 계산하지 않는다).

import type { Geometry, JogFrame, JogKind } from "@horibot/contract";
import { poseMatrix } from "@horibot/contract";
import { useFrame, useThree } from "@react-three/fiber";
import { useEffect, useMemo } from "react";
import { Group, Matrix4, Mesh, MeshBasicMaterial, Vector3 } from "three";

import { alongAxis, arcArrow, straightArrow } from "./arrows";
import type { FrameSource } from "./frame";

/** 관절마다 굽은 화살표의 반지름 [mm] (J1 ~ J6): 그 관절 몸통을 두르는 크기 */
export const JOINT_RADIUS_MM = [95, 80, 70, 58, 52, 46] as const;
/** 관절마다 굽은 화살표를 축을 따라 옮기는 거리 [mm]: J1의 원점은 설치면이라 몸통 위로 올린다 */
export const JOINT_LIFT_MM = [70, 0, 0, 0, 0, 0] as const;
/** 직교 조그의 굽은 화살표 반지름 [mm] */
export const TURN_RADIUS_MM = 42;
/** 그리는 차례: 팔 위에 늘 보인다 */
const ON_TOP = 10;

export interface Push {
  /** 줄 (0 ~ 5) */
  row: number;
  sign: 1 | -1;
}

export interface JogArrowsProps {
  kind: JogKind;
  frame: JogFrame;
  geometry: Pick<Geometry, "joint_axes" | "jog_base_axes">;
  source: FrameSource;
  /** 줄마다 색 (조그 칸의 색 점과 같다) */
  colors: readonly string[];
  /** 누르는 줄: 그 줄만 진하게, 누른 쪽대로 */
  pushed?: Push;
}

/** 줄 하나의 화살표: 감싸는 틀(자리는 장마다 준다)과 그 안의 화살표 */
function build(
  kind: JogKind,
  row: number,
  color: string,
  pushed: Push | undefined,
): { holder: Group; materials: MeshBasicMaterial[] } {
  const strong = pushed?.row === row;
  const material = new MeshBasicMaterial({
    color,
    transparent: true,
    opacity: pushed ? (strong ? 1 : 0.2) : 0.6,
    depthTest: false,
    depthWrite: false,
  });
  const sign = strong ? (pushed?.sign ?? 1) : 1;
  let arrow: Group;
  if (kind === "joint") arrow = arcArrow(JOINT_RADIUS_MM[row] ?? 50, sign, material);
  else if (row < 3) arrow = straightArrow(sign, material);
  else arrow = arcArrow(TURN_RADIUS_MM, sign, material);
  arrow.traverse((child) => {
    if (child instanceof Mesh) child.renderOrder = ON_TOP;
  });
  const holder = new Group();
  holder.matrixAutoUpdate = false;
  holder.name = `jog-arrow-${row}`;
  holder.add(arrow);
  return { holder, materials: [material] };
}

export function JogArrows({ kind, frame, geometry, source, colors, pushed }: JogArrowsProps) {
  const invalidate = useThree((three) => three.invalidate);
  const rows = useMemo(
    () => [0, 1, 2, 3, 4, 5].map((row) => build(kind, row, colors[row] ?? "#888888", pushed)),
    [kind, colors, pushed],
  );
  const scratch = useMemo(
    () => ({ link: new Matrix4(), turn: new Matrix4(), at: new Vector3() }),
    [],
  );

  useEffect(() => {
    invalidate();
    return () => {
      for (const { holder, materials } of rows) {
        holder.traverse((child) => {
          if (child instanceof Mesh) child.geometry.dispose();
        });
        for (const material of materials) material.dispose();
      }
    };
  }, [rows, invalidate]);

  useFrame(() => {
    const now = source();
    rows.forEach(({ holder }, row) => {
      const matrix = holder.matrix;
      if (kind === "joint") {
        const pose = now?.links?.[row];
        const axis = geometry.joint_axes[row];
        holder.visible = pose !== undefined && axis !== undefined;
        if (!pose || !axis) return;
        const lift = JOINT_LIFT_MM[row] ?? 0;
        matrix.fromArray(poseMatrix(pose));
        matrix.multiply(
          scratch.link.makeTranslation(axis[0] * lift, axis[1] * lift, axis[2] * lift),
        );
        matrix.multiply(scratch.turn.makeRotationFromQuaternion(alongAxis(axis)));
      } else {
        const axes = frame === "base" ? geometry.jog_base_axes : now?.toolAxes;
        const axis = axes?.[row % 3];
        const tcp = now?.tcp;
        holder.visible = axis !== undefined && tcp !== undefined;
        if (!axis || !tcp) return;
        matrix.makeRotationFromQuaternion(alongAxis(axis));
        matrix.setPosition(scratch.at.set(tcp.xyz_mm[0], tcp.xyz_mm[1], tcp.xyz_mm[2]));
      }
      holder.matrixWorldNeedsUpdate = true;
    });
  });

  return (
    <group name="jog-arrows">
      {rows.map(({ holder }) => (
        <primitive key={holder.name} object={holder} dispose={null} />
      ))}
    </group>
  );
}
