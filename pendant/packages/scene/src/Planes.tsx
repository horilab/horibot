// 안전 평면 (0048의 5, 보기만): 설치 설정의 평면(인사의 geometry.planes)을 엷은 판과 테두리로 그린다. 평면은 끝이
// 없어서 팔 둘레만 그린다: 바닥 쪽 평면(책상)은 팔 앞을 가운데로 한 네모, 선 평면(벽)은 책상 높이에서 위로.

import type { SafetyPlane } from "@horibot/contract";
import { useEffect, useMemo } from "react";
import {
  DoubleSide,
  EdgesGeometry,
  LineBasicMaterial,
  LineSegments,
  Matrix4,
  Mesh,
  MeshBasicMaterial,
  PlaneGeometry,
  Vector3,
} from "three";

/** 그릴 네모의 크기 [mm] */
export const PLANE_SIZE_MM = 600;
/** 선 평면의 높이 [mm] */
export const WALL_HEIGHT_MM = 400;
/** 판을 팔 쪽으로 띄우는 거리 [mm]: 책상 모양의 윗면과 겹쳐 깜빡이지 않게 */
const LIFT_MM = 0.5;
/** 네모의 가운데를 잡는 점 [mm]: 팔이 일하는 곳 (베이스 앞) */
const AROUND: [number, number, number] = [150, 0, 0];

/** 평면을 그릴 네모의 자리: 판(PlaneGeometry, xy 면, +z가 법선)을 놓는 행렬과 크기 */
export function planePatch(plane: SafetyPlane): { matrix: Matrix4; width: number; height: number } {
  const n = new Vector3(...plane.normal).normalize();
  const flat = Math.abs(n.z) > 0.9;
  // 판의 가로(u)와 세로(v): 바닥 쪽이면 베이스 x를 가로로, 선 평면이면 가로를 수평으로 두고 세로가 위를 본다
  const u = flat
    ? new Vector3(1, 0, 0).addScaledVector(n, -n.x).normalize()
    : new Vector3(0, 0, 1).cross(n).normalize();
  const v = new Vector3().crossVectors(n, u);
  if (!flat && v.z < 0) {
    u.negate();
    v.negate();
  }
  const around = new Vector3(...AROUND);
  // 평면 위에서 around에 가장 가까운 점
  const onPlane = around.clone().addScaledVector(n, plane.offset_mm - n.dot(around));
  const height = flat ? PLANE_SIZE_MM : WALL_HEIGHT_MM;
  const center = onPlane.addScaledVector(n, LIFT_MM);
  // 선 평면은 아래 끝이 책상 높이(z 0) 둘레에 오게 세로로 옮긴다
  if (!flat) center.addScaledVector(v, height / 2 - center.z);
  const matrix = new Matrix4().makeBasis(u, v, n).setPosition(center);
  return { matrix, width: PLANE_SIZE_MM, height };
}

export function SafetyPlanes({
  planes,
  color = "#4f8fe8",
}: {
  planes: readonly SafetyPlane[];
  color?: string;
}) {
  const objects = useMemo(
    () =>
      planes.map((plane) => {
        const { matrix, width, height } = planePatch(plane);
        const geometry = new PlaneGeometry(width, height);
        const fill = new Mesh(
          geometry,
          new MeshBasicMaterial({
            color,
            transparent: true,
            opacity: 0.06,
            side: DoubleSide,
            depthWrite: false,
          }),
        );
        const edge = new LineSegments(
          new EdgesGeometry(geometry),
          new LineBasicMaterial({ color, transparent: true, opacity: 0.4 }),
        );
        for (const object of [fill, edge]) {
          object.matrixAutoUpdate = false;
          object.matrix.copy(matrix);
        }
        fill.name = `plane-${plane.name}`;
        return [fill, edge] as const;
      }),
    [planes, color],
  );
  useEffect(
    () => () => {
      for (const [fill, edge] of objects) {
        fill.geometry.dispose();
        edge.geometry.dispose();
        (fill.material as MeshBasicMaterial).dispose();
        (edge.material as LineBasicMaterial).dispose();
      }
    },
    [objects],
  );
  return (
    <group name="planes">
      {objects.flatMap(([fill, edge]) => [
        <primitive key={fill.uuid} object={fill} dispose={null} />,
        <primitive key={edge.uuid} object={edge} dispose={null} />,
      ])}
    </group>
  );
}
