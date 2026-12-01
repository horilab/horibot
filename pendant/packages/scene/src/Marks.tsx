// 3D의 표시 셋 (0048의 5): 가까운 짝을 잇는 선(가까울 때만), 끝점 좌표축, 사람이 서는 자리.

import { poseMatrix } from "@horibot/contract";
import { useFrame } from "@react-three/fiber";
import { useEffect, useMemo } from "react";
import {
  AxesHelper,
  BufferAttribute,
  BufferGeometry,
  CircleGeometry,
  DoubleSide,
  Group,
  Line,
  LineBasicMaterial,
  Mesh,
  MeshBasicMaterial,
  Shape,
  ShapeGeometry,
  SphereGeometry,
  Vector3,
} from "three";

import type { FrameSource } from "./frame";

const ON_TOP = 11;

/** 가까운 짝의 두 점을 잇는 선과 점 둘. 상태에 두 점이 있을 때만 보인다 */
export function NearLine({ source, color = "#f08c1a" }: { source: FrameSource; color?: string }) {
  const parts = useMemo(() => {
    const material = new LineBasicMaterial({ color, depthTest: false, transparent: true });
    const geometry = new BufferGeometry();
    geometry.setAttribute("position", new BufferAttribute(new Float32Array(6), 3));
    const line = new Line(geometry, material);
    const dot = new SphereGeometry(3, 12, 8);
    const dotMaterial = new MeshBasicMaterial({ color, depthTest: false, transparent: true });
    const ends = [new Mesh(dot, dotMaterial), new Mesh(dot, dotMaterial)];
    const group = new Group();
    group.name = "near";
    group.visible = false;
    for (const object of [line, ...ends]) {
      object.renderOrder = ON_TOP;
      object.frustumCulled = false;
    }
    group.add(line, ...ends);
    return { group, geometry, material, dot, dotMaterial, ends };
  }, [color]);
  useEffect(
    () => () => {
      parts.geometry.dispose();
      parts.material.dispose();
      parts.dot.dispose();
      parts.dotMaterial.dispose();
    },
    [parts],
  );
  useFrame(() => {
    const near = source()?.near;
    parts.group.visible = near !== undefined;
    if (!near) return;
    const position = parts.geometry.getAttribute("position") as BufferAttribute;
    near.forEach((point, k) => {
      position.setXYZ(k, point[0], point[1], point[2]);
      parts.ends[k]?.position.set(point[0], point[1], point[2]);
    });
    position.needsUpdate = true;
  });
  return <primitive object={parts.group} dispose={null} />;
}

/** 끝점 좌표축 (x 빨강, y 초록, z 파랑): 도구가 어느 쪽을 보는지 */
export function TcpAxes({ source, size = 30 }: { source: FrameSource; size?: number }) {
  const axes = useMemo(() => {
    const helper = new AxesHelper(size);
    helper.matrixAutoUpdate = false;
    helper.name = "tcp-axes";
    helper.renderOrder = ON_TOP;
    (helper.material as LineBasicMaterial).depthTest = false;
    return helper;
  }, [size]);
  useEffect(() => () => axes.dispose(), [axes]);
  useFrame(() => {
    const tcp = source()?.tcp;
    axes.visible = tcp !== undefined;
    if (!tcp) return;
    axes.matrix.fromArray(poseMatrix(tcp));
    axes.matrixWorldNeedsUpdate = true;
  });
  return <primitive object={axes} dispose={null} />;
}

/** 사람이 서는 자리 [mm]: 베이스에서 "멀리"의 반대쪽으로 이만큼 (책상 앞 가장자리 너머) */
export const OPERATOR_MM = 450;

/** 사람이 서는 자리: 책상 높이의 동그라미와 팔 쪽을 보는 촉. `forward`는 직교 조그의 "멀리"(사람이 보는 쪽)다 */
export function OperatorMark({
  forward,
  color = "#8a96a6",
}: {
  forward: readonly [number, number, number];
  color?: string;
}) {
  const mark = useMemo(() => {
    const material = new MeshBasicMaterial({
      color,
      side: DoubleSide,
      transparent: true,
      opacity: 0.8,
    });
    const disc = new Mesh(new CircleGeometry(34, 32), material);
    // 촉: 동그라미 앞에서 팔 쪽(+x가 보는 쪽)을 가리키는 세모
    const shape = new Shape();
    shape.moveTo(44, -22);
    shape.lineTo(78, 0);
    shape.lineTo(44, 22);
    shape.closePath();
    const tip = new Mesh(new ShapeGeometry(shape), material);
    const group = new Group();
    group.name = "operator";
    group.add(disc, tip);
    const look = new Vector3(forward[0], forward[1], 0).normalize();
    group.rotation.z = Math.atan2(look.y, look.x);
    group.position.copy(look.clone().multiplyScalar(-OPERATOR_MM)).setZ(1);
    return { group, material, geometries: [disc.geometry, tip.geometry] };
  }, [forward, color]);
  useEffect(
    () => () => {
      mark.material.dispose();
      for (const geometry of mark.geometries) geometry.dispose();
    },
    [mark],
  );
  return <primitive object={mark.group} dispose={null} />;
}
