// 조그 화살표의 모양 (0048의 4, 5): 곧은 화살표(옮기기)와 굽은 화살표(돌리기). 모두 제 좌표의 +x 축을 따라
// 그린다: 곧은 화살표는 +x 쪽으로, 굽은 화살표는 +x 둘레로 오른손 법칙의 쪽으로 간다. 놓는 쪽이 +x를 그 축으로
// 돌려 놓는다. 쪽이 -면 거꾸로 그린다 (누른 −가 가는 쪽).

import {
  ConeGeometry,
  Curve,
  CylinderGeometry,
  Group,
  Mesh,
  type MeshBasicMaterial,
  Quaternion,
  TubeGeometry,
  Vector3,
} from "three";

/** 굵기 [mm]: 대, 촉의 반지름과 길이 */
export const SHAFT_MM = 1.6;
export const HEAD_RADIUS_MM = 5;
export const HEAD_LENGTH_MM = 13;
/** 곧은 화살표의 길이 [mm] */
export const STRAIGHT_MM = 70;
/** 굽은 화살표가 도는 각 [rad]: 3/4 바퀴 */
export const ARC_SPAN = 1.5 * Math.PI;

const X = new Vector3(1, 0, 0);
const Y = new Vector3(0, 1, 0);

/** +x 둘레의 원호: 각 a의 점은 (0, r cos a, r sin a)이다 (a가 커지는 쪽이 +x 둘레의 오른손 쪽) */
class Arc extends Curve<Vector3> {
  constructor(
    private readonly radius: number,
    private readonly from: number,
    private readonly to: number,
  ) {
    super();
  }

  override getPoint(t: number, target = new Vector3()): Vector3 {
    const a = this.from + (this.to - this.from) * t;
    return target.set(0, this.radius * Math.cos(a), this.radius * Math.sin(a));
  }
}

/** 촉: 끝 `tip`에서 `direction` 쪽을 본다 */
function head(tip: Vector3, direction: Vector3, material: MeshBasicMaterial): Mesh {
  const geometry = new ConeGeometry(HEAD_RADIUS_MM, HEAD_LENGTH_MM, 16);
  const cone = new Mesh(geometry, material);
  // ConeGeometry는 +y를 보고 가운데가 원점이다: 끝이 tip에 오게 옮긴다
  cone.quaternion.copy(new Quaternion().setFromUnitVectors(Y, direction.clone().normalize()));
  cone.position.copy(tip).addScaledVector(direction.clone().normalize(), -HEAD_LENGTH_MM / 2);
  return cone;
}

/** 곧은 화살표: 원점에서 +x(쪽이 -면 -x)로 `length` [mm] */
export function straightArrow(
  sign: 1 | -1,
  material: MeshBasicMaterial,
  length = STRAIGHT_MM,
): Group {
  const group = new Group();
  const shaftLength = length - HEAD_LENGTH_MM;
  const shaft = new Mesh(new CylinderGeometry(SHAFT_MM, SHAFT_MM, shaftLength, 10), material);
  const direction = X.clone().multiplyScalar(sign);
  shaft.quaternion.setFromUnitVectors(Y, direction);
  shaft.position.copy(direction).multiplyScalar(shaftLength / 2);
  group.add(shaft, head(direction.clone().multiplyScalar(length), direction, material));
  return group;
}

/** 굽은 화살표: +x 둘레 반지름 `radius` [mm]의 3/4 바퀴. 쪽이 +면 오른손 쪽으로 간다 (촉이 그 끝) */
export function arcArrow(radius: number, sign: 1 | -1, material: MeshBasicMaterial): Group {
  const group = new Group();
  const half = ARC_SPAN / 2;
  // 촉이 차지하는 각만큼 대를 줄인다
  const headAngle = HEAD_LENGTH_MM / radius;
  const [from, to] = sign > 0 ? [-half, half - headAngle] : [half, -half + headAngle];
  const tube = new TubeGeometry(new Arc(radius, from, to), 48, SHAFT_MM, 8, false);
  group.add(new Mesh(tube, material));
  const end = sign > 0 ? half : -half;
  const tip = new Vector3(0, radius * Math.cos(end), radius * Math.sin(end));
  // 원호를 따라 가는 쪽 (a가 커지는 쪽의 접선에 쪽을 곱한다)
  const tangent = new Vector3(0, -Math.sin(end), Math.cos(end)).multiplyScalar(sign);
  group.add(head(tip, tangent, material));
  return group;
}

/** +x를 `axis`로 돌리는 사원수 */
export function alongAxis(axis: readonly [number, number, number]): Quaternion {
  const to = new Vector3(axis[0], axis[1], axis[2]);
  if (to.lengthSq() === 0) return new Quaternion();
  return new Quaternion().setFromUnitVectors(X, to.normalize());
}
