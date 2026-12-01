// 3D가 장마다 읽는 값 (0048의 9): 상태에서 꺼낸 링크 자리, 끝점, 그리퍼 폭, 직교 조그의 도구 기준 쪽, 가까운 짝의
// 두 점. 초당 20번 바뀌는 값이라 React로 다시 그리지 않고, 조각이 "지금 값을 주는 함수"를 장마다 부른다.

import type { Pose } from "@horibot/contract";

export type Vec3 = [number, number, number];
/** 직교 조그의 쪽: 오른쪽, 멀리, 위 (베이스 좌표계의 단위 벡터) */
export type Axes = [Vec3, Vec3, Vec3];

export interface SceneFrame {
  /** J1 ~ J6 링크 좌표계의 자세 (상태의 links). 관절을 다 읽지 못했으면 없다 */
  links?: readonly Pose[];
  /** 끝점 자세 */
  tcp?: Pose;
  /** 그리퍼 열림 폭 [mm] */
  gripperWidth?: number;
  /** 직교 조그의 도구 기준 쪽 (상태의 jog.tool_axes) */
  toolAxes?: Axes;
  /** 가까운 짝의 두 점 [mm]: 팔의 부품 쪽, 짝 쪽 (상태의 jog.near.points_mm) */
  near?: [Vec3, Vec3];
}

/** 지금 값을 주는 함수 */
export type FrameSource = () => SceneFrame | undefined;
