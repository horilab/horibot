// 3D 조각 (0048의 5, 9): R3F로 그리고, 데이터만 받는다. 화면 틀(<Canvas>, 보는 방향 조작, 배치), 연결, 상태 저장,
// 명령은 갖지 않는다 (앱이 한다). 모양 파일만 받은 주소에서 읽는다.

export { Arm, type ArmProps } from "./Arm";
export { alongAxis, arcArrow, straightArrow } from "./arrows";
export type { Axes, FrameSource, SceneFrame, Vec3 } from "./frame";
export {
  JOINT_LIFT_MM,
  JOINT_RADIUS_MM,
  JogArrows,
  type JogArrowsProps,
  type Push,
  TURN_RADIUS_MM,
} from "./JogArrows";
export { Lights } from "./Lights";
export { type ArmModel, type ArmShape, fade, loadArmModel, parseShape, prepare } from "./load";
export { NearLine, OPERATOR_MM, OperatorMark, TcpAxes } from "./Marks";
export { planePatch, SafetyPlanes } from "./Planes";
