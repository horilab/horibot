// 데이터 약속 (0048의 9): 컨트롤러 API의 타입(정의 파일에서 뽑은 api.ts)과 그 타입에서 꺼낸 이름들, 3D 모양
// 목록의 타입과 자세를 4×4로 바꾸는 계산(model.ts), 카메라 미리보기의 장 풀기와 주소(camera.ts). 아무 꾸러미도
// 부르지 않는다.

import type { FromControllerEnvelope, JogStatus, State, ToControllerEnvelope1 } from "./api";

export * from "./api";
export * from "./camera";
export * from "./model";

/** 안전 상태 */
export type Safety = State["safety"];
/** 움직임 */
export type Motion = State["motion"];
/** 이동의 빠르기 단 */
export type JogSpeed = JogStatus["speed"];
/** 정밀의 걸음 단 */
export type StepSize = JogStatus["step"];
/** 손님이 보내는 메시지 하나 (봉투 안의 종류와 내용) */
export type Command = ToControllerEnvelope1;
/** 손님이 보내는 메시지 종류 */
export type CommandType = Command["type"];
/** 컨트롤러가 보내는 메시지 종류 */
export type IncomingType = FromControllerEnvelope["type"];
