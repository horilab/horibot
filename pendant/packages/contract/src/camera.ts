// 카메라 미리보기의 데이터 약속 (0048의 5, 원본은 crates/api의 camera): 카메라 파이가 보내는 장(바이너리 메시지:
// [머리 길이 4바이트 (빅 엔디언)][머리 JSON][JPEG])과 상태를 풀고, 그렸다는 알림을 만들고, 화면이 붙을 주소를 정한다.

import type {
  CameraFrameMsg,
  CameraInfo,
  CameraStatusMsg,
  FromCameraEnvelope,
  ToCameraEnvelope,
} from "./api";

/** 장의 머리 (봉투와 같이) */
export type CameraFrameHead = FromCameraEnvelope & CameraFrameMsg;
/** 카메라 상태 (봉투와 같이) */
export type CameraStatusMessage = FromCameraEnvelope & CameraStatusMsg;

/** 카메라 파이의 미리보기 길 */
export const PREVIEW_PATH = "/preview";

/** 받은 장 하나: 머리와 JPEG */
export interface CameraFrameData {
  head: CameraFrameHead;
  jpeg: Uint8Array;
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null;
}

/** 장 메시지(바이너리)를 푼다. 꼴이 틀리면 undefined */
export function decodeCameraFrame(data: ArrayBuffer): CameraFrameData | undefined {
  if (data.byteLength < 4) return undefined;
  const size = new DataView(data).getUint32(0, false);
  if (4 + size > data.byteLength) return undefined;
  let head: unknown;
  try {
    head = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 4, size)));
  } catch {
    return undefined;
  }
  if (!isRecord(head) || head.type !== "camera_frame" || !isRecord(head.body)) return undefined;
  const body = head.body;
  if (
    typeof head.seq !== "number" ||
    typeof body.captured_ms !== "number" ||
    typeof body.width !== "number" ||
    typeof body.height !== "number"
  ) {
    return undefined;
  }
  return { head: head as unknown as CameraFrameHead, jpeg: new Uint8Array(data, 4 + size) };
}

/** 상태 메시지(텍스트)를 푼다. 꼴이 틀리면 undefined */
export function decodeCameraStatus(text: string): CameraStatusMessage | undefined {
  let message: unknown;
  try {
    message = JSON.parse(text);
  } catch {
    return undefined;
  }
  if (!isRecord(message) || message.type !== "camera_status" || !isRecord(message.body)) {
    return undefined;
  }
  const body = message.body;
  if (typeof body.camera !== "string" || typeof body.streaming !== "boolean") return undefined;
  return message as unknown as CameraStatusMessage;
}

/** 그렸다는 알림 (텍스트 메시지) */
export function cameraDrawn(seq: number, frame: number): string {
  const message: ToCameraEnvelope = { type: "camera_drawn", seq, t: Date.now(), body: { frame } };
  return JSON.stringify(message);
}

/**
 * 화면이 붙을 미리보기 주소. 설치 설정이 주소를 주면 그것이고, 아니면 이 화면 주소의 앞 이름만 카메라 파이
 * 이름으로 바꾼다 (https://hori1.home.… → wss://hori2.home.…/preview): 카메라 파이도 집 안 이름의 인증서를 쓴다.
 * 화면이 https가 아니거나 주소가 집 안 이름 꼴(이름 셋 이상)이 아니면 undefined.
 */
export function cameraUrl(
  camera: CameraInfo,
  location: { protocol: string; hostname: string },
): string | undefined {
  if (camera.url) return camera.url;
  if (location.protocol !== "https:") return undefined;
  const labels = location.hostname.split(".");
  if (labels.length < 3 || labels.some((label) => label === "")) return undefined;
  return `wss://${[camera.host, ...labels.slice(1)].join(".")}${PREVIEW_PATH}`;
}
