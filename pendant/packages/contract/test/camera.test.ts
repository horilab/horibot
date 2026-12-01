// 카메라 미리보기의 약속 (0048의 5): 장 풀기, 상태 풀기, 그렸다는 알림, 붙을 주소.

import { readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { expect, test } from "vitest";

import {
  cameraDrawn,
  cameraUrl,
  decodeCameraFrame,
  decodeCameraStatus,
  type CameraInfo,
} from "../src";

const examples = join(dirname(fileURLToPath(import.meta.url)), "../../../../schema/examples");
const example = (name: string) => readFileSync(join(examples, name), "utf-8");

/** 카메라 파이가 보내는 꼴: [머리 길이 4바이트 (빅 엔디언)][머리 JSON][JPEG] */
function frameMessage(head: string, jpeg: number[]): ArrayBuffer {
  const json = new TextEncoder().encode(head);
  const out = new Uint8Array(4 + json.length + jpeg.length);
  new DataView(out.buffer).setUint32(0, json.length, false);
  out.set(json, 4);
  out.set(jpeg, 4 + json.length);
  return out.buffer;
}

test("장 메시지를 머리와 JPEG로 푼다 (예 메시지의 머리)", () => {
  const frame = decodeCameraFrame(
    frameMessage(example("37_camera_frame.json"), [0xff, 0xd8, 1, 2]),
  );
  expect(frame?.head.seq).toBe(41);
  expect(frame?.head.body).toEqual({ captured_ms: 1796013704071.5, width: 640, height: 480 });
  expect([...(frame?.jpeg ?? [])]).toEqual([0xff, 0xd8, 1, 2]);
});

test("꼴이 틀린 장은 버린다", () => {
  expect(decodeCameraFrame(new ArrayBuffer(2))).toBeUndefined();
  // 머리 길이가 메시지보다 길다
  const short = frameMessage("{}", []);
  new DataView(short).setUint32(0, 99, false);
  expect(decodeCameraFrame(short)).toBeUndefined();
  expect(decodeCameraFrame(frameMessage("not json", []))).toBeUndefined();
  expect(decodeCameraFrame(frameMessage(example("36_camera_status.json"), []))).toBeUndefined();
});

test("상태 메시지를 풀고, 다른 메시지는 버린다", () => {
  expect(decodeCameraStatus(example("36_camera_status.json"))?.body).toEqual({
    camera: "D405",
    streaming: true,
  });
  expect(decodeCameraStatus(example("38_camera_drawn.json"))).toBeUndefined();
  expect(decodeCameraStatus("{")).toBeUndefined();
});

test("그렸다는 알림은 예 메시지와 같은 꼴이다", () => {
  const message = JSON.parse(cameraDrawn(40, 40)) as Record<string, unknown>;
  const sample = JSON.parse(example("38_camera_drawn.json")) as Record<string, unknown>;
  expect({ ...message, t: 0 }).toEqual({ ...sample, t: 0 });
});

test("붙을 주소: 화면 주소의 앞 이름만 카메라 파이로 바꾸고, 따로 준 주소가 먼저다", () => {
  const wrist: CameraInfo = { name: "손목", kind: "wrist", host: "hori2" };
  const home = { protocol: "https:", hostname: "hori1.home.example.com" };
  expect(cameraUrl(wrist, home)).toBe("wss://hori2.home.example.com/preview");
  expect(cameraUrl({ ...wrist, url: "ws://127.0.0.1:5801/preview" }, home)).toBe(
    "ws://127.0.0.1:5801/preview",
  );
  // https가 아니거나 집 안 이름 꼴이 아니면 주소를 모른다 (카메라 파이의 인증서는 집 안 이름에만 맞다)
  expect(cameraUrl(wrist, { protocol: "http:", hostname: "hori1.local" })).toBeUndefined();
  expect(cameraUrl(wrist, { protocol: "https:", hostname: "localhost" })).toBeUndefined();
  expect(cameraUrl(wrist, { protocol: "https:", hostname: "hori1.local" })).toBeUndefined();
});
