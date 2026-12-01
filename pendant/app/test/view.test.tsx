// 3D 칸 (0048의 5): 상태 → 3D가 읽는 값, 다시 그릴 때, 진하게 할 줄, 보는 방향, 손목 카메라 자리, WebGL이 없을 때,
// 조그 칸의 색 점. 3D를 실제로 그리는 것은 끝에서 끝까지 시험(헤드리스 크롬)이 본다.

import { poseMatrix, rotateVector, type Pose, type State } from "@horibot/contract";
import { render, screen } from "@testing-library/react";
import { expect, test } from "vitest";

import { ROW_COLORS } from "../src/jog/colors";
import { frameOf, pushedRow, sceneKey } from "../src/view/frame";
import { Viewer } from "../src/view/Viewer";
import { cameraView, presetView } from "../src/view/views";
import { example, welcome } from "./examples";

const jogging = () => example<State>("29_state_jog_pendant.json");

test("상태에서 3D가 읽는 값: 링크 자리, 끝점, 그리퍼 폭, 도구 기준 쪽, 가까운 짝의 두 점", () => {
  const state = jogging();
  const frame = frameOf(state);
  expect(frame?.links).toBe(state.links);
  expect(frame?.tcp).toBe(state.tcp);
  expect(frame?.gripperWidth).toBe(35.9);
  expect(frame?.toolAxes).toEqual([
    [0, -1, 0],
    [1, 0, 0],
    [0, 0, 1],
  ]);
  expect(frame?.near?.[1]).toEqual([262.1, 18.2, 0]);
  expect(frameOf(state), "같은 상태면 같은 값").toBe(frame);
  expect(frameOf(undefined)).toBeUndefined();
});

test("그릴 것이 바뀔 때만 다시 그린다: 링크 자리는 바뀜, 온도는 그대로", () => {
  const state = jogging();
  const warmer = { ...state, temp_c: state.temp_c.map((t) => (t ?? 0) + 1) } as State;
  expect(sceneKey(warmer)).toBe(sceneKey(state));
  const links = state.links?.map((pose, k) =>
    k === 0 ? { ...pose, xyz_mm: [1, 2, 3] as [number, number, number] } : pose,
  ) as State["links"];
  expect(sceneKey({ ...state, links })).not.toBe(sceneKey(state));
});

test("진하게 할 줄: 이 화면이 미는 줄, 아니면 다른 기기가 미는 가장 큰 축", () => {
  const state = jogging();
  expect(pushedRow({ row: 4, sign: -1 }, state)).toEqual({ row: 4, sign: -1 });
  // 예의 입력은 멀리(축 2)로 1이다
  expect(pushedRow(undefined, state)).toEqual({ row: 1, sign: 1 });
  const still = { ...state, jog: { ...state.jog, input: [0.01, 0, 0, 0, -0.02, 0] } };
  expect(pushedRow(undefined, still as State)).toBeUndefined();
});

test("보는 방향: 사람 자리는 사람 쪽, 옆은 사람의 오른쪽, 위는 위에서 사람이 아래에 오게", () => {
  // 책상 앞(+x)에 서서 벽 쪽(-x)을 본다: 오른쪽 +y, 멀리 -x, 위 +z
  const axes: [[number, number, number], [number, number, number], [number, number, number]] = [
    [0, 1, 0],
    [-1, 0, 0],
    [0, 0, 1],
  ];
  const person = presetView("person", axes);
  expect(person.position[0]).toBeGreaterThan(person.target[0] + 500);
  // 오른쪽(+y)으로 비켜 비스듬히 본다
  expect(person.position[1]).toBeGreaterThan(person.target[1] + 200);
  expect(person.position[2]).toBeGreaterThan(person.target[2]);
  const side = presetView("side", axes);
  expect(side.position[1]).toBeGreaterThan(side.target[1] + 500);
  const top = presetView("top", axes);
  expect(top.position[2]).toBeGreaterThan(top.target[2] + 700);
  expect(top.position[0]).toBeGreaterThan(top.target[0]);
});

test("손목 카메라 쪽: 모양 목록의 카메라 자리를 그 링크의 자리에 얹는다", () => {
  const camera = {
    link: 5,
    xyz_mm: [10, 20, 30] as [number, number, number],
    quat_xyzw: [0, 0, 0, 1] as [number, number, number, number],
  };
  const s = Math.SQRT1_2;
  const links: Pose[] = [0, 1, 2, 3, 4, 5].map((k) => ({
    xyz_mm: [k * 100, 0, 0],
    quat_xyzw: k === 4 ? [0, 0, s, s] : [0, 0, 0, 1],
  }));
  const view = cameraView(links, camera);
  // 링크 5가 z 둘레로 90° 돌아 (400, 0, 0)에 있다: 카메라 (10, 20, 30) → (400 - 20, 10, 30)
  expect(view?.position.map((v) => Math.round(v * 1e9) / 1e9)).toEqual([380, 10, 30]);
  const link = poseMatrix(links[4] as Pose);
  expect(view?.look.map((v) => Math.round(v * 1e9) / 1e9 + 0)).toEqual(
    rotateVector(link, [0, 0, 1]),
  );
  expect(view?.up.map((v) => Math.round(v * 1e9) / 1e9 + 0)).toEqual([0, 1, 0]);
  expect(cameraView(undefined, camera)).toBeUndefined();
});

test("WebGL이 없는 브라우저는 글로 알린다 (나머지 화면은 그대로)", () => {
  render(<Viewer />);
  const viewer = screen.getByTestId("viewer");
  expect(viewer.dataset.model).toBe("no-webgl");
  expect(viewer.textContent).toContain("3D를 그리지 못한다");
  expect(welcome().geometry.planes.map((plane) => plane.name)).toEqual(["책상", "벽"]);
});

test("조그 줄의 색은 여섯이 다 다르다 (3D 화살표와 같은 색)", () => {
  expect(new Set(ROW_COLORS).size).toBe(6);
});
