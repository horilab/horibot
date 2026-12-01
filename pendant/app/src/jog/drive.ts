// 조그 입력 (0048의 2, 4): 방향 버튼이나 키 → 조그 명령. 화면의 조그 칸과 PC 키가 같이 쓴다.
//
// - 이동: 누르는 동안 50 ms마다 조그(흐름)를 보내고, 떼면 0을 한 번 보내 바로 선다. 보내지 않아도 컨트롤러가 0.2초
//   뒤에 세운다.
// - 정밀: 누를 때마다 한 걸음을 보낸다.
// - 첫 판은 한 번에 한 줄만 누른다: 다른 방향을 누르고 있으면 받지 않는다 (여러 축은 게임패드가 한다).
// - 허용을 누르고 컨트롤러가 받았을 때만 보낸다. 미는 중에 허용이 놓이면 그친다. 허용을 누를 때 이미 누르고 있던
//   방향은 뗐다 다시 눌러야 간다 (컨트롤러도 막는다, 0043의 "가운데로 돌아와야").
// - 고름(종류, 기준, 단)은 보낼 때마다 읽는다. 미는 동안에는 고름을 바꾸지 않는다 (changeable).

import type { Command } from "@horibot/contract";

import type { Commander } from "../link/link";
import type { JogChoice } from "../store/store";

/** 이동 조그를 보내는 간격 [ms] (허용 신호와 같다) */
export const JOG_PERIOD_MS = 50;

/** 미는 방향: 줄(0 ~ 5)과 쪽 */
export interface Push {
  row: number;
  sign: 1 | -1;
}

function axes(push: Push | undefined): [number, number, number, number, number, number] {
  const out: [number, number, number, number, number, number] = [0, 0, 0, 0, 0, 0];
  if (push) out[push.row] = push.sign;
  return out;
}

export class JogDriver {
  private pushing: Push | undefined;
  private timer: ReturnType<typeof setInterval> | undefined;

  /**
   * @param commander 명령을 보낸다
   * @param choice 지금 고름
   * @param armed 팔을 움직이는 버튼을 눌러도 되는가 (허용, 받아짐, 끊기지 않음)
   * @param changed 미는 방향이 바뀌었다 (화면의 표시)
   */
  constructor(
    private readonly commander: Commander,
    private readonly choice: () => JogChoice,
    private readonly armed: () => boolean,
    private readonly changed: (push: Push | undefined) => void = () => {},
  ) {}

  /** 지금 미는 방향 (이동에서 누르는 동안) */
  get push(): Push | undefined {
    return this.pushing;
  }

  /** 고름을 바꿔도 되는가: 미는 중이 아니다 */
  get changeable(): boolean {
    return this.pushing === undefined;
  }

  /** 방향을 누른다. 받았으면 참 (정밀은 한 걸음을 보냈다) */
  press(push: Push): boolean {
    if (this.pushing !== undefined || !this.armed()) return false;
    const choice = this.choice();
    if (choice.mode === "step") {
      this.commander.post({
        type: "jog_step",
        body: { kind: choice.kind, frame: choice.frame, axes: axes(push), size: choice.step },
      });
      return true;
    }
    this.pushing = push;
    this.send();
    this.timer = setInterval(() => {
      if (this.armed()) this.send();
      else this.stop();
    }, JOG_PERIOD_MS);
    this.changed(push);
    return true;
  }

  /** 방향을 뗀다: 누르던 방향이면 선다 */
  release(push: Push): void {
    if (this.pushing?.row === push.row && this.pushing.sign === push.sign) this.stop();
  }

  /** 미는 것을 그친다: 0을 한 번 보내 바로 선다 */
  stop(): void {
    if (this.pushing === undefined) return;
    clearInterval(this.timer);
    this.timer = undefined;
    this.pushing = undefined;
    this.send();
    this.changed(undefined);
  }

  private send(): void {
    const choice = this.choice();
    const command: Command = {
      type: "jog",
      body: {
        kind: choice.kind,
        frame: choice.frame,
        axes: axes(this.pushing),
        speed: choice.speed,
      },
    };
    this.commander.post(command);
  }
}
