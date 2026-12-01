// 허용 신호 (0048의 2): 누르는 동안 50 ms마다 `held: true`를, 뗄 때 한 번 `held: false`를 보낸다. 컨트롤러는 0.2초
// 안에 다음 것이 오지 않으면 뗀 것으로 보고 선다. 보낼 때마다 아직 눌러도 되는지(연결, 화면이 보이는지, 포커스)를
// 다시 본다: 브라우저가 알리지 않고 지나가는 때(알림 창, 전화 등, 조사 1)를 한 번 더 거른다.

/** 허용 신호를 보내는 간격 [ms] */
export const ENABLE_PERIOD_MS = 50;

/** 놓인 까닭 */
export type ReleaseCause =
  | "up" // 손가락이나 키를 뗐다
  | "cancel" // 브라우저가 터치를 취소했다
  | "leave" // 손가락이 버튼 밖으로 나갔다
  | "hidden" // 화면이 가려졌다 (다른 탭, 다른 앱, 화면 꺼짐)
  | "blur" // 창이 포커스를 잃었다
  | "pagehide" // 페이지를 떠난다 (뒤로 가기, 새로 고침)
  | "turned" // 화면을 돌렸다
  | "link" // 연결이 끊겼다
  | "gone"; // 버튼이 사라졌다

export class EnableSignal {
  private timer: ReturnType<typeof setInterval> | undefined;

  /**
   * @param send 허용 신호를 보낸다
   * @param may 지금 눌러도 되는가 (연결, 화면이 보이는지, 포커스)
   * @param changed 누름이 바뀌었다 (화면의 표시)
   */
  constructor(
    private readonly send: (held: boolean) => void,
    private readonly may: () => boolean,
    private readonly changed: (held: boolean, cause?: ReleaseCause) => void = () => {},
  ) {}

  get held(): boolean {
    return this.timer !== undefined;
  }

  /** 누르기 시작한다. 지금 누를 수 없으면 거짓 */
  press(): boolean {
    if (this.timer !== undefined) return true;
    if (!this.may()) return false;
    this.send(true);
    this.timer = setInterval(() => {
      if (this.may()) this.send(true);
      else this.release("hidden");
    }, ENABLE_PERIOD_MS);
    this.changed(true);
    return true;
  }

  /** 뗀다: 뗌을 한 번 보낸다. 누르고 있지 않았으면 아무것도 하지 않는다 */
  release(cause: ReleaseCause): void {
    if (this.timer === undefined) return;
    clearInterval(this.timer);
    this.timer = undefined;
    this.send(false);
    this.changed(false, cause);
  }
}
