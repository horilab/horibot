// 컨트롤러와의 연결 (0048의 9): 웹소켓을 아는 곳은 여기 하나다. 나머지는 "명령을 보내고 상태와 이벤트를 받는다"는
// 좁은 틀(Commander)만 쓴다. 나중에 직접 연결(WebRTC)을 붙여도 바뀌는 곳이 여기다 (0023의 4).
//
// - 열면 인사를 보내고, 답(welcome)으로 연결 번호와 로봇 정보를 안다. 판이 맞지 않으면 컨트롤러가 까닭을 답하고
//   끊는다: 다시 붙어도 같으니 멈추고 그 글을 보인다 (새로 고쳐야 새 화면을 받는다).
// - 인사가 되면 상태를 고른 주기로 받는다.
// - 끊기면 0.5초, 1초, 2초, 그 뒤로 3초마다 다시 붙는다. 답을 기다리던 명령은 실패로 끝낸다.
// - 인사가 되면 1초마다 핑을 보낸다 (0048의 8): 답이 오기까지의 왕복 시간과, 답의 봉투 t(컨트롤러 시계)로 어림한
//   컨트롤러 시계와 이 기기 시계의 차를 알린다 (오차는 왕복의 반, 카메라 장의 늦음 셈에 쓴다, 0048의 5).
// - 봉투의 seq는 연결마다 0부터, 명령 번호(id)는 연결마다 1부터다. t는 이 기기의 시계 [ms]다.

import {
  API_VERSION,
  type Command,
  type Event,
  type FromControllerEnvelope,
  type Reply,
  type State,
  type ToControllerEnvelope,
  type Welcome,
} from "@horibot/contract";

/** refused: 컨트롤러가 인사를 받지 않아 다시 붙지 않는다 (까닭이 같이 온다) */
export type LinkStatus = "connecting" | "open" | "closed" | "refused";

/** 연결이 알리는 것 */
export interface LinkListener {
  status(status: LinkStatus, detail?: string): void;
  welcome(welcome: Welcome): void;
  state(state: State): void;
  event(event: Event): void;
  /** 핑의 답: 왕복 시간 [ms]과 컨트롤러 시계 - 이 기기 시계 [ms] */
  latency?(rttMs: number, clockOffsetMs: number): void;
}

/** 명령을 보내는 좁은 틀: 화면의 나머지는 이것만 안다 */
export interface Commander {
  /** 번호 없이 보낸다 (허용 신호, 정지). 인사 전이거나 끊겼으면 버리고 거짓을 준다 */
  post(command: Command): boolean;
  /** 번호를 주고 보낸 뒤 답을 기다린다. 열려 있지 않거나 답 전에 끊기면 실패한다 */
  request(command: Command): Promise<Reply>;
}

export interface LinkOptions {
  url: string;
  /** 인사에 싣는 이름 (조종권 주인과 기록에 보인다) */
  name: string;
  /** 상태를 받을 주기 [Hz] */
  stateHz: number;
}

/** 웹소켓을 여는 함수 (시험은 흉내를 준다) */
export type SocketFactory = (url: string) => WebSocket;

/** 다시 붙기 전에 기다리는 시간 [ms]: 끝 값을 되풀이한다 */
export const RETRY_MS = [500, 1000, 2000, 3000];
/** 핑 간격 [ms] */
export const PING_MS = 1000;
const OPEN = 1;

/** 페이지가 열린 주소에서 API 주소를 만든다: 집 안 이름과 출입구 이름 어느 쪽으로 열어도 같다 (0048의 9) */
export function apiUrl(location: Pick<Location, "protocol" | "host">): string {
  return `${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}/api`;
}

export class Link implements Commander {
  private socket: WebSocket | undefined;
  private seq = 0;
  private nextId = 1;
  private readonly waiting = new Map<
    number,
    { resolve: (reply: Reply) => void; reject: (error: Error) => void }
  >();
  private attempt = 0;
  private retry: ReturnType<typeof setTimeout> | undefined;
  /** 보낸 핑: 명령 번호 → 보낸 때 (performance.now) */
  private readonly pings = new Map<number, number>();
  private pinger: ReturnType<typeof setInterval> | undefined;
  private running = false;
  /** 인사가 끝났다 */
  private ready = false;
  /** 컨트롤러가 인사를 받지 않은 까닭 (다시 붙지 않는다) */
  private refused: string | undefined;

  constructor(
    private readonly options: LinkOptions,
    private readonly listener: LinkListener,
    private readonly connect: SocketFactory = (url) => new WebSocket(url),
  ) {}

  start(): void {
    if (this.running) return;
    this.running = true;
    this.refused = undefined;
    this.open();
  }

  stop(): void {
    this.running = false;
    clearTimeout(this.retry);
    this.retry = undefined;
    const socket = this.socket;
    this.socket = undefined;
    this.ready = false;
    this.stopPings();
    this.fail("화면을 닫았다");
    socket?.close(1000, "화면을 닫았다");
  }

  post(command: Command): boolean {
    if (!this.ready || this.socket?.readyState !== OPEN) return false;
    this.send(command);
    return true;
  }

  request(command: Command): Promise<Reply> {
    if (this.socket?.readyState !== OPEN) {
      return Promise.reject(new Error("연결되어 있지 않다"));
    }
    const id = this.nextId;
    this.nextId += 1;
    const answer = new Promise<Reply>((resolve, reject) => {
      this.waiting.set(id, { resolve, reject });
    });
    this.send(command, id);
    return answer;
  }

  private open(): void {
    this.listener.status("connecting");
    this.seq = 0;
    this.nextId = 1;
    this.ready = false;
    const socket = this.connect(this.options.url);
    this.socket = socket;
    socket.onopen = () => {
      void this.greet(socket);
    };
    socket.onmessage = (message: MessageEvent) => {
      if (socket === this.socket) this.receive(message.data);
    };
    socket.onclose = (close: CloseEvent) => {
      if (socket !== this.socket) return;
      this.socket = undefined;
      this.ready = false;
      this.stopPings();
      this.fail("연결이 닫혔다");
      this.listener.status(
        this.refused === undefined ? "closed" : "refused",
        this.refused ?? (close.reason || undefined),
      );
      this.schedule();
    };
  }

  private async greet(socket: WebSocket): Promise<void> {
    let reply: Reply;
    try {
      reply = await this.request({
        type: "hello",
        body: { api_version: API_VERSION, client: "pendant", name: this.options.name },
      });
    } catch {
      return; // 닫혔다: onclose가 다시 붙는다
    }
    if (socket !== this.socket) return;
    if (reply.code !== "ok" || reply.result?.kind !== "welcome") {
      this.running = false;
      this.refused = reply.detail ?? "컨트롤러가 인사를 받지 않았다";
      socket.close(1000);
      return;
    }
    this.attempt = 0;
    this.ready = true;
    this.listener.welcome(reply.result);
    this.post({ type: "subscribe", body: { state_hz: this.options.stateHz } });
    this.listener.status("open");
    this.ping();
    this.pinger = setInterval(() => this.ping(), PING_MS);
  }

  /** 핑을 보낸다: 답은 기다리는 명령과 따로 받는다 (receive) */
  private ping(): void {
    if (!this.ready || this.socket?.readyState !== OPEN) return;
    const id = this.nextId;
    this.nextId += 1;
    this.pings.set(id, performance.now());
    this.send({ type: "ping" }, id);
  }

  private stopPings(): void {
    clearInterval(this.pinger);
    this.pinger = undefined;
    this.pings.clear();
  }

  private schedule(): void {
    if (!this.running) return;
    const delay = RETRY_MS[Math.min(this.attempt, RETRY_MS.length - 1)];
    this.attempt += 1;
    this.retry = setTimeout(() => {
      this.retry = undefined;
      if (this.running) this.open();
    }, delay);
  }

  private send(command: Command, id?: number): void {
    const head = { seq: this.seq, t: Date.now() };
    const envelope: ToControllerEnvelope =
      id === undefined ? { ...head, ...command } : { id, ...head, ...command };
    this.seq += 1;
    this.socket?.send(JSON.stringify(envelope));
  }

  private receive(data: unknown): void {
    if (typeof data !== "string") return;
    let message: FromControllerEnvelope;
    try {
      message = JSON.parse(data) as FromControllerEnvelope;
    } catch {
      return;
    }
    switch (message.type) {
      case "reply": {
        const sent = message.id == null ? undefined : this.pings.get(message.id);
        if (sent !== undefined && message.id != null) {
          this.pings.delete(message.id);
          const rtt = performance.now() - sent;
          // 컨트롤러가 답한 때는 왕복의 가운데로 어림한다
          this.listener.latency?.(rtt, message.t - (Date.now() - rtt / 2));
          return;
        }
        const waiter = message.id == null ? undefined : this.waiting.get(message.id);
        if (waiter && message.id != null) {
          this.waiting.delete(message.id);
          waiter.resolve(message.body);
        }
        return;
      }
      case "state":
        this.listener.state(message.body);
        return;
      case "event":
        this.listener.event(message.body);
        return;
    }
  }

  private fail(why: string): void {
    for (const waiter of this.waiting.values()) waiter.reject(new Error(why));
    this.waiting.clear();
  }
}
