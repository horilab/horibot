// 뽑은 파일이다. 고치지 않는다: 원본은 crates/api이고, `uv run tools/api_types.py`로 다시 만든다.
// 타입만 있다. 받은 메시지의 실행 중 검사는 받는 쪽(컨트롤러)이 한다.

/**
 * 어느 쪽 메시지든 (기록을 읽을 때 쓴다): 손님과 컨트롤러, 카메라 파이와 화면. 정의 파일의 뿌리다.
 */
export type Message =
  ToControllerEnvelope | FromControllerEnvelope | FromCameraEnvelope | ToCameraEnvelope;
/**
 * 봉투: 모든 메시지의 겉 (0023의 4).
 */
export type ToControllerEnvelope = {
  /**
   * 명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
   * 명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
   */
  id?: number | null;
  /**
   * 보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
   * 것을 버린다)
   */
  seq: number;
  /**
   * 보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
   * 값을 읽은 박자의 때다
   */
  t: number;
} & ToControllerEnvelope1;
export type ToControllerEnvelope1 =
  | HelloMsg
  | SubscribeMsg
  | TakeControlMsg
  | ReleaseControlMsg
  | EnableMsg
  | SetModeMsg
  | WakeMsg
  | WakeAboveMsg
  | RestMsg
  | ShutdownMsg
  | RecoverMsg
  | MoveJointMsg
  | MoveLineMsg
  | GripperOpenMsg
  | GripperGraspMsg
  | GripperReleaseMsg
  | PauseMsg
  | ResumeMsg
  | StopMsg
  | ClearQueueMsg
  | SetSpeedMsg
  | JogMsg
  | JogStepMsg
  | PingMsg
  | NotePoseMsg
  | RobotModelMsg
  | PlanMsg
  | RunPlanMsg
  | PoseSetMsg
  | PoseDeleteMsg
  | PoseListMsg
  | LockMsg
  | UnlockMsg
  | RelayConfirmMsg
  | SetPayloadMsg;
/**
 * 모드 (0023의 3).
 */
export type Mode = "manual" | "auto";
/**
 * 조그 종류 (0043).
 */
export type JogKind = "joint" | "cartesian";
/**
 * 계획할 이동 (`kind`로 가른다).
 */
export type PlanMotion = JointPlan | LinePlan | WaypointsPlan;
/**
 * 갈 곳 (`kind`로 가른다).
 */
export type Target = JointsTarget | PoseTarget | NamedTarget | OffsetTarget;
/**
 * 봉투: 모든 메시지의 겉 (0023의 4).
 */
export type FromControllerEnvelope = {
  /**
   * 명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
   * 명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
   */
  id?: number | null;
  /**
   * 보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
   * 것을 버린다)
   */
  seq: number;
  /**
   * 보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
   * 값을 읽은 박자의 때다
   */
  t: number;
} & FromControllerEnvelope1;
export type FromControllerEnvelope1 = ReplyMsg | StateMsg | EventMsg;
/**
 * 답의 갈래 (0023의 2: 성공, 조종권 없음, 상태가 맞지 않음, 값이 틀림, 그 밖에 갈 수 없음을 더했다).
 */
export type ReplyCode =
  "ok" | "no_control" | "bad_state" | "bad_value" | "blocked" | "locked" | "failed";
/**
 * 명령의 결과 (`kind`로 가른다).
 */
export type Answer = Welcome | PlanResult | RobotModel | PosesResult;
/**
 * 손님 종류. 게임패드와 순서 파일은 컨트롤러 안의 손님이다 (0023의 9).
 */
export type ClientKind = "pendant" | "gamepad" | "robot_module" | "script" | "tool" | "test";
/**
 * 열 상태.
 */
export type HeatState = "normal" | "warn" | "rest";
/**
 * 그리퍼의 움직임 (0023).
 */
export type Grip = "idle" | "moving" | "reached" | "grasped";
/**
 * 직교 조그의 기준 (0043).
 */
export type JogFrame = "base" | "tool";
/**
 * 조그 모드 (0043).
 */
export type JogMode = "move" | "step";
/**
 * 까닭의 종류 (0048의 3의 표). 화면은 종류로 누를 것을 고른다. 새 종류는 더하기만 한다.
 */
export type ReasonKind =
  | "no_servo_power"
  | "check_failed"
  | "enable_released"
  | "enable_lost"
  | "blocked"
  | "jog_stopped"
  | "seated"
  | "holding_object"
  | "protective_stop"
  | "overheat"
  | "fault"
  | "client_action"
  | "other";
/**
 * 살필 것의 종류 (0048의 6의 표 가운데 컨트롤러가 아는 것). 새 종류는 더하기만 한다.
 */
export type NoticeKind =
  | "unsent_records"
  | "upload_stalled"
  | "low_space"
  | "clock"
  | "boot_config"
  | "certificate"
  | "poses";
/**
 * 살필 것의 급한 정도.
 */
export type Urgency = "info" | "warning" | "critical";
/**
 * 이벤트 (`kind`로 가른다, 0023의 2).
 */
export type Event =
  | DoneEvent
  | GripperDoneEvent
  | FailedEvent
  | CancelledEvent
  | ProtectiveStopEvent
  | FaultEvent
  | PausedEvent
  | RefusedEvent
  | NotedEvent
  | RecoveredEvent
  | ControlChangedEvent
  | ModeChangedEvent
  | PhaseChangedEvent
  | WarningEvent
  | PowerOffEvent
  | LockedEvent
  | UnlockedEvent
  | PoseChangedEvent;
/**
 * 지킴이의 기준 종류.
 */
export type GuardCause = "load" | "lag";
/**
 * 보호 정지의 까닭.
 */
export type StopCause = "collision" | "overheat" | "disconnected" | "other";
/**
 * 고장의 까닭 (0032).
 */
export type FaultCause = "servo_protection" | "torque_lost" | "comms" | "loop" | "other";
/**
 * 멈춤의 까닭 (허용).
 */
export type PauseCause = "released" | "signal_lost";
/**
 * 켜고 끄는 흐름 (0044의 1).
 */
export type Phase = "off" | "waking" | "ready" | "resting" | "shutting_down";
/**
 * 알림의 까닭.
 */
export type WarningCause = "hot" | "low_voltage";
/**
 * 끄기에서 카메라 파이를 끈 결과 (0026의 7).
 */
export type CameraOff = "seen" | "not_seen" | "unreachable";
/**
 * 봉투: 모든 메시지의 겉 (0023의 4).
 */
export type FromCameraEnvelope = {
  /**
   * 명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
   * 명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
   */
  id?: number | null;
  /**
   * 보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
   * 것을 버린다)
   */
  seq: number;
  /**
   * 보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
   * 값을 읽은 박자의 때다
   */
  t: number;
} & FromCameraEnvelope1;
export type FromCameraEnvelope1 = CameraFrameMsg | CameraStatusMsg;
/**
 * 봉투: 모든 메시지의 겉 (0023의 4).
 */
export type ToCameraEnvelope = {
  /**
   * 명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
   * 명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
   */
  id?: number | null;
  /**
   * 보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
   * 것을 버린다)
   */
  seq: number;
  /**
   * 보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
   * 값을 읽은 박자의 때다
   */
  t: number;
} & ToCameraEnvelope1;
export type ToCameraEnvelope1 = CameraDrawnMsg;

/**
 * 인사: 연결하면 처음 보낸다. 답의 결과(welcome)에 연결 번호와 로봇 정보가 온다. 판이 맞지 않으면(앞자리가
 * 다르거나, 앞자리가 0인 동안은 뒷자리도 다르면) 까닭을 답하고 끊는다. 인사 전의 다른 명령은 받지 않는다
 */
export interface HelloMsg {
  type: "hello";
  body: Hello;
}
/**
 * 인사.
 */
export interface Hello {
  /**
   * 손님이 쓰는 API 판
   */
  api_version: string;
  /**
   * 손님 종류 (게임패드와 순서 파일은 받지 않는다: 컨트롤러 안의 손님이다)
   */
  client: "pendant" | "gamepad" | "robot_module" | "script" | "tool" | "test";
  /**
   * 사람이 읽는 이름: 화면의 조종권 주인과 기록에 보인다
   */
  name: string;
}
/**
 * 상태를 받을 주기를 고른다. 처음에는 상태를 보내지 않는다 (이벤트는 늘 보낸다)
 */
export interface SubscribeMsg {
  type: "subscribe";
  body: Subscribe;
}
/**
 * 받을 상태의 주기.
 */
export interface Subscribe {
  /**
   * 상태를 받는 주기 [Hz]. 0이면 받지 않는다. 실행 루프 주기보다 크면 실행 루프 주기다
   */
  state_hz: number;
}
/**
 * 조종권 받기
 */
export interface TakeControlMsg {
  type: "take_control";
}
/**
 * 조종권 돌려주기
 */
export interface ReleaseControlMsg {
  type: "release_control";
}
/**
 * 허용 신호 (흐름, 0048의 2): 허용 버튼을 누르는 동안 50 ms마다 `held: true`를, 뗄 때 한 번 `held: false`를
 * 보낸다. 번호를 주지 않는다 (받지 않으면 거절 이벤트가 온다). 0.2초 안에 다음 것이 오지 않으면 뗀 것으로 본다.
 * 누르기 시작하면(앞 신호가 없거나 끊겼으면) 조종권을 가져온다. 수동 모드에서 펜던트의 움직임(일어나기, 쉬러
 * 가기, 이동, 그리퍼, 조그, 걸음, 쉬러 가는 끄기)은 허용이 살아 있을 때만 받고, 가는 중에 놓이거나 끊기면 그 길
 * 위에 선다 (멈춤 이벤트): 허용을 누른 채 이어서를 보내야 간다 (일어나기와 쉬러 가기는 같은 명령도 이어서다)
 */
export interface EnableMsg {
  type: "enable";
  body: Enable;
}
/**
 * 허용 신호.
 */
export interface Enable {
  /**
   * 누르고 있다. 뗄 때 거짓을 한 번 보낸다
   */
  held: boolean;
}
/**
 * 모드 바꾸기 (펜던트 화면에서 길게 누른다)
 */
export interface SetModeMsg {
  type: "set_mode";
  body: SetMode;
}
/**
 * 모드 바꾸기.
 */
export interface SetMode {
  mode: Mode;
}
/**
 * 일어나기: 점검하고 토크를 켜서 쉬는 자세에서 홈 자세로 간다 (0044의 1). 설치 설정에 준비 자세가 있으면 준비
 * 자세로 간다 (0047의 7)
 */
export interface WakeMsg {
  type: "wake";
}
/**
 * 쉬는 자세 위로 일어나기 (0050의 10): 일어나기처럼 점검하고 토크를 켠 뒤, 쉬는 자세 위까지만 J2를 세우고 선다.
 * 쉬는 자세에 앉아 있을 때만 받는다 (관절마다 앉는 폭 안). 로봇 모듈이 그 뒤 장면을 피하는 길로 데려간다: 그래서
 * 탑 높이에 상한을 두지 않는다
 */
export interface WakeAboveMsg {
  type: "wake_above";
}
/**
 * 쉬러 가기: 쉬는 자세로 가는 길을 골라 앉은 뒤 토크를 끈다 (0044의 1)
 */
export interface RestMsg {
  type: "rest";
}
/**
 * 파이 끄기: 쉬러 가서 토크를 끄고, 기록을 닫아 올린 뒤 컨트롤러 파이를 끈다 (0044의 1)
 */
export interface ShutdownMsg {
  type: "shutdown";
}
/**
 * 사람 확인: 보호 정지나 고장의 까닭을 본 뒤 준비로 돌린다
 */
export interface RecoverMsg {
  type: "recover";
}
/**
 * 관절 이동: 관절마다 곧게 간다 (모든 관절이 같이 출발해 같이 선다)
 */
export interface MoveJointMsg {
  type: "move_joint";
  body: MoveJoint;
}
/**
 * 관절 이동.
 */
export interface MoveJoint {
  /**
   * 갈 곳
   */
  to: JointsTarget | PoseTarget | NamedTarget | OffsetTarget;
  /**
   * 빠르기 [%]: 관절마다 속도 한계에 곱하고, `accel_percent`가 없으면 가속·저크 한계에도 곱한다 (1 ~ 100). 없으면
   * 100
   */
  speed_percent?: number | null;
  /**
   * 가속 몫 [%]: 관절마다 가속·저크 한계에 곱한다 (1 ~ 100). 없으면 빠르기와 같다. 든 채 나르는 이동이 속도는 두고
   * 가속만 낮춘다 (UR movej의 가속, 0032)
   */
  accel_percent?: number | null;
}
/**
 * 관절 각
 */
export interface JointsTarget {
  kind: "joints";
  /**
   * 관절 각 [°], J1 ~ J6
   *
   * @minItems 6
   * @maxItems 6
   */
  q_deg: [number, number, number, number, number, number];
}
/**
 * 끝점 자세 (베이스 좌표계). 관절 이동은 앞 자세에 가장 가까운 IK 해로 간다
 */
export interface PoseTarget {
  kind: "pose";
  /**
   * 자리 [mm]
   *
   * @minItems 3
   * @maxItems 3
   */
  xyz_mm: [number, number, number];
  /**
   * 방향: 단위 사원수 (x, y, z, w)
   *
   * @minItems 4
   * @maxItems 4
   */
  quat_xyzw: [number, number, number, number];
}
/**
 * 이름 붙은 자세 (홈 자세 같은 것. 이름 목록은 인사의 답에 온다)
 */
export interface NamedTarget {
  kind: "named";
  /**
   * 자세 이름
   */
  name: string;
}
/**
 * 앞 자세(줄의 앞 명령이 끝나는 자세, 줄이 비었으면 지금 자세)에서 끝점을 옮긴 곳. 방향은 그대로다
 */
export interface OffsetTarget {
  kind: "offset";
  /**
   * 옮기는 좌표계
   */
  frame: "base" | "tool";
  /**
   * 옮길 거리 [mm] x, y, z
   *
   * @minItems 3
   * @maxItems 3
   */
  offset_mm: [number, number, number];
}
/**
 * 직선 이동: 끝점이 곧게 간다. 지킴이를 주면 지킴이 있는 직선이다 (0050의 9)
 */
export interface MoveLineMsg {
  type: "move_line";
  body: MoveLine;
}
/**
 * 직선 이동.
 */
export interface MoveLine {
  /**
   * 갈 곳
   */
  to: JointsTarget | PoseTarget | NamedTarget | OffsetTarget;
  /**
   * 끝점의 빠르기 [mm/s]. 없으면 로봇 설정의 값
   */
  speed_mm_s?: number | null;
  /**
   * 지킴이 (0050의 9): 가는 동안 기준을 넘으면 같은 길에서 감속해 서고, 끝 이벤트에 까닭을 싣는다. 걸리면 줄의
   * 다음 명령은 버린다 (그 명령들은 이 직선의 끝 자세에서 계획했다)
   */
  guard?: Guard | null;
}
/**
 * 지킴이 (docs/decisions/0050-application-path.md의 9): 지킴이 있는 직선이 가는 동안 이 기준을 넘으면 같은 길에서
 * 감속해 선다. 기준은 적어도 하나 준다. 밀기, 빼기, 홈에 넣기, 놓을 때 닿을 때까지 내려가기에 쓴다.
 */
export interface Guard {
  /**
   * 팔 관절 하나라도 부하가 직선을 시작할 때보다 이만큼 [%] 넘게 바뀌면(어느 쪽이든) 선다
   */
  load_change_percent?: number | null;
  /**
   * 팔 관절 하나라도 목표보다 이만큼 [°] 넘게 뒤처지면 선다
   */
  lag_deg?: number | null;
  /**
   * 선 뒤에 할 일
   */
  then: GuardHold | GuardRetreat;
}
/**
 * 선 자리에서 버틴다. 처짐 보정은 멈춘다: 더 밀지 않는다
 */
export interface GuardHold {
  kind: "hold";
}
/**
 * 들어온 길로 이만큼 물러나 선다
 */
export interface GuardRetreat {
  kind: "retreat";
  /**
   * 물러날 거리 [mm]
   */
  distance_mm: number;
}
/**
 * 그리퍼 열기
 */
export interface GripperOpenMsg {
  type: "gripper_open";
  body: GripperOpen;
}
/**
 * 그리퍼 열기.
 */
export interface GripperOpen {
  /**
   * 열림 폭 [mm]. 없으면 다 연다
   */
  width_mm?: number | null;
  /**
   * 줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직인다
   */
  queued: boolean;
}
/**
 * 그리퍼로 잡기: 닫아 잡거나 벌려 잡는다 (0050의 8)
 */
export interface GripperGraspMsg {
  type: "gripper_grasp";
  body: GripperGrasp;
}
/**
 * 그리퍼로 잡기.
 */
export interface GripperGrasp {
  /**
   * 이 폭을 향해 간다 [mm]. 그 전에 막혀 서면 잡은 것이고, 이 폭에 닿으면 못 잡은 것이다 (줄에 세웠으면 줄을
   * 멈춘다)
   */
  width_mm: number;
  /**
   * 벌려 잡기: 넓히는 쪽으로 간다 (블록 홈에 손가락을 넣고 벌린다). 없거나 거짓이면 닫아 잡는다. 시작할 때의
   * 폭에서 보아 가는 쪽이 맞지 않으면 시작하지 않는다
   */
  outward?: boolean;
  /**
   * 줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직인다
   */
  queued: boolean;
}
/**
 * 쥔 것 풀기 (0050의 8): 잡은 쪽의 반대로 간다 (벌려 잡았으면 좁히고, 닫아 잡았으면 넓힌다). 잡은 것이 없으면
 * 받지 않는다. 과열로 보호 정지한 팔에서도 사람 쪽은 받는다 (응용은 받지 않는다)
 */
export interface GripperReleaseMsg {
  type: "gripper_release";
  body: GripperRelease;
}
/**
 * 쥔 것 풀기.
 */
export interface GripperRelease {
  /**
   * 풀어 갈 폭 [mm]: 잡은 폭에서 반대쪽이어야 한다. 없으면 잡은 폭에서 로봇 설정의 풀기 거리(`[gripper]
   * release_mm`)만큼 반대로 간다
   */
  width_mm?: number | null;
  /**
   * 줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직인다
   */
  queued: boolean;
}
/**
 * 멈춤: 감속해 서고 줄은 그대로 둔다
 */
export interface PauseMsg {
  type: "pause";
}
/**
 * 멈춘 줄을 이어서 간다
 */
export interface ResumeMsg {
  type: "resume";
}
/**
 * 정지: 감속해 서고 줄을 비운다. 조종권 없이 누구나 한다
 */
export interface StopMsg {
  type: "stop";
}
/**
 * 줄 비우기: 아직 시작하지 않은 명령을 버린다 (도는 명령은 끝까지 간다)
 */
export interface ClearQueueMsg {
  type: "clear_queue";
}
/**
 * 속도 비율 바꾸기
 */
export interface SetSpeedMsg {
  type: "set_speed";
  body: SetSpeed;
}
/**
 * 속도 비율.
 */
export interface SetSpeed {
  /**
   * 모든 이동과 조그의 빠르기에 곱한다 [%] (1 ~ 100)
   */
  percent: number;
}
/**
 * 조그 (흐름): 누르는 동안 계속 보낸다 (50 ms마다). 0.2초 안에 다음 것이 오지 않으면 감속해 선다. 번호를 주지
 * 않는다: 받지 않으면 거절 이벤트가 오고, 섰거나 받지 않은 까닭은 상태의 까닭에 보인다. 게임패드와 같은 조그
 * 단계를 지난다 (부딪힘 지킴이로 느려지고 선다). 허용을 누를 때 이미 밀고 있었으면 놓았다 다시 밀어야 간다
 */
export interface JogMsg {
  type: "jog";
  body: Jog;
}
/**
 * 조그 (흐름). 게임패드도 같은 명령을 낸다 (0023의 9).
 */
export interface Jog {
  kind: JogKind;
  /**
   * 직교 조그의 기준 (관절 조그에서는 보지 않는다)
   */
  frame: "base" | "tool";
  /**
   * 축마다 -1 ~ 1. 관절 조그는 J1 ~ J6 (+는 관절의 + 쪽), 직교 조그는 오른쪽, 멀리, 위로 옮기기와 그 세 축
   * 둘레로 돌리기(오른손 법칙)다. 베이스 기준의 쪽은 사람이 선 자리에서 보고, 도구 기준은 도구 y가 오른쪽,
   * x가 멀리, -z가 위다 (0043)
   *
   * @minItems 6
   * @maxItems 6
   */
  axes: [number, number, number, number, number, number];
  /**
   * 빠르기 단
   */
  speed: "slow" | "normal" | "fast";
}
/**
 * 정밀 조그의 한 걸음: 누를 때마다 한 번 보낸다 (번호를 주지 않는다)
 */
export interface JogStepMsg {
  type: "jog_step";
  body: JogStep;
}
/**
 * 정밀 조그의 한 걸음: 정한 만큼 가서 선다.
 */
export interface JogStep {
  kind: JogKind;
  /**
   * 직교 조그의 기준 (관절 조그에서는 보지 않는다)
   */
  frame: "base" | "tool";
  /**
   * 축마다 -1, 0, 1: 그 쪽으로 한 걸음 (축은 조그와 같다)
   *
   * @minItems 6
   * @maxItems 6
   */
  axes: [number, number, number, number, number, number];
  /**
   * 걸음 단
   */
  size: "small" | "medium" | "large";
}
/**
 * 핑: 번호를 주면 API 서버가 바로 답한다. 답의 봉투 `t`가 컨트롤러 시계라서, 화면이 왕복 시간과 컨트롤러 시계를
 * 어림한다 (0048의 8)
 */
export interface PingMsg {
  type: "ping";
}
/**
 * 자세 적어 두기: 지금 관절 각과 끝점을 기록에 남기고 적어 둠 이벤트로 알린다 (0048의 4). 움직이지 않으므로
 * 조종권 없이 받는다. 관절 각을 다 읽지 못했으면 받지 않는다
 */
export interface NotePoseMsg {
  type: "note_pose";
}
/**
 * 로봇 모델 받기: 답의 결과(robot_model)에 로봇 모델 파일(`horibot-controller model`이 쓰는 것)과 같은 값이
 * 온다 (0050의 1). 로봇 모듈이 장면 검사와 길 찾기에 쓴다. 움직이지 않으므로 조종권 없이 받는다
 */
export interface RobotModelMsg {
  type: "robot_model";
}
/**
 * 계획만 받기 (0050의 4): 움직이지 않고 이동을 계획해 계획 번호와 지나는 길을 답한다 (결과 plan). 로봇 모듈이
 * 그 길을 장면의 물체와 견준 뒤 번호로 실행한다 (계획 실행). 줄에 선 이동이 있으면 그 끝 자세에서, 없으면 지금
 * 자세에서 계획한다. 움직이는 명령처럼 조종권을 쥔 손님만 한다. 시작 자세(`from_deg`)를 주면 그 자세에서
 * 계획만 하고 들지 않는다 (계획 번호 0, 실행할 수 없다): 조종권 없이, 팔이 쉬고 있어도 받는다 (로봇 모듈의 사슬
 * 물음, 0050의 4)
 */
export interface PlanMsg {
  type: "plan";
  body: Plan;
}
/**
 * 계획만 받기.
 */
export interface Plan {
  motion: PlanMotion;
  /**
   * 정밀하게 서기 (관절 이동과 경유 자세): 끝 자세에 J1 ~ J5를 모두 4° 아래인 자리에서 곧게 다가가는 같은 마지막
   * 움직임을 붙이고(그 자리에서 선다), 끝 자세의 버팀 토크가 띠에 들면 답에 싣는다 (0049의 운용 규칙). 직선
   * 이동에는 쓰지 않는다
   */
  precise: boolean;
  /**
   * 시작 자세 [°], J1 ~ J6: 주면 지금 자세나 줄의 끝 대신 이 자세에서 계획하고, 계획을 들지 않는다 (답의 계획 번호
   * 0, 계획 실행으로 세울 수 없다). 걸음을 잇는 사슬 물음에 쓴다. 없으면 지금처럼 계획한다
   *
   * @minItems 6
   * @maxItems 6
   */
  from_deg?: [number, number, number, number, number, number] | null;
}
/**
 * 관절 이동
 */
export interface JointPlan {
  kind: "joint";
  to: Target;
  /**
   * 빠르기 [%] (1 ~ 100). 없으면 100
   */
  speed_percent?: number | null;
  /**
   * 가속 몫 [%] (1 ~ 100). 없으면 빠르기와 같다
   */
  accel_percent?: number | null;
}
/**
 * 직선 이동
 */
export interface LinePlan {
  kind: "line";
  to: Target;
  /**
   * 끝점의 빠르기 [mm/s]. 없으면 로봇 설정의 값
   */
  speed_mm_s?: number | null;
  /**
   * 지킴이: 계획 실행에서 직선 이동의 지킴이처럼 건다 (0050의 9). 로봇 모듈이 버스의 지킴이 있는 직선을 장면과
   * 견준 뒤 실행한다
   */
  guard?: Guard | null;
}
/**
 * 경유 자세 묶음: 관절 이동을 차례로 잇는다. `blend_mm`이 0이면 경유 자세마다 서고, 0보다 크면 모서리에서 앞뒤
 * 이동을 겹쳐 서지 않고 지난다 (끝 자세에서만 선다)
 */
export interface WaypointsPlan {
  kind: "waypoints";
  /**
   * 경유 자세와 끝 자세 [°]
   */
  q_deg: [number, number, number, number, number, number][];
  /**
   * 빠르기 [%] (1 ~ 100). 없으면 100
   */
  speed_percent?: number | null;
  /**
   * 가속 몫 [%] (1 ~ 100). 없으면 빠르기와 같다
   */
  accel_percent?: number | null;
  /**
   * 모서리에서 겹치는 거리 [mm] (0 ~ 100, 0033의 블렌드): 안쪽 경유 자세마다 뒤 관절 이동을 앞 이동이 끝나기
   * 전에 시작해 더하고, 꺾인 길에서 팔이 벗어나는 양이 이 값 안인 가장 긴 겹침을 쓴다. 이웃한 토막 길이의 절반으로
   * 줄이고, 겹친 자리에서 관절 한계를 넘으면 겹침을 줄이며 맞는 겹침이 없으면 그 경유 자세에서 선다. 없으면 0
   */
  blend_mm?: number | null;
}
/**
 * 계획 실행: 계획만 받기로 받은 계획을 줄에 세운다. 끝은 이동처럼 이벤트로 온다. 계획한 뒤 출발 자세(줄의 끝,
 * 줄이 비었으면 지금 자세)가 바뀌었거나 다른 손님의 계획이면 받지 않는다. 한 번 세운 계획은 다시 세우지 않는다
 */
export interface RunPlanMsg {
  type: "run_plan";
  body: RunPlan;
}
/**
 * 계획 실행.
 */
export interface RunPlan {
  /**
   * 계획만 받기의 답에 온 계획 번호
   */
  plan: number;
}
/**
 * 응용 자세 넣기·고치기 (0050의 6): 응용 자세 파일(컨트롤러 파이의 설정 폴더)에 둔다. 움직이지 않지만 조종권을
 * 쥔 손님만 한다 (응용 쪽은 로봇 모듈이 제 이름 공간인지 본다). 공통 자세와 준비 자세는 바꾸지 않고, 소프트
 * 한계 밖은 받지 않는다. 답의 결과(poses)에 둔 자세 하나가 오고, 응용 자세 바뀜 이벤트가 온다
 */
export interface PoseSetMsg {
  type: "pose_set";
  body: PoseSet;
}
/**
 * 응용 자세 넣기·고치기 (docs/decisions/0050-application-path.md의 6).
 */
export interface PoseSet {
  /**
   * 이름: `<응용>/<자세>` (예: `jenga/대기`, `jenga/쌓기/05/+1`). 응용 이름은 `/`를 쓰지 않으므로(소문자, 숫자,
   * `-`, `_`) 첫 `/` 앞이 응용이고, 자세는 `/`로 나눈 여러 마디여도 된다. 빈 마디(앞뒤의 `/`, `//`)와 앞뒤가
   * 빈칸인 마디는 받지 않는다. 128자까지
   */
  name: string;
  /**
   * 관절 각 [°] (관절 각 보정이 든 실제 관절 각). 없으면 지금 자세 (토크가 켜졌으면 실행 루프의 목표, 꺼졌으면
   * 서보가 읽은 각)
   *
   * @minItems 6
   * @maxItems 6
   */
  q_deg?: [number, number, number, number, number, number] | null;
}
/**
 * 응용 자세 지우기: 조종권을 쥔 손님만 한다
 */
export interface PoseDeleteMsg {
  type: "pose_delete";
  body: PoseName;
}
/**
 * 자세 이름 하나.
 */
export interface PoseName {
  /**
   * 이름: 응용 자세는 `<응용>/<자세>` (첫 `/` 앞이 응용, 자세는 여러 마디여도 된다)
   */
  name: string;
}
/**
 * 자세 목록: 답의 결과(poses)에 공통 자세와 응용 자세가 이름 차례로 온다. 움직이지 않으므로 조종권 없이 받는다
 */
export interface PoseListMsg {
  type: "pose_list";
  body: PoseList;
}
/**
 * 자세 목록 묻기.
 */
export interface PoseList {
  /**
   * 이 응용의 자세만. 없으면 공통 자세와 모든 응용 자세
   */
  app?: string | null;
}
/**
 * 사람 확인 잠금 걸기 (0050의 7): 걸린 동안 응용 쪽의 이동, 계획, 그리퍼, 일어나기와 쉬러 가기, 이어서를 받지
 * 않는다 (답 `locked`). 걸 때 응용의 움직임은 서고 줄을 버린다. 팔은 토크를 켠 채 버틴다. 사람 쪽은 그대로 된다.
 * 움직임을 막기만 해서 누구나 조종권 없이 건다. 이미 걸려 있으면 그대로 두고 받는다. 사람 쪽 신호(게임패드 A
 * 1초, 잠금 풀기, 버스의 사람 확인)로만 풀린다
 */
export interface LockMsg {
  type: "lock";
  body: Lock;
}
/**
 * 사람 확인 잠금 걸기 (docs/decisions/0050-application-path.md의 7). 컨트롤러 API와 버스가 같이 쓴다.
 */
export interface Lock {
  /**
   * 거는 까닭 (사람이 읽는 글: "사람 차례", "블록 채우기"). 펜던트와 화면에 보인다
   */
  reason: string;
}
/**
 * 사람 확인 잠금 풀기: 사람 쪽(펜던트의 확인, 명령 줄 도구)만 한다. 잠금이 걸려 있고, 팔이 서 있고, 건 지 1초가
 * 지났을 때만 푼다
 */
export interface UnlockMsg {
  type: "unlock";
}
/**
 * 사람 확인 넘기기 (0050의 7): 로봇 모듈만 보낸다. 버스의 사람 확인 키(백엔드만 쓴다)를 받았을 때 그 이름 그대로
 * 넘긴다. 푸는 조건은 잠금 풀기와 같다
 */
export interface RelayConfirmMsg {
  type: "relay_confirm";
  body: Confirm;
}
/**
 * 사람 확인 (0050의 7): 버스의 사람 확인 키에 실리고, 로봇 모듈이 컨트롤러에 그대로 넘긴다.
 */
export interface Confirm {
  /**
   * 사람이 누른 곳 (사람이 읽는 이름: "젠가 화면"). 기록과 잠금이 풀린 이벤트에 남는다
   */
  by: string;
}
/**
 * 든 짐 알리기 (0050의 8): 쥔 물건의 무게를 관절 각 보정의 버팀 토크와 토크 띠에 넣는다. 짐이 없으면 지운다.
 * 조종권을 쥔 손님만 한다. 토크가 켜졌으면 팔이 서 있을 때만 받는다: 실제 관절 각은 그대로 두고 서보 목표를
 * 다시 셈한다 (짐에 처지는 몫을 메운다). 꺼짐에서는 두었다가 일어날 때 넣는다
 */
export interface SetPayloadMsg {
  type: "set_payload";
  body: SetPayload;
}
/**
 * 든 짐 알리기.
 */
export interface SetPayload {
  /**
   * 든 짐. 없으면 지운다 (쥔 것을 내려놓았다)
   */
  payload?: Payload | null;
}
/**
 * 든 짐 (0050의 8): 손가락이 쥔 물건의 무게와 무게 중심. 관절 각 보정의 버팀 토크(처짐을 메우는 몫)와 정밀하게
 * 서는 자세의 토크 띠에 든다.
 */
export interface Payload {
  /**
   * 무게 [g]: 0보다 크고 팔의 설계 가반하중(100 g, 설계 코드 `studies/skeleton.py`의 `PAYLOAD`) 이하
   */
  mass_g: number;
  /**
   * 무게 중심 [mm]: 링크 6 좌표계(J6 플랜지)에서 본 자리. 500 mm 안
   *
   * @minItems 3
   * @maxItems 3
   */
  center_mm: [number, number, number];
}
/**
 * 명령의 답: 봉투의 `id`가 명령의 번호다
 */
export interface ReplyMsg {
  type: "reply";
  body: Reply;
}
/**
 * 명령의 답.
 */
export interface Reply {
  code: ReplyCode;
  /**
   * 안 된 까닭 (사람이 읽는 글)
   */
  detail?: string | null;
  /**
   * 결과가 있는 명령의 결과
   */
  result?: Answer | null;
}
/**
 * 인사의 답
 */
export interface Welcome {
  kind: "welcome";
  /**
   * 컨트롤러가 쓰는 API 판
   */
  api_version: string;
  /**
   * 이 연결의 번호 (이벤트와 조종권 주인에 보인다)
   */
  session: number;
  /**
   * 셀 안에서 이 로봇을 부르는 이름 (설치 설정). 버스 키에도 쓴다 (0046의 2의 셀)
   */
  robot: string;
  /**
   * 단 도구의 이름 (설치 설정)
   */
  tool: string;
  /**
   * 컨트롤러 프로그램과 커밋 (기록에 남긴다)
   */
  controller: string;
  /**
   * 서보 자리에 붙은 것
   */
  backend: "real" | "sim";
  /**
   * 로봇 모델(설계 값, 보정 결과, 단 도구)의 지문: 관절 원점, 플랜지, 도구 끝점 [m]을 JSON 배열로 쓴 글의
   * SHA-256 앞 8자리. 상태의 링크 자리와 끝점은 이 모델로 계산한다
   */
  kinematics_hash: string;
  /**
   * 부딪힘 검사 형상의 지문: `data/collision/`의 파일(자리와 내용, 줄바꿈은 LF)의 SHA-256 앞 8자리
   */
  collision_hash: string;
  /**
   * 설치 설정의 지문: 줄바꿈을 LF로 맞춘 글의 SHA-256 앞 8자리 (0047의 7)
   */
  installation_hash: string;
  /**
   * 관절 각 보정의 지문 (0049의 5): 보정 결과 파일과 무게 모형의 지문. 보정을 껐으면 `none`
   */
  calibration_hash: string;
  base: Pose;
  /**
   * 이름 붙은 자세: 로봇 설정의 공통 자세(`rest`, `rest_above`, `home`), 설치 설정에 준비 자세가 있으면
   * `ready`. 응용 자세는 바뀌므로 자세 목록으로 묻고 응용 자세 바뀜 이벤트로 안다
   */
  poses: string[];
  limits: Limits;
  geometry: Geometry;
  /**
   * 화면이 볼 카메라 (설치 설정, 0048의 5): 카메라 파이가 미리보기를 직접 낸다 (0044의 5)
   */
  cameras: CameraInfo[];
}
/**
 * 셀 좌표계에서 본 베이스 자세 (설치 설정의 `[base]`): 셀 좌표계의 자세를 이 컨트롤러의 베이스 좌표계로
 * 바꾼다 (0050의 3)
 */
export interface Pose {
  /**
   * 자리 [mm]
   *
   * @minItems 3
   * @maxItems 3
   */
  xyz_mm: [number, number, number];
  /**
   * 방향: 단위 사원수 (x, y, z, w)
   *
   * @minItems 4
   * @maxItems 4
   */
  quat_xyzw: [number, number, number, number];
}
/**
 * 한계와 단의 값: 화면이 색과 조그 단의 값을 그린다 (로봇 설정, 0048의 8)
 */
export interface Limits {
  /**
   * 서보 온도가 이 이상이면 알린다 [°C]
   */
  temp_warn_c: number;
  /**
   * 서보 온도가 이 이상이면 서서 식힌다 [°C] (보호 정지)
   */
  temp_rest_c: number;
  /**
   * 서보 전압이 이보다 낮으면 알린다 [V]
   */
  voltage_warn_v: number;
  jog_speeds: JogSpeeds;
  jog_steps: JogSteps;
  /**
   * 그리퍼를 다 벌린 열림 폭 [mm] (닫으면 0). 그리퍼가 없는 도구면 없다
   */
  gripper_max_width_mm?: number | null;
}
/**
 * 이동(연속 조그)의 빠르기 단마다 값
 */
export interface JogSpeeds {
  slow: SpeedLevel;
  normal: SpeedLevel;
  fast: SpeedLevel;
}
/**
 * 이동의 빠르기 단 하나.
 */
export interface SpeedLevel {
  /**
   * 직교 조그의 옮기기 [mm/s]
   */
  linear_mm_s: number;
  /**
   * 직교 조그의 돌리기 [°/s]
   */
  rotation_deg_s: number;
  /**
   * 관절 조그 [°/s]
   */
  joint_deg_s: number;
}
/**
 * 정밀(걸음 조그)의 걸음 단마다 값
 */
export interface JogSteps {
  small: StepLevel;
  medium: StepLevel;
  large: StepLevel;
}
/**
 * 정밀의 걸음 단 하나: 한 걸음의 크기.
 */
export interface StepLevel {
  /**
   * 직교 조그의 옮기기 [mm]
   */
  linear_mm: number;
  /**
   * 직교 조그의 돌리기 [°]
   */
  rotation_deg: number;
  /**
   * 관절 조그 [°]
   */
  joint_deg: number;
}
/**
 * 3D에 그릴 로봇과 설치의 생김새: 관절 축, 직교 조그의 쪽, 안전 평면 (0048의 5)
 */
export interface Geometry {
  /**
   * 관절 J1 ~ J6의 축: 그 관절이 돌리는 링크(J1이면 링크 1)의 좌표계에서 본 단위 벡터. 링크는 제 원점(상태의
   * 링크 자리)을 지나는 이 축 둘레로 돌고, 관절 각이 커지는 쪽이 오른손 법칙의 쪽이다
   *
   * @minItems 6
   * @maxItems 6
   */
  joint_axes: [
    [number, number, number],
    [number, number, number],
    [number, number, number],
    [number, number, number],
    [number, number, number],
    [number, number, number]
  ];
  /**
   * 직교 조그의 베이스 기준 쪽: 오른쪽, 멀리, 위의 단위 벡터 (베이스 좌표계). 사람이 서는 쪽(설치 설정)에서
   * 나온다: 사람은 멀리의 반대쪽에 서서 멀리를 본다. 조그의 축 1 ~ 3은 이 쪽으로 옮기고, 축 4 ~ 6은 이 축 둘레로
   * 끝점을 둔 채 돌린다. 도구 기준은 상태의 조그(`tool_axes`)에 있다
   *
   * @minItems 3
   * @maxItems 3
   */
  jog_base_axes: [[number, number, number], [number, number, number], [number, number, number]];
  /**
   * 안전 평면 (설치 설정): 3D에 보이기만 한다
   */
  planes: SafetyPlane[];
}
/**
 * 안전 평면 하나 (베이스 좌표계): 팔과 도구는 `normal · x ≥ offset_mm` 쪽에 있다.
 */
export interface SafetyPlane {
  /**
   * 이름 ("책상", "벽")
   */
  name: string;
  /**
   * 팔이 있는 쪽을 보는 단위 벡터
   *
   * @minItems 3
   * @maxItems 3
   */
  normal: [number, number, number];
  /**
   * [mm]
   */
  offset_mm: number;
}
/**
 * 화면이 볼 카메라 하나 (설치 설정, 인사의 답에 실린다).
 */
export interface CameraInfo {
  /**
   * 화면에 보일 이름 ("손목", "셀")
   */
  name: string;
  /**
   * 단 자리
   */
  kind: "wrist" | "cell";
  /**
   * 미리보기를 내는 카메라 파이의 이름 (`hori2`): 화면은 제 주소의 앞 이름만 바꿔 `wss://<host>.<같은 뒤>/preview`로
   * 붙는다
   */
  host: string;
  /**
   * 미리보기 주소를 따로 줄 때 (시험, 개발): 있으면 `host`보다 먼저 쓴다
   */
  url?: string | null;
}
/**
 * 계획만 받기의 답
 */
export interface PlanResult {
  kind: "plan";
  /**
   * 계획 번호: 계획 실행에 준다. 시작 자세를 준 계획은 들지 않아 0이다 (실행할 수 없다)
   */
  plan: number;
  /**
   * 계획한 출발 자세 [°]
   *
   * @minItems 6
   * @maxItems 6
   */
  start_deg: [number, number, number, number, number, number];
  /**
   * 서는 자세 [°]: 경유 자세와 끝 자세 (정밀하게 서기면 다가가는 자리가 든다. 직선 이동은 끝 자세만)
   */
  waypoints_deg: [number, number, number, number, number, number][];
  /**
   * 길을 관절 공간의 곧은 토막으로 나눈 자세 [°]: 출발 자세부터 끝 자세까지. 이웃한 둘 사이를 곧게 보면 길을
   * 다 본다 (관절 이동은 다리 끝, 직선 이동은 관절이 2°쯤 갈 때마다). 로봇 모듈이 장면의 물체와 견준다
   */
  path_deg: [number, number, number, number, number, number][];
  /**
   * 길의 시간 [s] (속도 비율 100%에서)
   */
  duration_s: number;
  /**
   * 로봇 자신·책상·벽에서 길에 가장 가까웠던 것 (사람이 읽는 글)
   */
  nearest: string;
  /**
   * 정밀하게 서는 끝 자세의 버팀 토크가 든 띠 (없으면 빈 목록)
   */
  bands: TorqueBand[];
}
/**
 * 정밀하게 서는 자세의 버팀 토크가 든 띠 (0049의 운용 규칙): 게임은 이 자세를 피해 다른 자세를 고를 수 있다.
 */
export interface TorqueBand {
  /**
   * 관절 (J3은 헌팅, J2는 위로·아래로 다르게 선다)
   */
  joint: number;
  /**
   * 그 자세의 버팀 토크 [mN·m] (설계 무게 모형과 든 짐)
   */
  torque_mnm: number;
  /**
   * 띠 [mN·m]: 이 사이다
   *
   * @minItems 2
   * @maxItems 2
   */
  band_mnm: [number, number];
  /**
   * 사람이 읽는 글
   */
  detail: string;
}
/**
 * 로봇 모델 받기의 답
 */
export interface RobotModel {
  kind: "robot_model";
  /**
   * 로봇 모델 파일의 값 (`crates/collision`의 `RobotFile`: 기구학과 지문, 관절 한계, 관절마다 이동 한계,
   * 이름 붙은 자세, 부딪힘 검사의 기준, 관절 각 보정). 길이는 m, 각은 rad, 여유와 평면은 mm다. 모양은 그 파일이 정하고
   * 기구학 지문(`kinematics_hash`)으로 인사의 값과 견준다
   */
  model: {
    [k: string]: unknown;
  };
}
/**
 * 자세 목록의 답, 응용 자세 넣기의 답 (둔 자세 하나)
 */
export interface PosesResult {
  kind: "poses";
  /**
   * 이름 차례
   */
  poses: NamedPose[];
}
/**
 * 이름 붙은 자세 하나.
 */
export interface NamedPose {
  /**
   * 이름: 공통 자세는 `rest`처럼, 응용 자세는 `<응용>/<자세>`
   */
  name: string;
  /**
   * 관절 각 [°]
   *
   * @minItems 6
   * @maxItems 6
   */
  q_deg: [number, number, number, number, number, number];
  /**
   * 공통 자세(로봇 설정과 설치 설정)라 읽기만 한다
   */
  common: boolean;
  /**
   * 넣거나 고친 쪽 (사람이 읽는 이름). 공통 자세는 없다
   */
  by?: string | null;
  /**
   * 넣거나 고친 때 [ms] (유닉스 시각). 공통 자세는 없다
   */
  at_ms?: number | null;
  /**
   * 넣을 때의 관절 각 보정 지문. 공통 자세는 없다
   */
  calibration_hash?: string | null;
}
/**
 * 상태: 고른 주기로 민다. 밀리면 묵은 것을 버리고 가장 새것만 보낸다
 */
export interface StateMsg {
  type: "state";
  body: State;
}
/**
 * 팔 상태.
 */
export interface State {
  /**
   * 켜고 끄는 흐름의 자리
   */
  phase: "off" | "waking" | "ready" | "resting" | "shutting_down";
  /**
   * 안전 상태
   */
  safety: "normal" | "stopped" | "fault";
  /**
   * 움직임
   */
  motion: "still" | "moving" | "paused" | "stopping" | "jogging";
  mode: Mode;
  /**
   * 조종권을 쥔 손님. 아무도 쥐지 않았으면 없다
   */
  control?: Client | null;
  /**
   * 허용을 쥔 쪽: 조종권을 쥔 손님이 허용을 누르고 있으면(게임패드는 LT) 그 손님이다 (0048의 2)
   */
  enable?: Client | null;
  /**
   * 속도 비율 [%]
   */
  speed_percent: number;
  /**
   * 지금 도는 명령 (이동, 그리퍼)
   */
  running?: CommandRef | null;
  /**
   * 줄에서 기다리는 명령 수
   */
  queued: number;
  /**
   * 관절 각 [°]: 토크가 켜진 동안은 서보가 읽은 각에 관절 각 보정(0049의 5)을 넣은 실제 관절 각이고, 꺼졌을
   * 때는 서보가 읽은 각 그대로다 (보정 전). 카메라 자세를 셈할 때 보정을 다시 넣지 않는다. 읽지 못한 관절은
   * null이다 (서보 전원이 꺼졌을 때 등)
   *
   * @minItems 6
   * @maxItems 6
   */
  q_deg: [number | null, number | null, number | null, number | null, number | null, number | null];
  /**
   * 관절 목표 [°]: 실행 루프가 따르는 값. 토크가 꺼져 있으면 없다
   *
   * @minItems 6
   * @maxItems 6
   */
  target_deg?: [number, number, number, number, number, number] | null;
  /**
   * 서보 부하 [%]: 부호가 있다. 읽지 못한 서보는 null이다 (아래 셋도 같다)
   *
   * @minItems 6
   * @maxItems 6
   */
  load_percent: [
    number | null,
    number | null,
    number | null,
    number | null,
    number | null,
    number | null
  ];
  /**
   * 서보 온도 [°C]: 컨트롤러가 판단에 쓰는 값이다 (최근에 읽은 값의 가운데 값, 0032의 온도. 서보 온도는 한두
   * 번씩 튀어 읽힌다). 읽은 값 그대로는 기록에 남는다
   *
   * @minItems 6
   * @maxItems 6
   */
  temp_c: [
    number | null,
    number | null,
    number | null,
    number | null,
    number | null,
    number | null
  ];
  /**
   * 서보 전압 [V]
   *
   * @minItems 6
   * @maxItems 6
   */
  voltage_v: [
    number | null,
    number | null,
    number | null,
    number | null,
    number | null,
    number | null
  ];
  /**
   * 서보 오류 비트 (서보의 상태 칸, 0이면 없다)
   *
   * @minItems 6
   * @maxItems 6
   */
  servo_errors: [
    number | null,
    number | null,
    number | null,
    number | null,
    number | null,
    number | null
  ];
  heat: Heat;
  /**
   * 끝점 자세 (단 도구의 끝점). 여섯 관절을 다 읽었을 때만 있다 (링크와 플랜지도 같다)
   */
  tcp?: Pose1 | null;
  /**
   * J1 ~ J6 링크 좌표계의 자세 (보정이 든 로봇 모델로 계산한다)
   *
   * @minItems 6
   * @maxItems 6
   */
  links?: [Pose1, Pose1, Pose1, Pose1, Pose1, Pose1] | null;
  /**
   * 플랜지 자세
   */
  flange?: Pose1 | null;
  /**
   * 그리퍼. 없으면 없다
   */
  gripper?: GripperState | null;
  jog: JogStatus;
  /**
   * 단 도구의 이름 (설치 설정)
   */
  tool: string;
  /**
   * 까닭: 팔이 섰거나, 받지 않았거나, 기다리는 까닭 (0048의 3의 까닭 카드). 없으면 없다
   */
  reason?: Reason | null;
  /**
   * 링크 자리와 끝점을 계산한 로봇 모델의 지문 (인사의 답과 같다)
   */
  kinematics_hash: string;
  records: RecordsStatus;
  /**
   * 살필 것: 켰을 때 꺼짐 화면이 한 줄씩 보인다 (0048의 6). 없으면 빈 목록이다
   */
  notices: Notice[];
  /**
   * 사람 확인 잠금 (0046의 8, 0050의 7): 걸려 있을 때만 있다
   */
  lock?: LockState | null;
  /**
   * 든 짐 (0050의 8): 알린 것이 있을 때만 있다
   */
  payload?: Payload | null;
}
/**
 * 손님 하나: 조종권 주인이나 명령을 보낸 쪽.
 */
export interface Client {
  kind: ClientKind;
  /**
   * 사람이 읽는 이름 (인사에서 준 이름)
   */
  name: string;
  /**
   * 연결 번호. 컨트롤러 안의 손님(게임패드, 순서 파일)은 없다
   */
  session?: number | null;
}
/**
 * 명령 하나를 가리킨다: 보낸 연결과 그 명령의 번호 (이벤트가 어느 손님의 어느 명령인지 알린다).
 */
export interface CommandRef {
  /**
   * 연결 번호 (인사의 답에 온다)
   */
  session: number;
  /**
   * 명령 번호 (봉투의 `id`)
   */
  id: number;
}
/**
 * 열: 서보 온도로 본 팔의 상태와 가장 뜨거운 관절 (0032의 온도)
 */
export interface Heat {
  state: HeatState;
  /**
   * 가장 뜨거운 관절의 번호 (1 ~ 6, 그리퍼는 7). 읽은 서보가 없으면 없다
   */
  hottest?: number | null;
}
/**
 * 자세: 베이스 좌표계에서 본 자리와 방향.
 */
export interface Pose1 {
  /**
   * 자리 [mm]
   *
   * @minItems 3
   * @maxItems 3
   */
  xyz_mm: [number, number, number];
  /**
   * 방향: 단위 사원수 (x, y, z, w)
   *
   * @minItems 4
   * @maxItems 4
   */
  quat_xyzw: [number, number, number, number];
}
/**
 * 그리퍼 상태.
 */
export interface GripperState {
  /**
   * 열림 폭 [mm]
   */
  width_mm: number;
  /**
   * 가려는 폭 [mm]
   */
  target_mm: number;
  grip: Grip;
  /**
   * 서보 부하 [%]. 읽지 못했으면 없다 (온도도 같다)
   */
  load_percent?: number | null;
  /**
   * 서보 온도 [°C]: 판단 값이다 (상태의 `temp_c`와 같다)
   */
  temp_c?: number | null;
  /**
   * 잡고 있는 것: 잡았을 때만 있다 (0050의 8)
   */
  held?: HeldGrip | null;
}
/**
 * 잡고 있는 것 (0050의 8): 잡은 쪽과 폭. 쥔 것 풀기는 잡은 쪽의 반대로 간다.
 */
export interface HeldGrip {
  /**
   * 벌려 잡았다 (홈에 손가락을 넣고 벌렸다). 거짓이면 닫아 잡았다
   */
  outward: boolean;
  /**
   * 잡은 폭 [mm]
   */
  width_mm: number;
}
/**
 * 조그 상태
 */
export interface JogStatus {
  kind: JogKind;
  frame: JogFrame;
  mode: JogMode;
  /**
   * 이동의 빠르기 단
   */
  speed: "slow" | "normal" | "fast";
  /**
   * 정밀의 걸음 단
   */
  step: "small" | "medium" | "large";
  /**
   * 지금 조그 입력 (축마다 -1 ~ 1, 축은 조그 명령과 같다). 조그 중이 아니면 없다
   *
   * @minItems 6
   * @maxItems 6
   */
  input?: [number, number, number, number, number, number] | null;
  /**
   * 섰거나 받지 않은 까닭 (사람이 읽는 글)
   */
  note?: string | null;
  /**
   * 가장 가까운 짝: 조그 중에 부딪힘 지킴이가 느려지기 시작하는 창 안에 든 짝이 있을 때만 있다 (0048의 4)
   */
  near?: Near | null;
  /**
   * 직교 조그의 도구 기준 쪽: 지금 도구 자세에서 오른쪽, 멀리, 위의 단위 벡터 (베이스 좌표계. 축의 뜻은 인사의
   * `jog_base_axes`와 같다). 끝점을 모르면(관절을 다 읽지 못했으면) 없다
   *
   * @minItems 3
   * @maxItems 3
   */
  tool_axes?: [[number, number, number], [number, number, number], [number, number, number]] | null;
}
/**
 * 조그 중 가장 가까운 짝 (0043의 5, 0048의 4): 화면이 "그리퍼 ↔ 책상 24 mm"처럼 보인다.
 */
export interface Near {
  /**
   * 팔의 부품 이름 (부딪힘 검사의 이름: "<묶음>/<부품>")
   */
  part: string;
  /**
   * 짝: 다른 부품 이름이나 안전 평면 이름 ("책상", "벽")
   */
  other: string;
  /**
   * 거리 [mm]
   */
  distance_mm: number;
  /**
   * 조그 빠르기에 곱하는 몫 (0 ~ 1): 다가가며 느려지면 1보다 작다
   */
  scale: number;
  /**
   * 가장 가까운 두 점 (베이스 좌표계 [mm]): 팔의 부품 위, 짝 위 (안전 평면이면 평면 위). 3D가 둘을 잇는다.
   * 겹쳤으면 없다
   *
   * @minItems 2
   * @maxItems 2
   */
  points_mm?: [[number, number, number], [number, number, number]] | null;
}
/**
 * 까닭 하나 (0048의 3): 화면의 까닭 카드가 보인다. 상태에 실려 와서 새로 고치거나 다른 기기로 열어도 같은 카드가
 * 뜬다. 그 일이 풀리면 빠지고(확인, 이어서, 서보가 다시 답함, 다음 명령), 손님이 한 일은 10초 뒤 빠진다.
 */
export interface Reason {
  kind: ReasonKind;
  /**
   * 사람이 읽는 글: 무슨 일인지와 할 일. 입력 장치의 이름은 쓰지 않는다 ("LT" 대신 "허용"). 거리와 온도 같은
   * 숫자도 여기에 든다
   */
  detail: string;
  /**
   * 관절 번호 (1 ~ 6, 그리퍼는 7). 팔 전체의 일이면 없다
   */
  joint?: number | null;
  /**
   * 그 일을 한 손님 (정지를 누른 쪽, 조종권을 가져간 쪽, 허용을 놓은 쪽). 컨트롤러가 스스로 한 일이면 없다
   */
  by?: Client | null;
  /**
   * 생긴 때 [ms]: 봉투의 `t`와 같은 시계 (실물은 유닉스 시각, 시뮬레이션은 시뮬레이션 시각)
   */
  at_ms: number;
}
/**
 * 기록: 남기는지, 남은 공간, 올리기 (0048의 8)
 */
export interface RecordsStatus {
  /**
   * 기록 파일을 쓰고 있다
   */
  recording: boolean;
  /**
   * 쓰지 않는 까닭 (시계를 기다린다, 남은 공간이 모자라다, 쓰지 못했다). 쓰고 있으면 없다
   */
  note?: string | null;
  /**
   * 이 서비스의 기록 폴더: 기록의 뿌리(`records/`) 아래 경로 (예: `controller/2026-12-01_093012_serve-hori1`).
   * 아직 열지 않았으면 없다
   */
  folder?: string | null;
  /**
   * 기록 폴더가 있는 파일 시스템의 남은 공간 [GB] (10^9 바이트). 가끔 다시 잰다. 재지 못하면 없다
   */
  free_gb?: number | null;
  /**
   * 시계가 시각 서버에 맞았다. 모르면 없다 (리눅스가 아니다)
   */
  clock_synced?: boolean | null;
  /**
   * 기록 올리기. 올리기를 보지 않으면 없다 (PC 시뮬레이션)
   */
  upload?: UploadStatus | null;
}
/**
 * 기록 올리기 (0026의 5): 업로드 유닛이 남긴 마지막 성공과, 아직 올리지 못한 기록.
 */
export interface UploadStatus {
  /**
   * 마지막으로 올린 때: 성공한 올리기를 시작한 때, 유닉스 시각 [ms]. 아직 한 번도 올리지 못했으면 없다
   */
  last_ms?: number | null;
  /**
   * 아직 올리지 못한 기록(`records/<종류>/<세션>/`) 수. 지금 쓰는 기록은 세지 않는다
   */
  unsent: number;
  /**
   * 못 올린 기록 가운데 가장 오래된 파일의 때, 유닉스 시각 [ms]. 못 올린 기록이 없으면 없다
   */
  oldest_unsent_ms?: number | null;
}
/**
 * 살필 것 하나 (0048의 6): 손볼 일이나 알아 둘 일. 그 일이 풀리면 목록에서 빠진다.
 */
export interface Notice {
  kind: NoticeKind;
  urgency: Urgency;
  /**
   * 사람이 읽는 글: 무슨 일인지와 할 일
   */
  detail: string;
  /**
   * 생긴 때: 유닉스 시각 [ms] (컨트롤러가 도는 컴퓨터의 벽시계)
   */
  since_ms: number;
}
/**
 * 사람 확인 잠금 (0050의 7): 걸려 있으면 응용 쪽의 이동, 계획, 그리퍼, 일어나기와 쉬러 가기, 이어서를 받지 않는다
 * (답 `locked`). 팔은 토크를 켠 채 버틴다. 사람 쪽 신호(게임패드 A 1초, 펜던트의 확인, 버스의 사람 확인 키)로만
 * 풀린다.
 */
export interface LockState {
  /**
   * 건 까닭 (사람이 읽는 글: 사람 차례, 블록 채우기, 사람이 끼어들었다)
   */
  reason: string;
  /**
   * 건 쪽 (사람이 읽는 이름: 응용 모듈, 또는 조종권을 가져간 사람 쪽 손님)
   */
  by: string;
  /**
   * 건 때 [ms]: 봉투의 `t`와 같은 시계
   */
  since_ms: number;
}
/**
 * 이벤트: 생기면 바로 민다
 */
export interface EventMsg {
  type: "event";
  body: Event;
}
/**
 * 이동이 끝났다
 */
export interface DoneEvent {
  kind: "done";
  command: CommandRef1;
  /**
   * 지킴이에 걸려 섰다 (지킴이 있는 직선, 0050의 9). 물러나기면 물러난 뒤에 온다
   */
  guard?: GuardTrip | null;
}
/**
 * 명령 하나를 가리킨다: 보낸 연결과 그 명령의 번호 (이벤트가 어느 손님의 어느 명령인지 알린다).
 */
export interface CommandRef1 {
  /**
   * 연결 번호 (인사의 답에 온다)
   */
  session: number;
  /**
   * 명령 번호 (봉투의 `id`)
   */
  id: number;
}
/**
 * 지킴이에 걸려 선 까닭: 끝 이벤트에 싣는다.
 */
export interface GuardTrip {
  cause: GuardCause;
  /**
   * 기준을 넘은 관절 (1 ~ 6)
   */
  joint: number;
  /**
   * 넘은 값: 부하면 [%], 뒤처짐이면 [°]
   */
  value: number;
  /**
   * 그 기준: 단위는 값과 같다
   */
  limit: number;
  /**
   * 직선을 시작한 자리에서 지킴이에 걸린 자리까지 끝점이 간 거리 [mm]
   */
  traveled_mm: number;
}
/**
 * 그리퍼가 섰다
 */
export interface GripperDoneEvent {
  kind: "gripper_done";
  command: CommandRef;
  /**
   * 막혀 섰다 (잡았다)
   */
  grasped: boolean;
  /**
   * 선 자리의 열림 폭 [mm]
   */
  width_mm: number;
}
/**
 * 명령을 끝내지 못했다 (못 잡음, 고장, 보호 정지). 줄의 남은 명령은 버렸다
 */
export interface FailedEvent {
  kind: "failed";
  command: CommandRef;
  /**
   * 사람이 읽는 까닭
   */
  detail: string;
}
/**
 * 명령을 시작하지 않고 버렸다 (정지, 줄 비우기, 앞 명령의 실패)
 */
export interface CancelledEvent {
  kind: "cancelled";
  command: CommandRef;
}
/**
 * 보호 정지: 감속해 서서 버틴다. 조종권은 컨트롤러로 돌아가고, 사람 확인 뒤에 다시 받는다
 */
export interface ProtectiveStopEvent {
  kind: "protective_stop";
  cause: StopCause;
  /**
   * 관절 번호 (1 ~ 6). 팔 전체의 일이면 없다
   */
  joint?: number | null;
  /**
   * 사람이 읽는 까닭
   */
  detail: string;
}
/**
 * 고장: 새 목표를 쓰지 않는다 (서보는 마지막 목표를 잡고 있다)
 */
export interface FaultEvent {
  kind: "fault";
  cause: FaultCause;
  /**
   * 관절 번호 (1 ~ 6, 그리퍼는 7). 팔 전체의 일이면 없다
   */
  joint?: number | null;
  /**
   * 사람이 읽는 까닭
   */
  detail: string;
}
/**
 * 멈춤: 허용을 놓거나 그 신호가 끊겨 길 위에 섰다 (줄과 흐름은 그대로다). 허용을 누른 채 이어서를 보내면 간다
 * (0048의 2)
 */
export interface PausedEvent {
  kind: "paused";
  cause: PauseCause;
  by: Client1;
  /**
   * 사람이 읽는 글
   */
  detail: string;
}
/**
 * 손님 하나: 조종권 주인이나 명령을 보낸 쪽.
 */
export interface Client1 {
  kind: ClientKind;
  /**
   * 사람이 읽는 이름 (인사에서 준 이름)
   */
  name: string;
  /**
   * 연결 번호. 컨트롤러 안의 손님(게임패드, 순서 파일)은 없다
   */
  session?: number | null;
}
/**
 * 거절: 번호 없는 입력(허용 신호, 조그, 걸음, 게임패드 버튼)을 받지 않았다. 번호가 있는 명령은 답으로 알린다
 */
export interface RefusedEvent {
  kind: "refused";
  by: Client2;
  /**
   * 받지 않은 입력 (사람이 읽는 이름: "조그", "걸음", "허용", "일어나기" 등)
   */
  input: string;
  /**
   * 받지 않은 까닭
   */
  detail: string;
}
/**
 * 손님 하나: 조종권 주인이나 명령을 보낸 쪽.
 */
export interface Client2 {
  kind: ClientKind;
  /**
   * 사람이 읽는 이름 (인사에서 준 이름)
   */
  name: string;
  /**
   * 연결 번호. 컨트롤러 안의 손님(게임패드, 순서 파일)은 없다
   */
  session?: number | null;
}
/**
 * 적어 둠: 지금 자세를 기록에 남겼다 (펜던트의 "지금 자세 적어 두기", 0048의 4). 이 값을 설치 설정 파일의
 * 자세에 옮겨 적는다
 */
export interface NotedEvent {
  kind: "noted";
  by: Client3;
  /**
   * 관절 각 [°]: 토크가 켜졌으면 실행 루프가 따르는 목표(설치 설정의 자세와 같은 값), 꺼졌으면 서보가 읽은 각
   *
   * @minItems 6
   * @maxItems 6
   */
  q_deg: [number, number, number, number, number, number];
  tcp: Pose2;
}
/**
 * 손님 하나: 조종권 주인이나 명령을 보낸 쪽.
 */
export interface Client3 {
  kind: ClientKind;
  /**
   * 사람이 읽는 이름 (인사에서 준 이름)
   */
  name: string;
  /**
   * 연결 번호. 컨트롤러 안의 손님(게임패드, 순서 파일)은 없다
   */
  session?: number | null;
}
/**
 * 자세: 베이스 좌표계에서 본 자리와 방향.
 */
export interface Pose2 {
  /**
   * 자리 [mm]
   *
   * @minItems 3
   * @maxItems 3
   */
  xyz_mm: [number, number, number];
  /**
   * 방향: 단위 사원수 (x, y, z, w)
   *
   * @minItems 4
   * @maxItems 4
   */
  quat_xyzw: [number, number, number, number];
}
/**
 * 사람 확인으로 준비로 돌아왔다
 */
export interface RecoveredEvent {
  kind: "recovered";
  by: Client4;
}
/**
 * 손님 하나: 조종권 주인이나 명령을 보낸 쪽.
 */
export interface Client4 {
  kind: ClientKind;
  /**
   * 사람이 읽는 이름 (인사에서 준 이름)
   */
  name: string;
  /**
   * 연결 번호. 컨트롤러 안의 손님(게임패드, 순서 파일)은 없다
   */
  session?: number | null;
}
/**
 * 조종권이 바뀌었다
 */
export interface ControlChangedEvent {
  kind: "control_changed";
  /**
   * 새 주인. 아무도 쥐지 않으면 없다
   */
  owner?: Client | null;
}
/**
 * 모드가 바뀌었다
 */
export interface ModeChangedEvent {
  kind: "mode_changed";
  mode: Mode;
}
/**
 * 켜고 끄는 흐름이 바뀌었다
 */
export interface PhaseChangedEvent {
  kind: "phase_changed";
  phase: Phase;
  /**
   * 사람이 읽는 까닭 (일어나지 못한 까닭 등)
   */
  detail?: string | null;
}
/**
 * 알림: 서보 온도나 전압이 알림 기준을 넘었다
 */
export interface WarningEvent {
  kind: "warning";
  cause: WarningCause;
  /**
   * 관절 번호 (1 ~ 6, 그리퍼는 7). 팔 전체의 일이면 없다
   */
  joint?: number | null;
  /**
   * 사람이 읽는 글
   */
  detail: string;
}
/**
 * 꺼도 된다 (끄기의 끝, 0047의 2): 팔은 쉬는 자세에서 토크가 꺼졌고 기록을 닫았다. 컨트롤러는 이 뒤에 연결을
 * 닫고 컴퓨터를 끈다. 사람은 서보 전원의 + 플러그를 빼고 멀티탭을 끈다 (0026의 7). 컴퓨터를 끄지 않는
 * 시뮬레이션에서는 오지 않는다
 */
export interface PowerOffEvent {
  kind: "power_off";
  /**
   * 남은 기록을 다 올렸다. 못 올린 기록은 다음에 켤 때 올린다
   */
  uploaded: boolean;
  /**
   * 아직 올리지 못한 기록 수 (다 올렸으면 0). 올리기를 보지 않으면 없다
   */
  unsent?: number | null;
  /**
   * 카메라 파이마다 끈 결과 (0026의 7). 끄지 않는 컨트롤러면 비었다
   */
  cameras?: CameraOffResult[];
  /**
   * 사람이 읽는 글
   */
  detail: string;
}
/**
 * 끄기에서 카메라 파이 하나를 끈 결과.
 */
export interface CameraOffResult {
  /**
   * 카메라 파이 (`hori2.local`)
   */
  host: string;
  result: CameraOff;
}
/**
 * 사람 확인 잠금이 걸렸다 (0050의 7): 응용이 걸었거나, 사람 쪽이 응용에게서 조종권을 가져갔다
 */
export interface LockedEvent {
  kind: "locked";
  /**
   * 건 까닭 (사람이 읽는 글)
   */
  reason: string;
  /**
   * 건 쪽 (사람이 읽는 이름)
   */
  by: string;
}
/**
 * 사람 확인 잠금이 풀렸다: 게임패드, 펜던트, 버스의 사람 확인 키 가운데 하나로
 */
export interface UnlockedEvent {
  kind: "unlocked";
  by: Client5;
  /**
   * 사람이 누른 곳: 버스의 사람 확인 키면 그 키에 실린 이름 ("젠가 화면")
   */
  via?: string | null;
}
/**
 * 손님 하나: 조종권 주인이나 명령을 보낸 쪽.
 */
export interface Client5 {
  kind: ClientKind;
  /**
   * 사람이 읽는 이름 (인사에서 준 이름)
   */
  name: string;
  /**
   * 연결 번호. 컨트롤러 안의 손님(게임패드, 순서 파일)은 없다
   */
  session?: number | null;
}
/**
 * 응용 자세가 바뀌었다 (0050의 6): 넣기, 고치기, 지우기
 */
export interface PoseChangedEvent {
  kind: "pose_changed";
  /**
   * 자세 이름 (`<응용>/<자세>`)
   */
  name: string;
  /**
   * 지웠다
   */
  deleted: boolean;
  by: Client6;
}
/**
 * 손님 하나: 조종권 주인이나 명령을 보낸 쪽.
 */
export interface Client6 {
  kind: ClientKind;
  /**
   * 사람이 읽는 이름 (인사에서 준 이름)
   */
  name: string;
  /**
   * 연결 번호. 컨트롤러 안의 손님(게임패드, 순서 파일)은 없다
   */
  session?: number | null;
}
/**
 * 장 하나의 머리: 바이너리 메시지에서 JPEG 앞에 온다
 */
export interface CameraFrameMsg {
  type: "camera_frame";
  body: CameraFrame;
}
/**
 * 장 하나의 머리.
 */
export interface CameraFrame {
  /**
   * 찍은 때 [ms]: 카메라 파이 시계의 유닉스 시각. 카메라가 알려 주면 노출 가운데, 아니면 파이가 장을 받은 때다.
   * 화면은 컨트롤러 시계로 어림한 지금에서 빼서 늦음을 보인다 (두 파이 시계가 맞아야 한다, 0044의 5)
   */
  captured_ms: number;
  /**
   * 그림 크기 [화소]
   */
  width: number;
  height: number;
}
/**
 * 카메라 상태
 */
export interface CameraStatusMsg {
  type: "camera_status";
  body: CameraStatus;
}
/**
 * 카메라 상태.
 */
export interface CameraStatus {
  /**
   * 카메라 모델 ("D405", "U20CAM-720P")
   */
  camera: string;
  /**
   * 장을 내는 중이다 (카메라를 열었고 장이 온다)
   */
  streaming: boolean;
  /**
   * 사람이 읽는 글 (카메라를 열지 못했다, 다시 여는 중 등)
   */
  detail?: string | null;
}
/**
 * 장을 그렸다
 */
export interface CameraDrawnMsg {
  type: "camera_drawn";
  body: CameraDrawn;
}
/**
 * 그린 장.
 */
export interface CameraDrawn {
  /**
   * 그린 장의 번호 (그 장 봉투의 `seq`)
   */
  frame: number;
}

/** 이 타입을 뽑은 API 판 (crates/api의 API_VERSION) */
export const API_VERSION = "0.26";
