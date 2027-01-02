//! 동작 층과 켜고 끄는 흐름 (docs/decisions/0047-controller-service.md의 1 ~ 5, 0023의 9, 0044의 1).
//!
//! 컨트롤러 서비스의 실행 루프 스레드가 박자마다 돌린다. 손님의 명령(API 메시지, 게임패드)을 받아 조종권과 모드를
//! 지키고, 켜고 끄는 흐름, 이동 줄, 그리퍼, 흐름 명령을 실행 루프에 넣는다. 답, 이벤트, 떨림, 기록할 글은 모아 두고
//! 부르는 쪽이 가져간다 ([`Arm::take_outputs`]). 기다리는 일(계획과 부딪힘 검사)은 이동 계획 일꾼([`Worker`])과
//! 조그의 지킴이에 맡기고 결과는 다음 박자들에 받는다. 서보 버스는 이 층만 쥔다.
//!
//! - 꺼짐: 토크가 꺼져 있다. 팔 서보를 열어 두고 [`OFF_READ_PERIOD`]마다 읽어 상태로 낸다 (쓰지 않는다). 서보가
//!   답하지 않으면(서보 전원의 + 플러그를 뺀 때) [`OFF_RETRY`]마다 다시 열어 본다.
//! - 일어나기: 달린 도구를 그리퍼 서보 ID로 알아보고(값이 없는 도구면 일어나지 않는다), 모든 서보를 먼저
//!   점검한 뒤(아무것도 쓰지 않는다: 몇 개만 켠 채 멈추지 않게) 토크를 켠다. 판단 창이 차면 홈 자세로 가는 길을
//!   고른다 ([`wake_routes`]). 게임패드로 일어나면 LT를 쥔 동안만 간다.
//! - 쉬러 가기: 길을 고르고([`rest_routes`]), 그리퍼를 닫고, 가서 앉으면(J2, J3이 쉬는 자세에서 앉는 폭 안) 토크를
//!   끈다. 끄기는 그 뒤 서비스가 기록을 닫고 파이를 끄게 알린다 ([`Outputs::shutdown`]).
//! - 다시 떴을 때 토크가 켜진 서보가 있으면 이어받아 버티고 멈춤으로 둔다.
//! - 이동 명령은 계획과 부딪힘 검사를 마친 뒤에 답한다. 줄의 다음 이동은 앞 이동의 끝에서 계획한다.
//! - 정지는 누가 보내도 받고 조종권을 푼다. 보호 정지와 고장에는 줄을 버리고 조종권을 컨트롤러로 돌리고 수동
//!   모드가 된다. 사람 쪽 손님이 확인해야 다시 움직인다.
//! - 뜨거운 팔 (0032의 온도): 서보가 쉬는 기준에 닿으면 실행 루프가 세우고(마지막 보호) 이 층이 보호 정지(과열)로
//!   둔다. 확인은 알림 기준 아래로 식은 뒤에만 받는다. 뜨겁고 보호 정지 중인 팔([`Arm::hot_stop`], 멈춘 까닭은
//!   따지지 않는다)에서는 조종권을 쥔 사람 쪽 손님이 확인 전에도 쉬러 보내고, 조그하고, 그리퍼를 열 수 있다 (닫지는
//!   않는다): 짐이 큰 자세에서 서서 버티면 식지 않고 더 오르고, 손가락이 물체 사이에 있으면 먼저 빼야 한다. 무엇을
//!   허락할지는 이 층이 쥐고, 허락한 동안만 실행 루프가 뜨거워도 간다 ([`Arm::heat_pass`]).
//! - 게임패드는 컨트롤러 안의 손님이다: LT를 쥐는 순간 조종권을 가져가고, 준비에서는 조그 단계([`JogSession`])가
//!   돈다. 켜고 끄는 키는 0047의 5다.
//! - 허용 (0048의 2): API 손님은 허용 신호를 50 ms마다 보내고, 0.2초 안에 오지 않으면 뗀 것으로 본다. 누르기
//!   시작하면 조종권을 가져온다. 수동 모드에서 펜던트의 움직임은 허용이 살아 있을 때만 받고, 놓이거나 끊기면 그 길
//!   위에 선다 (멈춤): 허용을 누른 채 이어서를 받아야 간다. 게임패드의 LT와 같은 "쥐었나" 한 값이다
//!   ([`Arm::enable_held`]). API의 조그와 걸음도 게임패드와 같은 조그 단계를 지난다.
//! - 까닭 (0048의 3): 섰거나, 받지 않았거나, 기다리는 까닭을 상태에 싣는다. 그 일이 풀리면 빠지고, 손님이 한 일은
//!   10초 뒤 빠진다.
//! - 응용 자세 (0050의 6, [`crate::poses`]): 이 층이 메모리에 들고 이동의 이름 붙은 자세를 푼다 (공통 자세가
//!   먼저다). 넣고 고치고 지우는 것은 조종권을 쥔 손님만 하고 목록은 누구나 묻는다. 파일은 저장 스레드가 쓴다.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use horibot_api::{
    Answer, Client, ClientKind, CommandRef, Confirm, Enable, Event, FaultCause, Frame,
    Grip as ApiGrip, GripperGrasp, GripperOpen, GripperRelease, Guard, GuardCause, GuardThen,
    GuardTrip, HeldGrip, Jog, JogStep, Lock, LockState, Mode as ControlMode, Motion, MoveJoint,
    MoveLine, NamedPose, PauseCause, Payload as ApiPayload, Phase, Plan, PlanMotion, PoseList,
    PoseName, PoseSet, Reason, ReasonKind, Reply, ReplyCode, RunPlan, Safety, SetMode, SetPayload,
    SetSpeed, StopCause, Target, ToController, TorqueBand, WarningCause,
};
use horibot_kinematics::statics::Payload;
use horibot_servo::feetech::ServoBus;

use crate::check::Console;
use crate::gamepad::{Buzz, PadState, button};
use crate::heat::{Level, Limits, Monitor};
use crate::installation::Installation;
use crate::jog::{
    self, Command as JogCommand, DEADMAN, JogInput, JogKit, JogOutcome, JogReport, JogSession,
    JogStatus, PadJog,
};
use crate::joints::{Caps, Joints, Servo, Snapshot};
use crate::kinematics::{Pose, precise, quaternion, rotation};
use crate::motion::{Goal, Job, Leg, Outcome, Planned, Refused, Worker};
use crate::plan::{MAX_BLEND_MM, Planner, Share};
use crate::poses::{self, AppPose, AppPoses};
use crate::record::{self, SERVO_FIELDS};
use crate::runloop::{
    FaultKind, Grip, GuardHit, GuardSign, LineGuard, Mode as LoopMode, RunLoop, Trajectory,
};
use crate::settings::{GRIPPER_IDS, JOINT_NAMES, Settings};

/// 꺼짐에서 서보를 읽는 간격 [s] (상태 화면에 자세와 온도를 보인다)
pub const OFF_READ_PERIOD: f64 = 0.1;
/// 서보가 답하지 않을 때 다시 열어 보는 간격 [s]
pub const OFF_RETRY: f64 = 1.0;
/// 일어나기와 쉬러 가기의 빠르기 (실행 루프의 한계에 곱한다. 쉬는 자세로 가는 순서 파일과 같다)
const WAKE_SPEED: f64 = 0.5;
/// 앉는 마지막 길(쉬는 자세 위에서 쉬는 자세로)의 빠르기 (실행 루프의 한계에 곱한다). 책상에 눕는 자세면 손목이
/// 책상에 닿는 길이라 천천히 간다: J2가 3°/s면 손목이 11 mm/s쯤으로 내려간다
const SEAT_SPEED: f64 = 0.1;
/// 줄에 세우는 명령의 상한 (계획을 기다리는 것과 도는 것을 넣는다)
pub const QUEUE_LIMIT: usize = 32;
/// 그리퍼가 목표 폭에 닿거나 막히기를 기다리는 시간 [s]
const GRIP_TIMEOUT: f64 = 10.0;
/// 쉬는 자세에 닿은 뒤 앉았는지 보기 전에 기다리는 시간 [s] (처짐 보정과 서보가 자리를 잡는다)
const SEAT_SETTLE: f64 = 0.5;
/// 게임패드 A를 이만큼 [s] 쥐면 확인이다 (멈춤 뒤)
const RECOVER_HOLD: f64 = 1.0;
/// 게임패드 +를 이만큼 [s] 쥐면 파이를 끈다 (꺼짐에서)
const SHUTDOWN_HOLD: f64 = 3.0;
/// 게임패드 A를 이만큼 [s] 쥐면 사람 확인 잠금을 푼다 (0050의 7: 멈춘 뒤 확인과 같은 키, 짧게 누르면 자세 적어 두기)
const UNLOCK_HOLD: f64 = 1.0;
/// 사람 확인 잠금은 건 지 이만큼 [s] 지나야 푼다 (0050의 7, 가정): 거는 순간과 같은 누름이나 몰아 보낸 확인으로
/// 풀리지 않게
const UNLOCK_AFTER: f64 = 1.0;
/// 잠금 까닭 글의 상한 [자]
const LOCK_REASON_LIMIT: usize = 200;
/// 든 짐의 상한 [kg]: 팔의 설계 가반하중 (설계 코드 `studies/skeleton.py`의 `PAYLOAD`)
const PAYLOAD_LIMIT_KG: f64 = 0.1;
/// 든 짐의 무게 중심은 링크 6 원점에서 이만큼 [m] 안이다 (단위를 틀린 값을 거른다)
const PAYLOAD_REACH_M: f64 = 0.5;
/// 서보가 답하지 않을 때의 상태 글 (서보 전원의 + 플러그를 뺀 때, 0026의 7)
const NO_ANSWER: &str = "서보가 답하지 않는다 (서보 전원?)";
/// 허용 신호가 이만큼 [s] 오지 않으면 뗀 것으로 본다 (0048의 2, 가정: 왕복 시간 기록으로 다시 본다)
pub const ENABLE_TIMEOUT: f64 = 0.2;
/// API의 조그(흐름)가 이만큼 [s] 다시 오지 않으면 선다 (0047의 4)
pub const JOG_TIMEOUT: f64 = 0.2;
/// 손님이 한 일(정지, 조종권을 가져감)의 까닭을 상태에 두는 시간 [s] (0048의 3)
const CLIENT_ACTION_FOR: f64 = 10.0;
/// 같은 거절을 다시 알리기 전에 기다리는 시간 [s]: 50 ms마다 오는 조그를 받지 않을 때 이벤트를 몰아 보내지 않는다
const REFUSAL_REPEAT: f64 = 1.0;
/// 받아 둘 API 걸음의 상한 (넘치면 버린다)
const STEP_LIMIT: usize = 8;
/// 허용을 놓아 선 까닭 (입력 장치의 이름을 쓰지 않는다, 0048의 3)
const RELEASED_TEXT: &str = "허용을 놓아 길 위에 섰다: 허용을 누른 채 이어서 간다";
/// 허용 신호가 끊겨 선 까닭
const LOST_TEXT: &str = "허용 신호가 0.2초 끊겨 섰다: 허용을 누른 채 이어서 간다";

/// 손님의 명령 하나.
#[derive(Debug, Clone, PartialEq)]
pub struct Request {
    pub client: Client,
    /// 봉투의 번호. 있으면 답한다
    pub id: Option<u64>,
    pub command: ToController,
}

/// 박자마다 모인 것: 부르는 쪽(서비스)이 가져가 보내고 남긴다.
#[derive(Debug, Default)]
pub struct Outputs {
    /// 답: (연결 번호, 명령 번호, 답)
    pub replies: Vec<(u64, u64, Reply)>,
    pub events: Vec<Event>,
    /// 게임패드 떨림
    pub buzzes: Vec<Buzz>,
    /// 기록에 남길 글 (게임패드 입력, 조그의 안내 등)
    pub notes: Vec<String>,
    /// 쉬러 가서 토크를 껐다: 서비스가 기록을 닫고 파이를 끈다
    pub shutdown: bool,
}

/// 동작 층을 만들 때 넘기는 것.
pub struct Parts {
    /// 설치 설정을 단 로봇 설정. J1 ~ J6과 자세 rest, rest_above, home이 있어야 한다
    pub settings: Settings,
    pub installation: Installation,
    /// 이동 계획과 길 검사
    pub worker: Worker,
    /// 게임패드 조그 (조그 단계의 것과 그 궤적 계산). 없으면 게임패드로 조그하지 않는다
    pub jog: Option<(JogKit, Planner)>,
    /// 자동 모드로 시작한다 (시뮬레이션의 학습 판처럼 사람이 없는 판)
    pub auto: bool,
    /// 서보 자리에 시뮬레이션이 붙었다: 시뮬레이션은 서보 메모리 표를 흉내 내지 않아 EEPROM 값을 견주지 않는다
    /// (실행 명령의 `--sim`과 같다)
    pub sim: bool,
    /// 응용 자세 (0050의 6): 파일에서 읽은 것과 저장 스레드로 가는 줄, 또는 메모리에만
    pub poses: AppPoses,
}

/// 상태로 낼 날 값 (손끝·링크 자리와 JSON은 부르는 쪽이 만든다, 0047의 1).
#[derive(Debug, Clone, PartialEq)]
pub struct View {
    pub phase: Phase,
    pub safety: Safety,
    pub motion: Motion,
    pub mode: ControlMode,
    pub control: Option<Client>,
    /// 속도 비율 (0 ~ 1)
    pub speed: f64,
    pub running: Option<CommandRef>,
    /// 줄에서 기다리는 명령 수 (계획을 기다리는 것 포함)
    pub queued: usize,
    /// 토크가 켜져 있다 (실행 루프가 돈다)
    pub torque_on: bool,
    /// 서보가 읽은 관절 각 [rad] (모르면 수가 아니다)
    pub q: [f64; 6],
    /// 실행 루프가 따르는 목표 [rad] (꺼짐이면 읽은 각)
    pub targets: [f64; 6],
    /// 마지막에 읽은 서보 상태 (ID 순서는 관절 층의 순서)
    pub servos: Vec<(u8, Snapshot)>,
    /// 서보마다 판단에 쓰는 온도 [°C]: 최근에 읽은 값의 가운데 값 ([`crate::heat`]). 읽은 적이 없는 서보는 없다
    pub temperatures: Vec<(u8, i32)>,
    /// 열 상태: 쉬는 까닭이 걸렸거나 쉬는 기준 이상이면 쉬기, 알림 기준 이상이면 알림
    pub heat: Level,
    /// 가장 뜨거운 서보의 ID (판단 온도로). 읽은 서보가 없으면 없다
    pub hottest: Option<u8>,
    pub gripper: Option<GripperView>,
    pub jog: JogStatus,
    /// API 조그의 지금 입력 (축마다 -1 ~ 1). 조그 중이 아니면 없다
    pub jog_input: Option<[f64; 6]>,
    /// 조그하며 본 가장 가까운 짝 (조그 칸, 0048의 4). 조그 중이 아니거나 창 안에 든 짝이 없으면 없다
    pub jog_near: Option<jog::Near>,
    /// 달린 도구의 이름 (설치 설정)
    pub tool: String,
    /// 까닭 (0048의 3)
    pub reason: Option<Reason>,
    /// 허용을 쥔 쪽: 조종하는 손님이 허용을 누르고 있으면 그 손님
    pub enable: Option<Client>,
    /// 사람 확인 잠금 (0050의 7): 걸려 있을 때만 있다
    pub lock: Option<LockState>,
    /// 든 짐 (0050의 8): 알린 것이 있을 때만 있다
    pub payload: Option<ApiPayload>,
}

/// 이동의 빠르기 (기록의 구간에 남긴다).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MoveSpeed {
    /// 관절 이동: 관절마다 한계에 곱하는 빠르기와 가속 몫 (0보다 크고 1 이하)
    Joint(Share),
    /// 직선 이동: 손끝 빠르기 [m/s]. 없으면 손끝 한계다
    Line(Option<f64>),
}

/// 받은 이동 명령의 빠르기 ([`Arm::move_by`]).
enum Pace {
    /// 관절 이동: 빠르기와 가속 몫 [%]
    Joint {
        speed: Option<f64>,
        accel: Option<f64>,
    },
    /// 직선 이동: 끝점의 빠르기 [mm/s]
    Line(Option<f64>),
}

/// 지금 하는 일: 기록의 구간이다 (0047의 6). 이동 하나, 그리퍼 명령 하나, 조그 한 판(게임패드가 조종권을 쥔
/// 준비에서), 일어나기, 쉬러 가기.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Activity {
    Idle,
    Move {
        cmd: Option<CommandRef>,
        speed: MoveSpeed,
    },
    Grip {
        cmd: Option<CommandRef>,
        /// 가려는 폭 [mm]
        width: f64,
        grasp: bool,
        /// 벌려 잡기 (0050의 8)
        outward: bool,
        /// 쥔 것 풀기 (0050의 8)
        release: bool,
    },
    Jog,
    Wake,
    Rest,
}

/// 기록에 남기는 서보 수의 상한: 팔 여섯과 그리퍼
pub const RECORD_SERVOS: usize = 7;

/// 기록의 박자 하나 (0047의 6): 실행 루프 상태와 서보마다 값. 실행 루프 스레드가 박자마다 만들어 넘기므로 힙을
/// 쓰지 않는다.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reading {
    /// 실행 루프 상태 ([`record::mode_code`]). 토크가 꺼졌으면 없다
    pub mode: Option<i32>,
    /// 값이 있는 서보 수 (꺼짐에서 서보가 답하지 않으면 0)
    pub count: usize,
    pub ids: [u8; RECORD_SERVOS],
    /// 서보마다 값 ([`record::SERVO_FIELDS`] 순서)
    pub values: [[i32; SERVO_FIELDS.len()]; RECORD_SERVOS],
}

/// 그리퍼 상태.
#[derive(Debug, Clone, PartialEq)]
pub struct GripperView {
    /// 열림 폭 [mm]
    pub width: f64,
    /// 가려는 폭 [mm]
    pub target: f64,
    pub grip: ApiGrip,
    /// 잡고 있는 것 (0050의 8): 막혀 서 있을 때만 있다
    pub held: Option<HeldGrip>,
}

/// 서보 버스를 쥔 모양.
enum Power<B: ServoBus> {
    /// 토크 꺼짐: 버스만 쥐었다 (서보를 열지 못했다)
    Bus(B),
    /// 토크 꺼짐: 팔 서보를 열어 읽기만 한다
    Off(Joints<B>),
    /// 토크 켜짐
    On(Box<RunLoop<B>>),
    /// 옮기는 중 (한 함수 안에서만)
    Taken,
}

/// 그리퍼 명령이 바라는 끝 (0050의 8).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GripGoal {
    /// 열기: 막힘 없이 그 폭에 닿는다
    Open,
    /// 잡기: 그 폭 전에 막혀 선다. `outward`면 넓히는 쪽(벌려 잡기)이다
    Grasp { outward: bool },
    /// 쥔 것 풀기: 막힘 없이 그 폭에 닿는다 (잡은 쪽의 반대)
    Release,
}

/// 이동 하나에 붙는 몫 (지킴이 있는 직선, 0050의 9).
#[derive(Debug, Clone, Default, PartialEq)]
struct MoveExtra {
    /// 지킴이: 직선에만 있다
    guard: Option<Guard>,
    /// 지킴이에 걸려 물러나는 이동이다: 끝나면 이 까닭을 끝 이벤트에 싣는다
    after: Option<GuardTrip>,
    /// 줄에서 시작한 목표 [rad]: 지킴이에 걸린 거리와 물러날 쪽을 셀 때 쓴다
    start: Option<[f64; 6]>,
}

/// 계획을 기다리는 명령.
struct Pending {
    cmd: Option<CommandRef>,
    item: PendingItem,
}

enum PendingItem {
    /// 이동 하나: 다리와 그 몫 (지킴이, 물러나기)
    Move(Leg, MoveExtra),
    Grip {
        /// 갈 폭 [mm]. 쥔 것 풀기에서 없으면 시작할 때 잡은 폭에서 정한다
        width: Option<f64>,
        goal: GripGoal,
    },
    /// 계획만 받기: 다리들(경유 자세 묶음이면 여럿), 빠르기, 받은 손님의 연결 번호, 정밀하게 서기, 직선의 지킴이,
    /// 시작 자세 [rad] (있으면 그 자세에서 계획하고 들지 않는다)
    Plan {
        legs: Vec<Leg>,
        speed: MoveSpeed,
        session: Option<u64>,
        precise: bool,
        guard: Option<Guard>,
        from: Option<[f64; 6]>,
    },
    /// 계획 실행: 들고 있는 계획의 번호와 보낸 손님의 연결 번호
    Run { plan: u64, session: Option<u64> },
}

/// 계획만 받기로 세운 계획 (계획 실행을 기다린다).
struct StoredPlan {
    id: u64,
    /// 계획을 받은 손님의 연결 번호
    session: Option<u64>,
    /// 계획한 출발 자세 [rad]
    start: [f64; 6],
    planned: Planned,
    speed: MoveSpeed,
    /// 직선의 지킴이: 실행할 때 줄의 이동에 싣는다
    guard: Option<Guard>,
}

/// 들고 있는 계획의 수: 넘으면 오래된 것부터 버린다
const STORED_PLANS: usize = 16;
/// 경유 자세 묶음 하나에 받는 자세 수
const WAYPOINT_LIMIT: usize = 64;
/// 계획 실행에서 출발 자세가 계획한 때와 같다고 보는 차 [rad]
const SAME_START: f64 = 1e-6;

/// 줄의 명령.
struct Queued {
    cmd: Option<CommandRef>,
    item: Item,
}

enum Item {
    /// 계획한 이동: 다리마다 궤적과 끝 자세
    Move {
        legs: VecDeque<Trajectory>,
        end: [f64; 6],
        speed: MoveSpeed,
        /// 상자에 둔다: 그리퍼 명령보다 크게 커지지 않게 (clippy::large_enum_variant)
        extra: Box<MoveExtra>,
    },
    Grip {
        /// 갈 폭 [mm]: 쥔 것 풀기는 시작할 때 정해진다
        width: Option<f64>,
        goal: GripGoal,
    },
}

/// 도는 명령.
struct Running {
    cmd: Option<CommandRef>,
    item: Item,
    since: f64,
}

/// 켜고 끄는 흐름에서 하는 일.
enum Procedure {
    Wake {
        step: WakeStep,
        /// 허용을 쥔 동안만 간다 (게임패드의 LT, 수동 모드의 펜던트)
        hold: bool,
        /// 허용이 놓여 섰다: 이어서(게임패드는 LT를 쥔 채 홈)를 받을 때까지 다음 길을 넣지 않는다
        waiting: bool,
        /// 쉬는 자세 위에서 선다 (쉬는 자세 위로 일어나기, 0050의 10). 아니면 홈 자세나 준비 자세로 간다
        above: bool,
    },
    Rest {
        by: Client,
        cmd: Option<CommandRef>,
        step: RestStep,
        /// 앉은 뒤 파이를 끈다
        shutdown: bool,
        /// 허용을 쥔 동안만 간다 (수동 모드의 펜던트. 게임패드는 LT를 뗀 채 간다, 0047의 5)
        hold: bool,
        /// 허용이 놓여 섰다
        waiting: bool,
    },
}

/// 지금 까닭과 빠지는 때.
struct ReasonEntry {
    reason: Reason,
    /// 이때 [s] 빠진다 (손님이 한 일)
    until: Option<f64>,
}

/// API 손님의 조그 입력 (0048의 8). 조종권 주인이 바뀌면 처음으로 돌아간다.
struct ApiJogInput {
    /// 마지막 조그(흐름)와 받은 때 [s]
    last: Option<(Jog, f64)>,
    /// 받은 걸음: 박자마다 하나씩 조그 단계로 넘긴다
    steps: VecDeque<JogStep>,
    /// 허용을 누를 때 이미 밀고 있었다: 놓았다 다시 밀 때까지 움직이지 않는다 (0043의 "가운데로 돌아와야")
    disarmed: bool,
    /// 고름: 마지막 조그나 걸음의 종류, 기준, 모드, 단 (상태에 보인다)
    status: JogStatus,
}

impl ApiJogInput {
    fn new(settings: crate::settings::JogSettings) -> Self {
        Self {
            last: None,
            steps: VecDeque::new(),
            disarmed: false,
            status: PadJog::new(settings).status(),
        }
    }

    /// 지금 밀고 있는 축: 마지막 조그가 [`JOG_TIMEOUT`] 안에 왔고 0이 아니면.
    fn pushing(&self, now: f64) -> Option<[f64; 6]> {
        self.last
            .as_ref()
            .filter(|(jog, at)| now - at <= JOG_TIMEOUT && jog.axes.iter().any(|a| *a != 0.0))
            .map(|(jog, _)| jog.axes)
    }
}

/// API 조그의 종류·기준·단 → 조그 단계의 고름.
fn jog_status_of(
    kind: horibot_api::JogKind,
    frame: horibot_api::JogFrame,
    mode: jog::JogMode,
    previous: JogStatus,
) -> JogStatus {
    JogStatus {
        kind: match kind {
            horibot_api::JogKind::Joint => jog::Kind::Joint,
            horibot_api::JogKind::Cartesian => jog::Kind::Cartesian,
        },
        frame: match frame {
            horibot_api::JogFrame::Base => jog::Frame::Base,
            horibot_api::JogFrame::Tool => jog::Frame::Tool,
        },
        mode,
        ..previous
    }
}

enum WakeStep {
    /// 판단 창이 차기를 기다린다
    Settling,
    /// 홈 자세로 가는 길을 고른다
    Routing(u64),
    Moving(VecDeque<Trajectory>),
}

enum RestStep {
    Routing(u64),
    /// 그리퍼를 닫는다 (다음에 갈 길을 쥐고 있다)
    Closing {
        way: SeatWay,
        since: f64,
    },
    Moving(SeatWay),
    /// 쉬는 자세에 닿았다: 자리를 잡기를 기다려 앉았는지 본다
    Seating {
        since: f64,
        back: Option<Trajectory>,
    },
    /// 앉지 못했다 (까닭): 쉬는 자세 위로 되돌아 오른다. `back`은 아직 넣지 않은 길이다
    Backing {
        back: Option<Trajectory>,
        why: String,
    },
}

/// 앉으러 가는 길.
struct SeatWay {
    legs: VecDeque<Trajectory>,
    /// 앉지 못했을 때 쉬는 자세 위로 되돌아 오를 길. 같이 셈해 둔다: 무엇을 누른 채 길 찾기를 기다리지 않는다
    back: Option<Trajectory>,
}

/// 게임패드 입력의 지난 상태.
#[derive(Default)]
struct PadKeys {
    connected: bool,
    buttons: u32,
    held: bool,
    /// A를 쥐기 시작한 때와 그 누름으로 이미 했는지
    a_since: Option<(f64, bool)>,
    plus_since: Option<(f64, bool)>,
}

/// 조그 단계에 게임패드 상태와 떨림, 안내를 잇는다.
struct PadConsole<'a> {
    pad: PadState,
    outputs: &'a mut Outputs,
}

impl Console for PadConsole<'_> {
    fn say(&mut self, text: &str) {
        self.outputs.notes.push(text.to_owned());
    }
    fn ask(&mut self, _question: &str) -> String {
        String::new()
    }
    fn begin_wait(&mut self, _prompt: &str) {}
    fn enter_pressed(&mut self) -> bool {
        false
    }
    fn status(&mut self, _text: &str) {}
    fn pad(&mut self) -> Option<PadState> {
        Some(self.pad)
    }
    fn buzz(&mut self, buzz: Buzz) {
        self.outputs.buzzes.push(buzz);
    }
}

/// API 손님의 조그 단계에 안내를 잇는다 (게임패드가 없어 떨림은 버린다: 화면이 상태로 안다).
struct ApiConsole<'a> {
    outputs: &'a mut Outputs,
}

impl Console for ApiConsole<'_> {
    fn say(&mut self, text: &str) {
        self.outputs.notes.push(text.to_owned());
    }
    fn ask(&mut self, _question: &str) -> String {
        String::new()
    }
    fn begin_wait(&mut self, _prompt: &str) {}
    fn enter_pressed(&mut self) -> bool {
        false
    }
    fn status(&mut self, _text: &str) {}
    fn pad(&mut self) -> Option<PadState> {
        None
    }
    fn buzz(&mut self, _buzz: Buzz) {}
}

/// 게임패드 손님 (컨트롤러 안의 손님이라 연결 번호가 없다).
pub fn gamepad_client() -> Client {
    Client {
        kind: ClientKind::Gamepad,
        name: "게임패드".to_owned(),
        session: None,
    }
}

/// 사람 쪽 손님인가: 게임패드, 펜던트, 명령 줄 도구, 시험 (0047의 3). 로봇 모듈과 순서 파일은 응용 쪽이다.
pub fn human_side(kind: ClientKind) -> bool {
    matches!(
        kind,
        ClientKind::Gamepad | ClientKind::Pendant | ClientKind::Tool | ClientKind::Test
    )
}

fn same_client(a: &Client, b: &Client) -> bool {
    a.kind == b.kind && a.session == b.session
}

/// 받지 않는 까닭: 답의 갈래와 글.
type Refusal = (ReplyCode, String);

/// API의 지킴이를 실행 루프의 기준으로 바꾼다 (뒤처짐은 rad).
fn line_guard(guard: &Guard) -> LineGuard {
    LineGuard {
        load_change: guard.load_change_percent,
        lag: guard.lag_deg.map(f64::to_radians),
    }
}

/// 지킴이의 값을 본다 (0050의 9): 기준이 하나 이상이고, 기준과 물러날 거리는 0보다 크다.
fn check_guard(guard: &Guard) -> Result<(), String> {
    let positive = |value: Option<f64>| value.is_none_or(|v| v.is_finite() && v > 0.0);
    if guard.load_change_percent.is_none() && guard.lag_deg.is_none() {
        return Err("지킴이에는 부하 바뀜이나 뒤처짐 기준이 하나 이상 있어야 한다".to_owned());
    }
    if !positive(guard.load_change_percent) || !positive(guard.lag_deg) {
        return Err(format!("지킴이 기준은 0보다 크다: {guard:?}"));
    }
    if let GuardThen::Retreat { distance_mm } = guard.then
        && !(distance_mm.is_finite() && distance_mm > 0.0)
    {
        return Err(format!("물러날 거리는 0보다 크다: {distance_mm} mm"));
    }
    Ok(())
}

/// 지킴이에 걸린 까닭의 글 (사람이 읽는다).
fn trip_text(trip: &GuardTrip) -> String {
    let (what, unit) = match trip.cause {
        GuardCause::Load => ("부하 바뀜", "%"),
        GuardCause::Lag => ("뒤처짐", "°"),
    };
    format!(
        "J{} {what} {:.1}{unit}, 기준 {:.1}{unit}, {:.1} mm 간 자리",
        trip.joint, trip.value, trip.limit, trip.traveled_mm
    )
}

/// API의 든 짐 [g, mm] → 무게 모형의 든 짐 [kg, m] (링크 6 좌표계).
fn si_payload(payload: &ApiPayload) -> Payload {
    Payload {
        mass: payload.mass_g / 1000.0,
        center: payload.center_mm.map(|v| v / 1000.0),
    }
}

/// 든 짐의 값을 본다 (0050의 8): 무게는 0보다 크고 설계 가반하중 이하, 무게 중심은 링크 6 원점에서
/// [`PAYLOAD_REACH_M`] 안.
fn check_payload(payload: &ApiPayload) -> Result<(), String> {
    let mass = payload.mass_g;
    if !(mass.is_finite() && mass > 0.0 && mass <= PAYLOAD_LIMIT_KG * 1000.0) {
        return Err(format!(
            "든 짐의 무게는 0보다 크고 설계 가반하중 {:.0} g 이하다: {mass} g",
            PAYLOAD_LIMIT_KG * 1000.0
        ));
    }
    let center = payload.center_mm;
    let reach = center.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !(center.iter().all(|v| v.is_finite()) && reach <= PAYLOAD_REACH_M * 1000.0) {
        return Err(format!(
            "든 짐의 무게 중심은 링크 6 원점에서 {:.0} mm 안이다: {center:?} mm",
            PAYLOAD_REACH_M * 1000.0
        ));
    }
    Ok(())
}

/// 일어나서 홈 자세로 가는 길 후보 (차례대로 본다): 곧게, 쉬는 자세 위를 거쳐, J2만 세워 선반에서 뜬 뒤. 설치 설정에
/// 준비 자세가 있으면 `home`은 그 자세다.
pub fn wake_routes(q: &[f64; 6], above: &[f64; 6], home: &[f64; 6]) -> Vec<Vec<Leg>> {
    let leg = |goal: [f64; 6]| Leg::Joint {
        goal: Goal::Joints(goal),
        share: Share::uniform(WAKE_SPEED),
    };
    let mut lift = *q;
    lift[1] = above[1];
    vec![
        vec![leg(*home)],
        vec![leg(*above), leg(*home)],
        vec![leg(lift), leg(*home)],
    ]
}

/// 쉬는 자세로 가는 길 후보 (차례대로 본다). 준비 자세가 없으면 순서 파일 셋의 길이다: 쉬는 자세 위로 곧게, 홈
/// 자세를 거쳐, J2만 세워 선반에서 뜬 뒤 홈 자세를 거쳐. 설치 설정에 준비 자세가 있으면(`ready`, `home`은 그 자세)
/// 준비 자세를 먼저 거친다: 준비 자세를 거쳐, J2만 세운 뒤 준비 자세를 거쳐 (0050의 10). 컨트롤러는 책상 위 물체를
/// 모르므로, 물체 둘레에서 움직인 뒤에도 물체에서 떨어지는지 셈해 둔 길로 간다. 쉬는 자세 위로 곧게 가는 길은
/// 후보에 넣지 않는다 (그 길은 물체를 셈하지 않았다). 팔이 쉬는 자세 위와 쉬는 자세 사이의 곧은 길 위에 있으면
/// (로봇 모듈이 쉬는 자세 위까지 데려왔을 때, 쉬러 가다 선 뒤) 준비 자세가 있어도 곧게 간다. 쉬는 자세 위에서 앉는
/// 마지막 길은 천천히 간다 ([`SEAT_SPEED`]).
pub fn rest_routes(
    q: &[f64; 6],
    rest: &[f64; 6],
    above: &[f64; 6],
    home: &[f64; 6],
    ready: bool,
) -> Vec<Vec<Leg>> {
    let leg = |goal: [f64; 6]| Leg::Joint {
        goal: Goal::Joints(goal),
        share: Share::uniform(WAKE_SPEED),
    };
    let seat = || seat_leg(rest);
    let mut lift = *q;
    lift[1] = above[1];
    if !ready {
        return vec![
            vec![leg(*above), seat()],
            vec![leg(*home), leg(*above), seat()],
            vec![leg(lift), leg(*home), leg(*above), seat()],
        ];
    }
    if on_rest_line(q, rest, above) {
        return vec![vec![leg(*above), seat()]];
    }
    vec![
        vec![leg(*home), leg(*above), seat()],
        vec![leg(lift), leg(*home), leg(*above), seat()],
    ]
}

/// 쉬는 자세 위에서 앉는 마지막 길.
fn seat_leg(rest: &[f64; 6]) -> Leg {
    Leg::Joint {
        goal: Goal::Joints(*rest),
        share: Share::uniform(SEAT_SPEED),
    }
}

/// 쉬는 자세 위와 쉬는 자세 사이의 곧은 길(관절 공간)에서 관절마다 이만큼 [rad] 안이면 그 길 위로 본다. 쉬러 가기의
/// 출발은 실행 루프의 목표라 그 길에서 선 팔은 길 위에 그대로 있다
const ON_REST_LINE: f64 = 0.5 * std::f64::consts::PI / 180.0;

/// 팔이 쉬는 자세 위와 쉬는 자세 사이의 곧은 길 위에 있나 ([`ON_REST_LINE`] 안).
fn on_rest_line(q: &[f64; 6], rest: &[f64; 6], above: &[f64; 6]) -> bool {
    let along: [f64; 6] = std::array::from_fn(|k| rest[k] - above[k]);
    let length = along.iter().map(|d| d * d).sum::<f64>();
    let share = if length > 0.0 {
        ((0..6).map(|k| (q[k] - above[k]) * along[k]).sum::<f64>() / length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (0..6).all(|k| (q[k] - (above[k] + share * along[k])).abs() <= ON_REST_LINE)
}

fn reply(code: ReplyCode, detail: impl Into<String>) -> Reply {
    Reply {
        code,
        detail: Some(detail.into()),
        result: None,
    }
}

fn ok() -> Reply {
    Reply {
        code: ReplyCode::Ok,
        detail: None,
        result: None,
    }
}

/// 서보 ID → API의 관절 번호 (팔은 ID가 관절 번호, 그리퍼는 7).
pub fn joint_number(id: u8) -> Option<u8> {
    match id {
        1..=6 => Some(id),
        id if GRIPPER_IDS.contains(&id) => Some(7),
        _ => None,
    }
}

/// 실행 루프의 알림 글 → 까닭과 관절 번호 (글은 "<이름>: 온도 …" 또는 "<이름>: 전압 …"이다).
fn warning_of(text: &str) -> (WarningCause, Option<u8>) {
    let cause = if text.contains("전압") {
        WarningCause::LowVoltage
    } else {
        WarningCause::Hot
    };
    let name = text.split(':').next().unwrap_or("");
    let joint = JOINT_NAMES
        .iter()
        .position(|known| *known == name)
        .and_then(|k| u8::try_from(k + 1).ok())
        .or_else(|| (name == crate::settings::GRIPPER_NAME).then_some(7));
    (cause, joint)
}

/// 동작 층.
pub struct Arm<B: ServoBus> {
    settings: Settings,
    installation: Installation,
    sim: bool,
    power: Power<B>,
    worker: Worker,
    jog_kit: Option<JogKit>,
    planner: Option<Planner>,
    jog: Option<JogSession>,
    rest: [f64; 6],
    above: [f64; 6],
    /// 일어날 때 가는 자세: 로봇 설정의 홈 자세, 설치 설정에 준비 자세가 있으면 그것. 쉬러 갈 때는 홈 자세면 곧은
    /// 길이 막힐 때, 준비 자세면 먼저 거친다 ([`rest_routes`])
    home: [f64; 6],
    phase: Phase,
    safety: Safety,
    stop_cause: Option<StopCause>,
    /// 까닭 (상태에 싣는다, 0048의 3)
    reason: Option<ReasonEntry>,
    /// 메시지의 시각 [ms] (봉투의 `t`와 같은 시계): 까닭의 때에 쓴다. 서비스가 박자마다 넣는다
    clock_ms: u64,
    mode: ControlMode,
    control: Option<Client>,
    /// API 손님의 허용 신호: 연결 번호 → 마지막으로 누름을 받은 때 [s]
    enables: BTreeMap<u64, f64>,
    /// 지난 박자에 조종하는 쪽의 허용이 살아 있었다 (놓인 순간을 안다)
    enable_was: bool,
    /// 조종하는 API 손님의 조그 입력
    api_jog: ApiJogInput,
    /// 마지막으로 낸 거절: (연결 번호, 입력, 글, 때 [s]). 같은 것을 몰아 내지 않는다
    last_refusal: Option<(Option<u64>, String, String, f64)>,
    speed: f64,
    paused: bool,
    waiting: VecDeque<Pending>,
    planning: Option<(u64, Pending)>,
    queue: VecDeque<Queued>,
    running: Option<Running>,
    /// 줄의 마지막 이동이 끝나는 자세 (다음 이동을 여기서 계획한다)
    plan_end: Option<[f64; 6]>,
    /// 계획만 받기로 세운 계획 (오래된 것이 앞)
    plans: VecDeque<StoredPlan>,
    /// 마지막으로 매긴 계획 번호
    next_plan: u64,
    /// 마지막으로 시킨 그리퍼 폭 [mm]
    grip_target: f64,
    /// 마지막 그리퍼 명령이 넓히는 쪽이었다: 막혀 섰으면 벌려 잡은 것이다 (0050의 8)
    grip_outward: bool,
    /// 응용 자세 (0050의 6)
    poses: AppPoses,
    /// 사람 확인 잠금 (0050의 7): 상태에 싣는 것과 건 때 [s] (단조 시계, 푸는 조건에 쓴다)
    lock: Option<(LockState, f64)>,
    /// 든 짐 (0050의 8): 받은 값 그대로. 실행 루프에는 SI로 넣고([`si_payload`]), 일어날 때마다 다시 넣는다
    payload: Option<ApiPayload>,
    procedure: Option<Procedure>,
    pad: PadKeys,
    next_job: u64,
    outputs: Outputs,
    now: f64,
    next_read: f64,
    states: Vec<(u8, Snapshot)>,
    /// 꺼짐에서 읽은 온도와 전압의 판단 창. 토크를 끌 때 실행 루프의 창과 쉬는 까닭을 이어받는다 ([`Arm::seat`])
    heat: Monitor,
    warned: BTreeSet<String>,
    /// 기록에 남긴 마지막 깨진 서보 응답의 때 [유닉스 s]
    garbled_seen: f64,
    /// 깨진 응답을 마지막으로 글로 남긴 때 [s]와, 그 뒤 [`GARBLED_NOTE_GAP`] 안이라 글로 남기지 않은 수
    garbled_noted: f64,
    garbled_skipped: usize,
}

/// 깨진 서보 응답을 기록의 글로 남기는 가장 짧은 사이 [s]: 선이 나빠 박자마다 깨져도 기록이 넘치지 않게 한다
const GARBLED_NOTE_GAP: f64 = 1.0;

impl<B: ServoBus> Arm<B> {
    /// 버스를 쥐고 시작한다. 팔 서보를 열어 토크가 켜진 서보가 있으면 지금 자세를 이어받아 버티고 멈춤으로 둔다
    /// (다시 떴을 때, 0044의 1). 아니면 꺼짐이다.
    pub fn new(bus: B, parts: Parts, now: f64) -> Result<Self, String> {
        let pose =
            |name: &str| {
                parts.settings.pose(name).copied().ok_or_else(|| {
                    format!("컨트롤러 서비스에는 로봇 설정의 자세 {name}이 있어야 한다")
                })
            };
        let (rest, above, home) = (pose("rest")?, pose("rest_above")?, pose("home")?);
        let mut servos = Vec::new();
        for name in JOINT_NAMES {
            let joint = parts
                .settings
                .joint(name)
                .ok_or_else(|| format!("로봇 설정에 {name}이 없다"))?;
            servos.push(Servo::from_joint(joint)?);
        }
        // 일어날 때 가고 쉬러 갈 때 거치는 자세: 설치 설정의 준비 자세가 있으면 홈 자세 대신 그것 (책상의 물체가 홈
        // 자세에 가까울 때). 소프트 한계 밖이면 뜨지 않는다
        let home = match parts.installation.ready {
            Some(ready) => {
                for ((name, servo), angle) in JOINT_NAMES.iter().zip(&servos).zip(ready) {
                    if !servo.reaches(angle) {
                        return Err(format!(
                            "설치 설정의 준비 자세에서 {name} {:.1}°가 소프트 한계 밖이다",
                            angle.to_degrees()
                        ));
                    }
                }
                ready
            }
            None => home,
        };
        let (jog_kit, planner) = match parts.jog {
            Some((kit, planner)) => (Some(kit), Some(planner)),
            None => (None, None),
        };
        let api_jog = ApiJogInput::new(parts.settings.jog);
        let mut arm = Self {
            settings: parts.settings,
            installation: parts.installation,
            sim: parts.sim,
            power: Power::Taken,
            worker: parts.worker,
            jog_kit,
            planner,
            jog: None,
            rest,
            above,
            home,
            phase: Phase::Off,
            safety: Safety::Normal,
            stop_cause: None,
            reason: None,
            clock_ms: 0,
            mode: if parts.auto {
                ControlMode::Auto
            } else {
                ControlMode::Manual
            },
            control: None,
            enables: BTreeMap::new(),
            enable_was: false,
            api_jog,
            last_refusal: None,
            speed: 1.0,
            paused: false,
            waiting: VecDeque::new(),
            planning: None,
            queue: VecDeque::new(),
            running: None,
            plan_end: None,
            plans: VecDeque::new(),
            next_plan: 0,
            grip_target: 0.0,
            grip_outward: false,
            poses: parts.poses,
            lock: None,
            payload: None,
            procedure: None,
            pad: PadKeys::default(),
            next_job: 0,
            outputs: Outputs::default(),
            now,
            next_read: now,
            states: Vec::new(),
            heat: Monitor::new(),
            warned: BTreeSet::new(),
            garbled_seen: f64::NEG_INFINITY,
            garbled_noted: f64::NEG_INFINITY,
            garbled_skipped: 0,
        };
        let poses = format!("응용 자세 {}개: {}", arm.poses.len(), arm.poses.source());
        arm.outputs.notes.push(poses);
        arm.power = arm.reopen(bus);
        arm.read_off();
        let torque_on = arm.states.iter().any(|(_, state)| state.torque_on());
        if torque_on {
            // 어느 서보가 켜져 있었는지 남긴다: 2026-12-03 ±5° 판 뒤에 보호 정지로 떴는데 알 수 없었다
            let states = arm.servo_states_text();
            arm.outputs.notes.push(format!(
                "뜰 때 토크가 켜진 서보가 있어 이어받는다: {states}"
            ));
            arm.take_over();
        }
        Ok(arm)
    }

    /// 꺼짐에서 읽은 팔 서보마다 토크, 온도, 부하, 서보 보호.
    fn servo_states_text(&self) -> String {
        let parts: Vec<String> = self
            .states
            .iter()
            .map(|(id, state)| {
                let name = JOINT_NAMES
                    .iter()
                    .copied()
                    .find(|name| self.settings.joint(name).is_some_and(|j| j.id == *id))
                    .unwrap_or("?");
                let torque = if state.torque_on() {
                    "켜짐"
                } else {
                    "꺼짐"
                };
                format!(
                    "{name}(ID {id}) 토크 {torque} {}°C 부하 {} 보호 {}",
                    state.temperature, state.load, state.status
                )
            })
            .collect();
        parts.join(", ")
    }

    /// 서보 버스 (옮기는 중이면 없다).
    fn bus(&self) -> Option<&B> {
        match &self.power {
            Power::On(run) => Some(run.joints().bus()),
            Power::Off(joints) => Some(joints.bus()),
            Power::Bus(bus) => Some(bus),
            Power::Taken => None,
        }
    }

    /// 새로 깨진 서보 응답을 받은 바이트와 같이 기록의 글로 남긴다 ([`GARBLED_NOTE_GAP`]에 하나까지, 그 사이 것은
    /// 세어 다음 글에 붙인다). 시작 점검과 꺼짐의 읽기는 한 번 깨진 응답을 다시 읽고 넘어가서, 원인(잘렸는지,
    /// 바이트가 바뀌었는지)은 여기에만 남는다.
    fn watch_link(&mut self) {
        let Some(bus) = self.bus() else {
            return;
        };
        let fresh: Vec<_> = bus
            .garbled()
            .iter()
            .filter(|g| g.at_unix_s > self.garbled_seen)
            .collect();
        let Some(last) = fresh.last() else {
            return;
        };
        let (newest, count, text) = (last.at_unix_s, fresh.len(), record::garbled_text(last));
        self.garbled_seen = newest;
        if self.now - self.garbled_noted < GARBLED_NOTE_GAP {
            self.garbled_skipped += count;
            return;
        }
        let more = std::mem::take(&mut self.garbled_skipped) + count - 1;
        self.outputs.notes.push(if more > 0 {
            format!("{text} (앞의 글 뒤로 깨진 응답 {more}번 더)")
        } else {
            text
        });
        self.garbled_noted = self.now;
    }

    /// 서비스가 뜬 뒤 서보마다 통신 성적을 기록의 글로 남긴다 (끝날 때).
    fn note_link_stats(&mut self) {
        if let Some(bus) = self.bus() {
            let text = format!(
                "서보 통신 (서비스가 뜬 뒤): {}",
                record::link_stats_text(bus.stats())
            );
            self.outputs.notes.push(text);
        }
    }

    // ===== 밖에서 부르는 것 =====

    /// 명령을 받는다: 바로 답하거나, 계획을 기다려 뒤에 답한다.
    pub fn command(&mut self, request: Request) {
        let Request {
            client,
            id,
            command,
        } = request;
        let cmd = client
            .session
            .zip(id)
            .map(|(session, id)| CommandRef { session, id });
        let answer = match command {
            ToController::Hello(_)
            | ToController::Subscribe(_)
            | ToController::Ping
            | ToController::RobotModel => Some(reply(
                ReplyCode::BadState,
                "인사, 받을 상태, 핑, 로봇 모델 받기는 API 서버가 받는다",
            )),
            ToController::NotePose => Some(self.note_pose_by(&client)),
            ToController::TakeControl => Some(self.take_control(&client)),
            ToController::ReleaseControl => Some(self.release_control_by(&client)),
            ToController::Enable(Enable { held }) => {
                self.flow_answer(&client, cmd, "허용", |arm| arm.enable_by(&client, held))
            }
            ToController::Jog(jog) => {
                self.flow_answer(&client, cmd, "조그", |arm| arm.jog_by(&client, jog))
            }
            ToController::JogStep(step) => {
                self.flow_answer(&client, cmd, "걸음", |arm| arm.step_by(&client, step))
            }
            ToController::SetMode(SetMode { mode }) => Some(self.set_mode_by(&client, mode)),
            ToController::Wake => Some(self.wake_by(&client, false)),
            ToController::WakeAbove => Some(self.wake_by(&client, true)),
            ToController::Rest => self.rest_by(&client, cmd, false),
            ToController::Shutdown => self.shutdown_by(&client, cmd),
            ToController::Recover => Some(self.recover_by(&client)),
            ToController::MoveJoint(MoveJoint {
                to,
                speed_percent,
                accel_percent,
            }) => {
                let pace = Pace::Joint {
                    speed: speed_percent,
                    accel: accel_percent,
                };
                self.move_by(&client, cmd, to, pace, None)
            }
            ToController::MoveLine(MoveLine {
                to,
                speed_mm_s,
                guard,
            }) => self.move_by(&client, cmd, to, Pace::Line(speed_mm_s), guard),
            ToController::GripperOpen(GripperOpen { width_mm, queued }) => {
                let width = width_mm.unwrap_or_else(|| self.max_width());
                self.grip_by(&client, cmd, Some(width), GripGoal::Open, queued)
            }
            ToController::GripperGrasp(GripperGrasp {
                width_mm,
                outward,
                queued,
            }) => {
                let goal = GripGoal::Grasp { outward };
                self.grip_by(&client, cmd, Some(width_mm), goal, queued)
            }
            ToController::GripperRelease(GripperRelease { width_mm, queued }) => {
                self.grip_by(&client, cmd, width_mm, GripGoal::Release, queued)
            }
            ToController::Pause => Some(self.pause_by(&client)),
            ToController::Resume => Some(self.resume_by(&client)),
            ToController::Stop => {
                self.stop(&client, "정지를 눌렀다");
                Some(ok())
            }
            ToController::ClearQueue => Some(self.clear_by(&client)),
            ToController::SetSpeed(SetSpeed { percent }) => Some(self.speed_by(&client, percent)),
            ToController::Plan(Plan {
                motion,
                precise,
                from_deg,
            }) => self.plan_by(&client, cmd, motion, precise, from_deg),
            ToController::RunPlan(RunPlan { plan }) => self.run_plan_by(&client, cmd, plan),
            ToController::PoseSet(set) => Some(self.pose_set_by(&client, set)),
            ToController::PoseDelete(PoseName { name }) => {
                Some(self.pose_delete_by(&client, &name))
            }
            ToController::PoseList(PoseList { app }) => Some(self.pose_list(app.as_deref())),
            ToController::Lock(Lock { reason }) => Some(self.lock_by(&client, &reason)),
            ToController::Unlock => Some(self.unlock_by(&client)),
            ToController::RelayConfirm(Confirm { by }) => Some(self.relay_confirm_by(&client, &by)),
            ToController::SetPayload(SetPayload { payload }) => {
                Some(self.payload_by(&client, payload))
            }
        };
        if let (Some(answer), Some(cmd)) = (answer, cmd) {
            self.answer(cmd, answer);
        }
    }

    /// 흐름 입력(허용 신호, 조그, 걸음)의 답: 번호가 있으면 답하고, 없으면 받지 않았을 때만 거절 이벤트를 낸다.
    fn flow_answer(
        &mut self,
        client: &Client,
        cmd: Option<CommandRef>,
        input: &str,
        handle: impl FnOnce(&mut Self) -> Result<(), Refusal>,
    ) -> Option<Reply> {
        match handle(self) {
            Ok(()) => cmd.map(|_| ok()),
            Err((code, why)) => {
                if cmd.is_some() {
                    Some(reply(code, why))
                } else {
                    self.refuse_input(client, input, why);
                    None
                }
            }
        }
    }

    /// 메시지의 시각 [ms]을 넣는다 (서비스가 박자마다, 명령을 넣기 전에): 까닭의 때에 쓴다.
    pub fn set_clock_ms(&mut self, t_ms: u64) {
        self.clock_ms = t_ms;
    }

    /// 연결이 끊겼다 (API 서버가 알린다): 그 손님이 조종권을 쥐었으면 서고 놓는다. 움직이던 중이면 보호 정지(끊김)로
    /// 둔다 (0047의 3).
    pub fn disconnected(&mut self, session: u64) {
        self.enables.remove(&session);
        let owner = self
            .control
            .as_ref()
            .is_some_and(|client| client.session == Some(session));
        if !owner {
            return;
        }
        let moving = self.running.is_some()
            || self.procedure.is_some()
            || matches!(
                self.loop_mode(),
                Some(LoopMode::Moving | LoopMode::Jogging | LoopMode::Paused)
            );
        let client = self.control.clone().unwrap_or_else(gamepad_client);
        if moving && self.safety == Safety::Normal {
            self.trip(
                Safety::Stopped,
                Some(StopCause::Disconnected),
                Event::ProtectiveStop {
                    cause: StopCause::Disconnected,
                    joint: None,
                    detail: format!("조종하던 연결이 끊겼다 ({})", client.name),
                },
                "조종하던 연결이 끊겼다".to_owned(),
            );
        } else {
            // 서 있어도 그 손님의 줄은 버린다: 다음에 조종권을 받는 쪽이 남의 명령을 이어 돌리지 않게
            self.halt("조종하던 연결이 끊겼다");
            self.set_control(None);
        }
    }

    /// 한 박자. `now`는 단조 시계 [s], `dt`는 지난 박자에서 흐른 시간 [s], `pad`는 게임패드의 지금 상태(없으면
    /// 끊겼거나 없다)다.
    pub fn tick(&mut self, now: f64, dt: f64, pad: Option<&PadState>) {
        self.now = now;
        let heat_pass = self.heat_pass();
        match &mut self.power {
            Power::On(run) => {
                run.pass_heat(heat_pass);
                run.tick(dt);
                self.outputs.notes.extend(run.take_notes());
            }
            Power::Off(_) | Power::Bus(_) => self.watch_off(),
            Power::Taken => {}
        }
        self.watch_link();
        self.watch_safety();
        self.handle_pad(pad);
        self.watch_enable();
        self.tick_api_jog();
        self.collect_plans();
        self.advance_procedure();
        self.advance_queue();
        self.expire_reason();
        self.poses.flush();
    }

    /// 모인 답, 이벤트, 떨림, 글을 가져간다.
    pub fn take_outputs(&mut self) -> Outputs {
        std::mem::take(&mut self.outputs)
    }

    pub fn phase(&self) -> Phase {
        self.phase
    }

    pub fn safety(&self) -> Safety {
        self.safety
    }

    pub fn control(&self) -> Option<&Client> {
        self.control.as_ref()
    }

    pub fn mode(&self) -> ControlMode {
        self.mode
    }

    /// 토크가 켜져 있다 (실행 루프가 돈다).
    pub fn torque_on(&self) -> bool {
        matches!(self.power, Power::On(_))
    }

    /// 팔이 서 있다 (토크가 꺼졌거나 버틴다): 움직이거나, 감속하거나, 조그하는 중이 아니다.
    pub fn still(&self) -> bool {
        !matches!(
            self.motion(),
            Motion::Moving | Motion::Stopping | Motion::Jogging
        )
    }

    /// 서보 버스가 시뮬레이션이면 그 시간 [s] (API 메시지의 시각, `horibot-api`의 봉투). 실물이면 없다.
    pub fn sim_time(&self) -> Option<f64> {
        self.bus().and_then(|bus| bus.sim_time())
    }

    /// 서비스를 멈춘다 (SIGTERM, Ctrl+C): 하던 움직임을 감속해 세우고, 줄과 흐름을 버리고, 조종권을 푼다. 토크는 켠
    /// 채 둔다: 다시 뜬 서비스가 이어받는다 (0047의 2).
    pub fn stop_for_exit(&mut self) {
        self.halt("서비스를 멈춘다");
        self.set_control(None);
        self.note_link_stats();
    }

    /// 지금 하는 일 (기록의 구간). 흐름(일어나기, 쉬러 가기)이 먼저이고, 조그 한 판, 도는 명령 차례다.
    pub fn activity(&self) -> Activity {
        match &self.procedure {
            Some(Procedure::Wake { .. }) => return Activity::Wake,
            Some(Procedure::Rest { .. }) => return Activity::Rest,
            None => {}
        }
        if self.jog.is_some() {
            return Activity::Jog;
        }
        match &self.running {
            Some(Running {
                cmd,
                item: Item::Move { speed, .. },
                ..
            }) => Activity::Move {
                cmd: *cmd,
                speed: *speed,
            },
            Some(Running {
                cmd,
                item: Item::Grip { width, goal },
                ..
            }) => Activity::Grip {
                cmd: *cmd,
                width: width.unwrap_or_default(),
                grasp: matches!(goal, GripGoal::Grasp { .. }),
                outward: matches!(goal, GripGoal::Grasp { outward: true }),
                release: *goal == GripGoal::Release,
            },
            None => Activity::Idle,
        }
    }

    /// 기록의 박자 하나: 토크가 켜졌으면 이 박자에 읽은 서보 값과 노린 자리, 꺼졌으면 마지막에 읽은 값 (노린 자리는
    /// 서보에서 읽은 목표). 힙을 쓰지 않는다.
    pub fn reading(&self) -> Reading {
        let mut reading = Reading {
            mode: None,
            count: 0,
            ids: [0; RECORD_SERVOS],
            values: [[0; SERVO_FIELDS.len()]; RECORD_SERVOS],
        };
        let mut put = |id: u8, state: &Snapshot, target: Option<i32>| {
            if reading.count < RECORD_SERVOS {
                reading.ids[reading.count] = id;
                reading.values[reading.count] = record::servo_values(state, target);
                reading.count += 1;
            }
        };
        let mode = match &self.power {
            Power::On(run) => {
                for (id, state) in run.states() {
                    put(*id, state, run.intended_of(*id));
                }
                Some(record::mode_code(run.mode()))
            }
            _ => {
                for (id, state) in &self.states {
                    put(*id, state, None);
                }
                None
            }
        };
        reading.mode = mode;
        reading
    }

    /// 상태로 낼 날 값.
    pub fn view(&self) -> View {
        let mut q = [f64::NAN; 6];
        let mut targets = [f64::NAN; 6];
        let mut gripper = None;
        match &self.power {
            Power::On(run) => {
                for (k, angle) in run.measured().into_iter().enumerate().take(6) {
                    q[k] = angle.unwrap_or(f64::NAN);
                }
                for (k, target) in run.targets().iter().enumerate().take(6) {
                    targets[k] = *target;
                }
                if let Some((width, grip)) = run.gripper() {
                    gripper = Some(GripperView {
                        width,
                        target: self.grip_target,
                        grip: match grip {
                            Grip::Idle => ApiGrip::Idle,
                            Grip::Moving => ApiGrip::Moving,
                            Grip::Reached(_) => ApiGrip::Reached,
                            Grip::Grasped(_) => ApiGrip::Grasped,
                        },
                        held: match grip {
                            Grip::Grasped(width_mm) => Some(HeldGrip {
                                outward: self.grip_outward,
                                width_mm,
                            }),
                            _ => None,
                        },
                    });
                }
            }
            Power::Off(joints) => {
                for (id, state) in &self.states {
                    let k = usize::from(*id).wrapping_sub(1);
                    if k < 6
                        && let Some(angle) = joints
                            .servo(*id)
                            .ok()
                            .and_then(|servo| servo.angle_at(state.position))
                    {
                        q[k] = angle;
                    }
                }
                targets = q;
            }
            Power::Bus(_) | Power::Taken => {}
        }
        let monitor = match &self.power {
            Power::On(run) => run.heat(),
            _ => &self.heat,
        };
        View {
            temperatures: monitor.temperatures().to_vec(),
            heat: monitor.state(&Limits::of(&self.settings.run_loop)),
            hottest: monitor.hottest().map(|(id, _)| id),
            phase: self.phase,
            safety: self.safety,
            motion: self.motion(),
            mode: self.mode,
            control: self.control.clone(),
            speed: self.speed,
            torque_on: self.torque_on(),
            running: self.running.as_ref().and_then(|running| running.cmd),
            queued: self.queue.len() + self.waiting.len() + usize::from(self.planning.is_some()),
            q,
            targets,
            servos: match &self.power {
                Power::On(run) => run.states().to_vec(),
                _ => self.states.clone(),
            },
            gripper,
            jog: if self.api_owner() {
                self.api_jog.status
            } else {
                self.jog.as_ref().map_or_else(
                    || PadJog::new(self.settings.jog).status(),
                    JogSession::status,
                )
            },
            jog_input: if self.api_owner() && self.jog.is_some() {
                self.api_jog.pushing(self.now)
            } else {
                None
            },
            jog_near: self.jog.as_ref().and_then(JogSession::near).cloned(),
            tool: self.installation.tool.clone(),
            reason: self.reason.as_ref().map(|entry| entry.reason.clone()),
            enable: self.control.clone().filter(|_| self.enable_held()),
            lock: self.lock.as_ref().map(|(state, _)| state.clone()),
            payload: self.payload.clone(),
        }
    }

    /// 조종권을 쥔 손님의 허용이 살아 있는가: 게임패드는 LT, API 손님은 [`ENABLE_TIMEOUT`] 안에 온 허용 신호
    /// (0048의 2: 컨트롤러 안에서는 "쥐었나" 한 값이다).
    pub fn enable_held(&self) -> bool {
        match &self.control {
            Some(owner) if owner.kind == ClientKind::Gamepad => self.pad.held,
            Some(owner) => owner.session.is_some_and(|session| self.api_held(session)),
            None => false,
        }
    }

    // ===== 허용과 까닭 (0048의 2, 3) =====

    /// API 손님의 허용 신호가 [`ENABLE_TIMEOUT`] 안에 왔다.
    fn api_held(&self, session: u64) -> bool {
        self.enables
            .get(&session)
            .is_some_and(|at| self.now - at <= ENABLE_TIMEOUT)
    }

    /// 조종권을 쥔 쪽이 API 손님이다 (게임패드가 아니다).
    fn api_owner(&self) -> bool {
        self.control
            .as_ref()
            .is_some_and(|owner| owner.kind != ClientKind::Gamepad)
    }

    /// 수동 모드다: 새 움직임(이동, 계획, 켜고 끄는 흐름)을 사람 쪽 한계로 계획한다 (0032의 관절마다 이동 한계 5).
    fn manual(&self) -> bool {
        self.mode == ControlMode::Manual
    }

    /// 이 손님의 움직임에 허용이 걸린다: 수동 모드의 펜던트 (0048의 2). 게임패드는 LT로 따로 본다.
    fn gated(&self, client: &Client) -> bool {
        client.kind == ClientKind::Pendant && self.mode == ControlMode::Manual
    }

    /// 허용이 걸린 손님이면 지금 허용 신호가 살아 있어야 한다.
    fn check_enable(&self, client: &Client) -> Result<(), Refusal> {
        if self.gated(client) && !client.session.is_some_and(|s| self.api_held(s)) {
            return Err((
                ReplyCode::BadState,
                "허용을 누른 채 보낸다 (수동 모드의 펜던트는 허용을 누르는 동안만 움직인다)"
                    .to_owned(),
            ));
        }
        Ok(())
    }

    /// 허용 신호: 누름이면 받은 때를 적고, 누르기 시작했으면 조종권을 가져온다. 뗌이면 지운다 (다음 박자에
    /// [`Arm::watch_enable`]이 허용이 걸린 움직임을 세운다).
    fn enable_by(&mut self, client: &Client, held: bool) -> Result<(), Refusal> {
        if !human_side(client.kind) {
            return Err((
                ReplyCode::BadState,
                "허용은 사람 쪽(펜던트, 명령 줄 도구, 시험)만 보낸다".to_owned(),
            ));
        }
        let Some(session) = client.session else {
            return Err((ReplyCode::BadState, "연결 번호가 없다".to_owned()));
        };
        if !held {
            self.enables.remove(&session);
            return Ok(());
        }
        let rising = !self.api_held(session);
        self.enables.insert(session, self.now);
        if rising {
            if !self.holds_control(client) {
                // 사람 쪽은 언제든 가져간다: 하던 움직임은 서고 줄은 비운다 (0047의 3)
                let _ = self.take_control(client);
            }
            // 허용을 누를 때 이미 밀고 있던 조그는 놓았다 다시 밀어야 간다
            if self.api_jog.pushing(self.now).is_some() {
                self.api_jog.disarmed = true;
            }
        }
        Ok(())
    }

    /// 조종하는 쪽의 허용을 본다: 끊긴 신호를 지우고, 놓이거나 끊긴 순간 허용이 걸린 움직임을 길 위에 세운다.
    fn watch_enable(&mut self) {
        let now = self.now;
        let owner_session = self.control.as_ref().and_then(|owner| owner.session);
        let stale: Vec<u64> = self
            .enables
            .iter()
            .filter(|(_, at)| now - **at > ENABLE_TIMEOUT)
            .map(|(session, _)| *session)
            .collect();
        let mut lost = false;
        for session in stale {
            self.enables.remove(&session);
            lost |= Some(session) == owner_session;
        }
        let held = self.enable_held();
        let was = std::mem::replace(&mut self.enable_was, held);
        if held || !was {
            return;
        }
        let Some(owner) = self.control.clone() else {
            return;
        };
        let cause = if lost {
            PauseCause::SignalLost
        } else {
            PauseCause::Released
        };
        self.pause_for_enable(&owner, cause);
    }

    /// 허용이 놓이거나 끊겼다: 허용이 걸린 흐름과 줄을 길 위에 세우고(멈춤) 이어서를 기다린다. 조그는 조그 단계가
    /// 세운다. 세운 것이 있거나 조그가 끊겼으면 까닭과 멈춤 이벤트를 낸다.
    fn pause_for_enable(&mut self, owner: &Client, cause: PauseCause) {
        let mut stopped = false;
        if let Some(Procedure::Wake { hold, waiting, .. } | Procedure::Rest { hold, waiting, .. }) =
            &mut self.procedure
            && *hold
            && !*waiting
        {
            *waiting = true;
            stopped = true;
        }
        let line = self.running.is_some()
            || !self.queue.is_empty()
            || !self.waiting.is_empty()
            || self.planning.is_some();
        if self.gated(owner) && line && !self.paused {
            self.paused = true;
            stopped = true;
        }
        let jogging = matches!(self.loop_mode(), Some(LoopMode::Jogging));
        if stopped
            && let Power::On(run) = &mut self.power
            && run.mode() == &LoopMode::Moving
        {
            let _ = run.pause();
        }
        if !(stopped || (jogging && cause == PauseCause::SignalLost)) {
            return;
        }
        let (kind, text) = match cause {
            PauseCause::Released => (ReasonKind::EnableReleased, RELEASED_TEXT),
            PauseCause::SignalLost => (ReasonKind::EnableLost, LOST_TEXT),
        };
        self.set_reason(kind, text.to_owned(), None, Some(owner.clone()));
        self.event(Event::Paused {
            cause,
            by: owner.clone(),
            detail: text.to_owned(),
        });
    }

    /// 허용으로(또는 멈춤 명령으로) 선 흐름을 이어 간다 (게임패드는 LT를 쥔 채 홈, API는 허용을 누른 채 이어서나
    /// 같은 명령).
    fn continue_procedure(&mut self) -> Result<(), String> {
        if self.procedure.is_none() {
            return Err("이어 갈 흐름이 없다".to_owned());
        }
        // 실행 루프가 이어 가지 못하면 선 채로 둔다 (기다림을 먼저 풀면 다시 이어 갈 길이 없어진다)
        if let Power::On(run) = &mut self.power
            && run.mode() == &LoopMode::Paused
        {
            run.continue_motion()?;
        }
        if let Some(Procedure::Wake { waiting, .. } | Procedure::Rest { waiting, .. }) =
            &mut self.procedure
        {
            *waiting = false;
        }
        self.paused = false;
        self.clear_reason(&[ReasonKind::EnableReleased, ReasonKind::EnableLost]);
        Ok(())
    }

    /// 허용이 놓여 선 흐름이다.
    fn procedure_waiting(&self) -> bool {
        matches!(
            &self.procedure,
            Some(Procedure::Wake { waiting: true, .. } | Procedure::Rest { waiting: true, .. })
        )
    }

    /// 까닭을 둔다. 보호 정지나 고장 동안에는 그 까닭만 바꾼다 (다른 일이 덮지 않게).
    fn set_reason(
        &mut self,
        kind: ReasonKind,
        detail: String,
        joint: Option<u8>,
        by: Option<Client>,
    ) {
        let safety_kind = matches!(
            kind,
            ReasonKind::ProtectiveStop | ReasonKind::Overheat | ReasonKind::Fault
        );
        if self.safety != Safety::Normal && !safety_kind {
            return;
        }
        // 같은 까닭이면 생긴 때를 그대로 둔다 (꺼짐에서 0.1초마다 서보를 읽는 것 등)
        if self.reason.as_ref().is_some_and(|entry| {
            entry.reason.kind == kind && entry.reason.detail == detail && entry.until.is_none()
        }) {
            return;
        }
        let until = (kind == ReasonKind::ClientAction).then_some(self.now + CLIENT_ACTION_FOR);
        self.reason = Some(ReasonEntry {
            reason: Reason {
                kind,
                detail,
                joint,
                by,
                at_ms: self.clock_ms,
            },
            until,
        });
    }

    /// 지금 까닭이 이 종류면 지운다.
    fn clear_reason(&mut self, kinds: &[ReasonKind]) {
        if self
            .reason
            .as_ref()
            .is_some_and(|entry| kinds.contains(&entry.reason.kind))
        {
            self.reason = None;
        }
    }

    /// 새 움직임을 받았다: 지나간 일의 까닭(막힘, 조그가 섬, 허용을 놓음 등)을 지운다. 보호 정지·고장과 서보 전원은
    /// 그 일이 풀릴 때 지운다.
    fn clear_passing_reason(&mut self) {
        self.clear_reason(&[
            ReasonKind::CheckFailed,
            ReasonKind::EnableReleased,
            ReasonKind::EnableLost,
            ReasonKind::Blocked,
            ReasonKind::JogStopped,
            ReasonKind::Seated,
            ReasonKind::HoldingObject,
            ReasonKind::ClientAction,
            ReasonKind::Other,
        ]);
    }

    /// 손님이 한 일의 까닭은 10초 뒤 빠진다.
    fn expire_reason(&mut self) {
        if self
            .reason
            .as_ref()
            .and_then(|entry| entry.until)
            .is_some_and(|until| self.now >= until)
        {
            self.reason = None;
        }
    }

    /// 까닭의 글 (없으면 `fallback`).
    fn reason_text(&self, fallback: &str) -> String {
        self.reason
            .as_ref()
            .map_or_else(|| fallback.to_owned(), |entry| entry.reason.detail.clone())
    }

    /// 번호 없는 입력을 받지 않았다: 거절 이벤트를 낸다. 같은 손님의 같은 거절은 [`REFUSAL_REPEAT`] 안에 다시 내지
    /// 않는다 (50 ms마다 오는 조그).
    fn refuse_input(&mut self, by: &Client, input: &str, detail: String) {
        if let Some((session, last_input, last_detail, at)) = &mut self.last_refusal
            && *session == by.session
            && last_input == input
            && *last_detail == detail
            && self.now - *at < REFUSAL_REPEAT
        {
            *at = self.now;
            return;
        }
        self.last_refusal = Some((by.session, input.to_owned(), detail.clone(), self.now));
        self.outputs
            .notes
            .push(format!("{} 거절 ({}): {detail}", input, by.name));
        self.event(Event::Refused {
            by: by.clone(),
            input: input.to_owned(),
            detail,
        });
    }

    // ===== 명령 =====

    fn answer(&mut self, cmd: CommandRef, answer: Reply) {
        self.outputs.replies.push((cmd.session, cmd.id, answer));
    }

    fn event(&mut self, event: Event) {
        self.outputs.events.push(event);
    }

    fn holds_control(&self, client: &Client) -> bool {
        self.control
            .as_ref()
            .is_some_and(|owner| same_client(owner, client))
    }

    fn set_control(&mut self, owner: Option<Client>) {
        let same = match (&self.control, &owner) {
            (None, None) => true,
            (Some(a), Some(b)) => same_client(a, b),
            _ => false,
        };
        if !same {
            self.control = owner.clone();
            self.event(Event::ControlChanged { owner });
            // 조그와 그 고름은 조종하는 쪽의 것이다: 주인이 바뀌면 끝내고 처음으로 돌린다 (0048의 4)
            self.end_jog();
            self.api_jog = ApiJogInput::new(self.settings.jog);
        }
    }

    fn set_mode(&mut self, mode: ControlMode) {
        if self.mode != mode {
            self.mode = mode;
            self.event(Event::ModeChanged { mode });
        }
    }

    fn set_phase(&mut self, phase: Phase, detail: Option<String>) {
        if self.phase != phase || detail.is_some() {
            self.phase = phase;
            self.event(Event::PhaseChanged { phase, detail });
        }
    }

    /// 조종권을 받는다: 비었으면 누구나, 쥔 쪽이 있으면 사람 쪽만 가져간다 (하던 움직임은 서고 줄은 비운다). 사람
    /// 쪽이 응용에게서 가져가면 사람 확인 잠금이 걸린다 (끼어들기, 0050의 7).
    fn take_control(&mut self, client: &Client) -> Reply {
        if self.holds_control(client) {
            return ok();
        }
        let mut from_app = false;
        if let Some(owner) = &self.control {
            if !human_side(client.kind) {
                return reply(
                    ReplyCode::NoControl,
                    format!("{}가 조종권을 쥐고 있다", owner.name),
                );
            }
            from_app = !human_side(owner.kind);
            self.halt("조종권을 사람 쪽이 가져갔다");
            self.set_reason(
                ReasonKind::ClientAction,
                format!("조종권을 가져갔다 ({})", client.name),
                None,
                Some(client.clone()),
            );
        }
        self.set_control(Some(client.clone()));
        if from_app {
            self.engage_lock("사람 쪽이 응용에게서 조종권을 가져갔다", &client.name);
        }
        ok()
    }

    /// 지금 조종권을 응용 쪽이 쥐었다.
    fn app_controls(&self) -> bool {
        self.control
            .as_ref()
            .is_some_and(|owner| !human_side(owner.kind))
    }

    // ===== 사람 확인 잠금 (0050의 7, 0046의 8) =====

    /// 잠금을 건다. 이미 걸려 있으면 그대로 둔다 (건 때와 까닭을 바꾸지 않는다: 푸는 조건의 1초가 다시 시작하지
    /// 않게). 응용 쪽이 조종하던 움직임은 세우고 줄을 버린다. 사람 쪽이 조종하는 움직임은 그대로 둔다.
    fn engage_lock(&mut self, reason: &str, by: &str) {
        if self.lock.is_some() {
            return;
        }
        if self.app_controls() {
            self.halt("사람 확인 잠금이 걸렸다");
        }
        let state = LockState {
            reason: reason.to_owned(),
            by: by.to_owned(),
            since_ms: self.clock_ms,
        };
        self.lock = Some((state, self.now));
        self.outputs
            .notes
            .push(format!("사람 확인 잠금을 걸었다: {reason} ({by})"));
        self.event(Event::Locked {
            reason: reason.to_owned(),
            by: by.to_owned(),
        });
    }

    /// 잠금 걸기: 누구나 조종권 없이 건다 (움직임을 막기만 한다).
    fn lock_by(&mut self, client: &Client, reason: &str) -> Reply {
        let reason = reason.trim();
        if reason.is_empty() || reason.chars().count() > LOCK_REASON_LIMIT {
            return reply(
                ReplyCode::BadValue,
                format!("잠금의 까닭을 글로 준다 ({LOCK_REASON_LIMIT}자까지)"),
            );
        }
        if let Some((lock, _)) = &self.lock {
            return Reply {
                code: ReplyCode::Ok,
                detail: Some(format!(
                    "이미 걸려 있다 ({}, {}): 그대로 둔다",
                    lock.reason, lock.by
                )),
                result: None,
            };
        }
        self.engage_lock(reason, &client.name);
        ok()
    }

    /// 잠금을 푼다: 걸려 있고, 팔이 서 있고(일어나거나 쉬러 가는 중도 아니고), 건 지 [`UNLOCK_AFTER`]가 지났을
    /// 때만. `via`는 버스의 사람 확인 키에 실린 이름이다 (로봇 모듈이 넘긴 것).
    fn unlock(&mut self, by: &Client, via: Option<String>) -> Result<(), String> {
        let Some((_, since)) = &self.lock else {
            return Err("사람 확인 잠금이 걸려 있지 않다".to_owned());
        };
        let held = self.now - since;
        if self.motion() != Motion::Still || self.procedure.is_some() {
            return Err("팔이 서 있을 때 잠금을 푼다".to_owned());
        }
        if held < UNLOCK_AFTER {
            return Err(format!(
                "잠금은 건 지 {UNLOCK_AFTER:.0}초가 지난 뒤에 푼다 ({held:.1}초 지났다)"
            ));
        }
        self.lock = None;
        let place = via
            .as_ref()
            .map_or_else(String::new, |name| format!(", {name}"));
        self.outputs
            .notes
            .push(format!("사람 확인 잠금을 풀었다 ({}{place})", by.name));
        self.event(Event::Unlocked {
            by: by.clone(),
            via,
        });
        Ok(())
    }

    /// 잠금 풀기: 사람 쪽(펜던트의 확인, 명령 줄 도구, 시험)만 한다. 게임패드는 A 1초다 ([`Arm::handle_pad`]).
    fn unlock_by(&mut self, client: &Client) -> Reply {
        if !human_side(client.kind) {
            return reply(
                ReplyCode::BadState,
                "잠금 풀기는 사람 쪽(펜던트, 명령 줄 도구)만 한다: 응용 화면의 확인은 버스의 사람 확인 키로 온다",
            );
        }
        match self.unlock(client, None) {
            Ok(()) => ok(),
            Err(why) => reply(ReplyCode::BadState, why),
        }
    }

    /// 사람 확인 넘기기: 로봇 모듈만 한다 (버스의 사람 확인 키를 받았을 때, 0050의 7).
    fn relay_confirm_by(&mut self, client: &Client, by: &str) -> Reply {
        if client.kind != ClientKind::RobotModule {
            return reply(
                ReplyCode::BadState,
                "사람 확인 넘기기는 로봇 모듈만 한다 (버스의 사람 확인 키를 받았을 때)",
            );
        }
        let by = by.trim();
        if by.is_empty() {
            return reply(ReplyCode::BadValue, "사람이 누른 곳의 이름을 준다");
        }
        match self.unlock(client, Some(by.to_owned())) {
            Ok(()) => ok(),
            Err(why) => reply(ReplyCode::BadState, why),
        }
    }

    /// 응용 쪽은 잠금이 걸린 동안 움직이는 명령을 받지 않는다 (답 `locked`). 사람 쪽은 그대로 된다.
    fn check_lock(&self, client: &Client) -> Result<(), Refusal> {
        match &self.lock {
            Some((lock, _)) if !human_side(client.kind) => Err((
                ReplyCode::Locked,
                format!(
                    "사람 확인 잠금이 걸려 있다 ({}, {}): 사람 쪽 신호로 풀린 뒤에 받는다",
                    lock.reason, lock.by
                ),
            )),
            _ => Ok(()),
        }
    }

    // ===== 든 짐 (0050의 8) =====

    /// 든 짐 알리기: 조종권을 쥔 손님만. 토크가 켜졌으면 팔이 서 있을 때만 실행 루프에 넣는다 (실제 관절 각은
    /// 그대로 두고 서보 목표를 다시 셈한다). 꺼짐에서는 두었다가 일어날 때 넣는다.
    fn payload_by(&mut self, client: &Client, payload: Option<ApiPayload>) -> Reply {
        if !self.holds_control(client) {
            return reply(ReplyCode::NoControl, "조종권이 없다 (조종권 받기 먼저)");
        }
        if let Some(payload) = &payload
            && let Err(why) = check_payload(payload)
        {
            return reply(ReplyCode::BadValue, why);
        }
        if self.procedure.is_some() {
            return reply(ReplyCode::BadState, "일어나거나 쉬러 가는 중이다");
        }
        if let Power::On(run) = &mut self.power {
            if run.mode() != &LoopMode::Holding {
                return reply(ReplyCode::BadState, "든 짐은 팔이 서 있을 때 알린다");
            }
            if let Err(why) = run.set_payload(payload.as_ref().map(si_payload)) {
                return reply(ReplyCode::BadState, why);
            }
        }
        let text = match &payload {
            Some(p) => format!(
                "든 짐: {:.2} g, 무게 중심 {:?} mm ({})",
                p.mass_g, p.center_mm, client.name
            ),
            None => format!("든 짐을 지웠다 ({})", client.name),
        };
        self.outputs.notes.push(text);
        self.payload = payload;
        ok()
    }

    fn release_control_by(&mut self, client: &Client) -> Reply {
        if !self.holds_control(client) {
            return reply(ReplyCode::NoControl, "조종권을 쥐고 있지 않다");
        }
        self.halt("조종권을 놓았다");
        self.set_control(None);
        ok()
    }

    fn set_mode_by(&mut self, client: &Client, mode: ControlMode) -> Reply {
        if !human_side(client.kind) {
            return reply(
                ReplyCode::BadState,
                "모드는 사람 쪽(펜던트, 게임패드, 명령 줄 도구)만 바꾼다",
            );
        }
        if mode == ControlMode::Manual && self.app_controls() {
            // 응용의 움직임은 자동 모드에서만 받는다: 쥔 응용을 세우고 조종권을 푼다. 사람이 응용을 끊었으니 잠금이
            // 걸린다 (끼어들기, 0050의 7): 수동에서 조그한 뒤 자동으로 돌려도 사람이 확인하기 전에는 응용이 움직이지
            // 않는다
            self.halt("수동 모드로 바꿨다");
            self.set_control(None);
            self.engage_lock("사람 쪽이 수동 모드로 바꿔 응용을 세웠다", &client.name);
        }
        self.set_mode(mode);
        ok()
    }

    /// 움직이는 명령을 받아도 되는지: 켜고 끄는 명령의 조건에 더해 준비여야 한다.
    fn accept_motion(&self, client: &Client) -> Result<(), Refusal> {
        self.check_lifecycle(client)?;
        match self.phase {
            Phase::Ready => Ok(()),
            Phase::Off => Err((
                ReplyCode::BadState,
                "팔이 쉬고 있다 (토크 꺼짐): 일어나기 먼저".to_owned(),
            )),
            _ => Err((
                ReplyCode::BadState,
                "일어나거나 쉬러 가는 중이다".to_owned(),
            )),
        }
    }

    /// 일어나기. `above`면 쉬는 자세 위에서 선다 (쉬는 자세 위로 일어나기, 0050의 10): 쉬는 자세에 앉아 있을 때만
    /// 받는다. 쉬는 자세 ↔ 쉬는 자세 위는 아래팔을 선반에서 띄우는 곧은 길이라, 컨트롤러가 모르는 책상 위 물체에
    /// 닿지 않는다. 그 뒤는 로봇 모듈이 장면을 피하는 길로 간다.
    fn wake_by(&mut self, client: &Client, above: bool) -> Reply {
        // 허용으로 선 일어나기에 같은 명령: 이어 간다
        if self.phase == Phase::Waking && self.procedure_waiting() {
            return self.continue_by(client);
        }
        if let Err((code, why)) = self.check_lifecycle(client) {
            return reply(code, why);
        }
        if self.phase != Phase::Off {
            return reply(ReplyCode::BadState, "꺼짐이 아니다");
        }
        if above && let Err(why) = self.seated_off() {
            return reply(ReplyCode::BadState, why);
        }
        let hold = self.gated(client);
        match self.wake(hold, above) {
            Ok(()) => ok(),
            Err(why) => reply(ReplyCode::BadState, why),
        }
    }

    /// 꺼짐에서 쉬는 자세에 앉아 있나 (쉬는 자세 위로 일어나기의 조건): 읽은 각이 쉬는 자세에서 관절마다 앉는 폭
    /// 안이다. 꺼짐의 상태는 보정 전 서보 각이라, 실물에서 서보 각으로 맞춘 쉬는 자세(로봇 설정의 `servo_poses`)와
    /// 견준다 (그렇게 적지 않았으면 관절 각의 쉬는 자세).
    fn seated_off(&self) -> Result<(), String> {
        let rest = self
            .settings
            .servo_poses
            .get("rest")
            .copied()
            .unwrap_or(self.rest);
        let within = self.settings.seat_within();
        let q = self.view().q;
        let mut worst: Option<(usize, f64)> = None;
        for k in 0..6 {
            let off = (q[k] - rest[k]).abs();
            if !off.is_finite() {
                return Err(format!(
                    "J{}의 각을 읽지 못해 쉬는 자세에 앉았는지 모른다",
                    k + 1
                ));
            }
            if off > within && worst.is_none_or(|(_, w)| off > w) {
                worst = Some((k, off));
            }
        }
        match worst {
            Some((k, off)) => Err(format!(
                "쉬는 자세에 앉아 있지 않다: J{} {:.1}°가 쉬는 자세에서 {:.1}° 떨어졌다 (앉는 폭 {:.1}°). 사람 쪽 일어나기로 일으킨다",
                k + 1,
                q[k].to_degrees(),
                off.to_degrees(),
                within.to_degrees()
            )),
            None => Ok(()),
        }
    }

    /// 허용으로 선 흐름을 이어 간다 (조종권을 쥐고 허용을 누른 채).
    fn continue_by(&mut self, client: &Client) -> Reply {
        if !self.holds_control(client) {
            return reply(ReplyCode::NoControl, "조종권이 없다");
        }
        if let Err((code, why)) = self.check_enable(client) {
            return reply(code, why);
        }
        match self.continue_procedure() {
            Ok(()) => ok(),
            Err(why) => reply(ReplyCode::BadState, why),
        }
    }

    /// 지금 뜨겁고 보호 정지 중이다 (확인 전): 서보가 쉬는 기준에 닿아 알림 기준 아래로 식지 않았고, 팔은 보호
    /// 정지로 서 있다. 멈춘 까닭은 따지지 않는다: 끊김이나 다시 뜸으로 선 뒤에 뜨거워진 팔도 같다.
    pub fn hot_stop(&self) -> bool {
        self.safety == Safety::Stopped
            && matches!(&self.power, Power::On(run) if run.resting().is_some())
    }

    /// 쉬러 가는 중이다 (쉬러 가기의 흐름이 돈다).
    fn retreating(&self) -> bool {
        matches!(self.procedure, Some(Procedure::Rest { .. }))
    }

    /// 실행 루프에 뜨거워도 가라고 허락하는가 ([`RunLoop::pass_heat`], 박자마다 넘긴다): 쉬러 가는 동안, 그리고
    /// 뜨겁고 보호 정지 중인 팔의 조종권을 사람 쪽 손님이 쥔 동안이다 (그동안 받는 것은 쉬러 가기, 조그, 그리퍼
    /// 열기뿐이다, [`Arm::check_hot_escape`]). 그 밖에는 실행 루프가 쉬는 기준에서 세우고 받지 않는다.
    fn heat_pass(&self) -> bool {
        self.retreating()
            || (self.hot_stop()
                && self
                    .control
                    .as_ref()
                    .is_some_and(|owner| human_side(owner.kind)))
    }

    /// 뜨겁고 보호 정지 중인 팔을 사람 쪽이 움직이는 조건 (쉬러 가기, 조그, 그리퍼 열기): 사람 쪽이고, 하는 흐름이
    /// 없고, 조종권을 쥐었고, 허용이 걸린 손님이면 허용을 누르고 있다 (확인 전이라 응용은 움직이지 못한다).
    fn check_hot_escape(&self, client: &Client) -> Result<(), Refusal> {
        if !human_side(client.kind) {
            return Err((
                ReplyCode::BadState,
                "뜨거워 선 팔은 사람 쪽만 움직인다 (쉬러 가기, 조그, 그리퍼 열기)".to_owned(),
            ));
        }
        if self.procedure.is_some() {
            return Err((
                ReplyCode::BadState,
                "일어나거나 쉬러 가는 중이다".to_owned(),
            ));
        }
        if !self.holds_control(client) {
            return Err((
                ReplyCode::NoControl,
                "조종권이 없다 (조종권 받기 먼저)".to_owned(),
            ));
        }
        self.check_enable(client)
    }

    /// 켜고 끄는 명령의 공통 조건: 정상이고, 하는 흐름이 없고, 조종권을 쥐었고, 응용이면 자동 모드이고, 허용이 걸린
    /// 손님이면 허용을 누르고 있다.
    fn check_lifecycle(&self, client: &Client) -> Result<(), Refusal> {
        if self.safety != Safety::Normal {
            return Err((
                ReplyCode::BadState,
                format!(
                    "{}: 사람이 확인한 뒤에 받는다",
                    self.reason_text("멈춤이나 고장")
                ),
            ));
        }
        if self.procedure.is_some() {
            return Err((
                ReplyCode::BadState,
                "일어나거나 쉬러 가는 중이다".to_owned(),
            ));
        }
        if !self.holds_control(client) {
            return Err((
                ReplyCode::NoControl,
                "조종권이 없다 (조종권 받기 먼저)".to_owned(),
            ));
        }
        if !human_side(client.kind) && self.mode != ControlMode::Auto {
            return Err((
                ReplyCode::BadState,
                "수동 모드에서는 응용의 움직임을 받지 않는다 (사람 쪽이 자동 모드로 바꾼다)"
                    .to_owned(),
            ));
        }
        self.check_lock(client)?;
        self.check_enable(client)
    }

    fn rest_by(
        &mut self,
        client: &Client,
        cmd: Option<CommandRef>,
        shutdown: bool,
    ) -> Option<Reply> {
        // 허용으로 선 쉬러 가기에 같은 명령: 이어 간다
        if self.phase == Phase::Resting && self.procedure_waiting() {
            return Some(self.continue_by(client));
        }
        // 뜨겁고 보호 정지 중인 팔은 사람이 확인하기 전에도 쉬러 보낸다: 식은 뒤에야 확인을 받는데, 짐이 큰 자세에서
        // 서서 버티면 식지 않고 더 오른다 (2026-12-04). 컨트롤러는 바깥 물체를 몰라, 보내는 것은 팔을 보는 사람 쪽이다
        let check = if self.hot_stop() {
            self.check_hot_escape(client)
        } else {
            self.check_lifecycle(client)
        };
        if let Err((code, why)) = check {
            return Some(reply(code, why));
        }
        if self.phase != Phase::Ready {
            return Some(reply(ReplyCode::BadState, "준비가 아니다"));
        }
        let hold = self.gated(client);
        match self.start_rest(client.clone(), cmd, shutdown, hold) {
            Ok(()) => None, // 길을 고른 뒤에 답한다
            Err((kind, why)) => {
                if human_side(client.kind) {
                    self.set_reason(kind, why.clone(), None, Some(client.clone()));
                }
                Some(reply(ReplyCode::BadState, why))
            }
        }
    }

    fn shutdown_by(&mut self, client: &Client, cmd: Option<CommandRef>) -> Option<Reply> {
        if !human_side(client.kind) {
            return Some(reply(ReplyCode::BadState, "파이 끄기는 사람 쪽만 한다"));
        }
        match self.phase {
            Phase::Off if self.procedure.is_none() => {
                self.begin_shutdown();
                Some(ok())
            }
            Phase::Ready if self.safety == Safety::Normal && self.procedure.is_none() => {
                // 준비에서 끄면 쉬는 자세로 간다: 수동 모드의 펜던트는 허용을 누른 채 보낸다
                if let Err((code, why)) = self.check_enable(client) {
                    return Some(reply(code, why));
                }
                if !self.holds_control(client) {
                    if self.control.is_some() {
                        self.halt("파이를 끄려고 조종권을 가져갔다");
                    }
                    self.set_control(Some(client.clone()));
                }
                let hold = self.gated(client);
                match self.start_rest(client.clone(), cmd, true, hold) {
                    Ok(()) => None,
                    Err((kind, why)) => {
                        self.set_reason(kind, why.clone(), None, Some(client.clone()));
                        Some(reply(ReplyCode::BadState, why))
                    }
                }
            }
            _ => Some(reply(ReplyCode::BadState, "꺼짐이나 준비(정상)에서만 끈다")),
        }
    }

    fn recover_by(&mut self, client: &Client) -> Reply {
        if !human_side(client.kind) {
            return reply(ReplyCode::BadState, "확인은 사람 쪽만 한다");
        }
        match self.recover(client) {
            Ok(()) => ok(),
            Err(why) => reply(ReplyCode::BadState, why),
        }
    }

    fn move_by(
        &mut self,
        client: &Client,
        cmd: Option<CommandRef>,
        to: Target,
        pace: Pace,
        guard: Option<Guard>,
    ) -> Option<Reply> {
        if let Err((code, why)) = self.accept_motion(client) {
            return Some(reply(code, why));
        }
        if cmd.is_none() {
            return Some(reply(
                ReplyCode::BadValue,
                "이동에는 번호(id)가 있어야 한다",
            ));
        }
        if self.in_line() >= QUEUE_LIMIT {
            return Some(reply(
                ReplyCode::BadState,
                format!("줄이 찼다 ({QUEUE_LIMIT}개)"),
            ));
        }
        let goal = match self.goal_of(to) {
            Ok(goal) => goal,
            Err(why) => return Some(reply(ReplyCode::BadValue, why)),
        };
        if let Some(guard) = &guard
            && let Err(why) = check_guard(guard)
        {
            return Some(reply(ReplyCode::BadValue, why));
        }
        let leg = match pace {
            Pace::Line(speed) => {
                if let Some(v) = speed
                    && !(v.is_finite() && v > 0.0)
                {
                    return Some(reply(
                        ReplyCode::BadValue,
                        format!("직선 이동의 빠르기는 0보다 크다: {v} mm/s"),
                    ));
                }
                Leg::Line {
                    goal,
                    speed: speed.map(|v| v * 1e-3),
                }
            }
            Pace::Joint { speed, accel } => match Share::from_percent(speed, accel) {
                Ok(share) => Leg::Joint { goal, share },
                Err(why) => return Some(reply(ReplyCode::BadValue, why)),
            },
        };
        // 이동은 조그를 끝낸 뒤 간다 (조그 단계가 감속해 세운다)
        self.end_jog();
        self.clear_passing_reason();
        self.waiting.push_back(Pending {
            cmd,
            item: PendingItem::Move(
                leg,
                MoveExtra {
                    guard,
                    ..MoveExtra::default()
                },
            ),
        });
        self.pump_planning();
        None
    }

    /// 계획만 받기 (0050의 4): 움직이지 않고 계획해 번호와 길을 답한다. 다른 이동처럼 줄의 차례대로 계획한다 (줄에
    /// 선 이동이 있으면 그 끝 자세에서).
    fn plan_by(
        &mut self,
        client: &Client,
        cmd: Option<CommandRef>,
        motion: PlanMotion,
        precise: bool,
        from_deg: Option<[f64; 6]>,
    ) -> Option<Reply> {
        // 시작 자세를 준 계획은 들지 않고 움직이지 않는다: 조종권·모드·흐름을 보지 않는다 (사슬 물음, 0050의 4)
        let from = match from_deg {
            Some(q) if q.iter().all(|v| v.is_finite()) => Some(q.map(f64::to_radians)),
            Some(q) => {
                return Some(reply(
                    ReplyCode::BadValue,
                    format!("시작 자세는 유한한 관절 각 [°] 여섯이다: {q:?}"),
                ));
            }
            None => None,
        };
        if from.is_none()
            && let Err((code, why)) = self.accept_motion(client)
        {
            return Some(reply(code, why));
        }
        if cmd.is_none() {
            return Some(reply(
                ReplyCode::BadValue,
                "계획만 받기에는 번호(id)가 있어야 한다",
            ));
        }
        if self.in_line() >= QUEUE_LIMIT {
            return Some(reply(
                ReplyCode::BadState,
                format!("줄이 찼다 ({QUEUE_LIMIT}개)"),
            ));
        }
        let joint_share = |speed: Option<f64>, accel: Option<f64>| {
            Share::from_percent(speed, accel).map_err(|why| reply(ReplyCode::BadValue, why))
        };
        let joint_leg = |goal: Goal, share: Share, last: bool| {
            if precise && last {
                Leg::Precise { goal, share }
            } else {
                Leg::Joint { goal, share }
            }
        };
        let mut plan_guard = None;
        let (legs, speed) = match motion {
            PlanMotion::Joint {
                to,
                speed_percent,
                accel_percent,
            } => {
                let share = match joint_share(speed_percent, accel_percent) {
                    Ok(share) => share,
                    Err(answer) => return Some(answer),
                };
                let goal = match self.goal_of(to) {
                    Ok(goal) => goal,
                    Err(why) => return Some(reply(ReplyCode::BadValue, why)),
                };
                (vec![joint_leg(goal, share, true)], MoveSpeed::Joint(share))
            }
            PlanMotion::Line {
                to,
                speed_mm_s,
                guard,
            } => {
                if precise {
                    return Some(reply(
                        ReplyCode::BadValue,
                        "정밀하게 서기는 직선 이동에 쓰지 않는다",
                    ));
                }
                if let Some(guard) = &guard
                    && let Err(why) = check_guard(guard)
                {
                    return Some(reply(ReplyCode::BadValue, why));
                }
                plan_guard = guard;
                if let Some(v) = speed_mm_s
                    && !(v.is_finite() && v > 0.0)
                {
                    return Some(reply(
                        ReplyCode::BadValue,
                        format!("직선 이동의 빠르기는 0보다 크다: {v} mm/s"),
                    ));
                }
                let goal = match self.goal_of(to) {
                    Ok(goal) => goal,
                    Err(why) => return Some(reply(ReplyCode::BadValue, why)),
                };
                let speed = speed_mm_s.map(|v| v * 1e-3);
                (vec![Leg::Line { goal, speed }], MoveSpeed::Line(speed))
            }
            PlanMotion::Waypoints {
                q_deg,
                speed_percent,
                accel_percent,
                blend_mm,
            } => {
                if q_deg.is_empty() || q_deg.len() > WAYPOINT_LIMIT {
                    return Some(reply(
                        ReplyCode::BadValue,
                        format!("경유 자세는 1 ~ {WAYPOINT_LIMIT}개다: {}개", q_deg.len()),
                    ));
                }
                let share = match joint_share(speed_percent, accel_percent) {
                    Ok(share) => share,
                    Err(answer) => return Some(answer),
                };
                let blend = blend_mm.unwrap_or(0.0);
                if !(blend.is_finite() && (0.0..=MAX_BLEND_MM).contains(&blend)) {
                    return Some(reply(
                        ReplyCode::BadValue,
                        format!("모서리에서 겹치는 거리는 0 ~ {MAX_BLEND_MM} mm다: {blend}"),
                    ));
                }
                let goals: Vec<[f64; 6]> = q_deg.iter().map(|q| q.map(f64::to_radians)).collect();
                let legs = if blend > 0.0 && goals.len() > 1 {
                    // 블렌드 (0033): 모서리에서 앞뒤 이동을 겹쳐 경유 자세에서 서지 않는다
                    vec![Leg::Blend {
                        goals,
                        share,
                        blend,
                        precise,
                    }]
                } else {
                    let last = goals.len() - 1;
                    goals
                        .into_iter()
                        .enumerate()
                        .map(|(k, q)| joint_leg(Goal::Joints(q), share, k == last))
                        .collect()
                };
                (legs, MoveSpeed::Joint(share))
            }
        };
        self.waiting.push_back(Pending {
            cmd,
            item: PendingItem::Plan {
                legs,
                speed,
                session: client.session,
                precise,
                guard: plan_guard,
                from,
            },
        });
        self.pump_planning();
        None
    }

    /// 계획 실행: 줄의 차례가 오면 출발 자세를 보고 세운다 ([`Arm::queue_plan`]).
    fn run_plan_by(
        &mut self,
        client: &Client,
        cmd: Option<CommandRef>,
        plan: u64,
    ) -> Option<Reply> {
        if let Err((code, why)) = self.accept_motion(client) {
            return Some(reply(code, why));
        }
        if cmd.is_none() {
            return Some(reply(
                ReplyCode::BadValue,
                "계획 실행에는 번호(id)가 있어야 한다",
            ));
        }
        if self.in_line() >= QUEUE_LIMIT {
            return Some(reply(
                ReplyCode::BadState,
                format!("줄이 찼다 ({QUEUE_LIMIT}개)"),
            ));
        }
        if !self.plans.iter().any(|stored| stored.id == plan) {
            return Some(reply(
                ReplyCode::BadValue,
                format!("모르는 계획 번호다: {plan} (세운 계획이거나, 오래돼 버렸다)"),
            ));
        }
        self.end_jog();
        self.clear_passing_reason();
        self.waiting.push_back(Pending {
            cmd,
            item: PendingItem::Run {
                plan,
                session: client.session,
            },
        });
        self.pump_planning();
        None
    }

    /// 들고 있는 계획을 줄에 세운다: 같은 손님의 계획이고, 출발 자세가 계획한 때와 같아야 한다.
    fn queue_plan(&mut self, cmd: Option<CommandRef>, plan: u64, session: Option<u64>) -> Reply {
        let Some(index) = self.plans.iter().position(|stored| stored.id == plan) else {
            return reply(
                ReplyCode::BadValue,
                format!("모르는 계획 번호다: {plan} (세운 계획이거나, 오래돼 버렸다)"),
            );
        };
        if self.plans[index].session != session {
            return reply(ReplyCode::BadValue, format!("다른 손님의 계획이다: {plan}"));
        }
        if self.manual() && !self.plans[index].planned.human {
            return reply(
                ReplyCode::BadState,
                format!(
                    "자동 모드에서 세운 계획이다: {plan} (수동 모드는 사람 쪽 한계로 다시 계획한다, 0032)"
                ),
            );
        }
        let start = self.plan_end.unwrap_or_else(|| self.current_target());
        let moved = start
            .iter()
            .zip(&self.plans[index].start)
            .fold(0.0_f64, |m, (a, b)| m.max((a - b).abs()));
        if moved > SAME_START {
            return reply(
                ReplyCode::BadState,
                format!(
                    "계획한 뒤 출발 자세가 바뀌었다 (가장 많이 {:.2}°): 다시 계획한다",
                    moved.to_degrees()
                ),
            );
        }
        let Some(stored) = self.plans.remove(index) else {
            return reply(ReplyCode::Failed, "계획을 꺼내지 못했다");
        };
        self.plan_end = Some(stored.planned.end);
        self.queue.push_back(Queued {
            cmd,
            item: Item::Move {
                legs: stored.planned.legs.into(),
                end: stored.planned.end,
                speed: stored.speed,
                extra: Box::new(MoveExtra {
                    guard: stored.guard,
                    ..MoveExtra::default()
                }),
            },
        });
        ok()
    }

    /// 계획만 받기의 답: 번호를 매겨 계획을 들고, 길과 띠를 싣는다. `keep`이 거짓이면(시작 자세를 준 계획) 들지 않고
    /// 번호 0으로 답한다: 계획 실행으로 세울 수 없고, 들고 있는 계획을 밀어내지 않는다.
    fn store_plan(
        &mut self,
        planned: Planned,
        speed: MoveSpeed,
        session: Option<u64>,
        precise: bool,
        guard: Option<Guard>,
        keep: bool,
    ) -> Reply {
        let deg = |q: &[f64; 6]| q.map(|v| (v.to_degrees() * 1e4).round() / 1e4 + 0.0);
        let start = planned.path.first().copied().unwrap_or(planned.end);
        let duration_s = planned
            .legs
            .iter()
            .map(|trajectory| trajectory.points.last().map_or(0.0, |(t, _)| *t))
            .sum();
        let bands = if precise {
            self.bands(&planned.end)
        } else {
            Vec::new()
        };
        let id = if keep {
            self.next_plan += 1;
            self.next_plan
        } else {
            0
        };
        let answer = Answer::Plan {
            plan: id,
            start_deg: deg(&start),
            waypoints_deg: planned.stops.iter().map(deg).collect(),
            path_deg: planned.path.iter().map(deg).collect(),
            duration_s,
            nearest: planned.nearest.clone(),
            bands,
        };
        if keep {
            if self.plans.len() >= STORED_PLANS {
                self.plans.pop_front();
            }
            self.plans.push_back(StoredPlan {
                id,
                session,
                start,
                planned,
                speed,
                guard,
            });
        }
        Reply {
            code: ReplyCode::Ok,
            detail: None,
            result: Some(Box::new(answer)),
        }
    }

    /// 정밀하게 서는 자세의 버팀 토크가 든 띠 (0049의 운용 규칙). 무게 모형이 없으면(보정을 껐을 때) 보지 못한다.
    fn bands(&self, q: &[f64; 6]) -> Vec<TorqueBand> {
        let Some(masses) = self.settings.correction.masses() else {
            return Vec::new();
        };
        // 토크에는 든 짐이 든다 (0050의 4)
        let payload = self.payload.as_ref().map(si_payload);
        precise::bands(masses, &self.settings.design(), q, payload)
            .iter()
            .map(|band| TorqueBand {
                joint: band.joint,
                torque_mnm: (band.torque * 1e4).round() / 10.0,
                band_mnm: [band.band.0 * 1e3, band.band.1 * 1e3],
                detail: band.describe(),
            })
            .collect()
    }

    /// API의 목표 → 계획의 목표 (각은 rad, 길이는 m).
    fn goal_of(&self, to: Target) -> Result<Goal, String> {
        match to {
            Target::Joints { q_deg } => Ok(Goal::Joints(q_deg.map(f64::to_radians))),
            Target::Pose { xyz_mm, quat_xyzw } => {
                let rotation =
                    rotation(quat_xyzw).ok_or_else(|| format!("사원수가 틀렸다: {quat_xyzw:?}"))?;
                Ok(Goal::Tool(Pose {
                    rotation,
                    position: xyz_mm.map(|v| v * 1e-3),
                }))
            }
            Target::Named { name } => self
                .settings
                .pose(&name)
                .copied()
                .or_else(|| self.poses.get(&name).map(AppPose::q))
                .map(Goal::Joints)
                .ok_or_else(|| {
                    let names: Vec<&str> = self.settings.poses.keys().map(String::as_str).collect();
                    format!(
                        "모르는 자세 이름이다: {name} (공통 자세: {}, 응용 자세 {}개: 자세 목록으로 본다)",
                        names.join(", "),
                        self.poses.len()
                    )
                }),
            Target::Offset { frame, offset_mm } => Ok(Goal::Offset {
                tool_frame: frame == Frame::Tool,
                offset: offset_mm.map(|v| v * 1e-3),
            }),
        }
    }

    fn max_width(&self) -> f64 {
        self.settings
            .gripper
            .as_ref()
            .map_or(0.0, |gripper| gripper.max_width)
    }

    fn grip_by(
        &mut self,
        client: &Client,
        cmd: Option<CommandRef>,
        width: Option<f64>,
        goal: GripGoal,
        queued: bool,
    ) -> Option<Reply> {
        // 뜨겁고 보호 정지 중인 팔: 사람 쪽은 그리퍼를 열거나 쥔 것을 풀 수 있다 (쥔 물건을 놓고 쉬러 보낸다). 잡지는
        // 않는다
        let escape = self.hot_stop();
        let accepted = if !escape {
            self.accept_motion(client)
        } else if matches!(goal, GripGoal::Grasp { .. }) {
            Err((
                ReplyCode::BadState,
                "뜨거워 선 팔은 그리퍼를 열거나 쥔 것을 풀기만 한다 (잡지 않는다)".to_owned(),
            ))
        } else if self.phase != Phase::Ready {
            Err((ReplyCode::BadState, "준비가 아니다".to_owned()))
        } else {
            self.check_hot_escape(client)
        };
        if let Err((code, why)) = accepted {
            return Some(reply(code, why));
        }
        if cmd.is_none() {
            return Some(reply(
                ReplyCode::BadValue,
                "그리퍼 명령에는 번호(id)가 있어야 한다",
            ));
        }
        let has_gripper = matches!(&self.power, Power::On(run) if run.gripper().is_some());
        if !has_gripper {
            return Some(reply(ReplyCode::BadState, "그리퍼가 없다"));
        }
        let max = self.max_width();
        if let Some(width) = width
            && !(width.is_finite() && (0.0..=max).contains(&width))
        {
            return Some(reply(
                ReplyCode::BadValue,
                format!("그리퍼 폭은 0 ~ {max} mm다: {width}"),
            ));
        }
        if escape {
            return Some(self.grip_while_hot(width, goal, queued));
        }
        self.clear_passing_reason();
        if queued {
            if self.in_line() >= QUEUE_LIMIT {
                return Some(reply(
                    ReplyCode::BadState,
                    format!("줄이 찼다 ({QUEUE_LIMIT}개)"),
                ));
            }
            self.waiting.push_back(Pending {
                cmd,
                item: PendingItem::Grip { width, goal },
            });
            self.pump_planning();
            return None;
        }
        // 바로: 도는 그리퍼 명령이 없을 때만
        if self
            .running
            .as_ref()
            .is_some_and(|running| matches!(running.item, Item::Grip { .. }))
        {
            return Some(reply(
                ReplyCode::BadState,
                "그리퍼가 다른 명령을 하는 중이다",
            ));
        }
        let width = match self.start_grip(width, goal) {
            Ok(width) => width,
            Err((code, why)) => return Some(reply(code, why)),
        };
        if self.running.is_none() {
            self.running = Some(Running {
                cmd,
                item: Item::Grip {
                    width: Some(width),
                    goal,
                },
                since: self.now,
            });
            Some(ok())
        } else {
            // 이동이 도는 중이면 그리퍼는 따로 지켜본다: 끝을 알리지 않고 받기만 한다
            Some(reply(
                ReplyCode::Ok,
                "이동 중에 바로 움직였다 (끝 이벤트는 없다)",
            ))
        }
    }

    /// 그리퍼 명령을 실행 루프에 넘긴다 (바로, 줄에서 시작할 때, 뜨거워 선 팔): 쥔 것 풀기는 폭을 정하고(주지
    /// 않았으면 잡은 폭에서 로봇 설정의 풀기 거리만큼 반대로) 잡은 쪽의 반대인지 보며, 잡기는 가는 쪽이 명령과
    /// 맞는지 본 뒤 움직인다. 넘긴 폭을 돌려준다.
    fn start_grip(&mut self, width: Option<f64>, goal: GripGoal) -> Result<f64, Refusal> {
        let held = self.held();
        let max = self.max_width();
        let release = self
            .settings
            .gripper
            .as_ref()
            .map_or(0.0, |gripper| gripper.release);
        let Power::On(run) = &mut self.power else {
            return Err((ReplyCode::BadState, "토크가 꺼져 있다".to_owned()));
        };
        let Some((now, _)) = run.gripper() else {
            return Err((ReplyCode::BadState, "그리퍼가 없다".to_owned()));
        };
        let (width, outward) = match goal {
            GripGoal::Open => {
                let width = width.unwrap_or(max);
                (width, width > now)
            }
            GripGoal::Grasp { outward } => {
                let Some(width) = width else {
                    return Err((ReplyCode::BadValue, "잡기에는 폭이 있어야 한다".to_owned()));
                };
                if outward && width <= now {
                    return Err((
                        ReplyCode::BadValue,
                        format!("벌려 잡기는 지금 폭 {now:.1} mm보다 넓은 폭을 준다: {width} mm"),
                    ));
                }
                if !outward && width >= now {
                    return Err((
                        ReplyCode::BadValue,
                        format!("닫아 잡기는 지금 폭 {now:.1} mm보다 좁은 폭을 준다: {width} mm"),
                    ));
                }
                (width, outward)
            }
            GripGoal::Release => {
                let Some(held) = held else {
                    return Err((
                        ReplyCode::BadState,
                        "잡은 것이 없다 (쥔 것 풀기는 잡은 뒤에 한다)".to_owned(),
                    ));
                };
                let width = width.unwrap_or_else(|| {
                    let away = if held.outward { -release } else { release };
                    (held.width_mm + away).clamp(0.0, max)
                });
                let fits = if held.outward {
                    width < held.width_mm
                } else {
                    width > held.width_mm
                };
                if !fits {
                    let side = if held.outward { "벌려" } else { "닫아" };
                    return Err((
                        ReplyCode::BadValue,
                        format!(
                            "쥔 것 풀기는 잡은 쪽의 반대로 간다: {side} 잡은 폭 {:.1} mm에서 {width} mm는 맞지 않다",
                            held.width_mm
                        ),
                    ));
                }
                (width, !held.outward)
            }
        };
        run.grip(width).map_err(|why| (ReplyCode::Failed, why))?;
        self.grip_target = width;
        self.grip_outward = outward;
        Ok(width)
    }

    /// 뜨겁고 보호 정지 중인 팔의 그리퍼를 열거나 쥔 것을 푼다 ([`Arm::grip_by`]가 조건을 본 뒤): 바로만 움직인다
    /// (줄은 보호 정지 동안 돌지 않는다). 열기는 지금 폭보다 넓게만 간다. 도는 명령으로 두지 않아 끝 이벤트는 없다:
    /// 폭과 상태는 상태에 보인다.
    fn grip_while_hot(&mut self, width: Option<f64>, goal: GripGoal, queued: bool) -> Reply {
        if queued {
            return reply(
                ReplyCode::BadState,
                "뜨거워 선 팔의 그리퍼는 바로 연다 (줄에 세우지 않는다)",
            );
        }
        if goal == GripGoal::Open
            && let Power::On(run) = &self.power
            && let (Some(width), Some((now, _))) = (width, run.gripper())
            && width < now
        {
            return reply(
                ReplyCode::BadState,
                format!(
                    "뜨거워 선 팔은 그리퍼를 열기만 한다: {width} mm는 지금 폭 {now:.1} mm보다 좁다"
                ),
            );
        }
        match self.start_grip(width, goal) {
            Ok(_) if goal == GripGoal::Release => reply(
                ReplyCode::Ok,
                "뜨거워 선 팔이 쥔 것을 풀었다 (끝 이벤트는 없다)",
            ),
            Ok(_) => reply(
                ReplyCode::Ok,
                "뜨거워 선 팔의 그리퍼를 열었다 (끝 이벤트는 없다)",
            ),
            Err((code, why)) => reply(code, why),
        }
    }

    /// 잡고 있는 것 (0050의 8): 그리퍼가 막혀 서 있으면 마지막으로 간 쪽과 그 폭이다. 쥔 것 풀기는 그 반대로 간다.
    fn held(&self) -> Option<HeldGrip> {
        match &self.power {
            Power::On(run) => match run.gripper() {
                Some((_, Grip::Grasped(width_mm))) => Some(HeldGrip {
                    outward: self.grip_outward,
                    width_mm,
                }),
                _ => None,
            },
            _ => None,
        }
    }

    fn pause_by(&mut self, client: &Client) -> Reply {
        if !self.holds_control(client) {
            return reply(ReplyCode::NoControl, "조종권이 없다");
        }
        if let Power::On(run) = &mut self.power
            && run.mode() == &LoopMode::Moving
        {
            let _ = run.pause();
        }
        self.paused = true;
        ok()
    }

    fn resume_by(&mut self, client: &Client) -> Reply {
        if !self.holds_control(client) {
            return reply(ReplyCode::NoControl, "조종권이 없다");
        }
        if let Err((code, why)) = self.check_lock(client) {
            return reply(code, why);
        }
        // 뜨겁고 보호 정지 중인 팔을 쉬러 보내다 멈춘 흐름은 확인 전에도 이어 간다
        if self.safety != Safety::Normal && !(self.hot_stop() && self.retreating()) {
            return reply(
                ReplyCode::BadState,
                "멈춤이나 고장: 사람이 확인한 뒤에 받는다",
            );
        }
        if let Err((code, why)) = self.check_enable(client) {
            return reply(code, why);
        }
        // 일어나기와 쉬러 가기: 허용이나 멈춤으로 선 흐름을 이어 간다
        if self.procedure.is_some() {
            return match self.continue_procedure() {
                Ok(()) => ok(),
                Err(why) => reply(ReplyCode::BadState, why),
            };
        }
        if !self.paused {
            return reply(ReplyCode::BadState, "멈춤이 아니다");
        }
        if let Power::On(run) = &mut self.power
            && run.mode() == &LoopMode::Paused
            && let Err(why) = run.continue_motion()
        {
            return reply(ReplyCode::BadState, why);
        }
        self.paused = false;
        self.clear_reason(&[ReasonKind::EnableReleased, ReasonKind::EnableLost]);
        ok()
    }

    // ===== API 조그 (0048의 8, 0047의 4) =====

    /// API의 조그와 걸음을 받아도 되는지: 사람 쪽이고, 준비(정상)에서 흐름이 없고, 조종권을 쥐었고, 허용이 걸린
    /// 손님이면 허용을 누르고 있고, 이동 줄이 돌지 않는다 (그리퍼는 돌아도 된다). 뜨겁고 보호 정지 중인 팔도
    /// 받는다 (확인 전에 손가락을 물체 밖으로 빼고 쉬러 보낸다. 한계와 부딪힘 지킴이는 그대로다).
    fn check_jog(&self, client: &Client) -> Result<(), Refusal> {
        if !human_side(client.kind) {
            return Err((
                ReplyCode::BadState,
                "조그는 사람 쪽(펜던트, 명령 줄 도구, 시험)만 한다".to_owned(),
            ));
        }
        if self.jog_kit.is_none() {
            return Err((
                ReplyCode::BadState,
                "이 컨트롤러는 조그를 쓰지 못한다 (조그 설정이 없다)".to_owned(),
            ));
        }
        if self.hot_stop() {
            self.check_hot_escape(client)?;
        } else {
            self.check_lifecycle(client)?;
        }
        if self.phase != Phase::Ready {
            return Err((
                ReplyCode::BadState,
                "준비가 아니다 (일어나기 먼저)".to_owned(),
            ));
        }
        let moving_line = self
            .running
            .as_ref()
            .is_some_and(|running| matches!(running.item, Item::Move { .. }))
            || !self.queue.is_empty()
            || !self.waiting.is_empty()
            || self.planning.is_some();
        if moving_line {
            return Err((
                ReplyCode::BadState,
                "이동 줄이 도는 중이다: 끝나거나 정지한 뒤 조그한다".to_owned(),
            ));
        }
        Ok(())
    }

    /// API의 조그 (흐름): 받은 축과 때를 적어 두고 조그 단계를 연다. 박자마다 [`Arm::tick_api_jog`]가 넘긴다.
    fn jog_by(&mut self, client: &Client, jog: Jog) -> Result<(), Refusal> {
        self.check_jog(client)?;
        if jog.axes.iter().any(|a| !(a.is_finite() && a.abs() <= 1.0)) {
            return Err((
                ReplyCode::BadValue,
                format!("조그의 축은 -1 ~ 1이다: {:?}", jog.axes),
            ));
        }
        let speed = match jog.speed {
            horibot_api::JogSpeed::Slow => jog::Speed::Slow,
            horibot_api::JogSpeed::Normal => jog::Speed::Normal,
            horibot_api::JogSpeed::Fast => jog::Speed::Fast,
        };
        let previous = self.api_jog.status;
        self.api_jog.status = JogStatus {
            speed,
            ..jog_status_of(jog.kind, jog.frame, jog::JogMode::Move, previous)
        };
        if jog.axes.iter().all(|a| *a == 0.0) {
            self.api_jog.disarmed = false;
        }
        self.api_jog.last = Some((jog, self.now));
        Ok(())
    }

    /// API의 정밀 조그 한 걸음: 받아 두고 박자마다 하나씩 조그 단계로 넘긴다.
    fn step_by(&mut self, client: &Client, step: JogStep) -> Result<(), Refusal> {
        self.check_jog(client)?;
        if step.axes.iter().any(|a| !(-1..=1).contains(a)) || step.axes == [0; 6] {
            return Err((
                ReplyCode::BadValue,
                format!(
                    "걸음의 축은 -1, 0, 1이고 하나는 0이 아니다: {:?}",
                    step.axes
                ),
            ));
        }
        if self.api_jog.steps.len() >= STEP_LIMIT {
            return Err((
                ReplyCode::BadState,
                format!("걸음이 밀렸다 ({STEP_LIMIT}개): 앞 걸음이 끝난 뒤 누른다"),
            ));
        }
        let size = match step.size {
            horibot_api::StepSize::Small => jog::StepSize::Small,
            horibot_api::StepSize::Medium => jog::StepSize::Medium,
            horibot_api::StepSize::Large => jog::StepSize::Large,
        };
        let previous = self.api_jog.status;
        self.api_jog.status = JogStatus {
            step: size,
            ..jog_status_of(step.kind, step.frame, jog::JogMode::Step, previous)
        };
        self.api_jog.steps.push_back(step);
        Ok(())
    }

    /// API 손님의 조그를 한 박자 돌린다: 받은 걸음이나 마지막 조그를 조그 명령으로 바꿔 게임패드와 같은 조그 단계에
    /// 넘긴다. 조그가 [`JOG_TIMEOUT`] 안에 다시 오지 않았거나, 허용이 걸린 손님이 허용을 놓았으면 서 있는다.
    fn tick_api_jog(&mut self) {
        if !self.api_owner() {
            return;
        }
        let has_input = self.api_jog.last.is_some() || !self.api_jog.steps.is_empty();
        if self.jog.is_none() && !has_input {
            return;
        }
        let Some(owner) = self.control.clone() else {
            return;
        };
        let stopped = self.safety != Safety::Normal && !self.hot_stop();
        if self.phase != Phase::Ready || stopped || self.procedure.is_some() {
            self.end_jog();
            self.api_jog.last = None;
            self.api_jog.steps.clear();
            return;
        }
        let held = !self.gated(&owner) || self.enable_held();
        if !held {
            self.api_jog.steps.clear();
        }
        let now = self.now;
        // 오래된 조그는 지운다: 다시 밀면 움직인다
        if self
            .api_jog
            .last
            .as_ref()
            .is_some_and(|(_, at)| now - at > JOG_TIMEOUT)
        {
            self.api_jog.last = None;
            self.api_jog.disarmed = false;
        }
        let (Some(kit), Some(planner)) = (self.jog_kit.as_mut(), self.planner.as_mut()) else {
            return;
        };
        let Power::On(run) = &mut self.power else {
            return;
        };
        let targets = run.targets();
        if targets.len() < 6 {
            return;
        }
        let q: [f64; 6] = std::array::from_fn(|k| targets[k]);
        let tool = kit.kinematics.forward(&q).rotation;
        let facing = kit.settings.facing;
        let status = self.api_jog.status;
        let command = if let Some(step) = self.api_jog.steps.pop_front() {
            let size = kit.settings.steps[status.step.index()];
            jog::api_command(
                &status,
                &step.axes.map(f64::from),
                size,
                facing,
                &tool,
                true,
            )
        } else {
            match self.api_jog.pushing(now) {
                Some(axes) if !self.api_jog.disarmed => {
                    let size = kit.settings.speeds[status.speed.index()];
                    jog::api_command(&status, &axes, size, facing, &tool, false)
                }
                _ => JogCommand::Hold,
            }
        };
        let session = self.jog.get_or_insert_with(|| JogSession::new(kit));
        let mut console = ApiConsole {
            outputs: &mut self.outputs,
        };
        let outcome = session.tick_input(
            run,
            &mut console,
            kit,
            planner,
            now,
            JogInput::Api {
                held,
                command,
                status,
            },
        );
        let notes = session.take_notes();
        let reports = session.take_reports();
        self.outputs.notes.extend(notes);
        let jogging = run.mode() == &LoopMode::Jogging;
        self.jog_reports(&owner, reports, jogging);
        if let JogOutcome::Stop(why) = outcome {
            self.outputs.notes.push(why);
            self.end_jog();
        }
    }

    /// 조그 단계가 세우거나 받지 않은 일 → 까닭과 거절 이벤트. 다시 움직이면 조그의 까닭을 지운다.
    fn jog_reports(&mut self, owner: &Client, reports: Vec<JogReport>, jogging: bool) {
        if reports.is_empty() && jogging {
            self.clear_reason(&[ReasonKind::JogStopped, ReasonKind::Seated]);
        }
        for report in reports {
            match report {
                JogReport::Seated => {
                    self.set_reason(
                        ReasonKind::Seated,
                        jog::SEATED_REASON.to_owned(),
                        None,
                        Some(owner.clone()),
                    );
                    self.refuse_input(owner, "조그", jog::SEATED_REASON.to_owned());
                }
                JogReport::Stopped(why) => {
                    self.set_reason(ReasonKind::JogStopped, why, None, Some(owner.clone()));
                }
                JogReport::Refused(why) => self.refuse_input(owner, "조그", why),
            }
        }
    }

    fn clear_by(&mut self, client: &Client) -> Reply {
        if !self.holds_control(client) {
            return reply(ReplyCode::NoControl, "조종권이 없다");
        }
        self.drop_line("줄을 비웠다");
        ok()
    }

    /// 자세 적어 두기 (0048의 4): 움직이지 않으므로 조종권 없이 받는다. 토크가 켜졌으면 실행 루프의 목표(설치
    /// 설정의 자세와 같은 값), 꺼졌으면 서보가 읽은 각이다 (손으로 옮겨 둔 자세도 적는다).
    fn note_pose_by(&mut self, client: &Client) -> Reply {
        let q = self.view().targets;
        if q.iter().any(|v| !v.is_finite()) {
            return reply(
                ReplyCode::BadState,
                "관절 각을 다 읽지 못해 적어 두지 않았다 (서보 전원?)",
            );
        }
        self.noted(client.clone(), q);
        ok()
    }

    /// 적어 둔 자세를 기록의 글과 적어 둠 이벤트로 낸다.
    fn noted(&mut self, by: Client, q: [f64; 6]) {
        let tool = self.settings.kinematics.tool_pose(&q);
        self.outputs
            .notes
            .push(jog::mark_text(&self.settings.kinematics, &q, &by.name));
        let round = |value: f64, step: f64| (value / step).round() * step;
        self.outputs.events.push(Event::Noted {
            by,
            q_deg: q.map(|v| round(v.to_degrees(), 1e-4)),
            tcp: horibot_api::Pose {
                xyz_mm: tool.position.map(|v| round(v * 1e3, 1e-3)),
                quat_xyzw: quaternion(&tool.rotation).map(|v| round(v, 1e-7)),
            },
        });
    }

    fn speed_by(&mut self, client: &Client, percent: f64) -> Reply {
        if !self.holds_control(client) {
            return reply(ReplyCode::NoControl, "조종권이 없다");
        }
        if !(percent.is_finite() && percent > 0.0 && percent <= 100.0) {
            return reply(
                ReplyCode::BadValue,
                format!("속도 비율은 0보다 크고 100 이하 [%]다: {percent}"),
            );
        }
        self.speed = percent / 100.0;
        if let Power::On(run) = &mut self.power
            && let Err(why) = run.set_speed(self.speed)
        {
            return reply(ReplyCode::BadValue, why);
        }
        ok()
    }

    // ===== 응용 자세 (0050의 6) =====

    /// 응용 자세 넣기·고치기: 움직이지 않지만 조종권을 쥔 손님만 한다. 관절 각을 주지 않으면 지금 자세(자세 적어
    /// 두기와 같은 값)를 0.0001° 단위로 둔다.
    fn pose_set_by(&mut self, client: &Client, PoseSet { name, q_deg }: PoseSet) -> Reply {
        if !self.holds_control(client) {
            return reply(ReplyCode::NoControl, "조종권이 없다 (조종권 받기 먼저)");
        }
        if let Err(why) = self.check_app_pose_name(&name) {
            return reply(ReplyCode::BadValue, why);
        }
        let q_deg = match q_deg {
            Some(q_deg) => q_deg,
            None => {
                let q = self.view().targets;
                if q.iter().any(|v| !v.is_finite()) {
                    return reply(
                        ReplyCode::BadState,
                        "관절 각을 다 읽지 못해 지금 자세를 두지 않았다 (서보 전원?)",
                    );
                }
                self.rounded_inside(&q)
            }
        };
        if let Err(why) = self.check_soft_limits(&q_deg) {
            return reply(ReplyCode::BadValue, why);
        }
        let pose = AppPose {
            q_deg,
            by: client.name.clone(),
            at_ms: poses::now_ms(),
            calibration_hash: self.settings.correction.fingerprint().to_owned(),
        };
        let named = pose.named(&name);
        let text = format!(
            "{name} = {} ({}, 보정 {})",
            poses::degrees_text(&pose.q_deg),
            client.name,
            pose.calibration_hash
        );
        let replaced = self.poses.set(name.clone(), pose);
        let verb = if replaced { "고침" } else { "넣음" };
        self.outputs.notes.push(format!("응용 자세 {verb}: {text}"));
        self.outputs.events.push(Event::PoseChanged {
            name,
            deleted: false,
            by: client.clone(),
        });
        Reply {
            code: ReplyCode::Ok,
            detail: None,
            result: Some(Box::new(Answer::Poses { poses: vec![named] })),
        }
    }

    /// 응용 자세 지우기: 조종권을 쥔 손님만 한다.
    fn pose_delete_by(&mut self, client: &Client, name: &str) -> Reply {
        if !self.holds_control(client) {
            return reply(ReplyCode::NoControl, "조종권이 없다 (조종권 받기 먼저)");
        }
        if let Err(why) = self.check_app_pose_name(name) {
            return reply(ReplyCode::BadValue, why);
        }
        let Some(old) = self.poses.remove(name) else {
            return reply(
                ReplyCode::BadValue,
                format!("그런 응용 자세가 없다: {name}"),
            );
        };
        self.outputs.notes.push(format!(
            "응용 자세 지움: {name} (있던 값 {}, {})",
            poses::degrees_text(&old.q_deg),
            client.name
        ));
        self.outputs.events.push(Event::PoseChanged {
            name: name.to_owned(),
            deleted: true,
            by: client.clone(),
        });
        ok()
    }

    /// 자세 목록: 움직이지 않으므로 조종권 없이 받는다. 응용을 주면 그 응용의 자세만 (공통 자세는 빠진다).
    fn pose_list(&self, app: Option<&str>) -> Reply {
        if let Some(app) = app
            && let Err(why) = poses::check_app(app)
        {
            return reply(ReplyCode::BadValue, why);
        }
        let mut list: Vec<NamedPose> = Vec::new();
        if app.is_none() {
            list.extend(self.settings.poses.iter().map(|(name, q)| NamedPose {
                name: name.clone(),
                q_deg: q.map(|v| (v.to_degrees() * 1e4).round() / 1e4),
                common: true,
                by: None,
                at_ms: None,
                calibration_hash: None,
            }));
        }
        list.extend(
            self.poses
                .iter()
                .filter(|(name, _)| {
                    app.is_none_or(|app| name.split_once('/').is_some_and(|(a, _)| a == app))
                })
                .map(|(name, pose)| pose.named(name)),
        );
        list.sort_by(|a, b| a.name.cmp(&b.name));
        Reply {
            code: ReplyCode::Ok,
            detail: None,
            result: Some(Box::new(Answer::Poses { poses: list })),
        }
    }

    /// 응용 자세 이름: 규칙([`poses::check_name`])에 맞고 공통 자세가 아니다.
    fn check_app_pose_name(&self, name: &str) -> Result<(), String> {
        if self.settings.pose(name).is_some() {
            return Err(format!("공통 자세와 준비 자세는 바꾸지 않는다: {name}"));
        }
        poses::check_name(name)
    }

    /// 관절 각 [°]이 소프트 한계 안이다 (계획과 같은 어긋남까지 받는다).
    fn check_soft_limits(&self, q_deg: &[f64; 6]) -> Result<(), String> {
        if q_deg.iter().any(|v| !v.is_finite()) {
            return Err(format!("관절 각에 수가 아닌 값이 있다: {q_deg:?}"));
        }
        for (name, angle) in JOINT_NAMES.iter().zip(q_deg) {
            let joint = self.settings.joint(name).expect("뜰 때 여섯 관절을 봤다");
            let q = angle.to_radians();
            if q < joint.lower - 1e-9 || q > joint.upper + 1e-9 {
                return Err(format!(
                    "{name} {angle:.1}°가 소프트 한계 {:.1}° ~ {:.1}° 밖이다",
                    joint.lower.to_degrees(),
                    joint.upper.to_degrees()
                ));
            }
        }
        Ok(())
    }

    /// 지금 관절 각 [rad] → 0.0001° 단위의 각 [°]. 반올림이 소프트 한계를 넘기면 한계 안쪽으로 자른다 (조그로 한계에
    /// 댄 자세).
    fn rounded_inside(&self, q: &[f64; 6]) -> [f64; 6] {
        let mut q_deg = [0.0; 6];
        for ((out, name), v) in q_deg.iter_mut().zip(JOINT_NAMES).zip(q) {
            let degrees = v.to_degrees();
            let mut rounded = (degrees * 1e4).round() / 1e4;
            if let Some(joint) = self.settings.joint(name) {
                if rounded.to_radians() > joint.upper {
                    rounded = (degrees * 1e4).floor() / 1e4;
                }
                if rounded.to_radians() < joint.lower {
                    rounded = (degrees * 1e4).ceil() / 1e4;
                }
            }
            *out = rounded;
        }
        q_deg
    }

    // ===== 줄 =====

    /// 줄에 선 명령 수 (계획을 기다리는 것과 도는 것 포함)
    fn in_line(&self) -> usize {
        self.queue.len()
            + self.waiting.len()
            + usize::from(self.planning.is_some())
            + usize::from(self.running.is_some())
    }

    /// 다음 계획을 맡긴다: 한 번에 하나씩, 앞 이동의 끝 자세에서. 그리퍼 명령은 계획 없이 줄에 선다.
    fn pump_planning(&mut self) {
        while self.planning.is_none() {
            let Some(pending) = self.waiting.pop_front() else {
                return;
            };
            match pending.item {
                PendingItem::Grip { width, goal } => {
                    if let Some(cmd) = pending.cmd {
                        self.answer(cmd, ok());
                    }
                    self.queue.push_back(Queued {
                        cmd: pending.cmd,
                        item: Item::Grip { width, goal },
                    });
                }
                PendingItem::Move(leg, extra) => {
                    let start = self.plan_end.unwrap_or_else(|| self.current_target());
                    self.next_job += 1;
                    let id = self.next_job;
                    let job = Job {
                        id,
                        start,
                        routes: vec![vec![leg.clone()]],
                        human: self.manual(),
                    };
                    if let Err(why) = self.worker.request(job) {
                        if let Some(cmd) = pending.cmd {
                            self.answer(cmd, reply(ReplyCode::Failed, why));
                        }
                        continue;
                    }
                    self.planning = Some((
                        id,
                        Pending {
                            cmd: pending.cmd,
                            item: PendingItem::Move(leg, extra),
                        },
                    ));
                }
                PendingItem::Plan {
                    legs,
                    speed,
                    session,
                    precise,
                    guard,
                    from,
                } => {
                    let start = from
                        .unwrap_or_else(|| self.plan_end.unwrap_or_else(|| self.current_target()));
                    self.next_job += 1;
                    let id = self.next_job;
                    let job = Job {
                        id,
                        start,
                        routes: vec![legs.clone()],
                        human: self.manual(),
                    };
                    if let Err(why) = self.worker.request(job) {
                        if let Some(cmd) = pending.cmd {
                            self.answer(cmd, reply(ReplyCode::Failed, why));
                        }
                        continue;
                    }
                    self.planning = Some((
                        id,
                        Pending {
                            cmd: pending.cmd,
                            item: PendingItem::Plan {
                                legs,
                                speed,
                                session,
                                precise,
                                guard,
                                from,
                            },
                        },
                    ));
                }
                PendingItem::Run { plan, session } => {
                    let answer = self.queue_plan(pending.cmd, plan, session);
                    if let Some(cmd) = pending.cmd {
                        self.answer(cmd, answer);
                    }
                }
            }
        }
    }

    /// 지금 따르는 목표 [rad] (꺼짐이면 읽은 각).
    fn current_target(&self) -> [f64; 6] {
        let view_targets = |targets: &[f64]| {
            let mut q = [0.0; 6];
            for (slot, value) in q.iter_mut().zip(targets) {
                *slot = *value;
            }
            q
        };
        match &self.power {
            Power::On(run) => view_targets(run.targets()),
            _ => self.view().q,
        }
    }

    /// 일꾼의 결과를 받는다.
    fn collect_plans(&mut self) {
        while let Some((id, outcome)) = self.worker.poll() {
            if self
                .planning
                .as_ref()
                .is_some_and(|(known, _)| *known == id)
            {
                let (_, pending) = self.planning.take().expect("위에서 봤다");
                self.planned_move(pending, outcome);
                self.pump_planning();
            } else if self.procedure_job() == Some(id) {
                self.route_ready(outcome);
            }
            // 그 밖은 버린 일의 결과다
        }
    }

    fn planned_move(&mut self, pending: Pending, outcome: Outcome) {
        // 계획만 받기: 줄에 세우지 않고 들고 있다가 답한다. 시작 자세를 준 계획은 들지 않는다 (번호 0)
        if let PendingItem::Plan {
            speed,
            session,
            precise,
            guard,
            from,
            ..
        } = pending.item
        {
            let answer = match outcome {
                Ok(planned) => {
                    let keep = from.is_none();
                    self.store_plan(planned, speed, session, precise, guard, keep)
                }
                Err(Refused::BadValue(why)) => reply(ReplyCode::BadValue, why),
                Err(Refused::Blocked(why)) => reply(ReplyCode::Blocked, why),
            };
            if let Some(cmd) = pending.cmd {
                self.answer(cmd, answer);
            }
            return;
        }
        // 지킴이에 걸려 물러나는 이동: 처음 명령을 받을 때 이미 답했다
        let retreat = matches!(&pending.item, PendingItem::Move(_, extra) if extra.after.is_some());
        let (speed, extra) = match pending.item {
            PendingItem::Move(Leg::Line { speed, .. }, extra) => (MoveSpeed::Line(speed), extra),
            PendingItem::Move(
                Leg::Joint { share, .. } | Leg::Precise { share, .. } | Leg::Blend { share, .. },
                extra,
            ) => (MoveSpeed::Joint(share), extra),
            // 그리퍼 명령과 계획 실행은 계획하지 않는다 (pump_planning). 계획만 받기는 위에서 답했다
            PendingItem::Grip { .. } | PendingItem::Run { .. } | PendingItem::Plan { .. } => {
                (MoveSpeed::Joint(Share::uniform(1.0)), MoveExtra::default())
            }
        };
        match outcome {
            Ok(planned) => {
                if !retreat && let Some(cmd) = pending.cmd {
                    self.answer(cmd, reply(ReplyCode::Ok, planned.nearest.clone()));
                }
                self.plan_end = Some(planned.end);
                self.queue.push_back(Queued {
                    cmd: pending.cmd,
                    item: Item::Move {
                        legs: planned.legs.into(),
                        end: planned.end,
                        speed,
                        extra: Box::new(extra),
                    },
                });
            }
            Err(refused) if retreat => {
                let why = match refused {
                    Refused::BadValue(why) | Refused::Blocked(why) => why,
                };
                if let Some(command) = pending.cmd {
                    let trip = extra.after.as_ref().map(trip_text).unwrap_or_default();
                    self.event(Event::Failed {
                        command,
                        detail: format!(
                            "지킴이에 걸려 섰는데({trip}) 물러나는 길을 찾지 못했다: {why}"
                        ),
                    });
                }
            }
            Err(refused) => {
                // 사람 쪽의 이동이 막혔으면 까닭 카드에도 보인다 (응용은 답으로 안다)
                if let Refused::Blocked(why) = &refused
                    && let Some(owner) = self.control.clone().filter(|o| human_side(o.kind))
                {
                    self.set_reason(
                        ReasonKind::Blocked,
                        format!("가는 길이 막혔다: {why}"),
                        None,
                        Some(owner),
                    );
                }
                if let Some(cmd) = pending.cmd {
                    let answer = match refused {
                        Refused::BadValue(why) => reply(ReplyCode::BadValue, why),
                        Refused::Blocked(why) => reply(ReplyCode::Blocked, why),
                    };
                    self.answer(cmd, answer);
                }
            }
        }
    }

    /// 줄을 돌린다: 도는 명령을 지켜보고, 끝나면 다음을 시작한다.
    fn advance_queue(&mut self) {
        if self.phase != Phase::Ready || self.safety != Safety::Normal || self.procedure.is_some() {
            return;
        }
        let Power::On(run) = &mut self.power else {
            return;
        };
        // 도는 명령의 결과: 아직이면 없다. 끝났으면 낼 이벤트(번호가 없는 명령은 없다), 못 끝냈으면 까닭
        let mut result: Option<Result<Option<Event>, String>> = None;
        // 지킴이에 걸려 섰다: 까닭, 이동의 몫, 끝 자세, 빠르기
        let mut tripped: Option<(GuardHit, MoveExtra, [f64; 6], MoveSpeed)> = None;
        let paused = self.paused;
        if let Some(running) = &mut self.running {
            let cmd = running.cmd;
            match &mut running.item {
                Item::Move {
                    legs,
                    end,
                    speed,
                    extra,
                } => {
                    if run.mode() == &LoopMode::Holding {
                        if let Some(hit) = run.take_guard_hit() {
                            tripped = Some((hit, (**extra).clone(), *end, *speed));
                        } else if legs.is_empty() || !paused {
                            // 멈춤(허용이 놓임 포함)이면 다음 다리를 넣지 않는다. 다 갔으면 끝낸다
                            result = match legs.pop_front() {
                                Some(next) => match run.submit(next) {
                                    Ok(()) => extra
                                        .guard
                                        .as_ref()
                                        .and_then(|guard| run.guard(line_guard(guard)).err())
                                        .map(Err),
                                    Err(why) => Some(Err(why)),
                                },
                                None => Some(Ok(cmd.map(|command| Event::Done {
                                    command,
                                    guard: extra.after.clone(),
                                }))),
                            };
                        }
                    }
                }
                Item::Grip { goal, .. } => {
                    let goal = *goal;
                    let done = |grasped: bool, width_mm: f64| {
                        Ok(cmd.map(|command| Event::GripperDone {
                            command,
                            grasped,
                            width_mm,
                        }))
                    };
                    result = match run.gripper().map(|(_, grip)| grip) {
                        None => Some(Err("그리퍼가 없다".to_owned())),
                        Some(Grip::Reached(width)) => match goal {
                            GripGoal::Grasp { outward } => {
                                let how = if outward { "넓혔다" } else { "닫혔다" };
                                Some(Err(format!(
                                    "못 잡았다: 막힌 것 없이 {width:.1} mm까지 {how}"
                                )))
                            }
                            GripGoal::Open | GripGoal::Release => Some(done(false, width)),
                        },
                        Some(Grip::Grasped(width)) => match goal {
                            GripGoal::Grasp { .. } => Some(done(true, width)),
                            GripGoal::Open => {
                                Some(Err(format!("여는 길이 막혀 {width:.1} mm에서 섰다")))
                            }
                            GripGoal::Release => {
                                Some(Err(format!("푸는 길이 막혀 {width:.1} mm에서 섰다")))
                            }
                        },
                        _ if self.now - running.since > GRIP_TIMEOUT => {
                            Some(Err(format!("그리퍼가 {GRIP_TIMEOUT} s 안에 서지 않았다")))
                        }
                        _ => None,
                    };
                }
            }
        }
        if let Some((hit, extra, end, speed)) = tripped {
            let cmd = self.running.take().and_then(|running| running.cmd);
            self.guard_stopped(cmd, &hit, extra, end, speed);
            return;
        }
        match result {
            None => {}
            Some(Ok(event)) => {
                self.running = None;
                if let Some(event) = event {
                    self.event(event);
                }
            }
            Some(Err(why)) => {
                if let Some(cmd) = self.running.take().and_then(|running| running.cmd) {
                    self.event(Event::Failed {
                        command: cmd,
                        detail: why,
                    });
                }
                self.drop_line("앞 명령이 끝나지 못했다");
                return;
            }
        }
        if self.paused || self.running.is_some() {
            return;
        }
        let Power::On(run) = &mut self.power else {
            return;
        };
        if run.mode() != &LoopMode::Holding {
            return;
        }
        let Some(next) = self.queue.pop_front() else {
            if self.waiting.is_empty() && self.planning.is_none() {
                self.plan_end = None;
            }
            return;
        };
        match next.item {
            Item::Move {
                mut legs,
                end,
                speed,
                mut extra,
            } => {
                let Some(first) = legs.pop_front() else {
                    if let Some(cmd) = next.cmd {
                        self.event(Event::Done {
                            command: cmd,
                            guard: extra.after,
                        });
                    }
                    return;
                };
                let mut start = [0.0; 6];
                for (slot, target) in start.iter_mut().zip(run.targets()) {
                    *slot = *target;
                }
                let mut started = run.submit(first);
                if started.is_ok()
                    && let Some(guard) = &extra.guard
                {
                    started = run.guard(line_guard(guard));
                    if started.is_err() {
                        run.stop();
                    }
                }
                match started {
                    Ok(()) => {
                        extra.start = Some(start);
                        self.running = Some(Running {
                            cmd: next.cmd,
                            item: Item::Move {
                                legs,
                                end,
                                speed,
                                extra,
                            },
                            since: self.now,
                        });
                    }
                    Err(why) => {
                        if let Some(cmd) = next.cmd {
                            self.event(Event::Failed {
                                command: cmd,
                                detail: why,
                            });
                        }
                        self.drop_line("앞 명령이 시작하지 못했다");
                    }
                }
            }
            Item::Grip { width, goal } => match self.start_grip(width, goal) {
                Ok(width) => {
                    self.running = Some(Running {
                        cmd: next.cmd,
                        item: Item::Grip {
                            width: Some(width),
                            goal,
                        },
                        since: self.now,
                    });
                }
                Err((_, why)) => {
                    if let Some(cmd) = next.cmd {
                        self.event(Event::Failed {
                            command: cmd,
                            detail: why,
                        });
                    }
                    self.drop_line("앞 명령이 시작하지 못했다");
                }
            },
        }
    }

    /// 지킴이에 걸려 섰다 (0050의 9): 까닭과 간 거리를 셈하고 줄의 다음 명령은 버린다 (이 직선의 끝 자세에서
    /// 계획했다). 버티기면 끝을 알리고, 물러나기면 이 직선이 들어온 쪽으로 직선을 계획해 물러난 뒤 알린다 (그 끝
    /// 이벤트에 까닭을 싣는다). 물러나기는 직선의 시작에서 멈춘다.
    fn guard_stopped(
        &mut self,
        cmd: Option<CommandRef>,
        hit: &GuardHit,
        extra: MoveExtra,
        end: [f64; 6],
        speed: MoveSpeed,
    ) {
        let now = self.current_target();
        let start = extra.start.unwrap_or(now);
        let kinematics = &self.settings.kinematics;
        let tip = |q: &[f64; 6]| kinematics.tool_pose(q).position;
        let measured: Option<Vec<f64>> = hit.measured.iter().copied().collect();
        let at = measured
            .and_then(|q| <[f64; 6]>::try_from(q).ok())
            .unwrap_or(now);
        let (from, to, reached, here) = (tip(&start), tip(&end), tip(&at), tip(&now));
        let traveled = (0..3)
            .map(|k| (reached[k] - from[k]).powi(2))
            .sum::<f64>()
            .sqrt();
        // 이 직선이 가려던 쪽 [m]: 물러나기는 그 반대로 간다
        let way: [f64; 3] = std::array::from_fn(|k| to[k] - from[k]);
        let (cause, value, limit) = match hit.sign {
            GuardSign::Load => (GuardCause::Load, hit.value, hit.limit),
            GuardSign::Lag => (
                GuardCause::Lag,
                hit.value.to_degrees(),
                hit.limit.to_degrees(),
            ),
        };
        let trip = GuardTrip {
            cause,
            joint: u8::try_from(hit.index + 1).unwrap_or(u8::MAX),
            value,
            limit,
            traveled_mm: traveled * 1e3,
        };
        self.drop_line("지킴이에 걸려 섰다");
        match extra.guard.map(|guard| guard.then) {
            Some(GuardThen::Retreat { distance_mm }) => {
                let length = way.iter().map(|v| v * v).sum::<f64>().sqrt();
                if length < 1e-9 {
                    if let Some(command) = cmd {
                        self.event(Event::Failed {
                            command,
                            detail: format!(
                                "지킴이에 걸려 섰는데({}) 직선의 길이가 0이라 물러날 쪽을 모른다",
                                trip_text(&trip)
                            ),
                        });
                    }
                    return;
                }
                // 들어온 길로만 물러난다: 직선의 시작보다 뒤로 가지 않는다 (시작 뒤는 응용이 장면과 견주지 않았다)
                let back = (0..3)
                    .map(|k| (here[k] - from[k]).powi(2))
                    .sum::<f64>()
                    .sqrt();
                let distance = (distance_mm * 1e-3).min(back);
                if distance < 1e-6 {
                    // 이미 직선의 시작에 있다
                    if let Some(command) = cmd {
                        self.event(Event::Done {
                            command,
                            guard: Some(trip),
                        });
                    }
                    return;
                }
                let offset = way.map(|v| -v / length * distance);
                let leg = Leg::Line {
                    goal: Goal::Offset {
                        tool_frame: false,
                        offset,
                    },
                    speed: match speed {
                        MoveSpeed::Line(speed) => speed,
                        MoveSpeed::Joint(_) => None,
                    },
                };
                self.waiting.push_front(Pending {
                    cmd,
                    item: PendingItem::Move(
                        leg,
                        MoveExtra {
                            after: Some(trip),
                            ..MoveExtra::default()
                        },
                    ),
                });
                self.pump_planning();
            }
            _ => {
                if let Some(command) = cmd {
                    self.event(Event::Done {
                        command,
                        guard: Some(trip),
                    });
                }
            }
        }
    }

    /// 줄에 서 있는 것(돌지 않는 것)을 버린다: 기다리던 계획은 답하고, 줄의 명령은 취소 이벤트를 낸다. 다음 이동은 도는
    /// 이동의 끝(없으면 지금 자세)에서 계획한다.
    fn drop_line(&mut self, why: &str) {
        if let Some((_, pending)) = self.planning.take()
            && let Some(cmd) = pending.cmd
        {
            self.answer(
                cmd,
                reply(ReplyCode::BadState, format!("{why}: 줄에 넣지 않았다")),
            );
        }
        for pending in std::mem::take(&mut self.waiting) {
            if let Some(cmd) = pending.cmd {
                self.answer(
                    cmd,
                    reply(ReplyCode::BadState, format!("{why}: 줄에 넣지 않았다")),
                );
            }
        }
        for queued in std::mem::take(&mut self.queue) {
            if let Some(cmd) = queued.cmd {
                self.event(Event::Cancelled { command: cmd });
            }
        }
        self.plan_end = self
            .running
            .as_ref()
            .and_then(|running| match &running.item {
                Item::Move { end, .. } => Some(*end),
                Item::Grip { .. } => None,
            });
    }

    /// 하던 움직임을 세우고 줄을 다 버린다 (정지, 조종권이 바뀜, 보호 정지).
    fn halt(&mut self, why: &str) {
        if let Power::On(run) = &mut self.power {
            run.stop();
        }
        if let Some(running) = self.running.take()
            && let Some(cmd) = running.cmd
        {
            self.event(Event::Failed {
                command: cmd,
                detail: why.to_owned(),
            });
        }
        self.drop_line(why);
        self.plan_end = None;
        self.paused = false;
        if self.procedure.is_some() {
            self.abort_procedure(why);
        }
        self.end_jog();
    }

    /// 정지: 누구나 보낸다. 하던 움직임을 세우고 줄을 버리고 조종권을 푼다 (0047의 3). 누가 했는지를 까닭에 10초
    /// 남긴다 (0048의 3의 "다른 쪽이 한 일"). 사람 쪽이 응용을 세우면 사람 확인 잠금이 걸린다 (끼어들기, 0050의 7):
    /// 풀린 조종권을 응용이 다시 받아 바로 이어 움직이지 않게 한다.
    fn stop(&mut self, by: &Client, why: &str) {
        let from_app = human_side(by.kind) && self.app_controls();
        self.halt(why);
        self.set_control(None);
        if from_app {
            self.engage_lock(&format!("사람 쪽이 응용을 세웠다: {why}"), &by.name);
        }
        self.set_reason(
            ReasonKind::ClientAction,
            format!("{why} ({})", by.name),
            None,
            Some(by.clone()),
        );
    }

    // ===== 안전 =====

    /// 실행 루프의 고장, 뜨거워 쉼, 알림을 본다.
    fn watch_safety(&mut self) {
        let Power::On(run) = &self.power else {
            return;
        };
        let fault = run.fault_kind().map(|kind| {
            let reason = match run.mode() {
                LoopMode::Fault(reason) => reason.clone(),
                _ => String::new(),
            };
            (kind, reason)
        });
        let hot = run.resting().map(str::to_owned);
        let warnings = run.warnings();
        if self.safety == Safety::Normal {
            if let Some(((kind, servo), reason)) = fault {
                let joint = servo.and_then(joint_number);
                let (safety, cause, event) = match kind {
                    FaultKind::Effort => (
                        Safety::Stopped,
                        Some(StopCause::Collision),
                        Event::ProtectiveStop {
                            cause: StopCause::Collision,
                            joint,
                            detail: reason.clone(),
                        },
                    ),
                    other => (
                        Safety::Fault,
                        None,
                        Event::Fault {
                            cause: match other {
                                FaultKind::Protection => FaultCause::ServoProtection,
                                FaultKind::TorqueLost => FaultCause::TorqueLost,
                                FaultKind::Comms => FaultCause::Comms,
                                _ => FaultCause::Loop,
                            },
                            joint,
                            detail: reason.clone(),
                        },
                    ),
                };
                self.trip(safety, cause, event, reason);
            } else if let Some(reason) = hot
                && !self.retreating()
            {
                // 쉬러 가는 중에 뜨거워지면 세우지 않고 마저 앉는다: 쉬는 자세가 식히는 자리다 (2026-12-04)
                self.trip(
                    Safety::Stopped,
                    Some(StopCause::Overheat),
                    Event::ProtectiveStop {
                        cause: StopCause::Overheat,
                        joint: None,
                        detail: reason.clone(),
                    },
                    reason,
                );
            }
        } else if self.safety == Safety::Stopped
            && let Some(reason) = hot
            && self
                .reason
                .as_ref()
                .is_none_or(|entry| entry.reason.kind != ReasonKind::Overheat)
        {
            // 다른 까닭으로 선 뒤에 뜨거워졌다: 까닭을 과열로 바꿔, 사람 쪽이 쉬러 보낼 수 있음을 보인다
            self.set_reason(ReasonKind::Overheat, reason, None, None);
        }
        for warning in warnings {
            if self.warned.insert(warning.clone()) {
                let (cause, joint) = warning_of(&warning);
                self.event(Event::Warning {
                    cause,
                    joint,
                    detail: warning,
                });
            }
        }
    }

    /// 보호 정지나 고장: 세우고, 줄을 버리고, 조종권을 컨트롤러로 돌리고, 수동 모드가 된다 (0023의 3).
    fn trip(&mut self, safety: Safety, cause: Option<StopCause>, event: Event, why: String) {
        self.halt(&why);
        self.safety = safety;
        self.stop_cause = cause;
        let (kind, joint) = match &event {
            Event::ProtectiveStop {
                cause: StopCause::Overheat,
                joint,
                ..
            } => (ReasonKind::Overheat, *joint),
            Event::ProtectiveStop { joint, .. } => (ReasonKind::ProtectiveStop, *joint),
            Event::Fault { joint, .. } => (ReasonKind::Fault, *joint),
            _ => (ReasonKind::Other, None),
        };
        self.set_reason(kind, why, joint, None);
        self.event(event);
        self.set_control(None);
        self.set_mode(ControlMode::Manual);
    }

    /// 사람 쪽의 확인: 멈춤이나 고장을 풀고 준비로 돌아간다. 뜨거워 선 것은 식은 뒤에만 받는다.
    fn recover(&mut self, by: &Client) -> Result<(), String> {
        if self.safety == Safety::Normal {
            return Err("멈춤이나 고장이 아니다".to_owned());
        }
        match &mut self.power {
            Power::On(run) => {
                if let Some(reason) = run.resting() {
                    return Err(format!("아직 뜨겁다: {reason}"));
                }
                if matches!(run.mode(), LoopMode::Fault(_)) {
                    run.resume()?;
                }
            }
            Power::Off(_) | Power::Bus(_) => {
                // 이어받지 못한 고장: 서보를 다시 읽어 토크가 꺼져 있으면 꺼짐으로 돌아간다
                self.read_off();
                if self.states.iter().any(|(_, state)| state.torque_on()) {
                    return Err(
                        "토크가 켜진 서보가 남아 있어 이어받아야 한다: 팔을 받친 뒤 서보 전원을 껐다 켠다".to_owned(),
                    );
                }
            }
            Power::Taken => return Err("버스를 옮기는 중이다".to_owned()),
        }
        self.safety = Safety::Normal;
        self.stop_cause = None;
        self.reason = None;
        self.warned.clear();
        self.event(Event::Recovered { by: by.clone() });
        Ok(())
    }

    // ===== 켜고 끄는 흐름 =====

    /// 꺼짐: 팔 서보를 정한 간격으로 읽고, 열지 못했으면 다시 열어 본다.
    fn watch_off(&mut self) {
        if self.now < self.next_read {
            return;
        }
        let interval = if matches!(self.power, Power::Bus(_)) {
            OFF_RETRY
        } else {
            OFF_READ_PERIOD
        };
        self.next_read = self.now + interval;
        if let Power::Bus(_) = &self.power
            && let Power::Bus(bus) = std::mem::replace(&mut self.power, Power::Taken)
        {
            self.power = self.reopen(bus);
        }
        self.read_off();
    }

    /// 꺼짐에서 팔 서보를 한 번 읽는다.
    fn read_off(&mut self) {
        match &mut self.power {
            Power::Off(joints) => match joints.read_all() {
                Ok(states) => {
                    // 꺼진 동안에도 같은 창에 넣는다. 걸려 있던 쉬는 까닭은 알림 기준 아래로 식으면 푼다
                    self.heat.observe(&states);
                    let limits = Limits::of(&self.settings.run_loop);
                    if matches!(self.heat.level(&limits), Some((_, _, Level::Normal))) {
                        self.heat.recover();
                    }
                    self.states = states;
                    // 서보가 다시 답한다 (일어나지 못한 까닭 같은 다른 까닭은 다음 일어나기까지 둔다)
                    self.clear_reason(&[ReasonKind::NoServoPower]);
                }
                Err(why) => {
                    self.states.clear();
                    self.heat.forget_readings();
                    self.set_reason(
                        ReasonKind::NoServoPower,
                        format!("{NO_ANSWER}: {why}"),
                        None,
                        None,
                    );
                }
            },
            Power::Bus(_) => {
                self.states.clear();
                self.heat.forget_readings();
                if self.reason.is_none() {
                    self.set_reason(ReasonKind::NoServoPower, NO_ANSWER.to_owned(), None, None);
                }
            }
            Power::On(_) | Power::Taken => {}
        }
    }

    /// 관절의 서보. 시뮬레이션은 메모리 표를 흉내 내지 않아 EEPROM 값을 견주지 않는다.
    fn servo_of(&self, joint: &crate::settings::Joint) -> Result<Servo, String> {
        let mut servo = Servo::from_joint(joint)?;
        if self.sim {
            servo.eeprom.clear();
        }
        Ok(servo)
    }

    /// 팔 서보만으로 관절 층을 연다 (꺼짐에서 읽기). 열지 못하면 버스만 쥔다.
    fn reopen(&mut self, bus: B) -> Power<B> {
        let servos: Vec<Servo> = JOINT_NAMES
            .iter()
            .filter_map(|name| self.settings.joint(name))
            .filter_map(|joint| self.servo_of(joint).ok())
            .collect();
        match Joints::try_open(bus, servos, Caps::for_loop(&self.settings.run_loop)) {
            Ok(joints) => {
                self.clear_reason(&[ReasonKind::NoServoPower]);
                Power::Off(joints)
            }
            Err((bus, why)) => {
                self.set_reason(
                    ReasonKind::NoServoPower,
                    format!("{NO_ANSWER}: {why}"),
                    None,
                    None,
                );
                Power::Bus(bus)
            }
        }
    }

    /// 달린 도구를 알아본다: 그리퍼 서보 ID(11 ~ 19)를 읽어 답하는 것이 달린 그리퍼다 (0047의 7). 값이 있는
    /// 도구면 그 그리퍼 서보 ID(서보 없는 도구면 없다)를 낸다.
    fn identify_tool(&self, bus: &mut B) -> Result<Option<u8>, String> {
        let expected = self.settings.gripper.as_ref().map(|g| g.joint.id);
        let found: Vec<u8> = GRIPPER_IDS.filter(|&id| bus.ping(id).is_ok()).collect();
        match (expected, found.as_slice()) {
            (Some(e), [f]) if *f == e => Ok(Some(e)),
            (None, []) => Ok(None),
            (Some(e), []) => Err(format!(
                "그리퍼 서보(ID {e})가 답하지 않는다: 그리퍼를 떼었거나 다른 도구를 달았으면 그 도구의 값이 아직 \
                 없어 일어나지 않는다 (0047의 7)"
            )),
            (_, others) => Err(format!(
                "모르는 도구가 달렸다 (서보 ID {others:?}): 그 도구의 값이 아직 없어 일어나지 않는다 (0047의 7)"
            )),
        }
    }

    /// 도구를 알아보고, 서보 묶음을 열고, 점검하고, 토크를 켠다(이어받으면 그대로 버틴다). 실패하면 버스를 돌려준다.
    /// 일어나다 몇 서보만 켠 채 실패하면 그 서보를 다시 끈다 (이어받을 때는 끄지 않는다: 버티던 팔이 떨어진다).
    fn power_up(&mut self, mut bus: B, takeover: bool) -> Result<RunLoop<B>, (B, String)> {
        // 팔 서보부터: 서보 전원이 없으면 도구를 알아보기 전에 그 까닭을 낸다
        for name in JOINT_NAMES {
            let Some(joint) = self.settings.joint(name) else {
                return Err((bus, format!("로봇 설정에 {name}이 없다")));
            };
            if let Err(e) = bus.ping(joint.id) {
                return Err((bus, format!("{NO_ANSWER}: {name}(ID {}): {e}", joint.id)));
            }
        }
        let tool = match self.identify_tool(&mut bus) {
            Ok(tool) => tool,
            Err(why) => return Err((bus, why)),
        };
        let mut servos = Vec::new();
        for name in JOINT_NAMES {
            match self.settings.joint(name).map(|joint| self.servo_of(joint)) {
                Some(Ok(servo)) => servos.push(servo),
                Some(Err(why)) => return Err((bus, why)),
                None => return Err((bus, format!("로봇 설정에 {name}이 없다"))),
            }
        }
        let gripper = self.settings.gripper.as_ref().filter(|_| tool.is_some());
        if let Some(gripper) = gripper {
            match self.servo_of(&gripper.joint) {
                Ok(servo) => servos.push(servo),
                Err(why) => return Err((bus, why)),
            }
        }
        let caps = Caps::for_loop(&self.settings.run_loop);
        let mut joints = Joints::try_open(bus, servos, caps)?;
        if !takeover {
            // 온도와 전압은 꺼짐에서 읽어 온 판단 값으로 본다 (꺼짐에서 열지 않는 그리퍼 서보는 지금 읽은 값)
            let limits = self.settings.run_loop;
            let checked = joints.check_all_ready(
                limits.voltage_warn,
                Some(limits.temperature_warn),
                Some(&self.heat),
            );
            if let Err(why) = checked {
                return Err((joints.into_bus(), why));
            }
        }
        match RunLoop::try_start(joints, self.settings.run_loop, gripper) {
            Ok(mut run) => {
                if let Err(why) = run.set_kinematics(self.settings.kinematics.clone()) {
                    self.outputs
                        .notes
                        .push(format!("직교 조그를 쓰지 못한다: {why}"));
                }
                if let Err(why) =
                    run.set_correction(self.settings.correction.clone(), self.settings.design())
                {
                    self.outputs
                        .notes
                        .push(format!("관절 각 보정을 달지 못했다: {why}"));
                }
                // 든 짐은 실행 루프마다 다시 넣는다 (꺼짐에서 알린 것, 쉬었다 일어난 것)
                if let Some(payload) = &self.payload
                    && let Err(why) = run.set_payload(Some(si_payload(payload)))
                {
                    self.outputs
                        .notes
                        .push(format!("든 짐을 넣지 못했다: {why}"));
                }
                let _ = run.set_speed(self.speed);
                Ok(run)
            }
            Err((mut joints, why)) => {
                if !takeover {
                    for id in joints.ids() {
                        let _ = joints.disable(id);
                    }
                }
                Err((joints.into_bus(), why))
            }
        }
    }

    /// 다시 떴을 때: 토크가 켜진 팔을 이어받아 버티고 멈춤으로 둔다 (0044의 1).
    fn take_over(&mut self) {
        let bus = match std::mem::replace(&mut self.power, Power::Taken) {
            Power::Off(joints) => joints.into_bus(),
            Power::Bus(bus) => bus,
            other => {
                self.power = other;
                return;
            }
        };
        match self.power_up(bus, true) {
            Ok(run) => {
                self.power = Power::On(Box::new(run));
                self.phase = Phase::Ready;
                let why = "컨트롤러가 다시 떴다: 토크가 켜진 팔을 이어받아 버틴다 (사람이 확인한 뒤 움직인다)"
                    .to_owned();
                self.safety = Safety::Stopped;
                self.stop_cause = Some(StopCause::Other);
                self.set_reason(ReasonKind::ProtectiveStop, why.clone(), None, None);
                self.event(Event::PhaseChanged {
                    phase: Phase::Ready,
                    detail: None,
                });
                self.event(Event::ProtectiveStop {
                    cause: StopCause::Other,
                    joint: None,
                    detail: why,
                });
            }
            Err((bus, why)) => {
                self.power = self.reopen(bus);
                let why = format!("토크가 켜진 팔을 이어받지 못했다: {why}");
                self.safety = Safety::Fault;
                self.set_reason(ReasonKind::Fault, why.clone(), None, None);
                self.event(Event::Fault {
                    cause: FaultCause::Other,
                    joint: None,
                    detail: why,
                });
            }
        }
    }

    /// 일어나기를 시작한다: 도구를 알아보고, 점검하고, 토크를 켠다. 판단 창이 차면 홈 자세(준비 자세가 있으면 그것)로,
    /// `above`면 쉬는 자세 위로 간다.
    fn wake(&mut self, hold: bool, above: bool) -> Result<(), String> {
        let bus = match std::mem::replace(&mut self.power, Power::Taken) {
            Power::Off(joints) => joints.into_bus(),
            Power::Bus(bus) => bus,
            other => {
                self.power = other;
                return Err("꺼짐이 아니다".to_owned());
            }
        };
        match self.power_up(bus, false) {
            Ok(run) => {
                self.power = Power::On(Box::new(run));
                self.reason = None;
                self.warned.clear();
                self.set_phase(Phase::Waking, None);
                self.procedure = Some(Procedure::Wake {
                    step: WakeStep::Settling,
                    hold,
                    waiting: false,
                    above,
                });
                Ok(())
            }
            Err((bus, why)) => {
                self.power = self.reopen(bus);
                self.read_off();
                // 서보가 답하지 않아서면 그 까닭을 그대로 둔다: 서보가 다시 답하면 지운다 (read_off)
                if why.starts_with(NO_ANSWER) {
                    self.set_reason(ReasonKind::NoServoPower, why.clone(), None, None);
                } else {
                    self.set_reason(
                        ReasonKind::CheckFailed,
                        format!("일어나지 않았다: {why}"),
                        None,
                        None,
                    );
                }
                self.event(Event::PhaseChanged {
                    phase: Phase::Off,
                    detail: Some(format!("일어나지 않았다: {why}")),
                });
                Err(why)
            }
        }
    }

    /// 쉬러 가기를 시작한다: 길을 고르는 일을 맡긴다 (고른 뒤 명령에 답한다). `hold`면 허용을 쥔 동안만 간다.
    /// 가지 않으면 까닭의 종류와 글을 낸다.
    fn start_rest(
        &mut self,
        by: Client,
        cmd: Option<CommandRef>,
        shutdown: bool,
        hold: bool,
    ) -> Result<(), (ReasonKind, String)> {
        let other = |why: &str| (ReasonKind::Other, why.to_owned());
        let Power::On(run) = &self.power else {
            return Err(other("토크가 꺼져 있다"));
        };
        if self.running.is_some() || !self.queue.is_empty() || self.planning.is_some() {
            return Err(other(
                "줄이 비어 있을 때 쉬러 간다 (정지하거나 줄을 비운 뒤)",
            ));
        }
        if run.mode() != &LoopMode::Holding {
            return Err(other("팔이 서 있을 때 쉬러 간다"));
        }
        if let Some((_, Grip::Grasped(width))) = run.gripper() {
            return Err((
                ReasonKind::HoldingObject,
                format!(
                    "그리퍼가 물건을 쥐고 있다 ({width:.1} mm): 내려놓고 편 뒤 쉬러 간다 (부딪힘 검사가 그 물건을 모른다)"
                ),
            ));
        }
        self.end_jog();
        let start = self.current_target();
        // 로봇 모듈(버스의 쉬러 보내기)은 장면을 피하는 길로 쉬는 자세 위까지 데려온 뒤 보낸다: 쉬는 자세 위 ↔ 쉬는
        // 자세의 곧은 길 하나만 간다. 다른 후보(홈 자세나 준비 자세를 거치는 길)는 책상 위 물체를 모른다 (0050의 10)
        let module = by.kind == ClientKind::RobotModule;
        if module && !on_rest_line(&start, &self.rest, &self.above) {
            return Err(other(
                "로봇 모듈의 쉬러 가기는 쉬는 자세 위에서 받는다 (장면을 피하는 길로 쉬는 자세 위까지 먼저 간다)",
            ));
        }
        let up = Leg::Joint {
            goal: Goal::Joints(self.above),
            share: Share::uniform(WAKE_SPEED),
        };
        let mut routes = if module {
            vec![vec![up.clone(), seat_leg(&self.rest)]]
        } else {
            rest_routes(
                &start,
                &self.rest,
                &self.above,
                &self.home,
                self.installation.ready.is_some(),
            )
        };
        // 앉지 못했을 때 되돌아 오를 길 ([`SeatWay::back`])
        for route in &mut routes {
            route.push(up.clone());
        }
        self.next_job += 1;
        let id = self.next_job;
        let job = Job {
            id,
            start,
            routes,
            human: self.manual(),
        };
        self.worker.request(job).map_err(|why| other(&why))?;
        self.clear_passing_reason();
        self.procedure = Some(Procedure::Rest {
            by,
            cmd,
            step: RestStep::Routing(id),
            shutdown,
            hold,
            waiting: false,
        });
        self.set_phase(Phase::Resting, None);
        Ok(())
    }

    /// 파이를 끈다고 알린다: 서비스가 기록을 닫고 남은 기록을 올린 뒤 파이를 끈다.
    fn begin_shutdown(&mut self) {
        self.set_phase(Phase::ShuttingDown, None);
        self.note_link_stats();
        self.outputs.shutdown = true;
    }

    fn procedure_job(&self) -> Option<u64> {
        match &self.procedure {
            Some(Procedure::Wake {
                step: WakeStep::Routing(id),
                ..
            })
            | Some(Procedure::Rest {
                step: RestStep::Routing(id),
                ..
            }) => Some(*id),
            _ => None,
        }
    }

    /// 일어날 때 가는 자세의 이름 (알림 글): 쉬는 자세 위로 일어나면 쉬는 자세 위, 설치 설정에 준비 자세가 있으면
    /// 그것, 없으면 홈 자세.
    fn wake_goal(&self, above: bool) -> &'static str {
        if above {
            "쉬는 자세 위"
        } else if self.installation.ready.is_some() {
            "설치 설정의 준비 자세"
        } else {
            "홈 자세"
        }
    }

    /// 흐름의 길이 골라졌다.
    fn route_ready(&mut self, outcome: Outcome) {
        match self.procedure.take() {
            Some(Procedure::Wake {
                hold,
                waiting,
                above,
                ..
            }) => match outcome {
                Ok(planned) => {
                    self.outputs.notes.push(format!(
                        "일어나기: 길 {}로 {}로 간다 ({})",
                        planned.route + 1,
                        self.wake_goal(above),
                        planned.nearest
                    ));
                    self.procedure = Some(Procedure::Wake {
                        step: WakeStep::Moving(planned.legs.into()),
                        hold,
                        waiting,
                        above,
                    });
                }
                Err(refused) => {
                    let (kind, why) = match refused {
                        Refused::BadValue(why) => (ReasonKind::Other, why),
                        Refused::Blocked(why) => (ReasonKind::Blocked, why),
                    };
                    let text = format!(
                        "{}로 가는 길이 막혀 그 자리에서 버틴다: {why}",
                        self.wake_goal(above)
                    );
                    self.set_reason(kind, text.clone(), None, None);
                    self.set_phase(Phase::Ready, Some(text));
                }
            },
            Some(Procedure::Rest {
                by,
                cmd,
                shutdown,
                hold,
                waiting,
                ..
            }) => match outcome {
                Ok(planned) => {
                    if let Some(cmd) = cmd {
                        self.answer(cmd, reply(ReplyCode::Ok, planned.nearest.clone()));
                    }
                    self.outputs.notes.push(format!(
                        "쉬러 가기: 길 {}로 간다 ({})",
                        planned.route + 1,
                        planned.nearest
                    ));
                    let mut legs: VecDeque<Trajectory> = planned.legs.into();
                    let back = legs.pop_back();
                    let way = SeatWay { legs, back };
                    let step = match &mut self.power {
                        Power::On(run) if run.gripper().is_some() => {
                            // 쉬러 가며 닫는 그리퍼는 뜨거워도 세우지 않는다 (0032의 온도, [`Arm::heat_pass`])
                            let _ = run.grip(0.0);
                            self.grip_target = 0.0;
                            RestStep::Closing {
                                way,
                                since: self.now,
                            }
                        }
                        _ => RestStep::Moving(way),
                    };
                    self.procedure = Some(Procedure::Rest {
                        by,
                        cmd,
                        step,
                        shutdown,
                        hold,
                        waiting,
                    });
                }
                Err(refused) => {
                    let (code, kind, why) = match refused {
                        Refused::BadValue(why) => (ReplyCode::BadValue, ReasonKind::Other, why),
                        Refused::Blocked(why) => (ReplyCode::Blocked, ReasonKind::Blocked, why),
                    };
                    let why = format!("쉬는 자세로 가는 길이 다 막혔다: {why}");
                    if let Some(cmd) = cmd {
                        self.answer(cmd, reply(code, why.clone()));
                    }
                    self.set_reason(kind, why.clone(), None, Some(by));
                    self.set_phase(Phase::Ready, Some(why));
                }
            },
            None => {}
        }
    }

    /// 흐름을 한 박자 진행한다.
    fn advance_procedure(&mut self) {
        let Some(procedure) = self.procedure.take() else {
            return;
        };
        // 멈춤 명령으로 섰다: 다음 길을 넣지 않는다 (이어서를 기다린다)
        let paused = self.paused;
        let Power::On(run) = &mut self.power else {
            self.procedure = Some(procedure);
            return;
        };
        match procedure {
            Procedure::Wake {
                step,
                hold,
                waiting,
                above,
            } => match step {
                WakeStep::Settling => {
                    if !run.settled() {
                        self.procedure = Some(Procedure::Wake {
                            step: WakeStep::Settling,
                            hold,
                            waiting,
                            above,
                        });
                        return;
                    }
                    // 쉬는 자세 위로 일어나면 쉬는 자세 위로 곧게 가는 길 하나뿐이다: 막히면 그 자리에서 버틴다
                    let start = self.current_target();
                    let routes = if above {
                        vec![vec![Leg::Joint {
                            goal: Goal::Joints(self.above),
                            share: Share::uniform(WAKE_SPEED),
                        }]]
                    } else {
                        wake_routes(&start, &self.above, &self.home)
                    };
                    self.next_job += 1;
                    let id = self.next_job;
                    let job = Job {
                        id,
                        start,
                        routes,
                        human: self.manual(),
                    };
                    match self.worker.request(job) {
                        Ok(()) => {
                            self.procedure = Some(Procedure::Wake {
                                step: WakeStep::Routing(id),
                                hold,
                                waiting,
                                above,
                            });
                        }
                        Err(why) => {
                            self.set_reason(ReasonKind::Other, why.clone(), None, None);
                            self.set_phase(Phase::Ready, Some(why));
                        }
                    }
                }
                WakeStep::Routing(id) => {
                    self.procedure = Some(Procedure::Wake {
                        step: WakeStep::Routing(id),
                        hold,
                        waiting,
                        above,
                    });
                }
                WakeStep::Moving(mut legs) => {
                    // 허용이 놓였거나 멈춤이면 다음 길을 넣지 않는다 (가던 길은 watch_enable이 세웠다).
                    // 다 갔으면 끝낸다
                    let go = legs.is_empty() || !(waiting || paused);
                    if run.mode() == &LoopMode::Holding && go {
                        match legs.pop_front() {
                            Some(next) => match run.submit(next) {
                                Ok(()) => {
                                    self.procedure = Some(Procedure::Wake {
                                        step: WakeStep::Moving(legs),
                                        hold,
                                        waiting,
                                        above,
                                    });
                                }
                                Err(why) => {
                                    let text =
                                        format!("{}로 가지 못했다: {why}", self.wake_goal(above));
                                    self.set_reason(ReasonKind::Other, text.clone(), None, None);
                                    self.set_phase(Phase::Ready, Some(text));
                                }
                            },
                            None => {
                                self.clear_reason(&[
                                    ReasonKind::EnableReleased,
                                    ReasonKind::EnableLost,
                                ]);
                                self.set_phase(Phase::Ready, None);
                            }
                        }
                    } else {
                        self.procedure = Some(Procedure::Wake {
                            step: WakeStep::Moving(legs),
                            hold,
                            waiting,
                            above,
                        });
                    }
                }
            },
            Procedure::Rest {
                by,
                cmd,
                step,
                shutdown,
                hold,
                waiting,
            } => {
                let next = match step {
                    RestStep::Routing(id) => Some(RestStep::Routing(id)),
                    RestStep::Closing { way, since } => match run.gripper() {
                        Some((_, Grip::Reached(_))) | None => Some(RestStep::Moving(way)),
                        Some((width, Grip::Grasped(_))) => {
                            self.abort_rest(
                                ReasonKind::HoldingObject,
                                format!(
                                    "그리퍼를 닫다가 {width:.1} mm에서 막혔다: 물건을 쥐었으면 내려놓는다"
                                ),
                            );
                            None
                        }
                        _ if self.now - since > GRIP_TIMEOUT => {
                            self.abort_rest(ReasonKind::Other, "그리퍼가 닫히지 않았다".to_owned());
                            None
                        }
                        _ => Some(RestStep::Closing { way, since }),
                    },
                    RestStep::Moving(mut way) => {
                        let go = way.legs.is_empty() || !(waiting || paused);
                        if run.mode() == &LoopMode::Holding && go {
                            match way.legs.pop_front() {
                                // 쉬러 가는 길은 뜨거워도 간다: 서서 버티면 식지 않는다 (0032의 온도,
                                // [`Arm::heat_pass`])
                                Some(next) => match run.submit(next) {
                                    Ok(()) => Some(RestStep::Moving(way)),
                                    Err(why) => {
                                        self.abort_rest(
                                            ReasonKind::Other,
                                            format!("쉬는 자세로 가지 못했다: {why}"),
                                        );
                                        None
                                    }
                                },
                                None => Some(RestStep::Seating {
                                    since: self.now,
                                    back: way.back,
                                }),
                            }
                        } else {
                            Some(RestStep::Moving(way))
                        }
                    }
                    RestStep::Seating { since, back } => {
                        if self.now - since < SEAT_SETTLE {
                            Some(RestStep::Seating { since, back })
                        } else {
                            self.clear_reason(&[
                                ReasonKind::EnableReleased,
                                ReasonKind::EnableLost,
                            ]);
                            match self.seated() {
                                Ok(()) => {
                                    self.seat(shutdown);
                                    None
                                }
                                Err(why) => Some(RestStep::Backing { back, why }),
                            }
                        }
                    }
                    RestStep::Backing { back, why } => {
                        if run.mode() != &LoopMode::Holding
                            || (back.is_some() && (waiting || paused))
                        {
                            Some(RestStep::Backing { back, why })
                        } else if back.is_some_and(|back| run.submit(back).is_ok()) {
                            Some(RestStep::Backing { back: None, why })
                        } else {
                            self.abort_rest(ReasonKind::Other, why);
                            None
                        }
                    }
                };
                if let Some(step) = next {
                    self.procedure = Some(Procedure::Rest {
                        by,
                        cmd,
                        step,
                        shutdown,
                        hold,
                        waiting,
                    });
                }
            }
        }
    }

    /// 쉬는 자세에 앉았나: J2, J3이 앉는 폭 안이다. 아니면 까닭을 낸다 (무엇에 막혀 덜 내려갔을 때다).
    fn seated(&self) -> Result<(), String> {
        let within = self.settings.seat_within();
        let q = self.view().q;
        let off = [1, 2].map(|k| (q[k] - self.rest[k]).abs());
        if off.iter().all(|d| d.is_finite() && *d <= within) {
            return Ok(());
        }
        Err(format!(
            "쉬는 자세에 앉지 않았다: J2 {:.1}°, J3 {:.1}°가 쉬는 자세에서 {:.1}°, {:.1}° 떨어졌다 (앉는 폭 {:.1}°). 내려갈 자리에 무엇이 있으면 치운다",
            q[1].to_degrees(),
            q[2].to_degrees(),
            off[0].to_degrees(),
            off[1].to_degrees(),
            within.to_degrees()
        ))
    }

    /// 쉬는 자세에 앉았다 ([`Arm::seated`]): 토크를 끄고 꺼짐이 된다.
    fn seat(&mut self, shutdown: bool) {
        let Power::On(mut run) = std::mem::replace(&mut self.power, Power::Taken) else {
            return;
        };
        if let Err(why) = run.release_all() {
            self.power = Power::On(run);
            self.abort_rest(ReasonKind::Other, format!("토크를 끄지 못했다: {why}"));
            return;
        }
        // 꺼짐의 읽기가 판단 창과 쉬는 까닭을 이어받는다
        self.heat = run.heat().clone();
        self.outputs.notes.extend(run.take_notes());
        let bus = (*run).into_joints().into_bus();
        self.power = self.reopen(bus);
        self.next_read = self.now;
        self.read_off();
        self.set_phase(Phase::Off, None);
        if shutdown {
            self.begin_shutdown();
        }
    }

    fn abort_rest(&mut self, kind: ReasonKind, why: String) {
        self.procedure = None;
        self.set_reason(kind, why.clone(), None, None);
        self.set_phase(Phase::Ready, Some(why));
    }

    /// 흐름을 그만둔다 (정지, 보호 정지): 토크가 켜져 있으면 준비, 아니면 꺼짐.
    fn abort_procedure(&mut self, why: &str) {
        let procedure = self.procedure.take();
        if let Some(Procedure::Rest {
            cmd: Some(cmd),
            step: RestStep::Routing(_),
            ..
        }) = &procedure
        {
            self.answer(
                *cmd,
                reply(ReplyCode::BadState, format!("{why}: 쉬러 가지 않았다")),
            );
        }
        let phase = if matches!(self.power, Power::On(_)) {
            Phase::Ready
        } else {
            Phase::Off
        };
        self.set_phase(phase, Some(why.to_owned()));
    }

    // ===== 게임패드 =====

    fn handle_pad(&mut self, pad: Option<&PadState>) {
        let Some(pad) = pad.copied() else {
            if self.pad.connected {
                self.pad = PadKeys::default();
                if self
                    .control
                    .as_ref()
                    .is_some_and(|owner| owner.kind == ClientKind::Gamepad)
                {
                    // 데드맨을 뗀 것으로 본다 (0023의 8)
                    self.stop(&gamepad_client(), "게임패드가 끊겼다");
                }
            }
            return;
        };
        let first = !self.pad.connected;
        let pressed = if first {
            0
        } else {
            pad.buttons & !self.pad.buttons
        };
        let held = pad.lt > DEADMAN;
        let rose = held && !self.pad.held && !first;
        self.pad.connected = true;
        self.pad.buttons = pad.buttons;
        self.pad.held = held;
        let hold_time = |since: &mut Option<(f64, bool)>, down: bool, now: f64| -> Option<f64> {
            if !down {
                *since = None;
                return None;
            }
            let (start, _) = since.get_or_insert((now, false));
            Some(now - *start)
        };
        let a_time = hold_time(
            &mut self.pad.a_since,
            pad.buttons & button::A != 0,
            self.now,
        );
        let plus_time = hold_time(
            &mut self.pad.plus_since,
            pad.buttons & button::PLUS != 0 && !held,
            self.now,
        );
        let me = gamepad_client();
        if pressed & button::B != 0 {
            self.stop(&me, "정지를 눌렀다");
            self.outputs.buzzes.push(Buzz::End);
            return;
        }
        if rose && !self.holds_control(&me) {
            let _ = self.take_control(&me);
        }
        // 사람 확인 잠금 풀기: A 1초 (0050의 7). 멈춤이나 고장이면 같은 키가 먼저 확인이다 (아래), 풀기는 그 뒤 다시
        // 쥔다. 조종권은 따지지 않는다: 잠금을 건 응용이 쥔 채 사람 차례를 기다린다
        if self.safety == Safety::Normal
            && self.lock.is_some()
            && a_time.is_some_and(|t| t >= UNLOCK_HOLD)
            && let Some((_, done)) = &mut self.pad.a_since
            && !*done
        {
            *done = true;
            match self.unlock(&me, None) {
                Ok(()) => self.outputs.buzzes.push(Buzz::Count(1)),
                Err(why) => {
                    self.outputs.buzzes.push(Buzz::Refuse);
                    self.refuse_input(&me, "잠금 풀기", why);
                }
            }
        }
        match (self.phase, self.safety) {
            (_, Safety::Stopped | Safety::Fault) => {
                if a_time.is_some_and(|t| t >= RECOVER_HOLD)
                    && let Some((_, done)) = &mut self.pad.a_since
                    && !*done
                {
                    *done = true;
                    match self.recover(&me) {
                        Ok(()) => self.outputs.buzzes.push(Buzz::Count(1)),
                        Err(why) => {
                            self.outputs.buzzes.push(Buzz::Refuse);
                            self.refuse_input(&me, "확인", why);
                        }
                    }
                }
            }
            (Phase::Off, Safety::Normal) if self.procedure.is_none() => {
                if held && pressed & button::HOME != 0 {
                    if !self.holds_control(&me) {
                        let _ = self.take_control(&me);
                    }
                    if let Err(why) = self.wake(true, false) {
                        self.outputs.buzzes.push(Buzz::Refuse);
                        self.refuse_input(&me, "일어나기", format!("일어나지 않았다: {why}"));
                    }
                } else if plus_time.is_some_and(|t| t >= SHUTDOWN_HOLD)
                    && let Some((_, done)) = &mut self.pad.plus_since
                    && !*done
                {
                    *done = true;
                    self.begin_shutdown();
                    self.outputs.buzzes.push(Buzz::End);
                }
            }
            (Phase::Waking, Safety::Normal) => {
                // LT를 쥔 채 홈 버튼: LT를 놓아 선 일어나기를 이어 간다
                if held && pressed & button::HOME != 0 && self.holds_control(&me) {
                    let _ = self.continue_procedure();
                }
            }
            (Phase::Ready, Safety::Normal)
                if self.procedure.is_none() && self.holds_control(&me) =>
            {
                self.tick_jog(pad);
            }
            _ => {}
        }
    }

    /// 게임패드 조그 단계를 한 박자 돌린다 (조종권을 쥔 준비에서). +로 끝내면 쉬러 간다.
    fn tick_jog(&mut self, pad: PadState) {
        let (Some(kit), Some(planner)) = (self.jog_kit.as_mut(), self.planner.as_mut()) else {
            return;
        };
        let Power::On(run) = &mut self.power else {
            return;
        };
        let session = self.jog.get_or_insert_with(|| {
            let mut session = JogSession::new(kit);
            // 쥐고 있던 입력은 누름으로 보지 않는다: 다시 밀어야 움직인다
            session.resume(&pad);
            session
        });
        let mut console = PadConsole {
            pad,
            outputs: &mut self.outputs,
        };
        let outcome = session.tick(run, &mut console, kit, planner, self.now);
        let notes = session.take_notes();
        let reports = session.take_reports();
        self.outputs.notes.extend(notes);
        let jogging = run.mode() == &LoopMode::Jogging;
        let me = gamepad_client();
        self.jog_reports(&me, reports, jogging);
        match outcome {
            JogOutcome::Running => {}
            JogOutcome::Finish => {
                self.end_jog();
                // 게임패드의 쉬러 가기는 LT를 뗀 채 간다 (0047의 5)
                if let Err((kind, why)) = self.start_rest(me.clone(), None, false, false) {
                    self.outputs.buzzes.push(Buzz::Refuse);
                    self.set_reason(kind, why.clone(), None, Some(me.clone()));
                    self.refuse_input(&me, "쉬러 가기", format!("쉬러 가지 않았다: {why}"));
                }
            }
            JogOutcome::Stop(why) => {
                self.outputs.notes.push(why);
                self.end_jog();
            }
        }
    }

    /// 조그 단계를 끝낸다: 맡긴 궤적 계산은 버린다.
    fn end_jog(&mut self) {
        if self.jog.take().is_some() {
            if let Some(planner) = self.planner.as_mut() {
                planner.cancel();
            }
            if let Power::On(run) = &mut self.power
                && run.mode() == &LoopMode::Jogging
            {
                run.stop();
            }
        }
    }

    // ===== 상태 =====

    fn loop_mode(&self) -> Option<&LoopMode> {
        match &self.power {
            Power::On(run) => Some(run.mode()),
            _ => None,
        }
    }

    fn motion(&self) -> Motion {
        match self.loop_mode() {
            None | Some(LoopMode::Fault(_) | LoopMode::Cooling) => Motion::Still,
            Some(LoopMode::Holding) => {
                if self.paused && (self.running.is_some() || !self.queue.is_empty()) {
                    Motion::Paused
                } else {
                    Motion::Still
                }
            }
            Some(LoopMode::Moving) => Motion::Moving,
            Some(LoopMode::Stopping) => Motion::Stopping,
            Some(LoopMode::Paused) => Motion::Paused,
            Some(LoopMode::Jogging) => Motion::Jogging,
        }
    }
}

#[cfg(test)]
mod tests {
    use horibot_api::{Jog, JogFrame, JogKind, JogSpeed};
    use horibot_servo::feetech::Bus;
    use horibot_servo::feetech::fake::{FakePort, FakeServo, open_fake_bus};
    use horibot_servo::feetech::registers as reg;

    use super::*;
    use crate::installation::TEST_INSTALLATION;
    use crate::joints::programmed;
    use crate::motion::Context;
    use crate::settings::{RAD_PER_STEP, TEST_GRIPPER, TEST_J3};

    const DT: f64 = 0.01;
    /// 시험의 쉬는 자세, 쉬는 자세 위, 홈 자세 [°]
    const REST: [f64; 6] = [0.0, 30.0, 60.0, 0.0, 0.0, 0.0];
    const ABOVE: [f64; 6] = [0.0, 20.0, 60.0, 0.0, 0.0, 0.0];
    const HOME: [f64; 6] = [0.0, 0.0, 30.0, 0.0, 0.0, 0.0];

    /// 시험용 여섯 관절과 그리퍼: 시험의 J3 설정에 관절 다섯을 더하고 모두 영점을 준다
    fn settings() -> Settings {
        let calibrated = "zero_raw = 2048\ndirection = 1\nposition_offset = 0";
        let mut text = TEST_J3.replace("[joints.j3]", &format!("[joints.j3]\n{calibrated}"));
        for (id, name) in [(1, "j1"), (2, "j2"), (4, "j4"), (5, "j5"), (6, "j6")] {
            text.push_str(&format!(
                "\n[joints.{name}]\nid = {id}\nmodel = \"STS3250\"\nsoft_limits_deg = [-150, 150]\npin_deg = 0\n{calibrated}\n"
            ));
        }
        text.push_str(TEST_GRIPPER);
        let deg = |q: [f64; 6]| format!("{q:?}");
        text.push_str(&format!(
            "\n[poses]\nrest_deg = {}\nrest_above_deg = {}\nhome_deg = {}\n",
            deg(REST),
            deg(ABOVE),
            deg(HOME)
        ));
        let installation = Installation::parse(TEST_INSTALLATION).unwrap();
        Settings::parse(&text).unwrap().install(&installation)
    }

    fn raw(degrees: f64) -> i32 {
        (2048.0 + degrees.to_radians() / RAD_PER_STEP).round() as i32
    }

    /// 쉬는 자세에 앉은 팔의 가짜 서보 (서보 전원 12.1 V, 30°C). `gripper`는 달린 그리퍼 서보 ID다
    fn fakes(settings: &Settings, gripper: Option<u8>) -> Vec<FakeServo> {
        let mut fakes = Vec::new();
        for (k, name) in JOINT_NAMES.iter().enumerate() {
            let joint = settings.joint(name).unwrap();
            let servo = Servo::from_joint(joint).unwrap();
            fakes.push(programmed(
                FakeServo::with(joint.id, joint.model_number, raw(REST[k])),
                &servo,
            ));
        }
        if let Some(id) = gripper {
            let joint = &settings.gripper.as_ref().unwrap().joint;
            let fake = if id == joint.id {
                let servo = Servo::from_joint(joint).unwrap();
                programmed(FakeServo::with(joint.id, joint.model_number, 2048), &servo)
            } else {
                FakeServo::with(id, joint.model_number, 2048)
            };
            fakes.push(fake);
        }
        for fake in &mut fakes {
            fake.set_voltage(121);
            fake.set(reg::PRESENT_TEMPERATURE, 30);
        }
        fakes
    }

    struct Rig {
        arm: Arm<Bus<FakePort>>,
        t: f64,
        /// 지금까지 나온 것
        replies: Vec<(u64, u64, Reply)>,
        events: Vec<Event>,
        notes: Vec<String>,
        shutdown: bool,
    }

    fn rig_with(fakes: Vec<FakeServo>, auto: bool) -> Rig {
        rig_installed(fakes, auto, TEST_INSTALLATION)
    }

    /// 설치 설정의 글을 골라 띄운 시험대 (준비 자세 같은 설치 값을 볼 때)
    fn rig_installed(fakes: Vec<FakeServo>, auto: bool, installation: &str) -> Rig {
        rig_built(settings(), fakes, auto, installation)
    }

    /// 로봇 설정을 골라 띄운 시험대 (관절 각 보정을 단 설정)
    fn rig_built(settings: Settings, fakes: Vec<FakeServo>, auto: bool, installation: &str) -> Rig {
        let context = Context::from_settings(&settings, None, DT).unwrap();
        let parts = Parts {
            settings,
            installation: Installation::parse(installation).unwrap(),
            worker: Worker::inline(context),
            jog: None,
            auto,
            sim: false,
            poses: AppPoses::memory(),
        };
        let arm = Arm::new(open_fake_bus(fakes), parts, 0.0).unwrap();
        let mut rig = Rig {
            arm,
            t: 0.0,
            replies: Vec::new(),
            events: Vec::new(),
            notes: Vec::new(),
            shutdown: false,
        };
        rig.collect();
        rig
    }

    fn rig() -> Rig {
        rig_with(fakes(&settings(), Some(11)), false)
    }

    fn client(kind: ClientKind, session: u64) -> Client {
        Client {
            kind,
            name: format!("{kind:?}"),
            session: Some(session),
        }
    }

    fn tool() -> Client {
        client(ClientKind::Tool, 1)
    }

    fn app() -> Client {
        client(ClientKind::RobotModule, 2)
    }

    fn pendant() -> Client {
        client(ClientKind::Pendant, 3)
    }

    fn enable(held: bool) -> ToController {
        ToController::Enable(Enable { held })
    }

    fn named(name: &str) -> Target {
        Target::Named {
            name: name.to_owned(),
        }
    }

    fn move_to(to: Target, speed_percent: Option<f64>) -> ToController {
        ToController::MoveJoint(MoveJoint {
            to,
            speed_percent,
            accel_percent: None,
        })
    }

    impl Rig {
        fn collect(&mut self) {
            let outputs = self.arm.take_outputs();
            self.replies.extend(outputs.replies);
            self.events.extend(outputs.events);
            self.notes.extend(outputs.notes);
            self.shutdown |= outputs.shutdown;
        }

        fn send(&mut self, client: &Client, id: u64, command: ToController) {
            self.arm.command(Request {
                client: client.clone(),
                id: Some(id),
                command,
            });
            self.collect();
        }

        /// 번호 없이 보낸다 (허용 신호, 조그)
        fn flow(&mut self, client: &Client, command: ToController) {
            self.arm.command(Request {
                client: client.clone(),
                id: None,
                command,
            });
            self.collect();
        }

        /// 허용을 누른 채(5박자 = 50 ms마다 신호) 조건이 맞을 때까지 박자를 돌린다
        fn held_until(
            &mut self,
            who: &Client,
            limit: usize,
            what: &str,
            done: impl Fn(&Self) -> bool,
        ) {
            for k in 0..limit {
                if done(self) {
                    return;
                }
                if k % 5 == 0 {
                    self.flow(who, enable(true));
                }
                self.tick_with(None);
            }
            assert!(
                done(self),
                "{what}: {limit}박자 안에 되지 않았다. 이벤트 {:?}",
                self.events
            );
        }

        fn paused_by(&self, cause: PauseCause) -> bool {
            self.has(|e| matches!(e, Event::Paused { cause: c, .. } if *c == cause))
        }

        /// 답을 꺼낸다 (없으면 없다)
        fn reply(&mut self, session: u64, id: u64) -> Option<Reply> {
            let index = self
                .replies
                .iter()
                .position(|(s, i, _)| *s == session && *i == id)?;
            Some(self.replies.remove(index).2)
        }

        fn code(&mut self, session: u64, id: u64) -> ReplyCode {
            match self.reply(session, id) {
                Some(answer) => answer.code,
                None => panic!("{session}/{id}의 답이 없다: {:?}", self.replies),
            }
        }

        fn tick_with(&mut self, pad: Option<&PadState>) {
            self.t += DT;
            self.arm.tick(self.t, DT, pad);
            self.collect();
        }

        fn ticks(&mut self, n: usize) {
            for _ in 0..n {
                self.tick_with(None);
            }
        }

        /// 조건이 맞을 때까지 박자를 돌린다
        fn until(&mut self, limit: usize, what: &str, done: impl Fn(&Self) -> bool) {
            for _ in 0..limit {
                if done(self) {
                    return;
                }
                self.tick_with(None);
            }
            assert!(
                done(self),
                "{what}: {limit}박자 안에 되지 않았다. 이벤트 {:?}",
                self.events
            );
        }

        fn has(&self, test: impl Fn(&Event) -> bool) -> bool {
            self.events.iter().any(test)
        }

        fn wire(&mut self) -> &mut horibot_servo::feetech::fake::FakeWire {
            match &mut self.arm.power {
                Power::On(run) => run.joints_for_test().wire(),
                Power::Off(joints) => joints.wire(),
                Power::Bus(bus) => bus.wire(),
                Power::Taken => panic!("버스가 없다"),
            }
        }

        fn fake(&mut self, id: u8) -> &mut FakeServo {
            self.wire()
                .servos
                .iter_mut()
                .find(|f| f.id() == id)
                .unwrap()
        }

        fn torque(&mut self, id: u8) -> bool {
            self.fake(id).get(reg::TORQUE_ENABLE) == reg::TORQUE_ON
        }

        fn targets_deg(&self) -> [f64; 6] {
            self.arm
                .view()
                .targets
                .map(|v| (v.to_degrees() * 1e6).round() / 1e6 + 0.0)
        }

        /// 조종권을 받고 일어나 준비가 될 때까지
        fn wake(&mut self, who: &Client) {
            let session = who.session.unwrap();
            self.send(who, 1, ToController::TakeControl);
            assert_eq!(self.code(session, 1), ReplyCode::Ok);
            self.send(who, 2, ToController::Wake);
            assert_eq!(self.code(session, 2), ReplyCode::Ok);
            self.until(3000, "일어나기", |rig| rig.arm.phase() == Phase::Ready);
        }

        fn phases(&self) -> Vec<Phase> {
            self.events
                .iter()
                .filter_map(|event| match event {
                    Event::PhaseChanged { phase, .. } => Some(*phase),
                    _ => None,
                })
                .collect()
        }
    }

    #[test]
    fn it_starts_off_and_reads_the_resting_arm() {
        let mut rig = rig();
        assert_eq!(rig.arm.phase(), Phase::Off);
        assert_eq!(rig.arm.safety(), Safety::Normal);
        assert!(rig.events.is_empty(), "{:?}", rig.events);
        let view = rig.arm.view();
        for (k, q) in view.q.iter().enumerate() {
            assert!((q.to_degrees() - REST[k]).abs() < 0.1, "{k}: {q}");
        }
        assert_eq!(view.motion, Motion::Still);
        assert_eq!(view.tool, "평행 그리퍼");
        assert!(
            view.gripper.is_none(),
            "꺼짐에서는 그리퍼 서보를 열지 않는다"
        );
        // 꺼짐에서는 쓰지 않는다
        rig.ticks(20);
        assert!(!rig.torque(2));
    }

    fn pose_set(name: &str, q_deg: Option<[f64; 6]>) -> ToController {
        ToController::PoseSet(PoseSet {
            name: name.to_owned(),
            q_deg,
        })
    }

    fn pose_delete(name: &str) -> ToController {
        ToController::PoseDelete(PoseName {
            name: name.to_owned(),
        })
    }

    fn pose_list(app: Option<&str>) -> ToController {
        ToController::PoseList(PoseList {
            app: app.map(str::to_owned),
        })
    }

    /// 답에 실린 자세들
    fn poses_of(answer: Option<Reply>) -> Vec<NamedPose> {
        match answer
            .and_then(|answer| answer.result)
            .map(|result| *result)
        {
            Some(Answer::Poses { poses }) => poses,
            other => panic!("자세 목록이 아니다: {other:?}"),
        }
    }

    /// 응용 자세 바뀜 이벤트: (이름, 지웠나)
    fn pose_changes(rig: &Rig) -> Vec<(String, bool)> {
        rig.events
            .iter()
            .filter_map(|event| match event {
                Event::PoseChanged { name, deleted, .. } => Some((name.clone(), *deleted)),
                _ => None,
            })
            .collect()
    }

    /// 응용 자세 (0050의 6): 넣고 고치고 지우는 것은 조종권을 쥔 손님만 하고(꺼짐에서도: 움직이지 않는다), 목록은
    /// 누구나 묻는다. 공통 자세는 바꾸지 않고, 이름 규칙과 소프트 한계 밖은 받지 않는다. 바뀌면 이벤트와 기록의
    /// 글이 남는다.
    #[test]
    fn app_poses_are_set_by_the_controlling_client_and_listed_by_anyone() {
        let mut rig = rig();
        let (who, other) = (pendant(), tool());
        let q = [10.0, 20.0, 30.0, 40.0, 50.0, 60.0];
        rig.send(&who, 1, pose_set("jenga/대기", Some(q)));
        assert_eq!(rig.code(3, 1), ReplyCode::NoControl);
        rig.send(&who, 2, ToController::TakeControl);
        assert_eq!(rig.code(3, 2), ReplyCode::Ok);
        rig.send(&who, 3, pose_set("jenga/대기", Some(q)));
        let set = poses_of(rig.reply(3, 3));
        assert_eq!(set.len(), 1);
        assert_eq!(
            (set[0].name.as_str(), set[0].q_deg, set[0].common),
            ("jenga/대기", q, false)
        );
        assert_eq!(set[0].by.as_deref(), Some("Pendant"));
        assert_eq!(set[0].calibration_hash.as_deref(), Some("none"));
        assert!(set[0].at_ms.is_some_and(|ms| ms > 1_700_000_000_000));
        assert_eq!(pose_changes(&rig), [("jenga/대기".to_owned(), false)]);
        assert!(
            rig.notes
                .iter()
                .any(|n| n.starts_with("응용 자세 넣음: jenga/대기 = [10.000, 20.000")),
            "{:?}",
            rig.notes
        );
        rig.send(&who, 4, pose_set("jenga/대기", Some([0.0; 6])));
        assert_eq!(rig.code(3, 4), ReplyCode::Ok);
        assert!(
            rig.notes
                .iter()
                .any(|n| n.starts_with("응용 자세 고침: jenga/대기"))
        );
        // 받지 않는 것: 공통 자세, 이름 규칙, 소프트 한계(j3은 -30° ~ 118°), 수가 아닌 값
        let wrong = [
            (5, "home", [0.0; 6]),
            (6, "jenga//a", [0.0; 6]),
            (7, "Jenga/a", [0.0; 6]),
            (8, "jenga/a", [0.0, 0.0, 120.0, 0.0, 0.0, 0.0]),
            (9, "jenga/a", [f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0]),
        ];
        for (id, name, q) in wrong {
            rig.send(&who, id, pose_set(name, Some(q)));
            assert_eq!(rig.code(3, id), ReplyCode::BadValue, "{name} {q:?}");
        }
        rig.send(&who, 10, pose_set("other/b", Some([1.0; 6])));
        assert_eq!(rig.code(3, 10), ReplyCode::Ok);
        // 목록: 조종권 없이, 이름 차례
        rig.send(&other, 1, pose_list(None));
        let all = poses_of(rig.reply(1, 1));
        let names: Vec<&str> = all.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(
            names,
            ["home", "jenga/대기", "other/b", "rest", "rest_above"]
        );
        let home = all.iter().find(|p| p.name == "home").unwrap();
        assert!(home.common && home.by.is_none());
        assert_eq!(home.q_deg, HOME);
        rig.send(&other, 2, pose_list(Some("jenga")));
        let jenga: Vec<String> = poses_of(rig.reply(1, 2))
            .into_iter()
            .map(|p| p.name)
            .collect();
        assert_eq!(jenga, ["jenga/대기"]);
        rig.send(&other, 3, pose_list(Some("젠가")));
        assert_eq!(rig.code(1, 3), ReplyCode::BadValue);
        // 지우기: 조종권을 쥔 손님만. 없는 것과 공통 자세는 받지 않는다
        rig.send(&other, 4, pose_delete("jenga/대기"));
        assert_eq!(rig.code(1, 4), ReplyCode::NoControl);
        rig.send(&who, 11, pose_delete("jenga/대기"));
        assert_eq!(rig.code(3, 11), ReplyCode::Ok);
        rig.send(&who, 12, pose_delete("jenga/대기"));
        assert_eq!(rig.code(3, 12), ReplyCode::BadValue);
        rig.send(&who, 13, pose_delete("rest"));
        assert_eq!(rig.code(3, 13), ReplyCode::BadValue);
        assert_eq!(
            pose_changes(&rig).last(),
            Some(&("jenga/대기".to_owned(), true))
        );
        assert!(
            rig.notes
                .iter()
                .any(|n| n.starts_with("응용 자세 지움: jenga/대기"))
        );
    }

    /// 지금 자세를 응용 자세로 두면 실행 루프의 목표를 0.0001° 단위로 둔다. 이동은 그 이름으로 가고, 줄에 선 이동은
    /// 받을 때의 값으로 간다 (그 뒤에 고쳐도).
    #[test]
    fn the_current_pose_becomes_an_app_pose_to_move_to() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 3, pose_set("demo/홈", None));
        let set = poses_of(rig.reply(1, 3));
        assert_eq!(set[0].q_deg, HOME, "{:?}", set[0].q_deg);
        let away = [20.0, 10.0, 40.0, 30.0, 20.0, 10.0];
        rig.send(&who, 4, move_to(Target::Joints { q_deg: away }, None));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 4), ReplyCode::Ok);
        rig.until(3000, "옮기기", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 4))
        });
        assert_eq!(rig.targets_deg(), away);
        rig.send(&who, 5, move_to(named("demo/홈"), None));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 5), ReplyCode::Ok);
        // 받은 뒤 고쳐도 줄에 선 이동은 받을 때의 값으로 간다
        rig.send(&who, 6, pose_set("demo/홈", Some(away)));
        assert_eq!(rig.code(1, 6), ReplyCode::Ok);
        rig.until(3000, "응용 자세로", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 5))
        });
        assert_eq!(rig.targets_deg(), HOME);
        rig.send(&who, 7, move_to(named("demo/없는 자세"), None));
        rig.tick_with(None);
        let answer = rig.reply(1, 7).unwrap();
        assert_eq!(answer.code, ReplyCode::BadValue, "{answer:?}");
        let detail = answer.detail.unwrap();
        assert!(
            detail.contains("모르는 자세 이름이다: demo/없는 자세")
                && detail.contains("응용 자세 1개"),
            "{detail}"
        );
    }

    /// 적어 둔 자세 (이벤트): 손님, 관절 각 [°], 끝점 [mm]
    fn noted(rig: &Rig) -> Vec<(Client, [f64; 6], [f64; 3])> {
        rig.events
            .iter()
            .filter_map(|event| match event {
                Event::Noted { by, q_deg, tcp } => Some((by.clone(), *q_deg, tcp.xyz_mm)),
                _ => None,
            })
            .collect()
    }

    /// 자세 적어 두기는 움직이지 않아 조종권 없이 받고, 적어 둠 이벤트로 모두에게 알린다 (0048의 4): 꺼짐에서는
    /// 서보가 읽은 각, 준비에서는 실행 루프의 목표다. 끝점은 도구를 단 기구학의 값이다.
    #[test]
    fn noting_the_pose_needs_no_control_and_tells_everyone() {
        let mut rig = rig();
        let who = pendant();
        rig.send(&who, 1, ToController::NotePose);
        assert_eq!(rig.code(3, 1), ReplyCode::Ok);
        let off = noted(&rig);
        assert_eq!(off.len(), 1, "{:?}", rig.events);
        assert_eq!(off[0].0, who);
        assert!(
            off[0].1.iter().zip(REST).all(|(a, b)| (a - b).abs() < 0.1),
            "{:?}",
            off[0].1
        );
        // 다른 손님이 조종하는 준비에서도 받는다
        rig.wake(&tool());
        rig.events.clear();
        rig.send(&who, 2, ToController::NotePose);
        assert_eq!(rig.code(3, 2), ReplyCode::Ok);
        let ready = noted(&rig);
        assert_eq!(ready.len(), 1, "{:?}", rig.events);
        assert!(
            ready[0]
                .1
                .iter()
                .zip(HOME)
                .all(|(a, b)| (a - b).abs() < 1e-3),
            "{:?}",
            ready[0].1
        );
        let tcp = settings().kinematics.tool_pose(&HOME.map(f64::to_radians));
        for k in 0..3 {
            assert!(
                (ready[0].2[k] - tcp.position[k] * 1e3).abs() < 1e-2,
                "{:?}",
                ready[0].2
            );
        }
        assert_eq!(rig.arm.control().map(|c| c.kind), Some(ClientKind::Tool));
    }

    /// 설치 설정에 준비 자세가 있으면 일어날 때 홈 자세 대신 거기로 간다 (책상의 물체가 홈 자세에 가까울 때,
    /// 2026-12-02 다이얼 받침). 소프트 한계 밖의 준비 자세로는 뜨지 않는다.
    #[test]
    fn waking_goes_to_the_installation_ready_pose() {
        let ready = [10.0, 5.0, 30.0, 0.0, 0.0, 0.0];
        let text = format!("{TEST_INSTALLATION}\n[ready]\npose_deg = {ready:?}\n");
        let mut rig = rig_installed(fakes(&settings(), Some(11)), false, &text);
        rig.wake(&tool());
        assert_eq!(rig.phases(), [Phase::Waking, Phase::Ready]);
        assert_eq!(rig.targets_deg(), ready);
        let far = format!("{TEST_INSTALLATION}\n[ready]\npose_deg = [170, 0, 30, 0, 0, 0]\n");
        let settings = settings();
        let parts = Parts {
            installation: Installation::parse(&far).unwrap(),
            worker: Worker::inline(Context::from_settings(&settings, None, DT).unwrap()),
            settings,
            jog: None,
            auto: false,
            sim: false,
            poses: AppPoses::memory(),
        };
        let error = Arm::new(open_fake_bus(fakes(&parts.settings, Some(11))), parts, 0.0)
            .err()
            .unwrap();
        assert!(error.contains("준비 자세에서 j1 170.0°"), "{error}");
    }

    /// 계획만 받기의 답 (번호, 서는 자세, 길 토막).
    fn planned(rig: &mut Rig, id: u64) -> (u64, Vec<[f64; 6]>, Vec<[f64; 6]>) {
        let answer = rig
            .reply(1, id)
            .unwrap_or_else(|| panic!("{id}의 답이 없다"));
        assert_eq!(answer.code, ReplyCode::Ok, "{answer:?}");
        match answer.result.map(|answer| *answer) {
            Some(Answer::Plan {
                plan,
                waypoints_deg,
                path_deg,
                ..
            }) => (plan, waypoints_deg, path_deg),
            other => panic!("계획이 와야 한다: {other:?}"),
        }
    }

    fn plan_to(q_deg: [f64; 6], precise: bool) -> ToController {
        ToController::Plan(Plan {
            motion: PlanMotion::Joint {
                to: Target::Joints { q_deg },
                speed_percent: None,
                accel_percent: None,
            },
            precise,
            from_deg: None,
        })
    }

    /// 계획만 받기 (0050의 4): 움직이지 않고 번호와 길을 답하고, 번호로 실행하면 그 길로 간다. 정밀하게 서기는 J1 ~
    /// J5를 4° 아래인 자리에서 선 뒤 다가간다. 계획한 뒤 팔이 움직였으면 실행하지 않는다.
    #[test]
    fn a_plan_runs_by_its_number_only_from_where_it_was_planned() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        let goal = [20.0, 20.0, 60.0, 100.0, 80.0, 10.0];
        rig.send(&who, 3, plan_to(goal, true));
        rig.tick_with(None);
        let (plan, stops, path) = planned(&mut rig, 3);
        assert_eq!(rig.targets_deg(), HOME, "계획만 받기는 움직이지 않는다");
        assert_eq!(stops.len(), 2, "다가가는 자리와 끝 자세: {stops:?}");
        for k in 0..6 {
            let below = if k < 5 { 4.0 } else { 0.0 };
            assert!((stops[0][k] - (goal[k] - below)).abs() < 1e-3, "{stops:?}");
            assert!((stops[1][k] - goal[k]).abs() < 1e-3, "{stops:?}");
        }
        assert_eq!(path.len(), 3, "출발, 다가가는 자리, 끝: {path:?}");
        rig.send(&who, 4, ToController::RunPlan(RunPlan { plan }));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 4), ReplyCode::Ok);
        rig.until(3000, "계획 실행", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 4))
        });
        assert_eq!(rig.targets_deg(), goal);
        // 한 번 세운 계획은 다시 세우지 않는다
        rig.send(&who, 5, ToController::RunPlan(RunPlan { plan }));
        assert_eq!(rig.code(1, 5), ReplyCode::BadValue);
        // 계획한 뒤 다른 이동으로 팔이 움직였으면 받지 않는다
        rig.send(&who, 6, plan_to(HOME, false));
        rig.tick_with(None);
        let (stale, _, _) = planned(&mut rig, 6);
        rig.send(&who, 7, move_to(named("home"), None));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 7), ReplyCode::Ok);
        rig.until(3000, "홈 자세로", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 7))
        });
        rig.send(&who, 8, ToController::RunPlan(RunPlan { plan: stale }));
        rig.tick_with(None);
        let answer = rig.reply(1, 8).unwrap();
        assert_eq!(answer.code, ReplyCode::BadState, "{answer:?}");
        assert!(answer.detail.unwrap().contains("출발 자세가 바뀌었다"));
    }

    /// 경유 자세 계획 (0050의 4, 0033의 블렌드): 모서리에서 겹치는 거리(`blend_mm`)는 0 ~ 100 mm다. 0과 없음은 같다
    /// (경유 자세마다 선다). 이 시험대는 부딪힘 모델이 없어 잣대가 없으므로 블렌드도 경유 자세마다 선다.
    #[test]
    fn waypoint_plans_take_a_blend_distance() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        let route = vec![
            [20.0, 20.0, 60.0, 100.0, 80.0, 10.0],
            [10.0, 25.0, 70.0, 110.0, 70.0, 0.0],
        ];
        let waypoints = |blend: Option<f64>| {
            ToController::Plan(Plan {
                motion: PlanMotion::Waypoints {
                    q_deg: route.clone(),
                    speed_percent: None,
                    accel_percent: None,
                    blend_mm: blend,
                },
                precise: false,
                from_deg: None,
            })
        };
        for (id, bad) in [(3, -1.0), (4, 101.0), (5, f64::NAN)] {
            rig.send(&who, id, waypoints(Some(bad)));
            rig.tick_with(None);
            assert_eq!(rig.code(1, id), ReplyCode::BadValue, "{bad}");
        }
        let mut answers = Vec::new();
        for (id, blend) in [(6, None), (7, Some(0.0)), (8, Some(20.0))] {
            rig.send(&who, id, waypoints(blend));
            rig.tick_with(None);
            let answer = rig.reply(1, id).unwrap();
            assert_eq!(answer.code, ReplyCode::Ok, "{answer:?}");
            match answer.result.map(|answer| *answer) {
                Some(Answer::Plan {
                    waypoints_deg,
                    path_deg,
                    duration_s,
                    ..
                }) => answers.push((waypoints_deg, path_deg, duration_s)),
                other => panic!("계획이 와야 한다: {other:?}"),
            }
        }
        assert_eq!(answers[0], answers[1], "0과 없음은 같다");
        assert_eq!(answers[1], answers[2], "잣대가 없으면 블렌드하지 않는다");
        assert_eq!(answers[0].0.len(), 2, "경유 자세마다 선다");
    }

    /// 수동 모드의 한계는 계획할 때의 모드로 정한다 (0032의 관절마다 이동 한계 5): 자동 모드에서 세운 계획은 수동
    /// 모드에서 돌리지 않고, 수동 모드에서 다시 세운 계획은 돈다.
    #[test]
    fn a_plan_made_in_auto_mode_does_not_run_in_manual_mode() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        let set = |mode| ToController::SetMode(SetMode { mode });
        rig.send(&who, 3, set(ControlMode::Auto));
        assert_eq!(rig.code(1, 3), ReplyCode::Ok);
        let goal = [20.0, 20.0, 60.0, 100.0, 80.0, 10.0];
        rig.send(&who, 4, plan_to(goal, false));
        rig.tick_with(None);
        let (auto, _, _) = planned(&mut rig, 4);
        rig.send(&who, 5, set(ControlMode::Manual));
        assert_eq!(rig.code(1, 5), ReplyCode::Ok);
        rig.send(&who, 6, ToController::RunPlan(RunPlan { plan: auto }));
        rig.tick_with(None);
        let answer = rig.reply(1, 6).unwrap();
        assert_eq!(answer.code, ReplyCode::BadState, "{answer:?}");
        assert!(
            answer.detail.unwrap().contains("자동 모드에서 세운 계획"),
            "까닭"
        );
        assert_eq!(rig.targets_deg(), HOME);
        rig.send(&who, 7, plan_to(goal, false));
        rig.tick_with(None);
        let (manual, _, _) = planned(&mut rig, 7);
        rig.send(&who, 8, ToController::RunPlan(RunPlan { plan: manual }));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 8), ReplyCode::Ok);
        rig.until(3000, "계획 실행", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 8))
        });
        assert_eq!(rig.targets_deg(), goal);
    }

    /// 시작 자세를 준 계획 (사슬 물음, 0050의 4): 팔이 쉬고 조종권이 없어도 그 자세에서 계획해 답하고, 들지 않는다
    /// (번호 0, 실행되지 않고 들고 있는 계획을 밀어내지 않는다). 같은 자세에서 받은 보통 계획과 답이 같다.
    #[test]
    fn a_plan_from_a_given_pose_is_answered_but_not_kept() {
        let mut rig = rig();
        let who = tool();
        let asker = app();
        let goal = [20.0, 20.0, 60.0, 100.0, 80.0, 10.0];
        let from = |q: [f64; 6]| {
            ToController::Plan(Plan {
                motion: PlanMotion::Joint {
                    to: Target::Joints { q_deg: goal },
                    speed_percent: None,
                    accel_percent: None,
                },
                precise: false,
                from_deg: Some(q),
            })
        };
        let answer_of = |rig: &mut Rig, session: u64, id: u64| {
            let answer = rig
                .reply(session, id)
                .unwrap_or_else(|| panic!("{id}의 답이 없다"));
            assert_eq!(answer.code, ReplyCode::Ok, "{answer:?}");
            match answer.result.map(|answer| *answer) {
                Some(Answer::Plan {
                    plan,
                    start_deg,
                    path_deg,
                    duration_s,
                    ..
                }) => (plan, start_deg, path_deg, duration_s),
                other => panic!("계획이 와야 한다: {other:?}"),
            }
        };
        // 꺼짐이고 조종권이 없는 손님: 받는다
        assert_eq!(rig.arm.phase(), Phase::Off);
        rig.send(&asker, 1, from(HOME));
        rig.tick_with(None);
        let (plan, start, chained, chained_s) = answer_of(&mut rig, 2, 1);
        assert_eq!(plan, 0, "들지 않는 계획의 번호는 0이다");
        assert_eq!(start, HOME);
        assert_eq!(chained.first(), Some(&HOME));
        // 틀린 시작 자세는 받지 않는다
        rig.send(&asker, 2, from([f64::NAN, 0.0, 30.0, 0.0, 0.0, 0.0]));
        rig.tick_with(None);
        assert_eq!(rig.code(2, 2), ReplyCode::BadValue);
        // 같은 자세(일어나면 홈 자세)에서 받은 보통 계획과 같다
        rig.wake(&who);
        assert_eq!(rig.targets_deg(), HOME);
        rig.send(&who, 3, plan_to(goal, false));
        rig.tick_with(None);
        let (kept, _, normal) = planned(&mut rig, 3);
        assert!(kept > 0);
        assert_eq!(chained, normal, "시작 자세를 준 계획과 보통 계획의 길");
        // 팔이 깨어 있어도 시작 자세를 준 계획은 들지 않고 움직이지 않는다
        rig.send(&asker, 4, from(goal));
        rig.tick_with(None);
        let (plan, start, _, _) = answer_of(&mut rig, 2, 4);
        assert_eq!((plan, start), (0, goal));
        assert_eq!(rig.targets_deg(), HOME, "계획만 받기는 움직이지 않는다");
        assert!(chained_s > 0.0);
        // 번호 0은 실행할 수 없고, 들고 있는 계획은 그대로다
        rig.send(&who, 5, ToController::RunPlan(RunPlan { plan: 0 }));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 5), ReplyCode::BadValue);
        rig.send(&who, 6, ToController::RunPlan(RunPlan { plan: kept }));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 6), ReplyCode::Ok);
        rig.until(3000, "계획 실행", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 6))
        });
        assert_eq!(rig.targets_deg(), goal);
    }

    /// 줄에 선 이동이 있으면 그 끝 자세에서 계획하고, 계획 실행도 줄의 차례대로 선다. 직선 이동의 길은 관절이 2°쯤
    /// 갈 때마다 끊어 싣는다.
    #[test]
    fn a_plan_starts_where_the_line_ends() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        let first = [10.0, 20.0, 60.0, 100.0, 90.0, 0.0];
        rig.send(&who, 3, move_to(Target::Joints { q_deg: first }, None));
        rig.send(
            &who,
            4,
            ToController::Plan(Plan {
                motion: PlanMotion::Line {
                    to: Target::Offset {
                        frame: Frame::Base,
                        offset_mm: [0.0, 0.0, 60.0],
                    },
                    speed_mm_s: None,
                    guard: None,
                },
                precise: false,
                from_deg: None,
            }),
        );
        rig.ticks(2);
        assert_eq!(rig.code(1, 3), ReplyCode::Ok);
        let answer = rig.reply(1, 4).unwrap();
        let Some(Answer::Plan {
            plan,
            start_deg,
            path_deg,
            ..
        }) = answer.result.clone().map(|answer| *answer)
        else {
            panic!("계획이 와야 한다: {answer:?}");
        };
        for k in 0..6 {
            assert!((start_deg[k] - first[k]).abs() < 1e-3, "{start_deg:?}");
        }
        assert!(path_deg.len() > 2, "직선은 여러 토막: {path_deg:?}");
        rig.send(&who, 5, ToController::RunPlan(RunPlan { plan }));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 5), ReplyCode::Ok);
        rig.until(4000, "계획 실행", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 5))
        });
        let end = path_deg.last().unwrap();
        let reached = rig.targets_deg();
        for k in 0..6 {
            assert!((reached[k] - end[k]).abs() < 1e-3, "{reached:?} {end:?}");
        }
    }

    /// 설치 설정의 준비 자세는 이름 붙은 자세 `ready`로도 간다 (0050의 4): 설치 설정을 단 로봇 설정에 든다.
    #[test]
    fn the_installation_ready_pose_is_a_named_pose() {
        let ready = [10.0, 5.0, 30.0, 0.0, 0.0, 0.0];
        let text = format!("{TEST_INSTALLATION}\n[ready]\npose_deg = {ready:?}\n");
        let installation = Installation::parse(&text).unwrap();
        let settings = settings().install(&installation);
        assert!(settings.pose("ready").is_some());
        let parts = Parts {
            worker: Worker::inline(Context::from_settings(&settings, None, DT).unwrap()),
            installation,
            settings,
            jog: None,
            auto: false,
            sim: false,
            poses: AppPoses::memory(),
        };
        let arm = Arm::new(open_fake_bus(fakes(&parts.settings, Some(11))), parts, 0.0).unwrap();
        let mut rig = Rig {
            arm,
            t: 0.0,
            replies: Vec::new(),
            events: Vec::new(),
            notes: Vec::new(),
            shutdown: false,
        };
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 3, move_to(named("home"), None));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 3), ReplyCode::Ok);
        rig.until(3000, "홈 자세로", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 3))
        });
        rig.send(&who, 4, move_to(named("ready"), None));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 4), ReplyCode::Ok);
        rig.until(3000, "준비 자세로", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 4))
        });
        assert_eq!(rig.targets_deg(), ready);
    }

    #[test]
    fn waking_checks_turns_the_torque_on_and_goes_home() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        assert_eq!(rig.phases(), [Phase::Waking, Phase::Ready]);
        assert_eq!(rig.targets_deg(), HOME);
        for id in [1, 2, 3, 4, 5, 6, 11] {
            assert!(rig.torque(id), "{id}");
        }
        assert!(rig.arm.view().gripper.is_some());
        // 다시 일어나기는 받지 않는다
        rig.send(&who, 3, ToController::Wake);
        assert_eq!(rig.code(1, 3), ReplyCode::BadState);
    }

    #[test]
    fn waking_is_refused_before_touching_the_servos_when_a_check_fails() {
        let settings = settings();
        let mut hot = fakes(&settings, Some(11));
        hot[1].set(reg::PRESENT_TEMPERATURE, 60);
        let cases = [
            (hot, "j2: 온도 60°C"),
            (fakes(&settings, None), "그리퍼 서보(ID 11)가 답하지 않는다"),
            (
                fakes(&settings, Some(12)),
                "모르는 도구가 달렸다 (서보 ID [12])",
            ),
        ];
        for (fakes, expected) in cases {
            let mut rig = rig_with(fakes, false);
            let who = tool();
            rig.send(&who, 1, ToController::TakeControl);
            rig.send(&who, 2, ToController::Wake);
            let answer = rig.reply(1, 2).unwrap();
            assert_eq!(answer.code, ReplyCode::BadState, "{expected}");
            assert!(
                answer.detail.as_deref().unwrap_or("").contains(expected),
                "{expected}: {answer:?}"
            );
            assert_eq!(rig.arm.phase(), Phase::Off);
            for id in 1..=6 {
                assert!(!rig.torque(id), "{expected}: {id}의 토크를 켰다");
            }
            // 꺼짐으로 돌아가 다시 읽는다
            rig.ticks(15);
            assert!(rig.arm.view().q.iter().all(|q| q.is_finite()), "{expected}");
        }
    }

    #[test]
    fn control_goes_to_one_client_and_people_can_take_it() {
        let mut rig = rig_with(fakes(&settings(), Some(11)), true);
        let (person, module) = (tool(), app());
        rig.send(&module, 1, ToController::TakeControl);
        assert_eq!(rig.code(2, 1), ReplyCode::Ok);
        // 응용이 쥐고 있으면 다른 응용은 받지 못하고, 사람 쪽은 가져간다
        let other = client(ClientKind::RobotModule, 3);
        rig.send(&other, 1, ToController::TakeControl);
        assert_eq!(rig.code(3, 1), ReplyCode::NoControl);
        rig.send(&person, 1, ToController::TakeControl);
        assert_eq!(rig.code(1, 1), ReplyCode::Ok);
        assert_eq!(rig.arm.control().map(|c| c.kind), Some(ClientKind::Tool));
        rig.send(&module, 2, ToController::TakeControl);
        assert_eq!(rig.code(2, 2), ReplyCode::NoControl);
        // 응용은 모드를 바꾸지 못한다
        rig.send(
            &module,
            3,
            ToController::SetMode(SetMode {
                mode: ControlMode::Manual,
            }),
        );
        assert_eq!(rig.code(2, 3), ReplyCode::BadState);
        // 쥐지 않은 쪽은 놓지 못하고, 쥔 쪽이 놓으면 빈다
        rig.send(&module, 4, ToController::ReleaseControl);
        assert_eq!(rig.code(2, 4), ReplyCode::NoControl);
        rig.send(&person, 2, ToController::ReleaseControl);
        assert_eq!(rig.code(1, 2), ReplyCode::Ok);
        assert!(rig.arm.control().is_none());
        let owners: Vec<Option<ClientKind>> = rig
            .events
            .iter()
            .filter_map(|event| match event {
                Event::ControlChanged { owner } => Some(owner.as_ref().map(|c| c.kind)),
                _ => None,
            })
            .collect();
        assert_eq!(
            owners,
            [Some(ClientKind::RobotModule), Some(ClientKind::Tool), None]
        );
    }

    #[test]
    fn apps_move_only_in_auto_mode_and_moves_need_an_id() {
        let mut rig = rig();
        let (person, module) = (tool(), app());
        rig.wake(&person);
        rig.send(&person, 3, ToController::ReleaseControl);
        rig.send(&module, 1, ToController::TakeControl);
        assert_eq!(rig.code(2, 1), ReplyCode::Ok);
        rig.send(&module, 2, move_to(named("rest_above"), None));
        let answer = rig.reply(2, 2).unwrap();
        assert_eq!(answer.code, ReplyCode::BadState);
        assert!(answer.detail.unwrap().contains("수동 모드"));
        // 사람 쪽이 자동 모드로 바꾸면 받는다
        rig.send(
            &person,
            4,
            ToController::SetMode(SetMode {
                mode: ControlMode::Auto,
            }),
        );
        assert_eq!(rig.code(1, 4), ReplyCode::Ok);
        rig.arm.command(Request {
            client: module.clone(),
            id: None,
            command: move_to(named("rest_above"), None),
        });
        assert!(
            rig.arm.take_outputs().replies.is_empty(),
            "번호 없는 명령에는 답하지 않는다"
        );
        rig.send(&module, 3, move_to(named("rest_above"), None));
        rig.tick_with(None);
        assert_eq!(rig.code(2, 3), ReplyCode::Ok);
        rig.until(2000, "이동", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 3))
        });
        assert_eq!(rig.targets_deg(), ABOVE);
    }

    /// 로봇 모듈의 쉬러 가기는 쉬는 자세 위에서만 받고 그 곧은 길로 간다: 다른 후보는 책상 위 물체를 모른다.
    #[test]
    fn a_robot_module_rests_only_from_above_the_rest_pose() {
        let mut rig = rig();
        let (person, module) = (tool(), app());
        rig.wake(&person);
        rig.send(&person, 3, ToController::ReleaseControl);
        rig.send(
            &person,
            4,
            ToController::SetMode(SetMode {
                mode: ControlMode::Auto,
            }),
        );
        assert_eq!(rig.code(1, 4), ReplyCode::Ok);
        rig.send(&module, 1, ToController::TakeControl);
        assert_eq!(rig.code(2, 1), ReplyCode::Ok);
        rig.send(&module, 2, ToController::Rest);
        let refused = rig.reply(2, 2).unwrap();
        assert_eq!(refused.code, ReplyCode::BadState);
        assert!(refused.detail.unwrap().contains("쉬는 자세 위"));
        assert_eq!(rig.arm.phase(), Phase::Ready);
        rig.send(&module, 3, move_to(named("rest_above"), None));
        rig.until(2000, "쉬는 자세 위", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 3))
        });
        rig.send(&module, 5, ToController::Rest);
        rig.tick_with(None);
        assert_eq!(rig.code(2, 5), ReplyCode::Ok);
        rig.until(4000, "앉기", |rig| rig.arm.phase() == Phase::Off);
        let q = rig.arm.view().q;
        assert!((q[1].to_degrees() - REST[1]).abs() < 0.2, "{q:?}");
    }

    #[test]
    fn moves_and_grips_run_in_order_and_a_missed_grasp_cancels_the_rest() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 10, move_to(named("rest_above"), Some(100.0)));
        rig.send(
            &who,
            11,
            move_to(
                Target::Joints {
                    q_deg: [10.0, 0.0, 30.0, 0.0, 0.0, 0.0],
                },
                Some(100.0),
            ),
        );
        // 손가락은 닫혀(0 mm) 있다: 열어 둔 뒤 닫아 잡는다
        rig.send(
            &who,
            20,
            ToController::GripperOpen(GripperOpen {
                width_mm: Some(30.0),
                queued: true,
            }),
        );
        rig.send(
            &who,
            12,
            ToController::GripperGrasp(GripperGrasp {
                width_mm: 0.0,
                outward: false,
                queued: true,
            }),
        );
        rig.send(&who, 13, move_to(named("home"), Some(100.0)));
        // 못 가는 곳은 줄에 넣지 않고 막혔다고 답한다
        rig.send(
            &who,
            14,
            move_to(
                Target::Joints {
                    q_deg: [0.0, 0.0, 170.0, 0.0, 0.0, 0.0],
                },
                None,
            ),
        );
        rig.send(&who, 15, move_to(named("nowhere"), None));
        assert_eq!(rig.code(1, 15), ReplyCode::BadValue);
        rig.ticks(5);
        for id in [10, 11, 20, 12, 13] {
            assert_eq!(rig.code(1, id), ReplyCode::Ok, "{id}");
        }
        assert_eq!(rig.code(1, 14), ReplyCode::Blocked);
        rig.until(3000, "줄", |rig| {
            rig.has(|e| matches!(e, Event::Cancelled { command } if command.id == 13))
        });
        let order: Vec<String> = rig
            .events
            .iter()
            .filter_map(|event| match event {
                Event::Done { command, .. } => Some(format!("끝 {}", command.id)),
                Event::Failed { command, .. } => Some(format!("실패 {}", command.id)),
                Event::Cancelled { command } => Some(format!("취소 {}", command.id)),
                _ => None,
            })
            .collect();
        // 그리퍼가 빈손으로 닫혀 못 잡았다: 뒤의 이동은 버린다
        assert_eq!(order, ["끝 10", "끝 11", "실패 12", "취소 13"]);
        assert_eq!(rig.targets_deg(), [10.0, 0.0, 30.0, 0.0, 0.0, 0.0]);
    }

    fn grasp(width_mm: f64, outward: bool) -> ToController {
        ToController::GripperGrasp(GripperGrasp {
            width_mm,
            outward,
            queued: false,
        })
    }

    fn release(width_mm: Option<f64>) -> ToController {
        ToController::GripperRelease(GripperRelease {
            width_mm,
            queued: false,
        })
    }

    #[test]
    fn a_spread_grasp_is_held_outward_and_released_the_other_way() {
        let grip = |rig: &Rig| rig.arm.view().gripper.map(|gripper| gripper.grip);
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        // 가는 쪽이 맞지 않는 잡기는 받지 않는다: 손가락이 닫혀(0 mm) 있어 닫아 잡기는 갈 데가 없다
        rig.send(&who, 3, grasp(0.0, false));
        assert_eq!(rig.code(1, 3), ReplyCode::BadValue);
        // 잡은 것이 없으면 풀지 않는다
        rig.send(&who, 4, release(None));
        assert_eq!(rig.code(1, 4), ReplyCode::BadState);
        // 블록 홈에 손가락을 넣고 벌린다: 30 mm를 향해 가다 홈 벽에 막힌다
        rig.send(&who, 5, grasp(30.0, true));
        assert_eq!(rig.code(1, 5), ReplyCode::Ok);
        rig.ticks(40);
        rig.fake(11).held = true;
        rig.until(600, "벌려 잡음", |rig| {
            grip(rig) == Some(ApiGrip::Grasped)
        });
        let held = rig.arm.view().gripper.unwrap().held.unwrap();
        assert!(held.outward, "{held:?}");
        assert!(held.width_mm > 3.0 && held.width_mm < 15.0, "{held:?}");
        // 벌려 잡은 채 더 벌리는 풀기는 잡은 쪽이라 받지 않는다
        rig.send(&who, 6, release(Some(held.width_mm + 5.0)));
        assert_eq!(rig.code(1, 6), ReplyCode::BadValue);
        // 폭을 주지 않으면 잡은 폭에서 풀기 거리(6 mm)만큼 좁힌다
        rig.fake(11).held = false;
        rig.send(&who, 7, release(None));
        assert_eq!(rig.code(1, 7), ReplyCode::Ok);
        rig.until(600, "풀림", |rig| grip(rig) == Some(ApiGrip::Reached));
        let gripper = rig.arm.view().gripper.unwrap();
        assert!(
            (gripper.width - (held.width_mm - 6.0)).abs() < 1.0,
            "{gripper:?}"
        );
        assert_eq!(gripper.held, None);
        // 벌려 잡기는 지금보다 넓게만 간다
        rig.send(&who, 8, grasp(gripper.width - 1.0, true));
        assert_eq!(rig.code(1, 8), ReplyCode::BadValue);
    }

    /// 위로 30 mm 가는 지킴이 있는 직선 (10 mm/s, 부하 바뀜 10 %)
    fn guarded_up(then: GuardThen) -> ToController {
        ToController::MoveLine(MoveLine {
            to: Target::Offset {
                frame: Frame::Base,
                offset_mm: [0.0, 0.0, 30.0],
            },
            speed_mm_s: Some(10.0),
            guard: Some(Guard {
                load_change_percent: Some(10.0),
                lag_deg: None,
                then,
            }),
        })
    }

    /// 그 명령의 끝 이벤트에 실린 지킴이 까닭
    fn done_trip(rig: &Rig, id: u64) -> Option<GuardTrip> {
        rig.events.iter().find_map(|event| match event {
            Event::Done { command, guard } if command.id == id => guard.clone(),
            _ => None,
        })
    }

    fn done(rig: &Rig, id: u64) -> bool {
        rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == id))
    }

    /// 일어나 직선을 시작할 자세로 간다: 홈 자세에서는 위로 가는 직선이 막혀, a_plan_starts_where_the_line_ends와
    /// 같은 자세에서 시작한다
    fn wake_for_lines(rig: &mut Rig, who: &Client) {
        rig.wake(who);
        let q_deg = [10.0, 20.0, 60.0, 100.0, 90.0, 0.0];
        rig.send(who, 30, move_to(Target::Joints { q_deg }, None));
        rig.until(3000, "직선 시작 자세", |rig| done(rig, 30));
        assert_eq!(rig.code(1, 30), ReplyCode::Ok);
    }

    #[test]
    fn a_guarded_line_holds_where_it_stopped_and_drops_the_rest_of_the_line() {
        let mut rig = rig();
        let who = tool();
        wake_for_lines(&mut rig, &who);
        rig.send(&who, 3, guarded_up(GuardThen::Hold));
        rig.send(&who, 4, move_to(named("home"), None));
        rig.until(300, "직선 시작", |rig| {
            rig.arm.motion() == Motion::Moving
        });
        rig.ticks(100);
        for id in [3, 4] {
            assert_eq!(rig.code(1, id), ReplyCode::Ok, "{id}");
        }
        assert!(!done(&rig, 3));
        rig.fake(3).held = true; // 끝점이 물건에 닿아 J3가 더 가지 못한다
        rig.until(200, "지킴이", |rig| done(rig, 3));
        let trip = done_trip(&rig, 3).expect("끝 이벤트에 까닭이 실린다");
        assert_eq!((trip.cause, trip.joint), (GuardCause::Load, 3));
        assert!(trip.value > trip.limit && trip.limit == 10.0, "{trip:?}");
        assert!(
            trip.traveled_mm > 3.0 && trip.traveled_mm < 30.0,
            "{trip:?}"
        );
        // 줄의 나머지는 버리고(이 직선의 끝에서 계획했다) 선 자리에서 버틴다
        assert!(rig.has(|e| matches!(e, Event::Cancelled { command } if command.id == 4)));
        assert_eq!(rig.arm.motion(), Motion::Still);
    }

    /// 계획만 받기의 직선에 실은 지킴이는 계획 실행에서 직선 이동의 지킴이처럼 건다 (로봇 모듈의 지킴이 있는 직선).
    #[test]
    fn a_planned_line_carries_its_guard() {
        let mut rig = rig();
        let who = tool();
        wake_for_lines(&mut rig, &who);
        let ToController::MoveLine(MoveLine {
            to,
            speed_mm_s,
            guard,
        }) = guarded_up(GuardThen::Hold)
        else {
            unreachable!()
        };
        rig.send(
            &who,
            3,
            ToController::Plan(Plan {
                motion: PlanMotion::Line {
                    to,
                    speed_mm_s,
                    guard,
                },
                precise: false,
                from_deg: None,
            }),
        );
        rig.ticks(2);
        let answer = rig.reply(1, 3).unwrap();
        let Some(Answer::Plan { plan, .. }) = answer.result.clone().map(|answer| *answer) else {
            panic!("계획이 와야 한다: {answer:?}");
        };
        rig.send(&who, 4, ToController::RunPlan(RunPlan { plan }));
        rig.until(300, "직선 시작", |rig| {
            rig.arm.motion() == Motion::Moving
        });
        rig.ticks(100);
        assert!(!done(&rig, 4));
        rig.fake(3).held = true; // 끝점이 물건에 닿아 J3가 더 가지 못한다
        rig.until(200, "지킴이", |rig| done(rig, 4));
        let trip = done_trip(&rig, 4).expect("끝 이벤트에 까닭이 실린다");
        assert_eq!((trip.cause, trip.joint), (GuardCause::Load, 3));
        assert_eq!(rig.arm.motion(), Motion::Still);
        // 틀린 지킴이는 계획하지 않는다
        rig.send(
            &who,
            5,
            ToController::Plan(Plan {
                motion: PlanMotion::Line {
                    to: named("home"),
                    speed_mm_s: None,
                    guard: Some(Guard {
                        load_change_percent: None,
                        lag_deg: None,
                        then: GuardThen::Hold,
                    }),
                },
                precise: false,
                from_deg: None,
            }),
        );
        rig.ticks(2);
        assert_eq!(rig.code(1, 5), ReplyCode::BadValue);
    }

    #[test]
    fn a_guarded_line_retreats_the_way_it_came_and_then_reports() {
        let tip = |rig: &Rig| {
            let q = rig.arm.view().targets;
            rig.arm.settings.kinematics.tool_pose(&q).position
        };
        let mut rig = rig();
        let who = tool();
        wake_for_lines(&mut rig, &who);
        let start = tip(&rig);
        rig.send(&who, 3, guarded_up(GuardThen::Retreat { distance_mm: 5.0 }));
        rig.until(300, "직선 시작", |rig| {
            rig.arm.motion() == Motion::Moving
        });
        rig.ticks(150);
        rig.fake(3).held = true;
        rig.until(100, "지킴이", |rig| rig.arm.motion() == Motion::Stopping);
        rig.fake(3).held = false; // 물러나면 닿은 것에서 떨어진다
        assert!(!done(&rig, 3), "물러난 뒤에 알린다");
        rig.until(1500, "물러남", |rig| done(rig, 3));
        let trip = done_trip(&rig, 3).expect("끝 이벤트에 까닭이 실린다");
        assert_eq!(trip.cause, GuardCause::Load);
        let end = tip(&rig);
        // 걸린 자리에서 감속해 조금 더 간 뒤 들어온 길로 5 mm 내려왔다
        let rose = (end[2] - start[2]) * 1e3;
        let expected = trip.traveled_mm - 5.0;
        assert!(
            rose > expected - 0.1 && rose < expected + 2.0,
            "{rose} {trip:?}"
        );
        assert!((end[0] - start[0]).abs() < 1e-4 && (end[1] - start[1]).abs() < 1e-4);
    }

    /// 간 거리보다 길게 물러나라고 해도 직선의 시작에서 멈춘다: 시작 뒤는 응용이 장면과 견주지 않았다.
    #[test]
    fn a_retreat_stops_at_the_start_of_the_line() {
        let tip = |rig: &Rig| {
            let q = rig.arm.view().targets;
            rig.arm.settings.kinematics.tool_pose(&q).position
        };
        let mut rig = rig();
        let who = tool();
        wake_for_lines(&mut rig, &who);
        let start = tip(&rig);
        rig.send(
            &who,
            3,
            guarded_up(GuardThen::Retreat {
                distance_mm: 2000.0,
            }),
        );
        rig.until(300, "직선 시작", |rig| {
            rig.arm.motion() == Motion::Moving
        });
        rig.ticks(100);
        rig.fake(3).held = true;
        rig.until(100, "지킴이", |rig| rig.arm.motion() == Motion::Stopping);
        rig.fake(3).held = false;
        rig.until(1500, "물러남", |rig| done(rig, 3));
        let trip = done_trip(&rig, 3).expect("끝 이벤트에 까닭이 실린다");
        assert!(trip.traveled_mm > 1.0, "{trip:?}");
        let end = tip(&rig);
        for k in 0..3 {
            assert!(
                (end[k] - start[k]).abs() < 1e-4,
                "직선의 시작으로 돌아왔다: {end:?} {start:?}"
            );
        }
    }

    #[test]
    fn pause_keeps_the_queue_and_stop_drops_it_and_releases_control() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(
            &who,
            20,
            move_to(
                Target::Joints {
                    q_deg: [40.0, 0.0, 30.0, 0.0, 0.0, 0.0],
                },
                Some(50.0),
            ),
        );
        rig.send(
            &who,
            21,
            move_to(Target::Joints { q_deg: HOME }, Some(50.0)),
        );
        rig.ticks(50);
        rig.send(&who, 22, ToController::Pause);
        assert_eq!(rig.code(1, 22), ReplyCode::Ok);
        rig.ticks(100);
        assert_eq!(rig.arm.view().motion, Motion::Paused);
        let stood = rig.targets_deg();
        rig.ticks(30);
        assert_eq!(rig.targets_deg(), stood);
        rig.send(&who, 23, ToController::Resume);
        assert_eq!(rig.code(1, 23), ReplyCode::Ok);
        rig.until(2000, "첫 이동", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 20))
        });
        // 둘째 이동 중에 남이 보낸 정지: 서고, 줄을 버리고, 조종권을 푼다
        rig.ticks(20);
        let stranger = client(ClientKind::Pendant, 9);
        rig.send(&stranger, 1, ToController::Stop);
        assert_eq!(rig.code(9, 1), ReplyCode::Ok);
        assert!(rig.arm.control().is_none());
        assert!(rig.has(|e| matches!(e, Event::Failed { command, .. } if command.id == 21)));
        rig.until(200, "서기", |rig| rig.arm.view().motion == Motion::Still);
        // 다시 받아야 움직인다
        rig.send(&who, 24, move_to(named("home"), None));
        assert_eq!(rig.code(1, 24), ReplyCode::NoControl);
    }

    #[test]
    fn resting_closes_the_gripper_seats_the_arm_and_turns_the_torque_off() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(
            &who,
            3,
            ToController::GripperOpen(GripperOpen {
                width_mm: Some(40.0),
                queued: false,
            }),
        );
        assert_eq!(rig.code(1, 3), ReplyCode::Ok);
        rig.until(1000, "그리퍼", |rig| {
            rig.has(|e| matches!(e, Event::GripperDone { .. }))
        });
        rig.send(&who, 4, ToController::Rest);
        rig.tick_with(None);
        assert_eq!(rig.code(1, 4), ReplyCode::Ok);
        rig.until(4000, "쉬러 가기", |rig| rig.arm.phase() == Phase::Off);
        assert_eq!(
            rig.phases(),
            [Phase::Waking, Phase::Ready, Phase::Resting, Phase::Off]
        );
        for id in [1, 2, 3, 4, 5, 6] {
            assert!(!rig.torque(id), "{id}");
        }
        let q = rig.arm.view().q;
        assert!((q[1].to_degrees() - REST[1]).abs() < 0.2, "{q:?}");
        assert!(!rig.shutdown);
    }

    /// 앉는 마지막 길은 천천히 간다: 책상에 눕는 자세면 손목이 책상에 닿는 길이다.
    #[test]
    fn the_last_way_to_the_seat_is_slow() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 3, ToController::Rest);
        rig.tick_with(None);
        let (mut before, mut fastest) = (rig.targets_deg()[1], 0.0f64);
        for _ in 0..4000 {
            if rig.arm.phase() == Phase::Off {
                break;
            }
            rig.tick_with(None);
            let now = rig.targets_deg()[1];
            if before > ABOVE[1] + 0.01 {
                fastest = fastest.max((now - before) / DT);
            }
            before = now;
        }
        assert_eq!(rig.arm.phase(), Phase::Off);
        let limit = settings().run_loop.max_speed.to_degrees() * SEAT_SPEED;
        assert!(
            fastest > limit * 0.9 && fastest < limit * 1.01,
            "{fastest} {limit}"
        );
    }

    /// 내려가다 무엇에 막혀 앉지 못하면(책상에 블록이나 손이 있을 때) 누른 채 있지 않고 쉬는 자세 위로 되돌아 올라
    /// 까닭을 알리고 버틴다. 토크는 끄지 않는다.
    #[test]
    fn an_arm_that_cannot_seat_goes_back_above_the_rest_and_holds() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 3, ToController::Rest);
        rig.tick_with(None);
        assert_eq!(rig.code(1, 3), ReplyCode::Ok);
        // 무엇을 눌러 J2가 앉는 폭(2°)보다 많이(3°) 덜 내려간다
        rig.until(4000, "막힐 자리", |rig| {
            rig.targets_deg()[1] > REST[1] - 3.0
        });
        rig.fake(2).sag = raw(3.0) - raw(0.0);
        rig.until(1000, "끝까지 내려가기", |rig| {
            rig.targets_deg()[1] > REST[1] - 0.001
        });
        rig.until(1000, "되돌아 오르기", |rig| {
            rig.targets_deg()[1] < REST[1] - 0.1
        });
        assert_eq!(rig.arm.phase(), Phase::Resting);
        rig.fake(2).sag = 0;
        rig.until(2000, "위에 서기", |rig| rig.arm.phase() == Phase::Ready);
        assert_eq!(rig.targets_deg(), ABOVE);
        assert!(rig.torque(2));
        let reason = rig.arm.view().reason.expect("까닭을 알린다");
        assert!(reason.detail.contains("앉지 않았다"), "{reason:?}");
        // 치운 뒤 다시 보내면 앉는다
        rig.send(&who, 4, ToController::Rest);
        rig.until(4000, "쉬러 가기", |rig| rig.arm.phase() == Phase::Off);
        assert!(!rig.torque(2));
    }

    /// 서보가 쉬는 기준에 닿아 서면(과열 정지) 사람 쪽은 확인 없이 쉬러 보낼 수 있다: 짐이 큰 자세에서 서서 버티면
    /// 식지 않고 더 오른다 (2026-12-04, 0032의 온도). 가는 동안 뜨거워도 서지 않고 앉아 토크를 끈다. 응용은 보내지
    /// 못하고, 멈춤은 꺼진 뒤 사람이 확인해 푼다.
    #[test]
    fn an_overheat_stop_still_lets_a_person_send_the_arm_to_rest() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        let hot = settings().run_loop.temperature_rest as i32 + 2;
        rig.fake(2).set(reg::PRESENT_TEMPERATURE, hot);
        rig.until(300, "과열 정지", |rig| {
            rig.arm.safety() == Safety::Stopped
        });
        assert!(rig.has(|e| matches!(
            e,
            Event::ProtectiveStop {
                cause: StopCause::Overheat,
                ..
            }
        )));
        rig.send(&app(), 1, ToController::Rest);
        assert_eq!(rig.code(2, 1), ReplyCode::BadState);
        rig.send(&who, 3, ToController::TakeControl);
        assert_eq!(rig.code(1, 3), ReplyCode::Ok);
        rig.send(&who, 4, ToController::Rest);
        rig.tick_with(None);
        assert_eq!(rig.code(1, 4), ReplyCode::Ok);
        rig.until(4000, "쉬러 가기", |rig| rig.arm.phase() == Phase::Off);
        for id in [1, 2, 3, 4, 5, 6] {
            assert!(!rig.torque(id), "{id}");
        }
        let q = rig.arm.view().q;
        assert!((q[1].to_degrees() - REST[1]).abs() < 0.2, "{q:?}");
        assert_eq!(rig.arm.safety(), Safety::Stopped);
        rig.fake(2).set(reg::PRESENT_TEMPERATURE, 30);
        rig.send(&who, 5, ToController::Recover);
        assert_eq!(rig.code(1, 5), ReplyCode::Ok);
        assert_eq!(rig.arm.safety(), Safety::Normal);
    }

    /// 쉬러 가는 동안 뜨거워져도 세우지 않고 마저 앉는다 (쉬는 자세가 식히는 자리다).
    #[test]
    fn getting_hot_on_the_way_to_rest_does_not_stop_the_arm() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 3, ToController::Rest);
        rig.tick_with(None);
        assert_eq!(rig.code(1, 3), ReplyCode::Ok);
        rig.ticks(20);
        assert_eq!(rig.arm.phase(), Phase::Resting);
        let hot = settings().run_loop.temperature_rest as i32 + 2;
        rig.fake(3).set(reg::PRESENT_TEMPERATURE, hot);
        rig.until(4000, "쉬러 가기", |rig| rig.arm.phase() == Phase::Off);
        assert_eq!(rig.arm.safety(), Safety::Normal);
        assert!(!rig.has(|e| matches!(e, Event::ProtectiveStop { .. })));
        for id in [1, 2, 3, 4, 5, 6] {
            assert!(!rig.torque(id), "{id}");
        }
    }

    #[test]
    fn shutdown_rests_first_and_then_asks_the_service_to_power_off() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        // 응용은 끄지 못한다
        rig.send(&app(), 1, ToController::Shutdown);
        assert_eq!(rig.code(2, 1), ReplyCode::BadState);
        rig.send(&who, 5, ToController::Shutdown);
        rig.tick_with(None);
        assert_eq!(rig.code(1, 5), ReplyCode::Ok);
        rig.until(4000, "끄기", |rig| rig.shutdown);
        assert_eq!(rig.arm.phase(), Phase::ShuttingDown);
        assert!(!rig.torque(2));
    }

    #[test]
    fn a_restarted_controller_holds_the_powered_arm_until_a_person_confirms() {
        let settings = settings();
        let mut fakes = fakes(&settings, Some(11));
        for fake in &mut fakes {
            let position = fake.get(reg::PRESENT_POSITION);
            fake.set(reg::GOAL_POSITION, position);
            fake.set(reg::TORQUE_ENABLE, reg::TORQUE_ON);
        }
        let mut rig = rig_with(fakes, true);
        assert_eq!(rig.arm.phase(), Phase::Ready);
        assert_eq!(rig.arm.safety(), Safety::Stopped);
        // 어느 서보가 켜져 있었는지 기록에 남는다
        assert!(
            rig.notes.iter().any(|n| n.contains("이어받는다")
                && n.contains("j1(ID 1) 토크 켜짐")
                && n.contains("j6(ID 6) 토크 켜짐")),
            "{:?}",
            rig.notes
        );
        assert!(rig.has(|e| matches!(
            e,
            Event::ProtectiveStop {
                cause: StopCause::Other,
                ..
            }
        )));
        rig.ticks(20);
        for (k, q) in rig.targets_deg().iter().enumerate() {
            assert!((q - REST[k]).abs() < 0.1, "그 자리에서 버틴다: {k} {q}");
        }
        let who = tool();
        rig.send(&who, 1, ToController::TakeControl);
        rig.send(&who, 2, move_to(named("home"), None));
        assert_eq!(rig.code(1, 2), ReplyCode::BadState);
        // 응용은 확인하지 못하고, 사람 쪽은 한다
        rig.send(&app(), 1, ToController::Recover);
        assert_eq!(rig.code(2, 1), ReplyCode::BadState);
        rig.send(&who, 3, ToController::Recover);
        assert_eq!(rig.code(1, 3), ReplyCode::Ok);
        assert_eq!(rig.arm.safety(), Safety::Normal);
        assert!(rig.has(|e| matches!(e, Event::Recovered { .. })));
    }

    #[test]
    fn garbled_servo_replies_are_noted_with_their_bytes_but_not_every_tick() {
        let mut rig = rig();
        rig.ticks(5);
        rig.notes.clear();
        // 꺼짐의 읽기(동기 읽기)에서 깨진 응답: 받은 바이트와 같이 글로 남는다
        rig.wire().garble_next = 1;
        rig.ticks(12);
        let garbled: Vec<&String> = rig
            .notes
            .iter()
            .filter(|n| n.starts_with("서보 응답이 깨졌다"))
            .collect();
        assert_eq!(garbled.len(), 1, "{:?}", rig.notes);
        assert!(garbled[0].contains("동기 읽기") && garbled[0].contains("ff ff"));
        // 1초 안에 또 깨지면 세어 두었다가 다음 글에 붙인다
        rig.wire().garble_next = 2;
        rig.ticks(30);
        rig.ticks(80);
        rig.wire().garble_next = 1;
        rig.ticks(12);
        let garbled: Vec<&String> = rig
            .notes
            .iter()
            .filter(|n| n.starts_with("서보 응답이 깨졌다"))
            .collect();
        assert_eq!(garbled.len(), 2, "{:?}", rig.notes);
        assert!(garbled[1].contains("깨진 응답 2번 더"), "{}", garbled[1]);
        // 서비스를 멈출 때 서보마다 성적을 남긴다
        rig.arm.stop_for_exit();
        rig.collect();
        assert!(
            rig.notes
                .iter()
                .any(|n| n.starts_with("서보 통신 (서비스가 뜬 뒤): 서보 1 성공")),
            "{:?}",
            rig.notes
        );
    }

    #[test]
    fn a_servo_fault_trips_to_manual_without_control_until_cleared_and_confirmed() {
        let mut rig = rig_with(fakes(&settings(), Some(11)), true);
        let who = tool();
        rig.wake(&who);
        assert_eq!(rig.arm.mode(), ControlMode::Auto);
        rig.fake(3).set(reg::STATUS, 32);
        rig.ticks(2);
        assert_eq!(rig.arm.safety(), Safety::Fault);
        assert!(rig.arm.control().is_none());
        assert_eq!(rig.arm.mode(), ControlMode::Manual);
        assert!(rig.has(|e| matches!(
            e,
            Event::Fault {
                cause: FaultCause::ServoProtection,
                joint: Some(3),
                ..
            }
        )));
        // 보호가 남아 있으면 확인해도 풀리지 않는다
        rig.send(&who, 3, ToController::Recover);
        assert_eq!(rig.code(1, 3), ReplyCode::BadState);
        rig.fake(3).set(reg::STATUS, 0);
        rig.send(&who, 4, ToController::Recover);
        assert_eq!(rig.code(1, 4), ReplyCode::Ok);
        assert_eq!(rig.arm.safety(), Safety::Normal);
    }

    #[test]
    fn losing_the_controlling_connection_while_moving_is_a_protective_stop() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 3, move_to(named("rest_above"), Some(50.0)));
        rig.ticks(30);
        rig.arm.disconnected(1);
        rig.collect();
        assert_eq!(rig.arm.safety(), Safety::Stopped);
        assert!(rig.arm.control().is_none());
        assert!(rig.has(|e| matches!(
            e,
            Event::ProtectiveStop {
                cause: StopCause::Disconnected,
                ..
            }
        )));
    }

    #[test]
    fn the_gamepad_wakes_stops_confirms_and_powers_off() {
        let mut rig = rig();
        let pad = |lt: f64, buttons: u32| PadState {
            lt,
            buttons,
            ..PadState::default()
        };
        rig.tick_with(Some(&pad(0.0, 0)));
        // LT를 쥔 채 홈: 조종권을 가져가고 일어난다. LT를 쥔 동안만 간다
        rig.tick_with(Some(&pad(1.0, 0)));
        rig.tick_with(Some(&pad(1.0, button::HOME)));
        assert_eq!(rig.arm.phase(), Phase::Waking);
        assert_eq!(rig.arm.control().map(|c| c.kind), Some(ClientKind::Gamepad));
        for _ in 0..3000 {
            if rig.arm.phase() == Phase::Ready {
                break;
            }
            rig.tick_with(Some(&pad(1.0, 0)));
        }
        assert_eq!(rig.arm.phase(), Phase::Ready);
        assert_eq!(rig.targets_deg(), HOME);
        // B: 서고 조종권을 놓는다
        rig.tick_with(Some(&pad(0.0, button::B)));
        assert!(rig.arm.control().is_none());
        // 고장 뒤 A를 1초 쥐면 확인이다
        rig.fake(2).set(reg::STATUS, 32);
        rig.tick_with(Some(&pad(0.0, 0)));
        assert_eq!(rig.arm.safety(), Safety::Fault);
        rig.fake(2).set(reg::STATUS, 0);
        for _ in 0..50 {
            rig.tick_with(Some(&pad(0.0, button::A)));
        }
        assert_eq!(rig.arm.safety(), Safety::Fault, "0.5초로는 아직");
        for _ in 0..60 {
            rig.tick_with(Some(&pad(0.0, button::A)));
        }
        assert_eq!(rig.arm.safety(), Safety::Normal);
        // 쉬러 가서 꺼진 뒤 +를 3초 쥐면 파이를 끈다
        let who = tool();
        rig.send(&who, 1, ToController::TakeControl);
        rig.send(&who, 2, ToController::Rest);
        rig.until(4000, "쉬러 가기", |rig| rig.arm.phase() == Phase::Off);
        rig.tick_with(Some(&pad(0.0, 0)));
        for _ in 0..250 {
            rig.tick_with(Some(&pad(0.0, button::PLUS)));
        }
        assert!(!rig.shutdown, "2.5초로는 아직");
        for _ in 0..60 {
            rig.tick_with(Some(&pad(0.0, button::PLUS)));
        }
        assert!(rig.shutdown);
        assert_eq!(rig.arm.phase(), Phase::ShuttingDown);
    }

    #[test]
    fn without_servo_power_it_waits_and_says_why_until_the_servos_answer() {
        let mut rig = rig_with(Vec::new(), false);
        assert_eq!(rig.arm.phase(), Phase::Off);
        let reason = rig.arm.view().reason.unwrap();
        assert_eq!(reason.kind, ReasonKind::NoServoPower);
        assert!(reason.detail.starts_with(NO_ANSWER));
        let who = tool();
        rig.send(&who, 1, ToController::TakeControl);
        rig.send(&who, 2, ToController::Wake);
        let answer = rig.reply(1, 2).unwrap();
        assert_eq!(answer.code, ReplyCode::BadState);
        assert!(
            answer.detail.unwrap().starts_with(NO_ANSWER),
            "도구보다 서보 전원을 먼저 알린다"
        );
        // + 플러그를 꽂으면 다시 열어 읽는다
        let fakes = fakes(&settings(), Some(11));
        match &mut rig.arm.power {
            Power::Bus(bus) => bus.wire().servos.extend(fakes),
            _ => panic!("버스만 쥐고 있어야 한다"),
        }
        rig.ticks(120);
        assert!(
            rig.arm.view().reason.is_none(),
            "{:?}",
            rig.arm.view().reason
        );
        assert!(rig.arm.view().q.iter().all(|q| q.is_finite()));
        rig.send(&who, 3, ToController::Wake);
        assert_eq!(rig.code(1, 3), ReplyCode::Ok);
    }

    #[test]
    fn a_dropped_connection_drops_its_queue_even_while_standing_still() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 3, ToController::Pause);
        rig.send(&who, 4, move_to(named("rest_above"), None));
        rig.send(&who, 5, move_to(named("home"), None));
        rig.ticks(3);
        assert_eq!(rig.arm.view().queued, 2);
        rig.arm.disconnected(1);
        rig.collect();
        // 서 있었으므로 보호 정지는 아니다
        assert_eq!(rig.arm.safety(), Safety::Normal);
        assert!(rig.arm.control().is_none());
        assert_eq!(rig.arm.view().queued, 0);
        for id in [4, 5] {
            assert!(
                rig.has(|e| matches!(e, Event::Cancelled { command } if command.id == id)),
                "{id}"
            );
        }
    }

    /// 조그 설정(부딪힘 지킴이)이 없는 컨트롤러는 API의 조그를 받지 않는다. 조그로 움직이는 것은 시뮬레이션의
    /// 하루 시험(`tests/serve.rs`)이 본다.
    #[test]
    fn api_jog_needs_the_jog_kit() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(
            &who,
            7,
            ToController::Jog(Jog {
                kind: JogKind::Joint,
                frame: JogFrame::Base,
                axes: [0.0; 6],
                speed: JogSpeed::Slow,
            }),
        );
        let answer = rig.reply(1, 7).unwrap();
        assert_eq!(answer.code, ReplyCode::BadState);
        assert!(answer.detail.unwrap().contains("조그 설정"));
    }

    /// 수동 모드의 펜던트는 허용을 누르는 동안만 움직인다: 허용 없이는 받지 않고, 가는 중에 놓으면 그 길 위에 서고,
    /// 다시 누른 채 같은 명령을 보내야 이어 간다 (0048의 2).
    #[test]
    fn a_pendant_wakes_only_while_its_enable_is_held() {
        let mut rig = rig();
        let who = pendant();
        rig.send(&who, 1, ToController::TakeControl);
        assert_eq!(rig.code(3, 1), ReplyCode::Ok);
        rig.send(&who, 2, ToController::Wake);
        let answer = rig.reply(3, 2).unwrap();
        assert_eq!(answer.code, ReplyCode::BadState);
        assert!(answer.detail.unwrap().contains("허용"));

        rig.flow(&who, enable(true));
        rig.tick_with(None);
        assert_eq!(
            rig.arm.view().enable.map(|c| c.kind),
            Some(ClientKind::Pendant)
        );
        rig.send(&who, 3, ToController::Wake);
        assert_eq!(rig.code(3, 3), ReplyCode::Ok);
        rig.held_until(&who, 3000, "홈 자세로 움직인다", |rig| {
            rig.arm.view().motion == Motion::Moving
        });
        rig.flow(&who, enable(false));
        rig.tick_with(None);
        assert!(rig.paused_by(PauseCause::Released), "{:?}", rig.events);
        let reason = rig.arm.view().reason.unwrap();
        assert_eq!(reason.kind, ReasonKind::EnableReleased);
        assert_eq!(reason.by.map(|c| c.kind), Some(ClientKind::Pendant));
        // 감속해 선 뒤로는 목표가 바뀌지 않는다
        rig.ticks(100);
        let stopped = rig.targets_deg();
        rig.ticks(100);
        assert_eq!(rig.targets_deg(), stopped);
        assert_eq!(rig.arm.phase(), Phase::Waking);
        assert!(rig.arm.view().enable.is_none());

        // 허용 없이 같은 명령은 받지 않고, 누른 채 보내면 이어 간다
        rig.send(&who, 4, ToController::Wake);
        assert_eq!(rig.code(3, 4), ReplyCode::BadState);
        rig.flow(&who, enable(true));
        rig.send(&who, 5, ToController::Wake);
        assert_eq!(rig.code(3, 5), ReplyCode::Ok);
        rig.held_until(&who, 3000, "준비", |rig| rig.arm.phase() == Phase::Ready);
        assert_eq!(rig.targets_deg(), HOME);
        assert!(
            rig.arm.view().reason.is_none(),
            "{:?}",
            rig.arm.view().reason
        );
    }

    /// 허용 신호가 0.2초 넘게 오지 않으면 뗀 것으로 보고 그 길 위에 선다 (끊김).
    #[test]
    fn a_lost_enable_signal_stops_the_path() {
        let mut rig = rig();
        let who = pendant();
        rig.flow(&who, enable(true));
        assert_eq!(
            rig.arm.control().map(|c| c.kind),
            Some(ClientKind::Pendant),
            "누르기 시작하면 조종권을 가져온다"
        );
        rig.send(&who, 1, ToController::Wake);
        assert_eq!(rig.code(3, 1), ReplyCode::Ok);
        rig.held_until(&who, 3000, "홈 자세로 움직인다", |rig| {
            rig.arm.view().motion == Motion::Moving
        });
        // 신호를 그친다 (뗌 없이): 0.2초 안에는 그대로 가고, 넘으면 선다
        rig.ticks(10);
        assert!(!rig.paused_by(PauseCause::SignalLost));
        rig.ticks(20);
        assert!(rig.paused_by(PauseCause::SignalLost), "{:?}", rig.events);
        assert_eq!(
            rig.arm.view().reason.map(|r| r.kind),
            Some(ReasonKind::EnableLost)
        );
    }

    /// 펜던트의 이동 줄도 허용을 놓으면 서고(멈춤), 허용을 누른 채 이어서를 보내야 간다.
    #[test]
    fn a_pendant_move_pauses_on_release_and_resumes_with_enable() {
        let mut rig = rig();
        let who = pendant();
        rig.flow(&who, enable(true));
        rig.send(&who, 1, ToController::Wake);
        assert_eq!(rig.code(3, 1), ReplyCode::Ok);
        rig.held_until(&who, 3000, "준비", |rig| rig.arm.phase() == Phase::Ready);
        let mut goal = HOME;
        goal[0] = 40.0;
        rig.flow(&who, enable(true));
        rig.send(&who, 2, move_to(Target::Joints { q_deg: goal }, Some(20.0)));
        rig.held_until(&who, 1000, "움직인다", |rig| {
            rig.arm.view().motion == Motion::Moving
        });
        assert_eq!(rig.code(3, 2), ReplyCode::Ok);
        rig.flow(&who, enable(false));
        rig.ticks(100);
        assert!(rig.paused_by(PauseCause::Released));
        assert_eq!(rig.arm.view().motion, Motion::Paused);
        let held = rig.targets_deg();
        rig.ticks(50);
        assert_eq!(rig.targets_deg(), held);
        assert!(held[0] > 0.0 && held[0] < 40.0, "{held:?}");

        rig.send(&who, 3, ToController::Resume);
        assert_eq!(
            rig.code(3, 3),
            ReplyCode::BadState,
            "허용 없이는 잇지 않는다"
        );
        rig.flow(&who, enable(true));
        rig.send(&who, 4, ToController::Resume);
        assert_eq!(rig.code(3, 4), ReplyCode::Ok);
        rig.held_until(&who, 3000, "끝", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 2))
        });
        assert!((rig.targets_deg()[0] - 40.0).abs() < 1e-6);
        assert!(rig.arm.view().reason.is_none());
    }

    /// 응용이 쥔 조종권도 허용을 누르면 가져온다: 응용의 움직임은 서고, 가져간 쪽이 까닭에 10초 남는다.
    #[test]
    fn pressing_enable_takes_control_from_an_app() {
        let mut rig = rig_with(fakes(&settings(), Some(11)), true);
        rig.wake(&app());
        let who = pendant();
        rig.flow(&who, enable(true));
        assert_eq!(rig.arm.control().map(|c| c.kind), Some(ClientKind::Pendant));
        let reason = rig.arm.view().reason.unwrap();
        assert_eq!(reason.kind, ReasonKind::ClientAction);
        assert!(reason.detail.contains("조종권을 가져갔다"));
        rig.held_until(&who, 1100, "10초 뒤 빠진다", |rig| {
            rig.arm.view().reason.is_none()
        });
    }

    /// 번호 없는 입력을 받지 않으면 거절 이벤트를 낸다. 50 ms마다 오는 같은 입력은 한 번만 알린다.
    #[test]
    fn refused_flow_inputs_raise_one_refusal() {
        let mut rig = rig();
        let who = pendant();
        let jog = ToController::Jog(Jog {
            kind: JogKind::Joint,
            frame: JogFrame::Base,
            axes: [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            speed: JogSpeed::Slow,
        });
        for _ in 0..10 {
            rig.flow(&who, jog.clone());
            rig.ticks(5);
        }
        let refused: Vec<&Event> = rig
            .events
            .iter()
            .filter(|e| matches!(e, Event::Refused { .. }))
            .collect();
        assert_eq!(refused.len(), 1, "{refused:?}");
        assert!(
            matches!(refused[0], Event::Refused { input, .. } if input == "조그"),
            "{refused:?}"
        );
        rig.flow(&app(), enable(true));
        assert!(rig.has(|e| matches!(e, Event::Refused { input, .. } if input == "허용")));
        assert!(
            rig.arm.control().is_none(),
            "응용의 허용은 조종권을 가져오지 않는다"
        );
    }

    /// 서보 하나를 쉬는 기준 위로 데운다.
    fn heat(rig: &mut Rig, id: u8) -> i32 {
        let hot = settings().run_loop.temperature_rest as i32 + 2;
        rig.fake(id).set(reg::PRESENT_TEMPERATURE, hot);
        hot
    }

    fn resting_and_moving(rig: &Rig) -> bool {
        rig.arm.phase() == Phase::Resting && rig.arm.view().motion == Motion::Moving
    }

    /// 과열 정지 뒤 펜던트가 쉬러 보내다 허용을 놓으면 길 위에 서고, 허용을 누른 채 이어서나 같은 명령을 보내면
    /// 뜨거운 채로도 이어 가 앉는다 (2026-12-04 검토: 전에는 "뜨거워 이어 가지 않는다"로 길 위에 남았다).
    #[test]
    fn a_rest_from_an_overheat_stop_continues_after_the_enable_was_released() {
        let mut rig = rig();
        let who = pendant();
        rig.flow(&who, enable(true));
        rig.send(&who, 2, ToController::Wake);
        assert_eq!(rig.code(3, 2), ReplyCode::Ok);
        rig.held_until(&who, 6000, "일어나기", |rig| {
            rig.arm.phase() == Phase::Ready
        });
        heat(&mut rig, 2);
        rig.until(300, "과열 정지", |rig| {
            rig.arm.safety() == Safety::Stopped
        });
        rig.flow(&who, enable(true));
        rig.send(&who, 4, ToController::Rest);
        rig.held_until(&who, 3000, "쉬러 가며 움직임", resting_and_moving);
        assert_eq!(rig.code(3, 4), ReplyCode::Ok);
        // 허용을 놓으면 길 위에 선다
        rig.flow(&who, enable(false));
        rig.until(300, "길 위에 섬", |rig| {
            rig.arm.view().motion == Motion::Paused
        });
        assert!(rig.paused_by(PauseCause::Released));
        // 허용 없이는 이어 가지 않고, 흐름은 기다리는 채로 남는다
        rig.send(&who, 5, ToController::Rest);
        assert_eq!(rig.code(3, 5), ReplyCode::BadState);
        rig.ticks(50);
        assert_eq!(rig.arm.view().motion, Motion::Paused);
        // 허용을 누른 채 이어서: 확인 전이고 뜨거운 채여도 간다
        rig.flow(&who, enable(true));
        rig.send(&who, 6, ToController::Resume);
        assert_eq!(rig.code(3, 6), ReplyCode::Ok);
        for k in 0..30 {
            if k % 5 == 0 {
                rig.flow(&who, enable(true));
            }
            rig.tick_with(None);
        }
        assert!(resting_and_moving(&rig));
        // 한 번 더 놓았다가, 이번에는 같은 명령(쉬러 가기)으로 이어 간다
        rig.flow(&who, enable(false));
        rig.until(300, "다시 길 위에 섬", |rig| {
            rig.arm.view().motion == Motion::Paused
        });
        rig.flow(&who, enable(true));
        rig.send(&who, 7, ToController::Rest);
        assert_eq!(rig.code(3, 7), ReplyCode::Ok);
        rig.held_until(&who, 6000, "앉기", |rig| rig.arm.phase() == Phase::Off);
        assert_eq!(rig.arm.safety(), Safety::Stopped, "확인은 꺼짐에서 한다");
        for id in [1, 2, 3, 4, 5, 6] {
            assert!(!rig.torque(id), "{id}");
        }
    }

    /// 보통 쉬러 가기가 가는 동안 뜨거워진 뒤 멈춤 명령을 받아도, 이어서로 마저 앉는다.
    #[test]
    fn a_rest_that_got_hot_on_the_way_resumes_after_a_pause() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 3, ToController::Rest);
        rig.until(3000, "쉬러 가며 움직임", resting_and_moving);
        rig.ticks(20);
        heat(&mut rig, 3);
        rig.ticks(150);
        assert_eq!(rig.arm.safety(), Safety::Normal);
        rig.send(&who, 4, ToController::Pause);
        assert_eq!(rig.code(1, 4), ReplyCode::Ok);
        rig.until(300, "멈춤", |rig| rig.arm.view().motion == Motion::Paused);
        rig.send(&who, 5, ToController::Resume);
        assert_eq!(rig.code(1, 5), ReplyCode::Ok);
        rig.until(6000, "앉기", |rig| rig.arm.phase() == Phase::Off);
        assert_eq!(rig.arm.safety(), Safety::Normal);
    }

    /// 다른 까닭(끊김)으로 선 뒤에 뜨거워진 팔도 사람 쪽이 확인 전에 쉬러 보낸다: 멈춘 까닭은 따지지 않는다
    /// (2026-12-04 검토: 전에는 확인은 "아직 뜨겁다", 쉬러 가기는 "확인한 뒤"로 둘 다 거절됐다). 꺼진 뒤의 상태도
    /// 판단 온도와 쉬기를 내고, 식으면 풀린다.
    #[test]
    fn an_arm_that_got_hot_after_another_stop_can_be_sent_to_rest() {
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 3, move_to(named("rest_above"), Some(20.0)));
        rig.ticks(50);
        rig.arm.disconnected(1);
        rig.until(300, "끊김 정지", |rig| {
            rig.arm.safety() == Safety::Stopped && rig.arm.still()
        });
        assert!(!rig.arm.hot_stop());
        let again = client(ClientKind::Tool, 5);
        rig.send(&again, 1, ToController::TakeControl);
        assert_eq!(rig.code(5, 1), ReplyCode::Ok);
        // 뜨겁지 않은 보호 정지는 확인이 먼저다
        rig.send(&again, 2, ToController::Rest);
        assert_eq!(rig.code(5, 2), ReplyCode::BadState);
        let hot = heat(&mut rig, 2);
        rig.until(300, "뜨거워짐", |rig| rig.arm.hot_stop());
        rig.ticks(2);
        let view = rig.arm.view();
        assert_eq!(
            view.reason.as_ref().map(|reason| reason.kind),
            Some(ReasonKind::Overheat),
            "까닭이 과열로 바뀐다"
        );
        assert_eq!(view.heat, Level::Rest);
        assert_eq!(view.hottest, Some(2));
        assert!(
            view.temperatures.contains(&(2, hot)),
            "{:?}",
            view.temperatures
        );
        rig.send(&again, 3, ToController::Recover);
        assert_eq!(
            rig.code(5, 3),
            ReplyCode::BadState,
            "식은 뒤에만 확인을 받는다"
        );
        // 응용은 보내지 못한다
        rig.send(&app(), 1, ToController::Rest);
        assert_eq!(rig.code(2, 1), ReplyCode::BadState);
        rig.send(&again, 4, ToController::Rest);
        rig.tick_with(None);
        assert_eq!(rig.code(5, 4), ReplyCode::Ok);
        rig.until(6000, "앉기", |rig| rig.arm.phase() == Phase::Off);
        // 꺼짐의 읽기가 판단 창과 쉬는 까닭을 이어받는다
        let view = rig.arm.view();
        assert_eq!(view.heat, Level::Rest);
        assert!(
            view.temperatures.contains(&(2, hot)),
            "{:?}",
            view.temperatures
        );
        // 식으면 풀린다 (꺼짐은 0.1초마다 읽어 가운데 값이 바뀌는 데 5초쯤 걸린다)
        rig.fake(2).set(reg::PRESENT_TEMPERATURE, 30);
        rig.until(1000, "식음", |rig| rig.arm.view().heat == Level::Normal);
        assert!(rig.arm.view().temperatures.contains(&(2, 30)));
    }

    /// 뜨겁고 보호 정지 중인 팔에서 사람 쪽은 그리퍼를 열 수 있다: 쥔 물건을 놓고 쉬러 보낸다. 닫기, 더 좁게 열기,
    /// 줄에 세우기, 응용의 명령은 받지 않는다 (2026-12-04: 전에는 쥔 채 서면 쉬러 가기도 열기도 확인도 거절됐다).
    #[test]
    fn a_hot_stopped_arm_opens_the_gripper_for_a_person_but_does_not_close() {
        let open = |width_mm: Option<f64>, queued: bool| {
            ToController::GripperOpen(GripperOpen { width_mm, queued })
        };
        let grasp = |width_mm: f64| {
            ToController::GripperGrasp(GripperGrasp {
                width_mm,
                outward: false,
                queued: false,
            })
        };
        let grip = |rig: &Rig| rig.arm.view().gripper.map(|gripper| gripper.grip);
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(&who, 3, open(Some(40.0), false));
        rig.ticks(400);
        rig.send(&who, 4, grasp(5.0));
        rig.ticks(60);
        rig.fake(11).held = true; // 손가락이 물건에 닿았다
        rig.until(600, "잡음", |rig| grip(rig) == Some(ApiGrip::Grasped));
        heat(&mut rig, 2);
        rig.until(300, "과열 정지", |rig| rig.arm.hot_stop());
        rig.send(&who, 5, ToController::TakeControl);
        assert_eq!(rig.code(1, 5), ReplyCode::Ok);
        // 쥔 채로는 쉬러 가지 않는다 (부딪힘 검사가 그 물건을 모른다)
        rig.send(&who, 6, ToController::Rest);
        assert_eq!(rig.code(1, 6), ReplyCode::BadState);
        // 닫기, 지금보다 좁게 열기, 줄에 세운 열기는 받지 않는다
        rig.send(&who, 7, grasp(5.0));
        assert_eq!(rig.code(1, 7), ReplyCode::BadState);
        rig.send(&who, 8, open(Some(10.0), false));
        assert_eq!(rig.code(1, 8), ReplyCode::BadState);
        rig.send(&who, 9, open(None, true));
        assert_eq!(rig.code(1, 9), ReplyCode::BadState);
        // 응용은 열지 못한다
        rig.send(&app(), 2, open(None, false));
        assert_eq!(rig.code(2, 2), ReplyCode::BadState);
        assert_eq!(grip(&rig), Some(ApiGrip::Grasped));
        // 사람 쪽이 연다: 뜨거운 채로 끝까지 열린다
        rig.fake(11).held = false;
        rig.send(&who, 10, open(None, false));
        assert_eq!(rig.code(1, 10), ReplyCode::Ok);
        rig.until(1000, "열림", |rig| grip(rig) == Some(ApiGrip::Reached));
        let width = rig.arm.view().gripper.unwrap().width;
        assert!(width > 39.0, "{width}");
        assert!(rig.arm.hot_stop());
        // 이제 쉬러 간다
        rig.send(&who, 11, ToController::Rest);
        rig.tick_with(None);
        assert_eq!(rig.code(1, 11), ReplyCode::Ok);
        rig.until(6000, "앉기", |rig| rig.arm.phase() == Phase::Off);
    }

    #[test]
    fn a_hot_stopped_arm_releases_what_it_holds_for_a_person() {
        let grip = |rig: &Rig| rig.arm.view().gripper.map(|gripper| gripper.grip);
        let mut rig = rig();
        let who = tool();
        rig.wake(&who);
        rig.send(
            &who,
            3,
            ToController::GripperOpen(GripperOpen {
                width_mm: Some(40.0),
                queued: false,
            }),
        );
        rig.ticks(400);
        rig.send(&who, 4, grasp(5.0, false));
        rig.ticks(60);
        rig.fake(11).held = true;
        rig.until(600, "잡음", |rig| grip(rig) == Some(ApiGrip::Grasped));
        heat(&mut rig, 2);
        rig.until(300, "과열 정지", |rig| rig.arm.hot_stop());
        rig.send(&who, 5, ToController::TakeControl);
        assert_eq!(rig.code(1, 5), ReplyCode::Ok);
        // 응용은 풀지 못한다
        rig.send(&app(), 2, release(None));
        assert_eq!(rig.code(2, 2), ReplyCode::BadState);
        // 사람 쪽은 쥔 것을 푼다: 닫아 잡았으니 잡은 폭에서 풀기 거리만큼 연다
        let held = rig.arm.view().gripper.unwrap().held.unwrap();
        assert!(!held.outward);
        rig.fake(11).held = false;
        rig.send(&who, 6, release(None));
        assert_eq!(rig.code(1, 6), ReplyCode::Ok);
        rig.until(600, "풀림", |rig| grip(rig) == Some(ApiGrip::Reached));
        let width = rig.arm.view().gripper.unwrap().width;
        assert!(
            (width - (held.width_mm + 6.0)).abs() < 1.0,
            "{width} {held:?}"
        );
        assert!(rig.arm.hot_stop());
    }

    /// 꺼짐에서 한 번 튀어 읽힌 온도로는 일어나기를 막지 않는다: 점검은 꺼짐에서 읽어 온 판단 값(가운데 값)을 본다.
    /// 판단 값이 알림 기준 이상이면 막는다.
    #[test]
    fn waking_judges_the_temperature_by_the_readings_while_off() {
        let mut rig = rig();
        let who = tool();
        rig.ticks(300);
        let warn = settings().run_loop.temperature_warn as i32;
        // 일어나기 점검이 읽는 바로 그때 한 번 튄다
        rig.send(&who, 1, ToController::TakeControl);
        rig.fake(4).set(reg::PRESENT_TEMPERATURE, 76);
        rig.send(&who, 2, ToController::Wake);
        rig.fake(4).set(reg::PRESENT_TEMPERATURE, 30);
        assert_eq!(rig.code(1, 2), ReplyCode::Ok, "{:?}", rig.events);
        rig.until(3000, "일어나기", |rig| rig.arm.phase() == Phase::Ready);
        rig.send(&who, 3, ToController::Rest);
        rig.until(6000, "앉기", |rig| rig.arm.phase() == Phase::Off);
        // 정말 뜨거우면(가운데 값이 알림 기준 이상) 일어나지 않는다
        rig.fake(4).set(reg::PRESENT_TEMPERATURE, warn + 1);
        rig.ticks(1000);
        rig.send(&who, 4, ToController::Wake);
        let answer = rig.reply(1, 4).unwrap();
        assert_eq!(answer.code, ReplyCode::BadState);
        assert!(
            answer
                .detail
                .as_deref()
                .is_some_and(|why| why.contains("식힌 뒤")),
            "{answer:?}"
        );
    }

    // ===== 사람 확인 잠금 (0050의 7) =====

    fn lock(reason: &str) -> ToController {
        ToController::Lock(Lock {
            reason: reason.to_owned(),
        })
    }

    fn relay(by: &str) -> ToController {
        ToController::RelayConfirm(Confirm { by: by.to_owned() })
    }

    fn detail_of(answer: Option<Reply>) -> (ReplyCode, String) {
        let answer = answer.expect("답이 없다");
        (answer.code, answer.detail.unwrap_or_default())
    }

    /// 응용이 잠금을 걸면 응용의 움직임이 서고 줄이 빈다. 걸린 동안 응용의 이동, 그리퍼, 쉬러 가기, 이어서는
    /// `locked`로 받지 않고(조종권은 그대로 쥔다), 사람 쪽은 그대로 움직인다. 푸는 것은 사람 쪽만이다.
    #[test]
    fn an_app_lock_holds_the_app_until_a_person_confirms() {
        let mut rig = rig_with(fakes(&settings(), Some(11)), true);
        let module = app();
        rig.wake(&module);
        rig.send(&module, 3, move_to(named("rest_above"), Some(20.0)));
        rig.send(&module, 4, move_to(named("home"), None));
        rig.ticks(20);
        assert_eq!(rig.code(2, 3), ReplyCode::Ok);
        assert_eq!(rig.arm.view().motion, Motion::Moving);
        rig.send(&module, 5, lock("사람 차례"));
        assert_eq!(rig.code(2, 5), ReplyCode::Ok);
        assert!(rig.has(|e| matches!(
            e,
            Event::Locked { reason, by } if reason == "사람 차례" && by == "RobotModule"
        )));
        assert!(
            rig.has(|e| matches!(e, Event::Failed { command, .. } if command.id == 3)),
            "도는 이동이 선다: {:?}",
            rig.events
        );
        rig.until(300, "선다", |rig| rig.arm.view().motion == Motion::Still);
        assert_eq!(rig.arm.view().queued, 0, "줄을 버린다");
        assert_eq!(
            rig.arm.control().map(|c| c.kind),
            Some(ClientKind::RobotModule),
            "조종권은 그대로"
        );
        for (id, command) in [
            (6, move_to(named("home"), None)),
            (
                7,
                ToController::GripperOpen(GripperOpen {
                    width_mm: Some(20.0),
                    queued: false,
                }),
            ),
            (8, ToController::Rest),
            (9, ToController::Resume),
        ] {
            rig.send(&module, id, command);
            assert_eq!(rig.code(2, id), ReplyCode::Locked, "명령 {id}");
        }
        // 다시 걸어도 처음 것 그대로다 (푸는 조건의 1초가 다시 시작하지 않는다)
        rig.send(&module, 10, lock("블록 채우기"));
        assert_eq!(rig.code(2, 10), ReplyCode::Ok);
        assert_eq!(rig.arm.view().lock.unwrap().reason, "사람 차례");
        // 응용은 잠금 풀기를 보내지 못한다
        rig.send(&module, 11, ToController::Unlock);
        assert_eq!(rig.code(2, 11), ReplyCode::BadState);
        // 사람 쪽은 그대로 움직인다
        let person = tool();
        rig.send(&person, 1, ToController::TakeControl);
        rig.send(&person, 2, move_to(named("rest_above"), None));
        rig.tick_with(None);
        assert_eq!(rig.code(1, 2), ReplyCode::Ok);
        rig.until(3000, "사람의 이동", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.session == 1 && command.id == 2))
        });
        rig.send(&person, 3, ToController::ReleaseControl);
        rig.send(&person, 4, ToController::Unlock);
        assert_eq!(rig.code(1, 4), ReplyCode::Ok);
        assert!(rig.arm.view().lock.is_none());
        assert!(rig.has(|e| matches!(
            e,
            Event::Unlocked { by, via: None } if by.kind == ClientKind::Tool
        )));
        // 풀리면 응용이 다시 조종권을 받아 움직인다
        rig.send(&module, 12, ToController::TakeControl);
        assert_eq!(rig.code(2, 12), ReplyCode::Ok);
        rig.send(&module, 13, move_to(named("home"), None));
        rig.tick_with(None);
        assert_eq!(rig.code(2, 13), ReplyCode::Ok);
    }

    /// 잠금은 누구나 조종권 없이 건다. 사람 확인 넘기기는 로봇 모듈만 하고 사람이 누른 곳이 이벤트에 남는다. 건 지
    /// 1초 안이나 팔이 움직이는 동안에는 풀리지 않는다.
    #[test]
    fn the_bus_confirm_comes_only_through_the_robot_module() {
        let mut rig = rig_with(fakes(&settings(), Some(11)), true);
        let (person, module) = (tool(), app());
        rig.send(&person, 1, lock("  "));
        assert_eq!(rig.code(1, 1), ReplyCode::BadValue, "까닭이 비었다");
        rig.send(&person, 2, lock("블록 채우기"));
        assert_eq!(rig.code(1, 2), ReplyCode::Ok, "조종권 없이 건다");
        rig.send(&module, 1, relay("젠가 화면"));
        let (code, why) = detail_of(rig.reply(2, 1));
        assert_eq!(code, ReplyCode::BadState);
        assert!(why.contains("1초"), "{why}");
        rig.ticks(110);
        rig.send(&person, 3, relay("젠가 화면"));
        assert_eq!(rig.code(1, 3), ReplyCode::BadState, "로봇 모듈만 넘긴다");
        rig.send(&module, 2, relay(" "));
        assert_eq!(rig.code(2, 2), ReplyCode::BadValue);
        rig.send(&module, 3, relay("젠가 화면"));
        assert_eq!(rig.code(2, 3), ReplyCode::Ok);
        assert!(rig.has(|e| matches!(
            e,
            Event::Unlocked { by, via: Some(via) }
                if by.kind == ClientKind::RobotModule && via == "젠가 화면"
        )));
        rig.send(&module, 4, relay("젠가 화면"));
        assert_eq!(rig.code(2, 4), ReplyCode::BadState, "풀 잠금이 없다");
        // 팔이 움직이는 동안은 풀지 않는다 (사람 쪽은 잠금이 걸려도 일어나고 움직인다)
        rig.send(&person, 4, lock("시험"));
        rig.wake(&person);
        rig.send(&person, 5, move_to(named("rest_above"), Some(20.0)));
        rig.ticks(10);
        assert_eq!(rig.arm.view().motion, Motion::Moving);
        rig.send(&person, 6, ToController::Unlock);
        let (code, why) = detail_of(rig.reply(1, 6));
        assert_eq!(code, ReplyCode::BadState);
        assert!(why.contains("서 있을 때"), "{why}");
    }

    /// 사람 쪽이 응용을 끊으면 잠금이 저절로 걸린다: 조종권을 가져갈 때, 응용이 쥔 동안 정지할 때, 수동 모드로 바꿀
    /// 때 (끼어들기, 0050의 7). 응용이 스스로 서거나 놓을 때, 빈 조종권을 사람이 받을 때, 사람끼리는 걸리지 않는다.
    #[test]
    fn people_cutting_in_on_an_app_lock_the_arm() {
        let (person, module) = (tool(), app());
        let auto = || rig_with(fakes(&settings(), Some(11)), true);
        let mut rig = auto();
        rig.send(&module, 1, ToController::TakeControl);
        rig.send(&person, 1, ToController::TakeControl);
        let lock = rig.arm.view().lock.expect("조종권을 가져가면 건다");
        assert!(lock.reason.contains("조종권"), "{lock:?}");
        assert_eq!(lock.by, "Tool");
        let mut rig = auto();
        rig.send(&module, 1, ToController::TakeControl);
        rig.send(&pendant(), 1, ToController::Stop);
        let lock = rig.arm.view().lock.expect("사람 쪽의 정지면 건다");
        assert!(lock.reason.contains("세웠다"), "{lock:?}");
        let mut rig = auto();
        rig.send(&module, 1, ToController::TakeControl);
        rig.send(
            &person,
            1,
            ToController::SetMode(SetMode {
                mode: ControlMode::Manual,
            }),
        );
        let lock = rig.arm.view().lock.expect("수동 모드로 바꾸면 건다");
        assert!(lock.reason.contains("수동 모드"), "{lock:?}");
        // 걸리지 않는 것
        let mut rig = auto();
        rig.send(&module, 1, ToController::TakeControl);
        rig.send(&module, 2, ToController::Stop);
        rig.send(&module, 3, ToController::TakeControl);
        rig.send(&module, 4, ToController::ReleaseControl);
        rig.send(&person, 1, ToController::TakeControl);
        rig.send(&pendant(), 1, ToController::TakeControl);
        rig.send(&pendant(), 2, ToController::Stop);
        assert!(rig.arm.view().lock.is_none());
        assert!(
            !rig.has(|e| matches!(e, Event::Locked { .. })),
            "{:?}",
            rig.events
        );
    }

    /// 게임패드 A를 1초 쥐면 잠금이 풀린다 (0050의 7). 조종권은 따지지 않고(응용이 쥔 채 사람 차례를 기다린다),
    /// 0.5초로는 아직이다. 건 지 1초 안에 1초가 찬 누름은 받지 않는다 (거절 이벤트): 놓았다 다시 쥔다.
    #[test]
    fn holding_a_on_the_gamepad_for_a_second_unlocks() {
        let mut rig = rig_with(fakes(&settings(), Some(11)), true);
        let pad = |buttons: u32| PadState {
            buttons,
            ..PadState::default()
        };
        rig.tick_with(Some(&pad(0)));
        let module = app();
        rig.wake(&module);
        for _ in 0..50 {
            rig.tick_with(Some(&pad(button::A)));
        }
        rig.send(&module, 3, lock("사람 차례"));
        for _ in 0..60 {
            rig.tick_with(Some(&pad(button::A)));
        }
        assert!(rig.arm.view().lock.is_some(), "건 지 0.5초");
        assert!(rig.has(|e| matches!(e, Event::Refused { input, .. } if input == "잠금 풀기")));
        rig.tick_with(Some(&pad(0)));
        for _ in 0..50 {
            rig.tick_with(Some(&pad(button::A)));
        }
        assert!(rig.arm.view().lock.is_some(), "0.5초로는 아직");
        for _ in 0..60 {
            rig.tick_with(Some(&pad(button::A)));
        }
        assert!(rig.arm.view().lock.is_none());
        assert!(rig.has(|e| matches!(
            e,
            Event::Unlocked { by, via: None } if by.kind == ClientKind::Gamepad
        )));
        assert_eq!(
            rig.arm.control().map(|c| c.kind),
            Some(ClientKind::RobotModule),
            "조종권은 그대로"
        );
    }

    // ===== 든 짐 (0050의 8) =====

    fn payload(mass_g: f64, center_mm: [f64; 3]) -> ToController {
        ToController::SetPayload(SetPayload {
            payload: Some(ApiPayload { mass_g, center_mm }),
        })
    }

    /// 든 짐은 조종권을 쥔 손님만, 값의 범위(설계 가반하중, 링크 6에서 500 mm)를 보고, 팔이 서 있을 때 받는다.
    /// 꺼짐에서 알린 것은 일어날 때 넣고, 상태에 보인다.
    #[test]
    fn the_payload_is_told_by_the_owner_while_the_arm_stands() {
        let mut rig = rig();
        let who = tool();
        rig.send(&who, 1, payload(11.93, [0.0, 0.0, 120.0]));
        assert_eq!(rig.code(1, 1), ReplyCode::NoControl);
        rig.send(&who, 2, ToController::TakeControl);
        for (id, mass, center) in [
            (3, 0.0, [0.0; 3]),
            (4, 150.0, [0.0; 3]),
            (5, 10.0, [0.0, 0.0, 600.0]),
            (6, f64::NAN, [0.0; 3]),
        ] {
            rig.send(&who, id, payload(mass, center));
            assert_eq!(rig.code(1, id), ReplyCode::BadValue, "{mass} g {center:?}");
        }
        rig.send(&who, 7, payload(11.93, [0.0, 0.0, 120.0]));
        assert_eq!(rig.code(1, 7), ReplyCode::Ok);
        assert_eq!(rig.arm.view().payload.map(|p| p.mass_g), Some(11.93));
        rig.send(&who, 8, ToController::Wake);
        assert_eq!(rig.code(1, 8), ReplyCode::Ok);
        rig.until(3000, "일어나기", |rig| rig.arm.phase() == Phase::Ready);
        assert!(
            !rig.notes.iter().any(|n| n.contains("든 짐을 넣지 못했다")),
            "{:?}",
            rig.notes
        );
        rig.send(&who, 9, move_to(named("rest_above"), Some(20.0)));
        rig.ticks(20);
        rig.send(
            &who,
            10,
            ToController::SetPayload(SetPayload { payload: None }),
        );
        assert_eq!(rig.code(1, 10), ReplyCode::BadState, "움직이는 동안");
        rig.until(3000, "이동", |rig| {
            rig.has(|e| matches!(e, Event::Done { command, .. } if command.id == 9))
        });
        rig.send(
            &who,
            11,
            ToController::SetPayload(SetPayload { payload: None }),
        );
        assert_eq!(rig.code(1, 11), ReplyCode::Ok);
        assert!(rig.arm.view().payload.is_none());
    }

    /// 레포의 관절 각 보정 값과 무게 모형을 단 시험 설정.
    fn corrected_settings() -> Settings {
        let repo = |path: &str| {
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../..")
                .join(path)
        };
        let correction = crate::correction::Correction::load(
            &repo("data/calibration.toml"),
            &repo("data/masses.json"),
        )
        .unwrap();
        settings().calibrate(correction).unwrap()
    }

    /// 든 짐을 알리면 실제 관절 각의 목표는 그대로 두고, 짐에 처지는 몫만큼 서보 목표가 바뀐다 (관절 각 보정의
    /// 버팀 토크에 짐이 든다, 0049의 5). 바뀐 서보 목표는 보정 셈과 같다.
    #[test]
    fn a_payload_moves_the_servo_goals_but_not_the_joint_targets() {
        let settings = corrected_settings();
        let mut rig = rig_built(
            settings.clone(),
            fakes(&settings, Some(11)),
            false,
            TEST_INSTALLATION,
        );
        let who = tool();
        rig.wake(&who);
        rig.ticks(50);
        let goals = |rig: &mut Rig| -> Vec<i32> {
            (1..=6)
                .map(|id| rig.fake(id).get(reg::GOAL_POSITION))
                .collect()
        };
        let joint_before = rig.targets_deg();
        let still = goals(&mut rig);
        rig.ticks(5);
        assert_eq!(
            goals(&mut rig),
            still,
            "짐 없이 버티는 동안 서보 목표가 그대로다"
        );
        let held = ApiPayload {
            mass_g: 100.0,
            center_mm: [0.0, 0.0, 150.0],
        };
        rig.send(
            &who,
            3,
            ToController::SetPayload(SetPayload {
                payload: Some(held.clone()),
            }),
        );
        assert_eq!(rig.code(1, 3), ReplyCode::Ok);
        rig.ticks(5);
        assert_eq!(
            rig.targets_deg(),
            joint_before,
            "실제 관절 각의 목표는 그대로"
        );
        let after = goals(&mut rig);
        let joint = rig.arm.view().targets;
        let servo = settings
            .correction
            .servo_for(&settings.design(), &joint, Some(si_payload(&held)), None)
            .unwrap();
        let expected: Vec<i32> = servo.iter().map(|q| raw(q.to_degrees())).collect();
        for k in 0..6 {
            assert!(
                (after[k] - expected[k]).abs() <= 1,
                "J{}: {} (셈 {expected:?}, 짐 없이 {still:?})",
                k + 1,
                after[k]
            );
        }
        assert_ne!(after, still, "짐에 처지는 몫을 서보 목표가 메운다");
    }

    // ===== 쉬는 자세 위로 일어나기 (0050의 10) =====

    /// 쉬는 자세에 앉아 있을 때만 받고, 일어나 쉬는 자세 위에서 선다. 꺼진 동안 손목을 손으로 돌려 두었으면 받지
    /// 않는다 (곧은 길이 손목을 휘둘러 컨트롤러가 모르는 물체에 닿을 수 있다). 잠금이 걸린 동안 응용은 일어나지
    /// 못한다.
    #[test]
    fn waking_above_stands_over_the_rest_only_from_the_seat() {
        let mut rig = rig_with(fakes(&settings(), Some(11)), true);
        let module = app();
        rig.send(&module, 1, ToController::TakeControl);
        rig.send(&module, 2, ToController::WakeAbove);
        assert_eq!(rig.code(2, 2), ReplyCode::Ok);
        rig.until(3000, "일어나기", |rig| rig.arm.phase() == Phase::Ready);
        assert_eq!(rig.targets_deg(), ABOVE);
        assert!(
            rig.notes.iter().any(|n| n.contains("쉬는 자세 위로 간다")),
            "{:?}",
            rig.notes
        );
        rig.send(&module, 3, ToController::Rest);
        rig.until(6000, "쉬러 가기", |rig| rig.arm.phase() == Phase::Off);
        rig.fake(5).set(reg::PRESENT_POSITION, raw(REST[4] + 10.0));
        rig.ticks(20);
        rig.send(&module, 4, ToController::WakeAbove);
        let (code, why) = detail_of(rig.reply(2, 4));
        assert_eq!(code, ReplyCode::BadState);
        assert!(
            why.contains("J5") && why.contains("앉아 있지 않다"),
            "{why}"
        );
        assert_eq!(rig.arm.phase(), Phase::Off);
        rig.fake(5).set(reg::PRESENT_POSITION, raw(REST[4]));
        rig.ticks(20);
        rig.send(&module, 5, lock("사람 차례"));
        rig.send(&module, 6, ToController::WakeAbove);
        assert_eq!(rig.code(2, 6), ReplyCode::Locked);
    }
}
