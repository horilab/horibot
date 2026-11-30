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
//! - 게임패드는 컨트롤러 안의 손님이다: LT를 쥐는 순간 조종권을 가져가고, 준비에서는 조그 단계([`JogSession`])가
//!   돈다. 켜고 끄는 키는 0047의 5다.

use std::collections::{BTreeSet, VecDeque};

use horibot_api::{
    Client, ClientKind, CommandRef, Event, FaultCause, Frame, Grip as ApiGrip, GripperGrasp,
    GripperOpen, Mode as ControlMode, Motion, MoveJoint, MoveLine, Phase, Reply, ReplyCode, Safety,
    SetMode, SetSpeed, StopCause, Target, ToController, WarningCause,
};
use horibot_servo::feetech::ServoBus;

use crate::check::Console;
use crate::gamepad::{Buzz, PadState, button};
use crate::installation::Installation;
use crate::jog::{DEADMAN, JogKit, JogOutcome, JogSession, JogStatus, PadJog};
use crate::joints::{Caps, Joints, Servo, Snapshot};
use crate::kinematics::{Pose, rotation};
use crate::motion::{Goal, Job, Leg, Outcome, Refused, Worker};
use crate::plan::Planner;
use crate::record::{self, SERVO_FIELDS};
use crate::runloop::{FaultKind, Grip, Mode as LoopMode, RunLoop, Trajectory};
use crate::settings::{GRIPPER_IDS, JOINT_NAMES, Settings};

/// 꺼짐에서 서보를 읽는 간격 [s] (상태 화면에 자세와 온도를 보인다)
pub const OFF_READ_PERIOD: f64 = 0.1;
/// 서보가 답하지 않을 때 다시 열어 보는 간격 [s]
pub const OFF_RETRY: f64 = 1.0;
/// 일어나기와 쉬러 가기의 빠르기 (실행 루프의 한계에 곱한다. 쉬는 자세로 가는 순서 파일과 같다)
const WAKE_SPEED: f64 = 0.5;
/// 줄에 세우는 명령의 상한 (계획을 기다리는 것과 도는 것을 넣는다)
pub const QUEUE_LIMIT: usize = 32;
/// 그리퍼가 목표 폭에 닿거나 막히기를 기다리는 시간 [s]
const GRIP_TIMEOUT: f64 = 10.0;
/// 쉬는 자세에 닿은 뒤 앉았는지 보기 전에 기다리는 시간 [s] (처짐 보정과 서보가 자리를 잡는다)
const SEAT_SETTLE: f64 = 0.5;
/// 앉았다고 보는 폭 [°]: 로봇 설정의 앉는 닿음(`rest_contact.within_deg`)이 없을 때
const DEFAULT_SEAT_DEG: f64 = 2.0;
/// 게임패드 A를 이만큼 [s] 쥐면 확인이다 (멈춤 뒤)
const RECOVER_HOLD: f64 = 1.0;
/// 게임패드 +를 이만큼 [s] 쥐면 파이를 끈다 (꺼짐에서)
const SHUTDOWN_HOLD: f64 = 3.0;
/// 서보가 답하지 않을 때의 상태 글 (서보 전원의 + 플러그를 뺀 때, 0026의 7)
const NO_ANSWER: &str = "서보가 답하지 않는다 (서보 전원?)";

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
    pub gripper: Option<GripperView>,
    pub jog: JogStatus,
    /// 달린 도구의 이름 (설치 설정)
    pub tool: String,
    /// 흐름이나 안전 상태의 까닭 (일어나지 못한 까닭, 멈춘 까닭)
    pub note: Option<String>,
}

/// 이동의 빠르기 (기록의 구간에 남긴다).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MoveSpeed {
    /// 관절 이동: 실행 루프의 한계에 곱하는 몫 (0보다 크고 1 이하)
    Joint(f64),
    /// 직선 이동: 손끝 빠르기 [m/s]. 없으면 손끝 한계다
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

/// 계획을 기다리는 명령.
struct Pending {
    cmd: Option<CommandRef>,
    item: PendingItem,
}

enum PendingItem {
    Move(Leg),
    Grip { width: f64, grasp: bool },
}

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
    },
    Grip {
        width: f64,
        grasp: bool,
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
        /// 게임패드로 일어난다: LT를 쥔 동안만 간다
        hold: bool,
    },
    Rest {
        by: Client,
        cmd: Option<CommandRef>,
        step: RestStep,
        /// 앉은 뒤 파이를 끈다
        shutdown: bool,
    },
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
        legs: VecDeque<Trajectory>,
        since: f64,
    },
    Moving(VecDeque<Trajectory>),
    /// 쉬는 자세에 닿았다: 자리를 잡기를 기다려 앉았는지 본다
    Seating(f64),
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

/// 일어나서 홈 자세로 가는 길 후보 (차례대로 본다): 곧게, 쉬는 자세 위를 거쳐, J2만 세워 선반에서 뜬 뒤.
pub fn wake_routes(q: &[f64; 6], above: &[f64; 6], home: &[f64; 6]) -> Vec<Vec<Leg>> {
    let leg = |goal: [f64; 6]| Leg::Joint {
        goal: Goal::Joints(goal),
        speed: WAKE_SPEED,
    };
    let mut lift = *q;
    lift[1] = above[1];
    vec![
        vec![leg(*home)],
        vec![leg(*above), leg(*home)],
        vec![leg(lift), leg(*home)],
    ]
}

/// 쉬는 자세로 가는 길 후보 (차례대로 본다, 지금 순서 파일 셋의 길): 쉬는 자세 위로 곧게, 홈 자세를 거쳐, J2만
/// 세워 선반에서 뜬 뒤 홈 자세를 거쳐.
pub fn rest_routes(
    q: &[f64; 6],
    rest: &[f64; 6],
    above: &[f64; 6],
    home: &[f64; 6],
) -> Vec<Vec<Leg>> {
    let leg = |goal: [f64; 6]| Leg::Joint {
        goal: Goal::Joints(goal),
        speed: WAKE_SPEED,
    };
    let mut lift = *q;
    lift[1] = above[1];
    vec![
        vec![leg(*above), leg(*rest)],
        vec![leg(*home), leg(*above), leg(*rest)],
        vec![leg(lift), leg(*home), leg(*above), leg(*rest)],
    ]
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
fn joint_number(id: u8) -> Option<u8> {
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
    home: [f64; 6],
    phase: Phase,
    safety: Safety,
    stop_cause: Option<StopCause>,
    note: Option<String>,
    mode: ControlMode,
    control: Option<Client>,
    speed: f64,
    paused: bool,
    waiting: VecDeque<Pending>,
    planning: Option<(u64, Pending)>,
    queue: VecDeque<Queued>,
    running: Option<Running>,
    /// 줄의 마지막 이동이 끝나는 자세 (다음 이동을 여기서 계획한다)
    plan_end: Option<[f64; 6]>,
    /// 마지막으로 시킨 그리퍼 폭 [mm]
    grip_target: f64,
    procedure: Option<Procedure>,
    pad: PadKeys,
    next_job: u64,
    outputs: Outputs,
    now: f64,
    next_read: f64,
    states: Vec<(u8, Snapshot)>,
    warned: BTreeSet<String>,
}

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
        for name in JOINT_NAMES {
            let joint = parts
                .settings
                .joint(name)
                .ok_or_else(|| format!("로봇 설정에 {name}이 없다"))?;
            Servo::from_joint(joint)?;
        }
        let (jog_kit, planner) = match parts.jog {
            Some((kit, planner)) => (Some(kit), Some(planner)),
            None => (None, None),
        };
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
            note: None,
            mode: if parts.auto {
                ControlMode::Auto
            } else {
                ControlMode::Manual
            },
            control: None,
            speed: 1.0,
            paused: false,
            waiting: VecDeque::new(),
            planning: None,
            queue: VecDeque::new(),
            running: None,
            plan_end: None,
            grip_target: 0.0,
            procedure: None,
            pad: PadKeys::default(),
            next_job: 0,
            outputs: Outputs::default(),
            now,
            next_read: now,
            states: Vec::new(),
            warned: BTreeSet::new(),
        };
        arm.power = arm.reopen(bus);
        arm.read_off();
        let torque_on = arm.states.iter().any(|(_, state)| state.torque_on());
        if torque_on {
            arm.take_over();
        }
        Ok(arm)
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
            ToController::Hello(_) | ToController::Subscribe(_) => Some(reply(
                ReplyCode::BadState,
                "인사와 받을 상태는 API 서버가 받는다",
            )),
            ToController::TakeControl => Some(self.take_control(&client)),
            ToController::ReleaseControl => Some(self.release_control_by(&client)),
            ToController::SetMode(SetMode { mode }) => Some(self.set_mode_by(&client, mode)),
            ToController::Wake => Some(self.wake_by(&client)),
            ToController::Rest => self.rest_by(&client, cmd, false),
            ToController::Shutdown => self.shutdown_by(&client, cmd),
            ToController::Recover => Some(self.recover_by(&client)),
            ToController::MoveJoint(MoveJoint { to, speed_percent }) => {
                self.move_by(&client, cmd, to, speed_percent, false)
            }
            ToController::MoveLine(MoveLine { to, speed_mm_s }) => {
                self.move_by(&client, cmd, to, speed_mm_s, true)
            }
            ToController::GripperOpen(GripperOpen { width_mm, queued }) => {
                let width = width_mm.unwrap_or_else(|| self.max_width());
                self.grip_by(&client, cmd, width, false, queued)
            }
            ToController::GripperGrasp(GripperGrasp { width_mm, queued }) => {
                self.grip_by(&client, cmd, width_mm, true, queued)
            }
            ToController::Pause => Some(self.pause_by(&client)),
            ToController::Resume => Some(self.resume_by(&client)),
            ToController::Stop => {
                self.stop(&client, "정지했다");
                Some(ok())
            }
            ToController::ClearQueue => Some(self.clear_by(&client)),
            ToController::SetSpeed(SetSpeed { percent }) => Some(self.speed_by(&client, percent)),
            ToController::Jog(_) | ToController::JogStep(_) => Some(reply(
                ReplyCode::BadState,
                "API의 조그는 펜던트와 같이 만든다 (지금은 게임패드로 조그한다)",
            )),
        };
        if let (Some(answer), Some(cmd)) = (answer, cmd) {
            self.answer(cmd, answer);
        }
    }

    /// 연결이 끊겼다 (API 서버가 알린다): 그 손님이 조종권을 쥐었으면 서고 놓는다. 움직이던 중이면 보호 정지(끊김)로
    /// 둔다 (0047의 3).
    pub fn disconnected(&mut self, session: u64) {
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
        match &mut self.power {
            Power::On(run) => {
                run.tick(dt);
            }
            Power::Off(_) | Power::Bus(_) => self.watch_off(),
            Power::Taken => {}
        }
        self.watch_safety();
        self.handle_pad(pad);
        self.collect_plans();
        self.advance_procedure();
        self.advance_queue();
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
        match &self.power {
            Power::On(run) => run.joints().bus().sim_time(),
            Power::Off(joints) => joints.bus().sim_time(),
            Power::Bus(bus) => bus.sim_time(),
            Power::Taken => None,
        }
    }

    /// 서비스를 멈춘다 (SIGTERM, Ctrl+C): 하던 움직임을 감속해 세우고, 줄과 흐름을 버리고, 조종권을 푼다. 토크는 켠
    /// 채 둔다: 다시 뜬 서비스가 이어받는다 (0047의 2).
    pub fn stop_for_exit(&mut self) {
        self.halt("서비스를 멈춘다");
        self.set_control(None);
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
                item: Item::Grip { width, grasp },
                ..
            }) => Activity::Grip {
                cmd: *cmd,
                width: *width,
                grasp: *grasp,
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
        View {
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
            jog: self.jog.as_ref().map_or_else(
                || PadJog::new(self.settings.jog).status(),
                JogSession::status,
            ),
            tool: self.installation.tool.clone(),
            note: self.note.clone(),
        }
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
        }
        if !self
            .control
            .as_ref()
            .is_some_and(|owner| owner.kind == ClientKind::Gamepad)
        {
            self.end_jog();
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

    /// 조종권을 받는다: 비었으면 누구나, 쥔 쪽이 있으면 사람 쪽만 가져간다 (하던 움직임은 서고 줄은 비운다).
    fn take_control(&mut self, client: &Client) -> Reply {
        if self.holds_control(client) {
            return ok();
        }
        if let Some(owner) = &self.control {
            if !human_side(client.kind) {
                return reply(
                    ReplyCode::NoControl,
                    format!("{}가 조종권을 쥐고 있다", owner.name),
                );
            }
            self.halt("조종권을 사람 쪽이 가져갔다");
        }
        self.set_control(Some(client.clone()));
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
        if mode == ControlMode::Manual
            && self
                .control
                .as_ref()
                .is_some_and(|owner| !human_side(owner.kind))
        {
            // 응용의 움직임은 자동 모드에서만 받는다: 쥔 응용을 세우고 조종권을 푼다
            self.halt("수동 모드로 바꿨다");
            self.set_control(None);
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

    fn wake_by(&mut self, client: &Client) -> Reply {
        if let Err((code, why)) = self.check_lifecycle(client) {
            return reply(code, why);
        }
        if self.phase != Phase::Off {
            return reply(ReplyCode::BadState, "꺼짐이 아니다");
        }
        match self.wake(false) {
            Ok(()) => ok(),
            Err(why) => reply(ReplyCode::BadState, why),
        }
    }

    /// 켜고 끄는 명령의 공통 조건: 정상이고, 하는 흐름이 없고, 조종권을 쥐었고, 응용이면 자동 모드다.
    fn check_lifecycle(&self, client: &Client) -> Result<(), Refusal> {
        if self.safety != Safety::Normal {
            return Err((
                ReplyCode::BadState,
                format!(
                    "{}: 사람이 확인한 뒤에 받는다",
                    self.note.as_deref().unwrap_or("멈춤이나 고장")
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
        Ok(())
    }

    fn rest_by(
        &mut self,
        client: &Client,
        cmd: Option<CommandRef>,
        shutdown: bool,
    ) -> Option<Reply> {
        if let Err((code, why)) = self.check_lifecycle(client) {
            return Some(reply(code, why));
        }
        if self.phase != Phase::Ready {
            return Some(reply(ReplyCode::BadState, "준비가 아니다"));
        }
        match self.start_rest(client.clone(), cmd, shutdown) {
            Ok(()) => None, // 길을 고른 뒤에 답한다
            Err(why) => Some(reply(ReplyCode::BadState, why)),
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
                if !self.holds_control(client) {
                    if self.control.is_some() {
                        self.halt("파이를 끄려고 조종권을 가져갔다");
                    }
                    self.set_control(Some(client.clone()));
                }
                match self.start_rest(client.clone(), cmd, true) {
                    Ok(()) => None,
                    Err(why) => Some(reply(ReplyCode::BadState, why)),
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
        speed: Option<f64>,
        line: bool,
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
        let leg = if line {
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
        } else {
            let percent = speed.unwrap_or(100.0);
            if !(percent.is_finite() && percent > 0.0 && percent <= 100.0) {
                return Some(reply(
                    ReplyCode::BadValue,
                    format!("관절 이동의 빠르기는 0보다 크고 100 이하 [%]다: {percent}"),
                ));
            }
            Leg::Joint {
                goal,
                speed: percent / 100.0,
            }
        };
        self.waiting.push_back(Pending {
            cmd,
            item: PendingItem::Move(leg),
        });
        self.pump_planning();
        None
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
                .map(|q| Goal::Joints(*q))
                .ok_or_else(|| {
                    let names: Vec<&str> = self.settings.poses.keys().map(String::as_str).collect();
                    format!(
                        "모르는 자세 이름이다: {name} (있는 것: {})",
                        names.join(", ")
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
        width: f64,
        grasp: bool,
        queued: bool,
    ) -> Option<Reply> {
        if let Err((code, why)) = self.accept_motion(client) {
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
        if !(width.is_finite() && (0.0..=max).contains(&width)) {
            return Some(reply(
                ReplyCode::BadValue,
                format!("그리퍼 폭은 0 ~ {max} mm다: {width}"),
            ));
        }
        if queued {
            if self.in_line() >= QUEUE_LIMIT {
                return Some(reply(
                    ReplyCode::BadState,
                    format!("줄이 찼다 ({QUEUE_LIMIT}개)"),
                ));
            }
            self.waiting.push_back(Pending {
                cmd,
                item: PendingItem::Grip { width, grasp },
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
        let Power::On(run) = &mut self.power else {
            return Some(reply(ReplyCode::BadState, "토크가 꺼져 있다"));
        };
        if let Err(why) = run.grip(width) {
            return Some(reply(ReplyCode::Failed, why));
        }
        self.grip_target = width;
        if self.running.is_none() {
            self.running = Some(Running {
                cmd,
                item: Item::Grip { width, grasp },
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
        if self.safety != Safety::Normal {
            return reply(
                ReplyCode::BadState,
                "멈춤이나 고장: 사람이 확인한 뒤에 받는다",
            );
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
        ok()
    }

    fn clear_by(&mut self, client: &Client) -> Reply {
        if !self.holds_control(client) {
            return reply(ReplyCode::NoControl, "조종권이 없다");
        }
        self.drop_line("줄을 비웠다");
        ok()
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
                PendingItem::Grip { width, grasp } => {
                    if let Some(cmd) = pending.cmd {
                        self.answer(cmd, ok());
                    }
                    self.queue.push_back(Queued {
                        cmd: pending.cmd,
                        item: Item::Grip { width, grasp },
                    });
                }
                PendingItem::Move(leg) => {
                    let start = self.plan_end.unwrap_or_else(|| self.current_target());
                    self.next_job += 1;
                    let id = self.next_job;
                    let job = Job {
                        id,
                        start,
                        routes: vec![vec![leg.clone()]],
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
                            item: PendingItem::Move(leg),
                        },
                    ));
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
        let speed = match &pending.item {
            PendingItem::Move(Leg::Line { speed, .. }) => MoveSpeed::Line(*speed),
            PendingItem::Move(Leg::Joint { speed, .. }) => MoveSpeed::Joint(*speed),
            // 그리퍼 명령은 계획하지 않는다 (pump_planning)
            PendingItem::Grip { .. } => MoveSpeed::Joint(1.0),
        };
        match outcome {
            Ok(planned) => {
                if let Some(cmd) = pending.cmd {
                    self.answer(cmd, reply(ReplyCode::Ok, planned.nearest.clone()));
                }
                self.plan_end = Some(planned.end);
                self.queue.push_back(Queued {
                    cmd: pending.cmd,
                    item: Item::Move {
                        legs: planned.legs.into(),
                        end: planned.end,
                        speed,
                    },
                });
            }
            Err(refused) => {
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
        if let Some(running) = &mut self.running {
            let cmd = running.cmd;
            match &mut running.item {
                Item::Move { legs, .. } => {
                    if run.mode() == &LoopMode::Holding {
                        result = match legs.pop_front() {
                            Some(next) => run.submit(next).err().map(Err),
                            None => Some(Ok(cmd.map(|command| Event::Done { command }))),
                        };
                    }
                }
                Item::Grip { grasp, .. } => {
                    let done = |grasped: bool, width_mm: f64| {
                        Ok(cmd.map(|command| Event::GripperDone {
                            command,
                            grasped,
                            width_mm,
                        }))
                    };
                    result = match run.gripper().map(|(_, grip)| grip) {
                        None => Some(Err("그리퍼가 없다".to_owned())),
                        Some(Grip::Reached(width)) if *grasp => Some(Err(format!(
                            "못 잡았다: 막힌 것 없이 {width:.1} mm까지 닫혔다"
                        ))),
                        Some(Grip::Reached(width)) => Some(done(false, width)),
                        Some(Grip::Grasped(width)) if *grasp => Some(done(true, width)),
                        Some(Grip::Grasped(width)) => {
                            Some(Err(format!("여는 길이 막혀 {width:.1} mm에서 섰다")))
                        }
                        _ if self.now - running.since > GRIP_TIMEOUT => {
                            Some(Err(format!("그리퍼가 {GRIP_TIMEOUT} s 안에 서지 않았다")))
                        }
                        _ => None,
                    };
                }
            }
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
            } => {
                let Some(first) = legs.pop_front() else {
                    if let Some(cmd) = next.cmd {
                        self.event(Event::Done { command: cmd });
                    }
                    return;
                };
                match run.submit(first) {
                    Ok(()) => {
                        self.running = Some(Running {
                            cmd: next.cmd,
                            item: Item::Move { legs, end, speed },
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
            Item::Grip { width, grasp } => match run.grip(width) {
                Ok(()) => {
                    self.grip_target = width;
                    self.running = Some(Running {
                        cmd: next.cmd,
                        item: Item::Grip { width, grasp },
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
            },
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

    /// 정지: 누구나 보낸다. 하던 움직임을 세우고 줄을 버리고 조종권을 푼다 (0047의 3).
    fn stop(&mut self, by: &Client, why: &str) {
        let _ = by;
        self.halt(why);
        self.set_control(None);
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
            } else if let Some(reason) = hot {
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
        self.note = Some(why);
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
        self.note = None;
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
                    self.states = states;
                    // 서보가 다시 답한다 (일어나지 못한 까닭 같은 다른 글은 다음 일어나기까지 둔다)
                    if self
                        .note
                        .as_deref()
                        .is_some_and(|note| note.starts_with(NO_ANSWER))
                    {
                        self.note = None;
                    }
                }
                Err(why) => {
                    self.states.clear();
                    if self.safety == Safety::Normal {
                        self.note = Some(format!("{NO_ANSWER}: {why}"));
                    }
                }
            },
            Power::Bus(_) => {
                self.states.clear();
                if self.safety == Safety::Normal && self.note.is_none() {
                    self.note = Some(NO_ANSWER.to_owned());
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
                if self
                    .note
                    .as_deref()
                    .is_some_and(|note| note.starts_with(NO_ANSWER))
                {
                    self.note = None;
                }
                Power::Off(joints)
            }
            Err((bus, why)) => {
                if self.safety == Safety::Normal {
                    self.note = Some(format!("{NO_ANSWER}: {why}"));
                }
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
            let limits = self.settings.run_loop;
            for id in joints.ids() {
                let checked = joints.check_ready(id).and_then(|(state, servo)| {
                    if f64::from(state.temperature) >= limits.temperature_warn {
                        Err(format!(
                            "{}: 온도 {}°C가 알림 기준 {}°C 이상이다 (식힌 뒤 일어난다)",
                            servo.name, state.temperature, limits.temperature_warn
                        ))
                    } else if f64::from(state.voltage) / 10.0 < limits.voltage_warn {
                        Err(format!(
                            "{}: 전압 {} V가 알림 기준 {} V보다 낮다 (서보 전원을 본다)",
                            servo.name,
                            f64::from(state.voltage) / 10.0,
                            limits.voltage_warn
                        ))
                    } else {
                        Ok(())
                    }
                });
                if let Err(why) = checked {
                    return Err((joints.into_bus(), why));
                }
            }
        }
        match RunLoop::try_start(joints, self.settings.run_loop, gripper) {
            Ok(mut run) => {
                if let Err(why) = run.set_kinematics(self.settings.kinematics.clone()) {
                    self.outputs
                        .notes
                        .push(format!("직교 조그를 쓰지 못한다: {why}"));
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
                self.note = Some(why.clone());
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
                self.note = Some(why.clone());
                self.event(Event::Fault {
                    cause: FaultCause::Other,
                    joint: None,
                    detail: why,
                });
            }
        }
    }

    /// 일어나기를 시작한다: 도구를 알아보고, 점검하고, 토크를 켠다. 판단 창이 차면 홈 자세로 간다.
    fn wake(&mut self, hold: bool) -> Result<(), String> {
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
                self.note = None;
                self.warned.clear();
                self.set_phase(Phase::Waking, None);
                self.procedure = Some(Procedure::Wake {
                    step: WakeStep::Settling,
                    hold,
                });
                Ok(())
            }
            Err((bus, why)) => {
                self.power = self.reopen(bus);
                self.read_off();
                // 서보가 답하지 않아서면 그 글을 그대로 둔다: 서보가 다시 답하면 지운다 (read_off)
                self.note = Some(if why.starts_with(NO_ANSWER) {
                    why.clone()
                } else {
                    format!("일어나지 않았다: {why}")
                });
                self.event(Event::PhaseChanged {
                    phase: Phase::Off,
                    detail: Some(format!("일어나지 않았다: {why}")),
                });
                Err(why)
            }
        }
    }

    /// 쉬러 가기를 시작한다: 길을 고르는 일을 맡긴다 (고른 뒤 명령에 답한다).
    fn start_rest(
        &mut self,
        by: Client,
        cmd: Option<CommandRef>,
        shutdown: bool,
    ) -> Result<(), String> {
        let Power::On(run) = &self.power else {
            return Err("토크가 꺼져 있다".to_owned());
        };
        if self.running.is_some() || !self.queue.is_empty() || self.planning.is_some() {
            return Err("줄이 비어 있을 때 쉬러 간다 (정지하거나 줄을 비운 뒤)".to_owned());
        }
        if run.mode() != &LoopMode::Holding {
            return Err("팔이 서 있을 때 쉬러 간다".to_owned());
        }
        if let Some((_, Grip::Grasped(width))) = run.gripper() {
            return Err(format!(
                "그리퍼가 물건을 쥐고 있다 ({width:.1} mm): 내려놓고 편 뒤 쉬러 간다 (부딪힘 검사가 그 물건을 모른다)"
            ));
        }
        self.end_jog();
        let start = self.current_target();
        self.next_job += 1;
        let id = self.next_job;
        let job = Job {
            id,
            start,
            routes: rest_routes(&start, &self.rest, &self.above, &self.home),
        };
        self.worker.request(job)?;
        self.procedure = Some(Procedure::Rest {
            by,
            cmd,
            step: RestStep::Routing(id),
            shutdown,
        });
        self.set_phase(Phase::Resting, None);
        Ok(())
    }

    /// 파이를 끈다고 알린다: 서비스가 기록을 닫고 남은 기록을 올린 뒤 파이를 끈다.
    fn begin_shutdown(&mut self) {
        self.set_phase(Phase::ShuttingDown, None);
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

    /// 흐름의 길이 골라졌다.
    fn route_ready(&mut self, outcome: Outcome) {
        match self.procedure.take() {
            Some(Procedure::Wake { hold, .. }) => match outcome {
                Ok(planned) => {
                    self.outputs.notes.push(format!(
                        "일어나기: 길 {}로 홈 자세로 간다 ({})",
                        planned.route + 1,
                        planned.nearest
                    ));
                    self.procedure = Some(Procedure::Wake {
                        step: WakeStep::Moving(planned.legs.into()),
                        hold,
                    });
                }
                Err(refused) => {
                    let why = match refused {
                        Refused::BadValue(why) | Refused::Blocked(why) => why,
                    };
                    self.set_phase(
                        Phase::Ready,
                        Some(format!(
                            "홈 자세로 가는 길이 막혀 그 자리에서 버틴다: {why}"
                        )),
                    );
                }
            },
            Some(Procedure::Rest {
                by, cmd, shutdown, ..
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
                    let legs: VecDeque<Trajectory> = planned.legs.into();
                    let step = match &mut self.power {
                        Power::On(run) if run.gripper().is_some() => {
                            let _ = run.grip(0.0);
                            self.grip_target = 0.0;
                            RestStep::Closing {
                                legs,
                                since: self.now,
                            }
                        }
                        _ => RestStep::Moving(legs),
                    };
                    self.procedure = Some(Procedure::Rest {
                        by,
                        cmd,
                        step,
                        shutdown,
                    });
                }
                Err(refused) => {
                    let (code, why) = match refused {
                        Refused::BadValue(why) => (ReplyCode::BadValue, why),
                        Refused::Blocked(why) => (ReplyCode::Blocked, why),
                    };
                    let why = format!("쉬는 자세로 가는 길이 다 막혔다: {why}");
                    if let Some(cmd) = cmd {
                        self.answer(cmd, reply(code, why.clone()));
                    }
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
        let Power::On(run) = &mut self.power else {
            self.procedure = Some(procedure);
            return;
        };
        match procedure {
            Procedure::Wake { step, hold } => match step {
                WakeStep::Settling => {
                    if !run.settled() {
                        self.procedure = Some(Procedure::Wake {
                            step: WakeStep::Settling,
                            hold,
                        });
                        return;
                    }
                    let start = self.current_target();
                    self.next_job += 1;
                    let id = self.next_job;
                    let job = Job {
                        id,
                        start,
                        routes: wake_routes(&start, &self.above, &self.home),
                    };
                    match self.worker.request(job) {
                        Ok(()) => {
                            self.procedure = Some(Procedure::Wake {
                                step: WakeStep::Routing(id),
                                hold,
                            });
                        }
                        Err(why) => self.set_phase(Phase::Ready, Some(why)),
                    }
                }
                WakeStep::Routing(id) => {
                    self.procedure = Some(Procedure::Wake {
                        step: WakeStep::Routing(id),
                        hold,
                    });
                }
                WakeStep::Moving(mut legs) => {
                    if hold && !self.pad.held {
                        // LT를 놓으면 선다 (멈춤): 다시 쥐고 홈 버튼을 누르면 이어 간다 (handle_pad)
                        if run.mode() == &LoopMode::Moving {
                            let _ = run.pause();
                        }
                    }
                    match run.mode() {
                        LoopMode::Holding => match legs.pop_front() {
                            Some(next) => match run.submit(next) {
                                Ok(()) => {
                                    self.procedure = Some(Procedure::Wake {
                                        step: WakeStep::Moving(legs),
                                        hold,
                                    });
                                }
                                Err(why) => self.set_phase(
                                    Phase::Ready,
                                    Some(format!("홈 자세로 가지 못했다: {why}")),
                                ),
                            },
                            None => self.set_phase(Phase::Ready, None),
                        },
                        _ => {
                            self.procedure = Some(Procedure::Wake {
                                step: WakeStep::Moving(legs),
                                hold,
                            });
                        }
                    }
                }
            },
            Procedure::Rest {
                by,
                cmd,
                step,
                shutdown,
            } => {
                let next = match step {
                    RestStep::Routing(id) => Some(RestStep::Routing(id)),
                    RestStep::Closing { legs, since } => match run.gripper() {
                        Some((_, Grip::Reached(_))) | None => Some(RestStep::Moving(legs)),
                        Some((width, Grip::Grasped(_))) => {
                            self.abort_rest(format!(
                                "그리퍼를 닫다가 {width:.1} mm에서 막혔다: 물건을 쥐었으면 내려놓는다"
                            ));
                            None
                        }
                        _ if self.now - since > GRIP_TIMEOUT => {
                            self.abort_rest("그리퍼가 닫히지 않았다".to_owned());
                            None
                        }
                        _ => Some(RestStep::Closing { legs, since }),
                    },
                    RestStep::Moving(mut legs) => {
                        if run.mode() == &LoopMode::Holding {
                            match legs.pop_front() {
                                Some(next) => match run.submit(next) {
                                    Ok(()) => Some(RestStep::Moving(legs)),
                                    Err(why) => {
                                        self.abort_rest(format!("쉬는 자세로 가지 못했다: {why}"));
                                        None
                                    }
                                },
                                None => Some(RestStep::Seating(self.now)),
                            }
                        } else {
                            Some(RestStep::Moving(legs))
                        }
                    }
                    RestStep::Seating(since) => {
                        if self.now - since < SEAT_SETTLE {
                            Some(RestStep::Seating(since))
                        } else {
                            self.seat(by.clone(), shutdown);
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
                    });
                }
            }
        }
    }

    /// 쉬는 자세에 닿았다: 앉았으면(J2, J3이 앉는 폭 안) 토크를 끄고 꺼짐이 된다.
    fn seat(&mut self, _by: Client, shutdown: bool) {
        let within = self
            .settings
            .collision
            .as_ref()
            .and_then(|c| c.rest_contact.as_ref())
            .map_or(DEFAULT_SEAT_DEG.to_radians(), |contact| contact.within);
        let q = self.view().q;
        let off = [1, 2].map(|k| (q[k] - self.rest[k]).abs());
        if off.iter().any(|d| !(d.is_finite() && *d <= within)) {
            self.abort_rest(format!(
                "쉬는 자세에 앉지 않았다: J2 {:.1}°, J3 {:.1}°가 쉬는 자세에서 {:.1}°, {:.1}° 떨어졌다 (앉는 폭 {:.1}°)",
                q[1].to_degrees(),
                q[2].to_degrees(),
                off[0].to_degrees(),
                off[1].to_degrees(),
                within.to_degrees()
            ));
            return;
        }
        let Power::On(mut run) = std::mem::replace(&mut self.power, Power::Taken) else {
            return;
        };
        if let Err(why) = run.release_all() {
            self.power = Power::On(run);
            self.abort_rest(format!("토크를 끄지 못했다: {why}"));
            return;
        }
        let bus = (*run).into_joints().into_bus();
        self.power = self.reopen(bus);
        self.next_read = self.now;
        self.read_off();
        self.set_phase(Phase::Off, None);
        if shutdown {
            self.begin_shutdown();
        }
    }

    fn abort_rest(&mut self, why: String) {
        self.procedure = None;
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
            self.stop(&me, "게임패드 B");
            self.outputs.buzzes.push(Buzz::End);
            return;
        }
        if rose && !self.holds_control(&me) {
            let _ = self.take_control(&me);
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
                            self.outputs.notes.push(why);
                        }
                    }
                }
            }
            (Phase::Off, Safety::Normal) if self.procedure.is_none() => {
                if held && pressed & button::HOME != 0 {
                    if !self.holds_control(&me) {
                        let _ = self.take_control(&me);
                    }
                    if let Err(why) = self.wake(true) {
                        self.outputs.buzzes.push(Buzz::Refuse);
                        self.outputs.notes.push(format!("일어나지 않았다: {why}"));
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
                // LT를 쥔 채 홈 버튼: 멈춘 일어나기를 이어 간다
                if held
                    && pressed & button::HOME != 0
                    && let Power::On(run) = &mut self.power
                    && run.mode() == &LoopMode::Paused
                {
                    let _ = run.continue_motion();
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
        self.outputs.notes.extend(notes);
        match outcome {
            JogOutcome::Running => {}
            JogOutcome::Finish => {
                self.end_jog();
                let me = gamepad_client();
                if let Err(why) = self.start_rest(me, None, false) {
                    self.outputs.buzzes.push(Buzz::Refuse);
                    self.outputs.notes.push(format!("쉬러 가지 않았다: {why}"));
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
            None | Some(LoopMode::Fault(_)) => Motion::Still,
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
        shutdown: bool,
    }

    fn rig_with(fakes: Vec<FakeServo>, auto: bool) -> Rig {
        let settings = settings();
        let context = Context::from_settings(&settings, None, DT).unwrap();
        let parts = Parts {
            settings,
            installation: Installation::parse(TEST_INSTALLATION).unwrap(),
            worker: Worker::inline(context),
            jog: None,
            auto,
            sim: false,
        };
        let arm = Arm::new(open_fake_bus(fakes), parts, 0.0).unwrap();
        let mut rig = Rig {
            arm,
            t: 0.0,
            replies: Vec::new(),
            events: Vec::new(),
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

    fn named(name: &str) -> Target {
        Target::Named {
            name: name.to_owned(),
        }
    }

    fn move_to(to: Target, speed_percent: Option<f64>) -> ToController {
        ToController::MoveJoint(MoveJoint { to, speed_percent })
    }

    impl Rig {
        fn collect(&mut self) {
            let outputs = self.arm.take_outputs();
            self.replies.extend(outputs.replies);
            self.events.extend(outputs.events);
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

        fn fake(&mut self, id: u8) -> &mut FakeServo {
            let wire = match &mut self.arm.power {
                Power::On(run) => run.joints_for_test().wire(),
                Power::Off(joints) => joints.wire(),
                Power::Bus(bus) => bus.wire(),
                Power::Taken => panic!("버스가 없다"),
            };
            wire.servos.iter_mut().find(|f| f.id() == id).unwrap()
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
            rig.has(|e| matches!(e, Event::Done { command } if command.id == 3))
        });
        assert_eq!(rig.targets_deg(), ABOVE);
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
        rig.send(
            &who,
            12,
            ToController::GripperGrasp(GripperGrasp {
                width_mm: 0.0,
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
        for id in [10, 11, 12, 13] {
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
                Event::Done { command } => Some(format!("끝 {}", command.id)),
                Event::Failed { command, .. } => Some(format!("실패 {}", command.id)),
                Event::Cancelled { command } => Some(format!("취소 {}", command.id)),
                _ => None,
            })
            .collect();
        // 그리퍼가 빈손으로 닫혀 못 잡았다: 뒤의 이동은 버린다
        assert_eq!(order, ["끝 10", "끝 11", "실패 12", "취소 13"]);
        assert_eq!(rig.targets_deg(), [10.0, 0.0, 30.0, 0.0, 0.0, 0.0]);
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
            rig.has(|e| matches!(e, Event::Done { command } if command.id == 20))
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
        assert!(rig.arm.view().note.unwrap().starts_with(NO_ANSWER));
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
        assert!(rig.arm.view().note.is_none(), "{:?}", rig.arm.view().note);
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

    #[test]
    fn api_jog_is_not_taken_yet() {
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
        assert_eq!(rig.code(1, 7), ReplyCode::BadState);
    }
}
