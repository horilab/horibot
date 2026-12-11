//! 버스 메시지 (docs/decisions/0050-application-path.md): 응용 모듈과 로봇 모듈이 PC 안의 Zenoh로 주고받는 것
//! (0046의 5).
//!
//! - 키는 [`keys`]다. 로봇 몫 키에는 로봇 이름이 들고(`robot/<로봇>/…`), 셀 몫 키는 셀에 하나다(`cell/…`, 0046의 2의
//!   셀). 지금은 로봇 모듈이 셀 몫 키도 맡는다. 여러 벌을 같이 돌릴 때(시뮬레이션)는 Zenoh 설정의 이름 공간으로 가른다.
//! - 메시지는 봉투 [`BusEnvelope`] `{sender, type, id, seq, t, body}`다. 응용, 백엔드, 누구나 → 로봇 모듈은
//!   [`ToRobot`], 로봇 모듈 → 응용은 [`FromRobot`]이다. 키마다 오가는 갈래는 [`keys`]에 있다.
//! - 명령은 묻고 답(Zenoh의 get)이다. 답은 하나다: 받았다, 막혔다(무엇과 몇 mm, 길의 어디), 받지 않았다(까닭).
//!   시간이 걸리는 명령(이동, 그리퍼, 쉬러 보내기, 일어나기)의 끝은 이벤트로 오고, 봉투의 `id`(보내는 모듈이 매긴다)로
//!   짝을 짓는다. 응용은 이벤트를 먼저 구독하고 명령을 보낸다: 짧은 명령은 끝 이벤트가 답보다 먼저 올 수 있다.
//! - 자세와 장면은 셀 좌표계 [mm]다. 컨트롤러 API(WSS)의 자세는 베이스 좌표계이고, 로봇 모듈이 바꾼다 (설치 설정의
//!   `[base]`).
//! - 봉투의 `t`는 버스 시각 [ms]다: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각이다. 셀 시계 키가
//!   낸다 (0046의 1의 7).
//! - 카메라 모듈의 메시지는 [`camera`]다 (키 `camera/<카메라>/…`, 0053). 원본 장은 묻고 답하기로만 오간다.
//! - 카메라 캘리브레이션 모듈의 메시지는 [`calibration`]이다 (키 `calibration/…`, 0054): 값 묶음, 관측, 표적 찾기.
//! - 정의 파일은 `schema/horibot-bus.json`이다. 컨트롤러 API의 `schema/horibot-api.json`과 따로 둔다: 갈래 이름(이동,
//!   정지 등)이 겹쳐서, 기록을 읽을 때 섞이지 않게 한다. 판은 같은 [`crate::API_VERSION`]이다.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

pub mod calibration;
pub mod camera;
pub use calibration::{FromCalibration, ToCalibration};
pub use camera::{FromCameraModule, ToCameraModule};

use crate::{
    Backend, Event, Guard, GuardTrip, NamedPose, Pose, PoseList, PoseName, PoseSet, ReplyCode,
    SetSpeed, State, TorqueBand,
};
// 잠금 걸기와 사람 확인은 컨트롤러 API와 같은 타입이다 (로봇 모듈이 그대로 넘긴다, 0050의 7)
pub use crate::{Confirm, Lock};

/// 버스 키 (0050의 2): 꼴의 `{robot}`에 로봇 이름(설치 설정의 `robot`)을 넣는다 ([`keys::for_robot`]).
pub mod keys {
    /// 로봇 정보 (`info`): 로봇 모듈이 바뀔 때 내고, 내용 없이 물으면(get) 같은 것을 답한다
    pub const INFO: &str = "robot/{robot}/info";
    /// 상태 (`state`): 컨트롤러 상태를 받는 대로 낸다 (100 Hz)
    pub const STATE: &str = "robot/{robot}/state";
    /// 이벤트 (`event`)
    pub const EVENTS: &str = "robot/{robot}/events";
    /// 명령 (묻고 답): 조종권, 이동, 길, 그리퍼, 흐름, 응용 자세, 잠금, 쉬러 보내기, 일어나기 → `reply`
    pub const REQUEST: &str = "robot/{robot}/request";
    /// 임대 신호 (`lease`, 흘림): 조종권을 쥔 모듈이 [`super::LEASE_PERIOD_MS`]마다 낸다
    pub const LEASE: &str = "robot/{robot}/lease";
    /// 정지 (`stop`, 흘림): 누구나
    pub const STOP: &str = "robot/{robot}/stop";
    /// 사람 확인 (`confirm`, 흘림): 백엔드만 낸다 (라우터의 접근 규칙)
    pub const CONFIRM: &str = "robot/{robot}/confirm";
    /// 묻고 답한 것 (`record`): 기록기가 구독한다. Zenoh의 묻고 답은 구독하는 쪽에 가지 않아서 따로 낸다
    pub const RECORD: &str = "robot/{robot}/record";
    /// 장면 바꾸기 (묻고 답): `scene_*` → `reply`
    pub const SCENE: &str = "cell/scene";
    /// 장면 (`scene`): 바뀔 때 내고, 내용 없이 물으면 같은 것을 답한다
    pub const SCENE_STATE: &str = "cell/scene/state";
    /// 셀 정지 (`stop`, 흘림): 셀의 모든 로봇을 세운다. 누구나
    pub const CELL_STOP: &str = "cell/stop";
    /// 셀 사람 확인 (`confirm`, 흘림): 셀의 모든 로봇의 잠금을 푼다. 백엔드만
    pub const CELL_CONFIRM: &str = "cell/confirm";
    /// 버스 시각 (`clock`): [`super::CLOCK_PERIOD_MS`]마다
    pub const CLOCK: &str = "cell/clock";
    /// 카메라 모듈 정보 (`camera_module_info`): 바뀔 때 내고, 내용 없이 물으면 같은 것을 답한다. `{camera}`는 셀 안의
    /// 자리 이름(`wrist`, `cell`)이다 ([`for_camera`])
    pub const CAMERA_INFO: &str = "camera/{camera}/info";
    /// 카메라 건강 (`camera_health`): [`super::camera::CAMERA_HEALTH_PERIOD_MS`]마다
    pub const CAMERA_HEALTH: &str = "camera/{camera}/health";
    /// 장 묻기 (묻고 답): `frames` → 흐름마다 `plane`(바이너리), 다 내지 못하면 끝에 `camera_reply`
    pub const CAMERA_FRAMES: &str = "camera/{camera}/frames";
    /// 카메라 조작 (묻고 답): `camera_control` → `camera_reply`
    pub const CAMERA_CONTROL: &str = "camera/{camera}/control";
    /// 미리보기 (묻고 답): `preview` → `picture`(바이너리)나 `camera_reply`
    pub const CAMERA_PREVIEW: &str = "camera/{camera}/preview";
    /// 영상 흘림 (`picture`, 바이너리): 기록이 켜져 있고 팔이 일어나 있고 잠금이 없을 때만
    pub const CAMERA_VIDEO: &str = "camera/{camera}/video";
    /// 카메라의 묻고 답한 것 (`camera_record`): 기록기가 구독한다
    pub const CAMERA_RECORD: &str = "camera/{camera}/record";
    /// 카메라 캘리브레이션 모듈 정보 (`calibration_info`): 바뀔 때 내고, 내용 없이 물으면 같은 것을 답한다
    pub const CALIBRATION_INFO: &str = "calibration/info";
    /// 카메라의 값 묶음 (`camera_values`): 바뀔 때 내고, 내용 없이 물으면 같은 것을 답한다
    pub const CALIBRATION_VALUES: &str = "calibration/{camera}/values";
    /// 관측 (`observation`, 흘림): 응용이 낸다
    pub const CALIBRATION_OBSERVE: &str = "calibration/{camera}/observe";
    /// 캘리브레이션 물음 (묻고 답): `find_target` → `calibration_reply`
    pub const CALIBRATION_REQUEST: &str = "calibration/request";
    /// 캘리브레이션의 묻고 답한 것 (`calibration_record`): 기록기가 구독한다
    pub const CALIBRATION_RECORD: &str = "calibration/record";

    /// 키 표: (이름, 꼴). 정의 파일의 `x-bus-keys`에 실려 Python 쪽(`horibot_bus.bus.KEYS`)이 같은 값을 쓴다
    pub const ALL: [(&str, &str); 25] = [
        ("info", INFO),
        ("state", STATE),
        ("events", EVENTS),
        ("request", REQUEST),
        ("lease", LEASE),
        ("stop", STOP),
        ("confirm", CONFIRM),
        ("record", RECORD),
        ("scene", SCENE),
        ("scene_state", SCENE_STATE),
        ("cell_stop", CELL_STOP),
        ("cell_confirm", CELL_CONFIRM),
        ("clock", CLOCK),
        ("camera_info", CAMERA_INFO),
        ("camera_health", CAMERA_HEALTH),
        ("camera_frames", CAMERA_FRAMES),
        ("camera_control", CAMERA_CONTROL),
        ("camera_preview", CAMERA_PREVIEW),
        ("camera_video", CAMERA_VIDEO),
        ("camera_record", CAMERA_RECORD),
        ("calibration_info", CALIBRATION_INFO),
        ("calibration_values", CALIBRATION_VALUES),
        ("calibration_observe", CALIBRATION_OBSERVE),
        ("calibration_request", CALIBRATION_REQUEST),
        ("calibration_record", CALIBRATION_RECORD),
    ];

    /// 꼴에 로봇 이름을 넣은 키
    pub fn for_robot(pattern: &str, robot: &str) -> String {
        pattern.replace("{robot}", robot)
    }

    /// 꼴에 카메라 이름을 넣은 키
    pub fn for_camera(pattern: &str, camera: &str) -> String {
        pattern.replace("{camera}", camera)
    }
}

/// 임대 신호의 간격 [ms] (0050의 12, 가정. 쓰면서 다시 본다)
pub const LEASE_PERIOD_MS: u64 = 200;
/// 이만큼 [ms] 임대 신호가 오지 않으면 로봇 모듈이 팔을 세우고 조종권을 놓는다
pub const LEASE_TIMEOUT_MS: u64 = 1000;
/// 셀 시계를 내는 간격 [ms]
pub const CLOCK_PERIOD_MS: u64 = 10;

// 임대 신호가 한두 번 늦어도 끊긴 것으로 보지 않게, 끊김 기준은 신호 간격의 세 배 이상이다
const _: () = assert!(LEASE_PERIOD_MS * 3 <= LEASE_TIMEOUT_MS);

/// 봉투: 버스 메시지의 겉. 컨트롤러 API의 봉투([`crate::Envelope`])에 보낸 모듈의 이름을 더했다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[schemars(rename = "{M}Envelope")]
pub struct BusEnvelope<M> {
    /// 보낸 모듈의 이름: 응용 모듈은 띄울 때 정한 이름(`jenga-game` 등), 로봇 모듈은 `robot-module/<로봇>`. 조종권(임대)을
    /// 쥔 쪽과 기록의 "누가"다. (`from`은 Python의 예약어라 쓰지 않는다)
    pub sender: String,
    /// 명령의 번호: 보내는 모듈이 매긴다. 끝 이벤트의 `request`가 이 번호다. 시간이 걸리는 명령(이동, 그리퍼, 쉬러
    /// 보내기, 일어나기)은 번호가 있어야 받는다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub id: Option<u64>,
    /// 보내는 쪽이 키마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다
    pub seq: u64,
    /// 버스 시각 [ms]: 실물은 PC 벽시계의 유닉스 시각, 시뮬레이션은 시뮬레이션 시각
    pub t: u64,
    /// 메시지 종류(`type`)와 내용(`body`)
    #[serde(flatten)]
    pub msg: M,
}

/// 어느 쪽 버스 메시지든 (기록을 읽을 때 쓴다). 버스 정의 파일의 뿌리다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
#[schemars(title = "BusMessage", extend("discriminator" = {"propertyName": "type"}))]
pub enum BusMessage {
    // 상자에 둔다: 두 쪽의 크기가 많이 달라서 (clippy::large_enum_variant, 명령 쪽이 방향 조건으로 커졌다)
    ToRobot(Box<BusEnvelope<ToRobot>>),
    FromRobot(Box<BusEnvelope<FromRobot>>),
    ToCameraModule(Box<BusEnvelope<ToCameraModule>>),
    FromCameraModule(Box<BusEnvelope<FromCameraModule>>),
    ToCalibration(Box<BusEnvelope<ToCalibration>>),
    FromCalibration(Box<BusEnvelope<FromCalibration>>),
}

/// 응용, 백엔드, 누구나 → 로봇 모듈. 괄호 안은 받는 키다 ([`keys`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", content = "body", rename_all = "snake_case")]
#[schemars(extend("discriminator" = {"propertyName": "type"}))]
pub enum ToRobot {
    /// 조종권 받기 (request): 임대를 연다. 받으면 임대 신호를 보낸다. 사람 쪽이 쥐었거나 다른 모듈이 임대 중이면 받지
    /// 않는다. 응용의 움직이는 명령은 컨트롤러가 자동 모드일 때만 받는다 (0047의 3)
    #[schemars(title = "TakeControlMsg")]
    TakeControl(TakeControl),
    /// 조종권 돌려주기 (request)
    #[schemars(title = "ReleaseControlMsg")]
    ReleaseControl,
    /// 임대 신호 (lease, 흘림): 쥔 모듈이 [`LEASE_PERIOD_MS`]마다 보낸다. 게임의 생각과 따로 도는 스레드가 보낸다
    #[schemars(title = "LeaseMsg")]
    Lease,
    /// 이동 (request): 장면을 본 뒤 컨트롤러 줄에 세운다. 답의 결과는 계획한 길이고, 끝은 이벤트다
    #[schemars(title = "MoveMsg")]
    Move(Move),
    /// 길 찾기와 길 보기 (request): 움직이지 않는다. 조종권 없이 묻는다
    #[schemars(title = "PathMsg")]
    Path(PathQuery),
    /// 사슬 물음 (request): 걸음을 차례로, 앞 걸음의 끝 자세에서 컨트롤러에 계획만 받고(시작 자세를 준 계획) 이동과
    /// 같은 장면 검사로 본다. 움직이지 않고 장면도 바꾸지 않는다. 조종권 없이 묻는다. 첫 막힘에서 멈춘다 (0050의 4)
    #[schemars(title = "ChainMsg")]
    Chain(ChainQuery),
    /// IK 물음 (request): 끝점 자세의 해를 기준 자세에 가까운 차례로 답한다. 관절 한계만 보고 장면은 보지 않는다.
    /// 움직이지 않고 조종권 없이 묻는다 (UR의 `get_inverse_kin`, 0055)
    #[schemars(title = "IkMsg")]
    Ik(IkQuery),
    /// FK 물음 (request): 관절 각의 끝점 자세(셀 좌표계)를 IK와 같은 기구학(보정한 축 기울기, 도구)으로 답한다.
    /// 움직이지 않고 조종권 없이 묻는다 (UR의 `get_forward_kin`, 0055). 응용이 셈한 자세의 끝점을 알아 탑을 따라
    /// 옮길 때 쓴다 (jenga 2026-12-12)
    #[schemars(title = "FkMsg")]
    Fk(FkQuery),
    /// 그리퍼 (request)
    #[schemars(title = "GripperMsg")]
    Gripper(GripperCommand),
    /// 속도 비율 (request)
    #[schemars(title = "SetSpeedMsg")]
    SetSpeed(SetSpeed),
    /// 줄 비우기 (request): 아직 시작하지 않은 명령을 버린다 (도는 명령은 끝까지 간다)
    #[schemars(title = "ClearQueueMsg")]
    ClearQueue,
    /// 응용 자세 넣기·고치기 (request): 자기 응용의 이름 공간만 (이름의 응용이 조종권을 받을 때 댄 응용 이름이어야
    /// 한다)
    #[schemars(title = "PoseSetMsg")]
    PoseSet(PoseSet),
    /// 응용 자세 지우기 (request): 자기 응용의 이름 공간만
    #[schemars(title = "PoseDeleteMsg")]
    PoseDelete(PoseName),
    /// 자세 목록 (request): 조종권 없이 묻는다
    #[schemars(title = "PoseListMsg")]
    PoseList(PoseList),
    /// 사람 확인 잠금 걸기 (request): 사람 쪽 신호로만 풀린다
    #[schemars(title = "LockMsg")]
    Lock(Lock),
    /// 쉬러 보내기 (request): 장면을 피하는 길로 쉬는 자세 위까지 간 뒤, 컨트롤러가 J2만 움직여 앉고 토크를 끈다.
    /// 그리퍼가 물건을 쥐었으면 받지 않는다. 앉은 뒤에도 조종권과 자동 모드가 남는다
    #[schemars(title = "RestMsg")]
    Rest,
    /// 일어나기 (request): 컨트롤러가 일어나 쉬는 자세 위에서 선 뒤, 장면을 피하는 길로 갈 곳까지 간다. 온도가 알림
    /// 기준 아래여야 받는다 (0047의 2)
    #[schemars(title = "WakeMsg")]
    Wake(Wake),
    /// 정지 (stop, cell/stop, 흘림): 누구나. 감속해 서고 줄을 비우며 조종권이 풀린다
    #[schemars(title = "StopMsg")]
    Stop,
    /// 사람 확인 (confirm, cell/confirm, 흘림): 백엔드만. 사람 확인 잠금을 푼다
    #[schemars(title = "ConfirmMsg")]
    Confirm(Confirm),
    /// 장면에 물체를 넣는다 (cell/scene). 같은 이름이 있으면 바꾼다
    #[schemars(title = "SceneAddMsg")]
    SceneAdd(SceneAdd),
    /// 장면에서 물체를 뺀다 (cell/scene)
    #[schemars(title = "SceneRemoveMsg")]
    SceneRemove(SceneRemove),
    /// 물체를 옮긴다 (cell/scene)
    #[schemars(title = "SceneMoveMsg")]
    SceneMove(SceneMove),
    /// 묶음을 통째로 바꾼다 (cell/scene): 반쯤 바뀐 장면으로 검사하지 않는다
    #[schemars(title = "SceneGroupMsg")]
    SceneGroup(SceneGroup),
    /// 물체를 로봇의 도구에 붙인다 (cell/scene): 닿은 채로 붙여도 된다. 무게는 컨트롤러의 보정에 든 짐으로 간다
    #[schemars(title = "SceneAttachMsg")]
    SceneAttach(SceneAttach),
    /// 붙인 물체를 지금 자리에 둔다 (cell/scene): 닿은 채로 떼어도 된다. 든 짐이 지워진다
    #[schemars(title = "SceneDetachMsg")]
    SceneDetach(SceneDetach),
    /// 장면을 비운다 (cell/scene). 붙인 물체도 뗀다
    #[schemars(title = "SceneClearMsg")]
    SceneClear,
}

/// 조종권 받기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TakeControl {
    /// 응용 이름: 응용 자세의 이름 공간이다 (`jenga` → `jenga/…`). 소문자, 숫자, `-`, `_`
    pub app: String,
}

/// 이동.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Move {
    pub motion: MoveKind,
    /// 이 이동 동안 닿아도 되는 짝: 그 짝은 보지 않는다
    pub touch: Vec<TouchPair>,
    /// 이 이동 동안 물체의 여유를 바꾼다
    pub margins: Vec<MarginOverride>,
    /// 정밀하게 서기 (관절 이동과 경유 자세): 끝 자세에 J1 ~ J5를 모두 4° 아래에서 곧게 다가가는 같은 마지막
    /// 움직임을 붙이고, 끝 자세의 버팀 토크가 띠에 들면 답에 알린다 (0050의 4). 직선 이동에는 쓰지 않는다
    pub precise: bool,
    /// 든 물체의 방향 조건. 없으면 보지 않는다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub keep: Option<Keep>,
}

/// 든 물체의 방향 조건 (0055의 2): 가는 내내 `frame`의 축 `axis`와 셀 좌표계의 방향 `toward` 사이의 각이 `max_deg`를
/// 넘지 않는다. 축 하나와 방향 하나의 각만 묶으므로 `toward` 둘레로 도는 것은 자유다. 로봇 모듈이 길을 따라 보정
/// 기구학으로 잰다 (컨트롤러는 모른다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Keep {
    /// 붙인 물체 이름. 없으면 도구 좌표계 (끝점)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frame: Option<String>,
    /// 그 좌표계의 축 (0이 아닌 벡터, 길이는 상관없다). 블록이면 윗면 법선
    pub axis: [f64; 3],
    /// 셀 좌표계의 방향 (0이 아닌 벡터, 길이는 상관없다). 없으면 위 (+z)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub toward: Option<[f64; 3]>,
    /// 넘지 않을 각 [°] (0 초과 180 이하)
    pub max_deg: f64,
}

/// 방향 조건으로 잰 길에서 가장 기운 곳.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Tilt {
    /// 기운 각 [°]: `axis`와 `toward` 사이
    pub angle_deg: f64,
    /// 받는 각 [°] (조건의 `max_deg`)
    pub max_deg: f64,
    /// 그 자세 [°]
    pub q_deg: [f64; 6],
    /// 길의 어디: 0(시작) ~ 1(끝). 막힌 곳의 `along`과 같은 잣대다
    pub along: f64,
}

/// 이동의 종류 (`kind`로 가른다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum MoveKind {
    /// 관절 이동: 관절마다 곧게 간다 (모든 관절이 같이 출발해 같이 선다)
    #[schemars(title = "JointMove")]
    Joint {
        to: MoveTarget,
        /// 빠르기 [%] (1 ~ 100): 관절마다 속도 한계에 곱하고, `accel_percent`가 없으면 가속·저크 한계에도 곱한다. 없으면
        /// 100
        #[serde(default, skip_serializing_if = "Option::is_none")]
        speed_percent: Option<f64>,
        /// 가속 몫 [%] (1 ~ 100): 관절마다 가속·저크 한계에 곱한다. 없으면 빠르기와 같다. 든 채 나르는 이동이 속도는
        /// 두고 가속만 낮춘다 (UR movej의 가속, 0032)
        #[serde(default, skip_serializing_if = "Option::is_none")]
        accel_percent: Option<f64>,
    },
    /// 직선 이동: 끝점이 곧게 간다. 지킴이를 주면 지킴이 있는 직선이다
    #[schemars(title = "LineMove")]
    Line {
        to: MoveTarget,
        /// 끝점의 빠르기 [mm/s]. 없으면 로봇 설정의 값
        #[serde(default, skip_serializing_if = "Option::is_none")]
        speed_mm_s: Option<f64>,
        /// 지킴이: 기준을 넘으면 같은 길에서 감속해 선다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        guard: Option<Guard>,
    },
    /// 경유 자세 묶음: 관절 이동을 차례로 잇는다. `blend_mm`이 0이면 경유 자세마다 서고, 0보다 크면 모서리에서 앞뒤
    /// 이동을 겹쳐 서지 않고 지난다 (끝 자세에서만 선다)
    #[schemars(title = "WaypointsMove")]
    Waypoints {
        /// 경유 자세와 끝 자세 [°]
        q_deg: Vec<[f64; 6]>,
        /// 빠르기 [%] (1 ~ 100). 없으면 100
        #[serde(default, skip_serializing_if = "Option::is_none")]
        speed_percent: Option<f64>,
        /// 가속 몫 [%] (1 ~ 100). 없으면 빠르기와 같다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        accel_percent: Option<f64>,
        /// 모서리에서 겹치는 거리의 상한 [mm] (0 ~ 100, 0033의 블렌드): 로봇 모듈이 이 값, 5, 0의 차례로 계획해 장면과
        /// 견주고 처음 지나는 값으로 간다. 꺾인 길에서 팔이 벗어나는 양은 쓴 값 안이다. 없으면 0 (경유 자세마다 선다)
        #[serde(default, skip_serializing_if = "Option::is_none")]
        blend_mm: Option<f64>,
    },
}

/// 갈 곳 (`kind`로 가른다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum MoveTarget {
    /// 관절 각
    #[schemars(title = "JointsGoal")]
    Joints {
        /// 관절 각 [°], J1 ~ J6
        q_deg: [f64; 6],
    },
    /// 끝점 자세 (셀 좌표계): `near_deg`에 가장 가까운 IK 해로 가고, 없으면 앞 자세(줄의 앞 명령이 끝나는 자세, 줄이
    /// 비었으면 지금 자세)에 가장 가까운 해다. 로봇 모듈은 팔 꼴을 스스로 바꾸지 않는다: 그 해의 길이 막히면 까닭과
    /// 함께 거절하고, 다른 꼴로 다시 묻는 것은 응용이 한다 (UR의 `qnear`, 0055)
    #[schemars(title = "PoseGoal")]
    Pose {
        /// 자리 [mm]
        xyz_mm: [f64; 3],
        /// 방향: 단위 사원수 (x, y, z, w)
        quat_xyzw: [f64; 4],
        /// 기준 자세 [°], J1 ~ J6: 이 관절 각에 가장 가까운 해를 쓴다. 직선 이동은 받지 않는다 (출발한 꼴을 지키며
        /// 푼다)
        #[serde(default, skip_serializing_if = "Option::is_none")]
        near_deg: Option<[f64; 6]>,
    },
    /// 이름 붙은 자세: 공통 자세(`rest`, `rest_above`, `home`, 설치 설정에 있으면 `ready`)나 응용 자세(`<응용>/<자세>`)
    #[schemars(title = "NamedGoal")]
    Named {
        /// 자세 이름
        name: String,
    },
    /// 앞 자세(줄의 앞 명령이 끝나는 자세, 줄이 비었으면 지금 자세)에서 끝점을 옮긴 곳. 방향은 그대로다
    #[schemars(title = "OffsetGoal")]
    Offset {
        /// 옮기는 좌표계
        frame: OffsetFrame,
        /// 옮길 거리 [mm] x, y, z
        offset_mm: [f64; 3],
    },
}

/// 끝점을 옮기는 좌표계.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum OffsetFrame {
    /// 셀 좌표계
    Cell,
    /// 도구 좌표계 (끝점)
    Tool,
}

/// 닿아도 되는 짝 하나: 이 이동 동안 이 짝은 보지 않는다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TouchPair {
    /// 팔 쪽: `손가락`(그리퍼의 두 손가락)이나 붙인 물체 이름
    pub arm: String,
    /// 물체 쪽: 장면의 물체 이름이나 묶음 이름, 또는 `책상`. 책상과는 붙인 물체만 짝이 된다: 손가락과 책상 사이는
    /// 컨트롤러가 늘 제 여유(로봇 설정의 margin_mm)로 막는다
    pub object: String,
}

/// 이 이동 동안 물체의 여유를 바꾼다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MarginOverride {
    /// 물체 이름이나 묶음 이름
    pub object: String,
    /// 이 이동 동안 쓸 여유 [mm]
    pub margin_mm: f64,
}

/// 길 찾기와 길 보기: 움직이지 않고 장면의 물체, 로봇 자신, 책상·벽을 본다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PathQuery {
    /// 시작 자세. 없으면 지금 자세 (줄에 선 이동이 있으면 그 끝 자세)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from: Option<MoveTarget>,
    /// 끝 자세 (`offset`은 받지 않는다)
    pub to: MoveTarget,
    /// 길을 찾는다 (곧은 길이 막히면 피해 가는 경유 자세). 거짓이면 곧은 길(관절 이동)만 본다
    pub search: bool,
    /// 닿아도 되는 짝
    pub touch: Vec<TouchPair>,
    /// 바꿀 여유
    pub margins: Vec<MarginOverride>,
    /// 정밀하게 서기 ([`Move::precise`]와 같다)
    pub precise: bool,
    /// 그 길 동안의 그리퍼 열림 폭 [mm]. 없으면 지금 폭이고, 시작이 지금 자세가 아니면 닫음부터 다 엶까지 쓸고 간
    /// 모양이다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fingers_mm: Option<f64>,
    /// 든 물체의 방향 조건 ([`Move::keep`]와 같다). 찾기는 표본을 조건을 지키는 손목 꼴 안에서만 뽑는다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub keep: Option<Keep>,
}

/// IK 물음: 끝점 자세(셀 좌표계)의 관절 각 해.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct IkQuery {
    /// 자리 [mm]
    pub xyz_mm: [f64; 3],
    /// 방향: 단위 사원수 (x, y, z, w)
    pub quat_xyzw: [f64; 4],
    /// 기준 자세 [°]. 없으면 지금 자세 (줄에 선 이동이 있으면 그 끝 자세)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub near_deg: Option<[f64; 6]>,
    /// 관절 한계 안의 해를 모두 답한다. 거짓이면 가장 가까운 해 하나다 (UR과 같다)
    pub all: bool,
}

/// FK 물음: 관절 각의 끝점 자세.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FkQuery {
    /// 관절 각 [°]
    pub q_deg: [f64; 6],
}

/// FK 물음의 답.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FkAnswer {
    /// 끝점 자세 (셀 좌표계): IK 물음과 이동이 받는 끝점 자세와 같은 약속
    pub pose: Pose,
}

/// IK 물음의 답.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct IkAnswer {
    /// 관절 한계 안의 해 [°]: 기준 자세에 가까운 차례 (관절마다 각 차의 제곱 합). 첫 해가 이동이 쓰는 해다. 닿지
    /// 않으면 빈 목록
    pub solutions_deg: Vec<[f64; 6]>,
}

/// 사슬 물음: 이동 여럿과 그 사이의 손가락 폭 바꾸기·붙이기·떼기를 차례로 본다. 이동마다 컨트롤러가 앞 걸음의 끝
/// 자세에서 계획하고(로봇 자신·책상·벽과 쉬는 자세 선반은 컨트롤러가 본다), 로봇 모듈이 이동과 같은 장면 검사를 한다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ChainQuery {
    /// 시작 자세 (`offset`은 받지 않는다). 없으면 지금 자세 (줄에 선 이동이 있으면 그 끝 자세)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from: Option<MoveTarget>,
    /// 시작의 그리퍼 열림 폭 [mm]. 없으면 지금 폭 (줄에 선 그리퍼 명령이 있으면 그 폭)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fingers_mm: Option<f64>,
    /// 걸음 (차례대로)
    pub steps: Vec<ChainStep>,
}

/// 사슬의 걸음 (`kind`로 가른다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum ChainStep {
    /// 이동: 버스의 이동과 같다 (`offset`은 앞 걸음의 끝 자세에서 옮긴다)
    #[schemars(title = "ChainMoveStep")]
    Move {
        // 상자에 둔다: 손가락 폭·붙이기 걸음보다 크게 커지지 않게 (clippy::large_enum_variant)
        motion: Box<MoveKind>,
        /// 이 이동 동안 닿아도 되는 짝
        touch: Vec<TouchPair>,
        /// 이 이동 동안 바꿀 여유
        margins: Vec<MarginOverride>,
        /// 정밀하게 서기 ([`Move::precise`]와 같다)
        precise: bool,
        /// 든 물체의 방향 조건 ([`Move::keep`]와 같다)
        #[serde(default, skip_serializing_if = "Option::is_none")]
        keep: Option<Keep>,
    },
    /// 그리퍼 열림 폭 바꾸기 [mm]: 그 뒤 이동은 이 폭의 손가락으로 본다
    #[schemars(title = "ChainFingersStep")]
    Fingers { width_mm: f64 },
    /// 장면의 물체를 그 자세의 도구에 붙인다 (이 사슬 안에서만): 그 뒤 이동은 붙인 물체도 본다
    #[schemars(title = "ChainAttachStep")]
    Attach { name: String },
    /// 붙인 물체를 그 자세의 자리에 둔다 (이 사슬 안에서만)
    #[schemars(title = "ChainDetachStep")]
    Detach { name: String },
}

/// 그리퍼 명령 (`kind`로 가른다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum GripperCommand {
    /// 열기: 이 폭으로 연다
    #[schemars(title = "GripperOpenCmd")]
    Open {
        /// 열림 폭 [mm]. 없으면 다 연다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        width_mm: Option<f64>,
        /// 줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직이고, 줄에 응용 명령이 있으면 받지 않는다
        /// (줄의 이동은 지금 폭으로 검사했다)
        queued: bool,
    },
    /// 잡기: 이 폭을 향해 간다. 그 전에 막혀 서면 잡은 것이고, 이 폭에 닿으면 못 잡은 것이다 (줄에 세웠으면 줄을
    /// 멈춘다)
    #[schemars(title = "GripperGraspCmd")]
    Grasp {
        /// 향하는 폭 [mm]
        width_mm: f64,
        /// 벌려 잡기: 넓히는 쪽으로 간다 (블록 홈에 손가락을 넣고 벌린다). 거짓이면 닫아 잡는다
        outward: bool,
        /// 줄에 세운다 (거짓은 열기와 같다)
        queued: bool,
    },
    /// 쥔 것 풀기: 잡은 쪽의 반대로 간다 (벌려 잡았으면 좁히고, 닫아 잡았으면 넓힌다). 과열로 선 팔에서도 사람 쪽은
    /// 받는다 (0050의 8)
    #[schemars(title = "GripperReleaseCmd")]
    Release {
        /// 풀어 갈 폭 [mm]. 없으면 잡은 폭에서 로봇 설정의 풀기 거리만큼 반대로
        #[serde(default, skip_serializing_if = "Option::is_none")]
        width_mm: Option<f64>,
        /// 줄에 세운다 (거짓은 열기와 같다)
        queued: bool,
    },
}

/// 일어나기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Wake {
    /// 쉬는 자세 위에서 갈 곳. 없으면 설치 설정의 준비 자세(`ready`), 그것도 없으면 홈 자세
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub to: Option<MoveTarget>,
}

/// 장면의 물체 하나: 이름 붙은 볼록 모양.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SceneObject {
    /// 장면에서 하나뿐인 이름
    pub name: String,
    /// 묶음 이름 (탑 등): 묶음째 바꾸고 빼고, 짝과 여유에 묶음 이름을 쓸 수 있다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<String>,
    /// 팔과 둘 여유 [mm]
    pub margin_mm: f64,
    /// 물체 좌표계의 자세 (셀 좌표계)
    pub pose: Pose,
    pub shape: Shape,
}

/// 물체의 모양 (`kind`로 가른다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum Shape {
    /// 상자: 물체 좌표계의 원점이 가운데이고 모서리가 축을 따른다
    #[schemars(title = "BoxShape")]
    Box {
        /// x, y, z 길이 [mm]
        size_mm: [f64; 3],
    },
    /// 볼록 조각들: 조각마다 꼭짓점의 볼록 껍질이다
    #[schemars(title = "ConvexShape")]
    Convex {
        /// 조각마다 꼭짓점 (물체 좌표계 [mm])
        pieces_mm: Vec<Vec<[f64; 3]>>,
    },
}

/// 장면에 넣기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SceneAdd {
    pub objects: Vec<SceneObject>,
}

/// 장면에서 빼기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SceneRemove {
    /// 물체 이름이나 묶음 이름
    pub names: Vec<String>,
}

/// 물체 옮기기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SceneMove {
    pub name: String,
    /// 새 자세 (셀 좌표계)
    pub pose: Pose,
}

/// 묶음 통째로 바꾸기: 그 묶음의 물체를 모두 빼고 이것을 넣는다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SceneGroup {
    pub group: String,
    /// 넣을 물체 (`group`은 비우거나 같은 묶음 이름이어야 한다)
    pub objects: Vec<SceneObject>,
}

/// 물체를 도구에 붙이기: 붙인 때의 도구와 물체 사이 자세를 그대로 들고 다닌다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SceneAttach {
    pub name: String,
    /// 붙일 로봇 이름
    pub robot: String,
    /// 물체의 무게 [g]: 컨트롤러의 관절 각 보정에 든 짐으로 간다 (J5가 물러서 블록 하나에도 손끝이 밀린다, 0050의 8)
    pub mass_g: f64,
    /// 무게 중심 (물체 좌표계 [mm]). 없으면 물체 좌표계의 원점
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub center_mm: Option<[f64; 3]>,
}

/// 붙인 물체 떼기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SceneDetach {
    pub name: String,
}

/// 로봇 모듈 → 응용. 괄호 안은 내는 키다 ([`keys`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", content = "body", rename_all = "snake_case")]
#[schemars(extend("discriminator" = {"propertyName": "type"}))]
pub enum FromRobot {
    /// 명령의 답 (request, cell/scene의 묻고 답): 봉투의 `id`가 명령의 번호다
    #[schemars(title = "BusReplyMsg")]
    Reply(Box<BusReply>),
    /// 상태 (state)
    #[schemars(title = "RobotStateMsg")]
    State(Box<RobotState>),
    /// 이벤트 (events)
    #[schemars(title = "RobotEventMsg")]
    Event(RobotEvent),
    /// 로봇 정보 (info)
    #[schemars(title = "RobotInfoMsg")]
    Info(Box<RobotInfo>),
    /// 장면 (cell/scene/state)
    #[schemars(title = "SceneMsg")]
    Scene(Box<SceneState>),
    /// 버스 시각 (cell/clock): 봉투의 `t`가 그 시각이다
    #[schemars(title = "ClockMsg")]
    Clock,
    /// 묻고 답한 것 (record)
    #[schemars(title = "RecordMsg")]
    Record(Box<Record>),
}

/// 명령의 답.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BusReply {
    /// 받았다(`ok`), 막혔다(`blocked`), 받지 않았다(그 밖)
    pub code: ReplyCode,
    /// 안 된 까닭 (사람이 읽는 글)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
    /// 막힌 곳: 장면 검사에 막혔을 때 (컨트롤러의 검사에 막혔으면 `detail`의 글만 있다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub blocked: Option<Blocked>,
    /// 방향 조건에 막혔을 때 길에서 가장 기운 곳
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt: Option<Tilt>,
    /// 결과가 있는 명령의 결과
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub result: Option<BusAnswer>,
}

/// 명령의 결과 (`kind`로 가른다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum BusAnswer {
    /// 이동: 계획한 길
    #[schemars(title = "MoveResult")]
    Move { plan: MovePlan },
    /// 길 찾기와 길 보기
    #[schemars(title = "PathResult")]
    Path { path: PathAnswer },
    /// 사슬 물음
    #[schemars(title = "ChainResult")]
    Chain { chain: ChainAnswer },
    /// IK 물음
    #[schemars(title = "IkResult")]
    Ik { ik: IkAnswer },
    /// FK 물음
    #[schemars(title = "FkResult")]
    Fk { fk: FkAnswer },
    /// 자세 목록
    #[schemars(title = "PosesResult")]
    Poses { poses: Vec<NamedPose> },
    /// 장면을 바꾼 뒤의 지문
    #[schemars(title = "SceneResult")]
    Scene { fingerprint: String },
}

/// 이동의 계획.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MovePlan {
    /// 컨트롤러가 계획한 길의 시간 [s] (속도 비율 100%에서)
    pub duration_s: f64,
    /// 지나는 관절 자세 [°]: 경유 자세와 끝 자세 (정밀하게 서기면 다가가는 자리가 든다. 직선 이동은 끝 자세만)
    pub waypoints_deg: Vec<[f64; 6]>,
    /// 길에서 가장 빠듯한 짝 (장면의 물체, 로봇 자신, 책상·벽)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nearest: Option<Nearness>,
    /// 정밀하게 서는 끝 자세의 버팀 토크가 든 띠 (없으면 빈 목록)
    pub bands: Vec<TorqueBand>,
    /// 방향 조건이 있으면 길에서 가장 기운 곳
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt: Option<Tilt>,
}

/// 길 찾기와 길 보기의 답.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PathAnswer {
    /// 지나는 길이 있다
    pub found: bool,
    /// 곧은 길(관절 이동 하나)로 지난다
    pub direct: bool,
    /// 지나는 관절 자세 [°]: 경유 자세와 끝 자세 (시작 자세는 빼고. 정밀하게 서기면 다가가는 자리가 든다). 찾지
    /// 못했으면 빈 목록
    pub waypoints_deg: Vec<[f64; 6]>,
    /// 길에서 가장 빠듯한 짝
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nearest: Option<Nearness>,
    /// 막힌 곳: 찾지 못했거나(찾기) 곧은 길이 막혔을 때(보기)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub blocked: Option<Blocked>,
    /// 정밀하게 서는 끝 자세의 버팀 토크가 든 띠 (없으면 빈 목록)
    pub bands: Vec<TorqueBand>,
    /// 방향 조건이 있으면 가장 기운 곳: 찾았으면 그 길에서, 방향 조건에 막혔으면 막힌 길에서 (장면에 막혀 재지
    /// 못했으면 없다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt: Option<Tilt>,
}

/// 사슬 물음의 답.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ChainAnswer {
    /// 모든 걸음이 지난다
    pub passed: bool,
    /// 걸음마다의 답: 첫 막힘까지 (막힌 걸음이 마지막이다)
    pub steps: Vec<ChainStepAnswer>,
}

/// 사슬의 걸음 하나의 답.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ChainStepAnswer {
    /// 지난다 (이동이 아닌 걸음은 받으면 참)
    pub ok: bool,
    /// 이동의 끝 자세 [°]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub end_deg: Option<[f64; 6]>,
    /// 이동의 시간 [s] (속도 비율 100%에서)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub duration_s: Option<f64>,
    /// 이동에서 가장 빠듯한 짝 (장면 검사)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nearest: Option<Nearness>,
    /// 컨트롤러가 본 로봇 자신·책상·벽에서 가장 가까웠던 것 (사람이 읽는 글)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub controller_nearest: Option<String>,
    /// 장면 검사에 막힌 곳
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub blocked: Option<Blocked>,
    /// 방향 조건이 있으면 이동에서 가장 기운 곳 (넘었으면 이 걸음이 막혔다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tilt: Option<Tilt>,
    /// 받지 않은 까닭: 컨트롤러가 계획하지 않았거나(로봇 자신·책상·벽, 관절 한계 등) 걸음이 틀렸다 (사람이 읽는 글)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub refused: Option<String>,
}

/// 가장 빠듯한 짝.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Nearness {
    /// 팔 쪽 (부딪힘 검사의 부품 이름 `<묶음>/<부품>`이나 붙인 물체 이름)
    pub arm: String,
    /// 짝 (물체 이름, 부품 이름, 안전 평면 이름 "책상"·"벽")
    pub other: String,
    /// 남는 거리 [mm]: 거리에서 그 짝의 여유를 뺀 값
    pub slack_mm: f64,
}

/// 막힌 곳.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Blocked {
    /// 팔 쪽
    pub arm: String,
    /// 짝
    pub other: String,
    /// 거리 [mm] (겹쳤으면 0)
    pub distance_mm: f64,
    /// 그 짝의 여유 [mm]
    pub margin_mm: f64,
    /// 막힌 자세 [°]
    pub q_deg: [f64; 6],
    /// 길의 어디: 0(시작) ~ 1(끝)
    pub along: f64,
}

/// 이벤트 (`kind`로 가른다). 응용 명령의 끝은 `done`, `failed`, `cancelled`로 바꿔 내고, 그 밖의 컨트롤러 이벤트는
/// `controller`로 그대로 낸다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum RobotEvent {
    /// 명령이 끝났다 (이동, 그리퍼, 쉬러 보내기, 일어나기)
    #[schemars(title = "RequestDoneEvent")]
    Done {
        /// 명령을 보낸 모듈
        module: String,
        /// 명령의 번호 (그 봉투의 `id`)
        request: u64,
        /// 지킴이에 걸려 섰다 (지킴이 있는 직선)
        #[serde(default, skip_serializing_if = "Option::is_none")]
        guard: Option<GuardTrip>,
        /// 그리퍼가 선 결과 (그리퍼 명령)
        #[serde(default, skip_serializing_if = "Option::is_none")]
        grip: Option<GripEnd>,
    },
    /// 명령을 끝내지 못했다 (못 잡음, 보호 정지, 고장). 줄의 남은 명령은 버렸다
    #[schemars(title = "RequestFailedEvent")]
    Failed {
        module: String,
        request: u64,
        /// 사람이 읽는 까닭
        detail: String,
    },
    /// 명령을 시작하지 않고 버렸다 (정지, 줄 비우기, 앞 명령의 실패, 사람이 조종권을 가져감)
    #[schemars(title = "RequestCancelledEvent")]
    Cancelled { module: String, request: u64 },
    /// 임대 신호가 끊겨 로봇 모듈이 팔을 세우고 조종권을 놓았다
    #[schemars(title = "LeaseLostEvent")]
    LeaseLost {
        /// 임대를 쥐었던 모듈
        module: String,
    },
    /// 컨트롤러 연결이 끊겼거나 다시 붙었다. 끊긴 동안은 명령을 받지 않는다
    #[schemars(title = "ControllerLinkEvent")]
    ControllerLink {
        connected: bool,
        /// 사람이 읽는 글
        #[serde(default, skip_serializing_if = "Option::is_none")]
        detail: Option<String>,
    },
    /// 컨트롤러 이벤트 그대로 (보호 정지, 고장, 조종권·모드·흐름 바뀜, 알림, 잠금 등)
    #[schemars(title = "ControllerEvent")]
    Controller { event: Event },
}

/// 그리퍼가 선 결과.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GripEnd {
    /// 막혀 섰다 (잡았다)
    pub grasped: bool,
    /// 선 자리의 열림 폭 [mm]
    pub width_mm: f64,
}

/// 로봇 상태.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RobotState {
    /// 컨트롤러에 붙어 있다
    pub connected: bool,
    /// 컨트롤러 상태 그대로 (끝점, 링크, 플랜지의 자세는 셀 좌표계로 바꿨다). 아직 받지 못했으면 없다. 끊긴 동안은
    /// 마지막으로 받은 것이다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub controller: Option<State>,
    /// 조종권(임대)을 쥔 응용. 응용이 쥐지 않았으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lease: Option<LeaseHolder>,
    /// 장면의 지문
    pub scene: String,
}

/// 조종권(임대)을 쥔 응용.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LeaseHolder {
    /// 쥔 모듈
    pub module: String,
    /// 응용 이름 (응용 자세의 이름 공간)
    pub app: String,
}

/// 로봇 정보: 응용 모듈은 뜰 때 견주고 판 정보에 남긴다 (0046의 9).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RobotInfo {
    /// 셀 안에서 이 로봇을 부르는 이름 (버스 키에 든다)
    pub robot: String,
    /// API 판 (컨트롤러 API와 버스가 같이 쓴다)
    pub api_version: String,
    /// 버스 정의 파일(`schema/horibot-bus.json`)의 지문: 글의 SHA-256 앞 8자리 (`horibot_bus.bus.SCHEMA_HASH`와
    /// 견준다)
    pub schema_hash: String,
    /// 로봇 모듈 프로그램과 커밋 (horibot 태그가 있으면 태그)
    pub module: String,
    /// 컨트롤러에 붙어 있다
    pub connected: bool,
    /// 컨트롤러 쪽 정보: 한 번이라도 붙었으면 있다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub controller: Option<ControllerInfo>,
}

/// 로봇 정보의 컨트롤러 쪽 (컨트롤러 인사의 답에서 온다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ControllerInfo {
    /// 컨트롤러 프로그램과 커밋
    pub controller: String,
    /// 실물인지 시뮬레이션인지
    pub backend: Backend,
    /// 셀 좌표계에서 본 베이스 자세 (설치 설정)
    pub base: Pose,
    /// 로봇 모델의 지문 (설계 값, 보정 결과, 단 도구)
    pub kinematics_hash: String,
    /// 부딪힘 검사 형상의 지문
    pub collision_hash: String,
    /// 설치 설정의 지문
    pub installation_hash: String,
    /// 관절 각 보정의 지문 (보정을 껐으면 `none`)
    pub calibration_hash: String,
    /// 단 도구의 이름
    pub tool: String,
    /// 공통 자세의 이름 (`rest`, `rest_above`, `home`, 설치 설정에 있으면 `ready`)
    pub poses: Vec<String>,
    /// 서보 온도가 이 이상이면 알린다 [°C]: 응용의 열 거르기 기준이다
    pub temp_warn_c: f64,
    /// 서보 온도가 이 이상이면 서서 식힌다 [°C] (보호 정지)
    pub temp_rest_c: f64,
    /// 그리퍼를 다 벌린 열림 폭 [mm]. 그리퍼가 없는 도구면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper_max_width_mm: Option<f64>,
}

/// 장면 전체.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SceneState {
    /// 물체 (붙인 물체는 지금 자리)
    pub objects: Vec<SceneObject>,
    /// 붙인 물체
    pub attached: Vec<AttachedObject>,
    /// 장면의 지문: 물체와 붙임이 바뀌면 바뀐다
    pub fingerprint: String,
}

/// 붙인 물체 하나.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AttachedObject {
    pub name: String,
    /// 붙인 로봇
    pub robot: String,
    /// 무게 [g]
    pub mass_g: f64,
    /// 무게 중심 (물체 좌표계 [mm])
    pub center_mm: [f64; 3],
}

/// 묻고 답한 것 하나: 기록기가 판 기록에 남긴다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Record {
    /// 물은 키
    pub key: String,
    /// 물은 것
    pub request: BusEnvelope<ToRobot>,
    /// 답
    pub reply: BusReply,
    /// 답한 때 [ms] (버스 시각)
    pub reply_t: u64,
}
