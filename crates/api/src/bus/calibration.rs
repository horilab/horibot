//! 카메라 캘리브레이션 모듈의 버스 메시지 (docs/decisions/0054-camera-calibration-in-operation.md): 카메라마다의
//! 값 묶음, 응용이 내는 관측, 표적 찾기. 키는 [`super::keys`]의 `calibration/…`이고, 봉투는 [`super::BusEnvelope`]다.
//!
//! - 값 묶음([`CameraValues`])은 그것을 푼 때의 컨트롤러 값(관절 각 보정 지문과 기구학 지문)과 짝이다. 짝이 지금
//!   로봇 정보와 다르면 `usable`이 거짓이고, 응용은 그 카메라로 계획을 내지 않는다.
//! - 찍은 때의 카메라 자리는 받는 쪽이 셈한다 (`horibot_bus.calibration`): 로봇 상태의 링크 자세 × 손-눈, 사진마다
//!   책상 평면 고침과 남은 어긋남 표.
//! - 관측([`Observation`])은 카메라 좌표에서 잰 것과 그때의 팔을 그대로 담는다 (셀 좌표로 바꾸지 않은 원 값):
//!   나중에 다른 묶음으로 다시 셈할 수 있다.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use super::BusEnvelope;
use super::camera::{ExposureCondition, LensValues};
use crate::{Backend, Pose, ReplyCode};

/// 같은 보기 자세: 관절마다 이 각 [°] 안이다 (남은 어긋남 표와 바탕 값을 고를 때)
pub const SAME_POSE_DEG: f64 = 1.0;
/// 사진마다 책상 평면으로 고친 기울기의 한계 [°]: 넘으면 책상 아닌 면을 잡았거나 팔이 다르게 선 것으로 본다
/// (2026-12-06 보기 100개의 가장 큰 값 2.58°보다 3분의 1쯤 넉넉히)
pub const TABLE_FIX_MAX_TILT_DEG: f64 = 3.5;
/// 사진마다 책상 평면으로 고친 높이의 한계 [mm] (같은 보기에서 −8.6 ~ +6.3 mm)
pub const TABLE_FIX_MAX_DZ_MM: f64 = 12.0;

/// 응용 → 캘리브레이션 모듈. 괄호 안은 받는 키다 ([`super::keys`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", content = "body", rename_all = "snake_case")]
#[schemars(extend("discriminator" = {"propertyName": "type"}))]
pub enum ToCalibration {
    /// 표적 찾기 (request, 묻고 답): 모듈이 카메라 모듈에 장 하나를 물어 표적의 모서리를 찾는다. 답은
    /// `calibration_reply`의 `target`이다
    #[schemars(title = "FindTargetMsg")]
    FindTarget(FindTarget),
    /// 관측 (`calibration/{camera}/observe`, 흘림): 응용이 도우미로 낸다. 기록기와 캘리브레이션 모듈이 받는다
    #[schemars(title = "ObservationMsg")]
    Observation(Box<Observation>),
}

/// 캘리브레이션 모듈 → 응용, 기록기. 괄호 안은 내는 키다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", content = "body", rename_all = "snake_case")]
#[schemars(extend("discriminator" = {"propertyName": "type"}))]
pub enum FromCalibration {
    /// 모듈 정보 (info): 바뀔 때 내고, 내용 없이 물으면 같은 것을 답한다
    #[schemars(title = "CalibrationInfoMsg")]
    CalibrationInfo(CalibrationInfo),
    /// 값 묶음 (`calibration/{camera}/values`): 바뀔 때 내고, 내용 없이 물으면 같은 것을 답한다
    #[schemars(title = "CameraValuesMsg")]
    CameraValues(Box<CameraValues>),
    /// 물음의 답 (request): 봉투의 `id`가 물음의 번호다
    #[schemars(title = "CalibrationReplyMsg")]
    CalibrationReply(Box<CalibrationReply>),
    /// 묻고 답한 것 (record): 기록기가 구독한다
    #[schemars(title = "CalibrationRecordMsg")]
    CalibrationRecord(Box<CalibrationRecord>),
}

/// 모듈 정보.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CalibrationInfo {
    /// 모듈이 하는 일
    pub state: CalibrationState,
    /// 카메라마다 내는 묶음
    pub cameras: Vec<CameraUse>,
    /// 짝을 본 로봇 정보. 아직 받지 못했으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub robot: Option<RobotPair>,
    /// 보관함 (PC의 폴더)
    pub store: String,
    /// API 판
    pub api_version: String,
    /// 버스 정의 파일의 지문 ([`super::RobotInfo::schema_hash`]와 같다)
    pub schema_hash: String,
    /// 캘리브레이션 모듈 프로그램과 커밋
    pub module: String,
}

/// 모듈이 하는 일.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CalibrationState {
    /// 쉼: 묶음을 내고 물음에 답한다
    Idle,
}

/// 카메라 하나에 내는 묶음.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraUse {
    /// 셀 안의 자리 이름 (`wrist`, `cell`)
    pub camera: String,
    /// 내는 묶음의 지문. 보관함에 그 카메라의 묶음이 없으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub values: Option<String>,
    /// 쓸 수 있다 ([`CameraValues::usable`])
    pub usable: bool,
    /// 쓸 수 없는 까닭
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// 짝을 본 로봇 정보.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RobotPair {
    /// 로봇 이름
    pub robot: String,
    /// 실물인지 시뮬레이션인지
    pub backend: Backend,
    /// 그 컨트롤러의 지문
    pub pair: ValuesPair,
}

/// 짝: 컨트롤러 값의 지문 둘 (로봇 정보의 `calibration_hash`, `kinematics_hash`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ValuesPair {
    /// 관절 각 보정의 지문 (보정을 껐으면 `none`)
    pub calibration_hash: String,
    /// 기구학 지문
    pub kinematics_hash: String,
}

/// 값 묶음: 카메라 하나의 캘리브레이션 값.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraValues {
    /// 셀 안의 자리 이름 (`wrist`, `cell`)
    pub camera: String,
    /// 묶음의 지문: 이 칸과 `usable`, `reason`을 뺀 내용의 JSON(키 차례, 빈칸 없이, UTF-8)의 SHA-256 앞 8자리
    pub fingerprint: String,
    /// 쓸 수 있다: 짝이 지금 로봇 정보와 같다
    pub usable: bool,
    /// 쓸 수 없는 까닭 (로봇 정보를 모른다, 짝이 다르다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// 카메라가 붙은 틀: `robot/<로봇>/link5`나 `cell`
    pub mount: String,
    /// 손-눈: 붙은 틀에서 본 카메라 (컬러 흐름의 좌표, OpenCV 축: x 오른쪽, y 아래, z 앞) [mm]
    pub hand_eye: Pose,
    /// 손-눈 자리의 불확실성 (표준 편차, 축마다) [mm]
    pub hand_eye_std_mm: [f64; 3],
    /// 손-눈 방향의 불확실성 (표준 편차, 축마다) [°]
    pub hand_eye_std_deg: [f64; 3],
    /// 렌즈 값 (모드와 흐름마다). 받는 쪽은 이 값을 쓴다
    pub lenses: Vec<ModeLens>,
    /// 남은 어긋남 표: 보기 자세마다, 책상 평면으로 고친 뒤 더할 책상 위 옮김과 돌림
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub residuals: Vec<Residual>,
    /// 바탕 값: 이 묶음으로 사진마다 책상 평면으로 고친 양의 평소 값 (판마다 확인이 견준다)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub baseline: Vec<Baseline>,
    /// 짝: 이 묶음을 푼 때 컨트롤러 값의 지문
    pub pair: ValuesPair,
    /// 출처
    pub source: ValuesSource,
}

/// 한 모드, 한 흐름의 렌즈 값.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ModeLens {
    /// 모드 (`1280x720@5+ir`)
    pub mode: String,
    /// 흐름 (`color`, `depth`, `left`)
    pub stream: String,
    /// 크기 [화소]
    pub width: u32,
    pub height: u32,
    pub lens: LensValues,
    /// 카메라의 공장 값이다 (거짓이면 다시 푼 값)
    pub factory: bool,
}

/// 남은 어긋남 표의 줄: 한 보기 자세.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Residual {
    /// 보기 자세 이름
    pub pose: String,
    /// 관절 각 [°]: 관절마다 [`SAME_POSE_DEG`] 안이면 같은 자세다
    pub q_deg: [f64; 6],
    /// 책상 위 옮김 [mm] (셀 x, y)
    pub shift_mm: [f64; 2],
    /// 셀 원점 둘레의 돌림 [°] (셀 z축). 돌린 뒤 옮긴다
    pub turn_deg: f64,
}

/// 바탕 값의 줄: 한 보기 자세에서 책상 평면으로 고친 양의 가운데 값.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Baseline {
    /// 보기 자세 이름
    pub pose: String,
    /// 관절 각 [°]
    pub q_deg: [f64; 6],
    /// 고친 기울기 [°]: 책상 법선을 셀 +z로 보내는 가장 작은 돌림의 돌림 벡터 (셀 x축, y축 성분)
    pub tilt_deg: [f64; 2],
    /// 고친 높이 [mm]: 책상 평면에서 잰 카메라 높이 − 팔이 셈한 카메라 높이
    pub dz_mm: f64,
    /// 가운데 값을 낸 사진 수
    pub count: u32,
}

/// 묶음의 출처.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ValuesSource {
    /// 사람이 읽는 글: 어떻게 냈나, 풀이의 남은 오차, 확인 결과
    pub note: String,
    /// 낸 기록 (판 폴더 이름)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub records: Vec<String>,
    /// 낸 날 (`2026-12-04`)
    pub date: String,
}

/// 표적 종류.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TargetKind {
    /// 가진 ChArUco 보드 (7 × 5칸, 칸 25 mm, 마커 18 mm, DICT_4X4_50): 그때그때 책상에 놓는다
    Board,
}

/// 표적 찾기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FindTarget {
    /// 카메라 (`wrist`)
    pub camera: String,
    /// 표적 종류. 없으면 `board`다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target: Option<TargetKind>,
    /// 볼 흐름. 없으면 `color` (손-눈의 좌표)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stream: Option<String>,
    /// 이 버스 시각 [ms] 뒤에 찍힌 장. 없으면 묻는 때다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub after_ms: Option<f64>,
    /// 노출 조건. 없으면 아무 장이다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exposure: Option<ExposureCondition>,
    /// 버티기 이름 (장 묻기에 그대로 싣는다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tag: Option<String>,
    /// 기다림 상한 [ms]. 없으면 장 묻기의 기본이다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub timeout_ms: Option<u64>,
}

/// 물음의 답.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CalibrationReply {
    /// 했다(`ok`), 값이 틀렸다(`bad_value`: 모르는 카메라, 흐름), 그 밖(`failed`: 장을 받지 못했다)
    pub code: ReplyCode,
    /// 안 된 까닭 (사람이 읽는 글)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
    /// 표적 찾기: 본 장과 찾은 모서리 (장을 받았으면 모서리가 없어도 있다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target: Option<TargetSeen>,
}

/// 장 하나에서 찾은 표적.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TargetSeen {
    pub target: TargetKind,
    /// 카메라
    pub camera: String,
    /// 본 장 (카메라 모듈의 장 번호)
    pub frame: u64,
    /// 찍은 때 [ms] (버스 시각)
    pub captured_ms: f64,
    /// 모드 (`1280x720@5+ir`). 모르면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mode: Option<String>,
    /// 흐름
    pub stream: String,
    /// 크기 [화소]
    pub width: u32,
    pub height: u32,
    /// 찾은 모서리 번호 (보드의 칸 모서리 번호, 0부터)
    pub ids: Vec<u32>,
    /// 모서리의 화소 [x, y]: 사진 그대로다 (왜곡을 펴지 않았다)
    pub pixels: Vec<[f64; 2]>,
}

/// 관측: 카메라 좌표에서 잰 것과 그때의 팔.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Observation {
    /// 카메라
    pub camera: String,
    /// 본 장의 번호 (카메라 모듈의 장 번호). 장 여럿을 합쳤으면 첫 장이다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frame: Option<u64>,
    /// 찍은 때 [ms] (버스 시각)
    pub captured_ms: f64,
    /// 그때의 관절 각 [°] (로봇 상태의 실제 각). 팔 꼴은 J3과 J5의 부호다
    pub q_deg: [f64; 6],
    /// 그리퍼 열림 폭 [mm]. 그리퍼가 없으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper_mm: Option<f64>,
    /// 쓴 값 묶음의 지문
    pub values: String,
    /// 버티기 이름
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tag: Option<String>,
    /// 장면이 그대로인 구간의 번호: 같은 구간의 같은 물체는 같은 번호다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub span: Option<u64>,
    /// 잰 것
    pub seen: Seen,
}

/// 잰 것 (`kind`로 가른다, 더하기만 한다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum Seen {
    /// 설치 설정의 평면(책상)
    #[schemars(title = "SeenPlane")]
    Plane {
        /// 평면 이름 (설치 설정, `table`)
        plane: String,
        /// 법선 (카메라 좌표의 단위 벡터, 평면에서 카메라 쪽)
        normal: [f64; 3],
        /// 카메라에서 평면까지의 거리 [mm]
        distance_mm: f64,
        /// 맞춘 점의 수
        points: u32,
        /// 이 사진에서 고친 기울기 [°] (셀 x축, y축 성분, [`Baseline::tilt_deg`]와 같은 셈)
        tilt_deg: [f64; 2],
        /// 이 사진에서 고친 높이 [mm] ([`Baseline::dz_mm`]와 같은 셈)
        dz_mm: f64,
    },
    /// 물체 하나를 카메라 좌표에서 본 자세
    #[schemars(title = "SeenLandmark")]
    Landmark(Landmark),
    /// 앞뒤 사진의 같은 물체와 그 사이에 보낸 이동
    #[schemars(title = "SeenMotion")]
    Motion {
        before: Landmark,
        after: Landmark,
        /// 앞 사진의 관절 각 [°] (뒤 사진의 각은 [`Observation::q_deg`])
        before_q_deg: [f64; 6],
        /// 그 사이에 보낸 끝점의 옮김 [mm] (셀 좌표)
        sent_mm: [f64; 3],
    },
    /// 지킴이가 선 자리 (닿은 면)
    #[schemars(title = "SeenContact")]
    Contact {
        /// 선 자리의 끝점 [mm] (셀 좌표, 로봇 모델)
        tip_mm: [f64; 3],
        /// 닿은 면 (장면 물체의 이름과 면)
        surface: String,
    },
    /// 표적의 모서리
    #[schemars(title = "SeenTarget")]
    Target {
        target: TargetKind,
        /// 흐름
        stream: String,
        /// 모서리 번호
        ids: Vec<u32>,
        /// 화소 [x, y] (사진 그대로)
        pixels: Vec<[f64; 2]>,
    },
    /// 사진 속 손가락
    #[schemars(title = "SeenTool")]
    Tool {
        /// 흐름
        stream: String,
        /// 손가락 끝의 화소 [x, y] (사진 그대로, 왼쪽 손가락부터)
        fingers: Vec<[f64; 2]>,
    },
}

/// 물체 하나를 카메라 좌표에서 본 자세.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Landmark {
    /// 물체 종류 (`block`, `slot`)
    pub object: String,
    /// 구간 안의 물체 번호
    pub number: u64,
    /// 카메라 좌표에서 본 물체 [mm]
    pub pose: Pose,
    /// 믿음 (0 ~ 1)
    pub confidence: f64,
}

/// 묻고 답한 것 (기록).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CalibrationRecord {
    /// 물은 키
    pub key: String,
    /// 물은 것
    pub request: BusEnvelope<ToCalibration>,
    /// 답
    pub reply: CalibrationReply,
    /// 답한 때 [ms] (버스 시각)
    pub reply_t: u64,
}
