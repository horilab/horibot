//! 카메라 모듈의 버스 메시지 (docs/decisions/0053-camera-module.md): 응용과 캘리브레이션 모듈이 카메라 모듈과
//! 주고받는 것. 키는 [`super::keys`]의 `camera/{camera}/…`이고, 봉투는 [`super::BusEnvelope`]다.
//!
//! - 원본 장은 흘리지 않고 묻는다 (`frames`). 답은 흐름(평면) 하나마다 하나이고 바이너리다: [머리 길이 4바이트
//!   (빅 엔디언)][머리: 봉투 JSON, `plane`][흐름 바이트]. 미리보기(`preview`)의 답과 영상 흘림(`video`)도 같은 꼴이다
//!   (머리 `picture`, 뒤는 JPEG). 카메라 파이 미리보기([`crate::camera`])와 같은 꼴이다.
//! - 흐름 바이트는 카메라가 낸 꼴 그대로다 (바꾸지 않는다): 깊이 Z16(화소마다 u16 리틀 엔디언, 한 칸이
//!   `depth_scale_m`), 왼쪽 눈 영상 UYVY, 컬러 YUYV, 셀 카메라 JPEG.
//! - 그 밖(정보, 건강, 조작의 답, 기록)은 JSON 봉투 하나다.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use super::BusEnvelope;
use crate::ReplyCode;

/// 응용·캘리브레이션 모듈 → 카메라 모듈. 괄호 안은 받는 키다 ([`super::keys`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", content = "body", rename_all = "snake_case")]
#[schemars(extend("discriminator" = {"propertyName": "type"}))]
pub enum ToCameraModule {
    /// 장 묻기 (frames, 묻고 답): 이 버스 시각 뒤에 찍힌 장. 답은 흐름마다 하나씩 오는 대로 온다. 묻는 쪽은 답
    /// 합치기를 끄고 묻는다 (Zenoh의 기본은 답을 물음이 끝난 뒤에 모으고 같은 키의 답은 마지막 하나만 남긴다)
    #[schemars(title = "FramesMsg")]
    Frames(FramesQuery),
    /// 조작 (control, 묻고 답): 노출과 모드. 답은 새 값이 실린 첫 장을 본 뒤에 온다
    #[schemars(title = "CameraControlMsg")]
    CameraControl(CameraControl),
    /// 미리보기 (preview, 묻고 답): 이 장 번호 뒤의 장 하나 (JPEG)
    #[schemars(title = "PreviewMsg")]
    Preview(PreviewQuery),
}

/// 카메라 모듈 → 응용, 기록기. 괄호 안은 내는 키다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", content = "body", rename_all = "snake_case")]
#[schemars(extend("discriminator" = {"propertyName": "type"}))]
pub enum FromCameraModule {
    /// 카메라 모듈 정보 (info): 바뀔 때 내고, 내용 없이 물으면 같은 것을 답한다
    #[schemars(title = "CameraModuleInfoMsg")]
    CameraModuleInfo(Box<CameraModuleInfo>),
    /// 건강 (health, [`CAMERA_HEALTH_PERIOD_MS`]마다)
    #[schemars(title = "CameraHealthMsg")]
    CameraHealth(CameraHealth),
    /// 장 묻기의 답 하나의 머리 (frames): 흐름 바이트가 뒤에 붙는다
    #[schemars(title = "PlaneMsg")]
    Plane(Box<PlaneHead>),
    /// JPEG 장의 머리 (preview의 답, video 흘림): JPEG가 뒤에 붙는다
    #[schemars(title = "PictureMsg")]
    Picture(PictureHead),
    /// 조작의 답, 장을 다 내지 못한 장 묻기와 미리보기의 끝 (control, frames, preview): 봉투의 `id`가 물음의 번호다
    #[schemars(title = "CameraReplyMsg")]
    CameraReply(CameraReply),
    /// 묻고 답한 것 (record): 기록기가 구독한다. 화소는 없다
    #[schemars(title = "CameraRecordMsg")]
    CameraRecord(Box<CameraRecord>),
}

/// 건강을 내는 간격 [ms]
pub const CAMERA_HEALTH_PERIOD_MS: u64 = 1000;
/// 카메라 모듈이 들고 있는 최근 장의 길이 [ms]: 가라앉은 창(0.3 s)과 찍힘 → 카메라 모듈 늦음(손목 0.28 s,
/// 0053의 새 재기 4)을 덮고 남는다
pub const CAMERA_BUFFER_MS: u64 = 2000;
/// 한 번에 묻는 장 수의 상한
pub const CAMERA_MAX_FRAMES: u32 = 10;

/// 장 묻기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FramesQuery {
    /// 이 버스 시각 [ms] 뒤에 찍힌 장. 없으면 묻는 때다. 버퍼([`CAMERA_BUFFER_MS`])보다 앞이면 버퍼의 가장 이른 장부터
    /// 답하고 머리에 `early`를 단다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub after_ms: Option<f64>,
    /// 장 수 (1 ~ [`CAMERA_MAX_FRAMES`])
    pub count: u32,
    /// 받을 흐름의 이름 (`depth`, `left`, `color`). 비면 모두
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub streams: Vec<String>,
    /// 노출 조건. 없으면 아무 장이다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exposure: Option<ExposureCondition>,
    /// 기다림 상한 [ms]. 없으면 2000 + 장 수 × 그 모드의 장 간격이다. 넘으면 낸 데까지 내고 `failed`로 끝낸다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub timeout_ms: Option<u64>,
    /// 버티기 이름: 기록에 남고, 기록 재생 원천이 이것으로 그 판의 같은 이름표 장을 낸다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tag: Option<String>,
}

/// 노출 조건 (`kind`로 가른다). 노출은 장의 메타데이터로 본다 (노출이 없는 장은 `any`만 지난다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum ExposureCondition {
    /// 아무 장
    #[schemars(title = "ExposureAny")]
    Any,
    /// 자동 노출이 가라앉은 장: 그 장까지 잇단 세 장의 노출 시간과 게인이 5 % 안
    #[schemars(title = "ExposureSettled")]
    Settled,
    /// 준 노출의 5 % 안 (게인을 주면 게인도)
    #[schemars(title = "ExposureValue")]
    Value {
        exposure_us: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        gain: Option<f64>,
    },
}

/// 장의 노출 (카메라가 장에 실은 메타데이터). 모르는 값은 없다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraExposure {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exposure_us: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gain: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_exposure: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub white_balance: Option<f64>,
}

/// 화소의 꼴 (카메라가 낸 그대로).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PixelFormat {
    /// 깊이: 화소마다 u16 (리틀 엔디언), 한 칸이 `depth_scale_m`
    Z16,
    /// 화소 둘이 4바이트 (U Y V Y): D405의 왼쪽 눈 영상
    Uyvy,
    /// 화소 둘이 4바이트 (Y U Y V): D405의 컬러
    Yuyv,
    /// 화소마다 3바이트 (B G R): 기록 재생이 낸 왼쪽 눈 영상과 컬러 (기록의 PNG를 푼 것이라 카메라 꼴이 아니다)
    Bgr8,
    /// JPEG 파일 하나
    Jpeg,
}

/// 장 묻기의 답 하나의 머리: 흐름 하나의 바이트가 뒤에 붙는다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PlaneHead {
    /// 카메라 모듈이 매긴 장 번호 (뜰 때 0부터)
    pub frame: u64,
    /// 물음의 몇째 장인가 (0부터)
    pub index: u32,
    /// 흐름 이름
    pub stream: String,
    pub format: PixelFormat,
    /// 크기 [화소]
    pub width: u32,
    pub height: u32,
    /// 뒤에 붙은 바이트 수
    pub bytes: u64,
    /// 찍은 때 [ms] (버스 시각): 깊이 장의 노출 가운데. 카메라가 알려 주지 않으면 원천이 장을 받은 때다
    pub captured_ms: f64,
    /// 찍은 때 [s] (원천의 시계: 카메라 파이의 유닉스 시각). 모르면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub captured_source_s: Option<f64>,
    /// 원천 시계를 버스 시각으로 바꾼 오차 한도 [ms]. 모르면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clock_bound_ms: Option<f64>,
    /// 이 장의 노출
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exposure: Option<CameraExposure>,
    /// 모드 (`1280x720@5+ir`)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mode: Option<String>,
    /// 깊이 한 칸 [m] (깊이 흐름만)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth_scale_m: Option<f64>,
    /// 물은 시각이 버퍼보다 앞이어서 버퍼의 가장 이른 장부터 답했다
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub early: bool,
    /// 물음의 이름표
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tag: Option<String>,
}

/// 조작: 준 것만 바꾼다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraControl {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exposure: Option<ExposureSetting>,
    /// 모드 (`1280x720@5+ir`): 카메라를 그 모드로 다시 연다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mode: Option<String>,
}

/// 노출 설정 (`kind`로 가른다). D405는 센서가 하나라 깊이, 왼쪽 눈 영상, 컬러에 같이 걸린다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum ExposureSetting {
    /// 자동 노출과 자동 화이트밸런스
    #[schemars(title = "ExposureAuto")]
    Auto,
    /// 마지막 장의 노출·게인·화이트밸런스로 고정
    #[schemars(title = "ExposureLock")]
    Lock,
    /// 준 값으로 고정 (화이트밸런스는 빼도 된다)
    #[schemars(title = "ExposureFixed")]
    Fixed {
        exposure_us: f64,
        gain: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        white_balance: Option<f64>,
    },
}

/// 조작의 답, 장을 다 내지 못한 장 묻기와 미리보기의 끝.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraReply {
    /// 받았다(`ok`), 지금 받지 않는다(`bad_state`: 장이 오지 않는다), 값이 틀렸다(`bad_value`), 그 밖(`failed`: 기다림
    /// 상한을 넘었다, 원천이 거절했다)
    pub code: ReplyCode,
    /// 안 된 까닭 (사람이 읽는 글)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
    /// 조작: 새 값이 실린 첫 장의 번호
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub first_frame: Option<u64>,
    /// 조작: 지금 노출 (그 첫 장의 노출)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exposure: Option<CameraExposure>,
    /// 조작: 지금 모드
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mode: Option<String>,
}

/// 미리보기 묻기: 장 하나.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PreviewQuery {
    /// 이 장 번호 뒤의 장. 없으면 가장 새 장이다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub after: Option<u64>,
    /// 기다림 상한 [ms]. 없으면 2000이다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub timeout_ms: Option<u64>,
}

/// JPEG 장 하나의 머리 (미리보기의 답, 영상 흘림).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PictureHead {
    /// 카메라 모듈이 매긴 장 번호 ([`PlaneHead::frame`]과 같은 번호)
    pub frame: u64,
    /// 흐름 이름 (손목 영상은 `left`, 셀은 `color`)
    pub stream: String,
    /// 찍은 때 [ms] (버스 시각)
    pub captured_ms: f64,
    /// 크기 [화소]
    pub width: u32,
    pub height: u32,
    /// 뒤에 붙은 JPEG 바이트 수
    pub bytes: u64,
    /// JPEG 품질: 카메라 모듈이 눌렀으면 그 값, 카메라가 낸 JPEG 그대로면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub quality: Option<u8>,
}

/// 카메라 모듈 정보.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraModuleInfo {
    /// 셀 안의 자리 이름 (`wrist`, `cell`): 키의 `{camera}`
    pub camera: String,
    /// 카메라 모델 ("D405")
    pub model: String,
    /// 원천
    pub source: CameraSource,
    /// 원천의 자세한 것 (파이 주소, 기록 폴더)
    pub source_detail: String,
    /// 모드 (`1280x720@5+ir`). 아직 장을 받지 않았으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mode: Option<String>,
    /// 흐름 (받은 장에서). 아직 장을 받지 않았으면 비었다
    pub streams: Vec<StreamInfo>,
    /// 흐름 사이 외부 값 (카메라의 공장 값)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub extrinsics: Vec<StreamExtrinsic>,
    /// 깊이 한 칸 [m]. 깊이 흐름이 없으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth_scale_m: Option<f64>,
    /// 마지막 장의 노출
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exposure: Option<CameraExposure>,
    /// 든 장의 길이 [ms] ([`CAMERA_BUFFER_MS`])
    pub buffer_ms: u64,
    /// 기록 설정
    pub record: RecordSetting,
    /// API 판
    pub api_version: String,
    /// 버스 정의 파일의 지문 ([`super::RobotInfo::schema_hash`]와 같다)
    pub schema_hash: String,
    /// 카메라 모듈 프로그램과 커밋
    pub module: String,
}

/// 원천의 종류.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CameraSource {
    /// 카메라 파이의 원본 (ZMQ, 0039)
    Pi,
    /// 카메라 파이의 미리보기 (WSS, 셀 카메라)
    Preview,
    /// 기록 재생 (리허설): 물음의 이름표로 그 판의 같은 이름표 장을 낸다
    Replay,
    /// 시험용 가짜 (번호가 든 장)
    Fake,
    /// 시뮬레이션의 카메라 그림
    Simulation,
}

/// 흐름 하나.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StreamInfo {
    /// 이름 (`depth`, `left`, `color`)
    pub name: String,
    pub format: PixelFormat,
    /// 크기 [화소]
    pub width: u32,
    pub height: u32,
    /// 렌즈 값 (카메라가 낸 공장 값, 이 모드의 것). 모르면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lens: Option<LensValues>,
}

/// 렌즈 값 (카메라가 낸 공장 캘리브레이션).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LensValues {
    /// 초점 거리와 주점 [화소]
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    /// 왜곡 모형 이름 (librealsense의 이름, `distortion.brown_conrady` 등)
    pub model: String,
    /// 왜곡 계수
    pub coeffs: Vec<f64>,
}

/// 흐름 사이 외부 값: `from` 흐름의 점을 `to` 흐름의 좌표로.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StreamExtrinsic {
    pub from: String,
    pub to: String,
    /// 회전 아홉 값 (열 차례, librealsense)
    pub rotation: [f64; 9],
    /// 옮김 [m]
    pub translation_m: [f64; 3],
}

/// 기록 설정.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RecordSetting {
    /// 무손실 장을 쓰는 법
    pub lossless: LosslessPolicy,
    /// 영상 흘림(video)을 낸다
    pub video: bool,
    /// 무손실 장을 쓰는 폴더 (판 폴더의 `camera/<카메라>/`). 쓰지 않으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub folder: Option<String>,
    /// 팔이 꺼졌거나 사람 확인 잠금이 걸린 동안 기록을 멈춘다 (시험과 재기에서는 끈다)
    pub pause_when_idle: bool,
}

/// 무손실 장을 쓰는 법.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LosslessPolicy {
    /// 쓰지 않는다
    Off,
    /// 물음에 답한 장만 (게임의 기본)
    Asked,
    /// 받은 장을 다 (데이터 판)
    All,
}

/// 건강.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraHealth {
    /// 최근 [`CAMERA_BUFFER_MS`] 안에 장이 왔다
    pub receiving: bool,
    /// 받은 장 수
    pub received: u64,
    /// 빠진 장 (원천 → 카메라 모듈, 카메라 → 원천)
    pub missed: u64,
    /// 마지막 장의 찍힘 → 카메라 모듈 늦음 [ms]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub latency_ms: Option<f64>,
    /// 원천 시계를 버스 시각으로 바꾼 오차 한도 [ms]
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clock_bound_ms: Option<f64>,
    /// 버퍼의 장 수
    pub buffered: u32,
    /// 기록 상태
    pub record: RecordState,
}

/// 기록 상태 ("기록 중"은 화면이 이것으로 보인다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RecordState {
    /// 지금 쓴다 (기록 설정이 켜져 있고 멈춤 조건이 아니다)
    pub writing: bool,
    /// 멈춘 까닭 (팔이 꺼졌다, 사람 확인 잠금, 로봇 상태를 모른다). 쓰거나 기록이 꺼져 있으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub paused: Option<String>,
    /// 쓴 무손실 장
    pub saved: u64,
    /// 쓰기가 못 따라가 버린 무손실 장
    pub dropped: u64,
    /// 흘린 영상 장
    pub video: u64,
}

/// 묻고 답한 것 (기록): 물음과 낸 답의 머리.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraRecord {
    /// 물은 키
    pub key: String,
    /// 물은 것
    pub request: BusEnvelope<ToCameraModule>,
    /// 낸 장의 머리 (장 묻기, 미리보기)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub planes: Vec<PlaneHead>,
    /// 낸 JPEG의 머리 (미리보기)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub picture: Option<PictureHead>,
    /// 끝의 답 (조작, 다 내지 못한 물음)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reply: Option<CameraReply>,
    /// 답을 마친 때 [ms] (버스 시각)
    pub reply_t: u64,
}
