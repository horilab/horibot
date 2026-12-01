//! 카메라: 화면이 볼 카메라 목록(인사)과, 카메라 파이 ↔ 화면의 미리보기 (0048의 5, 0039, 0044의 5).
//!
//! 카메라 파이가 HTTPS(443)의 `/preview`에서 웹소켓으로 미리보기를 직접 낸다. 영상은 컨트롤러 파이를 거치지 않는다.
//!
//! - 장은 바이너리 메시지 하나다: [머리 길이 4바이트 (빅 엔디언)][머리: 봉투 JSON, `camera_frame`][JPEG]. 봉투의
//!   `seq`가 장 번호(연결마다 0부터), `t`가 보낸 때(카메라 파이 시계)다.
//! - 카메라 상태(`camera_status`)는 텍스트 메시지다: 붙자마자 한 번, 바뀔 때마다 온다.
//! - 화면은 장을 그릴 때마다 `camera_drawn`(텍스트)을 보낸다. 카메라 파이는 아직 그려지지 않은 장이
//!   [`PREVIEW_IN_FLIGHT`]보다 적을 때만 그때의 가장 새 장을 보낸다: 느린 망에서 장이 쌓여 늦어지지 않는다.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// 아직 그려지지 않았는데 보낸 장의 상한 (0048의 5, 가정)
pub const PREVIEW_IN_FLIGHT: u32 = 2;

/// 화면이 볼 카메라 하나 (설치 설정, 인사의 답에 실린다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraInfo {
    /// 화면에 보일 이름 ("손목", "셀")
    pub name: String,
    /// 단 자리
    pub kind: CameraKind,
    /// 미리보기를 내는 카메라 파이의 이름 (`hori2`): 화면은 제 주소의 앞 이름만 바꿔 `wss://<host>.<같은 뒤>/preview`로
    /// 붙는다
    pub host: String,
    /// 미리보기 주소를 따로 줄 때 (시험, 개발): 있으면 `host`보다 먼저 쓴다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub url: Option<String>,
}

/// 카메라를 단 자리.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CameraKind {
    /// 손목 (D405, 손끝을 본다)
    Wrist,
    /// 셀 전체를 비추는 카메라 (보기만, 움직임의 조건이 아니다)
    Cell,
}

/// 카메라 파이가 화면에 보내는 메시지 종류와 내용.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", content = "body", rename_all = "snake_case")]
#[schemars(extend("discriminator" = {"propertyName": "type"}))]
pub enum FromCamera {
    /// 장 하나의 머리: 바이너리 메시지에서 JPEG 앞에 온다
    #[schemars(title = "CameraFrameMsg")]
    CameraFrame(CameraFrame),
    /// 카메라 상태
    #[schemars(title = "CameraStatusMsg")]
    CameraStatus(CameraStatus),
}

/// 장 하나의 머리.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraFrame {
    /// 찍은 때 [ms]: 카메라 파이 시계의 유닉스 시각. 카메라가 알려 주면 노출 가운데, 아니면 파이가 장을 받은 때다.
    /// 화면은 컨트롤러 시계로 어림한 지금에서 빼서 늦음을 보인다 (두 파이 시계가 맞아야 한다, 0044의 5)
    pub captured_ms: f64,
    /// 그림 크기 [화소]
    pub width: u32,
    pub height: u32,
}

/// 카메라 상태.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraStatus {
    /// 카메라 모델 ("D405", "U20CAM-720P")
    pub camera: String,
    /// 장을 내는 중이다 (카메라를 열었고 장이 온다)
    pub streaming: bool,
    /// 사람이 읽는 글 (카메라를 열지 못했다, 다시 여는 중 등)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
}

/// 화면이 카메라 파이에 보내는 메시지 종류와 내용.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", content = "body", rename_all = "snake_case")]
#[schemars(extend("discriminator" = {"propertyName": "type"}))]
pub enum ToCamera {
    /// 장을 그렸다
    #[schemars(title = "CameraDrawnMsg")]
    CameraDrawn(CameraDrawn),
}

/// 그린 장.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraDrawn {
    /// 그린 장의 번호 (그 장 봉투의 `seq`)
    pub frame: u64,
}
