//! horibot API의 메시지 타입: 손님(펜던트 화면, 로봇 모듈, 명령 줄 도구, 시험)과 컨트롤러가 WSS로 주고받는 명령,
//! 답, 상태, 이벤트 (docs/decisions/0023-robot-controller.md의 2, 0044의 2, 0046의 5).
//!
//! 정의의 원본은 이 크레이트다. 정의 파일(`schema/horibot-api.json`)과 Python 타입(`horibot_bus.api`)은 여기서
//! 뽑는다 (`uv run tools/api_types.py`). 정의 파일이 이 타입과 같은지와 예 메시지(`schema/examples/`)를 읽고 다시
//! 쓰는지는 `tests/schema.rs`가, Python 쪽은 `packages/bus/tests/`가 본다. TypeScript 타입은 펜던트 화면을 만들 때
//! 같은 정의 파일에서 뽑는다. 쓰는 설정은 0046의 11 재기 5 결과다.
//!
//! - 메시지는 JSON 봉투 `{type, id, seq, t, body}`다 ([`Envelope`]). `type`이 `body`의 모양을 정하고, 내용이 없는
//!   메시지에는 `body`가 없다. 없어도 되는 칸은 값이 없으면 쓰지 않는다.
//! - 손님이 보내는 것은 [`ToController`], 컨트롤러가 보내는 것은 [`FromController`]다. 카메라 파이와 화면이
//!   미리보기로 주고받는 것은 [`FromCamera`]와 [`ToCamera`]다 (같은 봉투, `camera` 모듈).
//! - 단위는 이름 끝에 붙인다: 각 `_deg` [°], 길이 `_mm`, 빠르기 `_mm_s`, 몫 `_percent`, 온도 `_c`, 전압 `_v`.
//!   자세는 베이스 좌표계의 자리 [mm]와 방향(단위 사원수 x, y, z, w)이다 ([`Pose`]). 관절은 늘 J1 ~ J6 차례다.
//! - 판([`API_VERSION`])은 둘째 자리까지다 (0046의 9). 더하기만 하면 뒷자리, 지우거나 이름을 바꾸면 앞자리를
//!   올린다. 앞자리가 0인 동안은 컨트롤러 서비스를 만드는 중이라 뒷자리만 올리며 바꾼다. 응용 길의 첫 묶음을 낼 때
//!   1.0으로 올린다 (0050의 14).
//! - 응용 모듈과 로봇 모듈이 Zenoh로 주고받는 버스 메시지는 [`bus`]다. 정의 파일은 따로(`schema/horibot-bus.json`,
//!   [`bus_schema`])이고 판은 같다.

use schemars::generate::SchemaSettings;
use schemars::transform::{Transform, transform_subschemas};
use schemars::{JsonSchema, Schema};
use serde::{Deserialize, Serialize};

pub mod bus;
mod camera;
mod command;
mod common;
mod report;

pub use camera::*;
pub use command::*;
pub use common::*;
pub use report::*;

/// API 판. 정의 파일의 `x-api-version`과 인사([`Hello`], [`Answer::Welcome`])에 실린다.
pub const API_VERSION: &str = "0.26";

/// 두 판이 같이 쓸 수 있는가: 앞자리가 같아야 한다. 앞자리가 0인 동안은 뒷자리를 올리며 바꾸므로(0046의 9)
/// 뒷자리까지 같아야 한다. 판의 꼴이 틀리면 쓸 수 없다.
pub fn compatible(a: &str, b: &str) -> bool {
    let parse = |text: &str| -> Option<(u32, u32)> {
        let (major, minor) = text.split_once('.')?;
        Some((major.parse().ok()?, minor.parse().ok()?))
    };
    match (parse(a), parse(b)) {
        (Some((major_a, minor_a)), Some((major_b, minor_b))) => {
            major_a == major_b && (major_a > 0 || minor_a == minor_b)
        }
        _ => false,
    }
}

/// 봉투: 모든 메시지의 겉 (0023의 4).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[schemars(rename = "{M}Envelope")]
pub struct Envelope<M> {
    /// 명령의 번호 (손님이 연결마다 매긴다). 번호를 준 명령에만 답하고, 답은 같은 번호로 온다. 이동과 그리퍼
    /// 명령은 번호가 있어야 받는다: 끝난 것을 이벤트로 이 번호와 같이 알린다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub id: Option<u64>,
    /// 보내는 쪽이 연결마다 0부터 하나씩 매기는 차례 번호. 건너뛴 수로 빠진 메시지를 안다 (상태는 밀리면 묵은
    /// 것을 버린다)
    pub seq: u64,
    /// 보낸 때 [ms]. 보내는 쪽의 시계다: 컨트롤러는 실물에서 유닉스 시각, 시뮬레이션에서 시뮬레이션 시각. 상태는 그
    /// 값을 읽은 박자의 때다
    pub t: u64,
    /// 메시지 종류(`type`)와 내용(`body`)
    #[serde(flatten)]
    pub msg: M,
}

/// 어느 쪽 메시지든 (기록을 읽을 때 쓴다): 손님과 컨트롤러, 카메라 파이와 화면. 정의 파일의 뿌리다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
#[schemars(title = "Message", extend("discriminator" = {"propertyName": "type"}))]
pub enum Message {
    ToController(Envelope<ToController>),
    FromController(Envelope<FromController>),
    FromCamera(Envelope<FromCamera>),
    ToCamera(Envelope<ToCamera>),
}

/// 갈래 이름(`const`)에 같은 값의 `default`를 더한다: 뽑은 Python 타입에서 갈래 이름을 따로 주지 않아도 된다
/// (0046의 11 재기 5 결과).
#[derive(Clone)]
struct ConstDefault;

impl Transform for ConstDefault {
    fn transform(&mut self, schema: &mut Schema) {
        if let Some(value) = schema.get("const").cloned() {
            schema.insert("default".into(), value);
        }
        transform_subschemas(self, schema);
    }
}

/// 정의 파일 (JSON Schema 2020-12): 두 쪽의 봉투와 그 안의 모든 타입, 그리고 `x-api-version`.
pub fn schema() -> serde_json::Value {
    let generator = SchemaSettings::draft2020_12()
        .with_transform(ConstDefault)
        .into_generator();
    let mut root = generator.into_root_schema_for::<Message>();
    root.insert("x-api-version".into(), API_VERSION.into());
    root.to_value()
}

/// 버스 정의 파일 (JSON Schema 2020-12, 0050): 버스의 두 쪽 봉투와 그 안의 모든 타입. 판(`x-api-version`), 키 표
/// (`x-bus-keys`), 임대와 셀 시계의 시간 값, 카메라와 캘리브레이션의 한계 값도 싣는다: Python 쪽(`horibot_bus.bus`)이
/// 같은 값을 쓴다.
pub fn bus_schema() -> serde_json::Value {
    let generator = SchemaSettings::draft2020_12()
        .with_transform(ConstDefault)
        .into_generator();
    let mut root = generator.into_root_schema_for::<bus::BusMessage>();
    root.insert("x-api-version".into(), API_VERSION.into());
    let keys: serde_json::Map<String, serde_json::Value> = bus::keys::ALL
        .iter()
        .map(|(name, pattern)| ((*name).to_owned(), (*pattern).into()))
        .collect();
    root.insert("x-bus-keys".into(), keys.into());
    root.insert("x-lease-period-ms".into(), bus::LEASE_PERIOD_MS.into());
    root.insert("x-lease-timeout-ms".into(), bus::LEASE_TIMEOUT_MS.into());
    root.insert("x-clock-period-ms".into(), bus::CLOCK_PERIOD_MS.into());
    root.insert(
        "x-camera-health-period-ms".into(),
        bus::camera::CAMERA_HEALTH_PERIOD_MS.into(),
    );
    root.insert(
        "x-camera-buffer-ms".into(),
        bus::camera::CAMERA_BUFFER_MS.into(),
    );
    root.insert(
        "x-camera-max-frames".into(),
        bus::camera::CAMERA_MAX_FRAMES.into(),
    );
    root.insert(
        "x-same-pose-deg".into(),
        bus::calibration::SAME_POSE_DEG.into(),
    );
    root.insert(
        "x-table-fix-max-tilt-deg".into(),
        bus::calibration::TABLE_FIX_MAX_TILT_DEG.into(),
    );
    root.insert(
        "x-table-fix-max-dz-mm".into(),
        bus::calibration::TABLE_FIX_MAX_DZ_MM.into(),
    );
    root.to_value()
}
