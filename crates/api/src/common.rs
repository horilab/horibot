//! 두 쪽이 같이 쓰는 타입.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// 자세: 베이스 좌표계에서 본 자리와 방향.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Pose {
    /// 자리 [mm]
    pub xyz_mm: [f64; 3],
    /// 방향: 단위 사원수 (x, y, z, w)
    pub quat_xyzw: [f64; 4],
}

/// 손님 종류. 게임패드와 순서 파일은 컨트롤러 안의 손님이다 (0023의 9).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ClientKind {
    /// 펜던트 화면 (폰, PC 브라우저)
    Pendant,
    /// 게임패드 (컨트롤러 파이에 꽂는다)
    Gamepad,
    /// 로봇 모듈: 응용은 이 모듈에 버스로 붙는다 (0046)
    RobotModule,
    /// 순서 파일
    Script,
    /// 명령 줄 도구
    Tool,
    /// 시험
    Test,
}

/// 손님 하나: 조종권 주인이나 명령을 보낸 쪽.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Client {
    pub kind: ClientKind,
    /// 사람이 읽는 이름 (인사에서 준 이름)
    pub name: String,
    /// 연결 번호. 컨트롤러 안의 손님(게임패드, 순서 파일)은 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub session: Option<u64>,
}

/// 명령 하나를 가리킨다: 보낸 연결과 그 명령의 번호 (이벤트가 어느 손님의 어느 명령인지 알린다).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CommandRef {
    /// 연결 번호 (인사의 답에 온다)
    pub session: u64,
    /// 명령 번호 (봉투의 `id`)
    pub id: u64,
}

/// 모드 (0023의 3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    /// 수동: 펜던트로 누르는 동안만 움직이고 속도 상한이 있다. 켤 때와 보호 정지 뒤에는 수동이다
    Manual,
    /// 자동: 응용과 프로그램
    Auto,
}

/// 좌표계.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Frame {
    /// 베이스 좌표계
    Base,
    /// 도구 좌표계 (끝점)
    Tool,
}

/// 조그 종류 (0043).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum JogKind {
    /// 관절마다
    Joint,
    /// 끝점을 곧게 옮기고 돌린다
    Cartesian,
}

/// 직교 조그의 기준 (0043).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum JogFrame {
    /// 사람이 선 자리에서 본 방향 (설치 설정의 `[operator]`)
    Base,
    /// 도구의 축
    Tool,
}

/// 조그 모드 (0043).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum JogMode {
    /// 이동 (연속 조그): 미는 동안 빠르기 단대로 간다
    Move,
    /// 정밀 (걸음 조그): 한 번 밀 때마다 걸음 단만큼 가서 선다
    Step,
}

/// 이동의 빠르기 단. 값은 로봇 설정의 `[jog] speeds`다.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum JogSpeed {
    Slow,
    Normal,
    Fast,
}

/// 정밀의 걸음 단. 값은 로봇 설정의 `[jog] steps`다.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum StepSize {
    Small,
    Medium,
    Large,
}

/// 정밀하게 서는 자세의 버팀 토크가 든 띠 (0049의 운용 규칙): 게임은 이 자세를 피해 다른 자세를 고를 수 있다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TorqueBand {
    /// 관절 (J3은 헌팅, J2는 위로·아래로 다르게 선다)
    pub joint: u8,
    /// 그 자세의 버팀 토크 [mN·m] (설계 무게 모형과 든 짐)
    pub torque_mnm: f64,
    /// 띠 [mN·m]: 이 사이다
    pub band_mnm: [f64; 2],
    /// 사람이 읽는 글
    pub detail: String,
}

/// 응용 자세 넣기·고치기 (docs/decisions/0050-application-path.md의 6).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PoseSet {
    /// 이름: `<응용>/<자세>` (예: `jenga/대기`, `jenga/쌓기/05/+1`). 응용 이름은 `/`를 쓰지 않으므로(소문자, 숫자,
    /// `-`, `_`) 첫 `/` 앞이 응용이고, 자세는 `/`로 나눈 여러 마디여도 된다. 빈 마디(앞뒤의 `/`, `//`)와 앞뒤가
    /// 빈칸인 마디는 받지 않는다. 128자까지
    pub name: String,
    /// 관절 각 [°] (관절 각 보정이 든 실제 관절 각). 없으면 지금 자세 (토크가 켜졌으면 실행 루프의 목표, 꺼졌으면
    /// 서보가 읽은 각)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub q_deg: Option<[f64; 6]>,
}

/// 자세 이름 하나.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PoseName {
    /// 이름: 응용 자세는 `<응용>/<자세>` (첫 `/` 앞이 응용, 자세는 여러 마디여도 된다)
    pub name: String,
}

/// 자세 목록 묻기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PoseList {
    /// 이 응용의 자세만. 없으면 공통 자세와 모든 응용 자세
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub app: Option<String>,
}

/// 이름 붙은 자세 하나.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NamedPose {
    /// 이름: 공통 자세는 `rest`처럼, 응용 자세는 `<응용>/<자세>`
    pub name: String,
    /// 관절 각 [°]
    pub q_deg: [f64; 6],
    /// 공통 자세(로봇 설정과 설치 설정)라 읽기만 한다
    pub common: bool,
    /// 넣거나 고친 쪽 (사람이 읽는 이름). 공통 자세는 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub by: Option<String>,
    /// 넣거나 고친 때 [ms] (유닉스 시각). 공통 자세는 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub at_ms: Option<u64>,
    /// 넣을 때의 관절 각 보정 지문. 공통 자세는 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration_hash: Option<String>,
}

/// 사람 확인 잠금 걸기 (docs/decisions/0050-application-path.md의 7). 컨트롤러 API와 버스가 같이 쓴다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Lock {
    /// 거는 까닭 (사람이 읽는 글: "사람 차례", "블록 채우기"). 펜던트와 화면에 보인다
    pub reason: String,
}

/// 사람 확인 (0050의 7): 버스의 사람 확인 키에 실리고, 로봇 모듈이 컨트롤러에 그대로 넘긴다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Confirm {
    /// 사람이 누른 곳 (사람이 읽는 이름: "젠가 화면"). 기록과 잠금이 풀린 이벤트에 남는다
    pub by: String,
}

/// 든 짐 (0050의 8): 손가락이 쥔 물건의 무게와 무게 중심. 관절 각 보정의 버팀 토크(처짐을 메우는 몫)와 정밀하게
/// 서는 자세의 토크 띠에 든다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Payload {
    /// 무게 [g]: 0보다 크고 팔의 설계 가반하중(100 g, 설계 코드 `studies/skeleton.py`의 `PAYLOAD`) 이하
    pub mass_g: f64,
    /// 무게 중심 [mm]: 링크 6 좌표계(J6 플랜지)에서 본 자리. 500 mm 안
    pub center_mm: [f64; 3],
}

/// 지킴이 (docs/decisions/0050-application-path.md의 9): 지킴이 있는 직선이 가는 동안 이 기준을 넘으면 같은 길에서
/// 감속해 선다. 기준은 적어도 하나 준다. 밀기, 빼기, 홈에 넣기, 놓을 때 닿을 때까지 내려가기에 쓴다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Guard {
    /// 팔 관절 하나라도 부하가 직선을 시작할 때보다 이만큼 [%] 넘게 바뀌면(어느 쪽이든) 선다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub load_change_percent: Option<f64>,
    /// 팔 관절 하나라도 목표보다 이만큼 [°] 넘게 뒤처지면 선다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lag_deg: Option<f64>,
    /// 선 뒤에 할 일
    pub then: GuardThen,
}

/// 지킴이에 걸려 선 뒤에 할 일.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum GuardThen {
    /// 선 자리에서 버틴다. 처짐 보정은 멈춘다: 더 밀지 않는다
    #[schemars(title = "GuardHold")]
    Hold,
    /// 들어온 길로 이만큼 물러나 선다
    #[schemars(title = "GuardRetreat")]
    Retreat {
        /// 물러날 거리 [mm]
        distance_mm: f64,
    },
}

/// 지킴이에 걸려 선 까닭: 끝 이벤트에 싣는다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GuardTrip {
    pub cause: GuardCause,
    /// 기준을 넘은 관절 (1 ~ 6)
    pub joint: u8,
    /// 넘은 값: 부하면 [%], 뒤처짐이면 [°]
    pub value: f64,
    /// 그 기준: 단위는 값과 같다
    pub limit: f64,
    /// 직선을 시작한 자리에서 지킴이에 걸린 자리까지 끝점이 간 거리 [mm]
    pub traveled_mm: f64,
}

/// 지킴이의 기준 종류.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum GuardCause {
    /// 부하가 바뀌었다
    Load,
    /// 목표보다 뒤처졌다
    Lag,
}
