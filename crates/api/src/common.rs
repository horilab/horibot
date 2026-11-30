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
