//! 컨트롤러 → 손님: 답, 상태, 이벤트 (0023의 2).

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use crate::camera::CameraInfo;
use crate::common::{
    Client, CommandRef, GuardTrip, JogFrame, JogKind, JogMode, JogSpeed, Mode, NamedPose, Payload,
    Pose, StepSize, TorqueBand,
};

/// 컨트롤러가 보내는 메시지 종류와 내용.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", content = "body", rename_all = "snake_case")]
#[schemars(extend("discriminator" = {"propertyName": "type"}))]
pub enum FromController {
    /// 명령의 답: 봉투의 `id`가 명령의 번호다
    #[schemars(title = "ReplyMsg")]
    Reply(Reply),
    /// 상태: 고른 주기로 민다. 밀리면 묵은 것을 버리고 가장 새것만 보낸다
    #[schemars(title = "StateMsg")]
    State(Box<State>),
    /// 이벤트: 생기면 바로 민다
    #[schemars(title = "EventMsg")]
    Event(Event),
}

/// 명령의 답.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Reply {
    pub code: ReplyCode,
    /// 안 된 까닭 (사람이 읽는 글)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
    /// 결과가 있는 명령의 결과
    // 드물게 오고 커서 상자에 둔다: 답이 이벤트보다 크게 커지지 않게 (clippy::large_enum_variant)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub result: Option<Box<Answer>>,
}

/// 답의 갈래 (0023의 2: 성공, 조종권 없음, 상태가 맞지 않음, 값이 틀림, 그 밖에 갈 수 없음을 더했다).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ReplyCode {
    /// 받았다. 이동과 그리퍼 명령은 줄에 세웠다는 뜻이고, 끝나면 이벤트가 온다
    Ok,
    /// 조종권이 없다
    NoControl,
    /// 지금 상태에서는 받지 않는다 (토크 꺼짐, 보호 정지, 고장, 수동 모드, 줄이 참 등)
    BadState,
    /// 값이 틀렸다 (범위, 없는 이름, 번호 없는 이동)
    BadValue,
    /// 갈 수 없다: 관절 한계, IK 해 없음, 부딪힘 검사(로봇 자신과 책상·벽). 어디서 막혔는지는 `detail`에 쓴다
    Blocked,
    /// 사람 확인 잠금이 걸려 있다 (0050의 7): 응용 쪽의 움직임은 사람 쪽 신호로 풀린 뒤에 받는다 (잠금 풀림 이벤트)
    Locked,
    /// 그 밖
    Failed,
}

/// 명령의 결과 (`kind`로 가른다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum Answer {
    /// 인사의 답
    #[schemars(title = "Welcome")]
    Welcome {
        /// 컨트롤러가 쓰는 API 판
        api_version: String,
        /// 이 연결의 번호 (이벤트와 조종권 주인에 보인다)
        session: u64,
        /// 셀 안에서 이 로봇을 부르는 이름 (설치 설정). 버스 키에도 쓴다 (0046의 2의 셀)
        robot: String,
        /// 단 도구의 이름 (설치 설정)
        tool: String,
        /// 컨트롤러 프로그램과 커밋 (기록에 남긴다)
        controller: String,
        /// 서보 자리에 붙은 것
        backend: Backend,
        /// 로봇 모델(설계 값, 보정 결과, 단 도구)의 지문: 관절 원점, 플랜지, 도구 끝점 [m]을 JSON 배열로 쓴 글의
        /// SHA-256 앞 8자리. 상태의 링크 자리와 끝점은 이 모델로 계산한다
        kinematics_hash: String,
        /// 부딪힘 검사 형상의 지문: `data/collision/`의 파일(자리와 내용, 줄바꿈은 LF)의 SHA-256 앞 8자리
        collision_hash: String,
        /// 설치 설정의 지문: 줄바꿈을 LF로 맞춘 글의 SHA-256 앞 8자리 (0047의 7)
        installation_hash: String,
        /// 관절 각 보정의 지문 (0049의 5): 보정 결과 파일과 무게 모형의 지문. 보정을 껐으면 `none`
        calibration_hash: String,
        /// 셀 좌표계에서 본 베이스 자세 (설치 설정의 `[base]`): 셀 좌표계의 자세를 이 컨트롤러의 베이스 좌표계로
        /// 바꾼다 (0050의 3)
        base: Pose,
        /// 이름 붙은 자세: 로봇 설정의 공통 자세(`rest`, `rest_above`, `home`), 설치 설정에 준비 자세가 있으면
        /// `ready`. 응용 자세는 바뀌므로 자세 목록으로 묻고 응용 자세 바뀜 이벤트로 안다
        poses: Vec<String>,
        /// 한계와 단의 값: 화면이 색과 조그 단의 값을 그린다 (로봇 설정, 0048의 8)
        limits: Box<Limits>,
        /// 3D에 그릴 로봇과 설치의 생김새: 관절 축, 직교 조그의 쪽, 안전 평면 (0048의 5)
        geometry: Box<Geometry>,
        /// 화면이 볼 카메라 (설치 설정, 0048의 5): 카메라 파이가 미리보기를 직접 낸다 (0044의 5)
        cameras: Vec<CameraInfo>,
    },
    /// 계획만 받기의 답
    #[schemars(title = "PlanResult")]
    Plan {
        /// 계획 번호: 계획 실행에 준다. 시작 자세를 준 계획은 들지 않아 0이다 (실행할 수 없다)
        plan: u64,
        /// 계획한 출발 자세 [°]
        start_deg: [f64; 6],
        /// 서는 자세 [°]: 경유 자세와 끝 자세 (정밀하게 서기면 다가가는 자리가 든다. 직선 이동은 끝 자세만)
        waypoints_deg: Vec<[f64; 6]>,
        /// 길을 관절 공간의 곧은 토막으로 나눈 자세 [°]: 출발 자세부터 끝 자세까지. 이웃한 둘 사이를 곧게 보면 길을
        /// 다 본다 (관절 이동은 다리 끝, 직선 이동은 관절이 2°쯤 갈 때마다). 로봇 모듈이 장면의 물체와 견준다
        path_deg: Vec<[f64; 6]>,
        /// 길의 시간 [s] (속도 비율 100%에서)
        duration_s: f64,
        /// 로봇 자신·책상·벽에서 길에 가장 가까웠던 것 (사람이 읽는 글)
        nearest: String,
        /// 정밀하게 서는 끝 자세의 버팀 토크가 든 띠 (없으면 빈 목록)
        bands: Vec<TorqueBand>,
    },
    /// 로봇 모델 받기의 답
    #[schemars(title = "RobotModel")]
    RobotModel {
        /// 로봇 모델 파일의 값 (`crates/collision`의 `RobotFile`: 기구학과 지문, 관절 한계, 관절마다 이동 한계,
        /// 이름 붙은 자세, 부딪힘 검사의 기준, 관절 각 보정). 길이는 m, 각은 rad, 여유와 평면은 mm다. 모양은 그 파일이 정하고
        /// 기구학 지문(`kinematics_hash`)으로 인사의 값과 견준다
        model: serde_json::Map<String, serde_json::Value>,
    },
    /// 자세 목록의 답, 응용 자세 넣기의 답 (둔 자세 하나)
    #[schemars(title = "PosesResult")]
    Poses {
        /// 이름 차례
        poses: Vec<NamedPose>,
    },
}

/// 3D에 그릴 로봇과 설치의 생김새 (0048의 5): 화면은 기구학을 계산하지 않고, 상태의 링크 자리에 이 값을 얹어
/// 그린다 (0044의 4).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Geometry {
    /// 관절 J1 ~ J6의 축: 그 관절이 돌리는 링크(J1이면 링크 1)의 좌표계에서 본 단위 벡터. 링크는 제 원점(상태의
    /// 링크 자리)을 지나는 이 축 둘레로 돌고, 관절 각이 커지는 쪽이 오른손 법칙의 쪽이다
    pub joint_axes: [[f64; 3]; 6],
    /// 직교 조그의 베이스 기준 쪽: 오른쪽, 멀리, 위의 단위 벡터 (베이스 좌표계). 사람이 서는 쪽(설치 설정)에서
    /// 나온다: 사람은 멀리의 반대쪽에 서서 멀리를 본다. 조그의 축 1 ~ 3은 이 쪽으로 옮기고, 축 4 ~ 6은 이 축 둘레로
    /// 끝점을 둔 채 돌린다. 도구 기준은 상태의 조그(`tool_axes`)에 있다
    pub jog_base_axes: [[f64; 3]; 3],
    /// 안전 평면 (설치 설정): 3D에 보이기만 한다
    pub planes: Vec<SafetyPlane>,
}

/// 안전 평면 하나 (베이스 좌표계): 팔과 도구는 `normal · x ≥ offset_mm` 쪽에 있다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SafetyPlane {
    /// 이름 ("책상", "벽")
    pub name: String,
    /// 팔이 있는 쪽을 보는 단위 벡터
    pub normal: [f64; 3],
    /// [mm]
    pub offset_mm: f64,
}

/// 한계와 단의 값 (로봇 설정): 화면이 온도와 전압의 색, 조그 단 옆의 값, 그리퍼 폭 막대를 그린다 (0048의 4).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Limits {
    /// 서보 온도가 이 이상이면 알린다 [°C]
    pub temp_warn_c: f64,
    /// 서보 온도가 이 이상이면 서서 식힌다 [°C] (보호 정지)
    pub temp_rest_c: f64,
    /// 서보 전압이 이보다 낮으면 알린다 [V]
    pub voltage_warn_v: f64,
    /// 이동(연속 조그)의 빠르기 단마다 값
    pub jog_speeds: JogSpeeds,
    /// 정밀(걸음 조그)의 걸음 단마다 값
    pub jog_steps: JogSteps,
    /// 그리퍼를 다 벌린 열림 폭 [mm] (닫으면 0). 그리퍼가 없는 도구면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper_max_width_mm: Option<f64>,
}

/// 이동의 빠르기 단마다 값 (이름은 [`JogSpeed`]와 같다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct JogSpeeds {
    pub slow: SpeedLevel,
    pub normal: SpeedLevel,
    pub fast: SpeedLevel,
}

/// 이동의 빠르기 단 하나.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SpeedLevel {
    /// 직교 조그의 옮기기 [mm/s]
    pub linear_mm_s: f64,
    /// 직교 조그의 돌리기 [°/s]
    pub rotation_deg_s: f64,
    /// 관절 조그 [°/s]
    pub joint_deg_s: f64,
}

/// 정밀의 걸음 단마다 값 (이름은 [`StepSize`]와 같다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct JogSteps {
    pub small: StepLevel,
    pub medium: StepLevel,
    pub large: StepLevel,
}

/// 정밀의 걸음 단 하나: 한 걸음의 크기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StepLevel {
    /// 직교 조그의 옮기기 [mm]
    pub linear_mm: f64,
    /// 직교 조그의 돌리기 [°]
    pub rotation_deg: f64,
    /// 관절 조그 [°]
    pub joint_deg: f64,
}

/// 서보 자리에 붙은 것 (0033).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Backend {
    /// 실물 서보
    Real,
    /// 시뮬레이션 서버
    Sim,
}

/// 팔 상태.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct State {
    /// 켜고 끄는 흐름의 자리
    pub phase: Phase,
    /// 안전 상태
    pub safety: Safety,
    /// 움직임
    pub motion: Motion,
    pub mode: Mode,
    /// 조종권을 쥔 손님. 아무도 쥐지 않았으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub control: Option<Client>,
    /// 허용을 쥔 쪽: 조종권을 쥔 손님이 허용을 누르고 있으면(게임패드는 LT) 그 손님이다 (0048의 2)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub enable: Option<Client>,
    /// 속도 비율 [%]
    pub speed_percent: f64,
    /// 지금 도는 명령 (이동, 그리퍼)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub running: Option<CommandRef>,
    /// 줄에서 기다리는 명령 수
    pub queued: u32,
    /// 관절 각 [°]: 토크가 켜진 동안은 서보가 읽은 각에 관절 각 보정(0049의 5)을 넣은 실제 관절 각이고, 꺼졌을
    /// 때는 서보가 읽은 각 그대로다 (보정 전). 카메라 자세를 셈할 때 보정을 다시 넣지 않는다. 읽지 못한 관절은
    /// null이다 (서보 전원이 꺼졌을 때 등)
    pub q_deg: [Option<f64>; 6],
    /// 관절 목표 [°]: 실행 루프가 따르는 값. 토크가 꺼져 있으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_deg: Option<[f64; 6]>,
    /// 서보 부하 [%]: 부호가 있다. 읽지 못한 서보는 null이다 (아래 셋도 같다)
    pub load_percent: [Option<f64>; 6],
    /// 서보 온도 [°C]: 컨트롤러가 판단에 쓰는 값이다 (최근에 읽은 값의 가운데 값, 0032의 온도. 서보 온도는 한두
    /// 번씩 튀어 읽힌다). 읽은 값 그대로는 기록에 남는다
    pub temp_c: [Option<i32>; 6],
    /// 서보 전압 [V]
    pub voltage_v: [Option<f64>; 6],
    /// 서보 오류 비트 (서보의 상태 칸, 0이면 없다)
    pub servo_errors: [Option<u8>; 6],
    /// 열: 서보 온도로 본 팔의 상태와 가장 뜨거운 관절 (0032의 온도)
    pub heat: Heat,
    /// 끝점 자세 (단 도구의 끝점). 여섯 관절을 다 읽었을 때만 있다 (링크와 플랜지도 같다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tcp: Option<Pose>,
    /// J1 ~ J6 링크 좌표계의 자세 (보정이 든 로봇 모델로 계산한다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub links: Option<[Pose; 6]>,
    /// 플랜지 자세
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flange: Option<Pose>,
    /// 그리퍼. 없으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper: Option<GripperState>,
    /// 조그 상태
    pub jog: JogStatus,
    /// 단 도구의 이름 (설치 설정)
    pub tool: String,
    /// 까닭: 팔이 섰거나, 받지 않았거나, 기다리는 까닭 (0048의 3의 까닭 카드). 없으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<Reason>,
    /// 링크 자리와 끝점을 계산한 로봇 모델의 지문 (인사의 답과 같다)
    pub kinematics_hash: String,
    /// 기록: 남기는지, 남은 공간, 올리기 (0048의 8)
    pub records: RecordsStatus,
    /// 살필 것: 켰을 때 꺼짐 화면이 한 줄씩 보인다 (0048의 6). 없으면 빈 목록이다
    pub notices: Vec<Notice>,
    /// 사람 확인 잠금 (0046의 8, 0050의 7): 걸려 있을 때만 있다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lock: Option<LockState>,
    /// 든 짐 (0050의 8): 알린 것이 있을 때만 있다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub payload: Option<Payload>,
}

/// 사람 확인 잠금 (0050의 7): 걸려 있으면 응용 쪽의 이동, 계획, 그리퍼, 일어나기와 쉬러 가기, 이어서를 받지 않는다
/// (답 `locked`). 팔은 토크를 켠 채 버틴다. 사람 쪽 신호(게임패드 A 1초, 펜던트의 확인, 버스의 사람 확인 키)로만
/// 풀린다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LockState {
    /// 건 까닭 (사람이 읽는 글: 사람 차례, 블록 채우기, 사람이 끼어들었다)
    pub reason: String,
    /// 건 쪽 (사람이 읽는 이름: 응용 모듈, 또는 조종권을 가져간 사람 쪽 손님)
    pub by: String,
    /// 건 때 [ms]: 봉투의 `t`와 같은 시계
    pub since_ms: u64,
}

/// 열 (0032의 온도): 서보의 판단 온도(상태의 `temp_c`)를 기준(인사의 `limits`)에 댄 것.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Heat {
    pub state: HeatState,
    /// 가장 뜨거운 관절의 번호 (1 ~ 6, 그리퍼는 7). 읽은 서보가 없으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hottest: Option<u8>,
}

/// 열 상태.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum HeatState {
    /// 정상: 가장 뜨거운 서보가 알림 기준 아래다
    Normal,
    /// 알림: 가장 뜨거운 서보가 알림 기준 이상이다. 꺼짐에서는 일어나기를 받지 않는다
    Warn,
    /// 쉬기: 서보가 쉬는 기준에 닿았고 아직 알림 기준 아래로 식지 않았다. 토크가 켜져 있으면 새 움직임을 받지
    /// 않는다 (쉬러 가기, 그리고 보호 정지 중이면 조종권을 쥔 사람 쪽의 조그와 그리퍼 열기만 받는다)
    Rest,
}

/// 까닭 하나 (0048의 3): 화면의 까닭 카드가 보인다. 상태에 실려 와서 새로 고치거나 다른 기기로 열어도 같은 카드가
/// 뜬다. 그 일이 풀리면 빠지고(확인, 이어서, 서보가 다시 답함, 다음 명령), 손님이 한 일은 10초 뒤 빠진다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Reason {
    pub kind: ReasonKind,
    /// 사람이 읽는 글: 무슨 일인지와 할 일. 입력 장치의 이름은 쓰지 않는다 ("LT" 대신 "허용"). 거리와 온도 같은
    /// 숫자도 여기에 든다
    pub detail: String,
    /// 관절 번호 (1 ~ 6, 그리퍼는 7). 팔 전체의 일이면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joint: Option<u8>,
    /// 그 일을 한 손님 (정지를 누른 쪽, 조종권을 가져간 쪽, 허용을 놓은 쪽). 컨트롤러가 스스로 한 일이면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub by: Option<Client>,
    /// 생긴 때 [ms]: 봉투의 `t`와 같은 시계 (실물은 유닉스 시각, 시뮬레이션은 시뮬레이션 시각)
    pub at_ms: u64,
}

/// 까닭의 종류 (0048의 3의 표). 화면은 종류로 누를 것을 고른다. 새 종류는 더하기만 한다.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ReasonKind {
    /// 서보가 답하지 않는다 (서보 전원의 + 플러그를 뺐다). 꽂으면 빠진다
    NoServoPower,
    /// 점검에 걸려 일어나지 않았다 (도구, 구운 값, 영점, 온도, 전압)
    CheckFailed,
    /// 허용을 놓아 길 위에 섰다 (멈춤): 허용을 누른 채 이어서
    EnableReleased,
    /// 허용 신호가 끊겨 섰다 (0.2초): 허용을 누른 채 이어서
    EnableLost,
    /// 가는 길이 막혀 가지 않았다 (부딪힘 검사, 관절 한계, IK 해 없음)
    Blocked,
    /// 조그가 섰거나 받지 않았다 (부딪힐 것 같음, 관절 한계, 풀지 못하는 걸음)
    JogStopped,
    /// 아래팔이 선반에 앉아 있어 조그하지 않는다: 일어나기 먼저
    Seated,
    /// 그리퍼가 물건을 쥐고 있어 쉬러 가지 않는다: 내려놓고 편 뒤
    HoldingObject,
    /// 보호 정지 (따라가기 오차, 조종하던 연결이 끊김, 컨트롤러가 다시 떴음): 사람 확인을 기다린다
    ProtectiveStop,
    /// 서보가 뜨거워 식히는 중이다 (보호 정지): 식은 뒤에 확인을 받는다
    Overheat,
    /// 고장 (서보 보호, 토크가 꺼짐, 통신, 실행 루프): 사람 확인을 기다린다
    Fault,
    /// 손님이 한 일 (정지를 눌렀다, 조종권을 가져갔다): 10초 뒤 빠진다
    ClientAction,
    /// 그 밖
    Other,
}

/// 기록 칸 (0048의 8, 0026의 5): 서비스의 기록을 쓰고 있는지와 기록 폴더의 남은 공간, 기록 올리기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RecordsStatus {
    /// 기록 파일을 쓰고 있다
    pub recording: bool,
    /// 쓰지 않는 까닭 (시계를 기다린다, 남은 공간이 모자라다, 쓰지 못했다). 쓰고 있으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    /// 이 서비스의 기록 폴더: 기록의 뿌리(`records/`) 아래 경로 (예: `controller/2026-12-01_093012_serve-hori1`).
    /// 아직 열지 않았으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub folder: Option<String>,
    /// 기록 폴더가 있는 파일 시스템의 남은 공간 [GB] (10^9 바이트). 가끔 다시 잰다. 재지 못하면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub free_gb: Option<f64>,
    /// 시계가 시각 서버에 맞았다. 모르면 없다 (리눅스가 아니다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clock_synced: Option<bool>,
    /// 기록 올리기. 올리기를 보지 않으면 없다 (PC 시뮬레이션)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upload: Option<UploadStatus>,
}

/// 기록 올리기 (0026의 5): 업로드 유닛이 남긴 마지막 성공과, 아직 올리지 못한 기록.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct UploadStatus {
    /// 마지막으로 올린 때: 성공한 올리기를 시작한 때, 유닉스 시각 [ms]. 아직 한 번도 올리지 못했으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_ms: Option<u64>,
    /// 아직 올리지 못한 기록(`records/<종류>/<세션>/`) 수. 지금 쓰는 기록은 세지 않는다
    pub unsent: u32,
    /// 못 올린 기록 가운데 가장 오래된 파일의 때, 유닉스 시각 [ms]. 못 올린 기록이 없으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub oldest_unsent_ms: Option<u64>,
}

/// 살필 것 하나 (0048의 6): 손볼 일이나 알아 둘 일. 그 일이 풀리면 목록에서 빠진다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Notice {
    pub kind: NoticeKind,
    pub urgency: Urgency,
    /// 사람이 읽는 글: 무슨 일인지와 할 일
    pub detail: String,
    /// 생긴 때: 유닉스 시각 [ms] (컨트롤러가 도는 컴퓨터의 벽시계)
    pub since_ms: u64,
}

/// 살필 것의 종류 (0048의 6의 표 가운데 컨트롤러가 아는 것). 새 종류는 더하기만 한다.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, JsonSchema,
)]
#[serde(rename_all = "snake_case")]
pub enum NoticeKind {
    /// 아직 올리지 못한 기록이 있다 (올리는 중)
    UnsentRecords,
    /// 올리기가 끊겼다: 못 올린 기록이 30분 넘게 그대로다
    UploadStalled,
    /// 기록 폴더의 남은 공간이 모자라다 (5 GB 아래면 기록을 열지 않는다)
    LowSpace,
    /// 시계가 시각 서버에 맞지 않았다 (기록 폴더 이름에 표시했다)
    Clock,
    /// 부팅 설정이 빠졌다 (코어 3 떼어 두기)
    BootConfig,
    /// 집 안 이름의 인증서: 갱신 때가 지나도록 남은 날이 줄었거나 만료됐다, 또는 HTTPS를 열지 못했다 (0048의 7)
    Certificate,
    /// 응용 자세 파일 (0050의 6): 읽지 못해 옆으로 옮기고 빈 채로 시작했거나, 바뀐 자세를 쓰지 못했다
    Poses,
}

/// 살필 것의 급한 정도.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, JsonSchema,
)]
#[serde(rename_all = "snake_case")]
pub enum Urgency {
    /// 알아 두기: 지금 손댈 것이 없다 (올리는 중 등)
    Info,
    /// 손볼 일: 그대로 두면 기록이나 실행 루프가 조용히 틀어진다
    Warning,
    /// 바로 손볼 일: 기록을 남기지 못하고 있다
    Critical,
}

/// 켜고 끄는 흐름 (0044의 1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    /// 쉬는 자세에서 토크가 꺼져 있다
    Off,
    /// 일어나는 중: 점검, 토크 켜기, 홈 자세로
    Waking,
    /// 준비: 토크를 켜고 명령을 받는다
    Ready,
    /// 쉬러 가는 중
    Resting,
    /// 파이를 끄는 중
    ShuttingDown,
}

/// 안전 상태.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Safety {
    /// 정상
    Normal,
    /// 보호 정지: 감속해 서서 버티며 사람 확인을 기다린다
    Stopped,
    /// 고장: 새 목표를 쓰지 않는다 (서보는 마지막 목표를 잡고 있다). 사람 확인을 기다린다
    Fault,
}

/// 움직임.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Motion {
    /// 서 있다 (버티거나 토크가 꺼져 있다)
    Still,
    /// 명령을 따라 움직인다
    Moving,
    /// 멈춤: 줄을 둔 채 서 있다
    Paused,
    /// 감속해 서는 중
    Stopping,
    /// 조그 중
    Jogging,
}

/// 그리퍼 상태.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GripperState {
    /// 열림 폭 [mm]
    pub width_mm: f64,
    /// 가려는 폭 [mm]
    pub target_mm: f64,
    pub grip: Grip,
    /// 서보 부하 [%]. 읽지 못했으면 없다 (온도도 같다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub load_percent: Option<f64>,
    /// 서보 온도 [°C]: 판단 값이다 (상태의 `temp_c`와 같다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub temp_c: Option<i32>,
    /// 잡고 있는 것: 잡았을 때만 있다 (0050의 8)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub held: Option<HeldGrip>,
}

/// 잡고 있는 것 (0050의 8): 잡은 쪽과 폭. 쥔 것 풀기는 잡은 쪽의 반대로 간다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HeldGrip {
    /// 벌려 잡았다 (홈에 손가락을 넣고 벌렸다). 거짓이면 닫아 잡았다
    pub outward: bool,
    /// 잡은 폭 [mm]
    pub width_mm: f64,
}

/// 그리퍼의 움직임 (0023).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Grip {
    /// 명령을 기다린다
    Idle,
    /// 가려는 폭으로 가는 중
    Moving,
    /// 가려는 폭에 닿았다 (막힌 것이 없었다)
    Reached,
    /// 가려는 폭 전에 막혀 섰다: 잡았다
    Grasped,
}

/// 조그 상태: 게임패드의 지금 고름과 섰거나 받지 않은 까닭 (0043, 화면과 펜던트가 그대로 보인다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct JogStatus {
    pub kind: JogKind,
    pub frame: JogFrame,
    pub mode: JogMode,
    /// 이동의 빠르기 단
    pub speed: JogSpeed,
    /// 정밀의 걸음 단
    pub step: StepSize,
    /// 지금 조그 입력 (축마다 -1 ~ 1, 축은 조그 명령과 같다). 조그 중이 아니면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub input: Option<[f64; 6]>,
    /// 섰거나 받지 않은 까닭 (사람이 읽는 글)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
    /// 가장 가까운 짝: 조그 중에 부딪힘 지킴이가 느려지기 시작하는 창 안에 든 짝이 있을 때만 있다 (0048의 4)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub near: Option<Near>,
    /// 직교 조그의 도구 기준 쪽: 지금 도구 자세에서 오른쪽, 멀리, 위의 단위 벡터 (베이스 좌표계. 축의 뜻은 인사의
    /// `jog_base_axes`와 같다). 끝점을 모르면(관절을 다 읽지 못했으면) 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_axes: Option<[[f64; 3]; 3]>,
}

/// 조그 중 가장 가까운 짝 (0043의 5, 0048의 4): 화면이 "그리퍼 ↔ 책상 24 mm"처럼 보인다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Near {
    /// 팔의 부품 이름 (부딪힘 검사의 이름: "<묶음>/<부품>")
    pub part: String,
    /// 짝: 다른 부품 이름이나 안전 평면 이름 ("책상", "벽")
    pub other: String,
    /// 거리 [mm]
    pub distance_mm: f64,
    /// 조그 빠르기에 곱하는 몫 (0 ~ 1): 다가가며 느려지면 1보다 작다
    pub scale: f64,
    /// 가장 가까운 두 점 (베이스 좌표계 [mm]): 팔의 부품 위, 짝 위 (안전 평면이면 평면 위). 3D가 둘을 잇는다.
    /// 겹쳤으면 없다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub points_mm: Option<[[f64; 3]; 2]>,
}

/// 이벤트 (`kind`로 가른다, 0023의 2).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum Event {
    /// 이동이 끝났다
    #[schemars(title = "DoneEvent")]
    Done {
        /// 끝난 명령
        command: CommandRef,
        /// 지킴이에 걸려 섰다 (지킴이 있는 직선, 0050의 9). 물러나기면 물러난 뒤에 온다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        guard: Option<GuardTrip>,
    },
    /// 그리퍼가 섰다
    #[schemars(title = "GripperDoneEvent")]
    GripperDone {
        command: CommandRef,
        /// 막혀 섰다 (잡았다)
        grasped: bool,
        /// 선 자리의 열림 폭 [mm]
        width_mm: f64,
    },
    /// 명령을 끝내지 못했다 (못 잡음, 고장, 보호 정지). 줄의 남은 명령은 버렸다
    #[schemars(title = "FailedEvent")]
    Failed {
        command: CommandRef,
        /// 사람이 읽는 까닭
        detail: String,
    },
    /// 명령을 시작하지 않고 버렸다 (정지, 줄 비우기, 앞 명령의 실패)
    #[schemars(title = "CancelledEvent")]
    Cancelled { command: CommandRef },
    /// 보호 정지: 감속해 서서 버틴다. 조종권은 컨트롤러로 돌아가고, 사람 확인 뒤에 다시 받는다
    #[schemars(title = "ProtectiveStopEvent")]
    ProtectiveStop {
        cause: StopCause,
        /// 관절 번호 (1 ~ 6). 팔 전체의 일이면 없다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        joint: Option<u8>,
        /// 사람이 읽는 까닭
        detail: String,
    },
    /// 고장: 새 목표를 쓰지 않는다 (서보는 마지막 목표를 잡고 있다)
    #[schemars(title = "FaultEvent")]
    Fault {
        cause: FaultCause,
        /// 관절 번호 (1 ~ 6, 그리퍼는 7). 팔 전체의 일이면 없다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        joint: Option<u8>,
        /// 사람이 읽는 까닭
        detail: String,
    },
    /// 멈춤: 허용을 놓거나 그 신호가 끊겨 길 위에 섰다 (줄과 흐름은 그대로다). 허용을 누른 채 이어서를 보내면 간다
    /// (0048의 2)
    #[schemars(title = "PausedEvent")]
    Paused {
        cause: PauseCause,
        /// 허용을 놓은 손님 (조종하던 쪽)
        by: Client,
        /// 사람이 읽는 글
        detail: String,
    },
    /// 거절: 번호 없는 입력(허용 신호, 조그, 걸음, 게임패드 버튼)을 받지 않았다. 번호가 있는 명령은 답으로 알린다
    #[schemars(title = "RefusedEvent")]
    Refused {
        /// 보낸 손님
        by: Client,
        /// 받지 않은 입력 (사람이 읽는 이름: "조그", "걸음", "허용", "일어나기" 등)
        input: String,
        /// 받지 않은 까닭
        detail: String,
    },
    /// 적어 둠: 지금 자세를 기록에 남겼다 (펜던트의 "지금 자세 적어 두기", 0048의 4). 이 값을 설치 설정 파일의
    /// 자세에 옮겨 적는다
    #[schemars(title = "NotedEvent")]
    Noted {
        /// 적어 두게 한 손님
        by: Client,
        /// 관절 각 [°]: 토크가 켜졌으면 실행 루프가 따르는 목표(설치 설정의 자세와 같은 값), 꺼졌으면 서보가 읽은 각
        q_deg: [f64; 6],
        /// 그 관절 각의 끝점 자세 (단 도구의 끝점)
        tcp: Pose,
    },
    /// 사람 확인으로 준비로 돌아왔다
    #[schemars(title = "RecoveredEvent")]
    Recovered {
        /// 확인을 보낸 손님
        by: Client,
    },
    /// 조종권이 바뀌었다
    #[schemars(title = "ControlChangedEvent")]
    ControlChanged {
        /// 새 주인. 아무도 쥐지 않으면 없다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        owner: Option<Client>,
    },
    /// 모드가 바뀌었다
    #[schemars(title = "ModeChangedEvent")]
    ModeChanged { mode: Mode },
    /// 켜고 끄는 흐름이 바뀌었다
    #[schemars(title = "PhaseChangedEvent")]
    PhaseChanged {
        phase: Phase,
        /// 사람이 읽는 까닭 (일어나지 못한 까닭 등)
        #[serde(default, skip_serializing_if = "Option::is_none")]
        detail: Option<String>,
    },
    /// 알림: 서보 온도나 전압이 알림 기준을 넘었다
    #[schemars(title = "WarningEvent")]
    Warning {
        cause: WarningCause,
        /// 관절 번호 (1 ~ 6, 그리퍼는 7). 팔 전체의 일이면 없다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        joint: Option<u8>,
        /// 사람이 읽는 글
        detail: String,
    },
    /// 꺼도 된다 (끄기의 끝, 0047의 2): 팔은 쉬는 자세에서 토크가 꺼졌고 기록을 닫았다. 컨트롤러는 이 뒤에 연결을
    /// 닫고 컴퓨터를 끈다. 사람은 서보 전원의 + 플러그를 빼고 멀티탭을 끈다 (0026의 7). 컴퓨터를 끄지 않는
    /// 시뮬레이션에서는 오지 않는다
    #[schemars(title = "PowerOffEvent")]
    PowerOff {
        /// 남은 기록을 다 올렸다. 못 올린 기록은 다음에 켤 때 올린다
        uploaded: bool,
        /// 아직 올리지 못한 기록 수 (다 올렸으면 0). 올리기를 보지 않으면 없다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        unsent: Option<u32>,
        /// 카메라 파이마다 끈 결과 (0026의 7). 끄지 않는 컨트롤러면 비었다
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        cameras: Vec<CameraOffResult>,
        /// 사람이 읽는 글
        detail: String,
    },
    /// 사람 확인 잠금이 걸렸다 (0050의 7): 응용이 걸었거나, 사람 쪽이 응용에게서 조종권을 가져갔다
    #[schemars(title = "LockedEvent")]
    Locked {
        /// 건 까닭 (사람이 읽는 글)
        reason: String,
        /// 건 쪽 (사람이 읽는 이름)
        by: String,
    },
    /// 사람 확인 잠금이 풀렸다: 게임패드, 펜던트, 버스의 사람 확인 키 가운데 하나로
    #[schemars(title = "UnlockedEvent")]
    Unlocked {
        /// 푼 손님 (버스의 사람 확인 키면 로봇 모듈)
        by: Client,
        /// 사람이 누른 곳: 버스의 사람 확인 키면 그 키에 실린 이름 ("젠가 화면")
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via: Option<String>,
    },
    /// 응용 자세가 바뀌었다 (0050의 6): 넣기, 고치기, 지우기
    #[schemars(title = "PoseChangedEvent")]
    PoseChanged {
        /// 자세 이름 (`<응용>/<자세>`)
        name: String,
        /// 지웠다
        deleted: bool,
        /// 바꾼 손님
        by: Client,
    },
}

/// 끄기에서 카메라 파이 하나를 끈 결과.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CameraOffResult {
    /// 카메라 파이 (`hori2.local`)
    pub host: String,
    pub result: CameraOff,
}

/// 끄기에서 카메라 파이를 끈 결과 (0026의 7).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CameraOff {
    /// 끄라고 한 뒤 꺼진 것을 봤다 (SSH 포트가 몇 초 동안 답하지 않았다)
    Seen,
    /// 꺼진 것을 상한 안에 보지 못했다 (끄라는 명령이 들어가지 않았거나 늦게 꺼진다)
    NotSeen,
    /// 처음부터 닿지 않았다 (이름을 찾지 못했거나 SSH 포트가 답하지 않았다): 이미 꺼져 있었을 수 있다
    Unreachable,
}

/// 멈춤의 까닭 (허용).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PauseCause {
    /// 허용을 놓았다 (게임패드는 LT)
    Released,
    /// 허용 신호가 0.2초 안에 오지 않았다
    SignalLost,
}

/// 보호 정지의 까닭.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum StopCause {
    /// 부딪힘 지킴이 (로봇 자신과 책상·벽)
    Collision,
    /// 서보 온도가 쉬는 기준에 닿았다
    Overheat,
    /// 조종하던 연결이 끊겼다
    Disconnected,
    /// 그 밖
    Other,
}

/// 고장의 까닭 (0032).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum FaultCause {
    /// 서보 보호 비트
    ServoProtection,
    /// 토크가 꺼졌다 (서보 전원이 꺼졌다 켜졌다)
    TorqueLost,
    /// 잇단 통신 실패
    Comms,
    /// 실행 루프의 검사 (박자 길이, 목표가 한 박자에 너무 크게 바뀜, 한계 밖 목표)
    Loop,
    /// 그 밖
    Other,
}

/// 알림의 까닭.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum WarningCause {
    /// 서보 온도가 알림 기준을 넘었다
    Hot,
    /// 서보 전압이 기준보다 낮다
    LowVoltage,
}
