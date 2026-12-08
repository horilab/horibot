//! 손님 → 컨트롤러: 명령 (0023의 2). 움직이는 명령은 조종권을 쥔 손님의 것만 받고, 정지는 누구나 한다 (0023의 3).
//! 이동과 그리퍼 명령은 줄에 세우고 바로 답한다. 끝나면 이벤트([`crate::Event`])로 알린다.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use crate::common::{
    ClientKind, Confirm, Frame, Guard, JogFrame, JogKind, JogSpeed, Lock, Mode, Payload, PoseList,
    PoseName, PoseSet, StepSize,
};

/// 손님이 보내는 메시지 종류와 내용.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", content = "body", rename_all = "snake_case")]
#[schemars(extend("discriminator" = {"propertyName": "type"}))]
pub enum ToController {
    /// 인사: 연결하면 처음 보낸다. 답의 결과(welcome)에 연결 번호와 로봇 정보가 온다. 판이 맞지 않으면(앞자리가
    /// 다르거나, 앞자리가 0인 동안은 뒷자리도 다르면) 까닭을 답하고 끊는다. 인사 전의 다른 명령은 받지 않는다
    #[schemars(title = "HelloMsg")]
    Hello(Hello),
    /// 상태를 받을 주기를 고른다. 처음에는 상태를 보내지 않는다 (이벤트는 늘 보낸다)
    #[schemars(title = "SubscribeMsg")]
    Subscribe(Subscribe),
    /// 조종권 받기
    #[schemars(title = "TakeControlMsg")]
    TakeControl,
    /// 조종권 돌려주기
    #[schemars(title = "ReleaseControlMsg")]
    ReleaseControl,
    /// 허용 신호 (흐름, 0048의 2): 허용 버튼을 누르는 동안 50 ms마다 `held: true`를, 뗄 때 한 번 `held: false`를
    /// 보낸다. 번호를 주지 않는다 (받지 않으면 거절 이벤트가 온다). 0.2초 안에 다음 것이 오지 않으면 뗀 것으로 본다.
    /// 누르기 시작하면(앞 신호가 없거나 끊겼으면) 조종권을 가져온다. 수동 모드에서 펜던트의 움직임(일어나기, 쉬러
    /// 가기, 이동, 그리퍼, 조그, 걸음, 쉬러 가는 끄기)은 허용이 살아 있을 때만 받고, 가는 중에 놓이거나 끊기면 그 길
    /// 위에 선다 (멈춤 이벤트): 허용을 누른 채 이어서를 보내야 간다 (일어나기와 쉬러 가기는 같은 명령도 이어서다)
    #[schemars(title = "EnableMsg")]
    Enable(Enable),
    /// 모드 바꾸기 (펜던트 화면에서 길게 누른다)
    #[schemars(title = "SetModeMsg")]
    SetMode(SetMode),
    /// 일어나기: 점검하고 토크를 켜서 쉬는 자세에서 홈 자세로 간다 (0044의 1). 설치 설정에 준비 자세가 있으면 준비
    /// 자세로 간다 (0047의 7)
    #[schemars(title = "WakeMsg")]
    Wake,
    /// 쉬는 자세 위로 일어나기 (0050의 10): 일어나기처럼 점검하고 토크를 켠 뒤, 쉬는 자세 위까지만 J2를 세우고 선다.
    /// 쉬는 자세에 앉아 있을 때만 받는다 (관절마다 앉는 폭 안). 로봇 모듈이 그 뒤 장면을 피하는 길로 데려간다: 그래서
    /// 탑 높이에 상한을 두지 않는다
    #[schemars(title = "WakeAboveMsg")]
    WakeAbove,
    /// 쉬러 가기: 쉬는 자세로 가는 길을 골라 앉은 뒤 토크를 끈다 (0044의 1)
    #[schemars(title = "RestMsg")]
    Rest,
    /// 파이 끄기: 쉬러 가서 토크를 끄고, 기록을 닫아 올린 뒤 컨트롤러 파이를 끈다 (0044의 1)
    #[schemars(title = "ShutdownMsg")]
    Shutdown,
    /// 사람 확인: 보호 정지나 고장의 까닭을 본 뒤 준비로 돌린다
    #[schemars(title = "RecoverMsg")]
    Recover,
    /// 관절 이동: 관절마다 곧게 간다 (모든 관절이 같이 출발해 같이 선다)
    #[schemars(title = "MoveJointMsg")]
    MoveJoint(MoveJoint),
    /// 직선 이동: 끝점이 곧게 간다. 지킴이를 주면 지킴이 있는 직선이다 (0050의 9)
    #[schemars(title = "MoveLineMsg")]
    MoveLine(MoveLine),
    /// 그리퍼 열기
    #[schemars(title = "GripperOpenMsg")]
    GripperOpen(GripperOpen),
    /// 그리퍼로 잡기: 닫아 잡거나 벌려 잡는다 (0050의 8)
    #[schemars(title = "GripperGraspMsg")]
    GripperGrasp(GripperGrasp),
    /// 쥔 것 풀기 (0050의 8): 잡은 쪽의 반대로 간다 (벌려 잡았으면 좁히고, 닫아 잡았으면 넓힌다). 잡은 것이 없으면
    /// 받지 않는다. 과열로 보호 정지한 팔에서도 사람 쪽은 받는다 (응용은 받지 않는다)
    #[schemars(title = "GripperReleaseMsg")]
    GripperRelease(GripperRelease),
    /// 멈춤: 감속해 서고 줄은 그대로 둔다
    #[schemars(title = "PauseMsg")]
    Pause,
    /// 멈춘 줄을 이어서 간다
    #[schemars(title = "ResumeMsg")]
    Resume,
    /// 정지: 감속해 서고 줄을 비운다. 조종권 없이 누구나 한다
    #[schemars(title = "StopMsg")]
    Stop,
    /// 줄 비우기: 아직 시작하지 않은 명령을 버린다 (도는 명령은 끝까지 간다)
    #[schemars(title = "ClearQueueMsg")]
    ClearQueue,
    /// 속도 비율 바꾸기
    #[schemars(title = "SetSpeedMsg")]
    SetSpeed(SetSpeed),
    /// 조그 (흐름): 누르는 동안 계속 보낸다 (50 ms마다). 0.2초 안에 다음 것이 오지 않으면 감속해 선다. 번호를 주지
    /// 않는다: 받지 않으면 거절 이벤트가 오고, 섰거나 받지 않은 까닭은 상태의 까닭에 보인다. 게임패드와 같은 조그
    /// 단계를 지난다 (부딪힘 지킴이로 느려지고 선다). 허용을 누를 때 이미 밀고 있었으면 놓았다 다시 밀어야 간다
    #[schemars(title = "JogMsg")]
    Jog(Jog),
    /// 정밀 조그의 한 걸음: 누를 때마다 한 번 보낸다 (번호를 주지 않는다)
    #[schemars(title = "JogStepMsg")]
    JogStep(JogStep),
    /// 핑: 번호를 주면 API 서버가 바로 답한다. 답의 봉투 `t`가 컨트롤러 시계라서, 화면이 왕복 시간과 컨트롤러 시계를
    /// 어림한다 (0048의 8)
    #[schemars(title = "PingMsg")]
    Ping,
    /// 자세 적어 두기: 지금 관절 각과 끝점을 기록에 남기고 적어 둠 이벤트로 알린다 (0048의 4). 움직이지 않으므로
    /// 조종권 없이 받는다. 관절 각을 다 읽지 못했으면 받지 않는다
    #[schemars(title = "NotePoseMsg")]
    NotePose,
    /// 로봇 모델 받기: 답의 결과(robot_model)에 로봇 모델 파일(`horibot-controller model`이 쓰는 것)과 같은 값이
    /// 온다 (0050의 1). 로봇 모듈이 장면 검사와 길 찾기에 쓴다. 움직이지 않으므로 조종권 없이 받는다
    #[schemars(title = "RobotModelMsg")]
    RobotModel,
    /// 계획만 받기 (0050의 4): 움직이지 않고 이동을 계획해 계획 번호와 지나는 길을 답한다 (결과 plan). 로봇 모듈이
    /// 그 길을 장면의 물체와 견준 뒤 번호로 실행한다 (계획 실행). 줄에 선 이동이 있으면 그 끝 자세에서, 없으면 지금
    /// 자세에서 계획한다. 움직이는 명령처럼 조종권을 쥔 손님만 한다. 시작 자세(`from_deg`)를 주면 그 자세에서
    /// 계획만 하고 들지 않는다 (계획 번호 0, 실행할 수 없다): 조종권 없이, 팔이 쉬고 있어도 받는다 (로봇 모듈의 사슬
    /// 물음, 0050의 4)
    #[schemars(title = "PlanMsg")]
    Plan(Plan),
    /// 계획 실행: 계획만 받기로 받은 계획을 줄에 세운다. 끝은 이동처럼 이벤트로 온다. 계획한 뒤 출발 자세(줄의 끝,
    /// 줄이 비었으면 지금 자세)가 바뀌었거나 다른 손님의 계획이면 받지 않는다. 한 번 세운 계획은 다시 세우지 않는다
    #[schemars(title = "RunPlanMsg")]
    RunPlan(RunPlan),
    /// 응용 자세 넣기·고치기 (0050의 6): 응용 자세 파일(컨트롤러 파이의 설정 폴더)에 둔다. 움직이지 않지만 조종권을
    /// 쥔 손님만 한다 (응용 쪽은 로봇 모듈이 제 이름 공간인지 본다). 공통 자세와 준비 자세는 바꾸지 않고, 소프트
    /// 한계 밖은 받지 않는다. 답의 결과(poses)에 둔 자세 하나가 오고, 응용 자세 바뀜 이벤트가 온다
    #[schemars(title = "PoseSetMsg")]
    PoseSet(PoseSet),
    /// 응용 자세 지우기: 조종권을 쥔 손님만 한다
    #[schemars(title = "PoseDeleteMsg")]
    PoseDelete(PoseName),
    /// 자세 목록: 답의 결과(poses)에 공통 자세와 응용 자세가 이름 차례로 온다. 움직이지 않으므로 조종권 없이 받는다
    #[schemars(title = "PoseListMsg")]
    PoseList(PoseList),
    /// 사람 확인 잠금 걸기 (0050의 7): 걸린 동안 응용 쪽의 이동, 계획, 그리퍼, 일어나기와 쉬러 가기, 이어서를 받지
    /// 않는다 (답 `locked`). 걸 때 응용의 움직임은 서고 줄을 버린다. 팔은 토크를 켠 채 버틴다. 사람 쪽은 그대로 된다.
    /// 움직임을 막기만 해서 누구나 조종권 없이 건다. 이미 걸려 있으면 그대로 두고 받는다. 사람 쪽 신호(게임패드 A
    /// 1초, 잠금 풀기, 버스의 사람 확인)로만 풀린다
    #[schemars(title = "LockMsg")]
    Lock(Lock),
    /// 사람 확인 잠금 풀기: 사람 쪽(펜던트의 확인, 명령 줄 도구)만 한다. 잠금이 걸려 있고, 팔이 서 있고, 건 지 1초가
    /// 지났을 때만 푼다
    #[schemars(title = "UnlockMsg")]
    Unlock,
    /// 사람 확인 넘기기 (0050의 7): 로봇 모듈만 보낸다. 버스의 사람 확인 키(백엔드만 쓴다)를 받았을 때 그 이름 그대로
    /// 넘긴다. 푸는 조건은 잠금 풀기와 같다
    #[schemars(title = "RelayConfirmMsg")]
    RelayConfirm(Confirm),
    /// 든 짐 알리기 (0050의 8): 쥔 물건의 무게를 관절 각 보정의 버팀 토크와 토크 띠에 넣는다. 짐이 없으면 지운다.
    /// 조종권을 쥔 손님만 한다. 토크가 켜졌으면 팔이 서 있을 때만 받는다: 실제 관절 각은 그대로 두고 서보 목표를
    /// 다시 셈한다 (짐에 처지는 몫을 메운다). 꺼짐에서는 두었다가 일어날 때 넣는다
    #[schemars(title = "SetPayloadMsg")]
    SetPayload(SetPayload),
}

/// 든 짐 알리기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetPayload {
    /// 든 짐. 없으면 지운다 (쥔 것을 내려놓았다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub payload: Option<Payload>,
}

/// 인사.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Hello {
    /// 손님이 쓰는 API 판
    pub api_version: String,
    /// 손님 종류 (게임패드와 순서 파일은 받지 않는다: 컨트롤러 안의 손님이다)
    pub client: ClientKind,
    /// 사람이 읽는 이름: 화면의 조종권 주인과 기록에 보인다
    pub name: String,
}

/// 허용 신호.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Enable {
    /// 누르고 있다. 뗄 때 거짓을 한 번 보낸다
    pub held: bool,
}

/// 받을 상태의 주기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Subscribe {
    /// 상태를 받는 주기 [Hz]. 0이면 받지 않는다. 실행 루프 주기보다 크면 실행 루프 주기다
    pub state_hz: f64,
}

/// 모드 바꾸기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetMode {
    pub mode: Mode,
}

/// 갈 곳 (`kind`로 가른다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum Target {
    /// 관절 각
    #[schemars(title = "JointsTarget")]
    Joints {
        /// 관절 각 [°], J1 ~ J6
        q_deg: [f64; 6],
    },
    /// 끝점 자세 (베이스 좌표계). 관절 이동은 앞 자세에 가장 가까운 IK 해로 간다
    #[schemars(title = "PoseTarget")]
    Pose {
        /// 자리 [mm]
        xyz_mm: [f64; 3],
        /// 방향: 단위 사원수 (x, y, z, w)
        quat_xyzw: [f64; 4],
    },
    /// 이름 붙은 자세 (홈 자세 같은 것. 이름 목록은 인사의 답에 온다)
    #[schemars(title = "NamedTarget")]
    Named {
        /// 자세 이름
        name: String,
    },
    /// 앞 자세(줄의 앞 명령이 끝나는 자세, 줄이 비었으면 지금 자세)에서 끝점을 옮긴 곳. 방향은 그대로다
    #[schemars(title = "OffsetTarget")]
    Offset {
        /// 옮기는 좌표계
        frame: Frame,
        /// 옮길 거리 [mm] x, y, z
        offset_mm: [f64; 3],
    },
}

/// 관절 이동.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MoveJoint {
    /// 갈 곳
    pub to: Target,
    /// 빠르기 [%]: 관절마다 속도 한계에 곱하고, `accel_percent`가 없으면 가속·저크 한계에도 곱한다 (1 ~ 100). 없으면
    /// 100
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_percent: Option<f64>,
    /// 가속 몫 [%]: 관절마다 가속·저크 한계에 곱한다 (1 ~ 100). 없으면 빠르기와 같다. 든 채 나르는 이동이 속도는 두고
    /// 가속만 낮춘다 (UR movej의 가속, 0032)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub accel_percent: Option<f64>,
}

/// 직선 이동.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MoveLine {
    /// 갈 곳
    pub to: Target,
    /// 끝점의 빠르기 [mm/s]. 없으면 로봇 설정의 값
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_mm_s: Option<f64>,
    /// 지킴이 (0050의 9): 가는 동안 기준을 넘으면 같은 길에서 감속해 서고, 끝 이벤트에 까닭을 싣는다. 걸리면 줄의
    /// 다음 명령은 버린다 (그 명령들은 이 직선의 끝 자세에서 계획했다)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub guard: Option<Guard>,
}

/// 계획만 받기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Plan {
    pub motion: PlanMotion,
    /// 정밀하게 서기 (관절 이동과 경유 자세): 끝 자세에 J1 ~ J5를 모두 4° 아래인 자리에서 곧게 다가가는 같은 마지막
    /// 움직임을 붙이고(그 자리에서 선다), 끝 자세의 버팀 토크가 띠에 들면 답에 싣는다 (0049의 운용 규칙). 직선
    /// 이동에는 쓰지 않는다
    pub precise: bool,
    /// 시작 자세 [°], J1 ~ J6: 주면 지금 자세나 줄의 끝 대신 이 자세에서 계획하고, 계획을 들지 않는다 (답의 계획 번호
    /// 0, 계획 실행으로 세울 수 없다). 걸음을 잇는 사슬 물음에 쓴다. 없으면 지금처럼 계획한다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_deg: Option<[f64; 6]>,
}

/// 계획할 이동 (`kind`로 가른다).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
#[schemars(extend("discriminator" = {"propertyName": "kind"}))]
pub enum PlanMotion {
    /// 관절 이동
    #[schemars(title = "JointPlan")]
    Joint {
        to: Target,
        /// 빠르기 [%] (1 ~ 100). 없으면 100
        #[serde(default, skip_serializing_if = "Option::is_none")]
        speed_percent: Option<f64>,
        /// 가속 몫 [%] (1 ~ 100). 없으면 빠르기와 같다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        accel_percent: Option<f64>,
    },
    /// 직선 이동
    #[schemars(title = "LinePlan")]
    Line {
        to: Target,
        /// 끝점의 빠르기 [mm/s]. 없으면 로봇 설정의 값
        #[serde(default, skip_serializing_if = "Option::is_none")]
        speed_mm_s: Option<f64>,
        /// 지킴이: 계획 실행에서 직선 이동의 지킴이처럼 건다 (0050의 9). 로봇 모듈이 버스의 지킴이 있는 직선을 장면과
        /// 견준 뒤 실행한다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        guard: Option<Guard>,
    },
    /// 경유 자세 묶음: 관절 이동을 차례로 잇는다. `blend_mm`이 0이면 경유 자세마다 서고, 0보다 크면 모서리에서 앞뒤
    /// 이동을 겹쳐 서지 않고 지난다 (끝 자세에서만 선다)
    #[schemars(title = "WaypointsPlan")]
    Waypoints {
        /// 경유 자세와 끝 자세 [°]
        q_deg: Vec<[f64; 6]>,
        /// 빠르기 [%] (1 ~ 100). 없으면 100
        #[serde(default, skip_serializing_if = "Option::is_none")]
        speed_percent: Option<f64>,
        /// 가속 몫 [%] (1 ~ 100). 없으면 빠르기와 같다
        #[serde(default, skip_serializing_if = "Option::is_none")]
        accel_percent: Option<f64>,
        /// 모서리에서 겹치는 거리 [mm] (0 ~ 100, 0033의 블렌드): 안쪽 경유 자세마다 뒤 관절 이동을 앞 이동이 끝나기
        /// 전에 시작해 더하고, 꺾인 길에서 팔이 벗어나는 양이 이 값 안인 가장 긴 겹침을 쓴다. 이웃한 토막 길이의 절반으로
        /// 줄이고, 겹친 자리에서 관절 한계를 넘으면 겹침을 줄이며 맞는 겹침이 없으면 그 경유 자세에서 선다. 없으면 0
        #[serde(default, skip_serializing_if = "Option::is_none")]
        blend_mm: Option<f64>,
    },
}

/// 계획 실행.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RunPlan {
    /// 계획만 받기의 답에 온 계획 번호
    pub plan: u64,
}

/// 그리퍼 열기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GripperOpen {
    /// 열림 폭 [mm]. 없으면 다 연다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_mm: Option<f64>,
    /// 줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직인다
    pub queued: bool,
}

/// 그리퍼로 잡기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GripperGrasp {
    /// 이 폭을 향해 간다 [mm]. 그 전에 막혀 서면 잡은 것이고, 이 폭에 닿으면 못 잡은 것이다 (줄에 세웠으면 줄을
    /// 멈춘다)
    pub width_mm: f64,
    /// 벌려 잡기: 넓히는 쪽으로 간다 (블록 홈에 손가락을 넣고 벌린다). 없거나 거짓이면 닫아 잡는다. 시작할 때의
    /// 폭에서 보아 가는 쪽이 맞지 않으면 시작하지 않는다
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub outward: bool,
    /// 줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직인다
    pub queued: bool,
}

/// 쥔 것 풀기.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GripperRelease {
    /// 풀어 갈 폭 [mm]: 잡은 폭에서 반대쪽이어야 한다. 없으면 잡은 폭에서 로봇 설정의 풀기 거리(`[gripper]
    /// release_mm`)만큼 반대로 간다
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_mm: Option<f64>,
    /// 줄에 세운다: 앞 명령이 끝난 뒤 움직인다. 거짓이면 바로 움직인다
    pub queued: bool,
}

/// 속도 비율.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SetSpeed {
    /// 모든 이동과 조그의 빠르기에 곱한다 [%] (1 ~ 100)
    pub percent: f64,
}

/// 조그 (흐름). 게임패드도 같은 명령을 낸다 (0023의 9).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Jog {
    pub kind: JogKind,
    /// 직교 조그의 기준 (관절 조그에서는 보지 않는다)
    pub frame: JogFrame,
    /// 축마다 -1 ~ 1. 관절 조그는 J1 ~ J6 (+는 관절의 + 쪽), 직교 조그는 오른쪽, 멀리, 위로 옮기기와 그 세 축
    /// 둘레로 돌리기(오른손 법칙)다. 베이스 기준의 쪽은 사람이 선 자리에서 보고, 도구 기준은 도구 y가 오른쪽,
    /// x가 멀리, -z가 위다 (0043)
    pub axes: [f64; 6],
    /// 빠르기 단
    pub speed: JogSpeed,
}

/// 정밀 조그의 한 걸음: 정한 만큼 가서 선다.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct JogStep {
    pub kind: JogKind,
    /// 직교 조그의 기준 (관절 조그에서는 보지 않는다)
    pub frame: JogFrame,
    /// 축마다 -1, 0, 1: 그 쪽으로 한 걸음 (축은 조그와 같다)
    pub axes: [i32; 6],
    /// 걸음 단
    pub size: StepSize,
}
