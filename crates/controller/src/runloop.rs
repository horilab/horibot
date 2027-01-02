//! 실행 루프 (docs/decisions/0032-run-loop.md의 만드는 순서 1, 2): 박자마다 서보 상태를 모두 읽고,
//! 검사하고, 궤적의 그 시각 목표를 쓴다. 서보를 움직이는 쓰기는 관절 층([`Joints`])을 지난다 (0009의 한곳
//! 안전 검사). 기준값은 로봇 설정의 [`LoopSettings`]다.
//!
//! - 궤적은 점마다 시각 [s]과 관절 각 [rad]이다. 지금 붙잡고 있는 목표에서 시작하고 소프트 한계와 속도
//!   한계 안이어야 받고, 아니면 실행 전에 통째로 거부한다 (0009). 점 사이는 곧게 잇는다.
//! - 정지는 같은 길을 따라가며 재생 빠르기(궤적 시각의 빠르기)를 가속·저크 한계 안으로 0까지 줄인 뒤 궤적을
//!   버리고 그 자리에서 버틴다. 조그는 감속해 서고, 조그 명령을 한 번 뗄 때까지 다시 받지 않는다 (정지 버튼을 누른
//!   채 조그 버튼이 눌려 있어도 다시 움직이지 않는다). 움직이던 그리퍼도 그 자리에 선다.
//! - 멈춤은 정지처럼 재생 빠르기를 0까지 줄이되 궤적을 두고 버틴다. 이어서 하면 같은 길을 다시 간다. 속도 비율은
//!   재생 빠르기의 위 끝이다: 새 궤적은 그 빠르기로 재생하고, 재생 중에 바꾸면 같은 한계 안으로 옮겨 간다
//!   (docs/decisions/0047-controller-service.md의 4).
//! - 박자 길이가 수가 아니거나 0 이하면 고장이고, 늦은 박자는 [`MAX_TICK`]까지만 진행한다. 한 박자에 목표가
//!   속도 한계보다 크게 바뀌거나 목표가 소프트 한계 밖이면 위층의 잘못으로 보고 쓰지 않는다 (고장).
//! - 서보 보호 비트, 꺼진 토크(서보 전원이 꺼졌다 켜짐), 잇단 통신 실패는 고장이다: 새 목표를 쓰지 않고
//!   (서보는 마지막 목표를 잡고 있다) 까닭을 남긴다. 사람이 [`RunLoop::resume`]으로 푼다.
//! - 서보 온도가 쉬는 기준에 닿으면 정지해 버티고, 알림 기준 아래로 식을 때까지 새 궤적과 조그를 받지 않는다
//!   (마지막 보호). 위층이 허락한 움직임(쉬러 가기, 과열 정지에서 사람이 손가락을 빼는 조그와 그리퍼 열기)만
//!   지나간다 ([`RunLoop::pass_heat`]). 알림 기준을 넘은 온도와 기준보다 낮은 전압은 알린다. 온도와 전압은 최근
//!   [`READING_TICKS`]박자에 읽은 값의 가운데 값으로 보고(한두 박자씩 튀어 읽힌다), 그 창이 다 찬 뒤에야 판단한다
//!   ([`RunLoop::settled`]). 판단 값과 쉬는 까닭은 [`crate::heat`]에 있다.
//! - 처짐 보정: 목표가 서 있는 관절마다 서보가 읽은 위치와 목표의 차이를 쌓아 쓰는 목표를 고친다 (0012, 0042).
//!   다른 관절이 움직이는 동안에도 쌓고, 그 관절이 움직이는 동안에는 쌓은 값을 그대로 쓴다. 다만 움직이기 시작한
//!   관절이 목표를 따라오지 못하면, 그쪽으로 움직여 섰을 때 기억한 보정까지 보정을 옮긴다 (출발 밀어 주기, 아직
//!   모르면 밀지 않는다). 이득이 0이면 끈다.
//! - 목표 앞당김: 궤적을 재생하거나 조그하는 동안 서보에 쓰는 목표를 그 궤적에서 앞당김 시간 뒤의 자리로 둔다.
//! - 그리퍼 서보는 관절과 같은 박자로 읽고 쓴다. 명령은 열림 폭이고, 정한 빠르기로 그 폭까지 간다. 목표 폭에
//!   닿으면 닿음, 그 전에 막혀 부하가 오르면 잡음이다 (0023). 정지나 고장에도 쥔 채 둔다.
//! - 관절 조그: 사람이 준 관절 속도로 움직인다. 루프 안의 rsruckig가 박자마다 지금 위치·속도·가속에서 이어
//!   계산해서 속도가 바뀌어도 매끄럽다. 명령이 [`JOG_TIMEOUT`] 안에 다시 오지 않으면 멈추고(명령이 끊기면 멈춘다,
//!   0023), 소프트 한계 앞에서 멈출 수 있는 거리를 남기고 선다.
//! - 시간은 부르는 쪽이 준다. 실물에서는 주기마다, 시험에서는 가짜 시계로 [`RunLoop::tick`]을 부른다.
//! - 관절 각 보정 ([`RunLoop::set_correction`], 0049의 5): 바깥과 주고받는 각(받는 궤적, 내는 목표와 읽은 각, 직교
//!   조그의 자세)은 실제 관절 각이고, 안(따르는 목표, 처짐 보정, 앞당김, 서보 값의 한계, 관절 조그)은 서보 각이다.
//!   궤적은 받을 때 점마다 서보 각으로 바꾼다: 속도 한계는 바꾸기 전에, 첫 점과 서보 값의 한계는 바꾼 뒤에 본다.

use horibot_kinematics::statics::Payload;
use horibot_servo::feetech::ServoBus;
use horibot_servo::feetech::registers::{self as reg, Register};
use rsruckig::prelude::*;

use crate::correction::Correction;
pub use crate::heat::READING_TICKS;
use crate::heat::{Level, Limits, Monitor};
use crate::joints::{Joints, MAX_FAILURES, Snapshot};
use crate::kinematics::Kinematics;
use crate::settings::{Balance, GripperSettings, JointMotion, Lead, LoopSettings, RAD_PER_STEP};

/// 조그 명령이 이 시간 [s] 안에 다시 오지 않으면 멈춘다 (펜던트나 게임패드가 누르는 동안 거듭 보낸다).
/// 임시 값이다: 펜던트 기기에서 파이까지 왕복 시간을 잰 뒤 정한다 (0023)
pub const JOG_TIMEOUT: f64 = 0.2;
/// 조그가 소프트 한계 앞에서 남기는 여유 [rad]
const JOG_MARGIN: f64 = 0.01;
/// 직교 조그의 감쇠 최소 제곱 감쇠 (특이 자세 가까이에서 관절 속도를 누른다)
const CARTESIAN_DAMPING: f64 = 0.02;
/// 늦은 박자도 이 시간 [s]까지만 진행한다 (박자가 밀려도 목표가 한 번에 크게 뛰지 않게)
pub const MAX_TICK: f64 = 0.05;
/// 한 박자에 팔 관절 목표가 바뀌어도 되는 양: 속도 한계 × 박자 길이의 이 배수. 넘으면 위층의 잘못이라 고장으로 본다
const STEP_ALLOWANCE: f64 = 1.5;
/// 궤적 검사의 속도 여유 (비율). 계획기는 한계에 붙여 궤적을 만들어서, 시각을 박자의 배수로 셀 때 끝자리 오차가 난다
const SPEED_TOLERANCE: f64 = 1e-9;
/// 그리퍼가 막혀 멈췄다고 보는 박자 수 (위치가 한 칸 안에서 그대로)
const GRIP_STILL_TICKS: u32 = 3;
/// 쥔 채 팔이 이만큼 서 있으면 [s] 쥐는 힘을 낮춘다 ([`RunLoop::ease_grip`])
const EASE_AFTER_S: f64 = 5.0;
/// 토크 한도를 쓰고 나서 읽은 값과 다시 견주기까지 [s]: 서보는 쓴 값을 몇 ms 뒤에 반영한다
const EASE_RETRY_S: f64 = 0.1;
/// 처짐 보정이 쌓지 않는 차이 [서보 칸]: 읽은 위치가 목표(서보 값으로 반올림하면 1칸 안)에 들면 더 밀지 않는다.
/// 1칸 안의 차이까지 쌓으면 보정이 정지 마찰을 넘을 때까지 커졌다가 한 번에 뛰어 목표를 지나친다 (2026-11-28 첫
/// 측정에서 J1이 -1칸에서 +4칸으로 뛰었다, 0042). 처짐 기준(1칸)과 같은 폭이다
const SAG_DEADBAND_STEPS: f64 = 1.5;
/// 처짐 보정에서 목표가 서 있다고 보는 한 박자의 변화 [rad]. 궤적에서 움직이지 않는 관절은 같은 값이 나오지만,
/// 계산 끝자리만큼은 봐준다 (한 칸은 1.5e-3 rad)
const STILL_RAD: f64 = 1e-9;
/// 출발 밀어 주기는 서보에 쓰는 목표(목표 + 앞당김)가 읽은 위치를 움직이는 쪽으로 이만큼 [서보 칸] 넘게 앞설 때만
/// 민다: 관절이 따라오고 있거나 이미 앞서 있으면 밀지 않는다. 버티는 관절은 처짐 보정의 불감대(1.5칸)만큼 목표에서
/// 떨어져 있을 수 있어 그보다 크게 둔다. 2026-11-29 확인 판에서 목표가 1칸만 간 J1(쉬는 자세 → 쉬는 자세 위)을 밀어
/// 13칸 어긋나게 했다 (0042)
const BREAKAWAY_LAG_STEPS: f64 = 2.0;
/// 관절이 새 쪽으로 이만큼 [서보 칸] 움직이면 더 밀지 않는다: 마찰을 넘은 관절은 첫 칸을 기어가다 빨라진다.
/// 2칸 움직일 때까지 밀면 그사이 9칸을 더 밀어, 움직이는 내내 목표를 앞섰다 (2026-11-29 확인 판, 0042)
const BREAKAWAY_STARTED_STEPS: f64 = 1.0;
/// 관절이 새 쪽으로 이만큼 [서보 칸] 움직이면 출발로 보고, 이번 움직임에서는 다시 밀지 않는다 (출발 지연을 잴 때와
/// 같은 2칸, 0042)
const BREAKAWAY_MOVED_STEPS: f64 = 2.0;
/// 기억한 마찰의 끝은 그 뒤 팔 자세(관절 목표)가 이만큼 [rad] 넘게 바뀌지 않았을 때만 쓴다: 끝에는 무게를 버티는 몫이
/// 들어 있고 무게 몫은 자세마다 다르다 (2026-11-29 기록에서 J3이 - 쪽으로 와 섰을 때의 보정이 70°에서 -13.5칸,
/// 110°에서 -7칸, 0042). 세운 축으로 도는 관절([`VERTICAL_JOINT`])은 보지 않는다
const EDGE_POSE_RAD: f64 = 5.0 * std::f64::consts::PI / 180.0;
/// 세운 축(기구학의 z)으로 도는 관절: 돌려도 어느 관절의 무게 몫도 바뀌지 않고, 제 마찰의 끝에도 무게 몫이 없다
const VERTICAL_JOINT: &str = "j1";
/// 버티는 관절이 마찰 폭을 건널 때 그쪽 끝에서 이만큼 [서보 칸] 앞에서 멈추고 나머지는 처짐 보정이 쌓는다: 끝은
/// 그때의 자세와 마찰에서 잰 값이라 조금 어긋날 수 있다
const CROSS_MARGIN_STEPS: f64 = 2.0;
/// 균형 자세의 게인을 쓰지 못했을 때 다시 써 보기까지 [s]
const BALANCE_RETRY_S: f64 = 0.5;
/// 게인을 바꿀 때 처짐 보정에 옮기는 가장 큰 양 [rad] (0.5°): 이미 떨고 있을 때 바꾸면 그 박자의 차이가 커서, 다 옮기면
/// 팔이 튄다
const BALANCE_CARRY_RAD: f64 = 0.5 * std::f64::consts::PI / 180.0;
/// 시간이 붙은 관절 궤적: 점마다 시작에서의 시각 [s]과 관절 각 [rad] (루프의 관절 순서).
#[derive(Debug, Clone, PartialEq)]
pub struct Trajectory {
    pub points: Vec<(f64, Vec<f64>)>,
}

/// 지킴이 있는 직선의 기준 (docs/decisions/0050-application-path.md의 9): 위층이 궤적을 넣은 뒤
/// [`RunLoop::guard`]로 단다.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LineGuard {
    /// 팔 관절 하나라도 부하가 직선을 시작할 때보다 이만큼 [%] 넘게 바뀌면(어느 쪽이든) 선다
    pub load_change: Option<f64>,
    /// 팔 관절 하나라도 목표보다 이만큼 [rad] 넘게 뒤처지면 선다
    pub lag: Option<f64>,
}

/// 지킴이가 본 기준.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GuardSign {
    /// 부하가 바뀌었다
    Load,
    /// 목표보다 뒤처졌다
    Lag,
}

/// 지킴이에 걸린 까닭 ([`RunLoop::take_guard_hit`]).
#[derive(Debug, Clone, PartialEq)]
pub struct GuardHit {
    pub sign: GuardSign,
    /// 기준을 넘은 팔 관절의 차례 (0부터, 궤적의 관절 순서)
    pub index: usize,
    /// 넘은 값: 부하면 [%], 뒤처짐이면 [rad]
    pub value: f64,
    /// 그 기준 (단위는 값과 같다)
    pub limit: f64,
    /// 걸린 박자에 읽은 팔 관절 각 [rad] ([`RunLoop::measured`]와 같다)
    pub measured: Vec<Option<f64>>,
}

/// 지키는 중인 지킴이.
#[derive(Debug, Clone, PartialEq)]
struct GuardWatch {
    guard: LineGuard,
    /// 직선을 시작할 때 읽은 팔 관절의 부하 [%] (궤적의 관절 순서)
    start_load: Vec<Option<f64>>,
}

/// 실행 루프에 단 관절 각 보정: 보정 값, 버팀 토크를 셈할 설계 기구학, 든 짐.
#[derive(Debug, Clone)]
struct AngleCorrection {
    correction: Correction,
    design: Kinematics,
    payload: Option<Payload>,
}

impl AngleCorrection {
    fn to_joint(&self, servo: &[f64]) -> Option<[f64; 6]> {
        let servo: [f64; 6] = servo.try_into().ok()?;
        Some(self.correction.actual(&self.design, &servo, self.payload))
    }

    fn to_servo(&self, joint: &[f64], start: Option<&[f64; 6]>) -> Result<[f64; 6], String> {
        let joint: [f64; 6] = joint
            .try_into()
            .map_err(|_| format!("관절 각 보정은 관절 여섯을 본다: {}개", joint.len()))?;
        self.correction
            .servo_for(&self.design, &joint, self.payload, start)
    }
}

/// 균형 자세의 게인을 보는 관절 하나 ([`RunLoop::watch_balance`]).
#[derive(Debug, Clone)]
struct BalanceWatch {
    balance: Balance,
    /// 지금 서보에 균형 자세의 게인을 써 두었다
    soft: bool,
    /// 쓰지 못한 뒤 다시 써 보기까지 남은 시간 [s]
    wait: f64,
}

/// 루프의 상태.
#[derive(Debug, Clone, PartialEq)]
pub enum Mode {
    /// 목표를 붙잡고 있다
    Holding,
    /// 궤적을 따라간다
    Moving,
    /// 정지 명령으로 같은 길에서 감속하는 중
    Stopping,
    /// 멈춤: 같은 길에서 감속해 서는 중이거나 선 채 궤적을 두고 버틴다 ([`RunLoop::pause`])
    Paused,
    /// 관절 조그 중
    Jogging,
    /// 토크를 끈 채 식힌다 ([`RunLoop::cool_off`]): 서보를 읽어 온도만 보고, 목표를 쓰지 않고 꺼진 토크를 고장으로
    /// 보지 않는다. 팔은 쉬는 자세로 받침에 앉아 있다. [`RunLoop::cool_on`]으로 다시 켜고 붙잡는다
    Cooling,
    /// 고장: 팔 관절을 앞당김 없이 읽은 자리에 세우는 목표를 한 번 쓴 뒤로는 새 목표를 쓰지 않는다. 사람이 풀기
    /// 전에는 궤적을 받지 않는다
    Fault(String),
}

/// 고장의 갈래 ([`RunLoop::fault_kind`]): 컨트롤러 서비스가 보호 정지와 고장을 가르고 이벤트의 까닭으로 낸다
/// (docs/decisions/0047-controller-service.md의 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultKind {
    /// 서보 보호 비트
    Protection,
    /// 토크가 꺼졌다 (서보 전원이 꺼졌다 켜졌다)
    TorqueLost,
    /// 잇단 통신 실패, 목표를 쓰지 못함
    Comms,
    /// 막혔거나 부딪혔다: 따라가기 오차나 부하가 기준을 넘은 채 시간이 지났다
    Effort,
    /// 실행 루프의 검사 (박자 길이, 목표가 한 박자에 너무 크게 바뀜, 궤적 계산)
    Loop,
}

/// 그리퍼의 상태.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Grip {
    /// 명령을 기다린다
    Idle,
    /// 목표 폭으로 가는 중
    Moving,
    /// 목표 폭에 닿았다 (가는 길에 막힌 것이 없었다). 열림 폭 [mm]
    Reached(f64),
    /// 목표 폭 전에 막혀 부하가 올랐다: 잡았다. 열림 폭 [mm]
    Grasped(f64),
}

struct Gripper {
    id: u8,
    /// 피니언 반지름 [mm]: 열림 폭 = 2 × 반지름 × 각
    radius: f64,
    max_width: f64,
    /// 열고 닫는 빠르기 [mm/s]
    speed: f64,
    tolerance: f64,
    /// 지금 쓰는 목표 각 [rad] (닫은 자리에서)
    goal: f64,
    /// 가려는 열림 폭 [mm]
    target: f64,
    state: Grip,
    /// 지난 박자에 읽은 위치 (서보 값)
    last_position: Option<i32>,
    /// 위치가 한 칸 안에서 그대로인 박자 수 (막혀 멈췄는지 본다)
    still_ticks: u32,
    /// 잡을 때와 팔이 움직일 때의 토크 한도 (서보 값, 0.1 %)
    force: i32,
    /// 쥔 채 팔이 서 있을 때의 토크 한도
    hold: i32,
    /// 쥔 채 팔이 서 있은 시간 [s]
    rested: f64,
    /// 토크 한도를 다시 견주기까지 남은 시간 [s]
    wait: f64,
}

/// 출발 밀어 주기가 보는 관절 하나: 목표가 이쪽으로 움직이기 시작했다 ([`RunLoop::correct_sag`]).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Breaking {
    /// 움직이는 쪽 (+1, -1)
    side: f64,
    /// 움직이기 시작할 때 읽은 위치 [rad]
    measured_from: f64,
    /// 관절이 출발했다: 이번 움직임에서는 더 밀지 않는다
    started: bool,
}

/// 기억한 마찰의 끝 하나 ([`RunLoop`]의 `edges`).
#[derive(Debug, Clone, PartialEq)]
struct Edge {
    /// 그때의 처짐 보정 [rad]
    correction: f64,
    /// 그때의 목표 [rad] (관절 순서): 자세가 [`EDGE_POSE_RAD`] 넘게 바뀌면 쓰지 않는다
    pose: Vec<f64>,
}

/// 버티는 관절의 마찰 폭 건너기 ([`RunLoop::cross`]): 한 번 버티는 동안 한 번만 한다.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Crossing {
    /// 이번 버티기에서 아직 건너지 않았다
    Ready,
    /// 보정을 `side` 쪽 마찰의 끝 가까이로 옮기는 중. `measured_from`은 시작할 때 읽은 위치 [rad]
    Going { side: f64, measured_from: f64 },
    /// 건넜다: 이번 버티기에서는 처짐 보정만 쌓는다 (오가지 않게)
    Done,
}

/// 쪽(+1, -1)마다의 칸 번호 ([`RunLoop`]의 `edges`).
fn side_slot(side: f64) -> usize {
    usize::from(side > 0.0)
}

/// 읽은 위치 `from`에서 `to`까지 [rad] `side` 쪽으로 움직인 서보 칸 수. 읽은 위치는 서보 칸이라 정수로 센다: 각의
/// 차이를 그대로 견주면 끝자리 오차로 1칸이 1칸보다 조금 작게 나와(0.9999…칸), 1칸 움직임을 2칸에서야 알아보기도
/// 한다 (2026-11-29 확인 판의 J2는 1칸 움직인 뒤에도 출발 밀어 주기를 3박자 더 했다, 0042).
fn steps_moved(from: f64, to: f64, side: f64) -> f64 {
    ((to - from) * side / RAD_PER_STEP).round()
}

/// 조그의 상태: 루프 안의 온라인 궤적 생성기 (속도 제어).
struct Jog {
    otg: Ruckig<0, ThrowErrorHandler>,
    input: InputParameter<0>,
    output: OutputParameter<0>,
    /// 생성기를 만든 박자 길이 [s]. 박자 길이가 바뀌면 다시 만든다
    dt: f64,
    /// 사람이 준 관절 속도 [rad/s]
    requested: Vec<f64>,
    /// 소프트 한계 앞에 세우려고 위치 제어로 바꾼 관절과 그 한계의 쪽 (위 +1, 아래 -1, 아니면 0)
    at_limit: Vec<f64>,
    /// 마지막 조그 명령 뒤로 흐른 시간 [s]
    since: f64,
    /// 직교 조그의 손끝 속도 [vx, vy, vz, wx, wy, wz] (베이스 좌표계). 있으면 박자마다 관절 속도로 바꾼다
    cartesian: Option<[f64; 6]>,
}

struct Playing {
    trajectory: Trajectory,
    /// 궤적 안의 시각 [s]
    time: f64,
    /// 관절마다 궤적에서 가장 빠른 속도 [rad/s] (재생 빠르기를 얼마나 빨리 바꿀지 정한다)
    peaks: Vec<f64>,
    /// 지난 박자에 쓴 구간의 끝 점 (시각은 늘기만 하므로 거기서부터 찾는다)
    cursor: usize,
    /// 재생 빠르기: 궤적 시각이 흐르는 빠르기 (1이면 궤적 그대로, 0이면 선다)
    rate: f64,
    /// 재생 빠르기를 바꾸는 중이면 그 생성기
    ramp: Option<Ramp>,
    /// 재생 빠르기가 0에 닿으면 궤적을 버리고 붙잡는다 (정지). 아니면 궤적을 두고 버틴다 (멈춤)
    ending: bool,
}

/// 재생 빠르기를 바꾸는 생성기 (정지, 멈춤, 이어서, 속도 비율): rsruckig로 지금 빠르기에서 가는 빠르기까지 옮긴다.
/// 관절 속도는 궤적의 관절 속도 × 재생 빠르기라서, 재생 빠르기의 가속·저크 한계를 관절마다 한계 / 그 관절의 궤적에서
/// 가장 빠른 속도의 가장 작은 값으로 두면 관절의 가속과 저크가 한계를 크게 넘지 않는다. 0으로 가면(정지, 멈춤) 저크는
/// 정지의 저크다 ([`JointMotion::stop_jerk`]).
struct Ramp {
    otg: Ruckig<0, ThrowErrorHandler>,
    input: InputParameter<0>,
    output: OutputParameter<0>,
    /// 생성기를 만든 박자 길이 [s]
    dt: f64,
    /// 가는 빠르기
    target: f64,
}

/// 실행 루프.
pub struct RunLoop<B: ServoBus> {
    joints: Joints<B>,
    /// 팔 관절의 서보 ID (궤적의 관절 순서)
    ids: Vec<u8>,
    settings: LoopSettings,
    /// 팔 관절마다 이동 한계 (궤적의 관절 순서, 0032의 관절마다 이동 한계): 궤적과 박자의 검사, 정지, 따라가기 기준
    motions: Vec<JointMotion>,
    /// 팔 관절마다 사람 쪽 한계 (조그, [`LoopSettings::human`])
    human: Vec<JointMotion>,
    gripper: Option<Gripper>,
    /// 토크 끄기에서 같이 끌, 실행 루프에 없는 서보 (그리퍼를 쓰지 않는 순서가 앞 판이 켜 둔 그리퍼를 끈다)
    release_also: Option<u8>,
    /// 지금 따르는 목표 [rad] (관절 순서, 서보 각)
    following: Vec<f64>,
    /// 바깥에 내는 목표 [rad] (관절 순서): 관절 각 보정이 있으면 targets의 실제 관절 각, 없으면 targets와 같다
    joint_targets: Vec<f64>,
    /// 관절 각 보정 (0049의 5). 팔 관절이 j1~j6 여섯일 때만 단다
    angle_correction: Option<AngleCorrection>,
    /// 처짐 보정 [rad]: 서보에 쓰는 목표는 targets + corrections (+ 앞당김)다
    corrections: Vec<f64>,
    /// 관절마다 처짐 보정이 마지막으로 옮겨 간 쪽 (+1, -1, 모르면 0): 보정은 그쪽 마찰을 넘긴 자리에 남는다
    pushed: Vec<f64>,
    /// 관절마다 마지막으로 움직인 쪽 (+1, -1, 아직 움직이지 않았으면 0)
    moved_side: Vec<f64>,
    /// 관절마다 쪽(-, +)별로, 그쪽으로 움직인 뒤 그쪽으로 밀어 목표에 섰을 때의 처짐 보정과 그때의 자세 (그쪽 마찰의
    /// 끝). 출발 밀어 주기와 마찰 폭 건너기가 여기까지만 민다 ([`RunLoop::edge`])
    edges: Vec<[Option<Edge>; 2]>,
    /// 관절마다 출발 밀어 주기가 보는 움직임
    breaking: Vec<Option<Breaking>>,
    /// 관절마다 이번 버티기의 마찰 폭 건너기
    crossing: Vec<Crossing>,
    /// 관절마다 균형 자세의 게인 (0042의 균형 자세의 떨림). 로봇 설정에 적지 않은 관절은 없다
    balances: Vec<Option<BalanceWatch>>,
    /// 균형 자세의 게인을 쓴다 ([`RunLoop::set_balance`])
    balancing: bool,
    /// 위층이 가져가 기록에 남길 글 ([`RunLoop::take_notes`])
    notes: Vec<String>,
    /// 관절마다 세운 축으로 도는지 ([`VERTICAL_JOINT`])
    vertical: Vec<bool>,
    /// 이번 박자의 앞당김 [rad] (관절 순서): 궤적에서 앞당김 시간 뒤의 자리 - 목표. 궤적을 재생하지 않으면 0
    leads: Vec<f64>,
    /// 팔 관절마다 목표 앞당김 (관절 순서, 0042의 D, 0032의 관절마다 이동 한계 3): 움직이는 동안 서보에 쓰는 목표를
    /// 궤적에서 그 관절의 목표 속도에 따른 시간만큼 앞의 자리에 둔다. 0이면 끈다
    lead: Vec<Lead>,
    /// 마지막 박자에 읽은 상태
    states: Vec<(u8, Snapshot)>,
    /// 서보마다 온도와 전압의 판단 값(가운데 값 창)과 쉬는 까닭. 쉬는 까닭이 있으면 새 궤적과 조그를 받지 않는다
    /// (위층이 허락한 움직임만 받는다, [`RunLoop::pass_heat`])
    heat: Monitor,
    /// 위층이 뜨거워도 가라고 허락했다 ([`RunLoop::pass_heat`])
    heat_pass: bool,
    playing: Option<Playing>,
    /// 속도 비율 (0보다 크고 1 이하): 재생 빠르기의 위 끝 ([`RunLoop::set_speed`])
    speed: f64,
    mode: Mode,
    /// 고장이면 그 갈래와 서보 ID
    fault_kind: Option<(FaultKind, Option<u8>)>,
    jog: Option<Jog>,
    /// 직교 조그에 쓰는 기구학 (팔 관절이 여섯일 때)
    kinematics: Option<Kinematics>,
    /// 상태를 읽지 못한 박자가 잇달아 몇 번인지
    missed: u64,
    /// 조그를 세운 까닭. 있으면 조그 명령을 한 번 뗄 때까지(0을 보내거나 [`JOG_TIMEOUT`] 넘게 보내지 않음) 받지
    /// 않는다: 정지 버튼을 누른 뒤 조그 버튼을 누른 채 두어도 다시 움직이지 않는다
    jog_latch: Option<String>,
    /// 마지막 조그 명령 뒤로 흐른 시간 [s]
    since_jog_command: f64,
    /// 팔 관절마다 쓴 목표에서 따라가기 오차를 넘어 벗어난 채 흐른 시간 [s]
    lagging: Vec<f64>,
    /// 팔 관절마다 부하가 기준 이상인 채 흐른 시간 [s]
    straining: Vec<f64>,
    /// 지키는 중인 지킴이 (지킴이 있는 직선, 0050의 9)
    guard: Option<GuardWatch>,
    /// 지킴이에 걸린 까닭: 위층이 가져갈 때까지 둔다 (새 궤적을 받으면 버린다)
    guard_hit: Option<GuardHit>,
    /// 지킴이에 걸려 선 뒤에는 처짐 보정을 쌓지 않는다 (더 밀지 않는다). 새 궤적이나 조그를 시작하면 푼다
    sag_held: bool,
}

impl<B: ServoBus> RunLoop<B> {
    /// 관절 층의 서보를 모두 켜거나 이어받고(0009의 시작 절차), 지금 목표를 붙잡는다. 영점을 잰 로봇 관절만
    /// 받는다. 그리퍼가 있으면 그 서보도 관절 층에 있어야 한다.
    pub fn start(
        joints: Joints<B>,
        settings: LoopSettings,
        gripper: Option<&GripperSettings>,
    ) -> Result<Self, String> {
        Self::try_start(joints, settings, gripper).map_err(|(_, error)| error)
    }

    /// [`RunLoop::start`]처럼 세우되, 세우지 못하면 관절 층을 돌려준다: 컨트롤러 서비스는 같은 버스로 꺼짐에 돌아가
    /// 서보를 계속 읽는다 (0047의 2). 몇 서보만 켠 뒤 실패했으면 그 서보는 켜진 채다 (부르는 쪽이 끈다).
    pub fn try_start(
        mut joints: Joints<B>,
        settings: LoopSettings,
        gripper: Option<&GripperSettings>,
    ) -> Result<Self, (Joints<B>, String)> {
        let all = joints.ids();
        let gripper_id = gripper.map(|g| g.joint.id);
        // 팔 관절마다 이동 한계 (0032의 관절마다 이동 한계): 서보 안 상한이 그 한계를 따라가야 한다
        let mut motions = Vec::new();
        let mut human = Vec::new();
        for &id in all.iter().filter(|&&id| Some(id) != gripper_id) {
            let (servo, caps) = match (joints.servo(id), joints.caps_of(id)) {
                (Ok(servo), Ok(caps)) => (servo, caps),
                (Err(error), _) | (_, Err(error)) => return Err((joints, error)),
            };
            let motion = settings.motion(&servo.limits);
            if !caps.keeps_up_with(motion.speed, motion.acceleration) {
                let error = format!(
                    "{}: 서보 상한(속도 {} step/s, 가속 {} × 100 step/s²)이 그 관절의 이동 한계보다 낮다: \
                     Caps::for_loop로 연다",
                    servo.name, caps.speed, caps.acceleration
                );
                return Err((joints, error));
            }
            motions.push(motion);
            human.push(settings.human(&servo.limits));
        }
        if let Some(id) = gripper_id
            && !all.contains(&id)
        {
            return Err((joints, format!("그리퍼 서보 {id}가 관절 층에 없다")));
        }
        for &id in &all {
            match joints.servo(id) {
                Ok(servo) if servo.is_bench() => {
                    let error = format!("서보 {id}: 실행 루프는 영점을 잰 로봇 관절만 다룬다");
                    return Err((joints, error));
                }
                Ok(_) => {}
                Err(error) => return Err((joints, error)),
            }
            if let Err(error) = joints.enable(id) {
                return Err((joints, error));
            }
        }
        let ids: Vec<u8> = all
            .into_iter()
            .filter(|&id| Some(id) != gripper_id)
            .collect();
        // 균형 자세의 게인: 앞 컨트롤러가 그 자세에서 끊겼으면 서보에 남은 것을 이어받는다
        let mut balances = Vec::with_capacity(ids.len());
        for &id in &ids {
            let balance = joints
                .servo(id)
                .ok()
                .and_then(|servo| servo.balance.clone());
            let Some(balance) = balance else {
                balances.push(None);
                continue;
            };
            let registers: Vec<Register> = balance.soft.iter().map(|&(r, _)| r).collect();
            match joints.read(id, &registers) {
                Ok(values) => balances.push(Some(BalanceWatch {
                    soft: values == balance.soft,
                    balance,
                    wait: 0.0,
                })),
                Err(error) => return Err((joints, error)),
            }
        }
        let gripper = gripper.map(|g| Gripper {
            id: g.joint.id,
            radius: g.pinion_radius,
            max_width: g.max_width,
            speed: g.speed,
            tolerance: g.grasp_tolerance,
            goal: 0.0,
            target: 0.0,
            state: Grip::Idle,
            last_position: None,
            still_ticks: 0,
            force: g
                .joint
                .torque_limit
                .map_or(settings.torque_cap, |limit| limit.min(settings.torque_cap)),
            hold: g.hold.min(settings.torque_cap),
            rested: 0.0,
            wait: 0.0,
        });
        let lead = motions.iter().map(|motion| motion.lead).collect();
        let mut run = Self {
            joints,
            ids,
            settings,
            motions,
            human,
            gripper,
            release_also: None,
            following: Vec::new(),
            joint_targets: Vec::new(),
            angle_correction: None,
            corrections: Vec::new(),
            pushed: Vec::new(),
            moved_side: Vec::new(),
            edges: Vec::new(),
            breaking: Vec::new(),
            crossing: Vec::new(),
            balances,
            balancing: true,
            notes: Vec::new(),
            vertical: Vec::new(),
            leads: Vec::new(),
            lead,
            states: Vec::new(),
            heat: Monitor::new(),
            heat_pass: false,
            playing: None,
            speed: 1.0,
            mode: Mode::Holding,
            fault_kind: None,
            jog: None,
            kinematics: None,
            missed: 0,
            jog_latch: None,
            since_jog_command: f64::INFINITY,
            lagging: Vec::new(),
            straining: Vec::new(),
            guard: None,
            guard_hit: None,
            sag_held: false,
        };
        match run.hold_present_goals() {
            Ok(()) => Ok(run),
            Err(error) => Err((run.joints, error)),
        }
    }

    /// 팔 관절마다 읽은 각 [rad] (관절 순서): 관절 각 보정이 있으면 실제 관절 각이다. 영점이 없거나 아직 읽지 못한
    /// 관절은 없다 (보정이 있으면 여섯을 다 읽어야 셈한다).
    pub fn measured(&self) -> Vec<Option<f64>> {
        let servo: Vec<Option<f64>> = self.ids.iter().map(|&id| self.angle_now(id)).collect();
        let Some(correction) = &self.angle_correction else {
            return servo;
        };
        let read: Option<Vec<f64>> = servo.iter().copied().collect();
        match read.as_deref().and_then(|read| correction.to_joint(read)) {
            Some(joint) => joint.iter().map(|&v| Some(v)).collect(),
            None => vec![None; self.ids.len()],
        }
    }

    /// 팔 관절이 j1~j6 여섯이고 그 순서인지 본다 (기구학과 관절 각 보정의 관절 순서).
    fn arm_in_order(&self, what: &str) -> Result<(), String> {
        if self.ids.len() != 6 {
            return Err(format!(
                "{what}은 팔 관절 여섯이 있어야 한다: {}개",
                self.ids.len()
            ));
        }
        let names: Vec<String> = self.ids.iter().map(|&id| self.name(id)).collect();
        if names
            .iter()
            .zip(["j1", "j2", "j3", "j4", "j5", "j6"])
            .any(|(name, expected)| name != expected)
        {
            return Err(format!("{what}은 관절이 j1~j6 순서여야 한다: {names:?}"));
        }
        Ok(())
    }

    /// 직교 조그에 쓸 기구학을 준다. 팔 관절이 j1~j6 여섯이고 그 순서여야 한다 (기구학의 관절 순서).
    pub fn set_kinematics(&mut self, kinematics: Kinematics) -> Result<(), String> {
        self.arm_in_order("직교 조그")?;
        self.kinematics = Some(kinematics);
        Ok(())
    }

    /// 관절 각 보정을 단다 (0049의 5). `design`은 버팀 토크를 셈할 설계 기구학이다 (축 기울기는 보지 않는다). 팔
    /// 관절이 j1~j6 여섯이고 그 순서여야 한다. 붙잡고 있을 때만 받는다: 따르는 서보 목표는 그대로 두고 바깥에 내는
    /// 목표만 실제 관절 각이 된다 (움직이지 않는다). 보정이 없으면 뗀다.
    pub fn set_correction(
        &mut self,
        correction: Correction,
        design: Kinematics,
    ) -> Result<(), String> {
        if self.mode != Mode::Holding {
            return Err("관절 각 보정은 붙잡고 있을 때 단다".to_owned());
        }
        if !correction.active() {
            self.angle_correction = None;
            self.refresh_joint_targets();
            return Ok(());
        }
        self.arm_in_order("관절 각 보정")?;
        self.angle_correction = Some(AngleCorrection {
            correction,
            design,
            payload: None,
        });
        self.refresh_joint_targets();
        Ok(())
    }

    /// 단 관절 각 보정의 지문 (보정이 없으면 없다).
    pub fn correction_fingerprint(&self) -> Option<&str> {
        self.angle_correction
            .as_ref()
            .map(|c| c.correction.fingerprint())
    }

    /// 링크 6에 든 짐을 알린다 (관절 각 보정의 버팀 토크에 더한다). 붙잡고 있을 때만 받는다: 짐이 바뀌면 같은 실제
    /// 관절 각의 서보 각이 바뀌어, 따르는 서보 목표를 그 자리에서 다시 셈한다 (짐을 잡은 순간 처지는 몫을 메운다).
    pub fn set_payload(&mut self, payload: Option<Payload>) -> Result<(), String> {
        if self.mode != Mode::Holding {
            return Err("든 짐은 붙잡고 있을 때 알린다".to_owned());
        }
        let Some(correction) = &mut self.angle_correction else {
            return Ok(());
        };
        let joint = self.joint_targets.clone();
        correction.payload = payload;
        let servo = correction.to_servo(&joint, None)?;
        self.following = servo.to_vec();
        self.refresh_joint_targets();
        Ok(())
    }

    /// 바깥에 내는 목표를 따르는 서보 목표에서 다시 셈한다.
    fn refresh_joint_targets(&mut self) {
        self.joint_targets = match &self.angle_correction {
            Some(correction) => correction
                .to_joint(&self.following)
                .map_or_else(|| self.following.clone(), |joint| joint.to_vec()),
            None => self.following.clone(),
        };
    }

    pub fn mode(&self) -> &Mode {
        &self.mode
    }

    /// 지금 따르는 목표 [rad] (관절 순서). 처짐 보정은 빠져 있다. 관절 각 보정이 있으면 실제 관절 각이다.
    pub fn targets(&self) -> &[f64] {
        &self.joint_targets
    }

    /// 지금 따르는 서보 목표 [rad] (관절 순서, 서보 각). 처짐 보정은 빠져 있다.
    pub fn servo_targets(&self) -> &[f64] {
        &self.following
    }

    /// 처짐 보정 이득 [1/s].
    pub fn sag_gain(&self) -> f64 {
        self.settings.sag_gain
    }

    /// 처짐 보정 이득을 바꾼다 (0042의 시험 값). 쌓인 보정은 그대로 둔다: 지우면 서보에 쓰는 목표가 그만큼 뛴다.
    /// 이득을 0으로 내리면 보정은 그 값에서 더 쌓이지 않는다.
    pub fn set_sag_gain(&mut self, gain: f64) {
        self.settings.sag_gain = gain;
    }

    /// 출발 밀어 주기의 빠르기 [rad/s].
    pub fn sag_breakaway(&self) -> f64 {
        self.settings.sag_breakaway
    }

    /// 출발 밀어 주기의 빠르기를 바꾼다 (0042의 시험 값 `sag_breakaway_deg_s`). 0이면 끈다: 하던 밀어 주기는 그
    /// 자리에서 멈추고, 옮긴 보정은 그대로 둔다.
    pub fn set_sag_breakaway(&mut self, rate: f64) {
        self.settings.sag_breakaway = rate;
    }

    /// 팔 관절마다 목표 앞당김 (관절 순서). 처음은 로봇 설정의 값이다 (0032의 관절마다 이동 한계 3).
    pub fn lead(&self) -> &[Lead] {
        &self.lead
    }

    /// 목표 앞당김을 바꾼다 (0042의 시험 값 `lead_s`): 모든 팔 관절이 빠르기와 상관없이 이 시간이다. 궤적을 재생하는
    /// 동안 서보에 쓰는 목표를 궤적에서 앞당김 시간만큼 뒤의 자리로 둔다 (정지 중이면 줄어드는 재생 빠르기만큼).
    /// 조그는 조그 궤적 생성기가 지금 명령대로 가면 그 시간 뒤에 있을 자리다. 서보가 차이에 비례해 힘을 내서 마찰만큼
    /// 뒤처지는 것을 미리 앞에 두어 줄이려는 것이다. 궤적 위의 자리라 끝점(조그는 설 자리)을 지나지 않는다: 목표 속도
    /// × 시간으로 두면 설 때 서보 목표가 끝점을 잠깐 지나 J2가 3칸 넘쳤다 (2026-11-29). 버틸 때는 0이다.
    pub fn set_lead(&mut self, seconds: f64) {
        self.lead = vec![Lead::constant(seconds); self.ids.len()];
    }

    /// 관절마다 목표 앞당김을 되돌린다 ([`RunLoop::lead`]로 읽어 둔 값: 시험 값을 되돌릴 때).
    pub fn restore_lead(&mut self, lead: &[Lead]) {
        self.lead = lead.to_vec();
    }

    /// 이번 박자의 앞당김 [rad] (관절 순서): 서보에 쓰는 목표는 목표 + 앞당김 + 처짐 보정이다. 조그 지킴이가 서보가
    /// 갈 수 있는 자리로 본다.
    pub fn leads(&self) -> &[f64] {
        &self.leads
    }

    /// 마지막 박자에 읽은 상태.
    pub fn states(&self) -> &[(u8, Snapshot)] {
        &self.states
    }

    /// 서보마다 판단에 쓰는 온도 [°C] (읽은 상태와 같은 순서): 최근 [`READING_TICKS`]박자에 읽은 값의 가운데
    /// 값이다. 한두 박자씩 튀어 읽힌 값으로는 알리거나 쉬지 않는다. 창이 차기 전에는 그때까지 읽은 값의 가운데
    /// 값이고, 실행 루프는 그 값으로 판단하지 않는다 ([`RunLoop::settled`]).
    pub fn temperatures(&self) -> &[(u8, i32)] {
        self.heat.temperatures()
    }

    /// 판단 값과 쉬는 까닭 ([`crate::heat`]): 상태의 온도와 열 칸, 토크를 끈 뒤 꺼짐의 읽기가 이어받는다.
    pub fn heat(&self) -> &Monitor {
        &self.heat
    }

    /// 위층이 허락한 움직임은 뜨거워도 간다: 켜 둔 동안에는 서보가 뜨거워 쉬는 중에도 궤적, 이어서, 조그를 받고,
    /// 가는 동안 쉬는 기준에 닿아도 팔과 그리퍼를 세우지 않는다. 버티는 짐이 큰 자세에서 서서 버티면 식지 않고 더
    /// 오르므로 쉬는 자세로 내리는 것이 식히는 길이고(2026-12-04, 0032의 온도), 손가락이 물체 사이에 있으면 먼저
    /// 빼야 한다. 무엇을 허락할지는 위층이 쥔다: 서비스의 쉬러 가기와 과열 정지에서 사람 쪽이 하는 조그·그리퍼 열기
    /// (0047), 순서의 `cooling = true`와 식히기 단계(0034). 꺼 두면 실행 루프가 마지막 보호로 세우고 받지 않는다.
    pub fn pass_heat(&mut self, on: bool) {
        self.heat_pass = on;
    }

    /// 위층이 뜨거워도 가라고 허락해 두었다 ([`RunLoop::pass_heat`]).
    pub fn passes_heat(&self) -> bool {
        self.heat_pass
    }

    /// 모든 서보의 판단 창([`READING_TICKS`]박자, 약 1초)이 다 차서 온도와 전압을 판단한다. 그 전에는 쉬지도
    /// 알리지도 않는다: 몇 박자만 읽은 가운데 값은 튀어 읽힌 값 하나에 흔들린다 (2026-11-28 처음 전원: 토크를 켜며
    /// 처음 읽은 J6이 45°C로 튀어, 그 값으로 창을 채우던 때 어깨 버티기가 시작하지 않았다). 시험 순서는 이것이
    /// 참이 될 때까지 버티며 기다렸다가 시작한다.
    pub fn settled(&self) -> bool {
        self.heat.settled()
    }

    /// 가장 뜨거운 서보와 판단에 쓰는 그 온도 [°C].
    pub fn hottest(&self) -> Option<(u8, i32)> {
        self.heat.hottest()
    }

    /// 서보가 뜨거워 쉬는 까닭. 쉬는 동안에는 새 궤적과 조그를 받지 않는다 (위층이 허락한 움직임만 받는다,
    /// [`RunLoop::pass_heat`]).
    pub fn resting(&self) -> Option<&str> {
        self.heat.resting()
    }

    /// 그리퍼의 열림 폭 [mm](마지막에 읽은 위치)과 상태. 그리퍼가 없으면 없다.
    pub fn gripper(&self) -> Option<(f64, Grip)> {
        let gripper = self.gripper.as_ref()?;
        let width = self.width_now(gripper.id, gripper.radius)?;
        Some((width, gripper.state))
    }

    /// 그리퍼의 가장 큰 열림 폭 [mm]. 그리퍼가 없으면 없다.
    pub fn gripper_max_width(&self) -> Option<f64> {
        self.gripper.as_ref().map(|gripper| gripper.max_width)
    }

    /// 그리퍼를 열림 폭 `width` [mm]로 움직인다. 가는 길에 막혀 부하가 오르면 잡은 것이다 (박스를 안에서
    /// 벌려 잡을 때도 같다, 0030). 고장이거나 토크를 끄고 식히는 중이면 받지 않는다. 서보가 뜨거워 쉬는 동안에는
    /// 세운다 (위층이 허락한 동안에는 세우지 않는다, [`RunLoop::pass_heat`]).
    pub fn grip(&mut self, width: f64) -> Result<(), String> {
        match &self.mode {
            Mode::Fault(reason) => {
                return Err(format!("고장이라 그리퍼를 움직이지 않는다: {reason}"));
            }
            Mode::Cooling => {
                return Err("토크를 끄고 식히는 중에는 그리퍼를 움직이지 않는다".to_owned());
            }
            _ => {}
        }
        let Some(gripper) = &mut self.gripper else {
            return Err("그리퍼가 없다".to_owned());
        };
        if !(width.is_finite() && (0.0..=gripper.max_width).contains(&width)) {
            return Err(format!("열림 폭은 0~{} mm다: {width}", gripper.max_width));
        }
        gripper.target = width;
        gripper.state = Grip::Moving;
        gripper.last_position = None;
        gripper.still_ticks = 0;
        Ok(())
    }

    /// 지금 알릴 것: 쉬는 까닭, 조그를 세운 까닭, 최대에 닿은 처짐 보정, 알림 기준에 닿은 온도, 기준보다 낮은 전압.
    /// 온도와 전압은 판단 창이 찬 뒤에 가운데 값으로 본다 ([`RunLoop::settled`]).
    pub fn warnings(&self) -> Vec<String> {
        let mut found: Vec<String> = self.heat.resting().map(str::to_owned).into_iter().collect();
        if let Some(reason) = &self.jog_latch {
            found.push(format!("{reason} (조그 명령을 한 번 뗀 뒤에 다시 받는다)"));
        }
        // 보정이 최대에 막히면 더 처질 때 목표에 닿지 못하는데, 따라가기 오차(6°)보다 작아 고장으로는 잡히지 않는다
        let max = self.settings.sag_max;
        for (&id, correction) in self.ids.iter().zip(&self.corrections) {
            if max > 0.0 && correction.abs() >= max - 1e-12 {
                found.push(format!(
                    "{}: 처짐 보정이 최대 {:.1}°에 닿았다 (더 처지면 목표에 닿지 못한다)",
                    self.name(id),
                    max.to_degrees()
                ));
            }
        }
        if !self.heat.settled() {
            return found;
        }
        for (id, temperature, voltage) in self.heat.judged() {
            let temperature = f64::from(temperature);
            if temperature >= self.settings.temperature_warn {
                found.push(format!(
                    "{}: 온도 {temperature}°C가 알림 기준 {}°C에 닿았다",
                    self.name(id),
                    self.settings.temperature_warn
                ));
            }
            let voltage = f64::from(voltage) / 10.0;
            if voltage < self.settings.voltage_warn {
                found.push(format!(
                    "{}: 전압 {voltage} V가 알림 기준 {} V보다 낮다",
                    self.name(id),
                    self.settings.voltage_warn
                ));
            }
        }
        found
    }

    /// 한 박자: 상태를 읽고, 검사하고, 그 시각의 목표를 쓴다. `dt`는 지난 박자에서 흐른 시간 [s]이다. 수가
    /// 아니거나 0 이하면 고장이고, [`MAX_TICK`]보다 길면 그만큼만 진행한다.
    pub fn tick(&mut self, dt: f64) -> &Mode {
        if !(dt.is_finite() && dt > 0.0) {
            self.fault(
                FaultKind::Loop,
                None,
                format!("박자 길이가 수가 아니거나 0 이하다: {dt} s"),
            );
            return &self.mode;
        }
        let dt = dt.min(MAX_TICK);
        self.since_jog_command += dt;
        match self.joints.read_all() {
            Ok(states) => {
                self.missed = 0;
                self.states = states;
                self.heat.observe(&self.states);
            }
            Err(e) => {
                // 이번 박자는 쓰지 않는다: 서보는 마지막 목표를 잡고 있다
                self.missed += 1;
                if self.missed >= MAX_FAILURES {
                    self.fault(
                        FaultKind::Comms,
                        None,
                        format!("{e} (박자 {}번 잇달아)", self.missed),
                    );
                }
                return &self.mode;
            }
        }
        if matches!(self.mode, Mode::Fault(_)) {
            return &self.mode;
        }
        if self.mode == Mode::Cooling {
            // 토크를 끄고 식히는 중: 온도만 본다. 꺼진 토크를 고장으로 보지 않고, 목표를 쓰지 않는다
            self.watch_heat();
            return &self.mode;
        }
        if let Some((kind, id, reason)) = self.check() {
            self.fault(kind, Some(id), reason);
            return &self.mode;
        }
        self.watch_heat();
        if let Some((index, reason)) = self.watch_effort(dt) {
            self.relax(index);
            self.fault(FaultKind::Effort, Some(self.ids[index]), reason);
            return &self.mode;
        }
        self.watch_guard();
        let before = self.following.clone();
        let advanced = if self.mode == Mode::Jogging {
            self.advance_jog(dt)
        } else {
            self.advance(dt)
        };
        if self.following != before {
            self.refresh_joint_targets();
        }
        if let Err(e) = advanced.and_then(|()| self.check_step(&before, dt)) {
            self.fault(FaultKind::Loop, None, e);
            return &self.mode;
        }
        self.watch_balance(dt);
        self.correct_sag(&before, dt);
        self.advance_gripper(dt);
        self.ease_grip(dt);
        if let Err(e) = self
            .goals()
            .and_then(|goals| self.joints.write_goals(&goals))
        {
            self.fault(FaultKind::Comms, None, e);
        }
        &self.mode
    }

    /// 고장의 갈래와 그 서보 ID (팔 전체의 일이면 없다). 고장이 아니면 없다.
    pub fn fault_kind(&self) -> Option<(FaultKind, Option<u8>)> {
        match self.mode {
            Mode::Fault(_) => self.fault_kind,
            _ => None,
        }
    }

    /// 실행 루프를 거두고 관절 층을 돌려준다: 토크를 끈 뒤([`RunLoop::release_all`]) 꺼진 서보를 다시 읽거나, 버스를
    /// 다른 일에 넘길 때 쓴다.
    pub fn into_joints(self) -> Joints<B> {
        self.joints
    }

    /// 관절 층 (읽기만: 버스의 시뮬레이션 시각을 볼 때).
    pub fn joints(&self) -> &Joints<B> {
        &self.joints
    }

    /// 궤적을 받는다. 붙잡고 있을 때만 받고, 첫 점이 지금 목표이고 모든 점이 한계 안이어야 한다. 아니면
    /// 실행 전에 통째로 거부한다 (0009). 서보가 뜨거워 쉬는 동안에는 받지 않는다 (위층이 허락한 동안에는 받는다,
    /// [`RunLoop::pass_heat`]). 궤적은 지금 속도 비율로 재생한다 (궤적은 선 채로 시작하므로 처음부터 그 빠르기여도
    /// 튀지 않는다).
    pub fn submit(&mut self, trajectory: Trajectory) -> Result<(), String> {
        match &self.mode {
            Mode::Holding => {}
            Mode::Fault(reason) => return Err(format!("고장이라 궤적을 받지 않는다: {reason}")),
            Mode::Moving | Mode::Stopping | Mode::Jogging => {
                return Err("움직이는 중에는 새 궤적을 받지 않는다 (정지한 뒤 보낸다)".to_owned());
            }
            Mode::Paused => {
                return Err(
                    "멈춤 중에는 새 궤적을 받지 않는다 (이어서 하거나 정지한 뒤 보낸다)".to_owned(),
                );
            }
            Mode::Cooling => {
                return Err("토크를 끄고 식히는 중에는 궤적을 받지 않는다".to_owned());
            }
        }
        if let Some(reason) = self.heat_block() {
            return Err(format!(
                "서보가 뜨거워 쉬는 중이라 궤적을 받지 않는다: {reason}"
            ));
        }
        let peaks = self.check_speeds(&trajectory)?;
        let trajectory = self.servo_trajectory(trajectory)?;
        self.check_trajectory(&trajectory)?;
        self.playing = Some(Playing {
            trajectory,
            time: 0.0,
            peaks,
            cursor: 1,
            rate: self.speed,
            ramp: None,
            ending: false,
        });
        self.guard = None;
        self.guard_hit = None;
        self.sag_held = false;
        self.mode = Mode::Moving;
        Ok(())
    }

    /// 지킴이를 단다 (0050의 9): 막 받은 궤적을 재생하는 동안 박자마다 팔 관절의 부하 바뀜과 뒤처짐을 보고, 기준을
    /// 넘으면 정지처럼 같은 길에서 감속해 선다. 부하는 지금(직선을 시작할 때) 읽은 값과 견주고, 뒤처짐은 따르는
    /// 목표와 읽은 위치의 차이다. 걸린 까닭은 [`RunLoop::take_guard_hit`]로 가져가고, 선 뒤에는 처짐 보정을 쌓지
    /// 않는다. 궤적을 재생하는 중일 때만 단다.
    pub fn guard(&mut self, guard: LineGuard) -> Result<(), String> {
        if self.mode != Mode::Moving {
            return Err("궤적을 재생하는 중이 아니라 지킴이를 달지 않는다".to_owned());
        }
        let valid = |value: Option<f64>| value.is_none_or(|v| v.is_finite() && v > 0.0);
        if (guard.load_change.is_none() && guard.lag.is_none())
            || !valid(guard.load_change)
            || !valid(guard.lag)
        {
            return Err(format!("지킴이 기준은 하나 이상이고 0보다 크다: {guard:?}"));
        }
        let start_load = self.ids.iter().map(|&id| self.load_now(id)).collect();
        self.guard = Some(GuardWatch { guard, start_load });
        self.guard_hit = None;
        Ok(())
    }

    /// 지킴이에 걸린 까닭을 가져간다 (한 번만 나온다).
    pub fn take_guard_hit(&mut self) -> Option<GuardHit> {
        self.guard_hit.take()
    }

    /// 마지막에 읽은 서보의 부하 [%].
    fn load_now(&self, id: u8) -> Option<f64> {
        self.states
            .iter()
            .find(|(known, _)| *known == id)
            .map(|(_, state)| f64::from(state.load) / 10.0)
    }

    /// 지킴이의 한 박자 ([`RunLoop::guard`]): 궤적을 재생하는 동안만 본다. 기준을 넘은 것이 여럿이면 기준에 견주어
    /// 가장 많이 넘은 것을 까닭으로 남긴다. 궤적이 끝났거나 버려졌으면 지킴이를 뗀다.
    fn watch_guard(&mut self) {
        if self.playing.is_none() {
            self.guard = None;
            return;
        }
        if self.mode != Mode::Moving {
            return;
        }
        let Some(watch) = &self.guard else {
            return;
        };
        let mut worst: Option<(f64, GuardHit)> = None;
        for (index, &id) in self.ids.iter().enumerate() {
            let load = match (watch.guard.load_change, watch.start_load.get(index)) {
                (Some(limit), Some(&Some(start))) => self
                    .load_now(id)
                    .map(|now| (GuardSign::Load, (now - start).abs(), limit)),
                _ => None,
            };
            let lag = watch.guard.lag.and_then(|limit| {
                self.angle_now(id)
                    .map(|now| (GuardSign::Lag, (self.following[index] - now).abs(), limit))
            });
            for (sign, value, limit) in load.into_iter().chain(lag) {
                let ratio = value / limit;
                if value > limit && worst.as_ref().is_none_or(|(most, _)| ratio > *most) {
                    let hit = GuardHit {
                        sign,
                        index,
                        value,
                        limit,
                        measured: Vec::new(),
                    };
                    worst = Some((ratio, hit));
                }
            }
        }
        if let Some((_, mut hit)) = worst {
            hit.measured = self.measured();
            self.guard = None;
            self.guard_hit = Some(hit);
            self.sag_held = true;
            self.begin_stopping();
        }
    }

    /// 속도 비율 (0보다 크고 1 이하).
    pub fn speed(&self) -> f64 {
        self.speed
    }

    /// 속도 비율을 바꾼다: 재생 빠르기의 위 끝이다. 궤적을 재생하는 중이면 같은 길에서 가속·저크 한계 안으로 그
    /// 빠르기로 옮겨 가고, 멈춤 중이면 이어서 할 때 쓴다.
    pub fn set_speed(&mut self, speed: f64) -> Result<(), String> {
        if !(speed.is_finite() && speed > 0.0 && speed <= 1.0) {
            return Err(format!("속도 비율은 0보다 크고 1 이하다: {speed}"));
        }
        self.speed = speed;
        if self.mode == Mode::Moving {
            self.begin_ramp(speed, false);
        }
        Ok(())
    }

    /// 멈춤: 궤적을 재생하는 중이면 같은 길에서 가속·저크 한계 안으로 감속해 서고, 궤적을 둔 채 버틴다
    /// ([`RunLoop::continue_motion`]으로 이어 간다). 재생 중이 아니면 아무 일 없이 거절한다.
    pub fn pause(&mut self) -> Result<(), String> {
        match self.mode {
            Mode::Moving => {
                self.begin_ramp(0.0, false);
                self.mode = Mode::Paused;
                Ok(())
            }
            Mode::Paused => Ok(()),
            _ => Err("궤적을 재생하는 중이 아니라 멈출 것이 없다".to_owned()),
        }
    }

    /// 멈춤에서 이어 간다: 같은 길을 속도 비율까지 가속해 다시 재생한다. 서보가 뜨거워 쉬는 동안에는 이어 가지
    /// 않는다 (위층이 허락한 동안에는 이어 간다: 쉬러 가다 멈춘 팔이 길 위에서 뜨거운 채 버티지 않게,
    /// [`RunLoop::pass_heat`]).
    pub fn continue_motion(&mut self) -> Result<(), String> {
        if self.mode != Mode::Paused {
            return Err("멈춤 중이 아니라 이어 갈 것이 없다".to_owned());
        }
        if let Some(reason) = self.heat_block() {
            return Err(format!(
                "서보가 뜨거워 쉬는 중이라 이어 가지 않는다: {reason}"
            ));
        }
        self.begin_ramp(self.speed, false);
        self.mode = Mode::Moving;
        Ok(())
    }

    /// 정지: 움직이는 중이면 같은 길에서 가속·저크 한계 안으로 감속해 궤적을 버리고 그 자리에서 버틴다 (멈춤 중이면
    /// 서는 대로, 이미 섰으면 바로). 조그 중이면 감속해 서고, 조그 명령을 한 번 뗄 때까지 다시 받지 않는다. 움직이던
    /// 그리퍼는 그 자리에 세운다 (쥔 것은 쥔 채 둔다). 붙잡고 있거나 고장이면 팔은 그대로다.
    pub fn stop(&mut self) {
        self.stop_arm();
        self.stop_gripper();
    }

    /// 정지의 팔 몫: 움직이는 중이면 감속해 서고, 조그 중이면 조그를 세운다.
    fn stop_arm(&mut self) {
        match self.mode {
            Mode::Moving | Mode::Paused => self.begin_stopping(),
            Mode::Jogging => {
                if let Some(jog) = &mut self.jog {
                    jog.requested.fill(0.0);
                    jog.cartesian = None;
                }
                self.jog_latch.get_or_insert_with(|| "정지했다".to_owned());
            }
            _ => {}
        }
    }

    /// 정지의 그리퍼 몫: 움직이던 그리퍼를 그 자리에 세운다.
    fn stop_gripper(&mut self) {
        if let Some(gripper) = &mut self.gripper
            && gripper.state == Grip::Moving
        {
            gripper.target = 2.0 * gripper.radius * gripper.goal;
            gripper.state = Grip::Idle;
        }
    }

    /// 정지를 건다: 재생 빠르기를 0으로 줄이고, 닿으면 궤적을 버린다. 이미 서 있으면(멈춤으로 섰다) 바로 버린다.
    fn begin_stopping(&mut self) {
        let Some(playing) = &mut self.playing else {
            return;
        };
        if playing.rate == 0.0 && playing.ramp.is_none() {
            self.playing = None;
            self.leads.iter_mut().for_each(|lead| *lead = 0.0);
            self.mode = Mode::Holding;
            return;
        }
        self.begin_ramp(0.0, true);
        self.mode = Mode::Stopping;
    }

    /// 재생 빠르기를 `target`으로 옮기는 생성기를 단다 (관절마다 가속·저크 한계 / 그 관절의 궤적에서 가장 빠른 속도의
    /// 가장 작은 값, 0으로 가면 저크는 정지의 저크). 옮기는 중이면 그 생성기의 지금 빠르기와 가속에서 이어 간다.
    /// `ending`이면 0에 닿을 때 궤적을 버린다.
    fn begin_ramp(&mut self, target: f64, ending: bool) {
        let Some(playing) = &mut self.playing else {
            return;
        };
        let stopping = target == 0.0;
        let (mut max_acceleration, mut max_jerk) = (f64::INFINITY, f64::INFINITY);
        for (motion, peak) in self.motions.iter().zip(&playing.peaks) {
            let scale = peak.max(1e-6);
            let jerk = if stopping {
                motion.stop_jerk()
            } else {
                motion.jerk
            };
            max_acceleration = max_acceleration.min(motion.acceleration / scale);
            max_jerk = max_jerk.min(jerk / scale);
        }
        if !(max_acceleration.is_finite() && max_jerk.is_finite()) {
            // 팔 관절이 없다: 재생 빠르기를 바로 옮긴다
            (max_acceleration, max_jerk) = (1e6, 1e6);
        }
        let (velocity, acceleration) = playing.ramp.as_ref().map_or((playing.rate, 0.0), |ramp| {
            (
                ramp.input.current_velocity[0],
                ramp.input.current_acceleration[0],
            )
        });
        let mut input = InputParameter::<0>::new(Some(1));
        input.control_interface = ControlInterface::Velocity;
        input.current_position[0] = playing.time;
        input.current_velocity[0] = velocity;
        input.current_acceleration[0] = acceleration;
        input.target_velocity[0] = target;
        input.max_velocity[0] = 1.0;
        input.max_acceleration[0] = max_acceleration;
        input.max_jerk[0] = max_jerk;
        playing.ramp = Some(Ramp {
            otg: Ruckig::new(Some(1), 0.01),
            input,
            output: OutputParameter::new(Some(1)),
            dt: 0.0, // 첫 박자에 박자 길이로 다시 만든다
            target,
        });
        playing.ending = ending;
    }

    /// 관절 조그: 관절마다 속도 [rad/s]로 움직인다 (속도 한계로 자른다). 명령이 [`JOG_TIMEOUT`] 안에 다시 오지
    /// 않으면 멈춘다. 붙잡고 있거나 조그 중일 때만 받는다.
    pub fn jog(&mut self, velocity: &[f64]) -> Result<(), String> {
        let n = self.ids.len();
        if velocity.len() != n || velocity.iter().any(|v| !v.is_finite()) {
            return Err(format!("조그 속도는 관절 {n}개의 수다: {velocity:?}"));
        }
        self.accept_jog(velocity.iter().all(|v| *v == 0.0))?;
        self.start_jog(velocity.to_vec(), None);
        Ok(())
    }

    /// 직교 조그: 손끝(기구학에 단 도구 끝점, 없으면 플랜지)을 베이스 좌표계의 선속도 [m/s]와 각속도 [rad/s]로
    /// 움직인다 ([vx, vy, vz, wx, wy, wz]). 돌리면 끝점을 둔 채 돈다.
    /// 손끝 속도 한계로 자르고, 박자마다 야코비안(감쇠 최소 제곱)으로 관절 속도로 바꿔 관절 조그와 같은 길로
    /// 간다 (명령이 끊기면 멈춤, 매끄러움). 관절 속도가 한계를 넘으면 방향을 지킨 채 같은 비율로 줄인다. 한 관절이
    /// 소프트 한계 앞에 오면 조그 전체를 세운다.
    pub fn jog_cartesian(&mut self, twist: &[f64; 6]) -> Result<(), String> {
        if self.kinematics.is_none() {
            return Err("직교 조그에 쓸 기구학이 없다 (set_kinematics)".to_owned());
        }
        if twist.iter().any(|v| !v.is_finite()) {
            return Err(format!("손끝 속도에 수가 아닌 값이 있다: {twist:?}"));
        }
        self.accept_jog(twist.iter().all(|v| *v == 0.0))?;
        let scale = |part: &[f64], limit: f64| {
            let size = part.iter().map(|v| v * v).sum::<f64>().sqrt();
            if size > limit { limit / size } else { 1.0 }
        };
        let linear = scale(&twist[..3], self.settings.max_tool_speed);
        let angular = scale(&twist[3..], self.settings.max_tool_rotation);
        let clamped: [f64; 6] =
            std::array::from_fn(|i| twist[i] * if i < 3 { linear } else { angular });
        self.start_jog(vec![0.0; self.ids.len()], Some(clamped));
        Ok(())
    }

    /// 조그 명령을 받아도 되는지 본다: 붙잡고 있거나 조그 중이고, 쉬는 중이 아니고, 조그를 세운 걸쇠가 풀려야
    /// 한다. 걸쇠는 0 명령이 오거나 명령이 [`JOG_TIMEOUT`] 넘게 오지 않았으면(조그 버튼을 뗐다) 풀린다.
    fn accept_jog(&mut self, release: bool) -> Result<(), String> {
        match &self.mode {
            Mode::Holding | Mode::Jogging => {}
            Mode::Fault(reason) => return Err(format!("고장이라 조그하지 않는다: {reason}")),
            Mode::Moving | Mode::Stopping | Mode::Paused => {
                return Err("궤적을 따라가는 중에는 조그하지 않는다 (정지한 뒤 한다)".to_owned());
            }
            Mode::Cooling => {
                return Err("토크를 끄고 식히는 중에는 조그하지 않는다".to_owned());
            }
        }
        if let Some(reason) = self.heat_block() {
            return Err(format!(
                "서보가 뜨거워 쉬는 중이라 조그하지 않는다: {reason}"
            ));
        }
        let quiet = self.since_jog_command > JOG_TIMEOUT;
        self.since_jog_command = 0.0;
        if let Some(reason) = &self.jog_latch {
            if release || quiet {
                self.jog_latch = None;
            } else {
                return Err(format!("{reason}: 조그 명령을 한 번 뗀 뒤에 다시 받는다"));
            }
        }
        Ok(())
    }

    /// 조그를 시작하거나 명령을 새로 받는다 (관절 속도, 직교 조그면 손끝 속도).
    fn start_jog(&mut self, velocity: Vec<f64>, cartesian: Option<[f64; 6]>) {
        let n = self.ids.len();
        if let Some(jog) = &mut self.jog {
            jog.requested = velocity;
            jog.cartesian = cartesian;
            jog.since = 0.0;
        } else {
            let mut input = InputParameter::<0>::new(Some(n));
            input.control_interface = ControlInterface::Velocity;
            input.synchronization = Synchronization::None; // 관절마다 따로 움직인다
            // 조그는 사람 쪽 한계로 간다 (0032의 관절마다 이동 한계 5)
            for (i, human) in self.human.iter().enumerate().take(n) {
                input.current_position[i] = self.following[i];
                input.max_velocity[i] = human.speed;
                input.max_acceleration[i] = human.acceleration;
                input.max_jerk[i] = human.jerk;
            }
            self.jog = Some(Jog {
                otg: Ruckig::new(Some(n), 0.01),
                input,
                output: OutputParameter::new(Some(n)),
                dt: 0.0, // 첫 박자에 박자 길이로 다시 만든다
                requested: velocity,
                at_limit: vec![0.0; n],
                since: 0.0,
                cartesian,
            });
        }
        self.sag_held = false;
        self.mode = Mode::Jogging;
    }

    /// 사람이 고장을 푼다: 관절 층의 멈춤을 풀고, 서보마다(그리퍼 포함) 토크를 켜거나 이어받은 뒤 지금 목표를
    /// 붙잡는다. 고장일 때만 받는다. 서보 보호가 남아 있으면 풀리지 않는다: 과부하로 묶인 서보는 원인을 없애고 팔을
    /// 받친 뒤 [`RunLoop::release`]로 토크를 끄고 푼다 (0024).
    pub fn resume(&mut self) -> Result<(), String> {
        if !matches!(self.mode, Mode::Fault(_)) {
            return Err("고장일 때만 푼다".to_owned());
        }
        self.joints.resume();
        let gripper = self.gripper.as_ref().map(|gripper| gripper.id);
        for id in self.ids.clone().into_iter().chain(gripper) {
            self.joints.enable(id)?;
        }
        self.hold_present_goals()
    }

    /// 보호에 묶인 서보 하나의 토크를 끈다 (보호를 풀려면 토크를 껐다 켠다, 0024). 고장일 때만 받고, 마지막에
    /// 읽은 상태에서 보호 비트가 켜진 서보만 끈다. 끄면 그 관절은 힘이 없으므로 사람이 팔을 받친 뒤에 부른다. 그다음
    /// [`RunLoop::resume`]으로 다시 켠다.
    pub fn release(&mut self, id: u8) -> Result<(), String> {
        if !matches!(self.mode, Mode::Fault(_)) {
            return Err("고장일 때만 서보 보호를 푼다".to_owned());
        }
        let latched = self
            .states
            .iter()
            .any(|(known, state)| *known == id && !state.status.is_none());
        if !latched {
            return Err(format!(
                "{}: 보호가 걸리지 않은 서보는 토크를 끄지 않는다",
                self.name(id)
            ));
        }
        self.joints.disable(id)
    }

    /// 시험용: 관절 층 (가짜 서보를 바꾼다).
    #[cfg(test)]
    pub(crate) fn joints_for_test(&mut self) -> &mut Joints<B> {
        &mut self.joints
    }

    /// 서보의 레지스터를 읽는다 (움직이지 않는다): 시험 값을 쓰기 전 값과 실행 기록의 서보 값.
    pub fn read_servo(
        &mut self,
        id: u8,
        registers: &[Register],
    ) -> Result<Vec<(Register, i32)>, String> {
        self.joints.read(id, registers)
    }

    /// 서보 하나의 게인(P, I, D), 마찰 설정(최소 기동 토크, 불감대)과 서보 안 가속 상한(41)을 바꾼다: 0042의 시험
    /// 값([`crate::trial`])과 그 되돌리기. 게인과 마찰 설정은 잠근 채 쓰고(서보 전원을 끄면 처음 값으로 돌아간다,
    /// 0024), 가속 상한은 RAM이다. 다른 레지스터는 하나라도 있으면 아무것도 쓰지 않는다. 받는 범위와 때(움직이지 않을
    /// 때)는 부르는 쪽이 본다.
    pub fn set_servo_values(&mut self, id: u8, values: &[(Register, i32)]) -> Result<(), String> {
        const ALLOWED: [Register; 7] = [
            reg::P_GAIN,
            reg::I_GAIN,
            reg::D_GAIN,
            reg::MIN_STARTING_TORQUE,
            reg::DEAD_ZONE_POSITIVE,
            reg::DEAD_ZONE_NEGATIVE,
            reg::ACCELERATION,
        ];
        if let Some((register, _)) = values
            .iter()
            .find(|(register, _)| !ALLOWED.contains(register))
        {
            return Err(format!("{}은 실행 중에 바꾸지 않는다", register.name));
        }
        let gains: Vec<(Register, i32)> = values
            .iter()
            .copied()
            .filter(|(register, _)| *register != reg::ACCELERATION)
            .collect();
        if !gains.is_empty() {
            self.joints.trial(id, &gains)?;
        }
        for &(register, value) in values {
            if register == reg::ACCELERATION {
                self.joints.set_acceleration(id, value)?;
            }
        }
        Ok(())
    }

    /// 서보마다 실행 루프가 노리는 자리 (서보 값, [`RunLoop::states`]와 같은 순서): 팔 관절은 목표(처짐 보정을 뺀
    /// 것), 그리퍼는 그 목표다. 실행 기록의 target 칸이다: goal 칸은 서보에서 읽은 목표라 처짐 보정이 들어 있고 한
    /// 박자 앞의 값이다.
    pub fn intended(&self) -> Vec<Option<i32>> {
        self.states
            .iter()
            .map(|&(id, _)| self.intended_of(id))
            .collect()
    }

    /// 서보 하나에 실행 루프가 노리는 자리 (서보 값, [`RunLoop::intended`]). 힙을 쓰지 않는다 (서비스의 기록).
    pub fn intended_of(&self, id: u8) -> Option<i32> {
        let servo = self.joints.servo(id).ok()?;
        let angle = match self.ids.iter().position(|known| *known == id) {
            Some(index) => *self.following.get(index)?,
            None => self.gripper.as_ref().filter(|g| g.id == id)?.goal,
        };
        servo.raw_at(angle)
    }

    /// 모든 서보(그리퍼 포함)의 토크를 끈다: 시험 순서의 끝에서 사람이 팔을 받친 뒤에 부른다 (팔에 힘이 없어진다,
    /// 0034). 붙잡고 있거나 고장일 때만 받는다. 끈 뒤에는 박자를 더 돌리지 않는다: 꺼진 토크를 고장으로 본다.
    pub fn release_all(&mut self) -> Result<(), String> {
        if !matches!(self.mode, Mode::Holding | Mode::Cooling | Mode::Fault(_)) {
            return Err("움직이는 중에는 토크를 끄지 않는다 (정지한 뒤 끈다)".to_owned());
        }
        let gripper = self.gripper.as_ref().map(|gripper| gripper.id);
        let mut failed = None;
        for id in self.ids.clone().into_iter().chain(gripper) {
            if let Err(e) = self.joints.disable(id) {
                failed.get_or_insert(e);
            }
        }
        if let Some(id) = self.release_also {
            // 실행 루프에 없는 서보는 끄라고 보내기만 한다: 없거나 답하지 않아도 토크 끄기는 실패하지 않는다
            let _ = self.joints.torque_off_unopened(id);
        }
        self.undo_balance();
        failed.map_or(Ok(()), Err)
    }

    /// 토크를 끄고 식힌다 (0032의 온도, 2026-12-04): 쉬는 자세로 받침에 앉은 팔에서 부른다. 토크를 켜 둔 채 쉬면 끈
    /// 채 쉬는 것보다 반쯤 늦게 식었다 (42°C에서 1분에 0.3 대 0.5 ~ 0.6°C). 붙잡고 있을 때만 받는다. 끈 동안에도
    /// 서보를 읽어 온도를 본다. [`RunLoop::cool_on`]으로 다시 켠다.
    pub fn cool_off(&mut self) -> Result<(), String> {
        if self.mode != Mode::Holding {
            return Err("붙잡고 있을 때만 토크를 끄고 식힌다".to_owned());
        }
        let gripper = self.gripper.as_ref().map(|gripper| gripper.id);
        for id in self.ids.clone().into_iter().chain(gripper) {
            self.joints.disable(id)?;
        }
        self.undo_balance();
        self.playing = None;
        self.jog = None;
        self.mode = Mode::Cooling;
        Ok(())
    }

    /// 식히기를 끝내고 토크를 다시 켠다: 일어날 때와 같은 점검([`Joints::check_all_ready`])으로 모든 서보를 먼저
    /// 보고(보호 비트, 위치 오프셋, EEPROM 값, 전압의 판단 값. 온도는 보지 않는다: 더 식지 않아 이어 갈 때도 켠다.
    /// 몇 개만 켠 채 서지 않게, 0047의 2) 서보마다 목표를 읽은 위치로 맞춘 뒤 켜서, 읽은 자리를 붙잡는다.
    /// 식히는 동안 늘어진 손목도 튀지 않는다. 점검에 걸리면 하나도 켜지 않는다 (팔은 앉은 채 토크가 꺼져 있다).
    /// 켜기가 쓰는 서보 안 가속 상한은 끄기 전 값으로 되돌린다 (시험 값일 수 있다, 0042). 이 박자는 길다 (서보마다
    /// 점검과 쓰기).
    pub fn cool_on(&mut self) -> Result<(), String> {
        if self.mode != Mode::Cooling {
            return Err("토크를 끄고 식히는 중이 아니다".to_owned());
        }
        let gripper = self.gripper.as_ref().map(|gripper| gripper.id);
        let ids: Vec<u8> = self.ids.iter().copied().chain(gripper).collect();
        // 일어나기와 같이 전압도 본다: 식히는 동안 서보 전원이 빠졌으면 켜지 않는다
        self.joints
            .check_all_ready(self.settings.voltage_warn, None, Some(&self.heat))?;
        let mut accelerations = Vec::with_capacity(ids.len());
        for &id in &ids {
            let read = self.joints.read(id, &[reg::ACCELERATION])?;
            accelerations.push(read.first().map(|&(_, value)| value));
        }
        for (&id, acceleration) in ids.iter().zip(accelerations) {
            self.joints.enable(id)?;
            if let Some(value) = acceleration {
                self.joints.set_acceleration(id, value)?;
            }
        }
        self.hold_present_goals()
    }

    /// 토크 끄기([`RunLoop::release_all`])에서 실행 루프에 없는 서보 하나도 끄라고 보낸다. 그리퍼를 쓰지 않는 순서가
    /// 앞 판이 켜 둔 그리퍼를 끈다 (2026-12-02: 세운 다이얼 판 뒤 앉히는 순서가 관절만 꺼서, 닫은 손가락을 45분 넘게
    /// 밀었다). 실행 루프에 넣지 않으므로 그 서보의 보호, 온도, 답이 순서를 막지 않는다.
    pub fn release_also(&mut self, id: u8) {
        self.release_also = Some(id);
    }

    /// 토크 끄기에서 같이 끄라고 보낼, 실행 루프에 없는 서보.
    pub fn releases_also(&self) -> Option<u8> {
        self.release_also
    }

    /// 서보마다 남은 목표를 읽어 붙잡는다. 처짐 보정을 켰으면 남은 목표에 보정이 들어 있으므로, 목표는 읽은
    /// 위치(최대 보정 크기 안, 소프트 한계 안)로 두고 보정은 남은 목표와의 차이로 잇는다: 서보에 쓰는 값이 그대로라
    /// 움직이지 않는다 (0009). 보정을 끄면 목표는 남은 목표 그대로다.
    fn hold_present_goals(&mut self) -> Result<(), String> {
        let states = self.joints.read_all_again()?;
        let angle_of = |id: u8, raw_of: fn(&Snapshot) -> i32| -> Result<f64, String> {
            let state = states
                .iter()
                .find(|(known, _)| *known == id)
                .map(|(_, state)| state)
                .ok_or_else(|| format!("서보 {id}의 상태가 없다"))?;
            let servo = self.joints.servo(id)?;
            servo
                .angle_at(raw_of(state))
                .ok_or_else(|| format!("{}: 영점이 없다", servo.name))
        };
        let limits = self.angle_limits()?;
        let (gain, max) = (self.settings.sag_gain, self.settings.sag_max);
        let mut targets = Vec::with_capacity(self.ids.len());
        let mut corrections = Vec::with_capacity(self.ids.len());
        for (&id, &(low, high)) in self.ids.iter().zip(&limits) {
            let goal = angle_of(id, |state| state.goal_position)?;
            let target = if gain > 0.0 {
                let measured = angle_of(id, |state| state.position)?;
                (goal - (goal - measured).clamp(-max, max)).clamp(low, high)
            } else {
                goal
            };
            targets.push(target);
            corrections.push(goal - target);
        }
        let gripper_goal = match &self.gripper {
            Some(gripper) => Some(angle_of(gripper.id, |state| state.goal_position)?),
            None => None,
        };
        if let (Some(gripper), Some(goal)) = (&mut self.gripper, gripper_goal) {
            gripper.goal = goal;
            gripper.target = 2.0 * gripper.radius * goal;
            gripper.state = Grip::Idle;
            gripper.last_position = None;
            gripper.still_ticks = 0;
        }
        self.lagging = vec![0.0; targets.len()];
        self.straining = vec![0.0; targets.len()];
        self.leads = vec![0.0; targets.len()];
        // 이어받은 보정이 어느 쪽 마찰을 넘긴 것인지 모른다: 쪽마다 움직여 선 뒤에 안다
        self.pushed = vec![0.0; targets.len()];
        self.moved_side = vec![0.0; targets.len()];
        self.edges = vec![[None, None]; targets.len()];
        self.breaking = vec![None; targets.len()];
        self.crossing = vec![Crossing::Ready; targets.len()];
        self.vertical = self
            .ids
            .iter()
            .map(|&id| self.name(id) == VERTICAL_JOINT)
            .collect();
        self.corrections = corrections;
        self.following = targets;
        self.refresh_joint_targets();
        self.states = states;
        self.heat.observe(&self.states);
        self.playing = None;
        self.jog = None;
        self.mode = Mode::Holding;
        self.missed = 0;
        Ok(())
    }

    fn name(&self, id: u8) -> String {
        self.joints
            .servo(id)
            .map_or_else(|_| format!("서보 {id}"), |servo| servo.name.clone())
    }

    /// 읽은 상태에서 고장을 찾는다: 서보 보호 비트, 꺼진 토크. 갈래와 서보 ID와 까닭을 낸다.
    fn check(&self) -> Option<(FaultKind, u8, String)> {
        self.states.iter().find_map(|(id, state)| {
            if !state.status.is_none() {
                Some((
                    FaultKind::Protection,
                    *id,
                    format!("{}: 서보 보호가 걸렸다 ({})", self.name(*id), state.status),
                ))
            } else if !state.torque_on() {
                Some((
                    FaultKind::TorqueLost,
                    *id,
                    format!(
                        "{}: 토크가 꺼졌다 (서보 전원이 꺼졌다 켜졌을 수 있다)",
                        self.name(*id)
                    ),
                ))
            } else {
                None
            }
        })
    }

    /// 막힘과 부하 (0009): 팔 관절마다 읽은 위치가 지난 박자에 쓴 목표(목표 + 처짐 보정)에서 따라가기 오차를 넘거나,
    /// 부하가 토크 한도의 기준 몫 이상인 채 정한 시간이 지나면 그 관절과 까닭을 낸다. 그리퍼는 잡을 때 미는 것이
    /// 일이라 보지 않는다.
    fn watch_effort(&mut self, dt: f64) -> Option<(usize, String)> {
        let settings = self.settings;
        for index in 0..self.ids.len() {
            let id = self.ids[index];
            let Some(state) = self
                .states
                .iter()
                .find(|(known, _)| *known == id)
                .map(|(_, state)| *state)
            else {
                continue;
            };
            if let Some(measured) = self.angle_now(id) {
                let off = measured - (self.following[index] + self.corrections[index]);
                self.lagging[index] = if off.abs() > self.motions[index].following_error {
                    self.lagging[index] + dt
                } else {
                    0.0
                };
                if self.lagging[index] >= settings.following_time {
                    return Some((index, self.following_reason(index, off)));
                }
            }
            let strained = state.torque_limit > 0
                && f64::from(state.load.abs())
                    >= f64::from(state.torque_limit) * settings.load_limit;
            self.straining[index] = if strained {
                self.straining[index] + dt
            } else {
                0.0
            };
            if self.straining[index] >= settings.load_time {
                return Some((
                    index,
                    format!(
                        "{}: 부하 {}가 토크 한도 {}의 {:.0} % 이상인 채 {:.1}초가 지났다",
                        self.name(id),
                        state.load.abs(),
                        state.torque_limit,
                        settings.load_limit * 100.0,
                        self.straining[index]
                    ),
                ));
            }
        }
        None
    }

    /// 따라가기 정지의 까닭 글 (`off`는 읽은 위치 - 쓴 목표에서 앞당김을 뺀 것 [rad]). 움직이는 중(지난 박자에
    /// 쓴 목표에 앞당김이 있다)이면 앞선 것과 뒤처진 것을 가른다: 앞당긴 서보 목표 안에서 앞섰으면 서보의 실제 늦음이
    /// 앞당김보다 작은 것이고(2026-12-10 J4), 뒤처졌으면 막혔거나 부딪힌 것이다.
    fn following_reason(&self, index: usize, off: f64) -> String {
        let (name, lagging) = (self.name(self.ids[index]), self.lagging[index]);
        let (error, lead) = (off.abs().to_degrees(), self.leads[index]);
        let ahead = lead.abs().to_degrees();
        if lead == 0.0 {
            format!(
                "{name}: 목표에서 {error:.1}° 벗어난 채 {lagging:.2}초가 지났다 (막혔거나 부딪혔을 수 있다)"
            )
        } else if off.signum() != lead.signum() {
            format!(
                "{name}: 목표보다 {error:.1}° 뒤처진 채 {lagging:.2}초가 지났다 (막혔거나 부딪혔을 수 있다)"
            )
        } else if off.abs() <= lead.abs() {
            format!(
                "{name}: 움직이는 쪽으로 목표보다 {error:.1}° 앞선 채 {lagging:.2}초가 지났다 (서보 목표는 앞당김으로 \
                 {ahead:.1}° 앞이다: 이 짐과 방향에서는 앞당김이 서보의 실제 늦음보다 크다)"
            )
        } else {
            format!(
                "{name}: 움직이는 쪽으로 목표보다 {error:.1}° 앞선 채 {lagging:.2}초가 지났다 (앞당긴 서보 목표 \
                 {ahead:.1}°보다도 앞섰다: 밀렸을 수 있다)"
            )
        }
    }

    /// 막힌 관절이 더 밀지 않게 그 관절의 처짐 보정을 0으로 둔다. 목표는 이어 부르는 고장이 모든 팔 관절과 같이
    /// 읽은 자리로 옮겨 쓴다 ([`RunLoop::hold_where_measured`]).
    fn relax(&mut self, index: usize) {
        self.corrections[index] = 0.0;
        self.pushed[index] = 0.0;
        self.moved_side[index] = 0.0;
        self.edges[index] = [None, None];
        self.breaking[index] = None;
        self.crossing[index] = Crossing::Ready;
    }

    /// 고장으로 설 때 팔 관절마다 목표를 마지막에 읽은 자리(소프트 한계 안)로 옮기고 앞당김을 빼서 한 번 쓴다
    /// (0047의 2: 멈추면 토크를 켠 채 버틴다). 앞당김을 남기면 서보는 선 궤적보다 앞당김만큼 앞선 목표까지 더 간다:
    /// 2026-12-10 J4가 따라가기 검사에 걸려 선 뒤 앞당김으로 11°, 걸리지 않은 J6도 6.7° 더 갔다. 처짐 보정은 두어
    /// 짐에 눌려 처지지 않게 한다 (막힌 관절은 [`RunLoop::relax`]가 먼저 뺀다). 읽은 자리가 없는 관절은 지난 목표다.
    /// 쓰지 못하면(통신 고장) 서보는 마지막에 쓴 목표를 잡고 있다.
    fn hold_where_measured(&mut self) {
        let Ok(limits) = self.angle_limits() else {
            return;
        };
        for (index, &(low, high)) in limits.iter().enumerate() {
            if let Some(measured) = self.angle_now(self.ids[index]) {
                self.following[index] = measured.clamp(low, high);
            }
        }
        self.leads.iter_mut().for_each(|lead| *lead = 0.0);
        self.refresh_joint_targets();
        if let Ok(goals) = self.goals() {
            let _ = self.joints.write_goals(&goals);
        }
    }

    /// 서보가 뜨거워 쉬는 중이라 받지 않는 까닭. 위층이 허락해 두었으면([`RunLoop::pass_heat`]) 없다.
    fn heat_block(&self) -> Option<&str> {
        if self.heat_pass {
            return None;
        }
        self.heat.resting()
    }

    /// 가장 뜨거운 서보(판단에 쓰는 온도)가 쉬는 기준에 닿으면 쉬는 까닭을 걸고 정지한다 (마지막 보호). 알림 기준
    /// 아래로 식으면 쉬기를 푼다. 위층이 허락해 둔 동안에는 세우지 않는다: 서서 버티면 식지 않는다
    /// ([`RunLoop::pass_heat`]). 판단 창이 차기 전에는 보지 않는다.
    fn watch_heat(&mut self) {
        let limits = Limits::of(&self.settings);
        let Some((id, temperature, level)) = self.heat.level(&limits) else {
            return;
        };
        match level {
            Level::Rest => {
                if self.mode == Mode::Cooling {
                    // 토크를 끄고 식히는 중이다: 세울 것이 없다
                    return;
                }
                if self.heat.resting().is_none() {
                    self.heat.rest(format!(
                        "{}: 온도 {temperature}°C가 쉬는 기준 {}°C에 닿았다",
                        self.name(id),
                        limits.rest
                    ));
                }
                if !self.heat_pass {
                    self.stop_arm();
                    self.stop_gripper();
                }
            }
            Level::Warn => {}
            Level::Normal => self.heat.recover(),
        }
    }

    /// 궤적을 `dt`만큼 재생한다. 재생 빠르기를 옮기는 중이면 그 생성기를 따른다. 궤적이 끝나거나 정지로 다 서면
    /// 붙잡는다. 멈춤으로 서면 궤적을 둔 채 그 자리에 있다.
    fn advance(&mut self, dt: f64) -> Result<(), String> {
        let Some(playing) = &mut self.playing else {
            return Ok(());
        };
        let mut stopped = false;
        if let Some(ramp) = &mut playing.ramp {
            if ramp.dt != dt {
                ramp.otg = Ruckig::new(Some(1), dt);
                ramp.dt = dt;
            }
            let result = ramp
                .otg
                .update(&ramp.input, &mut ramp.output)
                .map_err(|e| format!("재생 빠르기를 바꾸는 궤적을 만들지 못했다: {e:?}"))?;
            playing.time = ramp.output.new_position[0];
            playing.rate = ramp.output.new_velocity[0].clamp(0.0, 1.0);
            ramp.output.pass_to_input(&mut ramp.input);
            if matches!(result, RuckigResult::Finished) {
                playing.rate = ramp.target;
                playing.ramp = None;
                stopped = playing.ending && playing.rate == 0.0;
            }
        } else {
            playing.time += dt * playing.rate;
        }
        let (targets, end) = sample(&playing.trajectory, playing.time, &mut playing.cursor);
        if end || stopped {
            self.leads.iter_mut().for_each(|lead| *lead = 0.0);
            self.following = targets;
            self.playing = None;
            self.mode = Mode::Holding;
            return Ok(());
        }
        // 앞당김: 관절마다 궤적에서 앞당김 시간 뒤의 자리 (재생 빠르기만큼 줄인다: 멈춤으로 서면 0이다). 앞당김
        // 시간은 그 관절의 지금 목표 속도(궤적의 지금 구간 × 재생 빠르기)로 고른다. 궤적 위라 끝점을 지나지 않는다
        let rate = playing.rate;
        let points = &playing.trajectory.points;
        let ((t0, q0), (t1, q1)) = (&points[playing.cursor - 1], &points[playing.cursor]);
        let times: Vec<f64> = self
            .lead
            .iter()
            .enumerate()
            .map(|(i, lead)| {
                if lead.is_constant() {
                    lead.slow
                } else {
                    lead.at((q1[i] - q0[i]).abs() / (t1 - t0) * rate)
                }
            })
            .collect();
        if times.iter().all(|&t| t <= 0.0) {
            self.leads.iter_mut().for_each(|lead| *lead = 0.0);
        } else if times.windows(2).all(|pair| pair[0] == pair[1]) {
            // 모든 관절이 같은 시간이면 한 번에 뽑는다
            let mut cursor = playing.cursor;
            let (ahead, _) = sample(
                &playing.trajectory,
                playing.time + times[0] * rate,
                &mut cursor,
            );
            for ((lead, now), later) in self.leads.iter_mut().zip(&targets).zip(&ahead) {
                *lead = later - now;
            }
        } else {
            for (i, time) in times.iter().enumerate() {
                let mut cursor = playing.cursor;
                let (ahead, _) =
                    sample(&playing.trajectory, playing.time + time * rate, &mut cursor);
                self.leads[i] = ahead[i] - targets[i];
            }
        }
        self.following = targets;
        Ok(())
    }

    /// 이번 박자에 팔 관절 목표가 바뀐 양이 그 관절의 속도 한계 × 박자 길이 × [`STEP_ALLOWANCE`] 안인지 본다. 수가
    /// 아니어도 고장이다 (위층이 무엇을 잘못해도 서보에 큰 걸음을 쓰지 않는다).
    fn check_step(&self, before: &[f64], dt: f64) -> Result<(), String> {
        for (index, (a, b)) in before.iter().zip(&self.following).enumerate() {
            let limit = self.motions[index].speed * dt * STEP_ALLOWANCE + 1e-9;
            let step = (b - a).abs();
            if step.is_nan() || step > limit {
                return Err(format!(
                    "{}: 목표가 한 박자에 {step:.4} rad 바뀌었다 (한계 {limit:.4} rad)",
                    self.name(self.ids[index])
                ));
            }
        }
        Ok(())
    }

    /// 목표가 서 있는 관절마다 서보가 읽은 위치와 목표의 차이를 쌓아 처짐을 보정한다 (0012). 이번 박자에 목표가
    /// 그대로이고(`before`는 박자를 진행하기 전의 목표) 앞당김이 없는 관절이 서 있는 관절이다: 팔 전체가 버틸 때뿐
    /// 아니라 다른 관절이 움직이는 동안에도 쌓는다. 버틸 때만 쌓으면, 제 움직임 끝에 마찰로 모자라게 선 관절이 다음
    /// 관절이 움직이는 동안 그대로 있다가 버티기에 들어서야 끌려온다 (2026-11-29 실물에서 J1이 7칸 모자란 채 J2의
    /// 움직임을 지나, 버티기에서 끌려오며 3칸 오갔다, 0042). 움직이는 관절은 쌓지 않는다: 따라가는 동안의 뒤처짐을
    /// 쌓으면 설 때 넘친다. 앞당김이 있는 동안도 그렇다 (서보 목표가 먼저 떠나 생긴 차이다). 차이가
    /// [`SAG_DEADBAND_STEPS`] 안이면 쌓지 않고 보정을 그대로 둔다.
    ///
    /// 출발 밀어 주기: 관절이 마찰로 모자라게 서면 보정이 그쪽으로 쌓이고, 닿은 뒤에도 그대로 남는다. 같은 쪽으로 다시
    /// 움직이면 바로 출발하지만, 반대쪽이면 남은 보정을 풀고 마찰을 넘을 만큼 목표가 벌어져야 출발한다 (2026-11-29
    /// 실물: J4가 1°/s에서 반대쪽 출발 1.9초, 같은 쪽 0.1초, 0042). 그래서 관절이 한쪽으로 움직인 뒤 그쪽으로 밀려
    /// 목표에 설 때마다 그때의 보정을 그쪽 마찰의 끝으로 기억해 두고(`edges`), 움직이기 시작한 관절이 목표를 따라오지
    /// 못하면([`BREAKAWAY_LAG_STEPS`]) 보정을 그쪽 끝까지 정한 빠르기로 옮긴다. 관절이 [`BREAKAWAY_STARTED_STEPS`]
    /// 움직이면 더 밀지 않고, [`BREAKAWAY_MOVED_STEPS`] 움직이면 이번 움직임에서는 다시 보지 않는다. 빠르기가 0이면
    /// 끈다.
    ///
    /// - 목표를 지나쳤다가 되돌아와 선 때는 기억하지 않는다: 실물 J1은 서보가 아직 반대쪽으로 미는데도 1칸 풀려
    ///   돌아와 섰고, 그 보정을 반대쪽 끝으로 기억해 다음 반대쪽 출발을 밀지 못했다 (2026-11-29 확인 판에서 J1의
    ///   반대쪽 출발 19번 가운데 6번, 0042).
    /// - 그쪽 끝을 아직 모르면 밀지 않는다: 지금 보정을 0에 대고 뒤집은 자리로 어림하면, 무게를 버티느라 보정이
    ///   한쪽으로 치우친 관절을 마찰 폭보다 훨씬 멀리 민다 (같은 판에서 토크를 켠 뒤 처음 내려간 J2의 보정을 13칸쯤
    ///   옮겨, 움직이는 내내 목표를 8칸 앞서고 그만큼 넘쳤다). 기억한 뒤 팔 자세가 크게 바뀐 끝도 모르는 것으로 본다
    ///   ([`RunLoop::edge`]).
    ///
    /// 마찰 폭 건너기: 버티는 관절이 목표를 지나쳐 서면, 처짐 보정은 반대쪽 마찰의 끝까지 폭을 다 건너야 관절을
    /// 되돌린다. 차이가 작아 쌓는 빠르기도 느려서, 2026-11-29 확인 판의 J4(마찰 폭 19칸)는 2칸 지나친 뒤 5.5초 동안
    /// 서 있다가 툭 돌아왔다 (0042). 그래서 가야 할 쪽의 끝을 알면 끝의 [`CROSS_MARGIN_STEPS`] 앞까지 출발 밀어 주기의
    /// 빠르기로 옮기고 나머지를 쌓는다 ([`RunLoop::cross`]).
    fn correct_sag(&mut self, before: &[f64], dt: f64) {
        let (gain, max, rate) = (
            self.settings.sag_gain,
            self.settings.sag_max,
            self.settings.sag_breakaway,
        );
        // 지킴이에 걸려 섰다: 쌓은 보정을 그대로 두고 더 밀지 않는다 (0050의 9)
        if gain <= 0.0 || self.sag_held {
            return;
        }
        for (index, &was) in before.iter().enumerate() {
            let Some(measured) = self.angle_now(self.ids[index]) else {
                continue;
            };
            let step = self.following[index] - was;
            let lead = self.leads[index];
            if step.abs() <= STILL_RAD && lead.abs() <= STILL_RAD {
                self.breaking[index] = None;
                let error = self.following[index] - measured;
                if error.abs() <= SAG_DEADBAND_STEPS * RAD_PER_STEP {
                    if matches!(self.crossing[index], Crossing::Going { .. }) {
                        self.crossing[index] = Crossing::Done;
                    }
                    // 목표에 섰다: 지난 움직임 쪽으로 밀려 섰으면 지금 보정이 그쪽 마찰의 끝이다
                    let pushed = self.pushed[index];
                    if pushed != 0.0 && pushed == self.moved_side[index] {
                        let correction = self.corrections[index];
                        match &mut self.edges[index][side_slot(pushed)] {
                            Some(edge) => {
                                edge.correction = correction;
                                edge.pose.copy_from_slice(&self.following);
                            }
                            slot => {
                                *slot = Some(Edge {
                                    correction,
                                    pose: self.following.clone(),
                                });
                            }
                        }
                    }
                    continue;
                }
                let side = error.signum();
                if rate > 0.0 && self.cross(index, side, measured, rate * dt, max) {
                    continue;
                }
                self.pushed[index] = side;
                self.corrections[index] =
                    (self.corrections[index] + gain * error * dt).clamp(-max, max);
                continue;
            }
            self.crossing[index] = Crossing::Ready;
            // 앞당김은 궤적이 출발할 때 목표보다 먼저 떠난다
            let side = if step.abs() > STILL_RAD {
                step.signum()
            } else {
                lead.signum()
            };
            self.moved_side[index] = side;
            if rate > 0.0 {
                let commanded = self.following[index] + lead;
                self.break_away(index, side, measured, commanded, rate * dt, max);
            }
        }
    }

    /// 출발 밀어 주기의 한 박자 ([`RunLoop::correct_sag`]): 관절 `index`의 목표가 이번 박자에 `side` 쪽으로 갔다.
    /// `commanded`는 목표 + 앞당김 [rad], `push`는 이번 박자에 보정을 옮길 양 [rad]이다.
    fn break_away(
        &mut self,
        index: usize,
        side: f64,
        measured: f64,
        commanded: f64,
        push: f64,
        max: f64,
    ) {
        let mut breaking = match self.breaking[index] {
            Some(known) if known.side == side => known,
            _ => Breaking {
                side,
                measured_from: measured,
                started: false,
            },
        };
        let moved = steps_moved(breaking.measured_from, measured, side);
        if moved >= BREAKAWAY_MOVED_STEPS && !breaking.started {
            // 출발했다: 보정은 이제 이쪽 마찰을 넘기는 자리다
            breaking.started = true;
            self.pushed[index] = side;
        }
        self.breaking[index] = Some(breaking);
        let following = (commanded - measured) * side <= BREAKAWAY_LAG_STEPS * RAD_PER_STEP;
        if breaking.started || moved >= BREAKAWAY_STARTED_STEPS || following {
            return;
        }
        // 그쪽 마찰의 끝을 모르면 밀지 않는다 ([`RunLoop::correct_sag`])
        let Some(edge) = self.edge(index, side) else {
            return;
        };
        let correction = self.corrections[index];
        let room = (edge - correction) * side;
        if room <= 0.0 {
            return;
        }
        self.corrections[index] = (correction + side * push.min(room)).clamp(-max, max);
        self.pushed[index] = side;
    }

    /// 관절 `index`의 `side` 쪽 마찰의 끝 [rad]. 기억한 뒤 팔 자세가 [`EDGE_POSE_RAD`] 넘게 바뀌었으면 없다 (세운 축으로
    /// 도는 관절은 무게 몫이 없어 늘 쓰고, 다른 관절의 자세를 볼 때도 그 관절은 보지 않는다).
    fn edge(&self, index: usize, side: f64) -> Option<f64> {
        let edge = self.edges[index][side_slot(side)].as_ref()?;
        if self.vertical[index] {
            return Some(edge.correction);
        }
        let moved = self
            .following
            .iter()
            .zip(&edge.pose)
            .zip(&self.vertical)
            .filter(|(_, vertical)| !**vertical)
            .map(|((now, then), _)| (now - then).abs())
            .fold(0.0, f64::max);
        (moved <= EDGE_POSE_RAD).then_some(edge.correction)
    }

    /// 마찰 폭 건너기 ([`RunLoop::correct_sag`]): 버티는 관절 `index`가 `side` 쪽으로 가야 하는데 그쪽 마찰의 끝을 알고
    /// 보정이 거기서 멀면, 끝의 [`CROSS_MARGIN_STEPS`] 앞까지 `push`씩 옮긴다. 관절이 그쪽으로
    /// [`BREAKAWAY_STARTED_STEPS`] 움직이거나, 거기에 닿거나, 가야 할 쪽이 바뀌면 그치고 이번 버티기에서는 다시 하지
    /// 않는다. 옮겼으면 참이다.
    fn cross(&mut self, index: usize, side: f64, measured: f64, push: f64, max: f64) -> bool {
        let (going, measured_from) = match self.crossing[index] {
            Crossing::Done => return false,
            Crossing::Ready => (false, measured),
            Crossing::Going {
                side: was,
                measured_from,
            } if was == side => (true, measured_from),
            Crossing::Going { .. } => {
                self.crossing[index] = Crossing::Done;
                return false;
            }
        };
        let correction = self.corrections[index];
        let room = self.edge(index, side).map_or(0.0, |edge| {
            (edge - side * CROSS_MARGIN_STEPS * RAD_PER_STEP - correction) * side
        });
        let started = steps_moved(measured_from, measured, side) >= BREAKAWAY_STARTED_STEPS;
        if room <= 0.0 || started {
            if going {
                self.crossing[index] = Crossing::Done;
            }
            return false;
        }
        self.crossing[index] = Crossing::Going {
            side,
            measured_from,
        };
        self.corrections[index] = (correction + side * push.min(room)).clamp(-max, max);
        self.pushed[index] = side;
        true
    }

    /// 균형 자세의 게인 (0042의 균형 자세의 떨림, [`Balance`]): 버팀 토크가 0에 가까운 자세에서는 서보가 기어 유격의
    /// 양쪽을 오가며 떤다 (J3이 아래팔을 똑바로 세우거나 늘어뜨린 자세). 그런 자세에 들면 그 관절의 게인을 낮추고,
    /// 벗어나면 구운 게인으로 되돌린다. 버팀 토크는 따르는 목표의 자세에서 무게 모형으로 셈한다 (읽은 각이 아니라서
    /// 떨림을 타지 않는다). 무게 모형이 없으면(관절 각 보정을 달지 않았으면) 구운 게인 그대로다. 잠근 채 쓰므로 서보
    /// 전원을 끄면 구운 게인으로 돌아간다.
    fn watch_balance(&mut self, dt: f64) {
        if self.balances.iter().all(Option::is_none) {
            return;
        }
        let torques = self.holding_torques();
        for index in 0..self.balances.len() {
            let Some(watch) = &mut self.balances[index] else {
                continue;
            };
            watch.wait = (watch.wait - dt).max(0.0);
            let torque = torques.map(|tau| tau[index].abs());
            let soft = self.balancing
                && torque.is_some_and(|size| {
                    if watch.soft {
                        size <= watch.balance.leave
                    } else {
                        size < watch.balance.enter
                    }
                });
            if soft == watch.soft || watch.wait > 0.0 {
                continue;
            }
            if let Err(error) = self.switch_gains(index, soft, true) {
                self.notes.push(format!("게인을 바꾸지 못했다: {error}"));
                if let Some(watch) = &mut self.balances[index] {
                    watch.wait = BALANCE_RETRY_S;
                }
            }
        }
    }

    /// 따르는 목표의 자세에서 관절마다 버티는 토크 [N·m]. 무게 모형이 없으면 없다.
    fn holding_torques(&self) -> Option<[f64; 6]> {
        let weights = self.angle_correction.as_ref()?;
        let masses = weights.correction.masses()?;
        let servo: [f64; 6] = self.following.as_slice().try_into().ok()?;
        Some(masses.holding_torques(&weights.design, &servo, weights.payload))
    }

    /// 관절 `index`에 균형 자세의 게인(`soft`)이나 구운 게인을 쓴다. `carry`면 서보가 미는 힘이 그대로이게 처짐 보정을
    /// 고친다: 서보는 목표와의 차이 × P로 미는데 P만 바꾸면 그 순간 팔이 처지거나 튄다.
    fn switch_gains(&mut self, index: usize, soft: bool, carry: bool) -> Result<(), String> {
        let id = self.ids[index];
        let Some(watch) = &self.balances[index] else {
            return Ok(());
        };
        let (from, to) = if soft {
            (watch.balance.normal.clone(), watch.balance.soft.clone())
        } else {
            (watch.balance.soft.clone(), watch.balance.normal.clone())
        };
        self.joints.trial(id, &to)?;
        if let Some(watch) = &mut self.balances[index] {
            watch.soft = soft;
        }
        let p_gain = |values: &[(Register, i32)]| {
            values
                .iter()
                .find(|(register, _)| *register == reg::P_GAIN)
                .map(|&(_, value)| f64::from(value))
        };
        if carry && let (Some(was), Some(now)) = (p_gain(&from), p_gain(&to)) {
            self.carry_push(index, was / now);
        }
        // 마찰의 끝은 처짐 보정의 크기로 기억한다: 게인이 바뀌면 같은 마찰을 다른 크기로 넘는다
        self.edges[index] = [None, None];
        self.breaking[index] = None;
        self.crossing[index] = Crossing::Ready;
        let values: Vec<String> = to
            .iter()
            .map(|(register, value)| format!("{} {value}", register.name))
            .collect();
        let torque = self.holding_torques().map_or_else(String::new, |tau| {
            format!(" (버팀 토크 {:.2} N·m)", tau[index])
        });
        let what = if soft {
            "균형 자세의 게인을 쓴다"
        } else {
            "구운 게인으로 되돌린다"
        };
        self.notes.push(format!(
            "{}: {what}: {}{torque}",
            self.name(id),
            values.join(", ")
        ));
        Ok(())
    }

    /// P가 1/`ratio`로 바뀌어도 서보가 미는 힘이 그대로이게, 마지막에 읽은 목표와 위치의 차이를 처짐 보정에 옮긴다
    /// ([`BALANCE_CARRY_RAD`]까지). 처짐 보정을 껐으면 옮기지 않는다: 옮긴 것을 다시 맞출 것이 없다.
    fn carry_push(&mut self, index: usize, ratio: f64) {
        if self.settings.sag_gain <= 0.0 {
            return;
        }
        let id = self.ids[index];
        let Some(&(_, state)) = self.states.iter().find(|(known, _)| *known == id) else {
            return;
        };
        let Ok(servo) = self.joints.servo(id) else {
            return;
        };
        let (Some(goal), Some(now)) = (
            servo.angle_at(state.goal_position),
            servo.angle_at(state.position),
        ) else {
            return;
        };
        let push = ((goal - now) * (ratio - 1.0)).clamp(-BALANCE_CARRY_RAD, BALANCE_CARRY_RAD);
        let max = self.settings.sag_max;
        self.corrections[index] = (self.corrections[index] + push).clamp(-max, max);
    }

    /// 토크를 끈 뒤 구운 게인으로 되돌린다: 다음에 켤 때 서보의 값이 로봇 설정과 같다. 되돌리지 못해도 토크 끄기는
    /// 끝난 것이다 (켜기 전 점검이 균형 자세의 게인을 받는다, [`Joints::check_ready`]).
    fn undo_balance(&mut self) {
        for index in 0..self.balances.len() {
            if self.balances[index].as_ref().is_some_and(|w| w.soft)
                && let Err(error) = self.switch_gains(index, false, false)
            {
                self.notes
                    .push(format!("구운 게인으로 되돌리지 못했다: {error}"));
            }
        }
    }

    /// 균형 자세의 게인을 쓸지 정한다 (처음은 쓴다). 끄면 바로 구운 게인으로 되돌린다: 서보 값을 바꿔 보는 시험
    /// 순서([`crate::trial`])는 꺼 둔다 (쓰기 전 값과 되돌릴 값이 섞이지 않게).
    pub fn set_balance(&mut self, on: bool) -> Result<(), String> {
        self.balancing = on;
        if on {
            return Ok(());
        }
        for index in 0..self.balances.len() {
            if self.balances[index].as_ref().is_some_and(|w| w.soft) {
                self.switch_gains(index, false, true)?;
            }
        }
        Ok(())
    }

    /// 지난번에 가져간 뒤 생긴, 기록에 남길 글 (게인을 바꾼 것).
    pub fn take_notes(&mut self) -> Vec<String> {
        std::mem::take(&mut self.notes)
    }

    /// 마지막에 읽은 서보 위치의 각 [rad].
    fn angle_now(&self, id: u8) -> Option<f64> {
        let (_, state) = self.states.iter().find(|(known, _)| *known == id)?;
        self.joints.servo(id).ok()?.angle_at(state.position)
    }

    /// 마지막에 읽은 그리퍼의 열림 폭 [mm].
    fn width_now(&self, id: u8, radius: f64) -> Option<f64> {
        self.angle_now(id).map(|angle| 2.0 * radius * angle)
    }

    /// 그리퍼 목표를 빠르기만큼 옮긴다. 목표 폭의 목표를 쓴 뒤의 박자부터, 새로 읽은 위치와 부하로 닿았는지
    /// 잡았는지 본다 (목표를 쓰기 전에 읽은 상태로 보면 한 박자 늦은 값이다).
    fn advance_gripper(&mut self, dt: f64) {
        let Some(gripper) = &self.gripper else {
            return;
        };
        if gripper.state != Grip::Moving {
            return;
        }
        let (id, radius, tolerance) = (gripper.id, gripper.radius, gripper.tolerance);
        // 막혀 멈췄는지는 위치로 본다: 서보의 움직임 값은 막힌 채 밀어도 1.5초 동안 1이었다 (2026-11-13 실물 기록)
        let position = self
            .states
            .iter()
            .find(|(known, _)| *known == id)
            .map(|(_, state)| state.position);
        let still = match (gripper.last_position, position) {
            (Some(before), Some(now)) if (now - before).abs() <= 1 => gripper.still_ticks + 1,
            _ => 0,
        };
        let end = gripper.target / (2.0 * radius);
        let step = gripper.speed / (2.0 * radius) * dt;
        // 목표 폭에 이르면 목표를 끝 값 그대로 두므로, 다음 박자부터는 차이가 정확히 0이다
        let written = gripper.goal == end;
        let goal = if (end - gripper.goal).abs() <= step {
            end
        } else {
            gripper.goal + step.copysign(end - gripper.goal)
        };
        let target = gripper.target;
        let judged = if written {
            self.judge_grip(id, radius, target, tolerance, still)
        } else {
            None
        };
        if let Some(gripper) = &mut self.gripper {
            gripper.goal = goal;
            gripper.last_position = position;
            gripper.still_ticks = still;
            if let Some(state) = judged {
                gripper.state = state;
            }
        }
    }

    /// 쥔 채 팔이 [`EASE_AFTER_S`] 넘게 서 있으면 토크 한도를 낮추고, 팔이나 손가락이 움직이면 도로 올린다. 막힌 채
    /// 미는 서보는 한도만큼의 전류를 내내 흘려 그 제곱으로 뜨거워진다: 도구를 15 %로 38분 쥔 실물 판에서 34에서
    /// 50 °C(보호 정지 기준)까지 올랐고, 쥔 시간의 63 %는 팔이 5초 넘게 서 있던 때다 (2026-12-27). 낮춘 뒤에는
    /// 감속기의 마찰이 조인 것을 버틴다. 한도는 서보에서 읽은 값과 견주므로, 낮춘 채 컨트롤러가 다시 떠도 도로
    /// 올라간다.
    fn ease_grip(&mut self, dt: f64) {
        let standing = self.mode == Mode::Holding;
        let Some(gripper) = &mut self.gripper else {
            return;
        };
        gripper.rested = if standing && matches!(gripper.state, Grip::Grasped(_)) {
            gripper.rested + dt
        } else {
            0.0
        };
        gripper.wait = (gripper.wait - dt).max(0.0);
        let want = if gripper.rested >= EASE_AFTER_S {
            gripper.hold
        } else {
            gripper.force
        };
        let id = gripper.id;
        let now = self
            .states
            .iter()
            .find(|(known, _)| *known == id)
            .map(|(_, state)| state.torque_limit);
        if now.is_none_or(|now| now == want) || gripper.wait > 0.0 {
            return;
        }
        gripper.wait = EASE_RETRY_S;
        if let Err(error) = self.joints.limit_torque(id, want) {
            self.notes
                .push(format!("쥐는 힘의 한도를 바꾸지 못했다: {error}"));
        }
    }

    /// 목표 폭에 이른 뒤의 판정: 폭이 목표 안이면 닿음, 위치가 [`GRIP_STILL_TICKS`] 박자 동안 그대로인 채 토크
    /// 한도 가까이 밀고 있으면 잡음.
    fn judge_grip(
        &self,
        id: u8,
        radius: f64,
        target: f64,
        tolerance: f64,
        still: u32,
    ) -> Option<Grip> {
        let width = self.width_now(id, radius)?;
        if (width - target).abs() <= tolerance {
            return Some(Grip::Reached(width));
        }
        let (_, state) = self.states.iter().find(|(known, _)| *known == id)?;
        let pushing = state.torque_limit > 0 && state.load.abs() * 10 >= state.torque_limit * 8;
        (pushing && still >= GRIP_STILL_TICKS).then_some(Grip::Grasped(width))
    }

    /// 이번 박자에 쓸 목표: 팔 관절(목표 + 처짐 보정)과 그리퍼. 팔 관절의 목표는 소프트 한계 안이어야 하고(아니면
    /// 위층의 잘못이라 고장), 처짐 보정을 더한 값만 한계 안으로 자른다.
    fn goals(&self) -> Result<Vec<(u8, i32)>, String> {
        let mut goals = Vec::with_capacity(self.ids.len() + 1);
        for ((&id, (&angle, &correction)), &lead) in self
            .ids
            .iter()
            .zip(self.following.iter().zip(&self.corrections))
            .zip(&self.leads)
        {
            let servo = self.joints.servo(id)?;
            if !servo.reaches(angle) {
                return Err(format!(
                    "{}: 목표 {angle} rad가 소프트 한계 밖이거나 수가 아니다",
                    servo.name
                ));
            }
            let raw = servo
                .raw_at(angle + correction + lead)
                .ok_or_else(|| format!("{}: 처짐 보정이 수가 아니다", servo.name))?;
            goals.push((id, raw.clamp(servo.min_raw, servo.max_raw)));
        }
        if let Some(gripper) = &self.gripper {
            let servo = self.joints.servo(gripper.id)?;
            let raw = servo
                .raw_at(gripper.goal)
                .ok_or_else(|| format!("{}: 그리퍼 목표가 수가 아니다", servo.name))?;
            goals.push((gripper.id, raw.clamp(servo.min_raw, servo.max_raw)));
        }
        Ok(goals)
    }

    /// 조그를 한 박자 진행한다. 명령이 끊기면 목표 속도를 0으로 둔다. 소프트 한계에 다가간 관절은 위치 제어로 바꿔
    /// 한계 바로 앞에 세우고, 명령이 그 한계 쪽을 가리키는 동안 그대로 둔다 (속도 제어로 멈추게 하면 감속하는 사이
    /// 남은 거리가 다시 넉넉해 보여 또 가속하다 한계를 넘었다). 반대쪽을 가리키면 요청한 속도로 돌아간다. 직교
    /// 조그는 한 관절이라도 한계 앞에 오면 전체를 세운다 (그 관절만 서면 손끝이 곧은 길을 벗어난다). 명령이 끊기거나
    /// 0이 되고 다 서면 붙잡는다.
    fn advance_jog(&mut self, dt: f64) -> Result<(), String> {
        let limits = self.angle_limits()?;
        // 조그는 관절마다 사람 쪽 한계로 간다 (0032의 관절마다 이동 한계 5)
        let human = &self.human;
        let lead = &self.lead;
        // 직교 조그의 자세는 실제 관절 각이다 (관절 각 보정): 조그 궤적 생성기는 서보 각을 따른다
        let pose_now: Option<[f64; 6]> = self.jog.as_ref().and_then(|jog| {
            let servo: Vec<f64> = (0..jog.requested.len())
                .map(|i| jog.input.current_position[i])
                .collect();
            match &self.angle_correction {
                Some(correction) => correction.to_joint(&servo),
                None => servo.try_into().ok(),
            }
        });
        let Some(jog) = &mut self.jog else {
            self.mode = Mode::Holding;
            self.leads.iter_mut().for_each(|lead| *lead = 0.0);
            return Ok(());
        };
        let n = jog.requested.len();
        if jog.dt != dt {
            jog.otg = Ruckig::new(Some(n), dt);
            jog.dt = dt;
        }
        jog.since += dt;
        let alive = jog.since <= JOG_TIMEOUT;
        let near_edge = |input: &InputParameter<0>, i: usize, want: f64, limit: (f64, f64)| {
            braking_edge(
                input.current_position[i],
                input.current_velocity[i],
                input.current_acceleration[i],
                want,
                limit,
                (human[i].acceleration, human[i].jerk, dt),
            )
        };
        // 직교 조그: 도구 끝점의 속도를 플랜지 속도로 바꾸고, 지금 자세의 야코비안으로 관절 속도로 바꾼다
        let mut blocked = None;
        if let (Some(twist), Some(kinematics), Some(q)) =
            (jog.cartesian, &self.kinematics, pose_now)
        {
            let flange = kinematics.flange_twist(&q, &twist);
            let qd = kinematics.joint_velocity(&q, &flange, CARTESIAN_DAMPING);
            // 한계를 넘는 관절이 있으면 방향을 지킨 채 모든 관절을 같은 비율로 줄인다 (가장 많이 넘는 관절에 맞춘다)
            let shrink = qd.iter().zip(human).fold(1.0_f64, |shrink, (v, h)| {
                if v.abs() > h.speed {
                    shrink.min(h.speed / v.abs())
                } else {
                    shrink
                }
            });
            jog.requested = qd.iter().map(|v| v * shrink).collect();
            if alive {
                blocked = (0..n)
                    .find(|&i| near_edge(&jog.input, i, jog.requested[i], limits[i]).is_some());
            }
            if blocked.is_some() {
                jog.cartesian = None;
                jog.requested.fill(0.0);
            }
        }
        let mut interfaces = vec![ControlInterface::Velocity; n];
        for (i, &limit) in limits.iter().enumerate() {
            let want = if alive {
                jog.requested[i].clamp(-human[i].speed, human[i].speed)
            } else {
                0.0
            };
            let toward = want.signum();
            // 그쪽 한계 앞에 다가갔거나, 이미 그쪽 한계에 서 있고 명령이 여전히 그쪽을 가리키면 위치 제어로 세운다
            let near = near_edge(&jog.input, i, want, limit);
            let held = want != 0.0 && jog.at_limit[i] == toward;
            if near.is_some() || held {
                let edge = if want > 0.0 {
                    limit.1 - JOG_MARGIN
                } else {
                    limit.0 + JOG_MARGIN
                };
                interfaces[i] = ControlInterface::Position;
                jog.input.target_position[i] = edge;
                jog.input.target_velocity[i] = 0.0;
                jog.at_limit[i] = toward;
            } else {
                jog.input.target_velocity[i] = want;
                jog.at_limit[i] = 0.0;
            }
        }
        jog.input.per_dof_control_interface = Some(DataArrayOrVec::Heap(interfaces));
        let result = jog
            .otg
            .update(&jog.input, &mut jog.output)
            .map_err(|e| format!("조그 궤적을 만들지 못했다: {e:?}"))?;
        for i in 0..n {
            self.following[i] = jog.output.new_position[i];
        }
        // 앞당김 (0042의 D, 0043): 지금 명령대로 가면 앞당김 시간 뒤에 있을 자리. 조그 궤적 생성기의 궤적 위라,
        // 명령이 0이 되어 서는 중이면 서는 궤적 위이고 설 자리를 넘지 않는다 (한계 앞에서 세우는 관절도 그 자리까지다).
        // 앞당김 시간은 관절마다 그 관절의 지금 목표 속도로 고른다
        let mut leads = vec![0.0; n];
        let times: Vec<f64> = (0..n)
            .map(|i| lead[i].at(jog.output.new_velocity[i]))
            .collect();
        let ahead_at = |time: f64| {
            let mut ahead: DataArrayOrVec<f64, 0> = DataArrayOrVec::Heap(vec![0.0; n]);
            jog.output.trajectory.at_time(
                jog.output.time + time,
                &mut Some(&mut ahead),
                &mut None,
                &mut None,
                &mut None,
                &mut None,
            );
            ahead
        };
        if times.iter().any(|&t| t > 0.0) {
            if times.windows(2).all(|pair| pair[0] == pair[1]) {
                let ahead = ahead_at(times[0]);
                for (i, lead) in leads.iter_mut().enumerate() {
                    *lead = ahead[i] - jog.output.new_position[i];
                }
            } else {
                for (i, lead) in leads.iter_mut().enumerate() {
                    *lead = ahead_at(times[i])[i] - jog.output.new_position[i];
                }
            }
        }
        jog.output.pass_to_input(&mut jog.input);
        let released = !alive || jog.requested.iter().all(|v| *v == 0.0);
        let finished = released && matches!(result, RuckigResult::Finished);
        if finished {
            self.jog = None;
            self.mode = Mode::Holding;
            leads.fill(0.0);
        }
        self.leads = leads;
        if let Some(i) = blocked {
            self.jog_latch = Some(format!(
                "{}가 소프트 한계 앞이라 직교 조그를 세웠다",
                self.name(self.ids[i])
            ));
        }
        Ok(())
    }

    /// 팔 관절마다 소프트 한계 [rad] (서보 값의 한계에서, 관절 순서).
    fn angle_limits(&self) -> Result<Vec<(f64, f64)>, String> {
        self.ids
            .iter()
            .map(|&id| {
                let servo = self.joints.servo(id)?;
                let (a, b) = (servo.angle_at(servo.min_raw), servo.angle_at(servo.max_raw));
                match (a, b) {
                    (Some(a), Some(b)) => Ok((a.min(b), a.max(b))),
                    _ => Err(format!("{}: 영점이 없다", servo.name)),
                }
            })
            .collect()
    }

    /// 고장으로 멈춘다: 궤적과 조그를 버리고 팔 관절을 읽은 자리에 세운다 ([`RunLoop::hold_where_measured`]). 토크를
    /// 끄고 식히던 중이면 목표를 쓰지 않는다.
    fn fault(&mut self, kind: FaultKind, servo: Option<u8>, reason: String) {
        self.playing = None;
        self.jog = None;
        if !matches!(self.mode, Mode::Fault(_)) {
            let cooling = self.mode == Mode::Cooling;
            self.mode = Mode::Fault(reason);
            self.fault_kind = Some((kind, servo));
            if !cooling {
                self.hold_where_measured();
            }
        }
    }

    /// 받은 궤적(실제 관절 각)의 꼴과 속도(관절마다 그 관절의 속도 한계)를 검사하고, 받을 수 있으면 관절마다 가장
    /// 빠른 속도 [rad/s]를 낸다.
    fn check_speeds(&self, trajectory: &Trajectory) -> Result<Vec<f64>, String> {
        let points = &trajectory.points;
        let count = self.ids.len();
        let Some((first_time, _)) = points.first() else {
            return Err("궤적에 점이 없다".to_owned());
        };
        if *first_time != 0.0 {
            return Err(format!("첫 점의 시각은 0이다: {first_time}"));
        }
        for (time, angles) in points {
            if angles.len() != count {
                return Err(format!(
                    "점마다 관절 {count}개의 각이 있어야 한다: {}개",
                    angles.len()
                ));
            }
            if !time.is_finite() || angles.iter().any(|angle| !angle.is_finite()) {
                return Err("궤적에 수가 아닌 값이 있다".to_owned());
            }
        }
        let mut peaks = vec![0.0_f64; count];
        for pair in points.windows(2) {
            let ((t0, q0), (t1, q1)) = (&pair[0], &pair[1]);
            if t1 <= t0 {
                return Err(format!("시각은 늘어야 한다: {t0} → {t1} s"));
            }
            for (index, (a, b)) in q0.iter().zip(q1).enumerate() {
                let speed = (b - a).abs() / (t1 - t0);
                peaks[index] = peaks[index].max(speed);
                let limit = self.motions[index].speed;
                if speed > limit * (1.0 + SPEED_TOLERANCE) {
                    return Err(format!(
                        "{}: {t0}~{t1} s의 속도 {speed:.3} rad/s가 한계 {limit:.3} rad/s를 넘는다",
                        self.name(self.ids[index])
                    ));
                }
            }
        }
        Ok(peaks)
    }

    /// 실제 관절 각의 궤적을 서보 각으로 바꾼다 (관절 각 보정이 없으면 그대로). 점마다 앞 점의 서보 각에서 풀기
    /// 시작한다.
    fn servo_trajectory(&self, trajectory: Trajectory) -> Result<Trajectory, String> {
        let Some(correction) = &self.angle_correction else {
            return Ok(trajectory);
        };
        let mut start: Option<[f64; 6]> = None;
        let mut points = Vec::with_capacity(trajectory.points.len());
        for (time, angles) in trajectory.points {
            let servo = correction.to_servo(&angles, start.as_ref())?;
            start = Some(servo);
            points.push((time, servo.to_vec()));
        }
        Ok(Trajectory { points })
    }

    /// 서보 각으로 바꾼 궤적이 지금 목표에서 시작하고 서보 값의 한계 안인지 본다.
    fn check_trajectory(&self, trajectory: &Trajectory) -> Result<(), String> {
        let points = &trajectory.points;
        let Some((_, first)) = points.first() else {
            return Err("궤적에 점이 없다".to_owned());
        };
        for (index, (&start, &now)) in first.iter().zip(&self.following).enumerate() {
            if (start - now).abs() > self.settings.start_tolerance {
                return Err(format!(
                    "{}: 첫 점 {start:.4} rad가 지금 목표 {now:.4} rad에서 시작하지 않는다",
                    self.name(self.ids[index])
                ));
            }
        }
        for (time, angles) in points {
            for (index, &angle) in angles.iter().enumerate() {
                let servo = self.joints.servo(self.ids[index])?;
                if !servo.reaches(angle) {
                    return Err(format!(
                        "{}: {time} s의 {angle:.4} rad가 소프트 한계 밖이다{}",
                        servo.name,
                        if self.angle_correction.is_some() {
                            " (관절 각 보정을 뺀 서보 각)"
                        } else {
                            ""
                        }
                    ));
                }
            }
        }
        Ok(())
    }
}

/// 궤적의 `time` 시각 관절 각 (점 사이는 곧게). 끝을 지났으면 마지막 점과 `true`.
/// 조그로 `want` 쪽으로 가는 관절이 소프트 한계 앞에 서야 하는가: 그쪽 한계까지 남은 거리가 멈추는 데 드는 거리
/// 어림(지금 속도와 가속에서, 여유 포함) 안이면 그 한계 바로 앞 자리를 낸다. 마지막 인자는 가속 한계, 저크 한계,
/// 박자 길이다.
///
/// 그쪽으로 가속 중이면 가속을 0으로 거두는 동안(가속 / 저크 초) 더 가고 더 빨라진다. 그 거리를 빼면 가속 중에
/// 한계로 다가갈 때 모자란다 (시험 설정에서 한계를 0.007 rad 넘었고, 로봇 설정으로 계산하면 약 2° 모자랐다).
fn braking_edge(
    position: f64,
    velocity: f64,
    acceleration: f64,
    want: f64,
    (low, high): (f64, f64),
    (a_max, j_max, dt): (f64, f64, f64),
) -> Option<f64> {
    if want == 0.0 {
        return None;
    }
    let toward = want.signum();
    let v = (velocity * toward).max(0.0);
    let a0 = (acceleration * toward).max(0.0);
    // 가속을 거두는 동안 가는 거리와, 그동안 붙는 빠르기
    let ramp = v * a0 / j_max + a0.powi(3) / (3.0 * j_max * j_max);
    let speed = v + a0 * a0 / (2.0 * j_max);
    let braking =
        ramp + speed * speed / (2.0 * a_max) + speed * (a_max / j_max + 2.0 * dt) + JOG_MARGIN;
    let edge = if want > 0.0 {
        high - JOG_MARGIN
    } else {
        low + JOG_MARGIN
    };
    ((edge - position) * toward <= braking).then_some(edge)
}

/// 궤적의 `time` 시각 관절 각 (점 사이는 곧게 잇는다)과 끝났는지. `cursor`는 지난 구간의 끝 점이고, 시각은 늘기만
/// 하므로 거기서부터 찾는다 (긴 궤적도 박자마다 처음부터 훑지 않는다).
fn sample(trajectory: &Trajectory, time: f64, cursor: &mut usize) -> (Vec<f64>, bool) {
    let points = &trajectory.points;
    let Some((last_time, last)) = points.last() else {
        return (Vec::new(), true);
    };
    if time >= *last_time {
        return (last.clone(), true);
    }
    let mut next = (*cursor).max(1);
    while next < points.len() - 1 && points[next].0 <= time {
        next += 1;
    }
    *cursor = next;
    let ((t0, q0), (t1, q1)) = (&points[next - 1], &points[next]);
    let s = (time - t0) / (t1 - t0);
    let angles = q0.iter().zip(q1).map(|(a, b)| a + (b - a) * s).collect();
    (angles, false)
}

#[cfg(test)]
mod tests {
    use horibot_servo::feetech::Bus;
    use horibot_servo::feetech::fake::{FakePort, FakeServo, open_fake_bus};
    use horibot_servo::feetech::registers as reg;

    use super::*;
    use crate::joints::{BENCH_CAPS, Caps, Servo, programmed};
    use crate::settings::{
        Balance, Calibration, Direction, JointLimits, RAD_PER_STEP, Settings, TEST_GRIPPER, TEST_J3,
    };

    /// 시험용 기준값 (로봇 설정의 시험값보다 빠르게 움직여 시험을 짧게 한다)
    const SETTINGS: LoopSettings = LoopSettings {
        max_speed: 2.0,
        start_tolerance: 0.01,
        temperature_warn: 50.0,
        temperature_rest: 55.0,
        voltage_warn: 11.0,
        sag_gain: 0.0,
        sag_max: 0.05,
        sag_breakaway: 0.0,
        lead: 0.0,
        lead_fast: 0.0,
        lead_slow_speed: None,
        max_acceleration: 2.0,
        max_jerk: 10.0,
        max_tool_speed: 0.05,
        max_tool_rotation: 0.5,
        following_error: 0.2,
        following_time: 0.3,
        load_limit: 0.95,
        load_time: 2.0,
        torque_cap: 400,
    };
    const DT: f64 = 0.01;

    /// 모든 관절이 실행 루프의 값인 이동 한계 (관절마다 값을 적지 않은 관절)
    fn base_limits(settings: &LoopSettings, joints: usize) -> crate::plan::MotionLimits {
        crate::plan::MotionLimits::same(
            joints,
            settings.max_speed,
            settings.max_acceleration,
            settings.max_jerk,
        )
    }

    /// J3과 J4 (둘 다 옛 시험의 J3 한계 -30°~118°, 영점 2048에서 0°)
    fn two_joints_with(settings: LoopSettings) -> RunLoop<Bus<FakePort>> {
        two_joints_built(settings, [JointLimits::default(); 2], |_| {})
    }

    /// 관절마다 이동 한계를 적은 J3과 J4 (적지 않은 값은 `settings`의 값이다)
    fn two_joints_limited(
        settings: LoopSettings,
        limits: [JointLimits; 2],
    ) -> RunLoop<Bus<FakePort>> {
        two_joints_built(settings, limits, |_| {})
    }

    /// 세우기 전에 가짜 서보마다 `prepare`를 부른다 (세울 때 처음 읽는 값을 정한다).
    fn two_joints_reading(prepare: impl Fn(&mut FakeServo)) -> RunLoop<Bus<FakePort>> {
        two_joints_built(SETTINGS, [JointLimits::default(); 2], prepare)
    }

    fn two_joints_built(
        settings: LoopSettings,
        limits: [JointLimits; 2],
        prepare: impl Fn(&mut FakeServo),
    ) -> RunLoop<Bus<FakePort>> {
        let j3 = Settings::parse(TEST_J3)
            .unwrap()
            .joint("j3")
            .unwrap()
            .clone();
        let servos = [("j3", 3, limits[0]), ("j4", 4, limits[1])].map(|(name, id, limits)| {
            let mut joint = j3.clone();
            joint.name = name;
            joint.id = id;
            joint.limits = limits;
            joint.calibration = Some(Calibration {
                pin: 0.0,
                zero_raw: 2048,
                direction: Direction::Same,
                position_offset: 0,
            });
            Servo::from_joint(&joint).unwrap()
        });
        let bus = open_fake_bus(servos.iter().map(|servo| {
            let mut fake = programmed(FakeServo::with(servo.id, 2825, 2048), servo);
            prepare(&mut fake);
            fake
        }));
        RunLoop::start(
            Joints::open(bus, servos.to_vec(), Caps::for_loop(&settings)).unwrap(),
            settings,
            None,
        )
        .unwrap()
    }

    fn two_joints() -> RunLoop<Bus<FakePort>> {
        two_joints_with(SETTINGS)
    }

    fn line(to: [f64; 2], seconds: f64) -> Trajectory {
        Trajectory {
            points: vec![(0.0, vec![0.0, 0.0]), (seconds, to.to_vec())],
        }
    }

    fn fake(run: &mut RunLoop<Bus<FakePort>>, index: usize) -> &mut FakeServo {
        &mut run.joints.wire().servos[index]
    }

    fn position(run: &mut RunLoop<Bus<FakePort>>, index: usize) -> i32 {
        fake(run, index).get(reg::PRESENT_POSITION)
    }

    /// 붙잡을 때까지 박자를 돌린다 (넉넉히 1000박자까지).
    fn until_holding(run: &mut RunLoop<Bus<FakePort>>) {
        for _ in 0..1000 {
            if run.tick(DT) == &Mode::Holding {
                return;
            }
        }
        panic!("붙잡지 않았다: {:?}", run.mode());
    }

    fn steps(angle: f64) -> i32 {
        2048 + (angle / RAD_PER_STEP).round() as i32
    }

    /// 기억한 마찰의 끝 [rad] (자세가 바뀌었는지는 보지 않는다).
    fn stored_edge(run: &RunLoop<Bus<FakePort>>, index: usize, side: f64) -> Option<f64> {
        run.edges[index][side_slot(side)]
            .as_ref()
            .map(|edge| edge.correction)
    }

    #[test]
    fn starts_by_holding_the_present_goals() {
        let run = two_joints();
        assert_eq!(run.mode(), &Mode::Holding);
        assert_eq!(run.targets(), [0.0, 0.0]);
        assert!(run.states().iter().all(|(_, state)| state.torque_on()));
        assert!(run.warnings().is_empty());
    }

    #[test]
    fn follows_a_trajectory_and_holds_at_the_end() {
        let mut run = two_joints();
        run.submit(line([0.5, -0.2], 1.0)).unwrap();
        for _ in 0..50 {
            run.tick(DT);
        }
        assert_eq!(run.mode(), &Mode::Moving);
        assert!(
            (run.targets()[0] - 0.25).abs() < 1e-6,
            "{:?}",
            run.targets()
        );
        assert_eq!(position(&mut run, 0), steps(run.targets()[0]));
        until_holding(&mut run);
        assert_eq!(run.targets(), [0.5, -0.2]);
        assert_eq!(position(&mut run, 0), steps(0.5));
        assert_eq!(position(&mut run, 1), steps(-0.2));
    }

    #[test]
    fn bad_trajectories_are_refused_whole() {
        let mut run = two_joints();
        let cases = [
            (Trajectory { points: vec![] }, "점이 없다"),
            (
                Trajectory {
                    points: vec![(0.5, vec![0.0, 0.0])],
                },
                "첫 점의 시각",
            ),
            (
                Trajectory {
                    points: vec![(0.0, vec![0.0])],
                },
                "관절 2개",
            ),
            (
                Trajectory {
                    points: vec![(0.0, vec![0.0, 0.0]), (0.0, vec![0.0, 0.0])],
                },
                "시각은 늘어야",
            ),
            (
                Trajectory {
                    points: vec![(0.0, vec![0.1, 0.0]), (1.0, vec![0.2, 0.0])],
                },
                "시작하지 않는다",
            ),
            (line([0.5, 0.0], 0.1), "속도"),
            (line([2.5, 0.0], 2.0), "소프트 한계 밖"), // 143° > 118°
        ];
        for (trajectory, expected) in cases {
            let message = run.submit(trajectory).unwrap_err();
            assert!(message.contains(expected), "{expected}: {message}");
        }
        assert_eq!(run.mode(), &Mode::Holding);
        run.submit(line([0.5, 0.0], 1.0)).unwrap();
        let message = run.submit(line([0.5, 0.0], 1.0)).unwrap_err();
        assert!(message.contains("움직이는 중"), "{message}");
    }

    #[test]
    fn stop_slows_down_on_the_same_path_and_holds() {
        let mut run = two_joints();
        run.submit(line([1.0, 0.5], 1.0)).unwrap();
        for _ in 0..30 {
            run.tick(DT);
        }
        run.stop();
        assert_eq!(run.mode(), &Mode::Stopping);
        until_holding(&mut run);
        // 가장 빠른 관절이 1 rad/s라 재생 빠르기를 가속 2 / 1, 저크 10 / 1로 줄인다: 0.5 + 0.2 = 0.7초에 걸쳐
        // 서며 궤적 시각으로 0.35초만큼 더 간다
        let [a, b] = [run.targets()[0], run.targets()[1]];
        assert!((0.62..0.68).contains(&a), "{a}");
        assert!((b - a / 2.0).abs() < 1e-9, "같은 길이 아니다: {a} {b}");
        let held = position(&mut run, 0);
        for _ in 0..20 {
            run.tick(DT);
        }
        assert_eq!(position(&mut run, 0), held);
    }

    #[test]
    fn stop_stays_within_the_acceleration_and_jerk_limits() {
        use crate::plan::move_joints;
        let settings = LoopSettings {
            max_speed: 0.5,
            max_acceleration: 1.0,
            max_jerk: 5.0,
            ..SETTINGS
        };
        let mut run = two_joints_with(settings);
        let limits = base_limits(&settings, 2);
        run.submit(move_joints(run.targets(), &[1.5, 0.0], &limits, DT).unwrap())
            .unwrap();
        let mut path = Vec::new();
        for _ in 0..150 {
            run.tick(DT);
            path.push(run.targets()[0]);
        }
        // 0.5 rad/s로 가는 중에 정지: 가속 1, 저크 5로 0.5 + 0.2 = 0.7초에 걸쳐 선다
        run.stop();
        let mut ticks = 0;
        while run.tick(DT) != &Mode::Holding {
            path.push(run.targets()[0]);
            ticks += 1;
            assert!(ticks < 200, "서지 않았다");
        }
        path.push(run.targets()[0]);
        assert!((65..=75).contains(&ticks), "{ticks}");
        let differences = |values: &[f64]| -> Vec<f64> {
            values.windows(2).map(|p| (p[1] - p[0]) / DT).collect()
        };
        let acceleration = differences(&differences(&path[100..]));
        let jerk = differences(&acceleration);
        let peak = |values: &[f64]| values.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        assert!(peak(&acceleration) <= 1.0 * 1.02, "{}", peak(&acceleration));
        assert!(peak(&jerk) <= 5.0 * 1.1, "{}", peak(&jerk));
    }

    /// 정지의 저크는 가속 ÷ 0.2 s다 (0032의 관절마다 이동 한계 2): 이동의 저크 한계가 그보다 작아도 정지는 늦어지지
    /// 않는다.
    #[test]
    fn a_gentle_jerk_limit_does_not_slow_the_stop() {
        use crate::plan::move_joints;
        let settings = LoopSettings {
            max_speed: 0.5,
            max_acceleration: 1.0,
            max_jerk: 2.0, // 가속 ÷ 0.5 s
            ..SETTINGS
        };
        let mut run = two_joints_with(settings);
        let limits = base_limits(&settings, 2);
        run.submit(move_joints(run.targets(), &[1.5, 0.0], &limits, DT).unwrap())
            .unwrap();
        let mut path = Vec::new();
        for _ in 0..150 {
            run.tick(DT);
            path.push(run.targets()[0]);
        }
        // 0.5 rad/s로 가는 중에 정지: 가속 1, 저크 5(가속 ÷ 0.2 s)로 0.5 + 0.2 = 0.7초에 선다. 저크 2로는 1초다
        run.stop();
        let mut ticks = 0;
        while run.tick(DT) != &Mode::Holding {
            path.push(run.targets()[0]);
            ticks += 1;
            assert!(ticks < 200, "서지 않았다");
        }
        path.push(run.targets()[0]);
        assert!((65..=75).contains(&ticks), "{ticks}");
        let differences = |values: &[f64]| -> Vec<f64> {
            values.windows(2).map(|p| (p[1] - p[0]) / DT).collect()
        };
        let acceleration = differences(&differences(&path[100..]));
        let jerk = differences(&acceleration);
        let peak = |values: &[f64]| values.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        assert!(peak(&acceleration) <= 1.0 * 1.02, "{}", peak(&acceleration));
        assert!(peak(&jerk) <= 5.0 * 1.1, "{}", peak(&jerk));
    }

    #[test]
    fn pause_keeps_the_path_and_continue_finishes_it() {
        let mut run = two_joints();
        run.submit(line([1.0, 0.5], 1.0)).unwrap();
        for _ in 0..30 {
            run.tick(DT);
        }
        run.pause().unwrap();
        assert_eq!(run.mode(), &Mode::Paused);
        // 정지처럼 0.7초에 걸쳐 서고, 선 뒤에도 궤적을 둔 채 멈춤이다
        for _ in 0..100 {
            run.tick(DT);
        }
        assert_eq!(run.mode(), &Mode::Paused);
        let [a, b] = [run.targets()[0], run.targets()[1]];
        assert!((0.62..0.68).contains(&a), "{a}");
        assert!((b - a / 2.0).abs() < 1e-9, "같은 길이 아니다: {a} {b}");
        let held = position(&mut run, 0);
        for _ in 0..20 {
            run.tick(DT);
        }
        assert_eq!(position(&mut run, 0), held);
        assert_eq!(run.targets()[0], a);
        // 멈춘 동안에는 새 궤적과 조그를 받지 않는다
        let message = run.submit(line([0.1, 0.0], 1.0)).unwrap_err();
        assert!(message.contains("멈춤 중"), "{message}");
        assert!(run.jog(&[0.1, 0.0]).is_err());
        // 이어 가면 같은 길로 끝까지 간다
        run.continue_motion().unwrap();
        assert_eq!(run.mode(), &Mode::Moving);
        until_holding(&mut run);
        assert_eq!(run.targets(), &[1.0, 0.5]);
        assert!(
            run.continue_motion().is_err(),
            "멈춤이 아니면 이어 갈 것이 없다"
        );
        assert!(run.pause().is_err(), "재생 중이 아니면 멈출 것이 없다");
    }

    #[test]
    fn stopping_a_paused_path_drops_it_where_it_stands() {
        let mut run = two_joints();
        run.submit(line([1.0, 0.5], 1.0)).unwrap();
        for _ in 0..30 {
            run.tick(DT);
        }
        run.pause().unwrap();
        for _ in 0..100 {
            run.tick(DT);
        }
        let stood = run.targets().to_vec();
        run.stop();
        assert_eq!(run.mode(), &Mode::Holding, "선 채 멈춘 길은 바로 버린다");
        run.tick(DT);
        assert_eq!(run.targets(), stood.as_slice());
        // 감속하는 중의 멈춤에 정지를 걸면 정지가 이어받아 선 뒤 궤적을 버린다
        run.submit(Trajectory {
            points: vec![(0.0, stood.clone()), (1.0, vec![1.5, 0.5])],
        })
        .unwrap();
        for _ in 0..30 {
            run.tick(DT);
        }
        run.pause().unwrap();
        run.tick(DT);
        run.stop();
        assert_eq!(run.mode(), &Mode::Stopping);
        until_holding(&mut run);
    }

    #[test]
    fn the_speed_ratio_slows_playback_within_the_limits() {
        use crate::plan::move_joints;
        let settings = LoopSettings {
            max_speed: 0.5,
            max_acceleration: 1.0,
            max_jerk: 5.0,
            ..SETTINGS
        };
        let mut run = two_joints_with(settings);
        for bad in [0.0, -0.5, 1.5, f64::NAN] {
            assert!(run.set_speed(bad).is_err(), "{bad}");
        }
        // 절반 빠르기로 시작하면 1초짜리 직선이 2초 걸린다
        run.set_speed(0.5).unwrap();
        run.submit(line([0.4, 0.2], 1.0)).unwrap();
        let mut ticks = 0;
        while run.tick(DT) != &Mode::Holding {
            ticks += 1;
            assert!(ticks < 400, "끝나지 않았다");
        }
        assert!((198..=202).contains(&ticks), "{ticks}");
        assert_eq!(run.targets(), &[0.4, 0.2]);
        // 재생 중에 바꾸면 가속·저크 한계 안으로 옮겨 가고 같은 끝에 닿는다
        run.set_speed(1.0).unwrap();
        let limits = base_limits(&settings, 2);
        run.submit(move_joints(run.targets(), &[1.9, 0.2], &limits, DT).unwrap())
            .unwrap();
        let mut path = Vec::new();
        for _ in 0..150 {
            run.tick(DT);
            path.push(run.targets()[0]);
        }
        run.set_speed(0.3).unwrap();
        assert_eq!(run.speed(), 0.3);
        let mut ticks = 0;
        while run.tick(DT) != &Mode::Holding {
            path.push(run.targets()[0]);
            ticks += 1;
            assert!(ticks < 2000, "끝나지 않았다");
        }
        path.push(run.targets()[0]);
        assert_eq!(run.targets(), &[1.9, 0.2]);
        let differences = |values: &[f64]| -> Vec<f64> {
            values.windows(2).map(|p| (p[1] - p[0]) / DT).collect()
        };
        let speed = differences(&path[100..]);
        let acceleration = differences(&speed);
        let jerk = differences(&acceleration);
        let peak = |values: &[f64]| values.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        assert!(peak(&acceleration) <= 1.0 * 1.02, "{}", peak(&acceleration));
        // 저크는 빠르기를 옮기는 동안(바꾼 뒤 0.6초 안, 궤적은 일정한 속도)만 본다: 그 뒤 궤적이 감속하는 동안에는 박자
        // 사이를 곧게 이은 점들을 박자와 어긋난 시각에 읽어, 박자 차분에 속도 계단(0.003 rad/s)이 저크처럼 보인다
        assert!(
            peak(&jerk[40..110]) <= 5.0 * 1.1,
            "{}",
            peak(&jerk[40..110])
        );
        // 바꾼 뒤의 빠르기는 궤적 속도(0.5 rad/s)의 0.3배를 넘지 않는다
        let settled = &speed[speed.len() / 2..];
        assert!(peak(settled) <= 0.5 * 0.3 + 1e-6, "{}", peak(settled));
    }

    #[test]
    fn trajectories_planned_at_the_loop_limits_are_accepted() {
        use crate::plan::move_joints;
        let mut run = two_joints();
        let limits = base_limits(&SETTINGS, 2);
        // 계획기가 한계에 붙여 만든 궤적은 끝자리 오차가 있어도 받는다
        for goal in [
            [0.9, -0.3],
            [-0.4, 1.2],
            [1.8, 0.7],
            [0.1, -0.5],
            [1.2, 1.9],
            [0.0, 0.0],
        ] {
            let trajectory = move_joints(run.targets(), &goal, &limits, DT).unwrap();
            run.submit(trajectory).unwrap();
            until_holding(&mut run);
        }
    }

    /// 관절마다 이동 한계 (0032): 궤적의 속도는 그 관절의 한계로 본다. 적지 않은 값은 실행 루프의 값이다.
    #[test]
    fn each_joint_is_checked_against_its_own_speed_limit() {
        let fast = JointLimits {
            max_speed: Some(3.0),
            ..JointLimits::default()
        };
        let slow = JointLimits {
            max_speed: Some(1.0),
            ..JointLimits::default()
        };
        // 실행 루프의 값은 2 rad/s: J3은 3 rad/s까지, J4는 1 rad/s까지 받는다
        let mut run = two_joints_limited(SETTINGS, [fast, slow]);
        let message = run.submit(line([0.0, 1.5], 1.0)).unwrap_err();
        assert!(
            message.contains("j4") && message.contains("한계 1.000"),
            "{message}"
        );
        run.submit(line([1.0, 0.0], 0.4)).unwrap(); // J3 2.5 rad/s
        until_holding(&mut run);
        assert_eq!(run.targets(), [1.0, 0.0]);
        let faster = Trajectory {
            points: vec![(0.0, vec![1.0, 0.0]), (0.3, vec![2.0, 0.0])], // 3.33 rad/s
        };
        let message = run.submit(faster).unwrap_err();
        assert!(
            message.contains("j3") && message.contains("한계 3.000"),
            "{message}"
        );
    }

    #[test]
    fn bad_tick_lengths_fault_and_late_ticks_advance_only_so_far() {
        for dt in [f64::NAN, -0.01, 0.0, f64::INFINITY] {
            let mut run = two_joints();
            assert!(matches!(run.tick(dt), Mode::Fault(_)), "{dt}");
        }
        // 박자가 1초 밀려도 궤적은 MAX_TICK만큼만 간다 (1 rad/s 궤적이면 0.05 rad)
        let mut run = two_joints();
        run.submit(line([1.0, 0.5], 1.0)).unwrap();
        run.tick(DT);
        let before = run.targets()[0];
        run.tick(1.0);
        let step = run.targets()[0] - before;
        assert!((step - MAX_TICK).abs() < 1e-9, "{step}");
        assert_eq!(run.mode(), &Mode::Moving);
    }

    #[test]
    fn a_blocked_joint_is_relaxed_and_faults() {
        let mut run = two_joints();
        run.submit(line([1.0, 0.5], 1.0)).unwrap();
        for _ in 0..20 {
            run.tick(DT);
        }
        // 책상에 닿아 j3가 더 가지 못한다: 목표는 1 rad/s로 앞서 가고 서보는 토크 한도껏 민다
        fake(&mut run, 0).held = true;
        let mut ticks = 0;
        let reason = loop {
            if let Mode::Fault(reason) = run.tick(DT) {
                break reason.clone();
            }
            ticks += 1;
            assert!(ticks < 200, "막힌 것을 모른다");
        };
        assert!(reason.contains("j3: 목표에서"), "{reason}");
        // 오차가 0.2 rad를 넘기까지 0.2초, 넘은 채 0.3초
        assert!((45..=55).contains(&ticks), "{ticks}");
        // 막힌 관절은 읽은 자리를 목표로 두어 더 밀지 않는다
        let servo = fake(&mut run, 0);
        assert_eq!(
            servo.get(reg::GOAL_POSITION),
            servo.get(reg::PRESENT_POSITION)
        );
    }

    /// 고장 날 때까지 박자를 돌린다 (`most` 박자까지). 고장의 까닭.
    fn until_fault(run: &mut RunLoop<Bus<FakePort>>, most: usize) -> String {
        for _ in 0..most {
            if let Mode::Fault(reason) = run.tick(DT) {
                return reason.clone();
            }
        }
        panic!("고장 나지 않았다: {:?}", run.mode());
    }

    /// 2026-12-10 J4: 앞당김(45°/s에서 11.7°)이 서보의 실제 늦음보다 커서 궤적보다 6.9° 앞서 따라가기 검사에
    /// 걸렸고, 선 뒤에도 서보 목표에 앞당김이 남아 J4가 11°, 걸리지 않은 J6도 6.7° 더 갔다.
    #[test]
    fn a_fault_holds_every_joint_where_it_was_read_without_the_lead() {
        let mut run = two_joints();
        run.set_lead(0.3);
        // 서보가 쓴 목표를 5박자 늦게 따른다: j3는 앞당김 0.3 rad보다 덜 늦어 목표보다 0.25 rad 앞선다
        for index in 0..2 {
            fake(&mut run, index).response_delay = 5;
        }
        run.submit(line([1.0, 0.5], 1.0)).unwrap();
        let reason = until_fault(&mut run, 100);
        assert!(reason.contains("j3: 움직이는 쪽으로 목표보다"), "{reason}");
        assert!(
            reason.contains("앞당김이 서보의 실제 늦음보다 크다"),
            "{reason}"
        );
        // 걸린 j3도 걸리지 않은 j4도 앞당김 없이 이 박자에 읽은 자리를 목표로 쓴다
        let read: Vec<i32> = run
            .states()
            .iter()
            .map(|(_, state)| state.position)
            .collect();
        for (index, position) in read.into_iter().enumerate() {
            assert_eq!(
                fake(&mut run, index).get(reg::GOAL_POSITION),
                position,
                "{index}"
            );
        }
        assert_eq!(run.leads(), &[0.0, 0.0]);
    }

    #[test]
    fn a_joint_falling_behind_its_led_goal_is_reported_as_blocked() {
        let mut run = two_joints();
        // 앞당김(j3 0.1 rad)이 따라가기 기준(0.2 rad)보다 작아 따라가는 동안은 걸리지 않는다
        run.set_lead(0.1);
        run.submit(line([1.0, 0.5], 1.0)).unwrap();
        for _ in 0..20 {
            run.tick(DT);
        }
        assert_eq!(run.mode(), &Mode::Moving);
        fake(&mut run, 0).held = true;
        let reason = until_fault(&mut run, 200);
        assert!(
            reason.contains("j3: 목표보다") && reason.contains("뒤처진"),
            "{reason}"
        );
        assert!(reason.contains("막혔거나 부딪혔을 수 있다"), "{reason}");
        let servo = fake(&mut run, 0);
        assert_eq!(
            servo.get(reg::GOAL_POSITION),
            servo.get(reg::PRESENT_POSITION)
        );
    }

    #[test]
    fn a_joint_straining_while_holding_faults_after_the_load_time() {
        let mut run = two_joints();
        // 누가 j3를 밀어 서보가 목표(2048)로 돌아가지 못하고 토크 한도껏 민다 (자리는 오차 기준 안이다)
        let servo = fake(&mut run, 0);
        servo.held = true;
        servo.set(reg::PRESENT_POSITION, 2040);
        let mut ticks = 0;
        let reason = loop {
            if let Mode::Fault(reason) = run.tick(DT) {
                break reason.clone();
            }
            ticks += 1;
            assert!(ticks < 400, "부하를 모른다");
        };
        assert!(reason.contains("j3: 부하"), "{reason}");
        assert!((195..=205).contains(&ticks), "{ticks}");
    }

    /// 지킴이에 걸릴 때까지 박자를 돌린다 (`most` 박자까지). 걸린 까닭과 걸리기까지의 박자 수.
    fn until_tripped(run: &mut RunLoop<Bus<FakePort>>, most: usize) -> (GuardHit, usize) {
        for ticks in 0..most {
            run.tick(DT);
            if let Some(hit) = run.take_guard_hit() {
                return (hit, ticks);
            }
        }
        panic!("지킴이에 걸리지 않았다: {:?}", run.mode());
    }

    #[test]
    fn a_guard_needs_a_playing_trajectory_and_a_limit() {
        let mut run = two_joints();
        let load = LineGuard {
            load_change: Some(10.0),
            lag: None,
        };
        assert!(run.guard(load).is_err(), "서 있으면 달지 않는다");
        run.submit(line([0.2, 0.1], 2.0)).unwrap();
        for bad in [
            LineGuard {
                load_change: None,
                lag: None,
            },
            LineGuard {
                load_change: Some(-1.0),
                lag: None,
            },
            LineGuard {
                load_change: None,
                lag: Some(f64::NAN),
            },
        ] {
            assert!(run.guard(bad).is_err(), "{bad:?}");
        }
        run.guard(load).unwrap();
        until_holding(&mut run);
        assert!(run.take_guard_hit().is_none(), "걸리지 않고 끝까지 갔다");
        // 궤적이 끝난 다음 박자에 지킴이를 뗀다 (지킴이는 박자의 앞에서 본다)
        run.tick(DT);
        assert!(run.guard.is_none(), "궤적이 끝나면 지킴이를 뗀다");
    }

    #[test]
    fn a_load_change_trips_the_guard_and_freezes_sag_correction() {
        let mut settings = SETTINGS;
        settings.sag_gain = 20.0;
        let mut run = two_joints_with(settings);
        run.submit(line([0.2, 0.1], 2.0)).unwrap();
        run.guard(LineGuard {
            load_change: Some(10.0),
            lag: None,
        })
        .unwrap();
        for _ in 0..20 {
            run.tick(DT);
        }
        assert!(
            run.take_guard_hit().is_none(),
            "따라가는 동안은 걸리지 않는다"
        );
        // 블록에 닿아 j4가 더 가지 못한다: 서보가 토크 한도껏 민다 (부하 0 → 40 %)
        fake(&mut run, 1).held = true;
        // j4는 박자마다 1/3칸쯤 가서, 가짜 서보는 목표가 한 칸 앞설 때부터 민다 (부하가 오른다)
        let (hit, ticks) = until_tripped(&mut run, 20);
        assert!(ticks <= 6, "{ticks}");
        assert_eq!((hit.sign, hit.index), (GuardSign::Load, 1));
        assert!(hit.value > hit.limit && hit.limit == 10.0, "{hit:?}");
        assert_eq!(hit.measured.len(), 2);
        // 정지처럼 같은 길에서 감속해 서고, 선 뒤에는 처짐 보정을 쌓지 않아 더 밀지 않는다
        assert_eq!(run.mode(), &Mode::Stopping);
        until_holding(&mut run);
        let goal = fake(&mut run, 1).get(reg::GOAL_POSITION);
        for _ in 0..100 {
            run.tick(DT);
        }
        assert_eq!(fake(&mut run, 1).get(reg::GOAL_POSITION), goal);
        assert_eq!(run.mode(), &Mode::Holding);
        // 다음 궤적은 처짐 보정을 다시 쌓는다
        fake(&mut run, 1).held = false;
        let here = run.targets().to_vec();
        run.submit(Trajectory {
            points: vec![(0.0, here.clone()), (0.5, here)],
        })
        .unwrap();
        assert!(!run.sag_held);
    }

    #[test]
    fn a_lagging_joint_trips_the_guard() {
        let mut run = two_joints();
        // j3가 0.2 rad/s로 간다: 막히면 뒤처짐이 박자마다 0.002 rad씩 는다
        run.submit(line([0.4, 0.2], 2.0)).unwrap();
        run.guard(LineGuard {
            load_change: None,
            lag: Some(0.02),
        })
        .unwrap();
        for _ in 0..20 {
            run.tick(DT);
        }
        assert!(
            run.take_guard_hit().is_none(),
            "따라가는 동안은 걸리지 않는다"
        );
        fake(&mut run, 0).held = true;
        let (hit, ticks) = until_tripped(&mut run, 50);
        assert!((8..=13).contains(&ticks), "{ticks}");
        assert_eq!((hit.sign, hit.index), (GuardSign::Lag, 0));
        assert!(hit.value > 0.02 && hit.value < 0.03, "{hit:?}");
        until_holding(&mut run);
        assert!(run.take_guard_hit().is_none(), "까닭은 한 번만 나온다");
    }

    #[test]
    fn the_run_loop_needs_servo_caps_that_keep_up() {
        let mut j3 = Settings::parse(TEST_J3)
            .unwrap()
            .joint("j3")
            .unwrap()
            .clone();
        j3.calibration = Some(Calibration {
            pin: 0.0,
            zero_raw: 2048,
            direction: Direction::Same,
            position_offset: 0,
        });
        let servo = Servo::from_joint(&j3).unwrap();
        let bus = open_fake_bus([programmed(FakeServo::with(3, 2825, 2048), &servo)]);
        // 맨 서보 확인의 상한(300 step/s = 0.46 rad/s)은 궤적 한계(2 rad/s)를 따라가지 못한다
        let joints = Joints::open(bus, vec![servo], BENCH_CAPS).unwrap();
        let refused = RunLoop::start(joints, SETTINGS, None).err().unwrap();
        assert!(refused.contains("서보 상한"), "{refused}");
    }

    #[test]
    fn a_garbled_reply_while_taking_hold_is_read_again() {
        // 2026-12-10과 2027-01-02: 일어날 때 동기 읽기 응답이 한 번 깨져 일어나기가 거절됐다
        let mut run = two_joints();
        run.joints.wire().garble_next = 1;
        run.hold_present_goals().unwrap();
        // 잇달아 깨지면 정한 횟수만 다시 읽고 알린다
        run.joints.wire().garble_next = u32::try_from(crate::joints::MAX_FAILURES).unwrap();
        let message = run.hold_present_goals().unwrap_err();
        assert!(message.contains("응답이 깨졌다"), "{message}");
        assert!(run.joints.stopped().is_some());
    }

    #[test]
    fn a_servo_latched_by_overload_is_released_by_a_person() {
        let mut run = two_joints();
        fake(&mut run, 0).overload();
        assert!(matches!(run.tick(DT), Mode::Fault(_)));
        // 보호가 남아 있으면 풀리지 않는다
        assert!(run.resume().unwrap_err().contains("서보 보호"));
        // 보호가 걸리지 않은 서보는 끄지 않는다
        assert!(run.release(4).unwrap_err().contains("보호가 걸리지 않은"));
        // 팔을 받친 사람이 묶인 서보의 토크를 껐다가 푼다
        run.release(3).unwrap();
        run.tick(DT);
        run.resume().unwrap();
        assert_eq!(run.tick(DT), &Mode::Holding);
        assert!(run.release(3).unwrap_err().contains("고장일 때만"));
    }

    #[test]
    fn resuming_with_sag_correction_on_does_not_move_the_arm() {
        let settings = LoopSettings {
            sag_gain: 20.0,
            sag_max: 0.05,
            ..SETTINGS
        };
        let mut run = two_joints_with(settings);
        fake(&mut run, 0).sag = 15;
        for _ in 0..300 {
            run.tick(DT);
        }
        // 보정이 쌓여 읽는 위치가 목표(2048)에 닿았다
        let settled = position(&mut run, 0);
        assert!((settled - 2048).abs() <= 1, "{settled}");
        let goal = fake(&mut run, 0).get(reg::GOAL_POSITION);
        // 통신이 잇달아 끊겨 고장이 났다가 사람이 푼다 (토크는 켜진 채라 이어받는다)
        fake(&mut run, 0).faults.silent = true;
        for _ in 0..3 {
            run.tick(DT);
        }
        assert!(matches!(run.mode(), Mode::Fault(_)));
        fake(&mut run, 0).faults.silent = false;
        run.resume().unwrap();
        for _ in 0..300 {
            run.tick(DT);
        }
        // 서보에 쓰는 목표가 그대로라 처짐을 두 번 보정하지 않는다
        assert_eq!(fake(&mut run, 0).get(reg::GOAL_POSITION), goal);
        assert!((position(&mut run, 0) - settled).abs() <= 1);
    }

    #[test]
    fn a_protection_bit_is_a_fault_until_a_person_clears_it() {
        let mut run = two_joints();
        run.submit(line([1.0, 0.5], 1.0)).unwrap();
        for _ in 0..10 {
            run.tick(DT);
        }
        fake(&mut run, 1).held = true;
        let held_at = position(&mut run, 1);
        run.tick(DT);
        fake(&mut run, 1).overload(); // 붙잡힌 채 보호 시간이 지났다
        let mode = run.tick(DT).clone();
        assert!(
            matches!(&mode, Mode::Fault(reason) if reason.contains("j4: 서보 보호가 걸렸다 (과부하)")),
            "{mode:?}"
        );
        // 고장이면 새 목표를 쓰지 않는다
        let stopped_at = position(&mut run, 0);
        for _ in 0..10 {
            run.tick(DT);
        }
        assert_eq!(position(&mut run, 0), stopped_at);
        let message = run.submit(line([0.0, 0.0], 1.0)).unwrap_err();
        assert!(message.contains("고장"), "{message}");
        // 과부하로 묶인 채로는 풀리지 않는다. 원인을 없애고(놓고) 토크를 껐다 켜면 풀린다
        assert!(run.resume().unwrap_err().contains("서보 보호"));
        let servo = fake(&mut run, 1);
        servo.release();
        servo.write(reg::TORQUE_ENABLE.address, &[0]);
        run.resume().unwrap();
        assert_eq!(run.mode(), &Mode::Holding);
        assert_eq!(steps(run.targets()[1]), held_at); // j4는 붙잡혔던 자리에서 버틴다
    }

    #[test]
    fn torque_turned_off_is_a_fault() {
        let mut run = two_joints();
        fake(&mut run, 0).power_cycle(); // 서보 전원이 꺼졌다 켜짐
        let mode = run.tick(DT).clone();
        assert!(
            matches!(&mode, Mode::Fault(reason) if reason.contains("j3: 토크가 꺼졌다")),
            "{mode:?}"
        );
        run.resume().unwrap(); // 시작 절차로 다시 켠다
        assert_eq!(run.mode(), &Mode::Holding);
        assert!(run.states().iter().all(|(_, state)| state.torque_on()));
    }

    #[test]
    fn repeated_read_failures_are_a_fault() {
        let mut run = two_joints();
        fake(&mut run, 0).faults.silent = true;
        for _ in 1..MAX_FAILURES {
            assert_eq!(run.tick(DT), &Mode::Holding);
        }
        let mode = run.tick(DT).clone();
        assert!(
            matches!(&mode, Mode::Fault(reason) if reason.contains("j3")),
            "{mode:?}"
        );
        fake(&mut run, 0).faults.silent = false;
        run.resume().unwrap();
        assert_eq!(run.tick(DT), &Mode::Holding);
    }

    /// 가짜 서보 하나의 온도를 바꾸고 박자를 돌린다.
    fn heat_for(run: &mut RunLoop<Bus<FakePort>>, index: usize, temperature: i32, ticks: usize) {
        fake(run, index).set(reg::PRESENT_TEMPERATURE, temperature);
        for _ in 0..ticks {
            run.tick(DT);
        }
    }

    /// 판단 창이 찰 때까지 박자를 돌린다 (세울 때 한 번 읽었다).
    fn settle(run: &mut RunLoop<Bus<FakePort>>) {
        for _ in 1..READING_TICKS {
            assert!(!run.settled());
            run.tick(DT);
        }
        assert!(run.settled());
    }

    #[test]
    fn a_hot_servo_stops_the_arm_until_it_cools() {
        let mut run = two_joints();
        settle(&mut run);
        run.submit(line([1.0, 0.5], 5.0)).unwrap();
        // 판단에 쓰는 온도는 최근 박자의 가운데 값이라, 바뀐 온도가 창의 반을 넘게 채운 박자에 바뀐다
        let half = READING_TICKS / 2 + 1;
        heat_for(&mut run, 1, 52, half - 1);
        assert!(run.warnings().is_empty(), "{:?}", run.warnings());
        heat_for(&mut run, 1, 52, 1);
        assert_eq!(run.mode(), &Mode::Moving); // 알림 기준만 넘으면 알리기만 한다
        let warnings = run.warnings();
        assert!(
            warnings[0].contains("j4: 온도 52°C가 알림 기준 50°C"),
            "{warnings:?}"
        );
        assert_eq!(run.hottest(), Some((4, 52)));
        heat_for(&mut run, 1, 56, half - 1);
        assert_eq!(run.mode(), &Mode::Moving);
        heat_for(&mut run, 1, 56, 1);
        assert_eq!(run.mode(), &Mode::Stopping);
        assert!(
            run.resting()
                .is_some_and(|reason| reason.contains("쉬는 기준 55°C")),
            "{:?}",
            run.resting()
        );
        until_holding(&mut run);
        let now = run.targets().to_vec();
        let stay = Trajectory {
            points: vec![(0.0, now.clone()), (1.0, now)],
        };
        let message = run.submit(stay.clone()).unwrap_err();
        assert!(message.contains("뜨거워"), "{message}");
        // 알림 기준 아래로 식어야 다시 받는다
        heat_for(&mut run, 1, 52, READING_TICKS);
        assert!(run.submit(stay.clone()).is_err());
        heat_for(&mut run, 1, 45, READING_TICKS);
        assert!(run.warnings().is_empty());
        assert!(run.resting().is_none());
        run.submit(stay).unwrap();
    }

    #[test]
    fn temperature_readings_that_jump_for_a_few_ticks_are_ignored() {
        let mut run = two_joints();
        let trajectory = line([1.0, 0.5], 5.0);
        let end = trajectory.points[1].1.clone();
        run.submit(trajectory).unwrap();
        // 2026-11-18 실물처럼: 실제 37°C에서 열 박자 남짓마다 한 박자, 가끔 세 박자 잇달아 76°C까지 튄다
        for n in 0..600 {
            let jumped = n % 11 == 0 || n % 97 < 3;
            let temperature = if jumped { 60 + n % 17 } else { 37 };
            fake(&mut run, 1).set(reg::PRESENT_TEMPERATURE, temperature);
            run.tick(DT);
            assert!(run.warnings().is_empty(), "{n}: {:?}", run.warnings());
            assert_ne!(run.mode(), &Mode::Stopping, "{n}");
        }
        assert_eq!(run.hottest(), Some((4, 37)));
        until_holding(&mut run);
        assert_eq!(run.targets(), end.as_slice());
    }

    #[test]
    fn low_voltage_is_warned_but_does_not_stop() {
        let mut run = two_joints();
        settle(&mut run);
        // 전압도 최근 박자의 가운데 값이라, 낮은 전압이 창의 반을 넘게 채운 박자에 알린다
        let half = READING_TICKS / 2 + 1;
        fake(&mut run, 0).set(reg::PRESENT_VOLTAGE, 105);
        for _ in 1..half {
            run.tick(DT);
        }
        assert!(run.warnings().is_empty(), "{:?}", run.warnings());
        run.tick(DT);
        let warnings = run.warnings();
        assert!(
            warnings
                .iter()
                .any(|w| w.contains("j3: 전압 10.5 V가 알림 기준 11 V")),
            "{warnings:?}"
        );
        assert_eq!(run.mode(), &Mode::Holding);
    }

    #[test]
    fn voltage_readings_that_dip_for_a_tick_or_two_are_not_warned() {
        let mut run = two_joints();
        settle(&mut run);
        // 2026-11-28 처음 전원처럼: 12 V를 가끔 한두 박자 9.4 ~ 10.9 V로 읽는다 (1초 창 안에 많아야 4번)
        for n in 0..600 {
            let dipped = n % 37 == 0 || n % 101 < 2;
            fake(&mut run, 1).set(reg::PRESENT_VOLTAGE, if dipped { 94 + n % 15 } else { 120 });
            run.tick(DT);
            assert!(run.warnings().is_empty(), "{n}: {:?}", run.warnings());
        }
    }

    /// 세울 때 처음 읽은 값이 튀어도 그 값 하나로 쉬거나 알리지 않는다 (2026-11-28 처음 전원: 처음 읽은 J6이
    /// 45°C로 튀어, 그 값으로 판단 창을 채우던 때 어깨 버티기가 시작하지 않았다).
    #[test]
    fn a_jumped_first_reading_does_not_decide_alone() {
        let mut run = two_joints_reading(|servo| {
            servo.set(reg::PRESENT_TEMPERATURE, 76);
            servo.set(reg::PRESENT_VOLTAGE, 94);
        });
        for index in 0..2 {
            fake(&mut run, index).set(reg::PRESENT_TEMPERATURE, 25);
            fake(&mut run, index).set(reg::PRESENT_VOLTAGE, 120);
        }
        settle(&mut run);
        assert!(run.warnings().is_empty(), "{:?}", run.warnings());
        assert!(run.resting().is_none());
        assert_eq!(run.hottest(), Some((4, 25)));
        run.submit(line([0.1, 0.1], 1.0)).unwrap();
    }

    /// 토크가 꺼진 동안 소프트 한계 밖의 기계 멈춤까지 내려간 관절도 켜고 붙잡는다: 목표를 가까운 한계로 잡고 서보가
    /// 그리 간다 (2026-11-28: 쉬는 자세 밖에서 늘어진 손목의 J4가 한계 20° 밖 15.9°에 있었다. 읽은 위치를 목표로
    /// 쓰면 서보만 한계로 가고 목표는 한계 밖에 남아, 실행 루프가 첫 박자에 고장으로 선다).
    #[test]
    fn a_joint_resting_beyond_its_soft_limit_is_held_at_the_limit() {
        // 한계 -30° ~ 118°, 영점 2048에서 0°: 아래 한계는 1707칸이고, 서보에 구운 각도 한계는 1706칸이다
        let mut run = two_joints_reading(|servo| servo.set(reg::PRESENT_POSITION, 1660));
        let lower = run.joints.servo(3).unwrap().min_raw;
        assert_eq!(lower, 1707);
        settle(&mut run);
        assert_eq!(run.mode(), &Mode::Holding);
        for index in 0..2 {
            assert_eq!(fake(&mut run, index).get(reg::GOAL_POSITION), lower);
            assert_eq!(position(&mut run, index), lower);
        }
        let low = run.angle_limits().unwrap()[0].0;
        assert!(
            run.following
                .iter()
                .all(|&target| (target - low).abs() < 1e-12)
        );
    }

    /// 판단 창이 차기 전에는 정말 뜨거워도 쉬지 않고, 차는 박자에 쉰다 (시험 순서는 그때까지 기다렸다 시작한다).
    #[test]
    fn heat_is_judged_once_the_window_is_full() {
        let mut run = two_joints_reading(|servo| servo.set(reg::PRESENT_TEMPERATURE, 56));
        for _ in 2..READING_TICKS {
            run.tick(DT);
            assert!(run.resting().is_none());
            assert!(run.warnings().is_empty(), "{:?}", run.warnings());
        }
        run.tick(DT);
        assert!(run.settled());
        assert!(
            run.resting()
                .is_some_and(|reason| reason.contains("쉬는 기준 55°C")),
            "{:?}",
            run.resting()
        );
    }

    #[test]
    fn sag_correction_raises_the_goal_until_the_servo_reads_the_target() {
        let mut settings = SETTINGS;
        settings.sag_gain = 20.0;
        let mut run = two_joints_with(settings);
        fake(&mut run, 0).sag = 10; // 짐에 눌려 10칸 처진다
        for _ in 0..300 {
            run.tick(DT);
        }
        // 서보가 읽는 위치가 목표(2048)에서 1칸 안에 들면 더 밀지 않고, 보정을 그대로 둔다
        let reached = position(&mut run, 0);
        assert!((2047..=2048).contains(&reached), "{reached}");
        let goal = fake(&mut run, 0).get(reg::GOAL_POSITION);
        assert_eq!(goal, reached + 10);
        for _ in 0..300 {
            run.tick(DT);
        }
        assert_eq!(fake(&mut run, 0).get(reg::GOAL_POSITION), goal);
        assert_eq!(run.targets()[0], 0.0); // 따르는 목표는 그대로다
        // 처짐 보정이 꺼져 있으면 처진 채 둔다
        let mut run = two_joints();
        fake(&mut run, 0).sag = 10;
        for _ in 0..300 {
            run.tick(DT);
        }
        assert_eq!(position(&mut run, 0), 2038);
    }

    /// 처짐 보정은 목표가 서 있는 관절마다 돈다: 다른 관절이 움직이는 동안에도 끌어오고, 움직이는 관절은 쌓지 않는다.
    #[test]
    fn sag_correction_pulls_a_still_joint_while_another_moves() {
        let mut settings = SETTINGS;
        settings.sag_gain = 20.0;
        let mut run = two_joints_with(settings);
        fake(&mut run, 0).sag = 10; // j3는 짐에 눌려 10칸 처진다
        fake(&mut run, 1).sag = 10; // 움직이는 j4도 10칸 뒤에 선다
        run.submit(line([0.0, 0.5], 1.0)).unwrap();
        while run.mode() == &Mode::Moving {
            run.tick(DT);
            // 움직이는 관절의 차이는 쌓지 않는다: 따라가는 동안의 뒤처짐을 쌓으면 설 때 넘친다
            assert_eq!(run.corrections[1], 0.0);
        }
        // 서 있는 j3는 j4가 움직이는 동안 목표로 끌려왔다 (버티기를 기다리지 않는다)
        let reached = position(&mut run, 0);
        assert!((2047..=2048).contains(&reached), "{reached}");
        // 다 서면 j4도 끌어온다
        for _ in 0..300 {
            run.tick(DT);
        }
        let reached = position(&mut run, 1);
        assert!(
            (steps(0.5) - 1..=steps(0.5)).contains(&reached),
            "{reached}"
        );
    }

    /// 앞당김이 서보 목표를 먼저 옮기는 동안(목표는 아직 서 있다)에는 쌓지 않는다: 먼저 떠난 서보 목표 때문에 생긴
    /// 차이를 쌓으면 출발을 거꾸로 당긴다.
    #[test]
    fn sag_correction_waits_while_the_goal_leads_a_still_target() {
        let mut settings = SETTINGS;
        settings.sag_gain = 20.0;
        let mut run = two_joints_with(settings);
        run.set_lead(0.2);
        fake(&mut run, 1).sag = 10;
        for _ in 0..300 {
            run.tick(DT);
        }
        let settled = run.corrections[1];
        assert!(settled > 0.0);
        // j4는 0.5초 서 있다가 움직인다: 0.3초부터 서보 목표가 앞당김만큼 먼저 떠난다
        run.submit(Trajectory {
            points: vec![
                (0.0, vec![0.0, 0.0]),
                (0.5, vec![0.0, 0.0]),
                (1.5, vec![0.0, 0.5]),
            ],
        })
        .unwrap();
        for _ in 0..50 {
            run.tick(DT);
            assert_eq!(run.corrections[1], settled);
        }
        let ahead = fake(&mut run, 1).get(reg::GOAL_POSITION) - 2048 - 10;
        assert!(ahead > 30, "{ahead}"); // 앞당김이 서보 목표를 먼저 옮겼다 (0.2초 × 0.5 rad/s, 65칸쯤)
    }

    /// 마찰 8칸인 j3를 + 쪽으로 옮겨 버티게 한 뒤(처짐 보정이 + 쪽으로 쌓인다), - 쪽으로 천천히(초당 약 13칸)
    /// 움직여 읽은 위치가 2칸 움직일 때까지의 시간 [s], 움직이기 전의 처짐 보정 [칸]과 출발한 뒤 1초 동안의 처짐 보정
    /// [칸]. `breakaway`는 출발 밀어 주기의 빠르기 [rad/s]다. - 쪽 마찰의 끝은 아직 모른다.
    fn reversing_start(breakaway: f64) -> (f64, f64, Vec<f64>) {
        let mut settings = SETTINGS;
        settings.sag_gain = 2.0;
        settings.sag_breakaway = breakaway;
        let mut run = two_joints_with(settings);
        fake(&mut run, 0).stiction = 8;
        run.submit(line([0.1, 0.0], 1.0)).unwrap();
        until_holding(&mut run);
        for _ in 0..500 {
            run.tick(DT);
        }
        let stored = run.corrections[0] / RAD_PER_STEP;
        assert!(stored > 4.0, "{stored}"); // 마찰에 모자라게 선 만큼 + 쪽으로 쌓였다
        run.submit(Trajectory {
            points: vec![(0.0, vec![0.1, 0.0]), (5.0, vec![0.0, 0.0])],
        })
        .unwrap();
        let from = position(&mut run, 0);
        let mut seconds = 0.0;
        while position(&mut run, 0) > from - 2 {
            run.tick(DT);
            seconds += DT;
            assert!(seconds < 4.0, "출발하지 않았다");
        }
        let mut after = Vec::new();
        for _ in 0..100 {
            run.tick(DT);
            after.push(run.corrections[0] / RAD_PER_STEP);
        }
        (seconds, stored, after)
    }

    /// 그쪽 마찰의 끝을 아직 모르면 밀지 않는다 (0042): 지금 보정을 0에 대고 뒤집은 자리로 어림하면, 무게를 버티느라
    /// 보정이 한쪽으로 치우친 관절을 마찰 폭보다 멀리 민다 (2026-11-29 확인 판에서 토크를 켠 뒤 처음 내려간 J2가
    /// 8칸 넘쳤다). 그런 출발은 밀어 주기가 없을 때와 같다.
    #[test]
    fn breakaway_does_not_guess_an_edge_it_has_not_seen() {
        let (waited, _, _) = reversing_start(0.0);
        // 목표가 쌓인 보정(약 7칸)과 마찰(8칸)을 넘을 만큼 가야 출발한다: 초당 13칸에서 1초 넘게
        assert!(waited > 1.0, "{waited}");
        let (unknown, stored, after) = reversing_start(10f64.to_radians());
        assert!((unknown - waited).abs() < 1e-9, "{waited} → {unknown}");
        assert!(after.iter().all(|c| *c == stored), "{stored}: {after:?}");
    }

    /// 목표를 지나쳤다가 되돌아와 선 때는 그쪽 마찰의 끝으로 기억하지 않는다 (0042): 실물 J1은 서보가 아직 반대쪽으로
    /// 미는데도 1칸 풀려 돌아와 섰고, 그 보정을 반대쪽 끝으로 기억해 다음 반대쪽 출발을 밀지 못했다 (2026-11-29
    /// 확인 판에서 반대쪽 출발 19번 가운데 6번). 여기서는 움직이는 동안의 마찰이 줄어 + 쪽으로 지나친 관절을 되돌린다.
    #[test]
    fn breakaway_does_not_learn_an_edge_from_coming_back() {
        let mut settings = SETTINGS;
        settings.sag_gain = 2.0;
        settings.sag_breakaway = 10f64.to_radians();
        let mut run = two_joints_with(settings);
        fake(&mut run, 0).stiction = 8;
        fake(&mut run, 0).kinetic = Some(6);
        run.submit(line([0.05, 0.0], 1.0)).unwrap();
        until_holding(&mut run);
        for _ in 0..500 {
            run.tick(DT);
        }
        let plus = stored_edge(&run, 0, 1.0).expect("+ 쪽으로 밀려 섰다");
        assert_eq!(run.edges[0][side_slot(-1.0)], None);
        // 같은 쪽으로 다시: 움직이는 동안의 마찰이 2칸이면 + 쪽 끝의 보정이 관절을 목표 너머로 데려간다
        fake(&mut run, 0).kinetic = Some(2);
        run.submit(Trajectory {
            points: vec![(0.0, vec![0.05, 0.0]), (1.0, vec![0.1, 0.0])],
        })
        .unwrap();
        until_holding(&mut run);
        let target = steps(run.targets()[0]);
        let past = position(&mut run, 0) - target;
        assert!(past >= 2, "{past}칸 지나쳤다");
        fake(&mut run, 0).kinetic = Some(6);
        for _ in 0..500 {
            run.tick(DT);
        }
        let back = position(&mut run, 0) - target;
        assert!(back.abs() <= 1, "{back}칸");
        assert!(
            run.corrections[0] < plus,
            "되돌리느라 보정이 - 쪽으로 옮겨졌다"
        );
        assert_eq!(run.edges[0][side_slot(-1.0)], None);
    }

    /// 마찰(정지 8칸, 움직이는 동안 6칸)이고 `delay`번 앞에 쓴 목표를 따르는 j3를 + 쪽, - 쪽, + 쪽으로 0.03 rad씩
    /// 옮겨 쪽마다 끝을 알게 한 뒤, 관절이 목표를 3칸 지나쳐 선 것으로 둔다 (마찰에 잡혀 그 자리에 있다). 목표 1칸
    /// 안으로 돌아오기까지의 시간 [s]과, 그 뒤 2초 동안 목표에서 가장 멀어진 칸 수.
    fn return_after_overshoot(breakaway: f64, delay: usize) -> (f64, i32) {
        let mut settings = SETTINGS;
        settings.sag_gain = 2.0;
        settings.sag_breakaway = breakaway;
        let mut run = two_joints_with(settings);
        fake(&mut run, 0).stiction = 8;
        fake(&mut run, 0).kinetic = Some(6);
        fake(&mut run, 0).response_delay = delay;
        for end in [0.03, 0.0, 0.03] {
            let from = run.targets()[0];
            run.submit(Trajectory {
                points: vec![(0.0, vec![from, 0.0]), (1.0, vec![end, 0.0])],
            })
            .unwrap();
            until_holding(&mut run);
            for _ in 0..500 {
                run.tick(DT);
            }
        }
        assert!(
            run.edges[0].iter().all(Option::is_some),
            "{:?}",
            run.edges[0]
        );
        // 움직임 끝에 + 쪽으로 3칸 지나쳐 섰다 (+ 쪽 끝의 보정으로는 마찰에 잡혀 그 자리다)
        let target = steps(run.targets()[0]);
        fake(&mut run, 0).set(reg::PRESENT_POSITION, target + 3);
        let mut seconds = 0.0;
        while (position(&mut run, 0) - target).abs() > 1 {
            run.tick(DT);
            seconds += DT;
            assert!(seconds < 10.0, "돌아오지 않았다");
        }
        let mut farthest = 0;
        for _ in 0..200 {
            run.tick(DT);
            farthest = farthest.max((position(&mut run, 0) - target).abs());
        }
        (seconds, farthest)
    }

    /// 목표를 지나쳐 선 관절은 반대쪽 마찰의 끝 가까이까지 보정을 빨리 옮겨 되돌린다 (0042): 처짐 보정만 쌓으면 마찰
    /// 폭을 다 건너야 해서, 2026-11-29 확인 판의 J4(마찰 폭 19칸)는 2칸 지나친 뒤 5.5초 서 있다가 돌아왔다. 돌아온
    /// 뒤에는 오가지 않는다. 실물처럼 5박자 늦게 따르는 서보에서도 같다.
    #[test]
    fn hold_crosses_the_friction_band_after_stopping_past_the_target() {
        for delay in [0, 5] {
            let (slow, _) = return_after_overshoot(0.0, delay);
            let (quick, farthest) = return_after_overshoot(10f64.to_radians(), delay);
            assert!(slow > 1.0, "늦음 {delay}: {slow}");
            assert!(quick < slow * 0.5, "늦음 {delay}: {slow} → {quick}");
            assert!(farthest <= 1, "늦음 {delay}: {farthest}칸");
        }
    }

    /// 기억한 마찰의 끝은 팔 자세가 크게 바뀌면 쓰지 않는다 (무게 몫이 자세마다 달라, 0042): 다른 관절이 0.2 rad
    /// 움직인 뒤의 반대쪽 출발은 밀지 않고, 0.05 rad만 움직였으면 민다.
    #[test]
    fn edges_are_not_used_after_the_pose_changes() {
        for (other, pushes) in [(0.05, true), (0.2, false)] {
            let mut settings = SETTINGS;
            settings.sag_gain = 2.0;
            settings.sag_breakaway = 10f64.to_radians();
            let mut run = two_joints_with(settings);
            fake(&mut run, 0).stiction = 8;
            fake(&mut run, 0).kinetic = Some(6);
            for end in [0.03, 0.0] {
                let from = run.targets()[0];
                run.submit(Trajectory {
                    points: vec![(0.0, vec![from, 0.0]), (1.0, vec![end, 0.0])],
                })
                .unwrap();
                until_holding(&mut run);
                for _ in 0..500 {
                    run.tick(DT);
                }
            }
            assert!(run.edges[0][side_slot(1.0)].is_some());
            // 다른 관절(j4)만 움직인다
            run.submit(Trajectory {
                points: vec![(0.0, vec![0.0, 0.0]), (1.0, vec![0.0, other])],
            })
            .unwrap();
            until_holding(&mut run);
            for _ in 0..200 {
                run.tick(DT);
            }
            let before = run.corrections[0];
            run.submit(Trajectory {
                points: vec![(0.0, vec![0.0, other]), (2.0, vec![0.03, other])],
            })
            .unwrap();
            let mut pushed = false;
            for _ in 0..30 {
                run.tick(DT);
                pushed |= (run.corrections[0] - before).abs() > 1e-12;
            }
            assert_eq!(pushed, pushes, "다른 관절 {other} rad");
        }
    }

    /// 처짐 보정이 최대에 닿으면 알린다: 더 처지면 목표에 닿지 못하는데 따라가기 오차보다 작아 고장으로는 잡히지
    /// 않는다.
    #[test]
    fn a_correction_at_its_limit_is_warned() {
        let mut settings = SETTINGS;
        settings.sag_gain = 20.0;
        settings.sag_max = 10.0 * RAD_PER_STEP;
        let mut run = two_joints_with(settings);
        fake(&mut run, 1).sag = 30;
        for _ in 0..300 {
            run.tick(DT);
        }
        assert!((run.corrections[1] - settings.sag_max).abs() < 1e-12);
        let warnings = run.warnings();
        assert!(
            warnings
                .iter()
                .any(|w| w.contains("처짐 보정이 최대") && w.contains("j4")),
            "{warnings:?}"
        );
    }

    /// 읽은 위치의 차이는 서보 칸 수로 센다: 어느 자리에서 어느 쪽으로 1칸, 2칸 움직여도 1칸, 2칸이다 (각의 차이를
    /// 칸 각과 그대로 견주면 끝자리 오차로 모자라기도 한다).
    #[test]
    fn moved_steps_count_whole_servo_steps() {
        for pin in [0.0, std::f64::consts::FRAC_PI_2, -1.0] {
            for direction in [Direction::Same, Direction::Reversed] {
                let calibration = Calibration {
                    pin,
                    zero_raw: 2048,
                    direction,
                    position_offset: 0,
                };
                for raw in 2..4094 {
                    let at = calibration.angle_at(f64::from(raw));
                    for step in [1, 2] {
                        for way in [1, -1] {
                            let to = calibration.angle_at(f64::from(raw + way * step));
                            let side = f64::from(way) * f64::from(direction.number());
                            assert_eq!(steps_moved(at, to, side), f64::from(step), "{raw} {way}");
                        }
                    }
                }
            }
        }
    }

    /// 반대쪽 출발 하나: 출발 지연 [s], 움직이는 동안과 선 뒤 1초 동안 위치가 목표를 움직이는 쪽으로 앞선 가장 큰
    /// 양 [칸], 출발한 때의 처짐 보정 [칸], 움직이기 전에 알던 그쪽 마찰의 끝 [칸].
    struct Start {
        delay: f64,
        ahead: f64,
        correction: f64,
        edge: Option<f64>,
    }

    /// 마찰(정지 8칸, 움직이는 동안 6칸: 출발할 때 2칸 뛴다)이고 `delay`번 앞에 쓴 목표를 따르는 j3를 `way` 쪽,
    /// 반대쪽으로 0.04 rad 옮겨 쪽마다 마찰의 끝을 알게 한 뒤(자세가 끝을 쓰는 한계 안에서 바뀐다), 다시 `way`
    /// 쪽으로(반대쪽 출발) 천천히(초당 약 9칸) 움직인다.
    fn known_edges_start(breakaway: f64, way: f64, delay: usize) -> Start {
        let mut settings = SETTINGS;
        settings.sag_gain = 2.0;
        settings.sag_breakaway = breakaway;
        let mut run = two_joints_with(settings);
        fake(&mut run, 0).stiction = 8;
        fake(&mut run, 0).kinetic = Some(6);
        fake(&mut run, 0).response_delay = delay;
        for end in [way * 0.02, -way * 0.02] {
            let from = run.targets()[0];
            run.submit(Trajectory {
                points: vec![(0.0, vec![from, 0.0]), (1.0, vec![end, 0.0])],
            })
            .unwrap();
            until_holding(&mut run);
            for _ in 0..500 {
                run.tick(DT);
            }
        }
        let edge = stored_edge(&run, 0, way).map(|e| e / RAD_PER_STEP);
        let start = run.targets()[0];
        let end = start + way * 0.02;
        run.submit(Trajectory {
            points: vec![(0.0, vec![start, 0.0]), (1.5, vec![end, 0.0])],
        })
        .unwrap();
        let from = position(&mut run, 0);
        let mut seconds = 0.0;
        let mut started = None;
        let mut correction = 0.0;
        let mut ahead = 0.0_f64;
        for _ in 0..250 {
            run.tick(DT);
            seconds += DT;
            let now = position(&mut run, 0);
            if started.is_none() && f64::from(now - from) * way >= 2.0 {
                started = Some(seconds);
                correction = run.corrections[0] / RAD_PER_STEP;
            }
            ahead = ahead.max((f64::from(now) - f64::from(steps(run.targets()[0]))) * way);
        }
        assert_eq!(run.mode(), &Mode::Holding);
        Start {
            delay: started.expect("출발하지 않았다"),
            ahead,
            correction,
            edge,
        }
    }

    /// 쪽마다 마찰의 끝을 알면 출발 밀어 주기가 거기까지만 민다: 반대쪽 출발이 빨라지고, 관절이 목표를 앞서거나
    /// 지나치지 않는다. 관절이 2칸 움직일 때까지 밀면, 실물은 첫 칸을 기어가는 동안 더 밀려 마찰 폭만큼 앞서 갔다
    /// (2026-11-29 확인 판, 0042). 실물처럼 5박자 늦게 따르는 서보에서도 끝에서 선다.
    #[test]
    fn breakaway_pushes_a_reversing_joint_only_to_the_friction_edge_it_knows() {
        for delay in [0, 5] {
            for way in [1.0, -1.0] {
                let slow = known_edges_start(0.0, way, delay);
                let quick = known_edges_start(10f64.to_radians(), way, delay);
                let edge = quick.edge.expect("그쪽 마찰의 끝을 알아야 한다");
                assert!(edge * way > 0.0, "{delay} {way}: {edge}");
                assert!(
                    quick.delay < slow.delay * 0.6,
                    "{delay} {way}: {} → {}",
                    slow.delay,
                    quick.delay
                );
                assert!(
                    (quick.correction - edge).abs() < 1e-9,
                    "{delay} {way}: {} ≠ {edge}",
                    quick.correction
                );
                assert!(
                    quick.ahead <= 1.5,
                    "{delay} {way}: {}칸 앞섰다",
                    quick.ahead
                );
            }
        }
    }

    /// 목표가 마찰 폭보다 조금(1.5칸) 가는 관절은 밀지 않는다: 2026-11-29 확인 판에서 J1의 목표가 쉬는 자세 → 쉬는
    /// 자세 위에서 1칸 가는 동안 밀어 마찰을 넘기고, 그 뒤 J1이 13칸 어긋난 채 다음 움직임에 들어갔다 (0042).
    #[test]
    fn breakaway_leaves_a_joint_whose_target_barely_moves() {
        let mut settings = SETTINGS;
        settings.sag_gain = 2.0;
        settings.sag_breakaway = 10f64.to_radians();
        let mut run = two_joints_with(settings);
        fake(&mut run, 0).stiction = 8;
        fake(&mut run, 0).kinetic = Some(4);
        let little = -1.5 * RAD_PER_STEP;
        run.submit(Trajectory {
            points: vec![(0.0, vec![0.0, 0.0]), (2.0, vec![little, 0.5])],
        })
        .unwrap();
        while run.mode() == &Mode::Moving {
            run.tick(DT);
            assert_eq!(run.corrections[0], 0.0);
            let off = (position(&mut run, 0) - 2048).abs();
            assert!(off <= 2, "{off}칸");
        }
    }

    /// 같은 쪽으로 다시 움직일 때는 밀지 않는다: 보정은 이미 그쪽 마찰을 넘긴 자리에 있다.
    #[test]
    fn breakaway_leaves_a_joint_moving_the_same_way_alone() {
        let mut settings = SETTINGS;
        settings.sag_gain = 2.0;
        settings.sag_breakaway = 10f64.to_radians();
        let mut run = two_joints_with(settings);
        fake(&mut run, 0).stiction = 8;
        run.submit(line([0.1, 0.0], 1.0)).unwrap();
        until_holding(&mut run);
        for _ in 0..500 {
            run.tick(DT);
        }
        let stored = run.corrections[0];
        run.submit(Trajectory {
            points: vec![(0.0, vec![0.1, 0.0]), (1.0, vec![0.12, 0.0])],
        })
        .unwrap();
        while run.mode() == &Mode::Moving {
            run.tick(DT);
            assert_eq!(run.corrections[0], stored);
        }
    }

    /// 막혀 움직이지 않으면 아는 마찰의 끝에서 더 밀지 않는다 (그 뒤는 따라가기 오차가 본다). 칸보다 작게 오가는
    /// 목표로는 밀지 않는다.
    #[test]
    fn breakaway_stops_at_the_edge_and_ignores_sub_step_jitter() {
        let mut settings = SETTINGS;
        settings.sag_gain = 2.0;
        settings.sag_breakaway = 10f64.to_radians();
        // 반 칸씩 오가는 목표: 쪽이 바뀌기만 하고 1칸을 넘지 않는다
        let half = 0.5 * RAD_PER_STEP;
        let mut run = two_joints_with(settings);
        run.submit(Trajectory {
            points: vec![
                (0.0, vec![0.0, 0.0]),
                (0.5, vec![-half, 0.0]),
                (1.0, vec![0.0, 0.0]),
                (1.5, vec![-half, 0.0]),
                (2.0, vec![0.0, 0.0]),
            ],
        })
        .unwrap();
        until_holding(&mut run);
        assert_eq!(run.corrections[0], 0.0);
        // 마찰 8칸으로 + 쪽, - 쪽으로 옮겨 쪽마다 마찰의 끝을 안 뒤 관절이 막힌다 (마찰 200칸): + 쪽으로 오래
        // 움직여도 보정은 + 쪽 끝에서 선다
        let mut run = two_joints_with(settings);
        fake(&mut run, 0).stiction = 8;
        for end in [0.05, 0.0] {
            let from = run.targets()[0];
            run.submit(Trajectory {
                points: vec![(0.0, vec![from, 0.0]), (1.0, vec![end, 0.0])],
            })
            .unwrap();
            until_holding(&mut run);
            for _ in 0..500 {
                run.tick(DT);
            }
        }
        let edge = stored_edge(&run, 0, 1.0).expect("+ 쪽 끝을 알아야 한다");
        let stored = run.corrections[0];
        assert!(edge - stored > 4.0 * RAD_PER_STEP, "{edge} {stored}");
        fake(&mut run, 0).stiction = 200;
        run.submit(Trajectory {
            points: vec![(0.0, vec![0.0, 0.0]), (3.0, vec![0.05, 0.0])],
        })
        .unwrap();
        for _ in 0..250 {
            run.tick(DT);
            assert!(run.corrections[0] <= edge + 1e-12, "{}", run.corrections[0]);
        }
        assert!(
            (run.corrections[0] - edge).abs() < 1e-12,
            "{}",
            run.corrections[0]
        );
    }

    /// 조그도 앞당긴다 (0043): 서보 목표는 조그 궤적 생성기가 지금 명령대로 가면 앞당김 시간 뒤에 있을 자리다.
    /// 명령을 0으로 하면 서는 궤적 위라 설 자리를 넘지 않는다.
    #[test]
    fn the_jog_leads_the_goal_without_passing_where_it_stops() {
        let mut run = two_joints();
        run.set_lead(0.1);
        jog_for(&mut run, &[0.3, 0.0], 150); // 0.3 rad/s에 닿은 뒤
        let goal = fake(&mut run, 0).get(reg::GOAL_POSITION);
        let ahead = f64::from(goal - steps(run.targets()[0])) * RAD_PER_STEP;
        assert!((ahead - 0.03).abs() < 1.5 * RAD_PER_STEP, "{ahead}");
        assert!((run.leads()[0] - 0.03).abs() < 1e-3, "{:?}", run.leads());
        assert_eq!(run.leads()[1], 0.0);
        // 놓는다: 서는 동안 서보 목표는 설 자리를 넘지 않고, 선 뒤에는 앞당김이 없다
        let mut goals = Vec::new();
        while run.mode() == &Mode::Jogging {
            run.jog(&[0.0, 0.0]).unwrap();
            run.tick(DT);
            goals.push(fake(&mut run, 0).get(reg::GOAL_POSITION));
        }
        let end = steps(run.targets()[0]);
        assert!(goals.iter().all(|goal| *goal <= end), "{end}: {goals:?}");
        assert_eq!(goals.last(), Some(&end));
        assert_eq!(run.leads(), &[0.0, 0.0]);
    }

    /// 목표 앞당김(0042의 D): 움직이는 동안 서보에 쓰는 목표가 목표 속도 × 앞당김만큼 앞서고, 버틸 때는 목표 그대로다.
    #[test]
    fn the_lead_puts_the_goal_ahead_only_while_moving() {
        let mut run = two_joints();
        run.set_lead(0.1);
        assert_eq!(run.lead(), &[Lead::constant(0.1); 2]);
        run.submit(line([0.5, 0.0], 1.0)).unwrap(); // 0.5 rad/s
        for _ in 0..50 {
            run.tick(DT);
        }
        let goal = fake(&mut run, 0).get(reg::GOAL_POSITION);
        let ahead = f64::from(goal - steps(run.targets()[0])) * RAD_PER_STEP;
        assert!((ahead - 0.05).abs() < 1.5 * RAD_PER_STEP, "{ahead}");
        // 움직이지 않는 관절은 앞당기지 않는다
        assert_eq!(fake(&mut run, 1).get(reg::GOAL_POSITION), 2048);
        // 끝에 다가가도 서보 목표는 끝점을 지나지 않는다 (속도 × 시간으로 두면 이 궤적은 끝 0.1초 동안 0.05 rad를
        // 지나친다. 2026-11-29 실물에서 J2가 3칸 넘쳤다)
        let end = steps(0.5);
        while run.mode() == &Mode::Moving {
            run.tick(DT);
            let goal = fake(&mut run, 0).get(reg::GOAL_POSITION);
            assert!(goal <= end, "{goal} > {end}");
        }
        run.tick(DT);
        assert_eq!(fake(&mut run, 0).get(reg::GOAL_POSITION), end);
    }

    /// 관절마다 앞당김 (0032의 관절마다 이동 한계 3): 그 관절의 목표 속도가 `lead_slow_deg_s` 아래면 `lead_s`, 그 관절의
    /// 속도 한계에서 `lead_fast_s`이고 사이는 곧게 잇는다. 관절에 적은 `lead_fast_s`가 실행 루프의 값을 대신한다.
    #[test]
    fn the_lead_of_each_joint_grows_with_its_speed() {
        // 가짜 서보는 바로 따라와 앞당김만큼 앞서므로, 따라가기 기준을 앞당김(0.25 rad)보다 넉넉히 둔다
        let settings = LoopSettings {
            lead: 0.1,
            lead_fast: 0.2,
            lead_slow_speed: Some(0.5),
            following_error: 1.0,
            ..SETTINGS
        };
        let own = JointLimits {
            lead_fast: Some(0.3),
            ..JointLimits::default()
        };
        let mut run = two_joints_limited(settings, [JointLimits::default(), own]);
        assert_eq!((run.lead()[0].fast, run.lead()[1].fast), (0.2, 0.3));
        // 처음 1초는 두 관절 다 1.25 rad/s, 그다음 2초는 0.25 rad/s
        run.submit(Trajectory {
            points: vec![
                (0.0, vec![0.0, 0.0]),
                (1.0, vec![1.25, 1.25]),
                (3.0, vec![1.75, 1.75]),
            ],
        })
        .unwrap();
        for _ in 0..50 {
            run.tick(DT);
        }
        // 1.25 rad/s는 0.5 ~ 2 rad/s(속도 한계)의 가운데: J3 0.15 s, J4 0.2 s
        assert_eq!(run.mode(), &Mode::Moving);
        let leads = run.leads().to_vec();
        assert!((leads[0] - 1.25 * 0.15).abs() < 1e-9, "{leads:?}");
        assert!((leads[1] - 1.25 * 0.2).abs() < 1e-9, "{leads:?}");
        for _ in 0..150 {
            run.tick(DT);
        }
        // 0.5 rad/s 아래는 둘 다 lead_s
        assert_eq!(run.mode(), &Mode::Moving);
        let leads = run.leads().to_vec();
        assert!((leads[0] - 0.25 * 0.1).abs() < 1e-9, "{leads:?}");
        assert!((leads[1] - 0.25 * 0.1).abs() < 1e-9, "{leads:?}");
        until_holding(&mut run);
        assert_eq!(run.leads(), &[0.0, 0.0]);
    }

    /// J3과 그리퍼(ID 11, 닫은 자리 2048)
    fn with_gripper() -> RunLoop<Bus<FakePort>> {
        let settings = Settings::parse(&format!("{TEST_J3}{TEST_GRIPPER}")).unwrap();
        let gripper = settings.gripper.clone().unwrap();
        let mut j3 = settings.joint("j3").unwrap().clone();
        j3.calibration = Some(Calibration {
            pin: 0.0,
            zero_raw: 2048,
            direction: Direction::Same,
            position_offset: 0,
        });
        let servos = vec![
            Servo::from_joint(&j3).unwrap(),
            Servo::from_joint(&gripper.joint).unwrap(),
        ];
        let bus = open_fake_bus(
            servos
                .iter()
                .map(|servo| programmed(FakeServo::with(servo.id, 2825, 2048), servo)),
        );
        let joints = Joints::open(bus, servos, Caps::for_loop(&SETTINGS)).unwrap();
        RunLoop::start(joints, SETTINGS, Some(&gripper)).unwrap()
    }

    fn until_grip_settles(run: &mut RunLoop<Bus<FakePort>>) -> Grip {
        for _ in 0..1000 {
            run.tick(DT);
            let (_, state) = run.gripper().unwrap();
            if state != Grip::Moving {
                return state;
            }
        }
        panic!("그리퍼가 멈추지 않았다");
    }

    #[test]
    fn gripper_opens_to_a_width_at_its_speed() {
        let mut run = with_gripper();
        assert_eq!(run.gripper(), Some((0.0, Grip::Idle)));
        assert_eq!(run.targets().len(), 1); // 궤적은 팔 관절만
        run.grip(30.0).unwrap();
        for _ in 0..50 {
            run.tick(DT);
        }
        let (width, state) = run.gripper().unwrap();
        assert_eq!(state, Grip::Moving);
        assert!((width - 10.0).abs() < 0.5, "{width}"); // 20 mm/s로 0.5 s
        let Grip::Reached(width) = until_grip_settles(&mut run) else {
            panic!("닿지 않았다");
        };
        assert!((width - 30.0).abs() < 0.1, "{width}");
        assert!(run.grip(61.0).unwrap_err().contains("0~60 mm"));
    }

    #[test]
    fn gripper_grasps_when_blocked_and_keeps_holding_through_a_stop() {
        let mut run = with_gripper();
        run.grip(40.0).unwrap();
        for _ in 0..60 {
            run.tick(DT);
        }
        fake(&mut run, 1).held = true; // 손가락이 물체에 닿았다
        let Grip::Grasped(width) = until_grip_settles(&mut run) else {
            panic!("잡지 않았다");
        };
        assert!((10.0..14.0).contains(&width), "{width}");
        // 팔이 멈추거나 고장 나도 쥔 채 둔다 (목표와 토크 한도가 그대로다)
        let goal = fake(&mut run, 1).get(reg::GOAL_POSITION);
        run.submit(Trajectory {
            points: vec![(0.0, vec![0.0]), (1.0, vec![0.5])],
        })
        .unwrap();
        run.tick(DT);
        run.stop();
        until_holding(&mut run);
        assert_eq!(fake(&mut run, 1).get(reg::GOAL_POSITION), goal);
        fake(&mut run, 0).power_cycle();
        assert!(matches!(run.tick(DT), Mode::Fault(_)));
        let servo = fake(&mut run, 1);
        assert_eq!(servo.get(reg::GOAL_POSITION), goal);
        assert_eq!(servo.get(reg::TORQUE_LIMIT), 150);
    }

    #[test]
    fn a_grasp_is_held_with_less_force_while_the_arm_stands() {
        let limit = |run: &mut RunLoop<Bus<FakePort>>| fake(run, 1).get(reg::TORQUE_LIMIT);
        let ticks = |run: &mut RunLoop<Bus<FakePort>>, seconds: f64| {
            for _ in 0..(seconds / DT).round() as usize {
                run.tick(DT);
            }
        };
        let mut run = with_gripper();
        run.grip(40.0).unwrap();
        ticks(&mut run, 1.2);
        fake(&mut run, 1).held = true;
        let grasped = until_grip_settles(&mut run);
        assert!(matches!(grasped, Grip::Grasped(_)));
        let goal = fake(&mut run, 1).get(reg::GOAL_POSITION);
        ticks(&mut run, EASE_AFTER_S - 0.5);
        assert_eq!(limit(&mut run), 150); // 막 잡았다: 걸음 사이에 잠깐 서는 동안에는 그대로 쥔다
        ticks(&mut run, 1.0);
        assert_eq!(limit(&mut run), 70);
        // 잡은 것은 그대로이고, 손가락의 목표도 그대로다
        assert_eq!(run.gripper().unwrap().1, grasped);
        assert_eq!(fake(&mut run, 1).get(reg::GOAL_POSITION), goal);
        // 팔이 움직이면 도로 올리고, 서면 다시 낮춘다
        run.submit(Trajectory {
            points: vec![(0.0, vec![0.0]), (1.0, vec![0.1])],
        })
        .unwrap();
        ticks(&mut run, 0.1);
        assert_eq!(limit(&mut run), 150);
        until_holding(&mut run);
        ticks(&mut run, EASE_AFTER_S + 0.5);
        assert_eq!(limit(&mut run), 70);
        // 풀 때도 도로 올린다
        fake(&mut run, 1).held = false;
        run.grip(5.0).unwrap();
        ticks(&mut run, 0.1);
        assert_eq!(limit(&mut run), 150);
    }

    /// 낮춘 채 고장 났거나 컨트롤러가 다시 뜨면 서보에는 낮은 한도가 남아 있다: 그대로 두면 다음에 잡는 힘이 약하다.
    #[test]
    fn a_low_grip_force_left_in_the_servo_is_raised_again() {
        let mut run = with_gripper();
        fake(&mut run, 1).set(reg::TORQUE_LIMIT, 70);
        for _ in 0..5 {
            run.tick(DT);
        }
        assert_eq!(fake(&mut run, 1).get(reg::TORQUE_LIMIT), 150);
    }

    #[test]
    fn grasp_is_judged_by_standing_still_even_if_the_servo_says_moving() {
        let mut run = with_gripper();
        run.grip(40.0).unwrap();
        for _ in 0..60 {
            run.tick(DT);
        }
        let servo = fake(&mut run, 1);
        servo.held = true;
        servo.set(reg::MOVING, 1); // 막힌 채 밀어도 실물은 한동안 움직임 값이 1이었다
        let Grip::Grasped(width) = until_grip_settles(&mut run) else {
            panic!("잡지 않았다");
        };
        assert!((10.0..14.0).contains(&width), "{width}");
    }

    #[test]
    fn resume_is_only_for_faults_and_turns_the_gripper_back_on() {
        let mut run = with_gripper();
        assert!(run.resume().unwrap_err().contains("고장일 때만"));
        fake(&mut run, 1).power_cycle(); // 그리퍼 서보만 전원이 꺼졌다 켜졌다
        assert!(matches!(run.tick(DT), Mode::Fault(_)));
        run.resume().unwrap();
        assert_eq!(run.tick(DT), &Mode::Holding);
        assert_eq!(fake(&mut run, 1).get(reg::TORQUE_ENABLE), 1);
    }

    /// 실행 루프에 없는 그리퍼도 토크 끄기에서 끈다 (앞 판이 켜 둔 그리퍼, 2026-12-02). 그 서보가 답하지 않아도
    /// 토크 끄기는 실패하지 않는다.
    #[test]
    fn release_all_also_turns_off_a_servo_outside_the_loop() {
        let settings = Settings::parse(&format!("{TEST_J3}{TEST_GRIPPER}")).unwrap();
        let gripper = settings.gripper.clone().unwrap();
        let mut j3 = settings.joint("j3").unwrap().clone();
        j3.calibration = Some(Calibration {
            pin: 0.0,
            zero_raw: 2048,
            direction: Direction::Same,
            position_offset: 0,
        });
        let on_bus = [
            Servo::from_joint(&j3).unwrap(),
            Servo::from_joint(&gripper.joint).unwrap(),
        ];
        let bus = open_fake_bus(
            on_bus
                .iter()
                .map(|servo| programmed(FakeServo::with(servo.id, 2825, 2048), servo)),
        );
        // 실행 루프는 j3만 연다: 그리퍼는 버스에 있지만 이 순서는 쓰지 않는다
        let joints = Joints::open(
            bus,
            vec![Servo::from_joint(&j3).unwrap()],
            Caps::for_loop(&SETTINGS),
        )
        .unwrap();
        let mut run = RunLoop::start(joints, SETTINGS, None).unwrap();
        fake(&mut run, 1).set(reg::TORQUE_ENABLE, reg::TORQUE_ON);
        for _ in 0..50 {
            run.tick(DT);
        }
        run.release_also(gripper.joint.id);
        run.release_also(42); // 버스에 없는 서보도 실패로 치지 않는다
        run.release_all().unwrap();
        assert_eq!(fake(&mut run, 0).get(reg::TORQUE_ENABLE), reg::TORQUE_OFF);
        run.release_also(gripper.joint.id);
        run.release_all().unwrap();
        assert_eq!(fake(&mut run, 1).get(reg::TORQUE_ENABLE), reg::TORQUE_OFF);
    }

    #[test]
    fn stop_freezes_a_moving_gripper() {
        let mut run = with_gripper();
        run.grip(40.0).unwrap();
        for _ in 0..20 {
            run.tick(DT);
        }
        run.stop();
        let goal = fake(&mut run, 1).get(reg::GOAL_POSITION);
        for _ in 0..50 {
            run.tick(DT);
        }
        assert_eq!(fake(&mut run, 1).get(reg::GOAL_POSITION), goal);
        assert!(matches!(run.gripper(), Some((_, Grip::Idle))));
    }

    /// 조그 명령을 박자마다 거듭 보내며 박자를 돈다.
    fn jog_for(run: &mut RunLoop<Bus<FakePort>>, velocity: &[f64], ticks: usize) {
        for _ in 0..ticks {
            run.jog(velocity).unwrap();
            run.tick(DT);
        }
    }

    #[test]
    fn jog_moves_while_commanded_and_stops_when_released() {
        let mut run = two_joints();
        jog_for(&mut run, &[0.5, 0.0], 100);
        assert_eq!(run.mode(), &Mode::Jogging);
        let moved = run.targets()[0];
        assert!((0.3..0.5).contains(&moved), "{moved}");
        assert_eq!(run.targets()[1], 0.0);
        assert!(
            run.submit(line([0.0, 0.0], 1.0))
                .unwrap_err()
                .contains("움직이는 중")
        );
        // 명령이 끊기면 감속해 선다 (0.2초 기다린 뒤 감속하므로 그만큼 더 간다)
        until_holding(&mut run);
        let stopped = run.targets()[0];
        assert!(
            stopped > moved && stopped < moved + 0.3,
            "{moved} → {stopped}"
        );
        assert_eq!(position(&mut run, 0), steps(stopped));
    }

    #[test]
    fn stop_ends_a_jog_and_holds_until_the_command_is_released() {
        let mut run = two_joints();
        jog_for(&mut run, &[0.0, -0.4], 50);
        run.stop();
        // 조그 버튼이 눌린 채라 명령이 계속 와도 다시 움직이지 않는다
        for _ in 0..100 {
            let refused = run.jog(&[0.0, -0.4]).unwrap_err();
            assert!(refused.contains("뗀 뒤"), "{refused}");
            run.tick(DT);
        }
        assert_eq!(run.mode(), &Mode::Holding);
        assert!(run.warnings().iter().any(|w| w.contains("정지했다")));
        let stopped = run.targets()[1];
        // 명령을 한 번 떼면(0) 다시 받는다
        run.jog(&[0.0, 0.0]).unwrap();
        jog_for(&mut run, &[0.0, -0.4], 20);
        assert!(
            run.targets()[1] < stopped,
            "{stopped} → {:?}",
            run.targets()
        );
        // 명령이 끊긴 뒤(조그 버튼을 뗌) 새로 누른 것도 받는다
        run.stop();
        for _ in 0..30 {
            run.tick(DT);
        }
        run.jog(&[0.0, -0.4]).unwrap();
    }

    #[test]
    fn jogging_away_from_a_soft_limit_uses_the_asked_speed() {
        let mut run = two_joints();
        jog_for(&mut run, &[5.0, 0.0], 400); // 위 한계(118°) 앞에 선다
        let at_limit = run.targets()[0];
        // 반대로 0.05 rad/s를 1초 동안: 반대쪽 한계로 달려가지 않고 그 빠르기로 돌아온다
        let mut fastest = 0.0_f64;
        for _ in 0..100 {
            let before = run.targets()[0];
            run.jog(&[-0.05, 0.0]).unwrap();
            run.tick(DT);
            fastest = fastest.max((run.targets()[0] - before).abs() / DT);
        }
        let moved = at_limit - run.targets()[0];
        assert!((0.03..0.06).contains(&moved), "{moved}");
        assert!(fastest <= 0.05 + 1e-9, "{fastest}");
    }

    #[test]
    fn jog_started_near_the_limit_stops_before_it_while_still_accelerating() {
        use crate::plan::move_joints;
        // 로봇 설정의 시험값 (30°/s, 60°/s², 300°/s³)
        let settings = LoopSettings {
            max_speed: 30f64.to_radians(),
            max_acceleration: 60f64.to_radians(),
            max_jerk: 300f64.to_radians(),
            ..SETTINGS
        };
        let mut run = two_joints_with(settings);
        let limits = base_limits(&settings, 2);
        run.submit(move_joints(run.targets(), &[1.8, 0.0], &limits, DT).unwrap())
            .unwrap();
        until_holding(&mut run);
        // 한계(118°, 2.06 rad)까지 0.26 rad: 가속하는 사이에 한계 앞에 서야 한다. 루프의 한계는 118°에서 가장
        // 가까운 서보 값(3391칸, 118.04°)이다
        let edge = f64::from(steps(118f64.to_radians()) - 2048) * RAD_PER_STEP - JOG_MARGIN;
        let mut highest = 0.0_f64;
        for _ in 0..200 {
            run.jog(&[5.0, 0.0]).unwrap();
            run.tick(DT);
            highest = highest.max(run.targets()[0]);
        }
        assert!(highest <= edge + 1e-9, "{highest} > {edge}");
        assert!(highest > edge - 0.05, "{highest}");
    }

    #[test]
    fn jog_stops_before_the_soft_limit() {
        let mut run = two_joints();
        jog_for(&mut run, &[5.0, 0.0], 400); // 속도 한계(2 rad/s)로 잘린다
        let upper = 118f64.to_radians();
        let at = run.targets()[0];
        assert!(at <= upper && at > upper - 0.3, "{at}");
        assert!(position(&mut run, 0) <= steps(upper));
    }

    /// 사람 쪽 한계 (0032의 관절마다 이동 한계 5): 조그는 관절마다 min(그 관절의 한계, 실행 루프의 값)으로 움직인다.
    /// 궤적은 그 관절의 한계를 다 쓴다.
    #[test]
    fn jogging_keeps_to_the_human_limits_of_each_joint() {
        let settings = LoopSettings {
            max_speed: 0.5,
            ..SETTINGS
        };
        let faster = JointLimits {
            max_speed: Some(1.0),
            ..JointLimits::default()
        };
        let slower = JointLimits {
            max_speed: Some(0.25),
            ..JointLimits::default()
        };
        let mut run = two_joints_limited(settings, [faster, slower]);
        let mut fastest = [0.0_f64; 2];
        for _ in 0..150 {
            let before = run.targets().to_vec();
            run.jog(&[5.0, 5.0]).unwrap();
            run.tick(DT);
            for (index, top) in fastest.iter_mut().enumerate() {
                *top = top.max((run.targets()[index] - before[index]).abs() / DT);
            }
        }
        // J3은 제 한계(1 rad/s)가 아니라 실행 루프의 값(0.5 rad/s)으로, J4는 제 한계(0.25 rad/s)로 잘린다
        assert!((fastest[0] - 0.5).abs() < 1e-6, "{fastest:?}");
        assert!((fastest[1] - 0.25).abs() < 1e-6, "{fastest:?}");
        until_holding(&mut run);
        // 궤적은 J3의 한계(1 rad/s)까지 받는다
        let start = run.targets().to_vec();
        run.submit(Trajectory {
            points: vec![
                (0.0, start.clone()),
                (0.5, vec![start[0] - 0.4, start[1]]), // 0.8 rad/s
            ],
        })
        .unwrap();
        until_holding(&mut run);
        assert!((run.targets()[0] - (start[0] - 0.4)).abs() < 1e-12);
    }

    /// J1~J6 (옛 시험의 J3 값으로, 한계는 넉넉히 -3~3 rad)
    fn six_joints() -> RunLoop<Bus<FakePort>> {
        six_joints_with([(-3.0, 3.0); 6])
    }

    /// J1~J6, 관절마다 소프트 한계 [rad]
    fn six_joints_with(limits: [(f64, f64); 6]) -> RunLoop<Bus<FakePort>> {
        let (bus, servos) = six_servos(limits, None);
        six_joints_on(bus, servos, SETTINGS)
    }

    /// 여섯 관절의 서보와 그 가짜 버스. `balance`는 J3에 단다
    fn six_servos(
        limits: [(f64, f64); 6],
        balance: Option<Balance>,
    ) -> (Bus<FakePort>, Vec<Servo>) {
        let base = Settings::parse(TEST_J3).unwrap();
        let template = base.joint("j3").unwrap().clone();
        let names = ["j1", "j2", "j3", "j4", "j5", "j6"];
        let servos: Vec<Servo> = names
            .iter()
            .zip(1u8..)
            .zip(limits)
            .map(|((&name, id), (lower, upper))| {
                let mut joint = template.clone();
                joint.name = name;
                joint.id = id;
                joint.lower = lower;
                joint.upper = upper;
                joint.calibration = Some(Calibration {
                    pin: 0.0,
                    zero_raw: 2048,
                    direction: Direction::Same,
                    position_offset: 0,
                });
                joint.balance = balance.clone().filter(|_| name == "j3");
                Servo::from_joint(&joint).unwrap()
            })
            .collect();
        let bus = open_fake_bus(
            servos
                .iter()
                .map(|servo| programmed(FakeServo::with(servo.id, 2825, 2048), servo)),
        );
        (bus, servos)
    }

    /// 그 버스에 실행 루프를 세우고 기구학을 단다
    fn six_joints_on(
        bus: Bus<FakePort>,
        servos: Vec<Servo>,
        settings: LoopSettings,
    ) -> RunLoop<Bus<FakePort>> {
        let joints = Joints::open(bus, servos, Caps::for_loop(&settings)).unwrap();
        let mut run = RunLoop::start(joints, settings, None).unwrap();
        run.set_kinematics(Settings::parse(TEST_J3).unwrap().kinematics)
            .unwrap();
        run
    }

    /// 균형 자세의 게인 (0042의 균형 자세의 떨림)
    fn balance() -> Balance {
        Balance {
            enter: 0.12,
            leave: 0.15,
            soft: vec![(reg::P_GAIN, 16), (reg::D_GAIN, 96)],
            normal: vec![(reg::P_GAIN, 32), (reg::D_GAIN, 32)],
        }
    }

    /// 로봇의 관절 각 보정과 무게 모형을 단다 (버팀 토크를 셈한다)
    fn weigh(run: &mut RunLoop<Bus<FakePort>>) {
        let data = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let correction =
            Correction::load(&data.join("calibration.toml"), &data.join("masses.json")).unwrap();
        let design = Settings::parse(TEST_J3).unwrap().kinematics.design();
        run.set_correction(correction, design).unwrap();
    }

    /// J3에 균형 자세의 게인을 단 팔
    fn balanced_arm(settings: LoopSettings) -> RunLoop<Bus<FakePort>> {
        let (bus, servos) = six_servos([(-3.0, 3.0); 6], Some(balance()));
        let mut run = six_joints_on(bus, servos, settings);
        weigh(&mut run);
        run
    }

    /// J3을 돌려 버팀 토크의 크기 [N·m]가 `wanted` 안인 자세
    fn elbow_pose(run: &RunLoop<Bus<FakePort>>, wanted: std::ops::Range<f64>) -> [f64; 6] {
        let weights = run.angle_correction.as_ref().unwrap();
        let masses = weights.correction.masses().unwrap();
        (-200..=200)
            .map(|k| [0.0, 0.2, f64::from(k) * 0.01, 0.0, 0.0, 0.0])
            .find(|q| wanted.contains(&masses.holding_torques(&weights.design, q, None)[2].abs()))
            .expect("그런 자세가 없다")
    }

    /// 관절을 옮겨 선다
    fn go(run: &mut RunLoop<Bus<FakePort>>, to: [f64; 6]) {
        use crate::plan::{MotionLimits, move_joints};
        let limits = MotionLimits::same(6, 2.0, 2.0, 10.0);
        run.submit(move_joints(run.targets(), &to, &limits, DT).unwrap())
            .unwrap();
        until_holding(run);
        run.tick(DT);
    }

    /// 서보에 쓴 P와 D
    fn gains(run: &mut RunLoop<Bus<FakePort>>, index: usize) -> (i32, i32) {
        let servo = &fake(run, index);
        (servo.get(reg::P_GAIN), servo.get(reg::D_GAIN))
    }

    /// 버팀 토크가 0에 가까운 자세에서만 J3의 게인을 바꾸고, 벗어나면 되돌린다. 잠근 채 써서 서보에 굽지 않는다.
    #[test]
    fn the_elbow_gets_its_balance_gains_only_near_balance() {
        let mut run = balanced_arm(SETTINGS);
        let near = elbow_pose(&run, 0.0..0.05);
        let far = elbow_pose(&run, 0.3..0.5);
        for _ in 0..2 {
            go(&mut run, far);
            assert_eq!(gains(&mut run, 2), (32, 32));
            go(&mut run, near);
            assert_eq!(gains(&mut run, 2), (16, 96));
            for other in [0, 1, 3, 4, 5] {
                assert_eq!(gains(&mut run, other), (32, 32));
            }
        }
        assert_eq!(fake(&mut run, 2).eeprom_saves, 0);
        let notes = run.take_notes();
        assert!(
            notes
                .iter()
                .any(|n| n.contains("j3") && n.contains("p_gain 16")),
            "{notes:?}"
        );
        assert!(run.take_notes().is_empty());
    }

    /// 무게 모형이 없으면 버팀 토크를 모르니 게인을 바꾸지 않는다. 시험 값을 쓰는 순서는 꺼 둔다: 켠 채면 시험 값을
    /// 쓰기 전 값과 되돌릴 값이 섞인다.
    #[test]
    fn balance_gains_need_the_weights_and_can_be_switched_off() {
        let (bus, servos) = six_servos([(-3.0, 3.0); 6], Some(balance()));
        let mut run = six_joints_on(bus, servos, SETTINGS);
        for _ in 0..5 {
            run.tick(DT);
        }
        assert_eq!(gains(&mut run, 2), (32, 32));
        weigh(&mut run);
        let near = elbow_pose(&run, 0.0..0.05);
        go(&mut run, near);
        assert_eq!(gains(&mut run, 2), (16, 96));
        run.set_balance(false).unwrap();
        assert_eq!(gains(&mut run, 2), (32, 32));
        for _ in 0..5 {
            run.tick(DT);
        }
        assert_eq!(gains(&mut run, 2), (32, 32));
        run.set_balance(true).unwrap();
        run.tick(DT);
        assert_eq!(gains(&mut run, 2), (16, 96));
    }

    /// 토크를 끄면 로봇 설정의 게인으로 되돌려 둔다: 다음에 켤 때 서보의 값이 로봇 설정과 같아야 한다.
    #[test]
    fn balance_gains_are_undone_when_the_torque_goes_off() {
        let mut run = balanced_arm(SETTINGS);
        let near = elbow_pose(&run, 0.0..0.05);
        go(&mut run, near);
        assert_eq!(gains(&mut run, 2), (16, 96));
        run.cool_off().unwrap();
        assert_eq!(gains(&mut run, 2), (32, 32));
        run.cool_on().unwrap();
        run.tick(DT);
        assert_eq!(gains(&mut run, 2), (16, 96));
        run.release_all().unwrap();
        assert_eq!(gains(&mut run, 2), (32, 32));
    }

    /// 균형 자세의 게인을 쓴 채 다시 뜬 실행 루프는 그것을 이어받고, 벗어나면 되돌린다.
    #[test]
    fn a_restarted_loop_takes_over_the_balance_gains() {
        let (bus, servos) = six_servos([(-3.0, 3.0); 6], Some(balance()));
        let mut run = six_joints_on(bus, servos.clone(), SETTINGS);
        weigh(&mut run);
        let near = elbow_pose(&run, 0.0..0.05);
        let far = elbow_pose(&run, 0.3..0.5);
        go(&mut run, near);
        let bus = run.into_joints().into_bus();
        let mut run = six_joints_on(bus, servos, SETTINGS);
        assert_eq!(gains(&mut run, 2), (16, 96));
        weigh(&mut run);
        go(&mut run, far);
        assert_eq!(gains(&mut run, 2), (32, 32));
    }

    /// 게인을 바꿔도 서보가 미는 힘은 그대로다: P가 반이면 목표와의 차이를 두 배로 둔다. 그러지 않으면 바꾸는 순간
    /// 팔이 처졌다가 처짐 보정이 다시 올린다.
    #[test]
    fn changing_gains_keeps_the_push() {
        let mut settings = SETTINGS;
        settings.sag_gain = 2.0;
        let mut run = balanced_arm(settings);
        let near = elbow_pose(&run, 0.0..0.05);
        run.set_balance(false).unwrap();
        fake(&mut run, 2).sag = 4;
        go(&mut run, near);
        for _ in 0..400 {
            run.tick(DT);
        }
        let before = run.corrections[2] / RAD_PER_STEP;
        let push = {
            let servo = fake(&mut run, 2);
            f64::from(servo.get(reg::GOAL_POSITION) - servo.get(reg::PRESENT_POSITION))
        };
        assert!((3.0..=5.0).contains(&push), "{push}");
        run.set_balance(true).unwrap();
        run.tick(DT);
        let after = run.corrections[2] / RAD_PER_STEP;
        assert!(
            (after - before - push).abs() < 0.2,
            "{before} {after} {push}"
        );
        run.set_balance(false).unwrap();
        let back = run.corrections[2] / RAD_PER_STEP;
        assert!(back < after, "{after} {back}");
    }

    #[test]
    fn cartesian_jog_moves_the_tool_straight() {
        use crate::plan::{MotionLimits, move_joints};
        let mut run = six_joints();
        // 곧게 선 영점은 특이 자세라 굽힌 자세로 먼저 간다
        let bent = [0.0, 0.4, 0.9, 0.6, 0.7, 0.0];
        let limits = MotionLimits::same(6, 2.0, 2.0, 10.0);
        run.submit(move_joints(run.targets(), &bent, &limits, DT).unwrap())
            .unwrap();
        until_holding(&mut run);
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        let pose = |run: &RunLoop<Bus<FakePort>>| {
            let q: [f64; 6] = std::array::from_fn(|i| run.targets()[i]);
            kinematics.forward(&q)
        };
        let start = pose(&run);
        for _ in 0..100 {
            run.jog_cartesian(&[0.02, 0.0, 0.0, 0.0, 0.0, 0.0]).unwrap();
            run.tick(DT);
        }
        until_holding(&mut run);
        let end = pose(&run);
        let moved: Vec<f64> = (0..3)
            .map(|i| end.position[i] - start.position[i])
            .collect();
        // 20 mm/s로 1초 (가속과 감속, 명령이 끊긴 뒤 0.2초를 더한다)
        assert!((0.015..0.03).contains(&moved[0]), "{moved:?}");
        assert!(
            moved[1].abs() < 0.002 && moved[2].abs() < 0.002,
            "{moved:?}"
        );
        let turned = start
            .rotation
            .iter()
            .flatten()
            .zip(end.rotation.iter().flatten())
            .fold(0.0_f64, |m, (a, b)| m.max((a - b).abs()));
        assert!(turned < 0.01, "{turned}");
        // 손끝 속도 한계(50 mm/s)로 자른다
        assert!(run.jog_cartesian(&[1.0, 0.0, 0.0, 0.0, 0.0, 0.0]).is_ok());
    }

    /// 여섯 관절을 굽힌 작업 자세로 옮긴다 (곧게 선 영점은 특이 자세다).
    fn bend(run: &mut RunLoop<Bus<FakePort>>) -> [f64; 6] {
        use crate::plan::{MotionLimits, move_joints};
        let bent = [0.0, 0.4, 0.9, 0.6, 0.7, 0.0];
        let limits = MotionLimits::same(6, 2.0, 2.0, 10.0);
        run.submit(move_joints(run.targets(), &bent, &limits, DT).unwrap())
            .unwrap();
        until_holding(run);
        bent
    }

    #[test]
    fn cartesian_jog_obeys_a_stop() {
        let mut run = six_joints();
        bend(&mut run);
        let push = [0.02, 0.0, 0.0, 0.0, 0.0, 0.0];
        for _ in 0..50 {
            run.jog_cartesian(&push).unwrap();
            run.tick(DT);
        }
        run.stop();
        // 명령이 계속 와도 받지 않고, 명령 끊김(0.2초)을 기다리지 않고 바로 감속해 선다
        let mut ticks = 0;
        while run.tick(DT) != &Mode::Holding {
            assert!(run.jog_cartesian(&push).is_err());
            ticks += 1;
            assert!(ticks < 100, "서지 않았다");
        }
        assert!(ticks < 30, "{ticks}");
    }

    #[test]
    fn cartesian_jog_stops_whole_when_a_joint_nears_its_limit() {
        let mut limits = [(-3.0, 3.0); 6];
        limits[0] = (-3.0, 0.15); // J1의 위 한계를 가깝게 둔다
        let mut run = six_joints_with(limits);
        let bent = bend(&mut run);
        // J1이 늘어나는 쪽(z × 손끝 위치)으로 손끝을 민다
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        let [x, y, _] = kinematics.forward(&bent).position;
        let r = x.hypot(y);
        let push = [-0.02 * y / r, 0.02 * x / r, 0.0, 0.0, 0.0, 0.0];
        let mut refused = None;
        for _ in 0..600 {
            if let Err(e) = run.jog_cartesian(&push) {
                refused = Some(e);
                break;
            }
            run.tick(DT);
        }
        let refused = refused.expect("한계 앞에서 서지 않았다");
        assert!(refused.contains("직교 조그를 세웠다"), "{refused}");
        until_holding(&mut run);
        assert!(run.targets()[0] <= 0.15 - JOG_MARGIN, "{:?}", run.targets());
        assert!(run.targets()[0] > 0.05, "{:?}", run.targets());
        assert!(run.warnings().iter().any(|w| w.contains("j1가")));
    }

    #[test]
    fn planned_line_runs_to_the_end() {
        use crate::plan::{ToolLimits, move_joints, move_line};
        let mut run = six_joints();
        let bent = [0.0, 0.4, 0.9, 0.6, 0.7, 0.0];
        let motion = base_limits(&SETTINGS, 6);
        run.submit(move_joints(run.targets(), &bent, &motion, DT).unwrap())
            .unwrap();
        until_holding(&mut run);
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        let mut target = kinematics.forward(&bent);
        target.position[0] += 0.02;
        target.position[2] -= 0.01;
        let trajectory = move_line(
            &kinematics,
            &target,
            &bent,
            &[(-3.0, 3.0); 6],
            &motion,
            &ToolLimits::from_settings(&SETTINGS),
            DT,
        )
        .unwrap();
        let last = trajectory.points.last().unwrap().1.clone();
        // 실행 루프가 속도 한계, 시작 자리, 소프트 한계를 다시 보고 받는다
        run.submit(trajectory).unwrap();
        until_holding(&mut run);
        assert_eq!(run.targets(), last.as_slice());
        let q: [f64; 6] = std::array::from_fn(|i| run.targets()[i]);
        let reached = kinematics.forward(&q);
        for i in 0..3 {
            assert!((reached.position[i] - target.position[i]).abs() < 1e-9);
        }
    }

    #[test]
    fn cartesian_jog_needs_six_joints_and_kinematics() {
        let mut run = two_joints();
        assert!(run.jog_cartesian(&[0.01, 0.0, 0.0, 0.0, 0.0, 0.0]).is_err());
        let kinematics = Settings::parse(TEST_J3).unwrap().kinematics;
        assert!(run.set_kinematics(kinematics).unwrap_err().contains("여섯"));
    }

    /// 위층이 허락한 움직임은 뜨거워도 간다 (0032의 온도): 쉬는 기준에 닿아도 세우지 않고, 쉬는 동안에도 궤적,
    /// 이어서, 조그를 받는다. 허락을 거두면 마지막 보호대로 세우고 받지 않는다.
    #[test]
    fn a_permitted_motion_passes_the_heat_rest() {
        let mut run = two_joints();
        settle(&mut run);
        run.pass_heat(true);
        assert!(run.passes_heat());
        run.submit(line([1.0, 0.5], 5.0)).unwrap();
        heat_for(&mut run, 1, 56, READING_TICKS);
        assert!(run.resting().is_some(), "뜨거운 줄은 안다");
        assert_eq!(run.mode(), &Mode::Moving, "세우지 않는다");
        // 멈췄다가 뜨거운 채로 이어 간다
        run.pause().unwrap();
        for _ in 0..200 {
            run.tick(DT);
        }
        assert_eq!(run.mode(), &Mode::Paused);
        run.continue_motion().unwrap();
        until_holding(&mut run);
        assert!((run.targets()[0] - 1.0).abs() < 1e-9, "{:?}", run.targets());
        // 조그도 받고, 가는 동안 세우지 않는다
        run.jog(&[0.1, 0.0]).unwrap();
        for _ in 0..10 {
            run.tick(DT);
            run.jog(&[0.1, 0.0]).unwrap();
        }
        assert_eq!(run.mode(), &Mode::Jogging);
        // 허락을 거두면 세우고 받지 않는다
        run.pass_heat(false);
        run.tick(DT);
        assert!(run.jog(&[0.1, 0.0]).unwrap_err().contains("뜨거워"));
        until_holding(&mut run);
        let now = run.targets().to_vec();
        let stay = Trajectory {
            points: vec![(0.0, now.clone()), (1.0, now)],
        };
        assert!(run.submit(stay.clone()).unwrap_err().contains("뜨거워"));
        run.pass_heat(true);
        run.submit(stay).unwrap();
    }

    /// 허락이 없으면 멈춘 궤적도 쉬는 기준에 닿을 때 버린다: 이어 갈 것이 남지 않는다.
    #[test]
    fn a_paused_motion_is_dropped_when_the_heat_rest_begins() {
        let mut run = two_joints();
        settle(&mut run);
        run.submit(line([1.0, 0.5], 5.0)).unwrap();
        for _ in 0..50 {
            run.tick(DT);
        }
        run.pause().unwrap();
        heat_for(&mut run, 1, 56, READING_TICKS);
        until_holding(&mut run);
        assert!(run.resting().is_some());
        assert!(run.continue_motion().is_err());
    }
}
