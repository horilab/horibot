//! 로봇 설정 (`data/robot.toml`): 관절마다 서보 ID와 모델, 소프트 한계, 영점과 방향, 서보에 구울 EEPROM 값
//! (docs/decisions/0024-servo-bus.md).
//!
//! 로봇을 고쳐 만들 때 바뀌는 값은 이 파일이다 (docs/decisions/0009-control-architecture.md, 0044의 3). 놓는 자리와
//! 도구가 바뀔 때 바뀌는 값(도구 끝점, 사람이 서는 쪽, 안전 평면)은 설치 설정([`crate::installation`])에 있고
//! [`Settings::install`]로 단다. 파일의 각도는 도이고 읽으면서 rad로 바꾼다. 모르는 키가 있으면(단위를 빠뜨린 키
//! 이름 등) 읽을 때 실패하고, 문제가 여럿이면 한 번에 모두 알린다. 컨트롤러는 설계 파일을 읽지 않으므로,
//! 설계(`params/arm.toml`)와 맞는지는 PC의 테스트(`tests/test_robot_settings.py`)가 본다.

use std::collections::BTreeMap;
use std::f64::consts::TAU;
use std::fs;
use std::ops::RangeInclusive;
use std::path::Path;

use horibot_servo::feetech::registers::{self as reg, Area, MODELS, Register, STEPS_PER_TURN};
use serde::Deserialize;

use crate::correction::{self, Correction};
use crate::installation::Installation;
use crate::kinematics::Kinematics;
use crate::trial::GAINS;

/// 관절 이름. MJCF, URDF, 메시지와 같은 이름이고(docs/conventions.md), 서보 ID는 관절 번호다 (0024).
pub const JOINT_NAMES: [&str; 6] = ["j1", "j2", "j3", "j4", "j5", "j6"];

/// 그리퍼 서보의 ID: 11부터 그리퍼마다 하나씩 다르다 (0024). 컨트롤러 서비스는 이 ID를 읽어 달린 도구를
/// 알아본다 (0047의 7)
pub const GRIPPER_IDS: RangeInclusive<u8> = 11..=19;
/// 그리퍼 서보의 이름 (영점, 값 적용에서 관절 이름 자리에 쓴다)
pub const GRIPPER_NAME: &str = "gripper";
/// 설치 설정의 준비 자세를 부르는 이름 (0050의 4): 설치 설정에 있으면 로봇 설정의 자세에 더한다
pub const READY: &str = "ready";

/// 서보 값 한 칸 [rad]
pub const RAD_PER_STEP: f64 = TAU / STEPS_PER_TURN as f64;
/// 목표 앞당김의 가장 큰 값 [s] (로봇 설정의 `lead_s`와 시험 값). 7.5°/s에서 뒤처짐이 목표 속도의 0.14 ~ 0.21초
/// 몫이었다 (2026-11-29, 0042): 그만큼 받는다. 크면 서보가 궤적을 앞서 간다 (J3는 0.15초에서 앞섰다)
pub const MAX_LEAD_S: f64 = 0.3;
/// 출발 밀어 주기의 가장 큰 빠르기 [°/s] (로봇 설정의 `sag_breakaway_deg_s`와 시험 값). 서보가 늦게 따라와 관절이
/// 움직였다고 알기까지 몇 박자가 들고(2026-11-29 실물 J2는 7박자), 그동안 아는 마찰의 끝까지 옮긴다: 30°/s면
/// 박자마다 3.4칸이다
pub const MAX_SAG_BREAKAWAY_DEG_S: f64 = 30.0;
/// 쉬는 자세에 앉았다고 보는 폭 [°]: 로봇 설정의 앉는 닿음(`rest_contact.within_deg`)이 없을 때
pub const DEFAULT_SEAT_DEG: f64 = 2.0;

/// 서보 값의 끝. 위치 모드는 0~4095 안에서 움직인다.
const MAX_RAW: f64 = (STEPS_PER_TURN - 1) as f64;

/// `[... .registers]` 표에 적지 않는 EEPROM 칸. ID와 통신 속도는 값 적용이 바꾸지 않고(0024), 위치 오프셋은
/// 영점과 같이 관절에 적고(`position_offset`), 각도 한계는 소프트 한계에서 계산한다.
const NOT_IN_FILE: [Register; 5] = [
    reg::ID,
    reg::BAUD_RATE,
    reg::POSITION_OFFSET,
    reg::MIN_ANGLE_LIMIT,
    reg::MAX_ANGLE_LIMIT,
];

/// 읽고 검사한 로봇 설정.
#[derive(Debug, Clone, PartialEq)]
pub struct Settings {
    /// 서보 값의 0/4095 경계를 소프트 한계에서 떨어뜨릴 각도 [rad]
    pub boundary_clearance: f64,
    /// 실행 루프의 기준값 (0032)
    pub run_loop: LoopSettings,
    /// 팔의 기구학 (0009, 0033). 설치 설정의 도구 끝점을 여기에 단다 ([`Settings::install`], 0044의 4)
    pub kinematics: Kinematics,
    /// 관절 번호 순
    pub joints: Vec<Joint>,
    /// 달린 그리퍼 (서보가 있는 도구)
    pub gripper: Option<GripperSettings>,
    /// 이름 붙은 자세: 이름 → J1 ~ J6의 관절 각 [rad] (쉬는 자세 rest는 0037, 홈 자세 home은 0019). 시험 순서가
    /// 이름으로 부른다 (0034). 실제 관절 각이다: 서보 각으로 적은 자세([`Settings::servo_poses`])는 관절 각 보정을
    /// 달 때 바꿔 넣는다 ([`Settings::calibrate`])
    pub poses: BTreeMap<String, [f64; 6]>,
    /// 서보 각으로 적은 자세: 이름 → 파일에 적은 서보 각 [rad] (0049의 5). 실물에서 맞춘 자세(받침에 앉는 쉬는 자세와
    /// 그 위)라, 관절 각 보정을 켜거나 바꿔도 서보가 전과 같은 각으로 간다
    pub servo_poses: BTreeMap<String, [f64; 6]>,
    /// 관절 각 보정 (0049의 5). 로봇 설정만으로는 없다 ([`Settings::calibrate`])
    pub correction: Correction,
    /// 부딪힘 검사 (0041). 형상은 로봇 설정 옆의 `collision/`에 있다
    pub collision: Option<CollisionSettings>,
    /// 게임패드 조그 (0043). 없으면 [`JogSettings::default`]
    pub jog: JogSettings,
}

/// 게임패드 조그 (docs/decisions/0043-gamepad-jog.md): 사람이 팔을 보는 방향, 이동(연속 조그)의 단마다 빠르기, 정밀
/// (걸음 조그)의 단마다 걸음. 사람이 서는 쪽은 설치 설정에 있다 ([`Settings::install`], 0044의 3).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JogSettings {
    /// 사람이 팔을 보는 방향 [rad]: 베이스 x에서 z 둘레로 잰 각. 직교 조그(베이스 기준)의 왼쪽·오른쪽·멀리·가까이가 이
    /// 방향 기준이다. 설치 설정을 달기 전에는 책상 앞에 선다 (π)
    pub facing: f64,
    /// 이동의 단(느림, 보통, 빠름)마다 [직선 m/s, 돌림 rad/s, 관절 rad/s]
    pub speeds: [[f64; 3]; 3],
    /// 정밀의 단(작게, 중간, 크게)마다 한 걸음 [직선 m, 돌림 rad, 관절 rad]
    pub steps: [[f64; 3]; 3],
}

impl Default for JogSettings {
    /// 0043의 값: 책상 앞(+x)에 서서 팔(-x)을 본다. 이동은 느림 10 mm/s·5°/s·관절 5°/s, 보통 30·15·10, 빠름
    /// 60·30·20. 정밀은 작게 0.5 mm·0.5°·관절 0.1°, 중간 2·2·0.5, 크게 10·5·2
    fn default() -> Self {
        Self {
            facing: std::f64::consts::PI,
            speeds: [[10.0, 5.0, 5.0], [30.0, 15.0, 10.0], [60.0, 30.0, 20.0]].map(jog_row),
            steps: [[0.5, 0.5, 0.1], [2.0, 2.0, 0.5], [10.0, 5.0, 2.0]].map(jog_row),
        }
    }
}

/// 빠르기 표와 걸음 표의 한 줄 [mm(/s), °(/s), °(/s)] → [m(/s), rad(/s), rad(/s)]
fn jog_row([linear, rotation, joint]: [f64; 3]) -> [f64; 3] {
    [linear * 1e-3, rotation.to_radians(), joint.to_radians()]
}

/// 정밀 조그의 한 걸음이 받는 가장 큰 값 [mm, °, °]: 적은 값이 틀려 한 번에 크게 뛰지 않게 좁게 둔다
const JOG_STEP_CAPS: [f64; 3] = [20.0, 10.0, 5.0];

/// 부딪힘 검사의 기준(여유, 안전 평면, 쉬는 자세의 닿음)은 검사 크레이트의 타입이다 (0041, 0046의 7). 안전 평면은
/// 설치 설정에 있다 ([`Settings::install`])
pub use horibot_collision::{CollisionSettings, RestContact, SafetyPlane};

/// 그리퍼 (0030, 0032). 서보는 관절처럼 다룬다: 관절 각은 손가락이 맞닿은 자리(영점)에서 돈 각이고, 소프트
/// 한계는 0 ~ 다 벌림, 토크 한도는 쥐는 힘이다. 열림 폭은 피니언으로 바꾼다.
#[derive(Debug, Clone, PartialEq)]
pub struct GripperSettings {
    /// 그리퍼 서보 (이름은 gripper)
    pub joint: Joint,
    /// 피니언의 피치 반지름 [mm]. 손가락 둘이 대칭으로 움직여 열림 폭 = 2 × 반지름 × 각
    pub pinion_radius: f64,
    /// 다 벌린 열림 폭 [mm]
    pub max_width: f64,
    /// 열고 닫는 빠르기 [mm/s]
    pub speed: f64,
    /// 목표 폭에서 이만큼 안이면 닿은 것이고, 그 전에 막혀 부하가 오르면 잡은 것이다 [mm]
    pub grasp_tolerance: f64,
    /// 쥔 것 풀기가 폭을 받지 않았을 때 잡은 폭에서 반대로 가는 거리 [mm] (0050의 8)
    pub release: f64,
    /// 쥔 채 팔이 서 있을 때의 토크 한도 (서보 값, 0.1 %). 쥐는 힘보다 크지 않다
    pub hold: i32,
}

/// 실행 루프의 기준값 (docs/decisions/0032-run-loop.md). 재기 전의 값은 로봇 설정에 시험값이라고 적는다.
///
/// 관절의 속도·가속·저크 한계, 빠를 때의 앞당김, 따라가기 기준은 관절마다 다르게 줄 수 있고(`[joints.<이름>]`,
/// [`JointLimits`]), 여기 값은 적지 않은 관절의 값이자 사람 쪽(조그, 수동 모드)의 상한이다 ([`LoopSettings::human`],
/// 0032의 관절마다 이동 한계).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoopSettings {
    /// 관절 속도 한계 [rad/s]. 관절마다 다르게 줄 수 있다 ([`JointLimits`])
    pub max_speed: f64,
    /// 궤적의 첫 점이 지금 목표에서 이만큼까지 떨어져도 받는다 [rad]
    pub start_tolerance: f64,
    /// 서보 온도가 이 이상이면 알린다 [°C]
    pub temperature_warn: f64,
    /// 서보 온도가 이 이상이면 멈추고 쉰다 [°C]. 쉬는 자세가 정해지기 전에는 그 자리에서 버틴다
    pub temperature_rest: f64,
    /// 서보 전압이 이보다 낮으면 알린다 [V]
    pub voltage_warn: f64,
    /// 처짐 보정의 이득 [1/s]. 0이면 끈다 (0012)
    pub sag_gain: f64,
    /// 처짐 보정의 최대 크기 [rad]
    pub sag_max: f64,
    /// 출발 밀어 주기 [rad/s]: 움직이기 시작한 관절이 목표를 따라오지 못하면 보정을 그쪽으로 움직여 섰을 때의
    /// 보정까지 이 빠르기로 옮기고(아직 모르면 밀지 않는다), 관절이 움직이면 멈춘다. 0이면 끈다 (0032, 0042)
    pub sag_breakaway: f64,
    /// 목표 앞당김 [s]: 궤적을 재생하는 동안 서보 목표를 궤적에서 이 시간 뒤의 자리로 쓴다 (0032, 0042). 관절의 목표
    /// 속도가 [`LoopSettings::lead_slow_speed`] 이하일 때의 값이다 ([`Lead`]). 이것과 빠를 때의 값이 다 0이면 끈다
    pub lead: f64,
    /// 목표 앞당김 [s]: 관절의 목표 속도가 그 관절의 속도 한계일 때 (관절마다 다르게 줄 수 있다). 적지 않으면
    /// [`LoopSettings::lead`]다 (0032의 관절마다 이동 한계 3)
    pub lead_fast: f64,
    /// 목표 앞당김이 [`LoopSettings::lead`]인 가장 큰 목표 속도 [rad/s]: 그 위로 그 관절의 속도 한계까지는 빠를 때의
    /// 값과 곧게 잇는다. 앞당김이 빠르기와 상관없으면 없다
    pub lead_slow_speed: Option<f64>,
    /// 관절의 가속 한계 [rad/s²] (관절 이동, 조그, 직선 이동, 정지). 관절마다 다르게 줄 수 있다 ([`JointLimits`])
    pub max_acceleration: f64,
    /// 관절의 저크 한계 [rad/s³] (관절 이동, 조그, 직선 이동). 관절마다 다르게 줄 수 있다
    pub max_jerk: f64,
    /// 직교 조그와 직선 이동의 손끝 속도 한계 [m/s]
    pub max_tool_speed: f64,
    /// 직교 조그와 직선 이동의 손끝 회전 한계 [rad/s]
    pub max_tool_rotation: f64,
    /// 관절이 쓴 목표에서 이만큼 넘게 벗어난 채 [`LoopSettings::following_time`]이 지나면 막힌 것으로 본다 [rad].
    /// 관절마다 다르게 줄 수 있다
    pub following_error: f64,
    /// [s]
    pub following_time: f64,
    /// 관절의 부하가 토크 한도의 이 몫 이상인 채 [`LoopSettings::load_time`]이 지나면 멈춘다 (0~1)
    pub load_limit: f64,
    /// [s]
    pub load_time: f64,
    /// 실행 루프에서 서보 토크 한도의 상한 [0.1 %]. 관절마다 더 낮은 토크 한도를 줄 수 있다
    pub torque_cap: i32,
}

/// 관절 하나.
#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    pub name: &'static str,
    /// 서보 ID (관절 번호)
    pub id: u8,
    /// 서보 모델 이름
    pub model: &'static str,
    /// 서보가 알려 주는 모델 번호 (레지스터 3~4). 버스에서 찾은 서보와 맞춰 본다
    pub model_number: u16,
    /// 소프트 한계의 아래 [rad]. 컨트롤러는 소프트 한계 밖으로 움직이지 않는다 (0009)
    pub lower: f64,
    /// 소프트 한계의 위 [rad]
    pub upper: f64,
    /// 영점 핀을 꽂는 자리의 관절 각 [rad]. 설계 값이다 (docs/decisions/0029-joint-parts.md)
    pub pin: f64,
    /// 영점과 방향. 영점 핀으로 재기 전에는 없고, 없으면 이 관절은 움직이지 않는다
    pub calibration: Option<Calibration>,
    /// 토크 한도 [0.1 %] (RAM 48). 없으면 관절 층의 상한을 쓴다 (0027, 0032)
    pub torque_limit: Option<i32>,
    /// 이 관절에 적은 이동 한계 (0032의 관절마다 이동 한계). 적지 않은 값은 실행 루프의 값이다
    pub limits: JointLimits,
    /// 균형 자세의 게인 (0042의 균형 자세의 떨림). 적지 않으면 늘 구운 게인이다
    pub balance: Option<Balance>,
    /// 서보에 구울 EEPROM 값 (값 적용의 목표, 주소 순). ID와 통신 속도는 빠진다
    pub eeprom: Vec<(Register, i32)>,
}

impl Joint {
    /// 서보에 구울 P 게인 (EEPROM 값이 없으면 0): 시뮬레이션 서보에 알린다.
    pub fn p_gain(&self) -> i32 {
        self.eeprom
            .iter()
            .find(|(register, _)| *register == reg::P_GAIN)
            .map_or(0, |&(_, value)| value)
    }
}

/// 균형 자세의 게인 (docs/decisions/0042-servo-gains-and-sag.md의 균형 자세의 떨림, `[joints.<이름>.balance]`): 관절에
/// 걸리는 버팀 토크가 0에 가까우면 기어 유격의 양쪽을 오가며 떤다. 그 동안만 서보에 다른 게인을 쓴다. 다른 자세에서는
/// 구운 게인 그대로다.
#[derive(Debug, Clone, PartialEq)]
pub struct Balance {
    /// 버팀 토크의 크기가 이보다 작아지면 `soft`를 쓴다 [N·m]
    pub enter: f64,
    /// 버팀 토크의 크기가 이보다 커지면 `normal`로 되돌린다 [N·m]. `enter`보다 커서 경계에서 오락가락하지 않는다
    pub leave: f64,
    /// 균형 자세에서 쓰는 값
    pub soft: Vec<(Register, i32)>,
    /// 같은 칸에 구운 값 (로봇 설정)
    pub normal: Vec<(Register, i32)>,
}

/// 관절 하나에 적은 이동 한계 (docs/decisions/0032-run-loop.md의 관절마다 이동 한계): `[joints.<이름>]`에 적은 값만
/// 있고, 없는 값은 실행 루프의 값([`LoopSettings`])이다. 실행 루프, 계획, 서보 안 상한은 둘을 합친 값
/// ([`LoopSettings::motion`])을 쓴다.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct JointLimits {
    /// 속도 [rad/s]
    pub max_speed: Option<f64>,
    /// 가속 [rad/s²]
    pub max_acceleration: Option<f64>,
    /// 저크 [rad/s³]
    pub max_jerk: Option<f64>,
    /// 목표 속도가 이 관절의 속도 한계일 때의 목표 앞당김 [s]
    pub lead_fast: Option<f64>,
    /// 따라가기 기준 [rad]
    pub following_error: Option<f64>,
}

impl JointLimits {
    /// 적은 값이 하나라도 있다.
    pub fn any(&self) -> bool {
        *self != Self::default()
    }
}

/// 관절 하나의 이동 한계: 관절에 적은 값과 실행 루프의 값을 합친 것 ([`LoopSettings::motion`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointMotion {
    /// 속도 [rad/s]
    pub speed: f64,
    /// 가속 [rad/s²]
    pub acceleration: f64,
    /// 저크 [rad/s³]
    pub jerk: f64,
    pub lead: Lead,
    /// 따라가기 기준 [rad]
    pub following_error: f64,
}

/// 정지의 가속이 붙는 시간 [s] ([`JointMotion::stop_jerk`]).
pub const STOP_JERK_S: f64 = 0.2;

impl JointMotion {
    /// 정지와 멈춤의 저크 [rad/s³]: 저크 한계와 가속 ÷ [`STOP_JERK_S`] 가운데 큰 것. 이동의 저크를 낮춰도 정지는 가속이
    /// 0.2초에 붙어 30°/s에서 0.7초쯤에 선다 (0032의 관절마다 이동 한계 2). 정지는 가속 한계 그대로 감속한다.
    pub fn stop_jerk(&self) -> f64 {
        self.jerk.max(self.acceleration / STOP_JERK_S)
    }
}

/// 목표 앞당김 (0032의 관절마다 이동 한계 3): 관절의 지금 목표 속도에 따라 고른다. 서보가 늦게 따라오는 시간이
/// 빠를수록 길어서다 (2026-12-07 기록: 15°/s 아래 0.05 ~ 0.16 s, 2026-11-29 30°/s 0.17 ~ 0.24 s).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lead {
    /// 목표 속도가 `slow_speed` 이하일 때 [s]
    pub slow: f64,
    /// 목표 속도가 `top_speed` 이상일 때 [s]
    pub fast: f64,
    /// [rad/s]
    pub slow_speed: f64,
    /// 그 관절의 속도 한계 [rad/s]
    pub top_speed: f64,
}

impl Lead {
    /// 빠르기와 상관없이 늘 이 시간 [s] (시험 값 `lead_s`).
    pub fn constant(seconds: f64) -> Self {
        Self {
            slow: seconds,
            fast: seconds,
            slow_speed: 0.0,
            top_speed: 0.0,
        }
    }

    /// 목표 속도 `speed` [rad/s]에서의 앞당김 [s]: `slow_speed`와 `top_speed` 사이는 곧게 잇는다.
    pub fn at(&self, speed: f64) -> f64 {
        let speed = speed.abs();
        if self.fast == self.slow || speed <= self.slow_speed || self.top_speed <= self.slow_speed {
            self.slow
        } else if speed >= self.top_speed {
            self.fast
        } else {
            self.slow
                + (self.fast - self.slow) * (speed - self.slow_speed)
                    / (self.top_speed - self.slow_speed)
        }
    }

    /// 빠르기와 상관없는가.
    pub fn is_constant(&self) -> bool {
        self.fast == self.slow
    }
}

impl LoopSettings {
    /// 관절 하나의 이동 한계: 관절에 적은 값, 없으면 이 값 (0032의 관절마다 이동 한계).
    pub fn motion(&self, limits: &JointLimits) -> JointMotion {
        let speed = limits.max_speed.unwrap_or(self.max_speed);
        JointMotion {
            speed,
            acceleration: limits.max_acceleration.unwrap_or(self.max_acceleration),
            jerk: limits.max_jerk.unwrap_or(self.max_jerk),
            lead: Lead {
                slow: self.lead,
                fast: limits.lead_fast.unwrap_or(self.lead_fast),
                slow_speed: self.lead_slow_speed.unwrap_or(0.0),
                top_speed: speed,
            },
            following_error: limits.following_error.unwrap_or(self.following_error),
        }
    }

    /// 사람 쪽(조그, 펜던트의 수동 모드)의 이동 한계: 속도·가속·저크가 관절 한계와 이 값 가운데 작은 것이다. 사람이
    /// 곁에 있는 조작은 관절마다 올린 한계로 빨라지지 않는다 (0032의 관절마다 이동 한계 5). 앞당김과 따라가기 기준은
    /// 관절의 것 그대로다.
    pub fn human(&self, limits: &JointLimits) -> JointMotion {
        let joint = self.motion(limits);
        JointMotion {
            speed: joint.speed.min(self.max_speed),
            acceleration: joint.acceleration.min(self.max_acceleration),
            jerk: joint.jerk.min(self.max_jerk),
            ..joint
        }
    }
}

/// 서보 값과 관절 각 사이의 변환. 실물 백엔드 안에서만 쓴다 (0009).
///
/// 영점은 영점 핀을 꽂은 자리에서 잰다. 그때 위치 오프셋을 구워 범위 가운데를 서보 값 2048 둘레에 두면,
/// 위치 모드가 넘지 않는 0/4095 경계가 범위의 반대편에 온다 (0024의 영점).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Calibration {
    /// 영점 핀을 꽂는 자리의 관절 각 [rad] (관절의 `pin`)
    pub pin: f64,
    /// 영점 핀을 꽂은 자리의 서보 값 (아래 위치 오프셋을 구운 뒤 읽은 값)
    pub zero_raw: u16,
    pub direction: Direction,
    /// 영점을 잴 때 서보에 구운 위치 오프셋 (EEPROM 31). 값 적용이 이 값을 굽는다
    pub position_offset: i32,
}

/// 관절 각이 늘 때 서보 값이 움직이는 쪽.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// 서보 값도 는다 (파일에는 1)
    Same,
    /// 서보 값이 준다 (파일에는 -1)
    Reversed,
}

impl Direction {
    /// 파일에 적는 값: 1 또는 -1
    pub fn number(self) -> i8 {
        match self {
            Self::Same => 1,
            Self::Reversed => -1,
        }
    }

    fn sign(self) -> f64 {
        f64::from(self.number())
    }
}

impl Calibration {
    /// 관절 각 [rad]에서의 서보 값. 반올림하지 않는다.
    pub fn raw_at(&self, angle: f64) -> f64 {
        f64::from(self.zero_raw) + self.direction.sign() * (angle - self.pin) / RAD_PER_STEP
    }

    /// 서보 값에서의 관절 각 [rad].
    pub fn angle_at(&self, raw: f64) -> f64 {
        self.pin + self.direction.sign() * (raw - f64::from(self.zero_raw)) * RAD_PER_STEP
    }
}

impl Joint {
    /// 소프트 한계에 양쪽 경계 여유를 더한 범위가 서보 값 0~4095 안에 드는, 영점 핀 자리의 서보 값의 범위
    /// (양 끝 포함). 그 범위가 한 바퀴보다 넓어 어떤 값도 안 되면 없다. 영점을 잴 때는 위치 오프셋으로 핀
    /// 자리를 이 범위의 가운데에 맞춘다.
    pub fn zero_window(&self, clearance: f64, direction: Direction) -> Option<(f64, f64)> {
        zero_window(
            self.lower - self.pin,
            self.upper - self.pin,
            clearance,
            direction,
        )
    }
}

fn zero_window(lower: f64, upper: f64, clearance: f64, direction: Direction) -> Option<(f64, f64)> {
    // 영점에서 범위의 양 끝까지 [칸]. 방향이 같으면 서보 값 = 영점 + 칸이다.
    let below = (lower - clearance) / RAD_PER_STEP;
    let above = (upper + clearance) / RAD_PER_STEP;
    let (low, high) = match direction {
        Direction::Same => (-below, MAX_RAW - above),
        Direction::Reversed => (above, MAX_RAW + below),
    };
    (low <= high).then_some((low, high))
}

/// 서보 각도 한계(EEPROM 9, 11): 영점을 쟀으면 소프트 한계를 바깥쪽으로 반올림한 서보 값이고,
/// 재기 전에는 한 바퀴 전체다. 서보는 이 밖의 목표로 가지 않아서 컨트롤러 다음의 막이 된다.
pub(crate) fn angle_limits(lower: f64, upper: f64, calibration: Option<Calibration>) -> (i32, i32) {
    match calibration {
        Some(c) => {
            let (a, b) = (c.raw_at(lower), c.raw_at(upper));
            (a.min(b).floor() as i32, a.max(b).ceil() as i32)
        }
        None => (0, MAX_RAW as i32),
    }
}

/// 서보에 구울 EEPROM 값: 관절의 값, 모델의 값, 메모리 표의 초기값 순으로 찾는다. 위치 오프셋은 영점을 잴 때
/// 정한 값(재기 전에는 0)이고 각도 한계는 계산한 값이다. 어디에도 값이 없는 칸이 있으면 그 이름들을 돌려준다.
fn eeprom_target(
    model: &[(Register, i32)],
    joint: &[(Register, i32)],
    (min_raw, max_raw): (i32, i32),
    position_offset: i32,
) -> Result<Vec<(Register, i32)>, Vec<&'static str>> {
    let find = |values: &[(Register, i32)], register: Register| {
        values
            .iter()
            .find(|(known, _)| *known == register)
            .map(|&(_, value)| value)
    };
    let mut target = Vec::new();
    let mut missing = Vec::new();
    for &register in reg::ALL {
        let settable = register.area == Area::Eeprom && register.writable;
        if !settable || register == reg::ID || register == reg::BAUD_RATE {
            continue;
        }
        let value = if register == reg::POSITION_OFFSET {
            Some(position_offset)
        } else if register == reg::MIN_ANGLE_LIMIT {
            Some(min_raw)
        } else if register == reg::MAX_ANGLE_LIMIT {
            Some(max_raw)
        } else {
            find(joint, register)
                .or_else(|| find(model, register))
                .or_else(|| reg::table_initial(register))
        };
        match value {
            Some(value) => target.push((register, value)),
            None => missing.push(register.name),
        }
    }
    if missing.is_empty() {
        Ok(target)
    } else {
        Err(missing)
    }
}

/// `[... .registers]` 표: 레지스터 이름과 값이 맞는지 본다.
fn check_registers(
    context: &str,
    values: &BTreeMap<String, i64>,
) -> Result<Vec<(Register, i32)>, Vec<String>> {
    let mut checked = Vec::new();
    let mut problems = Vec::new();
    for (name, &value) in values {
        let Some(register) = reg::by_name(name) else {
            problems.push(format!("{context}: 모르는 레지스터다: {name}"));
            continue;
        };
        if register.area != Area::Eeprom || !register.writable {
            problems.push(format!("{context}: {name}은 쓸 수 있는 EEPROM 칸이 아니다"));
        } else if NOT_IN_FILE.contains(&register) {
            problems.push(format!(
                "{context}: {name}은 적지 않는다 (ID와 통신 속도는 바꾸지 않고, 위치 오프셋은 관절의 \
                 position_offset에, 각도 한계는 소프트 한계로 계산한다)"
            ));
        } else {
            match i32::try_from(value)
                .ok()
                .filter(|&value| register.encode(value).is_ok())
            {
                Some(value) => checked.push((register, value)),
                None => problems.push(format!("{context}: {name}에 담을 수 없는 값이다: {value}")),
            }
        }
    }
    if problems.is_empty() {
        Ok(checked)
    } else {
        Err(problems)
    }
}

fn model_names() -> String {
    let names: Vec<&str> = MODELS.iter().map(|(_, name)| *name).collect();
    names.join(", ")
}

impl Settings {
    /// 파일을 읽어 검사한다.
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("{}을 읽지 못했다: {e}", path.display()))?;
        Self::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// 글을 읽어 검사한다.
    pub fn parse(text: &str) -> Result<Self, String> {
        let file: SettingsFile = toml::from_str(text).map_err(|e| e.to_string())?;
        let clearance_deg = file.boundary_clearance_deg;
        if !(clearance_deg.is_finite() && clearance_deg >= 0.0) {
            return Err(format!(
                "boundary_clearance_deg는 0 이상이다: {clearance_deg}"
            ));
        }
        let clearance = clearance_deg.to_radians();
        let mut problems = Vec::new();
        let run_loop = match file.run_loop.check() {
            Ok(values) => Some(values),
            Err(found) => {
                problems.extend(found);
                None
            }
        };
        let kinematics = match file.kinematics.check() {
            Ok(kinematics) => Some(kinematics),
            Err(problem) => {
                problems.push(problem);
                None
            }
        };
        let jog = match &file.jog {
            None => JogSettings::default(),
            Some(jog) => jog.check(run_loop.as_ref()).unwrap_or_else(|found| {
                problems.extend(found);
                JogSettings::default()
            }),
        };

        let mut models: BTreeMap<&str, Vec<(Register, i32)>> = BTreeMap::new();
        for (name, model) in &file.models {
            if !MODELS.iter().any(|(_, known)| *known == name.as_str()) {
                problems.push(format!(
                    "models.{name}: 모르는 서보 모델이다 ({})",
                    model_names()
                ));
                continue;
            }
            match check_registers(&format!("models.{name}.registers"), &model.registers) {
                Ok(values) => {
                    models.insert(name.as_str(), values);
                }
                Err(found) => problems.extend(found),
            }
        }

        if file.joints.is_empty() {
            problems.push("관절이 하나도 없다".to_owned());
        }
        let mut joints = Vec::new();
        for (name, joint) in &file.joints {
            match joint.check(name, clearance, &models) {
                Ok(joint) => joints.push(joint),
                Err(found) => problems.extend(found),
            }
        }
        let gripper = match &file.gripper {
            None => None,
            Some(gripper) => match gripper.check(clearance, &models) {
                Ok(gripper) => Some(gripper),
                Err(found) => {
                    problems.extend(found);
                    None
                }
            },
        };
        if let Some(run_loop) = &run_loop {
            problems.extend(check_leads(run_loop, &joints));
        }
        let poses = check_poses(&file.poses, &joints).unwrap_or_else(|found| {
            problems.extend(found);
            BTreeMap::new()
        });
        let mut servo_poses = BTreeMap::new();
        for name in &file.servo_poses {
            match poses.get(name) {
                Some(q) => {
                    servo_poses.insert(name.clone(), *q);
                }
                None => problems.push(format!("servo_poses의 {name}: [poses]에 {name}_deg가 없다")),
            }
        }
        let collision = match &file.collision {
            None => None,
            Some(collision) => match collision.check(&poses) {
                Ok(collision) => Some(collision),
                Err(found) => {
                    problems.extend(found);
                    None
                }
            },
        };
        if !problems.is_empty() {
            return Err(format!(
                "고칠 것 {}가지\n- {}",
                problems.len(),
                problems.join("\n- ")
            ));
        }
        joints.sort_by_key(|joint| joint.id);
        Ok(Self {
            boundary_clearance: clearance,
            run_loop: run_loop.expect("문제가 없으면 읽었다"),
            kinematics: kinematics.expect("문제가 없으면 읽었다"),
            joints,
            gripper,
            poses,
            servo_poses,
            correction: Correction::none(),
            collision,
            jog,
        })
    }

    /// 설치 설정의 도구 끝점(기구학), 사람이 서는 쪽(조그), 안전 평면(부딪힘 검사)을 단다 (0044의 3). 로봇 설정만으로는
    /// 끝점이 플랜지이고, 사람은 책상 앞에 서고, 안전 평면이 없다. 부딪힘 검사(`[collision]`)가 없는 로봇 설정에는
    /// 평면을 달 곳이 없다.
    pub fn install(mut self, installation: &Installation) -> Self {
        self.kinematics = self.kinematics.with_tool(installation.tcp);
        self.jog.facing = installation.facing;
        if let Some(collision) = &mut self.collision {
            collision.planes = installation.planes.clone();
        }
        // 준비 자세는 이름 붙은 자세 `ready`로도 부른다 (0050의 4)
        if let Some(ready) = installation.ready {
            self.poses.insert(READY.to_owned(), ready);
        }
        self
    }

    /// 관절 각 보정을 단다 (0049의 5, 0044의 4): 축 기울기와 원점 비낌은 기구학에 달고, 서보 각으로 적은 자세는 실제
    /// 관절 각으로 바꿔 넣는다. 다시 불러도 파일의 서보 각에서 다시 셈한다.
    pub fn calibrate(mut self, correction: Correction) -> Result<Self, String> {
        self.kinematics = self
            .kinematics
            .with_tilts(correction.tilts())?
            .with_shifts(correction.shifts())?;
        let design = self.kinematics.design();
        for (name, servo) in &self.servo_poses {
            self.poses
                .insert(name.clone(), correction.actual(&design, servo, None));
        }
        self.correction = correction;
        Ok(self)
    }

    /// 로봇 설정과 설치 설정, 관절 각 보정(컨트롤러 파이에 깔린 것, 없으면 로봇 설정 옆의 처음 값)을 읽어 단다.
    pub fn load_installed(
        robot: &Path,
        installation: &Path,
    ) -> Result<(Self, Installation), String> {
        Self::load_calibrated(robot, installation, &correction::default_path(robot))
    }

    /// 로봇 설정과 설치 설정, 이 관절 각 보정을 읽어 단다. 보정 파일 이름이 `none`이면 보정 없이 단다.
    pub fn load_calibrated(
        robot: &Path,
        installation: &Path,
        calibration: &Path,
    ) -> Result<(Self, Installation), String> {
        let installation = Installation::load(installation)?;
        let correction = if calibration == Path::new(correction::NONE) {
            Correction::none()
        } else {
            Correction::load(calibration, &correction::masses_path(robot))?
        };
        let settings = Self::load(robot)?
            .install(&installation)
            .calibrate(correction)?;
        Ok((settings, installation))
    }

    /// 버팀 토크를 셈할 설계 기구학 (관절 각 보정, 축 기울기와 원점 비낌 없이).
    pub fn design(&self) -> Kinematics {
        self.kinematics.design()
    }

    /// 실제 관절 각 [rad]에서 서보가 읽을 각 (관절 각 보정을 뺀다. 보정이 없으면 그대로). 시뮬레이션 서버는 서보를
    /// 흉내 내므로 시작 자세를 이 각으로 준다.
    pub fn servo_angles(&self, q: &[f64; 6]) -> Result<[f64; 6], String> {
        self.correction.servo_for(&self.design(), q, None, None)
    }

    /// 이름 붙은 자세 [rad] (J1 ~ J6).
    pub fn pose(&self, name: &str) -> Option<&[f64; 6]> {
        self.poses.get(name)
    }

    /// 시뮬레이션 서보(horibot_sim)에 맞춘 로봇 설정과 바꾼 것의 알림 (실행 명령과 서비스의 `--sim`): 실물 서보에
    /// 맞춘 값 가운데 시뮬레이션에서 팔을 흔드는 것을 끈다.
    /// - 출발 밀어 주기: 시뮬레이션의 서보에는 정지 마찰이 없어, 마찰을 넘는 대신 팔을 그만큼 밀어 출렁이게 한다
    ///   (2026-11-29 시뮬레이션 조그).
    /// - 목표 앞당김: 실물 서보의 늦음(0.17 ~ 0.24 s, 0032)을 메우는 값인데 시뮬레이션의 서보는 거의 늦지 않아(감쇠
    ///   시간 0.02 s), 팔이 앞당긴 만큼 앞서 가 따라가기 기준을 넘는다 (J4 45°/s에 0.2 s면 8.1°, 2026-12-08).
    pub fn simulated(&self) -> (Self, Vec<&'static str>) {
        let mut out = self.clone();
        let mut notes = Vec::new();
        if out.run_loop.sag_breakaway > 0.0 {
            out.run_loop.sag_breakaway = 0.0;
            notes.push("시뮬레이션: 정지 마찰이 없어 출발 밀어 주기를 끈다");
        }
        let leads = out.run_loop.lead > 0.0
            || out.run_loop.lead_fast > 0.0
            || out
                .joints
                .iter()
                .any(|joint| joint.limits.lead_fast.is_some_and(|s| s > 0.0));
        if leads {
            out.run_loop.lead = 0.0;
            out.run_loop.lead_fast = 0.0;
            out.run_loop.lead_slow_speed = None;
            for joint in &mut out.joints {
                joint.limits.lead_fast = None;
            }
            notes.push("시뮬레이션: 서보가 거의 늦지 않아 목표 앞당김을 끈다");
        }
        (out, notes)
    }

    /// 관절마다 이동 한계를 바꾼 로봇 설정 (실행 명령의 시험 값, [`crate::trial`]): 관절마다 적은 값만 그 관절에 넣고,
    /// `lead_slow`(앞당김이 `lead_s`인 빠르기의 위 끝 [rad/s])가 있으면 실행 루프에 넣는다. 읽을 때와 같은 앞당김
    /// 검사를 한다 (0032의 관절마다 이동 한계).
    pub fn with_motion(
        &self,
        changes: &[(&str, JointLimits)],
        lead_slow: Option<f64>,
    ) -> Result<Self, String> {
        let mut out = self.clone();
        for (name, change) in changes {
            let joint = out
                .joints
                .iter_mut()
                .find(|joint| joint.name == *name)
                .ok_or_else(|| format!("로봇 설정에 {name}이 없다"))?;
            let limits = &mut joint.limits;
            limits.max_speed = change.max_speed.or(limits.max_speed);
            limits.max_acceleration = change.max_acceleration.or(limits.max_acceleration);
            limits.max_jerk = change.max_jerk.or(limits.max_jerk);
            limits.lead_fast = change.lead_fast.or(limits.lead_fast);
            limits.following_error = change.following_error.or(limits.following_error);
        }
        if lead_slow.is_some() {
            out.run_loop.lead_slow_speed = lead_slow;
        }
        let problems = check_leads(&out.run_loop, &out.joints);
        if problems.is_empty() {
            Ok(out)
        } else {
            Err(problems.join("\n"))
        }
    }

    /// 쉬는 자세에 앉았다고 보는 폭 [rad]: 앉는 닿음의 `rest_contact.within_deg`, 없으면 [`DEFAULT_SEAT_DEG`].
    /// 쉬러 가기가 토크를 끄기 전에, 식히기 단계가 토크를 끄고 식히기 전에 본다.
    pub fn seat_within(&self) -> f64 {
        self.collision
            .as_ref()
            .and_then(|c| c.rest_contact.as_ref())
            .map_or(DEFAULT_SEAT_DEG.to_radians(), |contact| contact.within)
    }

    pub fn joint(&self, name: &str) -> Option<&Joint> {
        self.joints.iter().find(|joint| joint.name == name)
    }

    /// 관절이나 그리퍼 서보를 이름으로 찾는다 (그리퍼는 [`GRIPPER_NAME`]). 영점과 값 적용이 쓴다.
    pub fn servo(&self, name: &str) -> Option<&Joint> {
        self.joint(name).or_else(|| {
            self.gripper
                .as_ref()
                .map(|gripper| &gripper.joint)
                .filter(|joint| joint.name == name)
        })
    }

    /// 사람이 볼 요약: 관절마다 한 줄.
    pub fn summary(&self) -> String {
        let mut lines = vec![format!(
            "0/4095 경계 여유: 소프트 한계 밖 {}",
            deg(self.boundary_clearance)
        )];
        let r = &self.run_loop;
        let sag = if r.sag_gain > 0.0 {
            let breakaway = if r.sag_breakaway > 0.0 {
                format!("출발 밀어 주기 {}/s", deg(r.sag_breakaway))
            } else {
                "출발 밀어 주기 꺼짐".to_owned()
            };
            format!(
                "이득 {}/s, 최대 {}, {breakaway}",
                r.sag_gain,
                deg(r.sag_max)
            )
        } else {
            "꺼짐".to_owned()
        };
        let lead = match r.lead_slow_speed {
            Some(slow) if r.lead_fast != r.lead => format!(
                "{} s ({}/s 아래) ~ {} s (관절의 속도 한계에서)",
                r.lead,
                deg(slow),
                r.lead_fast
            ),
            _ if r.lead > 0.0 => format!("{} s", r.lead),
            _ => "꺼짐".to_owned(),
        };
        lines.push(format!(
            "실행 루프: 속도 한계 {}/s, 가속 한계 {}/s², 저크 한계 {}/s³, 온도 알림 {}°C와 쉬기 {}°C, 전압 알림 {} V, 처짐 보정 {sag}, 목표 앞당김 {lead}",
            deg(r.max_speed),
            deg(r.max_acceleration),
            deg(r.max_jerk),
            r.temperature_warn,
            r.temperature_rest,
            r.voltage_warn
        ));
        for joint in &self.joints {
            let calibration = match joint.calibration {
                None => "영점과 방향을 아직 재지 않았다 (재기 전에는 움직이지 않는다)".to_owned(),
                Some(c) => {
                    let (a, b) = (c.raw_at(joint.lower), c.raw_at(joint.upper));
                    format!(
                        "핀 자리의 서보 값 {} (위치 오프셋 {}), 방향 {:+}, 소프트 한계의 서보 값 {}~{}",
                        c.zero_raw,
                        c.position_offset,
                        c.direction.number(),
                        a.min(b).round(),
                        a.max(b).round()
                    )
                }
            };
            let torque = joint.torque_limit.map_or_else(String::new, |limit| {
                format!("  토크 한도 {}%", f64::from(limit) / 10.0)
            });
            let motion = self.run_loop.motion(&joint.limits);
            let limits = if joint.limits.any() {
                format!(
                    "  이동 한계 {}/s·{}/s²·{}/s³, 빠를 때 앞당김 {} s, 따라가기 {}",
                    deg(motion.speed),
                    deg(motion.acceleration),
                    deg(motion.jerk),
                    motion.lead.fast,
                    deg(motion.following_error)
                )
            } else {
                String::new()
            };
            lines.push(format!(
                "{}  ID {}  {}  소프트 한계 {}~{}  영점 핀 {}  {calibration}{torque}{limits}",
                joint.name,
                joint.id,
                joint.model,
                deg(joint.lower),
                deg(joint.upper),
                deg(joint.pin)
            ));
        }
        if let Some(gripper) = &self.gripper {
            let zero = match gripper.joint.calibration {
                None => "닫은 자리를 아직 재지 않았다 (재기 전에는 움직이지 않는다)".to_owned(),
                Some(c) => format!(
                    "닫은 자리의 서보 값 {} (위치 오프셋 {}), 방향 {:+}",
                    c.zero_raw,
                    c.position_offset,
                    c.direction.number()
                ),
            };
            lines.push(format!(
                "그리퍼  ID {}  {}  열림 폭 0~{} mm  쥐는 힘 {}%  {zero}",
                gripper.joint.id,
                gripper.joint.model,
                gripper.max_width,
                f64::from(gripper.joint.torque_limit.unwrap_or_default()) / 10.0
            ));
        }
        let speeds: Vec<String> = self
            .jog
            .speeds
            .iter()
            .map(|[linear, rotation, joint]| {
                format!(
                    "{} mm/s·{}/s·관절 {}/s",
                    (linear * 1e4).round() / 10.0,
                    deg(*rotation),
                    deg(*joint)
                )
            })
            .collect();
        let steps: Vec<String> = self
            .jog
            .steps
            .iter()
            .map(|[linear, rotation, joint]| {
                format!(
                    "{} mm·{}·관절 {}",
                    (linear * 1e4).round() / 10.0,
                    deg(*rotation),
                    deg(*joint)
                )
            })
            .collect();
        lines.push(format!(
            "조그: 이동 빠르기 {}, 정밀 걸음 {}",
            speeds.join(" / "),
            steps.join(" / ")
        ));
        lines.join("\n") + "\n"
    }
}

/// 사람이 볼 각도: 소수 한 자리까지 (예: -30°, 12.5°).
fn deg(rad: f64) -> String {
    let degrees = (rad.to_degrees() * 10.0).round() / 10.0 + 0.0; // + 0.0: -0을 0으로
    format!("{degrees}°")
}

/// 파일 그대로의 모양. 읽은 뒤 검사해 [`Settings`]로 바꾼다.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SettingsFile {
    boundary_clearance_deg: f64,
    run_loop: LoopFile,
    #[serde(default)]
    models: BTreeMap<String, ModelFile>,
    joints: BTreeMap<String, JointFile>,
    gripper: Option<GripperFile>,
    kinematics: KinematicsFile,
    /// `<이름>_deg = [J1, …, J6]`
    #[serde(default)]
    poses: BTreeMap<String, [f64; 6]>,
    /// 서보 각으로 적은 자세의 이름 (0049의 5)
    #[serde(default)]
    servo_poses: Vec<String>,
    collision: Option<CollisionFile>,
    jog: Option<JogFile>,
}

/// 게임패드 조그 (0043). 사람이 서는 쪽은 설치 설정에 있다.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct JogFile {
    /// 이동의 단마다 [직선 mm/s, 돌림 °/s, 관절 °/s]
    speeds: [[f64; 3]; 3],
    /// 정밀의 단마다 한 걸음 [직선 mm, 돌림 °, 관절 °]
    steps: [[f64; 3]; 3],
}

impl JogFile {
    /// 수가 맞는지, 빠르기가 0보다 크고 실행 루프의 한계(손끝 속도, 손끝 돌림, 관절 속도) 안인지, 걸음이 0보다 크고
    /// [`JOG_STEP_CAPS`] 안인지 본다.
    fn check(&self, limits: Option<&LoopSettings>) -> Result<JogSettings, Vec<String>> {
        let mut problems = Vec::new();
        let names = ["직선", "돌림", "관절"];
        for (level, row) in self.steps.iter().enumerate() {
            for (k, (value, cap)) in row.iter().zip(JOG_STEP_CAPS).enumerate() {
                if !(value.is_finite() && *value > 0.0 && *value <= cap) {
                    problems.push(format!(
                        "jog.steps의 {}번째 단 {}은 0보다 크고 {cap} 이하다: {value}",
                        level + 1,
                        names[k]
                    ));
                }
            }
        }
        let speeds = self.speeds.map(jog_row);
        for (level, row) in speeds.iter().enumerate() {
            for (k, value) in row.iter().enumerate() {
                if !(value.is_finite() && *value > 0.0) {
                    problems.push(format!(
                        "jog.speeds의 {}번째 단 {}은 0보다 크다: {}",
                        level + 1,
                        names[k],
                        self.speeds[level][k]
                    ));
                }
            }
            if let Some(limits) = limits {
                let caps = [
                    limits.max_tool_speed,
                    limits.max_tool_rotation,
                    limits.max_speed,
                ];
                for (k, (value, cap)) in row.iter().zip(caps).enumerate() {
                    if *value > cap * (1.0 + 1e-9) {
                        problems.push(format!(
                            "jog.speeds의 {}번째 단 {}({})이 실행 루프의 한계보다 크다",
                            level + 1,
                            names[k],
                            self.speeds[level][k]
                        ));
                    }
                }
            }
        }
        if problems.is_empty() {
            Ok(JogSettings {
                facing: JogSettings::default().facing,
                speeds,
                steps: self.steps.map(jog_row),
            })
        } else {
            Err(problems)
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct CollisionFile {
    margin_mm: f64,
    rest_contact: Option<RestContactFile>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RestContactFile {
    /// 앉는 묶음 (형상 자료의 group)
    groups: Vec<String>,
    /// 받침: 형상 자료의 묶음이나 안전 평면의 이름
    on: String,
    to: String,
    within_deg: f64,
}

impl CollisionFile {
    fn check(&self, poses: &BTreeMap<String, [f64; 6]>) -> Result<CollisionSettings, Vec<String>> {
        let mut problems = Vec::new();
        // 여유는 측정한 헛경보(0041)와 이동 검사의 걸음(collision.rs의 창 30 mm) 안에서 받는다
        if !(self.margin_mm.is_finite() && self.margin_mm > 0.0 && self.margin_mm < 20.0) {
            problems.push(format!(
                "collision.margin_mm는 0보다 크고 20보다 작다: {}",
                self.margin_mm
            ));
        }
        let rest_contact = self.rest_contact.as_ref().map(|rest| {
            // 읽은 각의 어긋남(영점, 백래시)만 받는 폭이다. 넓으면 앉고 떠나는 길 밖의 닿음까지 봐준다
            if !(rest.within_deg.is_finite() && rest.within_deg > 0.0 && rest.within_deg <= 5.0) {
                problems.push(format!(
                    "collision.rest_contact.within_deg는 0보다 크고 5 이하다: {}",
                    rest.within_deg
                ));
            }
            for name in ["rest", rest.to.as_str()] {
                if !poses.contains_key(name) {
                    problems.push(format!(
                        "collision.rest_contact: 이름 붙은 자세에 {name}이 없다"
                    ));
                }
            }
            if rest.groups.is_empty() {
                problems.push("collision.rest_contact.groups가 비었다".to_owned());
            }
            RestContact {
                groups: rest.groups.clone(),
                on: rest.on.clone(),
                to: rest.to.clone(),
                within: rest.within_deg.to_radians(),
            }
        });
        if problems.is_empty() {
            Ok(CollisionSettings {
                margin_mm: self.margin_mm,
                planes: Vec::new(),
                rest_contact,
            })
        } else {
            Err(problems)
        }
    }
}

/// 빠르기에 따라 바뀌는 앞당김 (0032의 관절마다 이동 한계 3): 어느 관절이든 빠를 때의 값이 `lead_s`와 다르면
/// `run_loop.lead_slow_deg_s`가 있어야 하고, 그 관절의 속도 한계가 그보다 커야 한다 (아니면 빠를 때의 값을 쓰지
/// 않는다).
fn check_leads(run_loop: &LoopSettings, joints: &[Joint]) -> Vec<String> {
    let varying: Vec<(&str, JointMotion)> = joints
        .iter()
        .map(|joint| (joint.name, run_loop.motion(&joint.limits)))
        .filter(|(_, motion)| !motion.lead.is_constant())
        .collect();
    let Some(slow) = run_loop.lead_slow_speed else {
        if varying.is_empty() {
            return Vec::new();
        }
        let names: Vec<&str> = varying.iter().map(|(name, _)| *name).collect();
        return vec![format!(
            "{}: 빠를 때의 앞당김(lead_fast_s)이 lead_s와 다르면 run_loop.lead_slow_deg_s(그 아래는 lead_s)를 적는다",
            names.join(", ")
        )];
    };
    varying
        .iter()
        .filter(|(_, motion)| motion.speed <= slow)
        .map(|(name, motion)| {
            format!(
                "{name}: 속도 한계 {}/s가 run_loop.lead_slow_deg_s {}/s보다 커야 빠를 때의 앞당김을 쓴다",
                deg(motion.speed),
                deg(slow)
            )
        })
        .collect()
}

/// 이름 붙은 자세를 검사한다: 키는 `<이름>_deg`이고, 로봇 설정에 있는 관절의 각은 그 관절의 소프트 한계 안이다.
fn check_poses(
    file: &BTreeMap<String, [f64; 6]>,
    joints: &[Joint],
) -> Result<BTreeMap<String, [f64; 6]>, Vec<String>> {
    let mut problems = Vec::new();
    let mut poses = BTreeMap::new();
    for (key, degrees) in file {
        let Some(name) = key.strip_suffix("_deg").filter(|name| !name.is_empty()) else {
            problems.push(format!("poses.{key}: 자세의 키는 <이름>_deg다"));
            continue;
        };
        for (joint_name, &angle) in JOINT_NAMES.iter().zip(degrees) {
            if !angle.is_finite() {
                problems.push(format!("poses.{key}: {joint_name}가 수가 아니다"));
            } else if let Some(joint) = joints.iter().find(|joint| joint.name == *joint_name) {
                let radians = angle.to_radians();
                if radians < joint.lower - 1e-9 || radians > joint.upper + 1e-9 {
                    problems.push(format!(
                        "poses.{key}: {joint_name} {angle}°가 소프트 한계 {}~{} 밖이다",
                        deg(joint.lower),
                        deg(joint.upper)
                    ));
                }
            }
        }
        poses.insert(name.to_owned(), degrees.map(f64::to_radians));
    }
    if problems.is_empty() {
        Ok(poses)
    } else {
        Err(problems)
    }
}

/// 기구학: 영점 자세에서 관절마다 부모 좌표계의 원점 [mm]과 축, 플랜지의 위치 [mm]와 회전.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct KinematicsFile {
    origins_mm: [[f64; 3]; 6],
    axes: [[f64; 3]; 6],
    flange_position_mm: [f64; 3],
    flange_rotation: [[f64; 3]; 3],
}

impl KinematicsFile {
    fn check(&self) -> Result<Kinematics, String> {
        let meters = |v: [f64; 3]| v.map(|x| x * 1e-3);
        Kinematics::new(
            self.origins_mm.map(meters),
            self.axes,
            self.flange_rotation,
            meters(self.flange_position_mm),
        )
        .map_err(|e| format!("kinematics: {e}"))
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LoopFile {
    max_speed_deg_s: f64,
    start_tolerance_deg: f64,
    temperature_warn_c: f64,
    temperature_rest_c: f64,
    voltage_warn_v: f64,
    sag_gain_per_s: f64,
    sag_max_deg: f64,
    sag_breakaway_deg_s: f64,
    lead_s: f64,
    /// 목표 속도가 관절의 속도 한계일 때의 앞당김 (0032의 관절마다 이동 한계 3). 적지 않으면 `lead_s`
    lead_fast_s: Option<f64>,
    /// 앞당김이 `lead_s`인 가장 큰 목표 속도. 앞당김이 빠르기에 따라 바뀌면 적는다
    lead_slow_deg_s: Option<f64>,
    max_acceleration_deg_s2: f64,
    max_jerk_deg_s3: f64,
    max_tool_speed_mm_s: f64,
    max_tool_rotation_deg_s: f64,
    following_error_deg: f64,
    following_time_s: f64,
    load_limit_percent: f64,
    load_time_s: f64,
    torque_cap_percent: f64,
}

impl LoopFile {
    fn check(&self) -> Result<LoopSettings, Vec<String>> {
        let mut problems = Vec::new();
        let positive = [
            ("max_speed_deg_s", self.max_speed_deg_s),
            ("start_tolerance_deg", self.start_tolerance_deg),
            ("temperature_warn_c", self.temperature_warn_c),
            ("temperature_rest_c", self.temperature_rest_c),
            ("voltage_warn_v", self.voltage_warn_v),
            ("max_acceleration_deg_s2", self.max_acceleration_deg_s2),
            ("max_jerk_deg_s3", self.max_jerk_deg_s3),
            ("max_tool_speed_mm_s", self.max_tool_speed_mm_s),
            ("max_tool_rotation_deg_s", self.max_tool_rotation_deg_s),
            ("following_error_deg", self.following_error_deg),
            ("following_time_s", self.following_time_s),
            ("load_time_s", self.load_time_s),
        ];
        for (name, value) in positive {
            if !(value.is_finite() && value > 0.0) {
                problems.push(format!("run_loop.{name}는 0보다 크다: {value}"));
            }
        }
        for (name, value) in [
            ("load_limit_percent", self.load_limit_percent),
            ("torque_cap_percent", self.torque_cap_percent),
        ] {
            if !(value.is_finite() && value > 0.0 && value <= 100.0) {
                problems.push(format!("run_loop.{name}는 0보다 크고 100 이하다: {value}"));
            }
        }
        for (name, value) in [
            ("sag_gain_per_s", self.sag_gain_per_s),
            ("sag_max_deg", self.sag_max_deg),
        ] {
            if !(value.is_finite() && value >= 0.0) {
                problems.push(format!("run_loop.{name}는 0 이상이다: {value}"));
            }
        }
        if !(0.0..=MAX_LEAD_S).contains(&self.lead_s) {
            problems.push(format!(
                "run_loop.lead_s는 0 ~ {MAX_LEAD_S}다: {}",
                self.lead_s
            ));
        }
        if let Some(fast) = self.lead_fast_s
            && !(0.0..=MAX_LEAD_S).contains(&fast)
        {
            problems.push(format!("run_loop.lead_fast_s는 0 ~ {MAX_LEAD_S}다: {fast}"));
        }
        if let Some(slow) = self.lead_slow_deg_s
            && !(slow.is_finite() && slow > 0.0)
        {
            problems.push(format!("run_loop.lead_slow_deg_s는 0보다 크다: {slow}"));
        }
        if !(0.0..=MAX_SAG_BREAKAWAY_DEG_S).contains(&self.sag_breakaway_deg_s) {
            problems.push(format!(
                "run_loop.sag_breakaway_deg_s는 0 ~ {MAX_SAG_BREAKAWAY_DEG_S}다: {}",
                self.sag_breakaway_deg_s
            ));
        }
        if self.temperature_rest_c <= self.temperature_warn_c {
            problems.push(format!(
                "run_loop.temperature_rest_c({})는 temperature_warn_c({})보다 높다",
                self.temperature_rest_c, self.temperature_warn_c
            ));
        }
        if !problems.is_empty() {
            return Err(problems);
        }
        Ok(LoopSettings {
            max_speed: self.max_speed_deg_s.to_radians(),
            start_tolerance: self.start_tolerance_deg.to_radians(),
            temperature_warn: self.temperature_warn_c,
            temperature_rest: self.temperature_rest_c,
            voltage_warn: self.voltage_warn_v,
            sag_gain: self.sag_gain_per_s,
            sag_max: self.sag_max_deg.to_radians(),
            sag_breakaway: self.sag_breakaway_deg_s.to_radians(),
            lead: self.lead_s,
            lead_fast: self.lead_fast_s.unwrap_or(self.lead_s),
            lead_slow_speed: self.lead_slow_deg_s.map(f64::to_radians),
            max_acceleration: self.max_acceleration_deg_s2.to_radians(),
            max_jerk: self.max_jerk_deg_s3.to_radians(),
            max_tool_speed: self.max_tool_speed_mm_s * 1e-3,
            max_tool_rotation: self.max_tool_rotation_deg_s.to_radians(),
            following_error: self.following_error_deg.to_radians(),
            following_time: self.following_time_s,
            load_limit: self.load_limit_percent / 100.0,
            load_time: self.load_time_s,
            torque_cap: (self.torque_cap_percent * 10.0).round() as i32,
        })
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct GripperFile {
    id: u8,
    model: String,
    pinion_radius_mm: f64,
    max_width_mm: f64,
    force_percent: f64,
    hold_percent: Option<f64>,
    speed_mm_s: f64,
    grasp_tolerance_mm: f64,
    release_mm: f64,
    zero_raw: Option<u16>,
    direction: Option<i8>,
    position_offset: Option<i32>,
    #[serde(default)]
    registers: BTreeMap<String, i64>,
}

impl GripperFile {
    fn check(
        &self,
        clearance: f64,
        models: &BTreeMap<&str, Vec<(Register, i32)>>,
    ) -> Result<GripperSettings, Vec<String>> {
        let mut problems = Vec::new();
        for (key, value) in [
            ("pinion_radius_mm", self.pinion_radius_mm),
            ("max_width_mm", self.max_width_mm),
            ("speed_mm_s", self.speed_mm_s),
            ("grasp_tolerance_mm", self.grasp_tolerance_mm),
            ("release_mm", self.release_mm),
        ] {
            if !(value.is_finite() && value > 0.0) {
                problems.push(format!("gripper.{key}는 0보다 크다: {value}"));
            }
        }
        // 적지 않으면 낮추지 않는다
        let hold = self.hold_percent.unwrap_or(self.force_percent);
        if !(hold.is_finite() && hold > 0.0 && hold <= self.force_percent) {
            problems.push(format!(
                "gripper.hold_percent는 0보다 크고 force_percent {}보다 크지 않다: {hold}",
                self.force_percent
            ));
        }
        if !problems.is_empty() {
            return Err(problems);
        }
        // 서보는 관절처럼 검사한다: 각 0(손가락이 맞닿은 자리) ~ 다 벌린 각, 토크 한도는 쥐는 힘
        let open = self.max_width_mm / (2.0 * self.pinion_radius_mm);
        let servo = JointFile {
            id: self.id,
            model: self.model.clone(),
            soft_limits_deg: [0.0, open.to_degrees()],
            pin_deg: 0.0,
            zero_raw: self.zero_raw,
            direction: self.direction,
            position_offset: self.position_offset,
            torque_limit_percent: Some(self.force_percent),
            max_speed_deg_s: None,
            max_acceleration_deg_s2: None,
            max_jerk_deg_s3: None,
            lead_fast_s: None,
            following_error_deg: None,
            balance: None,
            registers: self.registers.clone(),
        };
        let rule = format!("{}~{} 가운데 하나", GRIPPER_IDS.start(), GRIPPER_IDS.end());
        let joint = servo.check_servo(GRIPPER_NAME, (GRIPPER_IDS, rule), clearance, models)?;
        // 쥔 채 버티는 힘이 과부하 기준에 닿으면 서보 보호가 걸려 힘이 빠진다 (0024)
        let overload = joint
            .eeprom
            .iter()
            .find(|(register, _)| *register == reg::OVERLOAD_TORQUE)
            .map(|&(_, value)| value);
        if let Some(overload) = overload
            && self.force_percent >= f64::from(overload)
        {
            return Err(vec![format!(
                "gripper: force_percent {}는 과부하 기준 {overload} %보다 낮아야 한다 \
                 (쥔 채 버티면 서보 보호가 걸린다)",
                self.force_percent
            )]);
        }
        Ok(GripperSettings {
            joint,
            pinion_radius: self.pinion_radius_mm,
            max_width: self.max_width_mm,
            speed: self.speed_mm_s,
            grasp_tolerance: self.grasp_tolerance_mm,
            release: self.release_mm,
            hold: (hold * 10.0).round() as i32,
        })
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ModelFile {
    #[serde(default)]
    registers: BTreeMap<String, i64>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct JointFile {
    id: u8,
    model: String,
    soft_limits_deg: [f64; 2],
    pin_deg: f64,
    zero_raw: Option<u16>,
    direction: Option<i8>,
    position_offset: Option<i32>,
    torque_limit_percent: Option<f64>,
    /// 이 관절의 이동 한계 (0032의 관절마다 이동 한계). 적지 않으면 `[run_loop]`의 값
    max_speed_deg_s: Option<f64>,
    max_acceleration_deg_s2: Option<f64>,
    max_jerk_deg_s3: Option<f64>,
    lead_fast_s: Option<f64>,
    following_error_deg: Option<f64>,
    balance: Option<BalanceFile>,
    #[serde(default)]
    registers: BTreeMap<String, i64>,
}

/// `[joints.<이름>.balance]` ([`Balance`])
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct BalanceFile {
    enter_nm: f64,
    leave_nm: f64,
    registers: BTreeMap<String, i64>,
}

impl BalanceFile {
    /// 토크의 차례와 게인의 범위(시험 값이 받는 범위, [`GAINS`])를 본다. `eeprom`은 그 서보에 구울 값이다.
    fn check(&self, name: &str, eeprom: &[(Register, i32)]) -> Result<Balance, Vec<String>> {
        let context = format!("joints.{name}.balance");
        let mut problems = Vec::new();
        if !(self.enter_nm.is_finite() && self.enter_nm > 0.0) {
            problems.push(format!(
                "{context}: enter_nm은 0보다 크다: {}",
                self.enter_nm
            ));
        }
        if !(self.leave_nm.is_finite() && self.leave_nm > self.enter_nm) {
            problems.push(format!(
                "{context}: leave_nm은 enter_nm보다 크다: {}",
                self.leave_nm
            ));
        }
        let (mut soft, mut normal) = (Vec::new(), Vec::new());
        for (key, &value) in &self.registers {
            let Some(&(register, low, high)) = GAINS.iter().find(|(r, _, _)| r.name == key) else {
                let known: Vec<&str> = GAINS.iter().map(|(r, _, _)| r.name).collect();
                problems.push(format!(
                    "{context}.registers: {key}은 받지 않는다 ({})",
                    known.join(", ")
                ));
                continue;
            };
            match i32::try_from(value) {
                Ok(value) if (low..=high).contains(&value) => soft.push((register, value)),
                _ => problems.push(format!(
                    "{context}.registers: {key}은 {low} ~ {high}다: {value}"
                )),
            }
            if let Some(&(_, burned)) = eeprom.iter().find(|(r, _)| *r == register) {
                normal.push((register, burned));
            }
        }
        if self.registers.is_empty() {
            problems.push(format!("{context}: registers에 바꿀 게인을 적는다"));
        } else if problems.is_empty() && soft == normal {
            problems.push(format!("{context}: registers가 구운 값과 같다"));
        }
        if problems.is_empty() {
            Ok(Balance {
                enter: self.enter_nm,
                leave: self.leave_nm,
                soft,
                normal,
            })
        } else {
            Err(problems)
        }
    }
}

impl JointFile {
    /// 적은 이동 한계를 검사한다 (0보다 큰 수, 앞당김은 0 ~ [`MAX_LEAD_S`]).
    fn check_limits(&self, name: &str, problems: &mut Vec<String>) -> JointLimits {
        let mut positive = |key: &str, value: Option<f64>, radians: bool| {
            value.and_then(|v| {
                if v.is_finite() && v > 0.0 {
                    Some(if radians { v.to_radians() } else { v })
                } else {
                    problems.push(format!("{name}: {key}는 0보다 크다: {v}"));
                    None
                }
            })
        };
        let max_speed = positive("max_speed_deg_s", self.max_speed_deg_s, true);
        let max_acceleration = positive(
            "max_acceleration_deg_s2",
            self.max_acceleration_deg_s2,
            true,
        );
        let max_jerk = positive("max_jerk_deg_s3", self.max_jerk_deg_s3, true);
        let following_error = positive("following_error_deg", self.following_error_deg, true);
        let lead_fast = self.lead_fast_s.and_then(|v| {
            if (0.0..=MAX_LEAD_S).contains(&v) {
                Some(v)
            } else {
                problems.push(format!("{name}: lead_fast_s는 0 ~ {MAX_LEAD_S}다: {v}"));
                None
            }
        });
        JointLimits {
            max_speed,
            max_acceleration,
            max_jerk,
            lead_fast,
            following_error,
        }
    }

    fn check(
        &self,
        name: &str,
        clearance: f64,
        models: &BTreeMap<&str, Vec<(Register, i32)>>,
    ) -> Result<Joint, Vec<String>> {
        let Some(index) = JOINT_NAMES.iter().position(|known| *known == name) else {
            return Err(vec![format!(
                "{name}: 모르는 관절이다 ({})",
                JOINT_NAMES.join(", ")
            )]);
        };
        let number = u8::try_from(index + 1).unwrap_or(u8::MAX);
        let rule = format!("관절 번호와 같은 {number}");
        self.check_servo(
            JOINT_NAMES[index],
            (number..=number, rule),
            clearance,
            models,
        )
    }

    /// 서보 하나의 설정을 검사한다 (관절과 그리퍼). `ids`는 받는 ID의 범위와 그 설명이다.
    fn check_servo(
        &self,
        name: &'static str,
        (ids, id_rule): (RangeInclusive<u8>, String),
        clearance: f64,
        models: &BTreeMap<&str, Vec<(Register, i32)>>,
    ) -> Result<Joint, Vec<String>> {
        let mut problems = Vec::new();

        if !ids.contains(&self.id) {
            problems.push(format!("{name}: id는 {id_rule}이다: {}", self.id));
        }

        let model = MODELS.iter().find(|(_, model)| *model == self.model);
        if model.is_none() {
            problems.push(format!(
                "{name}: 모르는 서보 모델이다: {} ({})",
                self.model,
                model_names()
            ));
        }

        let [lower_deg, upper_deg] = self.soft_limits_deg;
        let (lower, upper) = (lower_deg.to_radians(), upper_deg.to_radians());
        let ordered = lower_deg.is_finite() && upper_deg.is_finite() && lower_deg < upper_deg;
        let fits = ordered && zero_window(lower, upper, clearance, Direction::Same).is_some();
        if !ordered {
            problems.push(format!(
                "{name}: soft_limits_deg는 [아래, 위]이고 아래 < 위다: \
                 [{lower_deg}, {upper_deg}]"
            ));
        } else if !fits {
            problems.push(format!(
                "{name}: 소프트 한계 {}~{}에 양쪽 경계 여유 {}를 더하면 \
                 한 바퀴(360°)를 넘는다",
                deg(lower),
                deg(upper),
                deg(clearance)
            ));
        }
        let limits_ok = fits;
        let pin = self.pin_deg.to_radians();
        if ordered && !(lower_deg..=upper_deg).contains(&self.pin_deg) {
            problems.push(format!(
                "{name}: pin_deg(영점 핀을 꽂는 자리의 관절 각)는 소프트 한계 안이다: {}",
                self.pin_deg
            ));
        }

        let calibration = match (self.zero_raw, self.direction, self.position_offset) {
            (None, None, None) => None,
            (Some(zero_raw), Some(sign), Some(position_offset)) => {
                let direction = match sign {
                    1 => Some(Direction::Same),
                    -1 => Some(Direction::Reversed),
                    _ => {
                        problems.push(format!("{name}: direction은 1이나 -1이다: {sign}"));
                        None
                    }
                };
                let zero_ok = u32::from(zero_raw) < STEPS_PER_TURN;
                if !zero_ok {
                    problems.push(format!("{name}: zero_raw는 0~4095다: {zero_raw}"));
                }
                if reg::POSITION_OFFSET.encode(position_offset).is_err() {
                    problems.push(format!(
                        "{name}: position_offset에 담을 수 없는 값이다: {position_offset}"
                    ));
                }
                direction.map(|direction| {
                    (
                        Calibration {
                            pin,
                            zero_raw,
                            direction,
                            position_offset,
                        },
                        zero_ok,
                    )
                })
            }
            _ => {
                problems.push(format!(
                    "{name}: zero_raw, direction, position_offset는 같이 적는다 (셋 다 영점 핀으로 잴 때 정한다)"
                ));
                None
            }
        };
        // 영점과 경계: 한계와 영점 값이 제대로일 때만 본다 (아니면 위에서 이미 알렸다)
        if let Some((c, true)) = calibration
            && limits_ok
            && let Some((low, high)) = zero_window(lower - pin, upper - pin, clearance, c.direction)
            && !(low..=high).contains(&f64::from(c.zero_raw))
        {
            problems.push(format!(
                "{name}: 영점 {}, 방향 {:+}이면 서보 값의 0/4095 경계가 소프트 한계에서 {} 안에 든다. \
                 영점이 {}~{}여야 한다 (가운데 {}). 영점 핀을 꽂고 위치 오프셋으로 핀 자리를 가운데에 맞춰 \
                 영점을 다시 잰다 (0024의 영점)",
                c.zero_raw,
                c.direction.number(),
                deg(clearance),
                low.ceil(),
                high.floor(),
                ((low + high) / 2.0).round()
            ));
        }

        let torque_limit = match self.torque_limit_percent {
            None => None,
            Some(percent) if percent.is_finite() && percent > 0.0 && percent <= 100.0 => {
                Some((percent * 10.0).round() as i32)
            }
            Some(percent) => {
                problems.push(format!(
                    "{name}: torque_limit_percent는 0보다 크고 100 이하다: {percent}"
                ));
                None
            }
        };

        let limits = self.check_limits(name, &mut problems);

        let joint_values = check_registers(&format!("joints.{name}.registers"), &self.registers)
            .unwrap_or_else(|found| {
                problems.extend(found);
                Vec::new()
            });

        let Some(&(model_number, model)) = model else {
            return Err(problems);
        };
        if !problems.is_empty() {
            return Err(problems);
        }
        let calibration = calibration.map(|(c, _)| c);
        let model_values = models.get(model).map_or(&[][..], Vec::as_slice);
        let eeprom = eeprom_target(
            model_values,
            &joint_values,
            angle_limits(lower, upper, calibration),
            calibration.map_or(0, |c| c.position_offset),
        )
        .map_err(|missing| {
            vec![format!(
                "{name}: 메모리 표가 초기값을 비워 둔 칸은 [models.{model}.registers]에 적는다: {}",
                missing.join(", ")
            )]
        })?;
        let balance = match &self.balance {
            None => None,
            Some(file) => Some(file.check(name, &eeprom)?),
        };
        Ok(Joint {
            name,
            id: self.id,
            model,
            model_number,
            lower,
            upper,
            pin,
            calibration,
            torque_limit,
            limits,
            balance,
            eeprom,
        })
    }
}

/// 시험용 로봇 설정: 관절 하나 시험의 J3 (data/robot.toml과 같은 값). 끝에 키를 붙이면 j3에 들어간다.
#[cfg(test)]
pub(crate) const TEST_J3: &str = r#"
boundary_clearance_deg = 15

[run_loop]
max_speed_deg_s = 30
start_tolerance_deg = 0.5
temperature_warn_c = 50
temperature_rest_c = 55
voltage_warn_v = 11.0
sag_gain_per_s = 0
sag_max_deg = 3
sag_breakaway_deg_s = 0
lead_s = 0
max_acceleration_deg_s2 = 60
max_jerk_deg_s3 = 300
max_tool_speed_mm_s = 30
max_tool_rotation_deg_s = 20
following_error_deg = 10
following_time_s = 0.3
load_limit_percent = 95
load_time_s = 2.0
torque_cap_percent = 40

[kinematics]
origins_mm = [[0, 0, 0], [0, 0, 160], [0, 0, 220], [0, 0, 180], [0, 79.21, 0], [0, 0, 70.31]]
axes = [[0, 0, 1], [0, 1, 0], [0, 1, 0], [0, 1, 0], [0, 0, 1], [0, 1, 0]]
flange_position_mm = [0, 32.6, 0]
flange_rotation = [[0, 1, 0], [0, 0, 1], [1, 0, 0]]

[models.STS3250.registers]
response_delay = 0
max_voltage = 160
phase = 12
unload_condition = 45
led_alarm_condition = 45
p_gain = 32
d_gain = 32
min_starting_torque = 0
speed_p_gain = 10
speed_i_gain = 200
max_temperature = 80
min_voltage = 60
dead_zone_positive = 0
dead_zone_negative = 0
protection_current = 310
overcurrent_protection_time = 250

[joints.j3]
id = 3
model = "STS3250"
soft_limits_deg = [-30, 118]
pin_deg = 0
"#;

/// 시험용 그리퍼 (가짜 서보가 STS3250이라 같은 모델로 둔다)
#[cfg(test)]
pub(crate) const TEST_GRIPPER: &str = r#"
[gripper]
id = 11
model = "STS3250"
pinion_radius_mm = 12.5
max_width_mm = 60
force_percent = 15
hold_percent = 7
speed_mm_s = 20
grasp_tolerance_mm = 1.0
release_mm = 6
zero_raw = 2048
direction = 1
position_offset = 0
"#;

#[cfg(test)]
mod tests {
    use super::*;

    const J3: &str = TEST_J3;

    fn j3_with(lines: &str) -> String {
        format!("{J3}{lines}\n")
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    fn error(text: &str) -> String {
        Settings::parse(text).expect_err("읽히면 안 된다")
    }

    /// 균형 자세의 게인 (0042의 균형 자세의 떨림)
    const BALANCE: &str = "\n[joints.j3.balance]\nenter_nm = 0.12\nleave_nm = 0.15\n\
                           registers = { p_gain = 16, d_gain = 96 }";

    /// 균형 자세의 게인을 읽고, 되돌릴 값은 서보에 구울 값에서 온다. 적지 않으면 없다.
    #[test]
    fn reads_the_balance_gains() {
        let plain = Settings::parse(J3).unwrap();
        assert_eq!(plain.joint("j3").unwrap().balance, None);
        let settings = Settings::parse(&j3_with(BALANCE)).unwrap();
        let balance = settings.joint("j3").unwrap().balance.clone().unwrap();
        assert!(close(balance.enter, 0.12) && close(balance.leave, 0.15));
        let named = |values: &[(Register, i32)]| -> BTreeMap<&str, i32> {
            values.iter().map(|&(r, v)| (r.name, v)).collect()
        };
        assert_eq!(
            named(&balance.soft),
            BTreeMap::from([("p_gain", 16), ("d_gain", 96)])
        );
        assert_eq!(
            named(&balance.normal),
            BTreeMap::from([("p_gain", 32), ("d_gain", 32)])
        );
    }

    #[test]
    fn refuses_balance_gains_out_of_range() {
        let with = |old: &str, new: &str| error(&j3_with(&BALANCE.replace(old, new)));
        // 되돌리는 토크가 바꾸는 토크보다 커야 경계에서 오락가락하지 않는다
        assert!(with("leave_nm = 0.15", "leave_nm = 0.12").contains("leave_nm"));
        assert!(with("enter_nm = 0.12", "enter_nm = 0.0").contains("enter_nm"));
        assert!(with("p_gain = 16", "p_gain = 8").contains("p_gain"));
        assert!(with("d_gain = 96", "max_temperature = 70").contains("max_temperature"));
        assert!(with("p_gain = 16, d_gain = 96", "").contains("registers"));
        // 로봇 설정과 같은 값이면 바꿀 것이 없다
        assert!(with("p_gain = 16, d_gain = 96", "p_gain = 32").contains("같다"));
    }

    #[test]
    fn reads_a_joint_before_calibration() {
        let settings = Settings::parse(J3).unwrap();
        assert!(close(settings.boundary_clearance, 15f64.to_radians()));
        assert_eq!(settings.joints.len(), 1);
        let j3 = settings.joint("j3").unwrap();
        assert_eq!(
            (j3.name, j3.id, j3.model, j3.model_number),
            ("j3", 3, "STS3250", 2825)
        );
        assert!(close(j3.lower, (-30f64).to_radians()));
        assert!(close(j3.upper, 118f64.to_radians()));
        assert!(close(j3.pin, 0.0));
        assert_eq!(j3.torque_limit, None);
        let r = settings.run_loop;
        assert!(close(r.max_speed, 30f64.to_radians()) && close(r.sag_max, 3f64.to_radians()));
        assert_eq!(
            (r.temperature_warn, r.temperature_rest, r.sag_gain),
            (50.0, 55.0, 0.0)
        );
        assert_eq!(j3.calibration, None);
        assert!(settings.joint("j2").is_none());
    }

    #[test]
    fn calibration_converts_both_ways() {
        let settings = Settings::parse(&j3_with(
            "zero_raw = 1547\ndirection = 1\nposition_offset = 0",
        ))
        .unwrap();
        let c = settings.joint("j3").unwrap().calibration.unwrap();
        assert_eq!(c.direction, Direction::Same);
        assert!(close(c.raw_at(0.0), 1547.0));
        assert!(close(c.raw_at(90f64.to_radians()), 1547.0 + 1024.0));
        assert!(close(c.angle_at(1547.0 - 2048.0), -std::f64::consts::PI));

        let settings = Settings::parse(&j3_with(
            "zero_raw = 2548\ndirection = -1\nposition_offset = 0",
        ))
        .unwrap();
        let c = settings.joint("j3").unwrap().calibration.unwrap();
        assert_eq!(c.direction, Direction::Reversed);
        assert!(close(c.raw_at(90f64.to_radians()), 2548.0 - 1024.0));
        for raw in [0.0, 1000.0, 2548.0, 4095.0] {
            assert!(close(c.raw_at(c.angle_at(raw)), raw));
        }
    }

    #[test]
    fn zero_window_keeps_the_boundary_away() {
        // J3 -30°~118°, 여유 15° → -45°~133°가 0~4095 안에 들어야 한다 (한 칸 = 360/4096°)
        let settings = Settings::parse(J3).unwrap();
        let j3 = settings.joint("j3").unwrap();
        let steps = |degrees: f64| degrees * 4096.0 / 360.0;
        let (low, high) = j3
            .zero_window(settings.boundary_clearance, Direction::Same)
            .unwrap();
        assert!(close(low, steps(45.0)) && close(high, 4095.0 - steps(133.0)));
        let (low, high) = j3
            .zero_window(settings.boundary_clearance, Direction::Reversed)
            .unwrap();
        assert!(close(low, steps(133.0)) && close(high, 4095.0 - steps(45.0)));
        // 창의 양 끝(약 512~2581)은 되고, 한 칸 밖은 안 된다
        let (low, high) = j3
            .zero_window(settings.boundary_clearance, Direction::Same)
            .unwrap();
        let (first, last) = (low.ceil() as i32, high.floor() as i32);
        assert!(
            (511..=513).contains(&first) && last == 2581,
            "{first} {last}"
        );
        for zero in [first, last] {
            let text = j3_with(&format!(
                "zero_raw = {zero}\ndirection = 1\nposition_offset = 0"
            ));
            assert!(Settings::parse(&text).is_ok(), "{zero}");
        }
        for zero in [first - 1, last + 1] {
            let text = j3_with(&format!(
                "zero_raw = {zero}\ndirection = 1\nposition_offset = 0"
            ));
            assert!(Settings::parse(&text).is_err(), "{zero}");
        }
    }

    #[test]
    fn zero_near_the_boundary_is_refused_with_the_window() {
        let message = error(&j3_with(
            "zero_raw = 3000\ndirection = 1\nposition_offset = 0",
        ));
        assert!(message.contains("여야 한다 (가운데 1547)"), "{message}");
        let message = error(&j3_with(
            "zero_raw = 1000\ndirection = -1\nposition_offset = 0",
        ));
        assert!(message.contains("여야 한다 (가운데 2548)"), "{message}");
    }

    #[test]
    fn unknown_keys_are_refused() {
        // 단위를 빠뜨린 키, 틀린 이름, 모르는 위층 키
        for text in [
            J3.replace("soft_limits_deg", "soft_limits"),
            j3_with("zero = 1500"),
            format!("speed = 1\n{J3}"),
        ] {
            let message = error(&text);
            assert!(message.contains("unknown field"), "{message}");
        }
    }

    #[test]
    fn id_must_be_the_joint_number() {
        let message = error(&J3.replace("id = 3", "id = 4"));
        assert!(
            message.contains("id는 관절 번호와 같은 3이다: 4"),
            "{message}"
        );
    }

    #[test]
    fn model_and_joint_must_be_known() {
        let message = error(&J3.replace(r#"model = "STS3250""#, r#"model = "XL430""#));
        assert!(message.contains("모르는 서보 모델이다: XL430"), "{message}");
        let message = error(&J3.replace("joints.j3", "joints.j7"));
        assert!(message.contains("j7: 모르는 관절이다"), "{message}");
        let message = error(&J3.replace("[models.STS3250", "[models.XL430"));
        assert!(
            message.contains("models.XL430: 모르는 서보 모델이다"),
            "{message}"
        );
    }

    #[test]
    fn limits_must_be_ordered_and_leave_room_for_the_boundary() {
        for limits in ["[118, -30]", "[0, 0]", "[nan, 118]"] {
            let message = error(&J3.replace("[-30, 118]", limits));
            assert!(message.contains("아래 < 위"), "{limits}: {message}");
        }
        // 폭 331°에 여유 15° 둘을 더하면 361°
        let message = error(&J3.replace("[-30, 118]", "[-165, 166]"));
        assert!(message.contains("한 바퀴(360°)를 넘는다"), "{message}");
        assert!(Settings::parse(&J3.replace("[-30, 118]", "[-165, 164]")).is_ok());
    }

    #[test]
    fn zero_and_direction_come_together_and_in_range() {
        let message = error(&j3_with("zero_raw = 1500"));
        assert!(message.contains("같이 적는다"), "{message}");
        let message = error(&j3_with("direction = 1"));
        assert!(message.contains("같이 적는다"), "{message}");
        let message = error(&j3_with(
            "zero_raw = 1500\ndirection = 2\nposition_offset = 0",
        ));
        assert!(message.contains("direction은 1이나 -1이다: 2"), "{message}");
        let message = error(&j3_with(
            "zero_raw = 4096\ndirection = 1\nposition_offset = 0",
        ));
        assert!(message.contains("zero_raw는 0~4095다: 4096"), "{message}");
    }

    #[test]
    fn clearance_must_not_be_negative() {
        let message =
            error(&J3.replace("boundary_clearance_deg = 15", "boundary_clearance_deg = -1"));
        assert!(message.contains("0 이상"), "{message}");
    }

    #[test]
    fn every_problem_is_reported_at_once() {
        let text = J3
            .replace("id = 3", "id = 4")
            .replace(r#"model = "STS3250""#, r#"model = "XL430""#);
        let message = error(&(text + "zero_raw = 3000\ndirection = 1\nposition_offset = 0\n"));
        assert!(message.starts_with("고칠 것 3가지"), "{message}");
        assert!(message.contains("여야 한다 (가운데 1547)"), "{message}");
        let head = J3.split("[models").next().unwrap();
        let message = error(&format!("{head}[joints]\n"));
        assert!(message.contains("관절이 하나도 없다"), "{message}");
    }

    #[test]
    fn eeprom_target_takes_joint_then_model_then_table() {
        let settings = Settings::parse(&j3_with("\n[joints.j3.registers]\np_gain = 40")).unwrap();
        let eeprom = &settings.joint("j3").unwrap().eeprom;
        let value = |register: Register| {
            eeprom
                .iter()
                .find(|(known, _)| *known == register)
                .map(|&(_, value)| value)
        };
        assert_eq!(value(reg::P_GAIN), Some(40)); // 관절
        assert_eq!(value(reg::MAX_TEMPERATURE), Some(80)); // 모델
        assert_eq!(value(reg::MAX_TORQUE), Some(1000)); // 메모리 표
        assert_eq!(value(reg::POSITION_OFFSET), Some(0));
        assert_eq!(value(reg::MIN_ANGLE_LIMIT), Some(0)); // 영점을 재기 전에는 한 바퀴
        assert_eq!(value(reg::MAX_ANGLE_LIMIT), Some(4095));
        assert_eq!((value(reg::ID), value(reg::BAUD_RATE)), (None, None));
        let settable = reg::ALL
            .iter()
            .filter(|register| register.area == Area::Eeprom && register.writable)
            .count();
        assert_eq!(eeprom.len(), settable - 2);
    }

    #[test]
    fn angle_limits_follow_the_soft_limits_after_calibration() {
        let settings = Settings::parse(&j3_with(
            "zero_raw = 1547\ndirection = 1\nposition_offset = 0",
        ))
        .unwrap();
        let eeprom = &settings.joint("j3").unwrap().eeprom;
        // -30° → 1205.7, 118° → 2889.6을 바깥쪽으로
        assert!(eeprom.contains(&(reg::MIN_ANGLE_LIMIT, 1205)));
        assert!(eeprom.contains(&(reg::MAX_ANGLE_LIMIT, 2890)));
        let settings = Settings::parse(&j3_with(
            "zero_raw = 2548\ndirection = -1\nposition_offset = 0",
        ))
        .unwrap();
        let eeprom = &settings.joint("j3").unwrap().eeprom;
        // 118° → 2548 - 1342.6 = 1205.4, -30° → 2548 + 341.3 = 2889.3
        assert!(eeprom.contains(&(reg::MIN_ANGLE_LIMIT, 1205)));
        assert!(eeprom.contains(&(reg::MAX_ANGLE_LIMIT, 2890)));
    }

    #[test]
    fn position_offset_comes_with_the_zero() {
        let text = j3_with("zero_raw = 1547\ndirection = 1\nposition_offset = -300");
        let settings = Settings::parse(&text).unwrap();
        let eeprom = &settings.joint("j3").unwrap().eeprom;
        assert!(eeprom.contains(&(reg::POSITION_OFFSET, -300)));
        let message = error(&j3_with(
            "zero_raw = 1547\ndirection = 1\nposition_offset = 5000",
        ));
        assert!(
            message.contains("position_offset에 담을 수 없는 값이다: 5000"),
            "{message}"
        );
        let message = error(&j3_with("zero_raw = 1547\ndirection = 1"));
        assert!(message.contains("같이 적는다"), "{message}");
    }

    #[test]
    fn pin_angle_moves_the_zero() {
        // 핀을 관절 각 90°에서 꽂으면 핀 자리의 서보 값이 90°의 값이다
        let text = J3.replace("pin_deg = 0", "pin_deg = 90")
            + "zero_raw = 2571\ndirection = 1\nposition_offset = 0\n";
        let settings = Settings::parse(&text).unwrap();
        let j3 = settings.joint("j3").unwrap();
        let c = j3.calibration.unwrap();
        assert!(close(c.raw_at(90f64.to_radians()), 2571.0));
        assert!(close(c.raw_at(0.0), 2571.0 - 1024.0));
        assert!(close(c.angle_at(2571.0), 90f64.to_radians()));
        // 창의 가운데는 범위 가운데(44°)가 2047.5에 오는 핀 자리의 값이다: 2047.5 + 46° = 2570.9
        let (low, high) = j3
            .zero_window(settings.boundary_clearance, Direction::Same)
            .unwrap();
        assert_eq!(((low + high) / 2.0).round(), 2571.0);
        let message = error(&J3.replace("pin_deg = 0", "pin_deg = 120"));
        assert!(message.contains("pin_deg"), "{message}");
    }

    #[test]
    fn run_loop_values_are_checked() {
        let message = error(&J3.replace("temperature_rest_c = 55", "temperature_rest_c = 45"));
        assert!(
            message.contains("temperature_warn_c(50)보다 높다"),
            "{message}"
        );
        let message = error(&J3.replace("max_speed_deg_s = 30", "max_speed_deg_s = -1"));
        assert!(
            message.contains("max_speed_deg_s는 0보다 크다"),
            "{message}"
        );
        let message = error(&J3.replace("sag_gain_per_s = 0", "sag_gain_per_s = -1"));
        assert!(message.contains("sag_gain_per_s는 0 이상이다"), "{message}");
        // 목표 앞당김은 0 ~ 0.3초
        for bad in ["-0.1", "0.5"] {
            let message = error(&J3.replace("lead_s = 0", &format!("lead_s = {bad}")));
            assert!(message.contains("lead_s는 0 ~ 0.3다"), "{message}");
        }
        let settings = Settings::parse(&J3.replace("lead_s = 0", "lead_s = 0.1")).unwrap();
        assert_eq!(settings.run_loop.lead, 0.1);
    }

    #[test]
    fn kinematics_are_read_and_checked() {
        let settings = Settings::parse(J3).unwrap();
        let pose = settings.kinematics.forward(&[0.0; 6]);
        // 영점 자세(팔이 곧게 섬)의 플랜지: 옆으로 79.21 + 32.6, 위로 160 + 220 + 180 + 70.31 mm
        assert!(close(pose.position[1], 0.11181) && close(pose.position[2], 0.63031));
        assert!(close(settings.run_loop.max_jerk, 300f64.to_radians()));
        let message = error(&J3.replace("axes = [[0, 0, 1],", "axes = [[1, 0, 0],"));
        assert!(message.contains("kinematics: J1의 축"), "{message}");
        let message = error(&J3.replace("max_jerk_deg_s3 = 300", "max_jerk_deg_s3 = 0"));
        assert!(
            message.contains("max_jerk_deg_s3는 0보다 크다"),
            "{message}"
        );
    }

    #[test]
    fn poses_are_named_and_inside_the_soft_limits() {
        // 시험용 j3의 소프트 한계는 -30° ~ 118°다. 로봇 설정에 없는 관절(j1 등)의 각은 보지 않는다
        let settings =
            Settings::parse(&j3_with("[poses]\nrest_deg = [-55, 52, 100, 325, 0, 0]")).unwrap();
        let rest = settings.pose("rest").unwrap();
        assert!(close(rest[2], 100f64.to_radians()) && close(rest[3], 325f64.to_radians()));
        assert!(settings.pose("home").is_none());
        assert!(Settings::parse(J3).unwrap().poses.is_empty());
        let message = error(&j3_with(
            "[poses]\nrest = [0, 0, 0, 180, 0, 0]\nhome_deg = [0, 0, 150, 180, 0, 0]",
        ));
        assert!(message.contains("poses.rest: 자세의 키는"), "{message}");
        assert!(
            message.contains("poses.home_deg: j3 150°가 소프트 한계 -30°~118° 밖"),
            "{message}"
        );
    }

    #[test]
    fn torque_limit_is_a_percent() {
        let settings = Settings::parse(&j3_with("torque_limit_percent = 45")).unwrap();
        assert_eq!(settings.joint("j3").unwrap().torque_limit, Some(450));
        assert!(settings.summary().contains("토크 한도 45%"));
        let message = error(&j3_with("torque_limit_percent = 120"));
        assert!(message.contains("100 이하다: 120"), "{message}");
    }

    #[test]
    fn joint_limits_take_the_place_of_the_run_loop_values() {
        // 적지 않으면 실행 루프의 값이다
        let settings = Settings::parse(J3).unwrap();
        let (r, j3) = (settings.run_loop, settings.joint("j3").unwrap());
        assert!(!j3.limits.any());
        let base = r.motion(&j3.limits);
        assert_eq!(
            (
                base.speed,
                base.acceleration,
                base.jerk,
                base.following_error
            ),
            (
                r.max_speed,
                r.max_acceleration,
                r.max_jerk,
                r.following_error
            )
        );
        assert!(base.lead.is_constant() && r.human(&j3.limits) == base);
        // 관절에 적은 값이 그 관절의 값이고, 사람 쪽은 실행 루프의 값을 넘지 않는다
        let leads = J3.replace(
            "lead_s = 0",
            "lead_s = 0.1\nlead_fast_s = 0.2\nlead_slow_deg_s = 15",
        );
        let settings = Settings::parse(&format!(
            "{leads}max_speed_deg_s = 45\nmax_acceleration_deg_s2 = 90\nmax_jerk_deg_s3 = 450\n\
             lead_fast_s = 0.25\nfollowing_error_deg = 5\n"
        ))
        .unwrap();
        let (r, j3) = (settings.run_loop, settings.joint("j3").unwrap());
        let motion = r.motion(&j3.limits);
        assert!(close(motion.speed, 45f64.to_radians()));
        assert!(close(motion.acceleration, 90f64.to_radians()));
        assert!(close(motion.jerk, 450f64.to_radians()));
        assert!(close(motion.following_error, 5f64.to_radians()));
        // 앞당김: 15°/s 아래 0.1 s, 그 관절의 속도 한계 45°/s에서 0.25 s, 그 사이는 곧게
        assert_eq!(motion.lead.at(10f64.to_radians()), 0.1);
        assert!(close(motion.lead.at(30f64.to_radians()), 0.175));
        assert_eq!(motion.lead.at(-50f64.to_radians()), 0.25);
        let human = r.human(&j3.limits);
        assert!(close(human.speed, 30f64.to_radians()));
        assert!(close(human.acceleration, 60f64.to_radians()));
        assert!(close(human.jerk, 300f64.to_radians()));
        assert_eq!(human.lead, motion.lead);
        // 정지는 이동의 저크를 낮춰도 가속이 0.2초에 붙는다
        let soft = JointMotion {
            jerk: motion.acceleration / 0.34,
            ..motion
        };
        assert!(close(soft.stop_jerk(), motion.acceleration / 0.2));
        assert!(close(motion.stop_jerk(), motion.jerk));
        let summary = settings.summary();
        assert!(
            summary.contains("이동 한계 45°/s·90°/s²·450°/s³"),
            "{summary}"
        );
        assert!(
            summary.contains("목표 앞당김 0.1 s (15°/s 아래) ~ 0.2 s"),
            "{summary}"
        );
        // 틀린 값
        let message = error(&j3_with("max_speed_deg_s = 0\nlead_fast_s = 0.5"));
        assert!(
            message.contains("j3: max_speed_deg_s는 0보다 크다: 0"),
            "{message}"
        );
        assert!(
            message.contains("j3: lead_fast_s는 0 ~ 0.3다: 0.5"),
            "{message}"
        );
        // 빠를 때의 앞당김을 쓰면 그 아래의 빠르기를 적고, 관절의 속도 한계가 그보다 크다
        let message = error(&j3_with("lead_fast_s = 0.2"));
        assert!(
            message.contains("j3: 빠를 때의 앞당김(lead_fast_s)이 lead_s와 다르면"),
            "{message}"
        );
        let message = error(&J3.replace(
            "lead_s = 0",
            "lead_s = 0\nlead_fast_s = 0.2\nlead_slow_deg_s = 40",
        ));
        assert!(
            message.contains("j3: 속도 한계 30°/s가 run_loop.lead_slow_deg_s 40°/s보다 커야"),
            "{message}"
        );
    }

    #[test]
    fn gripper_is_read_as_a_servo_with_width() {
        let settings = Settings::parse(&format!("{J3}{TEST_GRIPPER}")).unwrap();
        let gripper = settings.gripper.unwrap();
        assert_eq!((gripper.joint.name, gripper.joint.id), ("gripper", 11));
        assert!(close(gripper.joint.upper, 60.0 / 25.0)); // 2.4 rad = 137.5°
        assert_eq!(gripper.joint.torque_limit, Some(150));
        assert!(Settings::parse(J3).unwrap().gripper.is_none());
        // 영점과 값 적용은 그리퍼도 관절처럼 이름으로 고른다
        let settings = Settings::parse(&format!("{J3}{TEST_GRIPPER}")).unwrap();
        assert_eq!(settings.servo(GRIPPER_NAME).map(|joint| joint.id), Some(11));
        assert_eq!(settings.servo("j3").map(|joint| joint.id), Some(3));
        assert!(settings.joint(GRIPPER_NAME).is_none());
        assert!(settings.servo("j6").is_none());
        assert!(Settings::parse(J3).unwrap().servo(GRIPPER_NAME).is_none());
        let message = error(&format!(
            "{J3}{}",
            TEST_GRIPPER.replace("id = 11", "id = 5")
        ));
        assert!(
            message.contains("gripper: id는 11~19 가운데 하나이다: 5"),
            "{message}"
        );
        // 쥐는 힘이 과부하 기준(메모리 표 80 %)에 닿으면 쥔 채 버티지 못한다
        let text = TEST_GRIPPER.replace("force_percent = 15", "force_percent = 80");
        let message = error(&format!("{J3}{text}"));
        assert!(message.contains("과부하 기준 80 %보다 낮아야"), "{message}");
        // 쥔 채 서 있을 때의 힘은 쥐는 힘보다 크지 않다. 적지 않으면 낮추지 않는다
        assert_eq!(gripper.hold, 70);
        let text = TEST_GRIPPER.replace("hold_percent = 7", "hold_percent = 16");
        let message = error(&format!("{J3}{text}"));
        assert!(
            message.contains("force_percent 15보다 크지 않다"),
            "{message}"
        );
        let text = TEST_GRIPPER.replace("hold_percent = 7\n", "");
        let settings = Settings::parse(&format!("{J3}{text}")).unwrap();
        assert_eq!(settings.gripper.unwrap().hold, 150);
    }

    #[test]
    fn cells_without_a_value_are_named() {
        let message = error(&J3.replace("p_gain = 32\n", ""));
        assert!(
            message.contains("[models.STS3250.registers]에 적는다: p_gain"),
            "{message}"
        );
    }

    #[test]
    fn register_values_are_checked() {
        for (line, expected) in [
            ("torque_limit = 500", "쓸 수 있는 EEPROM 칸이 아니다"),
            ("position_offset = 0", "적지 않는다"),
            ("goal = 1", "모르는 레지스터다: goal"),
            ("p_gain = 300", "담을 수 없는 값이다: 300"),
        ] {
            let message = error(&j3_with(&format!("\n[joints.j3.registers]\n{line}")));
            assert!(message.contains(expected), "{line}: {message}");
        }
    }

    #[test]
    fn summary_shows_each_joint() {
        let summary = Settings::parse(J3).unwrap().summary();
        assert!(summary.contains(
            "j3  ID 3  STS3250  소프트 한계 -30°~118°  영점 핀 0°  영점과 방향을 아직 재지 않았다"
        ));
        let settings = Settings::parse(&j3_with(
            "zero_raw = 1547\ndirection = 1\nposition_offset = 0",
        ))
        .unwrap();
        // -30° → 1547 - 341.3, 118° → 1547 + 1342.6
        assert!(settings.summary().contains(
            "핀 자리의 서보 값 1547 (위치 오프셋 0), 방향 +1, 소프트 한계의 서보 값 1206~2890"
        ));
    }

    #[test]
    fn the_installation_adds_the_tool_the_operator_side_and_the_planes() {
        let plain = Settings::parse(&format!("{J3}\n[collision]\nmargin_mm = 3\n")).unwrap();
        assert_eq!(plain.kinematics.tool(), [0.0; 3]);
        assert!(close(plain.jog.facing, std::f64::consts::PI));
        assert!(plain.collision.as_ref().unwrap().planes.is_empty());
        let installation = Installation::parse(
            &crate::installation::TEST_INSTALLATION.replace("facing_deg = 180", "facing_deg = 90"),
        )
        .unwrap();
        let installed = plain.install(&installation);
        assert!(close(installed.kinematics.tool()[2], 0.0904));
        assert!(close(installed.jog.facing, 90f64.to_radians()));
        let collision = installed.collision.unwrap();
        let names: Vec<&str> = collision.planes.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["책상", "벽"]);
        assert_eq!(collision.margin_mm, 3.0);
        // 설치 설정으로 옮긴 키는 로봇 설정에서 받지 않는다
        for moved in [
            "[tool]\ntcp_mm = [0, 0, 90.4]",
            "[collision]\nmargin_mm = 3\nplanes = []",
        ] {
            let message = error(&format!("{J3}\n{moved}\n"));
            assert!(message.contains("unknown field"), "{moved}: {message}");
        }
    }
}
