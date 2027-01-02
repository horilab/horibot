//! 게임패드 조그 (docs/decisions/0043-gamepad-jog.md): 게임패드의 지금 상태를 박자마다 조그 명령으로 바꾼다.
//!
//! 컨트롤러 라이브러리의 동작 층이다 (0023의 9). 실행 명령의 조그 단계가 박자마다 부르고, 펜던트 서버도 같은 것을
//! 쓴다 (0043의 6). 장치를 읽지 않고 상태([`PadState`])만 받아서 게임패드 없이 시험한다.
//!
//! - LT(데드맨)를 반 넘게 쥔 동안만 움직인다. 쥘 때 스틱이나 십자 키가 가운데가 아니면, 모두 가운데로 돌아올
//!   때까지 움직이지 않는다 (누르자마자 튀지 않게).
//! - 종류(관절, 직교), 기준(베이스, 도구), 모드(이동, 정밀)와 그 단(이동은 빠르기 느림·보통·빠름, 정밀은 걸음
//!   작게·중간·크게)은 스틱과 십자 키를 놓은 동안 바뀐다 (LT를 쥔 채로도). 바꾸면 바뀐 상태의 순번만큼 짧게 떨고,
//!   LT를 쥐고 미는 동안 누르면 받지 않고 길게 두 번 떤다. 처음은 관절, 베이스, 이동 느림, 정밀 작게다.
//! - 이동(연속 조그): 스틱은 가운데 [`DEAD_ZONE`]을 0으로 두고, 기운 만큼 제곱 곡선으로 빠르다 (조금 기울이면 아주
//!   느리다). 십자 키는 그 단 빠르기의 1/3로 일정하다.
//! - 정밀(걸음 조그): 스틱을 [`FLICK_ON`] 넘게 툭 밀거나 십자 키를 한 번 누를 때마다 그 단의 걸음만큼 가서 선다.
//!   밀고 있어도 한 걸음이고, 스틱을 [`FLICK_OFF`] 안으로 돌리거나 십자 키를 놓아야 다음 걸음을 받는다. 아주 느린
//!   연속 움직임에서 서보가 섰다 뛰어서(0042), 마지막 맞춤은 정한 만큼 가는 걸음으로 한다 (산업용 펜던트의 증분 이동).
//! - RT는 LT를 쥔 채 누를 때 그리퍼를 쥐거나 편다 (다 열려 있으면 쥐고, 아니면 다 연다).
//! - 홈 버튼은 LT를 쥔 채 누를 때만, +(조그 끝)는 LT를 뗀 채 누를 때만 받는다. A는 언제든 지금 자세를 남긴다.
//! - 팔이 쉬는 자리에 앉아 있으면 움직이는 키를 받지 않는다 (홈 버튼으로 일어난다).
//!
//! 직교 조그의 방향은 사람 기준이다: 베이스 기준이면 사람이 팔을 보는 방향(로봇 설정의 `[jog]`)에서 왼쪽·오른쪽,
//! 멀리·가까이, 위·아래이고, 도구 기준이면 도구의 축이다. 도구 기준의 축은 홈 자세(도구가 아래를 본다)에서 베이스
//! 기준과 같은 쪽이 되게 골랐다: 도구 y가 오른쪽, 도구 x가 멀리, 도구 -z(물러남)가 위다.

use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use horibot_servo::feetech::ServoBus;

use crate::check::Console;
use crate::collision::{Model, WINDOW_MM};
use crate::gamepad::{Buzz, PadState, button, button_names};
use crate::kinematics::{Kinematics, Mat3, wrap};
use crate::plan::{MotionLimits, Planner, Share};
use crate::runloop::{Grip, Mode, RunLoop};
use crate::settings::JogSettings;

/// LT(와 RT)를 이만큼 넘게 쥐면 쥔 것으로 본다 (0 ~ 1)
pub const DEADMAN: f64 = 0.5;
/// 스틱의 가운데 이만큼은 0이다: 스틱이 조금 쏠려 있어도 움직이지 않는다
pub const DEAD_ZONE: f64 = 0.15;
/// 십자 키는 그 단 빠르기의 이만큼이다
pub const DPAD_SHARE: f64 = 1.0 / 3.0;
/// 정밀 조그: 스틱을 이만큼 넘게 밀면 한 걸음이다
pub const FLICK_ON: f64 = 0.5;
/// 정밀 조그: 한 걸음 뒤 스틱이 이만큼 안으로 돌아와야 다음 걸음을 받는다 (가운데 근처에서 떨려도 두 번 가지 않게)
pub const FLICK_OFF: f64 = 0.25;
/// 정밀 조그의 한 걸음을 가는 빠르기: 실행 루프의 한계(속도, 가속, 저크)에 곱한다. 짧게 빨리 가서 서보가 섰다 뛰는
/// 아주 느린 빠르기를 거치지 않는다
pub const STEP_SPEED: f64 = 0.5;
/// 직교 조그의 한 걸음에서 한 관절이 이보다 크게 바뀌면 받지 않는다 [rad]: 특이 자세 가까이에서 IK의 갈래가 바뀐 것이다
const STEP_JUMP: f64 = 10.0 * std::f64::consts::PI / 180.0;
/// 그리퍼가 가장 큰 열림 폭에서 이만큼 안이면 열려 있다고 보고 RT로 쥔다 [mm] (아니면 RT는 다 연다)
const OPEN_WITHIN_MM: f64 = 2.0;
/// 조그 종류, 기준, 이동·정밀과 그 단을 바꾸는 버튼
const CHANGES: u32 = button::Y | button::X | button::MINUS | button::RB | button::LB;
/// 팔이 쉬는 자리에 앉은 채 게임패드로 민 것을 받지 않은 안내
const SEATED_PAD: &str = "팔이 쉬는 자리에 앉아 있다: 홈 버튼(LT를 쥔 채)으로 먼저 일어난다";
/// 팔이 쉬는 자리에 앉아 움직이는 입력을 받지 않은 까닭 (입력 장치의 이름을 쓰지 않는다, 0048의 3)
pub const SEATED_REASON: &str = "팔이 쉬는 자리에 앉아 있어 조그하지 않는다: 일어나기 먼저";
/// 관절 조그에서 키(스틱 ↑, →와 십자 키 ↑, →)가 미는 관절의 쪽 (J1 ~ J6). 홈 자세에서 팔의 움직임이 직교 조그의
/// 같은 키와 맞게 고른다 (0043): 왼 스틱 → J1은 도구 끝이 오른쪽, 오른 스틱 ↑ J3은 위, 십자 키 ↑ J4는 도구 끝이
/// 멀리, → J5는 도구 끝이 오른쪽, 오른 스틱 → J6은 위에서 볼 때 시계 방향. 왼 스틱 ↑ J2는 위팔을 든다 (도구 끝은
/// 위로, 사람 쪽으로): 직교 조그의 멀리와 맞추면 위팔이 사람 쪽으로 숙으며 도구가 내려가, 2026-11-29 시뮬레이션에서
/// 사용자가 위아래가 반대라고 했다. J2, J3은 +가 팔을 앞으로 숙이는 쪽이라 뒤집는다
pub const JOINT_SIGNS: [f64; 6] = [1.0, -1.0, -1.0, 1.0, -1.0, 1.0];

/// 조그 종류.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// 손끝을 곧게 옮기고 돌린다
    Cartesian,
    /// 관절마다
    Joint,
}

/// 직교 조그의 기준.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Frame {
    /// 사람이 선 자리에서 본 방향
    Base,
    /// 도구의 축
    Tool,
}

/// 빠르기의 단 (이동).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Speed {
    Slow,
    Normal,
    Fast,
}

/// 조그의 모드.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JogMode {
    /// 이동 (연속 조그): 미는 동안 빠르기 단대로 간다
    Move,
    /// 정밀 (걸음 조그): 툭 밀거나 십자 키를 한 번 누를 때마다 걸음 단만큼 가서 선다
    Step,
}

/// 걸음의 단 (정밀).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum StepSize {
    Small,
    Medium,
    Large,
}

impl JogMode {
    /// 손으로 알릴 순번 (이동 1, 정밀 2)
    fn number(self) -> u8 {
        match self {
            JogMode::Move => 1,
            JogMode::Step => 2,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            JogMode::Move => "이동",
            JogMode::Step => "정밀",
        }
    }
}

impl StepSize {
    /// 손으로 알릴 순번 (작게 1, 중간 2, 크게 3), 로봇 설정의 걸음 표의 줄
    pub fn index(self) -> usize {
        match self {
            StepSize::Small => 0,
            StepSize::Medium => 1,
            StepSize::Large => 2,
        }
    }

    fn up(self) -> Self {
        match self {
            StepSize::Small => StepSize::Medium,
            StepSize::Medium | StepSize::Large => StepSize::Large,
        }
    }

    fn down(self) -> Self {
        match self {
            StepSize::Large => StepSize::Medium,
            StepSize::Medium | StepSize::Small => StepSize::Small,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            StepSize::Small => "작게",
            StepSize::Medium => "중간",
            StepSize::Large => "크게",
        }
    }
}

impl Kind {
    /// 손으로 알릴 순번 (직교 1, 관절 2)
    fn number(self) -> u8 {
        match self {
            Kind::Cartesian => 1,
            Kind::Joint => 2,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Kind::Cartesian => "직교",
            Kind::Joint => "관절",
        }
    }
}

impl Frame {
    /// 손으로 알릴 순번 (베이스 1, 도구 2)
    fn number(self) -> u8 {
        match self {
            Frame::Base => 1,
            Frame::Tool => 2,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Frame::Base => "베이스",
            Frame::Tool => "도구",
        }
    }
}

impl Speed {
    /// 손으로 알릴 순번 (느림 1, 보통 2, 빠름 3), 로봇 설정의 빠르기 표의 줄
    pub fn index(self) -> usize {
        match self {
            Speed::Slow => 0,
            Speed::Normal => 1,
            Speed::Fast => 2,
        }
    }

    fn up(self) -> Self {
        match self {
            Speed::Slow => Speed::Normal,
            Speed::Normal | Speed::Fast => Speed::Fast,
        }
    }

    fn down(self) -> Self {
        match self {
            Speed::Fast => Speed::Normal,
            Speed::Normal | Speed::Slow => Speed::Slow,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Speed::Slow => "느림",
            Speed::Normal => "보통",
            Speed::Fast => "빠름",
        }
    }
}

/// 조그의 상태 (화면과 펜던트가 그대로 보인다, 0043의 6).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JogStatus {
    pub kind: Kind,
    pub frame: Frame,
    pub mode: JogMode,
    /// 이동의 빠르기 단
    pub speed: Speed,
    /// 정밀의 걸음 단
    pub step: StepSize,
}

impl JogStatus {
    /// 화면에 보일 한 줄 (예: "관절 조그, 이동 느림", "직교 조그 (도구 기준), 정밀 중간")
    pub fn describe(&self) -> String {
        let level = match self.mode {
            JogMode::Move => self.speed.name(),
            JogMode::Step => self.step.name(),
        };
        let mode = format!("{} {level}", self.mode.name());
        match self.kind {
            Kind::Joint => format!("관절 조그, {mode}"),
            Kind::Cartesian => format!("직교 조그 ({} 기준), {mode}", self.frame.name()),
        }
    }
}

/// 박자마다의 명령.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Command {
    /// 서 있는다 (LT를 놓았거나, 움직이는 키를 받지 않았다)
    Hold,
    /// 관절 속도 [rad/s] (J1 ~ J6)
    Joint([f64; 6]),
    /// 도구 끝점의 선속도 [m/s]와 각속도 [rad/s] (베이스 좌표계, [vx, vy, vz, wx, wy, wz])
    Tool([f64; 6]),
    /// 정밀 조그의 한 걸음: 관절마다 옮길 각 [rad] (J1 ~ J6)
    StepJoint([f64; 6]),
    /// 정밀 조그의 한 걸음: 도구 끝점을 옮길 거리 [m]와 끝점 둘레로 돌릴 회전 벡터 [rad] (베이스 좌표계)
    StepTool([f64; 6]),
    /// 홈 자세로 간다 (LT를 쥔 채 홈 버튼)
    Home,
    /// 조그를 끝낸다 (LT를 뗀 채 +)
    Finish,
}

/// 손으로 알릴 떨림.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Feel {
    /// 짧게 n번: 바뀐 상태의 순번
    Count(u8),
    /// 길게 두 번: 받지 않은 누름
    Refused,
}

/// 한 박자의 결과.
#[derive(Debug, Clone, PartialEq)]
pub struct Update {
    pub command: Command,
    pub feels: Vec<Feel>,
    /// A를 눌렀다: 지금 자세를 화면과 기록에 남긴다
    pub mark: bool,
    /// 받지 않은 까닭 (화면에 쓴다)
    pub refused: Option<&'static str>,
    /// LT를 쥔 채 RT를 눌렀다: 그리퍼를 쥐거나 편다
    pub grip: bool,
}

/// 게임패드 상태 → 조그 명령.
#[derive(Debug, Clone)]
pub struct PadJog {
    settings: JogSettings,
    status: JogStatus,
    /// 지난 박자에 LT를 쥐고 있었다
    held: bool,
    /// LT를 쥔 뒤 입력이 모두 가운데로 돌아왔다 (움직여도 된다)
    armed: bool,
    /// 지난 박자에 누르고 있던 버튼
    buttons: u32,
    /// 지난 박자에 RT를 쥐고 있었다
    rt: bool,
    /// 정밀 조그에서 한 걸음을 낸 입력 (왼 스틱 가로·세로, 오른 스틱 가로·세로, 십자 키 가로·세로): 돌아올 때까지
    /// 다시 걸음을 내지 않는다
    flicked: [bool; 6],
    /// 쉬는 자리에 앉은 채 민 것을 받지 않고 떨었다 (입력이 가운데로 돌아올 때까지 다시 떨지 않는다)
    refused_seated: bool,
}

impl PadJog {
    /// 처음 상태: 관절 조그, 베이스 기준, 이동 느림, 정밀 작게 (0043: 다시 잡으면 느림에서 시작한다).
    pub fn new(settings: JogSettings) -> Self {
        Self {
            settings,
            status: JogStatus {
                kind: Kind::Joint,
                frame: Frame::Base,
                mode: JogMode::Move,
                speed: Speed::Slow,
                step: StepSize::Small,
            },
            held: false,
            armed: false,
            buttons: 0,
            rt: false,
            flicked: [false; 6],
            refused_seated: false,
        }
    }

    pub fn status(&self) -> JogStatus {
        self.status
    }

    /// 게임패드가 다시 붙어 이어 갈 때: 지금 누르고 있는 버튼과 RT는 누름으로 보지 않고, LT는 다시 쥐어야(스틱
    /// 가운데) 움직인다. 종류, 기준, 모드와 단은 그대로다.
    pub fn forget(&mut self, pad: &PadState) {
        self.buttons = pad.buttons;
        self.rt = pad.rt > DEADMAN;
        self.held = false;
        self.armed = false;
        self.flicked = [false; 6];
        self.refused_seated = false;
    }

    /// 박자마다 부른다. `seated`는 팔이 쉬는 자리에 앉아 있는지, `tool`은 도구의 회전(베이스에서 본, 도구 기준의
    /// 축)이다.
    pub fn update(&mut self, pad: &PadState, seated: bool, tool: &Mat3) -> Update {
        let pressed = pad.buttons & !self.buttons;
        self.buttons = pad.buttons;
        let rt = pad.rt > DEADMAN;
        let rt_pressed = rt && !self.rt;
        self.rt = rt;
        let held = pad.lt > DEADMAN;
        let mut update = Update {
            command: Command::Hold,
            feels: Vec::new(),
            mark: pressed & button::A != 0,
            refused: None,
            grip: false,
        };
        fn refuse(update: &mut Update, why: &'static str) {
            update.feels.push(Feel::Refused);
            update.refused = Some(why);
        }
        if !held {
            self.held = false;
            self.armed = false;
            self.flicked = [false; 6];
            self.refused_seated = false;
            self.change(pressed, &mut update);
            if pressed & button::HOME != 0 {
                refuse(&mut update, "홈 자세로 가려면 LT를 쥔 채 홈 버튼을 누른다");
            }
            if rt_pressed {
                refuse(&mut update, "그리퍼는 LT를 쥔 채 RT로 쥐고 편다");
            }
            if pressed & button::PLUS != 0 {
                update.command = Command::Finish;
            }
            return update;
        }
        // LT를 쥔 동안: 바꾸기는 스틱과 십자 키를 놓았을 때만 받는다 (미는 동안 쪽이나 빠르기가 바뀌지 않게).
        // 처음에는 LT를 뗀 동안에만 받았는데, 2026-11-29 실물 조그에서 사용자가 쥔 물건을 정밀로 들다가 LT를 쥔 채
        // −와 RB를 여섯 번 눌러 모두 받지 않았다
        if pressed & CHANGES != 0 {
            if centered(pad) {
                self.change(pressed, &mut update);
            } else {
                refuse(
                    &mut update,
                    "조그 종류, 기준, 이동·정밀과 그 단은 스틱과 십자 키를 놓은 뒤 바꾼다",
                );
            }
        }
        if pressed & button::PLUS != 0 {
            refuse(&mut update, "조그를 끝내려면 LT를 뗀 뒤 +를 누른다");
        }
        update.grip = rt_pressed;
        if pressed & button::HOME != 0 {
            update.command = Command::Home;
            return update;
        }
        let centered = centered(pad);
        if !self.held {
            self.held = true;
            self.armed = centered;
        } else if !self.armed && centered {
            self.armed = true;
        }
        if !self.armed {
            return update;
        }
        if seated {
            if centered {
                self.refused_seated = false;
            } else if !self.refused_seated {
                self.refused_seated = true;
                refuse(&mut update, SEATED_PAD);
            }
            return update;
        }
        update.command = match self.status.mode {
            JogMode::Move => self.command(pad, tool),
            JogMode::Step => self.step(pad, tool),
        };
        update
    }

    /// Y(관절 ↔ 직교), X(베이스 ↔ 도구), −(이동 ↔ 정밀), RB·LB(지금 모드의 단: 이동은 빠르기, 정밀은 걸음)를
    /// 바꾸고 바뀐 상태의 순번만큼 떨 것을 더한다.
    fn change(&mut self, pressed: u32, update: &mut Update) {
        let status = &mut self.status;
        if pressed & button::Y != 0 {
            status.kind = match status.kind {
                Kind::Cartesian => Kind::Joint,
                Kind::Joint => Kind::Cartesian,
            };
            update.feels.push(Feel::Count(status.kind.number()));
        }
        if pressed & button::X != 0 {
            status.frame = match status.frame {
                Frame::Base => Frame::Tool,
                Frame::Tool => Frame::Base,
            };
            update.feels.push(Feel::Count(status.frame.number()));
        }
        if pressed & button::MINUS != 0 {
            status.mode = match status.mode {
                JogMode::Move => JogMode::Step,
                JogMode::Step => JogMode::Move,
            };
            update.feels.push(Feel::Count(status.mode.number()));
        }
        if pressed & button::RB != 0 {
            match status.mode {
                JogMode::Move => status.speed = status.speed.up(),
                JogMode::Step => status.step = status.step.up(),
            }
        }
        if pressed & button::LB != 0 {
            match status.mode {
                JogMode::Move => status.speed = status.speed.down(),
                JogMode::Step => status.step = status.step.down(),
            }
        }
        if pressed & (button::RB | button::LB) != 0 {
            let index = match status.mode {
                JogMode::Move => status.speed.index(),
                JogMode::Step => status.step.index(),
            };
            update
                .feels
                .push(Feel::Count(u8::try_from(index + 1).unwrap_or(1)));
        }
    }

    /// 스틱과 십자 키 → 관절 속도나 도구 끝점 속도 (이동).
    fn command(&self, pad: &PadState, tool: &Mat3) -> Command {
        let [linear, rotation, joint] = self.settings.speeds[self.status.speed.index()];
        let keys = [
            shape(pad.left[0]),
            shape(pad.left[1]),
            shape(pad.right[0]),
            shape(pad.right[1]),
            f64::from(pad.dpad[0]) * DPAD_SHARE,
            f64::from(pad.dpad[1]) * DPAD_SHARE,
        ];
        match self.status.kind {
            Kind::Joint => Command::Joint(joint_keys(&keys, joint)),
            Kind::Cartesian => Command::Tool(self.tool_keys(&keys, tool, linear, rotation)),
        }
    }

    /// 정밀: 이번 박자에 툭 민 입력(스틱이 [`FLICK_ON`]을 넘음, 십자 키를 누름)마다 그 쪽으로 한 걸음. 한 걸음을 낸
    /// 입력은 스틱이 [`FLICK_OFF`] 안으로 돌아오거나 십자 키를 놓아야 다시 걸음을 낸다. 민 것이 없으면 서 있는다.
    fn step(&mut self, pad: &PadState, tool: &Mat3) -> Command {
        let values = [
            pad.left[0],
            pad.left[1],
            pad.right[0],
            pad.right[1],
            f64::from(pad.dpad[0]),
            f64::from(pad.dpad[1]),
        ];
        let mut keys = [0.0; 6];
        for (k, value) in values.iter().enumerate() {
            if self.flicked[k] {
                self.flicked[k] = value.abs() > FLICK_OFF;
            } else if value.abs() >= FLICK_ON {
                self.flicked[k] = true;
                keys[k] = value.signum();
            }
        }
        if keys == [0.0; 6] {
            return Command::Hold;
        }
        let [linear, rotation, joint] = self.settings.steps[self.status.step.index()];
        match self.status.kind {
            Kind::Joint => Command::StepJoint(joint_keys(&keys, joint)),
            Kind::Cartesian => Command::StepTool(self.tool_keys(&keys, tool, linear, rotation)),
        }
    }

    /// 입력 [왼 가로, 왼 세로, 오른 가로, 오른 세로, 십자 가로, 십자 세로] → 도구 끝점의 [선, 돌림] (베이스 좌표계):
    /// 선은 `linear`, 돌림은 `rotation`을 곱한다. 이동에서는 속도, 정밀에서는 한 걸음이다.
    fn tool_keys(&self, keys: &[f64; 6], tool: &Mat3, linear: f64, rotation: f64) -> [f64; 6] {
        let [lx, ly, rx, ry, dx, dy] = *keys;
        let (right, forward, up) = frame_axes(self.status.frame, self.settings.facing, tool);
        let mut out = [0.0; 6];
        for k in 0..3 {
            // 왼 스틱: 오른쪽·왼쪽, 멀리·가까이. 오른 스틱 세로: 위·아래
            out[k] = (lx * right[k] + ly * forward[k] + ry * up[k]) * linear;
            // 오른 스틱 가로: 끝점을 둔 채 수직축 둘레로 (오른쪽으로 밀면 위에서 볼 때 시계 방향).
            // 십자 키 세로: 앞뒤로 기울이기 (위를 누르면 도구 끝이 멀리), 가로: 좌우로 기울이기 (오른쪽을
            // 누르면 도구 끝이 오른쪽)
            out[k + 3] = (-rx * up[k] + dy * right[k] - dx * forward[k]) * rotation;
        }
        out
    }
}

/// 직교 조그의 사람 기준 축 (베이스 좌표계의 단위 벡터): 오른쪽, 멀리, 위. 베이스 기준은 사람이 팔을 보는 방향
/// `facing` [rad]에서([`base_axes`]), 도구 기준은 도구의 축에서 고른다([`tool_axes`]).
fn frame_axes(frame: Frame, facing: f64, tool: &Mat3) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let [right, forward, up] = match frame {
        Frame::Base => base_axes(facing),
        Frame::Tool => tool_axes(tool),
    };
    (right, forward, up)
}

/// 베이스 기준의 쪽 [오른쪽, 멀리, 위]: 사람이 팔을 보는 방향 `facing` [rad]에서 (인사의 `jog_base_axes`, 3D의
/// 조그 화살표).
pub fn base_axes(facing: f64) -> [[f64; 3]; 3] {
    let (s, c) = facing.sin_cos();
    [[s, -c, 0.0], [c, s, 0.0], [0.0, 0.0, 1.0]]
}

/// 도구 기준의 쪽 [오른쪽, 멀리, 위]: 도구 y가 오른쪽, x가 멀리, -z가 위 (상태의 조그 `tool_axes`).
pub fn tool_axes(tool: &Mat3) -> [[f64; 3]; 3] {
    let column = |k: usize| [tool[0][k], tool[1][k], tool[2][k]];
    let z = column(2);
    [column(1), column(0), [-z[0], -z[1], -z[2]]]
}

/// API 조그의 축 → 조그 명령 (0048의 8). 관절 조그의 축은 J1 ~ J6 (+는 관절의 + 쪽)이고, 직교 조그의 축은
/// 오른쪽·멀리·위로 옮기기와 그 세 축 둘레로 돌리기(오른손 법칙)다 (쪽은 [`frame_axes`]). `size`는 지금 단의 [선,
/// 돌림, 관절] 값이다: 이동이면 빠르기 [m/s, rad/s, rad/s], 정밀(`step`)이면 한 걸음 [m, rad, rad]이다.
pub fn api_command(
    status: &JogStatus,
    axes: &[f64; 6],
    size: [f64; 3],
    facing: f64,
    tool: &Mat3,
    step: bool,
) -> Command {
    let [linear, rotation, joint] = size;
    match status.kind {
        Kind::Joint => {
            let v = axes.map(|a| a * joint);
            if step {
                Command::StepJoint(v)
            } else {
                Command::Joint(v)
            }
        }
        Kind::Cartesian => {
            let (right, forward, up) = frame_axes(status.frame, facing, tool);
            let mut out = [0.0; 6];
            for k in 0..3 {
                out[k] = (axes[0] * right[k] + axes[1] * forward[k] + axes[2] * up[k]) * linear;
                out[k + 3] =
                    (axes[3] * right[k] + axes[4] * forward[k] + axes[5] * up[k]) * rotation;
            }
            if step {
                Command::StepTool(out)
            } else {
                Command::Tool(out)
            }
        }
    }
}

/// 입력 [왼 가로, 왼 세로, 오른 가로, 오른 세로, 십자 가로, 십자 세로] → 관절마다 `size`를 곱한 값: 왼 스틱 가로 J1,
/// 세로 J2, 오른 스틱 세로 J3, 가로 J6, 십자 키 세로 J4, 가로 J5 (0043). 쪽은 [`JOINT_SIGNS`]다.
fn joint_keys(keys: &[f64; 6], size: f64) -> [f64; 6] {
    let [lx, ly, rx, ry, dx, dy] = *keys;
    let order = [lx, ly, ry, dy, dx, rx];
    std::array::from_fn(|k| order[k] * JOINT_SIGNS[k] * size)
}

// ===== 조그 중 부딪힘 막기 (0043의 5, 0041) =====

/// 멈추는 길에 더하는 반응 시간 [s]: 지킴이가 한 번 보는 사이(약 50 ms)와 실행 루프가 감속을 시작하기까지
pub const REACTION_S: f64 = 0.15;
/// 멈추는 길 위에서 볼 자세 수
const STOP_SAMPLES: usize = 6;
/// 다가갈 때 가장 느린 몫 (여유에 닿기 바로 앞)
pub const SLOWEST: f64 = 0.1;
/// 다가가는지 볼 앞날 [s]
const LOOK_AHEAD_S: f64 = 0.1;
/// 이만큼 [mm] 넘게 가까워지면 다가가는 것으로 본다
const APPROACH_MM: f32 = 0.01;
/// 팔 자기 부품끼리는 이 거리 [mm] 안에서만 다가감을 본다 (느리게 하고 톡톡 떤다). 손목과 팔꿈치의 이웃 부품은
/// 홈 자세에서 이미 10 ~ 15 mm다 (아래팔 ↔ 손목 2 몸통 10 mm, 손목 1 ↔ 플랜지 원판 11 mm, 손목 1 ↔ 그리퍼 몸통
/// 15 mm): 30 mm 창으로 보니 2026-11-29 시뮬레이션 조그에서 손목과 팔꿈치를 조금만 움직여도 느려지며 267번
/// 떨었다. 책상, 벽, 베이스 쪽(밖의 것)은 [`approach_window`]다. 서는 검사(여유)는 모든 짝이 같다
pub const SELF_WINDOW_MM: f32 = 8.0;
/// 책상, 벽, 베이스 쪽 창 [`WINDOW_MM`](30 mm)을 맞춘 도구 끝 빠르기 [m/s] (0043의 처음 빠름 30 mm/s)
const WINDOW_SPEED: f64 = 0.03;

/// 책상, 벽, 베이스 쪽에 다가갈 때 느려지기 시작하는 창 [mm]: 도구 끝 빠르기에 비례해 넓히고(끝 30 mm/s에서 30 mm),
/// [`WINDOW_MM`]보다 좁히지 않는다. 빠르면 서는 길(반응 시간과 감속)이 길어, 같은 창이면 느려지기 전에 선다
/// (2026-11-29 시뮬레이션: 60 mm/s로 책상 쪽으로 밀면 30 mm 창에서 톡 한 번 뒤 섰다).
pub fn approach_window(kinematics: &Kinematics, q: &[f64; 6], qd: &[f64; 6]) -> f32 {
    let speed = kinematics.tool_speed(q, qd);
    ((f64::from(WINDOW_MM) * speed / WINDOW_SPEED) as f32).max(WINDOW_MM)
}

/// 지킴이가 본 것.
#[derive(Debug, Clone, PartialEq)]
pub struct Watch {
    /// 어느 맡김에 대한 답인지 ([`Guard::watch`]가 돌려준 차례)
    pub seq: u64,
    /// 이대로 가면 여유 안에 든다: 세운다. 그 짝
    pub stop: Option<String>,
    /// 조그 속도에 곱할 몫 (다가가는 중이고 창 안이면 1보다 작다)
    pub scale: f64,
    /// 지금 자세에서 가장 가까운 거리 [mm] (창 밖이면 창)
    pub distance: f32,
    pub approaching: bool,
    /// 조그 칸에 보일 가장 가까운 짝: 느려지기 시작하는 창 안에 든 것 (팔 자기 부품끼리는 [`SELF_WINDOW_MM`] 안)
    pub near: Option<Near>,
}

/// 조그 칸에 보일 가장 가까운 짝 (0048의 4: "그리퍼 ↔ 책상 24 mm").
#[derive(Debug, Clone, PartialEq)]
pub struct Near {
    /// 팔의 부품 이름
    pub part: String,
    /// 짝: 다른 부품 이름이나 안전 평면 이름
    pub other: String,
    /// [mm]
    pub distance: f32,
    /// 조그 속도에 곱하는 몫 ([`Watch::scale`])
    pub scale: f64,
    /// 가장 가까운 두 점 (베이스 좌표계 [mm]): 팔의 부품 쪽, 짝 쪽. 겹쳤으면 없다 (3D가 잇는다, 0048의 5)
    pub points: Option<[[f32; 3]; 2]>,
}

/// 지금 자세 `q`에서 관절 속도 `qd`로 반응 시간만큼 더 가고 가속 한계로 서는 길 위의 자세들이 여유 안에 드는지,
/// 창 `window` [mm] 안에서 다가가는지 본다 (창은 [`approach_window`]). 이미 여유 안에 있으면(예: 서고 난 자리)
/// 멀어지는 쪽은 받는다.
///
/// 다가가는지는 짝마다 본다: 가장 가까운 짝 하나만 보면, 움직여도 거리가 그대로인 짝(예: 손목 안의 두 부품,
/// 11 mm)이 다가오는 책상을 가린다 (2026-11-29 시뮬레이션 시험에서 느려지지 않고 바로 섰다). 팔 자기 부품끼리는
/// [`SELF_WINDOW_MM`] 안에서만 본다. 느리게 하는 몫은 다가가는 짝마다 (지금 거리 - 여유) / (그 짝의 창 - 여유)이고,
/// 그 가운데 가장 작은 것이다.
pub fn assess(
    model: &Model,
    q: &[f64; 6],
    qd: &[f64; 6],
    acceleration: &[f64; 6],
    window: f32,
    seq: u64,
) -> Watch {
    let window = window.max(WINDOW_MM);
    let now = model.all_within(q, window);
    let nearest = now.iter().map(|(_, d)| *d).fold(window, f32::min);
    // 보일 짝은 느려지는 짝과 같은 창으로 고른다: 늘 10 ~ 15 mm인 손목 안의 짝이 책상을 가리지 않게
    let near = now
        .iter()
        .filter(|(contact, d)| {
            *d < if model.is_self(contact) {
                SELF_WINDOW_MM
            } else {
                window
            }
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(contact, d)| {
            let (part, other) = model.pair_names(contact);
            Near {
                part,
                other,
                distance: *d,
                scale: 1.0,
                points: model
                    .closest_points(q, contact, *d + 1.0)
                    .map(|points| points.map(|p| [p.x, p.y, p.z])),
            }
        });
    let mut watch = Watch {
        seq,
        stop: None,
        scale: 1.0,
        distance: nearest,
        approaching: false,
        near,
    };
    if qd.iter().all(|v| *v == 0.0) {
        return watch;
    }
    let ahead: [f64; 6] = std::array::from_fn(|k| q[k] + qd[k] * LOOK_AHEAD_S);
    let margin = model.margin();
    // 다가가는 짝마다 느리게 할 몫 (지금 그 짝의 창 밖이던 짝은 보지 않는다)
    let closing = model
        .all_within(&ahead, window)
        .iter()
        .filter_map(|(contact, later)| {
            let pair_window = if model.is_self(contact) {
                SELF_WINDOW_MM
            } else {
                window
            };
            let before = now
                .iter()
                .find(|(known, _)| known == contact)
                .map_or(window, |(_, d)| *d);
            (before < pair_window && *later < before - APPROACH_MM)
                .then(|| f64::from((before - margin) / (pair_window - margin)))
        })
        .reduce(f64::min);
    watch.approaching = closing.is_some();
    if nearest > margin || watch.approaching {
        let path: [f64; 6] = std::array::from_fn(|k| {
            qd[k] * REACTION_S + qd[k] * qd[k].abs() / (2.0 * acceleration[k])
        });
        for i in 1..=STOP_SAMPLES {
            let share = i as f64 / STOP_SAMPLES as f64;
            let p: [f64; 6] = std::array::from_fn(|k| q[k] + path[k] * share);
            if let Some(found) = model.first_within(&p, margin) {
                watch.stop = Some(model.describe(&found));
                break;
            }
        }
    }
    if let Some(share) = closing {
        watch.scale = share.clamp(SLOWEST, 1.0);
    }
    if let Some(near) = &mut watch.near {
        near.scale = watch.scale;
    }
    watch
}

/// 자세를 차례로 잇는 곧은 길(관절 공간)이 모두 부딪힘 검사를 지나는지. 지나면 가장 가까운 것을, 막히면 그 자리를
/// 알린다.
pub fn check_path(model: &Model, poses: &[[f64; 6]]) -> Result<String, String> {
    let mut closest: Option<crate::collision::Nearest> = None;
    for pair in poses.windows(2) {
        match model.check_move(&pair[0], &pair[1]) {
            Ok(report) => {
                if closest.is_none_or(|c| report.nearest.distance < c.distance) {
                    closest = Some(report.nearest);
                }
            }
            Err(blocked) => {
                return Err(format!(
                    "길의 {:.0}% 자리에서 {}",
                    blocked.fraction * 100.0,
                    model.describe(&blocked.nearest)
                ));
            }
        }
    }
    Ok(closest.map_or_else(
        || "움직이지 않는다".to_owned(),
        |c| format!("가장 가까운 것은 {}", model.describe(&c)),
    ))
}

/// 조그의 부딪힘 지킴이: 부딪힘 검사를 실행 루프 밖에서 돌린다 (0043의 5: 계산 스레드가 초당 10 ~ 20번 본다). 실물의
/// 실행 명령은 스레드에서([`Guard::spawn`]), 시험과 시뮬레이션은 맡긴 자리에서([`Guard::inline`]) 계산한다.
pub struct Guard {
    work: GuardWork,
    seq: u64,
    next_id: u64,
    latest: Option<Watch>,
    done: Vec<(u64, Result<String, String>)>,
}

/// 계산 스레드에 맡기는 일: 가장 최근의 (차례, 자세, 관절 속도, 창 [mm])만 남긴다
type Mailbox = Arc<Mutex<Option<(u64, [f64; 6], [f64; 6], f32)>>>;

enum GuardWork {
    Inline {
        model: Box<Model>,
        acceleration: [f64; 6],
    },
    Thread {
        mailbox: Mailbox,
        watched: Arc<Mutex<Option<Watch>>>,
        paths: Sender<(u64, Vec<[f64; 6]>)>,
        checked: Receiver<(u64, Result<String, String>)>,
    },
}

/// 계산 스레드가 맡김을 기다리며 쉬는 사이
const GUARD_IDLE: Duration = Duration::from_millis(5);

impl Guard {
    /// 맡긴 자리에서 바로 계산한다 (시험과 시뮬레이션: 박자마다 같은 답). `acceleration`은 관절마다 조그의 가속
    /// 한계 [rad/s²]다 (멈추는 길을 어림한다).
    pub fn inline(model: Model, acceleration: [f64; 6]) -> Self {
        Self::with(GuardWork::Inline {
            model: Box::new(model),
            acceleration,
        })
    }

    /// 계산 스레드를 띄운다. 실행 루프 스레드가 아닌 곳에서 부른다 (새 스레드는 부른 스레드의 실시간 설정을
    /// 물려받는다). 이 값이 사라지면 스레드도 끝난다.
    pub fn spawn(model: Model, acceleration: [f64; 6]) -> Result<Self, String> {
        let mailbox: Mailbox = Arc::new(Mutex::new(None));
        let watched = Arc::new(Mutex::new(None));
        let (paths, path_jobs) = mpsc::channel::<(u64, Vec<[f64; 6]>)>();
        let (path_done, checked) = mpsc::channel();
        let (inbox, outbox) = (Arc::clone(&mailbox), Arc::clone(&watched));
        thread::Builder::new()
            .name("jog-guard".to_owned())
            .spawn(move || {
                crate::system::avoid_loop_cpu();
                loop {
                    match path_jobs.try_recv() {
                        Ok((id, poses)) => {
                            if path_done.send((id, check_path(&model, &poses))).is_err() {
                                return;
                            }
                            continue;
                        }
                        Err(TryRecvError::Disconnected) => return,
                        Err(TryRecvError::Empty) => {}
                    }
                    let job = inbox.lock().ok().and_then(|mut slot| slot.take());
                    match job {
                        Some((seq, q, qd, window)) => {
                            let watch = assess(&model, &q, &qd, &acceleration, window, seq);
                            if let Ok(mut slot) = outbox.lock() {
                                *slot = Some(watch);
                            }
                        }
                        None => thread::sleep(GUARD_IDLE),
                    }
                }
            })
            .map_err(|e| format!("부딪힘 지킴이 스레드를 띄우지 못했다: {e}"))?;
        Ok(Self::with(GuardWork::Thread {
            mailbox,
            watched,
            paths,
            checked,
        }))
    }

    fn with(work: GuardWork) -> Self {
        Self {
            work,
            seq: 0,
            next_id: 0,
            latest: None,
            done: Vec::new(),
        }
    }

    /// 지금 자세와 조그의 관절 속도, 다가갈 때의 창 [mm]([`approach_window`])을 맡긴다 (기다리지 않는다: 앞서 맡긴
    /// 것을 아직 보지 않았으면 새것으로 바꾼다). 차례를 돌려준다.
    pub fn watch(&mut self, q: &[f64; 6], qd: &[f64; 6], window: f32) -> u64 {
        self.seq += 1;
        match &mut self.work {
            GuardWork::Inline {
                model,
                acceleration,
            } => self.latest = Some(assess(model, q, qd, acceleration, window, self.seq)),
            GuardWork::Thread { mailbox, .. } => {
                if let Ok(mut slot) = mailbox.try_lock() {
                    *slot = Some((self.seq, *q, *qd, window));
                }
            }
        }
        self.seq
    }

    /// 가장 최근에 본 것 (아직 없으면 없다).
    pub fn latest(&mut self) -> Option<&Watch> {
        if let GuardWork::Thread { watched, .. } = &self.work
            && let Ok(mut slot) = watched.try_lock()
            && let Some(watch) = slot.take()
        {
            self.latest = Some(watch);
        }
        self.latest.as_ref()
    }

    /// 자세를 차례로 잇는 곧은 길을 맡긴다 ([`check_path`]). 번호를 돌려준다.
    pub fn check_path(&mut self, poses: Vec<[f64; 6]>) -> u64 {
        self.next_id += 1;
        let id = self.next_id;
        match &mut self.work {
            GuardWork::Inline { model, .. } => self.done.push((id, check_path(model, &poses))),
            GuardWork::Thread { paths, .. } => {
                if paths.send((id, poses)).is_err() {
                    self.done
                        .push((id, Err("부딪힘 지킴이 스레드가 멈췄다".to_owned())));
                }
            }
        }
        id
    }

    /// 맡긴 길의 결과 (아직이면 없다).
    pub fn path_result(&mut self, id: u64) -> Option<Result<String, String>> {
        if let GuardWork::Thread { checked, .. } = &self.work {
            while let Ok(result) = checked.try_recv() {
                self.done.push(result);
            }
        }
        let index = self.done.iter().position(|(known, _)| *known == id)?;
        Some(self.done.swap_remove(index).1)
    }
}

/// 팔이 쉬는 자리에 앉아 있는가: J1 ~ J3이 쉬는 자세와 쉬는 자세 위를 잇는 곧은 길에서 `within` 안이다 (아래팔의
/// 자리는 이 셋이 정한다. 손목은 보지 않는다).
pub fn seated(q: &[f64; 6], rest: &[f64; 6], above: &[f64; 6], within: f64) -> bool {
    let d: Vec<f64> = (0..3).map(|k| above[k] - rest[k]).collect();
    let r: Vec<f64> = (0..3).map(|k| wrap(q[k] - rest[k])).collect();
    let length: f64 = d.iter().map(|v| v * v).sum();
    let t = if length > 0.0 {
        (r.iter().zip(&d).map(|(a, b)| a * b).sum::<f64>() / length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    r.iter().zip(&d).all(|(a, b)| (a - t * b).abs() <= within)
}

// ===== 조그 단계 (실행 명령의 순서, 0043의 1 ~ 5) =====

/// 조그에서 팔이 쉬는 자리에 앉았다고 보는 폭 [°]: J1 ~ J3이 쉬는 자세와 쉬는 자세 위를 잇는 길에서 이만큼 안이면
/// 움직이는 키를 받지 않는다 (0043). 부딪힘 검사가 앉는 길에서만 닿음을 봐주는 폭(2°)보다 넓게 잡는다
pub const SEAT_WITHIN_DEG: f64 = 5.0;

/// 조그 단계에 쓰는 것. 실행 명령이 만들어 순서에 넘기고(`Runner::set_jog`), 컨트롤러 서비스는 동작 층에 넘긴다.
pub struct JogKit {
    pub settings: JogSettings,
    /// 도구 끝점을 단 기구학 (도구 기준의 축, 자세 남기기, 직교 조그의 관절 속도)
    pub kinematics: Kinematics,
    /// 쉬는 자세, 쉬는 자세 위, 홈 자세 [rad]
    pub rest: [f64; 6],
    pub rest_above: [f64; 6],
    pub home: [f64; 6],
    /// 쉬는 자리에 앉았다고 보는 폭 [rad] (로봇 설정의 rest_contact.within_deg)
    pub seat_within: f64,
    /// 홈 자세로 갈 빠르기 (관절마다 사람 쪽 한계에 곱한다. 순서의 speed_percent)
    pub home_speed: f64,
    /// 정밀 조그의 걸음과 홈 자세로 가기의 이동 한계: 사람 쪽 한계다 (0032의 관절마다 이동 한계 5)
    pub limits: MotionLimits,
    pub guard: Guard,
}

impl JogKit {
    /// 로봇 설정(설치 설정을 단 것)에서 만든다: 조그 설정, 도구 끝점을 단 기구학, 쉬는 자세·쉬는 자세 위·홈 자세,
    /// 홈으로 갈 빠르기, 부딪힘 지킴이 스레드. 실행 루프 스레드가 아닌 곳에서 부른다 (지킴이 스레드가 실시간 설정을
    /// 물려받지 않게).
    pub fn from_settings(
        settings: &crate::settings::Settings,
        model: Model,
        home_speed: f64,
    ) -> Result<Self, String> {
        let pose = |name: &str| {
            settings
                .pose(name)
                .copied()
                .ok_or_else(|| format!("조그에는 로봇 설정의 자세 {name}이 있어야 한다"))
        };
        let limits = MotionLimits::arm(settings, true)?;
        let acceleration = std::array::from_fn(|k| limits.acceleration[k]);
        Ok(Self {
            settings: settings.jog,
            kinematics: settings.kinematics.clone(),
            rest: pose("rest")?,
            rest_above: pose("rest_above")?,
            home: pose("home")?,
            seat_within: SEAT_WITHIN_DEG.to_radians(),
            home_speed,
            limits,
            guard: Guard::spawn(model, acceleration)?,
        })
    }
}

/// 조그 단계에서 하는 일.
enum Doing {
    /// 사람이 조그한다
    Jogging,
    /// 홈 자세로 가는 길을 부딪힘 검사로 본다
    CheckingHome { id: u64, waypoints: Vec<[f64; 6]> },
    /// 홈 자세로 가는 궤적을 계산한다 (`index`번째 들르는 곳)
    PlanningHome {
        waypoints: Vec<[f64; 6]>,
        index: usize,
    },
    /// 홈 자세로 간다
    MovingHome {
        waypoints: Vec<[f64; 6]>,
        index: usize,
    },
    /// LT를 놓아 홈 자세로 가다 서는 중
    StoppingHome,
    /// 정밀 조그의 한 걸음: 가는 길을 부딪힘 검사로 본다
    CheckingStep { id: u64, goal: [f64; 6] },
    /// 한 걸음의 궤적을 계산한다
    PlanningStep { goal: [f64; 6] },
    /// 한 걸음을 간다
    MovingStep { goal: [f64; 6] },
    /// LT를 놓아 걸음을 가다 서는 중
    StoppingStep,
}

/// 조그 단계의 한 박자 결과.
#[derive(Debug, Clone, PartialEq)]
pub enum JogOutcome {
    Running,
    /// 사람이 +를 눌렀고 팔이 섰다: 순서가 남은 이동을 지금 자세에서 다시 보고 넘어간다 (0043의 2)
    Finish,
    /// 조그를 할 수 없어 순서를 끝낸다
    Stop(String),
}

/// 조그 단계에 들어오는 한 박자의 입력.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum JogInput {
    /// 게임패드 상태: [`PadJog`]가 명령으로 바꾼다
    Pad(PadState),
    /// API 손님(펜던트, 명령 줄 도구)의 조그 (0048의 8): 허용이 살아 있는지, 이번 박자의 명령([`api_command`]),
    /// 그 손님의 고름
    Api {
        held: bool,
        command: Command,
        status: JogStatus,
    },
}

/// 조그 단계가 세우거나 받지 않은 일: 동작 층이 까닭과 거절 이벤트로 낸다 (0048의 3). 글에는 입력 장치의 이름을
/// 쓰지 않는다.
#[derive(Debug, Clone, PartialEq)]
pub enum JogReport {
    /// 팔이 쉬는 자리에 앉아 움직이는 입력을 받지 않았다
    Seated,
    /// 조그나 걸음이 섰거나 갈 수 없다 (부딪힐 것 같음, 실행 루프가 받지 않음, 막힌 걸음, 풀지 못하는 걸음)
    Stopped(String),
    /// 게임패드의 입력을 받지 않았다 (게임패드 키 안내)
    Refused(String),
}

/// 조그 단계: 박자마다 게임패드 상태를 조그 명령으로 바꿔 실행 루프에 넣고, 부딪힘 지킴이의 답으로 느리게 하거나
/// 세우고, 홈 버튼이면 홈 자세로 데려간다. API 손님의 조그도 같은 단계를 지난다 ([`JogInput::Api`]).
pub struct JogSession {
    pad: PadJog,
    /// API 손님이 조그하면 그 손님의 고름 (상태에 보인다)
    api_status: Option<JogStatus>,
    /// API 조그: 쉬는 자리에 앉은 채 민 것을 알렸다 (놓을 때까지 다시 알리지 않는다)
    api_seated: bool,
    /// 동작 층이 가져갈 일
    reports: Vec<JogReport>,
    doing: Doing,
    /// 화면에 보인 조그 상태 (바뀌면 다시 보인다)
    shown: JogStatus,
    /// 마지막으로 지킴이에 맡긴 차례
    last_seq: u64,
    /// 지킴이로 세웠다: 이 차례 뒤의 답이 막히지 않았다고 할 때까지 움직이지 않는다
    guarded: Option<u64>,
    /// 실행 루프가 조그를 받지 않았다고 알렸다 (명령을 뗄 때까지 다시 알리지 않는다)
    refused_by_loop: bool,
    /// 다음 톡 떨림을 틀 시각 [s]
    next_tick: f64,
    ticks: u64,
    /// 기록에만 남길 것 (게임패드 입력과 떨림): 순서가 박자마다 가져간다
    notes: Vec<String>,
    /// 지난 박자의 입력 (누름, LT, 다른 버튼 횟수, 움직이는 입력). 처음 박자는 기준으로만 쓴다
    seen: Option<Seen>,
    /// 한 걸음을 가는 동안 받은 걸음 (더해 두었다가 이 걸음이 끝나면 간다)
    pending: Option<Command>,
    /// RT로 그리퍼를 움직이는 중: 쥐는 중이면 참, 펴는 중이면 거짓 (끝나면 알린다)
    gripping: Option<bool>,
    /// 이번 박자에 조그하며 본 가장 가까운 짝 (조그 칸에 보인다). 조그하지 않는 박자에는 없다
    near: Option<Near>,
}

/// 기록할 입력의 지난 상태 ([`JogSession::note_inputs`]).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Seen {
    buttons: u32,
    held: bool,
    others: u32,
    /// 스틱이나 십자 키를 밀고 있다
    pushing: bool,
}

/// 스틱이나 십자 키를 밀고 있는가 (스틱은 [`DEAD_ZONE`] 밖).
fn pushing(pad: &PadState) -> bool {
    pad.left
        .iter()
        .chain(&pad.right)
        .any(|axis| axis.abs() > DEAD_ZONE)
        || pad.dpad != [0, 0]
}

impl JogSession {
    pub fn new(kit: &JogKit) -> Self {
        let pad = PadJog::new(kit.settings);
        let shown = pad.status();
        Self {
            pad,
            api_status: None,
            api_seated: false,
            reports: Vec::new(),
            doing: Doing::Jogging,
            shown,
            last_seq: 0,
            guarded: None,
            refused_by_loop: false,
            next_tick: 0.0,
            ticks: 0,
            notes: Vec::new(),
            seen: None,
            pending: None,
            gripping: None,
            near: None,
        }
    }

    /// 조그하며 본 가장 가까운 짝 (조그 칸, 0048의 4). 조그하지 않거나 창 안에 든 짝이 없으면 없다.
    pub fn near(&self) -> Option<&Near> {
        self.near.as_ref()
    }

    /// 기록에만 남길 것 (버튼 누름, LT를 쥠과 놓음, 다른 버튼, 떨림)을 가져간다.
    pub fn take_notes(&mut self) -> Vec<String> {
        std::mem::take(&mut self.notes)
    }

    /// 세우거나 받지 않은 일을 가져간다 (동작 층이 까닭과 거절 이벤트로 낸다).
    pub fn take_reports(&mut self) -> Vec<JogReport> {
        std::mem::take(&mut self.reports)
    }

    /// 게임패드가 끊겼을 때 (0043): 조그든 홈 자세로 가는 중이든 감속해 세우고, 다시 붙으면 처음부터 조그를 받는다.
    pub fn pause<B: ServoBus>(&mut self, run: &mut RunLoop<B>) {
        run.stop();
        self.doing = Doing::Jogging;
        self.pending = None;
        self.guarded = None;
        self.refused_by_loop = false;
    }

    /// 게임패드가 다시 붙어 이어 갈 때: 지금 누르고 있는 것은 누름으로 보지 않고 LT를 다시 쥐어야 움직인다.
    pub fn resume(&mut self, pad: &PadState) {
        self.pad.forget(pad);
        self.seen = None;
    }

    /// 입력의 바뀐 것을 기록에 남긴다. 스틱과 십자 키는 밀기 시작한 때(그때 값)와 놓은 때만 남긴다: 민 뒤 관절이
    /// 움직이기까지 걸린 시간을 기록으로 잰다 (2026-11-29 실물 조그에서는 LT를 쥔 때밖에 없어, 사람이 스틱을 민
    /// 때와 가를 수 없었다). 미는 동안의 값은 실행 기록의 목표로 보인다.
    fn note_inputs(&mut self, pad: &PadState) {
        let now = Seen {
            buttons: pad.buttons,
            held: pad.lt > DEADMAN,
            others: pad.others,
            pushing: pushing(pad),
        };
        if let Some(seen) = self.seen {
            let pressed = pad.buttons & !seen.buttons;
            if pressed != 0 {
                self.notes
                    .push(format!("버튼 {}", button_names(pressed).join(", ")));
            }
            if now.held != seen.held {
                self.notes
                    .push(if now.held { "LT 쥠" } else { "LT 놓음" }.to_owned());
            }
            if pad.others != seen.others {
                self.notes.push(format!(
                    "다른 버튼 (입력 번호 {}, 조그는 쓰지 않는다)",
                    pad.other_code
                ));
            }
            if now.pushing && !seen.pushing {
                self.notes.push(format!(
                    "스틱 밂 (왼 {:.1} {:.1}, 오른 {:.1} {:.1}, 십자 {} {})",
                    pad.left[0], pad.left[1], pad.right[0], pad.right[1], pad.dpad[0], pad.dpad[1]
                ));
            } else if !now.pushing && seen.pushing {
                self.notes.push("스틱 놓음".to_owned());
            }
        }
        self.seen = Some(now);
    }

    /// 떤다. 기록에도 남긴다.
    fn buzz(&mut self, console: &mut dyn Console, buzz: Buzz) {
        console.buzz(buzz);
        self.notes.push(format!("떨림 {}", buzz.describe()));
    }

    /// 화면에 보일 첫 안내.
    pub fn intro(&self) -> String {
        format!(
            "조그 ({}): LT를 쥔 채 스틱과 십자 키로 움직인다 (정밀은 툭 밀 때마다 한 걸음). 스틱을 놓은 채 Y \
             관절↔직교, X 베이스↔도구, − 이동↔정밀, RB·LB 빠르기나 걸음. LT를 쥔 채 RT는 그리퍼 쥐기·펴기, 홈 버튼은 \
             홈 자세로. LT를 뗀 채 +는 조그 끝 (그리퍼를 닫고 쉬는 자세로). A는 지금 자세를 남긴다. B는 멈춤",
            self.shown.describe()
        )
    }

    /// 지금 조그 상태 (펜던트가 그대로 보인다): API 손님이 조그하면 그 손님의 고름이다.
    pub fn status(&self) -> JogStatus {
        self.api_status.unwrap_or_else(|| self.pad.status())
    }

    /// 한 박자 (게임패드). 실행 루프의 [`RunLoop::tick`] 뒤에 부른다. `now`는 시작부터의 시간 [s]이다.
    pub fn tick<B: ServoBus>(
        &mut self,
        run: &mut RunLoop<B>,
        console: &mut dyn Console,
        kit: &mut JogKit,
        planner: &mut Planner,
        now: f64,
    ) -> JogOutcome {
        let Some(pad) = console.pad() else {
            return JogOutcome::Stop(
                "조그에는 게임패드가 있어야 한다 (게임패드 없이 돌렸다)".to_owned(),
            );
        };
        self.tick_input(run, console, kit, planner, now, JogInput::Pad(pad))
    }

    /// API 손님의 입력 한 박자 → 조그 명령: 허용을 놓았으면 서 있고, 쉬는 자리에 앉았으면 움직이는 입력을 받지 않는다.
    fn api_update(&mut self, held: bool, command: Command, on_shelf: bool) -> Update {
        let mut update = Update {
            command: Command::Hold,
            feels: Vec::new(),
            mark: false,
            refused: None,
            grip: false,
        };
        let moving = !matches!(command, Command::Hold);
        if !moving {
            self.api_seated = false;
        }
        if !held {
            return update;
        }
        if on_shelf && moving {
            if !self.api_seated {
                self.api_seated = true;
                self.reports.push(JogReport::Seated);
            }
            return update;
        }
        update.command = command;
        update
    }

    /// 한 박자. 게임패드는 [`JogSession::tick`]이 부르고, API 손님의 조그는 동작 층이 [`JogInput::Api`]로 부른다.
    pub fn tick_input<B: ServoBus>(
        &mut self,
        run: &mut RunLoop<B>,
        console: &mut dyn Console,
        kit: &mut JogKit,
        planner: &mut Planner,
        now: f64,
        input: JogInput,
    ) -> JogOutcome {
        self.near = None;
        let targets = run.targets();
        if targets.len() < 6 {
            return JogOutcome::Stop("조그에는 팔 관절 여섯을 다 켠다".to_owned());
        }
        let q: [f64; 6] = std::array::from_fn(|k| targets[k]);
        let on_shelf = seated(&q, &kit.rest, &kit.rest_above, kit.seat_within);
        let tool = kit.kinematics.forward(&q).rotation;
        let (update, held) = match input {
            JogInput::Pad(pad) => {
                self.note_inputs(&pad);
                (self.pad.update(&pad, on_shelf, &tool), pad.lt > DEADMAN)
            }
            JogInput::Api {
                held,
                command,
                status,
            } => {
                self.api_status = Some(status);
                (self.api_update(held, command, on_shelf), held)
            }
        };
        for feel in &update.feels {
            let buzz = match feel {
                Feel::Count(n) => Buzz::Count(*n),
                Feel::Refused => Buzz::Refuse,
            };
            self.buzz(console, buzz);
        }
        if let Some(why) = update.refused {
            console.say(why);
            self.reports.push(if why == SEATED_PAD {
                JogReport::Seated
            } else {
                JogReport::Refused(why.to_owned())
            });
        }
        let status = self.pad.status();
        if status != self.shown {
            self.shown = status;
            console.say(&format!("조그: {}", status.describe()));
        }
        if update.mark {
            console.say(&mark_text(&kit.kinematics, &q, "A"));
        }
        if update.grip {
            self.toggle_gripper(run, console);
        }
        self.watch_gripper(run, console);
        match std::mem::replace(&mut self.doing, Doing::Jogging) {
            Doing::Jogging => {
                return self.jog(run, console, kit, now, &q, on_shelf, update.command);
            }
            Doing::CheckingStep { id, goal } => {
                self.queue_step(console, update.command);
                if !held {
                    self.drop_steps(console, "LT를 놓아 걸음을 그만둔다");
                    return JogOutcome::Running;
                }
                match kit.guard.path_result(id) {
                    None => self.doing = Doing::CheckingStep { id, goal },
                    Some(Err(why)) => {
                        self.refuse_step(console, &format!("그 걸음은 막혀 있다: {why}"));
                    }
                    Some(Ok(_)) => match planner.request(
                        run.targets(),
                        &goal,
                        &kit.limits,
                        Share::uniform(STEP_SPEED),
                    ) {
                        Ok(()) => self.doing = Doing::PlanningStep { goal },
                        Err(e) => {
                            self.refuse_step(console, &format!("걸음의 궤적을 맡기지 못했다: {e}"));
                        }
                    },
                }
            }
            Doing::PlanningStep { goal } => {
                self.queue_step(console, update.command);
                // 맡긴 계산은 받아 둔다 (받지 않으면 다음 계산을 맡지 않는다)
                match planner.poll() {
                    None => self.doing = Doing::PlanningStep { goal },
                    Some(Err(e)) => {
                        self.refuse_step(console, &format!("걸음의 궤적을 만들지 못했다: {e}"));
                    }
                    Some(Ok(trajectory)) => {
                        if !held {
                            self.drop_steps(console, "LT를 놓아 걸음을 그만둔다");
                        } else if let Err(e) = run.submit(trajectory) {
                            self.refuse_step(console, &format!("그 걸음은 갈 수 없다: {e}"));
                        } else {
                            self.doing = Doing::MovingStep { goal };
                        }
                    }
                }
            }
            Doing::MovingStep { goal } => {
                self.queue_step(console, update.command);
                if !held {
                    run.stop();
                    self.drop_steps(console, "LT를 놓아 걸음을 가다 섰다");
                    self.doing = Doing::StoppingStep;
                } else if *run.mode() != Mode::Holding {
                    self.doing = Doing::MovingStep { goal };
                } else if !same_pose(&q, &goal) {
                    let why = run
                        .resting()
                        .map_or_else(String::new, |reason| format!(": {reason}"));
                    self.pending = None;
                    self.buzz(console, Buzz::End);
                    console.say(&format!("걸음 끝에 닿기 전에 섰다{why}"));
                    self.reports
                        .push(JogReport::Stopped(format!("걸음 끝에 닿기 전에 섰다{why}")));
                } else if let Some(next) = self.pending.take() {
                    self.start_step(console, kit, &q, next);
                }
            }
            Doing::StoppingStep => {
                if *run.mode() != Mode::Holding {
                    self.doing = Doing::StoppingStep;
                }
            }
            Doing::CheckingHome { id, waypoints } => {
                if !held {
                    console.say("LT를 놓아 홈 자세로 가지 않는다");
                    return JogOutcome::Running;
                }
                match kit.guard.path_result(id) {
                    None => self.doing = Doing::CheckingHome { id, waypoints },
                    Some(Err(why)) => {
                        self.buzz(console, Buzz::Refuse);
                        console.say(&format!(
                            "홈 자세로 가는 길이 막혀 있다: {why}. 트인 자리로 조그한 뒤 다시 누른다"
                        ));
                    }
                    Some(Ok(_)) => self.plan_home(run, console, kit, planner, waypoints, 0),
                }
            }
            Doing::PlanningHome { waypoints, index } => match planner.poll() {
                None => self.doing = Doing::PlanningHome { waypoints, index },
                Some(Err(e)) => {
                    self.buzz(console, Buzz::Refuse);
                    console.say(&format!("홈 자세로 가는 궤적을 만들지 못했다: {e}"));
                }
                Some(Ok(trajectory)) => {
                    if !held {
                        console.say("LT를 놓아 홈 자세로 가지 않는다");
                    } else if let Err(e) = run.submit(trajectory) {
                        self.buzz(console, Buzz::Refuse);
                        console.say(&format!("홈 자세로 가지 못했다: {e}"));
                    } else {
                        if index == 0 {
                            console.say("홈 자세로 간다 (LT를 놓으면 선다)");
                        }
                        self.doing = Doing::MovingHome { waypoints, index };
                    }
                }
            },
            Doing::MovingHome { waypoints, index } => {
                if !held {
                    run.stop();
                    console.say("LT를 놓아 섰다. LT를 쥔 채 홈 버튼을 다시 누르면 이어 간다");
                    self.doing = Doing::StoppingHome;
                } else if *run.mode() != Mode::Holding {
                    self.doing = Doing::MovingHome { waypoints, index };
                } else if !same_pose(&q, &waypoints[index]) {
                    let why = run
                        .resting()
                        .map_or_else(String::new, |reason| format!(": {reason}"));
                    self.buzz(console, Buzz::End);
                    console.say(&format!("홈 자세에 닿기 전에 섰다{why}"));
                } else if index + 1 < waypoints.len() {
                    self.plan_home(run, console, kit, planner, waypoints, index + 1);
                } else {
                    self.buzz(console, Buzz::Count(1));
                    console.say("홈 자세에 닿았다");
                }
            }
            Doing::StoppingHome => {
                if *run.mode() != Mode::Holding {
                    self.doing = Doing::StoppingHome;
                }
            }
        }
        JogOutcome::Running
    }

    /// 팔을 세워 둔다 (+를 눌러 남은 이동을 보는 동안). 조그 중이면 0을 보내 감속해 선다.
    pub fn hold<B: ServoBus>(&mut self, run: &mut RunLoop<B>) {
        self.halt(run);
    }

    /// 사람이 조그하는 박자.
    #[allow(clippy::too_many_arguments)]
    fn jog<B: ServoBus>(
        &mut self,
        run: &mut RunLoop<B>,
        console: &mut dyn Console,
        kit: &mut JogKit,
        now: f64,
        q: &[f64; 6],
        on_shelf: bool,
        command: Command,
    ) -> JogOutcome {
        let qd = match command {
            Command::StepJoint(_) | Command::StepTool(_) => {
                self.halt(run);
                self.queue_step(console, command);
                if let Some(next) = self.pending.take() {
                    self.start_step(console, kit, q, next);
                }
                return JogOutcome::Running;
            }
            Command::Finish => {
                if *run.mode() == Mode::Jogging {
                    self.halt(run);
                    return JogOutcome::Running;
                }
                if let Some(why) = self.gripper_busy(run) {
                    self.buzz(console, Buzz::Refuse);
                    console.say(why);
                    return JogOutcome::Running;
                }
                return JogOutcome::Finish;
            }
            Command::Home => {
                self.halt(run);
                let mut waypoints = Vec::new();
                if on_shelf {
                    waypoints.push(kit.rest_above);
                }
                waypoints.push(kit.home);
                let mut path = vec![*q];
                path.extend(&waypoints);
                let id = kit.guard.check_path(path);
                self.doing = Doing::CheckingHome { id, waypoints };
                return JogOutcome::Running;
            }
            Command::Hold => {
                self.halt(run);
                return JogOutcome::Running;
            }
            Command::Joint(v) => v,
            Command::Tool(twist) => {
                let flange = kit.kinematics.flange_twist(q, &twist);
                kit.kinematics.joint_velocity(q, &flange, CARTESIAN_DAMPING)
            }
        };
        // 지킴이: 두 박자에 한 번 맡긴다 (초당 50번까지. 계산 스레드가 바쁘면 마지막 것만 본다). 자세는 목표에 앞당김을
        // 더한 것이다: 서보는 그 자리를 쫓는다 (빠름 30 mm/s에서 0.1초면 3 mm 앞이다)
        self.ticks += 1;
        if self.ticks % 2 == 1 {
            let leads = run.leads();
            let ahead: [f64; 6] =
                std::array::from_fn(|k| q[k] + leads.get(k).copied().unwrap_or(0.0));
            let window = approach_window(&kit.kinematics, q, &qd);
            self.last_seq = kit.guard.watch(&ahead, &qd, window);
        }
        let watch = kit.guard.latest().cloned();
        self.near = watch.as_ref().and_then(|w| w.near.clone());
        if let Some(after) = self.guarded {
            match &watch {
                Some(w) if w.seq > after && w.stop.is_none() => self.guarded = None,
                _ => {
                    self.halt(run);
                    return JogOutcome::Running;
                }
            }
        }
        if let Some(Watch {
            stop: Some(why), ..
        }) = &watch
        {
            run.stop();
            self.buzz(console, Buzz::End);
            console.say(&format!(
                "부딪힐 것 같아 조그를 세웠다: {why}. 스틱을 놓았다가 다른 쪽으로 민다"
            ));
            self.reports.push(JogReport::Stopped(format!(
                "부딪힐 것 같아 조그를 세웠다: {why}. 놓았다가 다른 쪽으로 민다"
            )));
            self.guarded = Some(self.last_seq);
            return JogOutcome::Running;
        }
        let scale = watch.as_ref().map_or(1.0, |w| w.scale);
        if let Some(w) = &watch
            && w.approaching
            && w.scale < 1.0
            && now >= self.next_tick
        {
            // 30 mm에서 0.5초마다, 여유 앞에서 0.14초마다 (가까울수록 빨리)
            self.buzz(console, Buzz::Tick);
            self.next_tick = now + 0.1 + 0.4 * w.scale;
        }
        let sent = match command {
            Command::Joint(v) => run.jog(&v.map(|x| x * scale)),
            Command::Tool(twist) => run.jog_cartesian(&twist.map(|x| x * scale)),
            _ => Ok(()),
        };
        match sent {
            Ok(()) => self.refused_by_loop = false,
            Err(e) => {
                if !self.refused_by_loop {
                    self.refused_by_loop = true;
                    self.buzz(console, Buzz::End);
                    console.say(&format!("조그를 받지 않는다: {e}"));
                    self.reports
                        .push(JogReport::Stopped(format!("조그를 받지 않는다: {e}")));
                }
            }
        }
        JogOutcome::Running
    }

    /// 조그를 세운다: 조그 중이거나 실행 루프가 조그를 받지 않던 참이면 0을 보낸다 (감속해 서고, 세운 걸쇠가 풀린다).
    fn halt<B: ServoBus>(&mut self, run: &mut RunLoop<B>) {
        if *run.mode() == Mode::Jogging || self.refused_by_loop {
            let _ = run.jog(&[0.0; 6]);
            self.refused_by_loop = false;
        }
    }

    /// 홈 자세로 가는 길의 `index`번째 들르는 곳까지 궤적을 맡긴다.
    fn plan_home<B: ServoBus>(
        &mut self,
        run: &RunLoop<B>,
        console: &mut dyn Console,
        kit: &JogKit,
        planner: &mut Planner,
        waypoints: Vec<[f64; 6]>,
        index: usize,
    ) {
        let share = Share::uniform(kit.home_speed);
        match planner.request(run.targets(), &waypoints[index], &kit.limits, share) {
            Ok(()) => self.doing = Doing::PlanningHome { waypoints, index },
            Err(e) => {
                self.buzz(console, Buzz::Refuse);
                console.say(&format!("홈 자세로 가는 궤적을 맡기지 못했다: {e}"));
            }
        }
    }

    /// 정밀 조그의 걸음을 받는다: 아주 짧게 톡 떨고(눈으로 보기 어려운 작은 걸음도 받은 것을 손으로 안다) 기록에
    /// 남기고, 가는 중인 걸음 뒤에 갈 걸음에 더한다. 걸음이 아니면 아무것도 하지 않는다.
    fn queue_step(&mut self, console: &mut dyn Console, command: Command) {
        if !matches!(command, Command::StepJoint(_) | Command::StepTool(_)) {
            return;
        }
        let add = |a: [f64; 6], b: [f64; 6]| std::array::from_fn(|k| a[k] + b[k]);
        let next = match (self.pending.take(), command) {
            (Some(Command::StepJoint(a)), Command::StepJoint(b)) => Command::StepJoint(add(a, b)),
            (Some(Command::StepTool(a)), Command::StepTool(b)) => Command::StepTool(add(a, b)),
            (_, step) => step,
        };
        self.buzz(console, Buzz::Tick);
        self.notes.push(step_text(&command));
        self.pending = Some(next);
    }

    /// 가려던 걸음을 그만둔다 (화면에 까닭을 쓴다).
    fn drop_steps(&mut self, console: &mut dyn Console, why: &str) {
        self.pending = None;
        console.say(why);
    }

    /// 걸음을 갈 수 없다: 길게 두 번 떨고, 기다리던 걸음도 버린다.
    fn refuse_step(&mut self, console: &mut dyn Console, why: &str) {
        self.pending = None;
        self.buzz(console, Buzz::Refuse);
        console.say(why);
        self.reports.push(JogReport::Stopped(why.to_owned()));
    }

    /// 지금 목표 `q`에서 한 걸음을 떠난다: 도착 자세를 내고(직교는 지금 각에 가까운 IK 해) 가는 길을 지킴이에 맡긴다.
    fn start_step(
        &mut self,
        console: &mut dyn Console,
        kit: &mut JogKit,
        q: &[f64; 6],
        step: Command,
    ) {
        let goal: [f64; 6] = match step {
            Command::StepJoint(delta) => std::array::from_fn(|k| q[k] + delta[k]),
            Command::StepTool(delta) => match kit.kinematics.moved_tool(q, &delta) {
                Some(goal) if goal.iter().zip(q).all(|(a, b)| (a - b).abs() <= STEP_JUMP) => goal,
                _ => {
                    self.refuse_step(
                        console,
                        "이 자세에서는 그 걸음을 풀지 못한다 (팔이 닿지 않거나 특이 자세 가까이). 관절 조그로 옮긴다",
                    );
                    return;
                }
            },
            _ => return,
        };
        let id = kit.guard.check_path(vec![*q, goal]);
        self.doing = Doing::CheckingStep { id, goal };
    }

    /// RT: 그리퍼가 다 열려 있으면 쥐고(닿을 때까지 닫아 정한 힘으로 버틴다), 아니면 다 연다.
    fn toggle_gripper<B: ServoBus>(&mut self, run: &mut RunLoop<B>, console: &mut dyn Console) {
        let (Some((width, _)), Some(max)) = (run.gripper(), run.gripper_max_width()) else {
            self.buzz(console, Buzz::Refuse);
            console.say(
                "그리퍼가 없다 (로봇 설정에 없거나, 닫은 자리를 재지 않았거나, 순서가 켜지 않았다)",
            );
            return;
        };
        let close = width >= max - OPEN_WITHIN_MM;
        match run.grip(if close { 0.0 } else { max }) {
            Ok(()) => {
                self.gripping = Some(close);
                let text = if close {
                    "그리퍼를 쥔다"
                } else {
                    "그리퍼를 편다"
                };
                self.notes.push(text.to_owned());
                console.say(text);
            }
            Err(e) => {
                self.buzz(console, Buzz::Refuse);
                console.say(&format!("그리퍼를 움직이지 못했다: {e}"));
            }
        }
    }

    /// 조그를 끝내지(+) 않을 그리퍼의 까닭: 물건을 쥐고 있다(쥔 채 쉬는 자세로 가면 부딪힘 검사가 그 물건을 모른다),
    /// 또는 RT로 움직이는 중이다 (잡을지 모른다).
    fn gripper_busy<B: ServoBus>(&self, run: &RunLoop<B>) -> Option<&'static str> {
        if self.gripping.is_some() {
            return Some("그리퍼가 움직이는 중이다: 다 움직인 뒤 +를 누른다");
        }
        match run.gripper() {
            Some((_, Grip::Grasped(_))) => Some(
                "그리퍼가 물건을 쥐고 있다: 내려놓고 LT를 쥔 채 RT로 편 뒤 +를 누른다 (쥔 채 쉬는 자세로 가면 부딪힘 \
                 검사가 그 물건을 모른다)",
            ),
            _ => None,
        }
    }

    /// RT로 움직인 그리퍼가 끝나면 알린다: 잡았으면 짧게 한 번, 빈손으로 닫혔으면 길게 한 번 떤다.
    fn watch_gripper<B: ServoBus>(&mut self, run: &RunLoop<B>, console: &mut dyn Console) {
        let Some(closing) = self.gripping else {
            return;
        };
        let text = match run.gripper() {
            None => {
                self.gripping = None;
                return;
            }
            Some((_, Grip::Moving | Grip::Idle)) => return,
            Some((_, Grip::Grasped(width))) => {
                self.buzz(console, Buzz::Count(1));
                format!("그리퍼: 잡았다 (열림 폭 {width:.1} mm)")
            }
            Some((_, Grip::Reached(width))) if closing => {
                self.buzz(console, Buzz::End);
                format!("그리퍼: 빈손으로 닫혔다 (열림 폭 {width:.1} mm)")
            }
            Some((_, Grip::Reached(width))) => format!("그리퍼: 폈다 (열림 폭 {width:.1} mm)"),
        };
        self.gripping = None;
        self.notes.push(text.clone());
        console.say(&text);
    }
}

/// 기록에 남길 걸음 한 줄 (예: "걸음 J1 +0.1°", "걸음 끝점 y +0.5 mm", "걸음 끝점 돌림 z -0.5°").
fn step_text(step: &Command) -> String {
    let signed = |v: f64| format!("{:+.1}", v + 0.0);
    let parts: Vec<String> = match step {
        Command::StepJoint(delta) => delta
            .iter()
            .enumerate()
            .filter(|(_, v)| v.abs() > 1e-12)
            .map(|(k, v)| format!("J{} {}°", k + 1, signed(v.to_degrees())))
            .collect(),
        Command::StepTool(delta) => {
            let axes = ["x", "y", "z"];
            let mut parts: Vec<String> = (0..3)
                .filter(|&k| delta[k].abs() > 1e-12)
                .map(|k| format!("끝점 {} {} mm", axes[k], signed(delta[k] * 1e3)))
                .collect();
            parts.extend((0..3).filter(|&k| delta[k + 3].abs() > 1e-12).map(|k| {
                format!(
                    "끝점 돌림 {} {}°",
                    axes[k],
                    signed(delta[k + 3].to_degrees())
                )
            }));
            parts
        }
        _ => Vec::new(),
    };
    format!("걸음 {}", parts.join(", "))
}

/// 직교 조그에서 지킴이에 맡길 관절 속도를 셀 때의 감쇠 (실행 루프와 같다)
const CARTESIAN_DAMPING: f64 = 0.02;

/// 두 자세가 같은가 (계산 끝자리는 봐준다).
fn same_pose(a: &[f64; 6], b: &[f64; 6]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() <= 1e-9)
}

/// 적어 둔 자세의 줄: 관절 각과 도구 끝점의 자리. `who`는 적게 한 것이다 (게임패드는 "A", 펜던트는 손님 이름).
pub fn mark_text(kinematics: &Kinematics, q: &[f64; 6], who: &str) -> String {
    let angles: Vec<String> = q
        .iter()
        .map(|a| format!("{:.1}", a.to_degrees() + 0.0))
        .collect();
    let tcp = kinematics.tool_pose(q).position;
    format!(
        "자세 ({who}): J1~J6 {} ° | 끝점 x {:.1}, y {:.1}, z {:.1} mm",
        angles.join(" "),
        tcp[0] * 1e3,
        tcp[1] * 1e3,
        tcp[2] * 1e3
    )
}

/// 스틱 값 → 빠르기의 몫: 가운데 [`DEAD_ZONE`]은 0, 그 밖은 제곱 곡선 (끝까지 기울이면 1).
pub fn shape(value: f64) -> f64 {
    let size = value.abs();
    if size <= DEAD_ZONE {
        return 0.0;
    }
    let share = ((size - DEAD_ZONE) / (1.0 - DEAD_ZONE)).min(1.0);
    share * share * value.signum()
}

/// 스틱이 모두 가운데이고 십자 키를 누르지 않았다.
fn centered(pad: &PadState) -> bool {
    pad.left
        .iter()
        .chain(&pad.right)
        .all(|v| v.abs() <= DEAD_ZONE)
        && pad.dpad == [0, 0]
}

#[cfg(test)]
mod tests {
    use super::*;

    const HOME_TOOL: Mat3 = [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]];

    /// 0043의 값: 책상 앞에서 팔을 보고, 이동 느림 10 mm/s·5°/s·관절 5°/s, 정밀 작게 0.5 mm·0.5°·관절 0.1°
    fn settings() -> JogSettings {
        JogSettings::default()
    }

    /// 이동 느림의 [직선, 돌림, 관절] 빠르기
    fn slow() -> [f64; 3] {
        settings().speeds[0]
    }

    fn held(f: impl FnOnce(&mut PadState)) -> PadState {
        let mut pad = PadState {
            lt: 1.0,
            ..PadState::default()
        };
        f(&mut pad);
        pad
    }

    fn joint(update: &Update) -> [f64; 6] {
        match update.command {
            Command::Joint(v) => v,
            other => panic!("관절 조그가 아니다: {other:?}"),
        }
    }

    fn tool(update: &Update) -> [f64; 6] {
        match update.command {
            Command::Tool(v) => v,
            other => panic!("직교 조그가 아니다: {other:?}"),
        }
    }

    fn close(a: &[f64], b: &[f64]) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12)
    }

    #[test]
    fn the_stick_has_a_dead_zone_and_a_slow_start() {
        assert_eq!(shape(0.1), 0.0);
        assert_eq!(shape(-0.15), 0.0);
        assert_eq!(shape(1.0), 1.0);
        assert_eq!(shape(-1.0), -1.0);
        // 반쯤 기울이면 제곱 곡선으로 0.17쯤
        assert!((shape(0.575) - 0.25).abs() < 1e-12);
        assert!(shape(0.3) < 0.04);
    }

    /// LT를 쥔 동안만 움직이고, 쥘 때 스틱이 기울어 있으면 가운데로 돌아올 때까지 움직이지 않는다.
    #[test]
    fn it_moves_only_while_lt_is_held_and_waits_for_centered_sticks() {
        let mut jog = PadJog::new(settings());
        let pushed = |pad: &mut PadState| pad.left[0] = 1.0;
        // LT 없이 밀면 서 있다
        let mut pad = PadState::default();
        pushed(&mut pad);
        assert_eq!(jog.update(&pad, false, &HOME_TOOL).command, Command::Hold);
        // 민 채 LT를 쥐면 움직이지 않는다
        let update = jog.update(&held(pushed), false, &HOME_TOOL);
        assert_eq!(update.command, Command::Hold);
        // 가운데로 돌아왔다가 밀면 움직인다: 이동 느림의 관절 빠르기로 J1
        assert_eq!(
            joint(&jog.update(&held(|_| {}), false, &HOME_TOOL)),
            [0.0; 6]
        );
        let v = joint(&jog.update(&held(pushed), false, &HOME_TOOL));
        assert!(close(&v, &[slow()[2], 0.0, 0.0, 0.0, 0.0, 0.0]), "{v:?}");
        // LT를 놓으면 선다
        assert_eq!(jog.update(&pad, false, &HOME_TOOL).command, Command::Hold);
    }

    /// 관절 조그의 키: 왼 스틱 J1·J2, 오른 스틱 세로 J3·가로 J6, 십자 키 세로 J4·가로 J5 (1/3 빠르기). 쪽은
    /// [`JOINT_SIGNS`]다 (J2, J3, J5는 뒤집는다).
    #[test]
    fn joint_keys_follow_the_table() {
        let mut jog = PadJog::new(settings());
        jog.update(&held(|_| {}), false, &HOME_TOOL);
        let v = joint(&jog.update(
            &held(|pad| {
                pad.left = [1.0, -1.0];
                pad.right = [-1.0, 1.0];
                pad.dpad = [1, -1];
            }),
            false,
            &HOME_TOOL,
        ));
        let s = slow()[2];
        assert!(
            close(&v, &[s, s, -s, -s / 3.0, -s / 3.0, -s]),
            "{:?}",
            v.map(f64::to_degrees)
        );
    }

    /// 종류, 기준, 빠르기는 스틱과 십자 키를 놓은 동안 바뀌고(LT를 쥔 채로도) 순번만큼 떤다. LT를 쥐고 미는 동안
    /// 누르면 길게 두 번.
    #[test]
    fn modes_change_only_while_no_stick_is_pushed() {
        let mut jog = PadJog::new(settings());
        let press = |jog: &mut PadJog, buttons: u32, lt: f64| {
            let pad = PadState {
                buttons,
                lt,
                ..PadState::default()
            };
            let update = jog.update(&pad, false, &HOME_TOOL);
            jog.update(
                &PadState {
                    lt,
                    ..PadState::default()
                },
                false,
                &HOME_TOOL,
            );
            update
        };
        assert_eq!(press(&mut jog, button::Y, 0.0).feels, [Feel::Count(1)]);
        assert_eq!(jog.status().kind, Kind::Cartesian);
        assert_eq!(press(&mut jog, button::X, 0.0).feels, [Feel::Count(2)]);
        assert_eq!(jog.status().frame, Frame::Tool);
        assert_eq!(press(&mut jog, button::RB, 0.0).feels, [Feel::Count(2)]);
        assert_eq!(press(&mut jog, button::RB, 0.0).feels, [Feel::Count(3)]);
        assert_eq!(press(&mut jog, button::RB, 0.0).feels, [Feel::Count(3)]);
        assert_eq!(jog.status().speed, Speed::Fast);
        assert_eq!(press(&mut jog, button::LB, 0.0).feels, [Feel::Count(2)]);
        // LT를 쥐고 스틱을 미는 동안 누르면 받지 않는다
        jog.update(&held(|_| {}), false, &HOME_TOOL);
        let update = jog.update(
            &held(|pad| {
                pad.left[0] = 1.0;
                pad.buttons = button::Y;
            }),
            false,
            &HOME_TOOL,
        );
        assert_eq!(update.feels, [Feel::Refused]);
        assert!(update.refused.is_some());
        assert_eq!(jog.status().kind, Kind::Cartesian);
        assert_eq!(jog.status().describe(), "직교 조그 (도구 기준), 이동 보통");
        // 스틱을 놓으면 LT를 쥔 채로도 받는다
        jog.update(&held(|_| {}), false, &HOME_TOOL);
        assert_eq!(press(&mut jog, button::Y, 1.0).feels, [Feel::Count(2)]);
        assert_eq!(jog.status().kind, Kind::Joint);
    }

    /// −는 이동과 정밀을 바꾸고(이동 1, 정밀 2번 떤다), RB·LB는 지금 모드의 단을 바꾼다: 이동은 빠르기, 정밀은 걸음.
    /// 두 단은 따로 남는다. 스틱을 놓고 있으면 LT를 쥔 채로도 받는다.
    #[test]
    fn minus_switches_move_and_step_and_rb_lb_change_its_level() {
        let mut jog = PadJog::new(settings());
        let press = |jog: &mut PadJog, buttons: u32, lt: f64| {
            let update = jog.update(
                &PadState {
                    buttons,
                    lt,
                    ..PadState::default()
                },
                false,
                &HOME_TOOL,
            );
            jog.update(
                &PadState {
                    lt,
                    ..PadState::default()
                },
                false,
                &HOME_TOOL,
            );
            update
        };
        assert_eq!(press(&mut jog, button::RB, 0.0).feels, [Feel::Count(2)]);
        assert_eq!(jog.status().speed, Speed::Normal);
        assert_eq!(press(&mut jog, button::MINUS, 0.0).feels, [Feel::Count(2)]);
        assert_eq!(jog.status().mode, JogMode::Step);
        assert_eq!(jog.status().describe(), "관절 조그, 정밀 작게");
        assert_eq!(press(&mut jog, button::RB, 0.0).feels, [Feel::Count(2)]);
        assert_eq!(press(&mut jog, button::RB, 0.0).feels, [Feel::Count(3)]);
        assert_eq!(press(&mut jog, button::LB, 0.0).feels, [Feel::Count(2)]);
        assert_eq!(jog.status().step, StepSize::Medium);
        assert_eq!(jog.status().speed, Speed::Normal, "이동의 단은 그대로다");
        // LT를 쥔 채(스틱은 놓고): 받는다
        assert_eq!(press(&mut jog, button::MINUS, 1.0).feels, [Feel::Count(1)]);
        assert_eq!(jog.status().describe(), "관절 조그, 이동 보통");
        assert_eq!(press(&mut jog, button::RB, 1.0).feels, [Feel::Count(3)]);
        assert_eq!(jog.status().speed, Speed::Fast);
    }

    /// 정밀: 스틱을 툭 밀면 한 걸음이고, 밀고 있어도 더 가지 않는다. 가운데 쪽으로 돌아와야 다음 걸음이다. LT를 쥘
    /// 때 기울어 있으면 가운데로 돌아올 때까지 받지 않는다.
    #[test]
    fn a_flick_is_one_step_until_the_stick_comes_back() {
        let mut jog = PadJog::new(settings());
        let switch = PadState {
            buttons: button::MINUS,
            ..PadState::default()
        };
        jog.update(&switch, false, &HOME_TOOL);
        jog.update(&PadState::default(), false, &HOME_TOOL);
        let small = settings().steps[0][2];
        let stick = |value: f64| held(move |pad| pad.left[0] = value);
        // 민 채 LT를 쥐면 받지 않는다
        assert_eq!(
            jog.update(&stick(1.0), false, &HOME_TOOL).command,
            Command::Hold
        );
        jog.update(&stick(0.0), false, &HOME_TOOL);
        // 반을 넘기기 전에는 서 있다
        assert_eq!(
            jog.update(&stick(0.4), false, &HOME_TOOL).command,
            Command::Hold
        );
        let first = jog.update(&stick(0.6), false, &HOME_TOOL).command;
        assert_eq!(first, Command::StepJoint([small, 0.0, 0.0, 0.0, 0.0, 0.0]));
        for value in [1.0, 0.6, 0.3, 0.9] {
            assert_eq!(
                jog.update(&stick(value), false, &HOME_TOOL).command,
                Command::Hold,
                "{value}: 가운데 쪽으로 돌아오지 않았다"
            );
        }
        jog.update(&stick(0.2), false, &HOME_TOOL);
        // 반대쪽으로: J1 -
        assert_eq!(
            jog.update(&stick(-0.8), false, &HOME_TOOL).command,
            Command::StepJoint([-small, 0.0, 0.0, 0.0, 0.0, 0.0])
        );
    }

    /// 정밀: 십자 키는 누를 때마다 한 걸음(이동의 1/3 몫 없이), 직교 조그는 이동과 같은 쪽으로 정한 거리와 각만큼이다.
    #[test]
    fn dpad_presses_and_cartesian_flicks_are_steps() {
        let mut jog = PadJog::new(settings());
        for buttons in [button::MINUS, button::RB] {
            jog.update(
                &PadState {
                    buttons,
                    ..PadState::default()
                },
                false,
                &HOME_TOOL,
            );
            jog.update(&PadState::default(), false, &HOME_TOOL);
        }
        let [linear, rotation, joint] = settings().steps[1];
        jog.update(&held(|_| {}), false, &HOME_TOOL);
        // 십자 키 위: J4 +
        let up = held(|pad| pad.dpad[1] = 1);
        assert_eq!(
            jog.update(&up, false, &HOME_TOOL).command,
            Command::StepJoint([0.0, 0.0, 0.0, joint, 0.0, 0.0])
        );
        assert_eq!(jog.update(&up, false, &HOME_TOOL).command, Command::Hold);
        jog.update(&held(|_| {}), false, &HOME_TOOL);
        assert_eq!(
            jog.update(&up, false, &HOME_TOOL).command,
            Command::StepJoint([0.0, 0.0, 0.0, joint, 0.0, 0.0])
        );
        // 직교로 바꿔(LT를 뗀 채 Y) 오른 스틱 위(+z)와 십자 키 위(+y 둘레로 기울이기)
        jog.update(&PadState::default(), false, &HOME_TOOL);
        jog.update(
            &PadState {
                buttons: button::Y,
                ..PadState::default()
            },
            false,
            &HOME_TOOL,
        );
        jog.update(&PadState::default(), false, &HOME_TOOL);
        jog.update(&held(|_| {}), false, &HOME_TOOL);
        let Command::StepTool(step) = jog
            .update(&held(|pad| pad.right[1] = 0.9), false, &HOME_TOOL)
            .command
        else {
            panic!("직교 걸음이 아니다");
        };
        assert!(close(&step, &[0.0, 0.0, linear, 0.0, 0.0, 0.0]), "{step:?}");
        jog.update(&held(|_| {}), false, &HOME_TOOL);
        let Command::StepTool(step) = jog.update(&up, false, &HOME_TOOL).command else {
            panic!("직교 걸음이 아니다");
        };
        assert!(
            close(&step, &[0.0, 0.0, 0.0, 0.0, rotation, 0.0]),
            "{step:?}"
        );
    }

    /// RT는 LT를 쥔 채 누를 때만 그리퍼를 쥐거나 편다 (누를 때 한 번). LT 없이 누르면 길게 두 번 떤다.
    #[test]
    fn rt_grips_only_while_lt_is_held() {
        let mut jog = PadJog::new(settings());
        let rt = |lt: f64, rt: f64| PadState {
            lt,
            rt,
            ..PadState::default()
        };
        let update = jog.update(&rt(0.0, 1.0), false, &HOME_TOOL);
        assert!(!update.grip);
        assert_eq!(update.feels, [Feel::Refused]);
        jog.update(&rt(0.0, 0.0), false, &HOME_TOOL);
        assert!(jog.update(&rt(1.0, 1.0), false, &HOME_TOOL).grip);
        assert!(
            !jog.update(&rt(1.0, 1.0), false, &HOME_TOOL).grip,
            "누를 때 한 번"
        );
        jog.update(&rt(1.0, 0.0), false, &HOME_TOOL);
        // 쉬는 자리에 앉아 있어도 그리퍼는 받는다
        assert!(jog.update(&rt(1.0, 1.0), true, &HOME_TOOL).grip);
    }

    /// 홈 버튼은 LT를 쥔 채, +는 LT를 뗀 채 누를 때만 받는다. A는 언제든 자세를 남긴다.
    #[test]
    fn home_needs_lt_and_finish_needs_it_released() {
        let mut jog = PadJog::new(settings());
        let pad = |buttons: u32, lt: f64| PadState {
            buttons,
            lt,
            ..PadState::default()
        };
        let update = jog.update(&pad(button::HOME, 0.0), false, &HOME_TOOL);
        assert_eq!(
            (update.command, update.feels),
            (Command::Hold, vec![Feel::Refused])
        );
        jog.update(&pad(0, 1.0), false, &HOME_TOOL);
        assert_eq!(
            jog.update(&pad(button::HOME, 1.0), false, &HOME_TOOL)
                .command,
            Command::Home
        );
        let update = jog.update(&pad(button::HOME | button::PLUS, 1.0), false, &HOME_TOOL);
        assert_eq!(update.feels, [Feel::Refused]);
        // LT를 쥔 채 누른 +를 그대로 쥐고 LT를 놓아도 끝내지 않는다: 새로 눌러야 한다
        assert_eq!(
            jog.update(&pad(button::PLUS, 0.0), false, &HOME_TOOL)
                .command,
            Command::Hold
        );
        jog.update(&pad(0, 0.0), false, &HOME_TOOL);
        assert_eq!(
            jog.update(&pad(button::PLUS, 0.0), false, &HOME_TOOL)
                .command,
            Command::Finish
        );
        assert!(jog.update(&pad(button::A, 1.0), false, &HOME_TOOL).mark);
        assert!(!jog.update(&pad(button::A, 1.0), false, &HOME_TOOL).mark);
    }

    /// 쉬는 자리에 앉아 있으면 움직이는 키를 받지 않고 한 번 떤다 (가운데로 돌아와 다시 밀면 다시 떤다). 홈 버튼은 받는다.
    #[test]
    fn a_seated_arm_takes_only_the_home_button() {
        let mut jog = PadJog::new(settings());
        jog.update(&held(|_| {}), true, &HOME_TOOL);
        let push = held(|pad| pad.right[1] = 1.0);
        let first = jog.update(&push, true, &HOME_TOOL);
        assert_eq!(
            (first.command, first.feels),
            (Command::Hold, vec![Feel::Refused])
        );
        assert!(jog.update(&push, true, &HOME_TOOL).feels.is_empty());
        jog.update(&held(|_| {}), true, &HOME_TOOL);
        assert_eq!(jog.update(&push, true, &HOME_TOOL).feels, [Feel::Refused]);
        let home = held(|pad| pad.buttons = button::HOME);
        assert_eq!(jog.update(&home, true, &HOME_TOOL).command, Command::Home);
    }

    /// 베이스 기준: 책상 앞(+x)에서 팔(-x)을 보는 사람에게 왼 스틱 오른쪽은 +y, 위는 -x(멀리), 오른 스틱 위는 +z.
    /// 도구 기준은 홈 자세(도구가 아래)에서 같은 쪽이다.
    #[test]
    fn cartesian_directions_follow_the_person_and_match_at_home() {
        let mut jog = PadJog::new(settings());
        let press = |jog: &mut PadJog, buttons: u32| {
            jog.update(
                &PadState {
                    buttons,
                    ..PadState::default()
                },
                false,
                &HOME_TOOL,
            );
            jog.update(&PadState::default(), false, &HOME_TOOL);
        };
        press(&mut jog, button::Y); // 직교
        jog.update(&held(|_| {}), false, &HOME_TOOL);
        let [lin, rot, _] = slow();
        /// (미는 입력, 나올 도구 끝점 속도)
        type Case = (fn(&mut PadState), [f64; 6]);
        let cases: [Case; 6] = [
            (|p| p.left[0] = 1.0, [0.0, lin, 0.0, 0.0, 0.0, 0.0]),
            (|p| p.left[1] = 1.0, [-lin, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (|p| p.right[1] = 1.0, [0.0, 0.0, lin, 0.0, 0.0, 0.0]),
            (|p| p.right[0] = 1.0, [0.0, 0.0, 0.0, 0.0, 0.0, -rot]),
            (|p| p.dpad[1] = 1, [0.0, 0.0, 0.0, 0.0, rot / 3.0, 0.0]),
            // 도구가 아래를 볼 때 +x(사람 쪽) 둘레로 돌리면 도구 끝이 +y(오른쪽)로 간다
            (|p| p.dpad[0] = 1, [0.0, 0.0, 0.0, rot / 3.0, 0.0, 0.0]),
        ];
        for frame in [Frame::Base, Frame::Tool] {
            assert_eq!(jog.status().frame, frame);
            for (push, want) in &cases {
                let v = tool(&jog.update(&held(push), false, &HOME_TOOL));
                assert!(close(&v, want), "{frame:?}: {v:?} != {want:?}");
            }
            jog.update(&PadState::default(), false, &HOME_TOOL);
            press(&mut jog, button::X);
            jog.update(&held(|_| {}), false, &HOME_TOOL);
        }
    }

    /// 도구 기준은 도구를 따라 돈다: 도구가 J6 둘레로 90° 돌면 왼 스틱 오른쪽이 도구 y를 따라간다.
    #[test]
    fn the_tool_frame_follows_the_tool() {
        let mut jog = PadJog::new(settings());
        for buttons in [button::Y, button::X] {
            jog.update(
                &PadState {
                    buttons,
                    ..PadState::default()
                },
                false,
                &HOME_TOOL,
            );
            jog.update(&PadState::default(), false, &HOME_TOOL);
        }
        // 도구 x = +y, 도구 y = +x, 도구 z = 아래
        let turned: Mat3 = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]];
        jog.update(&held(|_| {}), false, &turned);
        let v = tool(&jog.update(&held(|p| p.left[0] = 1.0), false, &turned));
        assert!(close(&v, &[slow()[0], 0.0, 0.0, 0.0, 0.0, 0.0]), "{v:?}");
    }
}
