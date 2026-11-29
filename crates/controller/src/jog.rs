//! 게임패드 조그 (docs/decisions/0043-gamepad-jog.md): 게임패드의 지금 상태를 박자마다 조그 명령으로 바꾼다.
//!
//! 컨트롤러 라이브러리의 동작 층이다 (0023의 9). 실행 명령의 조그 단계가 박자마다 부르고, 펜던트 서버도 같은 것을
//! 쓴다 (0043의 6). 장치를 읽지 않고 상태([`PadState`])만 받아서 게임패드 없이 시험한다.
//!
//! - LT(데드맨)를 반 넘게 쥔 동안만 움직인다. 쥘 때 스틱이나 십자 키가 가운데가 아니면, 모두 가운데로 돌아올
//!   때까지 움직이지 않는다 (누르자마자 튀지 않게).
//! - 종류(관절, 직교), 기준(베이스, 도구), 빠르기(느림, 보통, 빠름)는 LT를 뗀 동안에만 바뀐다. 바꾸면 바뀐 상태의
//!   순번만큼 짧게 떨고, LT를 쥔 채 누르면 받지 않고 길게 두 번 떤다. 처음은 관절, 베이스, 느림이다.
//! - 스틱은 가운데 [`DEAD_ZONE`]을 0으로 두고, 기운 만큼 제곱 곡선으로 빠르다 (조금 기울이면 아주 느리다). 십자
//!   키는 그 단 빠르기의 1/3로 일정하다.
//! - 홈 버튼은 LT를 쥔 채 누를 때만, +(조그 끝)는 LT를 뗀 채 누를 때만 받는다. A는 언제든 지금 자세를 남긴다.
//! - 아래팔이 선반에 앉아 있으면 움직이는 키를 받지 않는다 (홈 버튼으로 일어난다).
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
use crate::plan::Planner;
use crate::runloop::{Mode, RunLoop};
use crate::settings::JogSettings;

/// LT를 이만큼 넘게 쥐면 쥔 것으로 본다 (0 ~ 1)
pub const DEADMAN: f64 = 0.5;
/// 스틱의 가운데 이만큼은 0이다: 스틱이 조금 쏠려 있어도 움직이지 않는다
pub const DEAD_ZONE: f64 = 0.15;
/// 십자 키는 그 단 빠르기의 이만큼이다
pub const DPAD_SHARE: f64 = 1.0 / 3.0;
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

/// 빠르기의 단.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Speed {
    Slow,
    Normal,
    Fast,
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
    fn index(self) -> usize {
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
    pub speed: Speed,
}

impl JogStatus {
    /// 화면에 보일 한 줄 (예: "관절 조그, 느림", "직교 조그 (도구 기준), 보통")
    pub fn describe(&self) -> String {
        match self.kind {
            Kind::Joint => format!("관절 조그, {}", self.speed.name()),
            Kind::Cartesian => format!(
                "직교 조그 ({} 기준), {}",
                self.frame.name(),
                self.speed.name()
            ),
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
    /// 선반에 앉은 채 민 것을 받지 않고 떨었다 (입력이 가운데로 돌아올 때까지 다시 떨지 않는다)
    refused_seated: bool,
}

impl PadJog {
    /// 처음 상태: 관절 조그, 베이스 기준, 느림 (0043: 다시 잡으면 느림에서 시작한다).
    pub fn new(settings: JogSettings) -> Self {
        Self {
            settings,
            status: JogStatus {
                kind: Kind::Joint,
                frame: Frame::Base,
                speed: Speed::Slow,
            },
            held: false,
            armed: false,
            buttons: 0,
            refused_seated: false,
        }
    }

    pub fn status(&self) -> JogStatus {
        self.status
    }

    /// 게임패드가 다시 붙어 이어 갈 때: 지금 누르고 있는 버튼은 누름으로 보지 않고, LT는 다시 쥐어야(스틱
    /// 가운데) 움직인다. 종류, 기준, 빠르기는 그대로다.
    pub fn forget(&mut self, pad: &PadState) {
        self.buttons = pad.buttons;
        self.held = false;
        self.armed = false;
        self.refused_seated = false;
    }

    /// 박자마다 부른다. `seated`는 아래팔이 선반에 앉아 있는지, `tool`은 도구의 회전(베이스에서 본, 도구 기준의
    /// 축)이다.
    pub fn update(&mut self, pad: &PadState, seated: bool, tool: &Mat3) -> Update {
        let pressed = pad.buttons & !self.buttons;
        self.buttons = pad.buttons;
        let held = pad.lt > DEADMAN;
        let mut update = Update {
            command: Command::Hold,
            feels: Vec::new(),
            mark: pressed & button::A != 0,
            refused: None,
        };
        fn refuse(update: &mut Update, why: &'static str) {
            update.feels.push(Feel::Refused);
            update.refused = Some(why);
        }
        if !held {
            self.held = false;
            self.armed = false;
            self.refused_seated = false;
            if pressed & button::Y != 0 {
                self.status.kind = match self.status.kind {
                    Kind::Cartesian => Kind::Joint,
                    Kind::Joint => Kind::Cartesian,
                };
                update.feels.push(Feel::Count(self.status.kind.number()));
            }
            if pressed & button::X != 0 {
                self.status.frame = match self.status.frame {
                    Frame::Base => Frame::Tool,
                    Frame::Tool => Frame::Base,
                };
                update.feels.push(Feel::Count(self.status.frame.number()));
            }
            if pressed & button::RB != 0 {
                self.status.speed = self.status.speed.up();
            }
            if pressed & button::LB != 0 {
                self.status.speed = self.status.speed.down();
            }
            if pressed & (button::RB | button::LB) != 0 {
                let n = u8::try_from(self.status.speed.index() + 1).unwrap_or(1);
                update.feels.push(Feel::Count(n));
            }
            if pressed & button::HOME != 0 {
                refuse(&mut update, "홈 자세로 가려면 LT를 쥔 채 홈 버튼을 누른다");
            }
            if pressed & button::PLUS != 0 {
                update.command = Command::Finish;
            }
            return update;
        }
        // LT를 쥔 동안
        if pressed & (button::Y | button::X | button::RB | button::LB) != 0 {
            refuse(
                &mut update,
                "조그 종류, 기준, 빠르기는 LT를 뗀 동안에만 바꾼다",
            );
        }
        if pressed & button::PLUS != 0 {
            refuse(&mut update, "조그를 끝내려면 LT를 뗀 뒤 +를 누른다");
        }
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
                refuse(
                    &mut update,
                    "아래팔이 선반에 앉아 있다: 홈 버튼(LT를 쥔 채)으로 먼저 일어난다",
                );
            }
            return update;
        }
        update.command = self.command(pad, tool);
        update
    }

    /// 스틱과 십자 키 → 관절 속도나 도구 끝점 속도.
    fn command(&self, pad: &PadState, tool: &Mat3) -> Command {
        let [linear, rotation, joint] = self.settings.speeds[self.status.speed.index()];
        let (lx, ly) = (shape(pad.left[0]), shape(pad.left[1]));
        let (rx, ry) = (shape(pad.right[0]), shape(pad.right[1]));
        let (dx, dy) = (
            f64::from(pad.dpad[0]) * DPAD_SHARE,
            f64::from(pad.dpad[1]) * DPAD_SHARE,
        );
        match self.status.kind {
            // 왼 스틱 가로 J1, 세로 J2, 오른 스틱 세로 J3, 가로 J6, 십자 키 세로 J4, 가로 J5 (0043). 쪽은
            // [`JOINT_SIGNS`]다
            Kind::Joint => {
                let keys = [lx, ly, ry, dy, dx, rx];
                Command::Joint(std::array::from_fn(|k| keys[k] * JOINT_SIGNS[k] * joint))
            }
            Kind::Cartesian => {
                let (right, forward, up) = match self.status.frame {
                    Frame::Base => {
                        let (s, c) = self.settings.facing.sin_cos();
                        ([s, -c, 0.0], [c, s, 0.0], [0.0, 0.0, 1.0])
                    }
                    Frame::Tool => {
                        let column = |k: usize| [tool[0][k], tool[1][k], tool[2][k]];
                        let z = column(2);
                        (column(1), column(0), [-z[0], -z[1], -z[2]])
                    }
                };
                let mut twist = [0.0; 6];
                for k in 0..3 {
                    // 왼 스틱: 오른쪽·왼쪽, 멀리·가까이. 오른 스틱 세로: 위·아래
                    twist[k] = (lx * right[k] + ly * forward[k] + ry * up[k]) * linear;
                    // 오른 스틱 가로: 끝점을 둔 채 수직축 둘레로 (오른쪽으로 밀면 위에서 볼 때 시계 방향).
                    // 십자 키 세로: 앞뒤로 기울이기 (위를 누르면 도구 끝이 멀리), 가로: 좌우로 기울이기 (오른쪽을
                    // 누르면 도구 끝이 오른쪽)
                    twist[k + 3] = (-rx * up[k] + dy * right[k] - dx * forward[k]) * rotation;
                }
                Command::Tool(twist)
            }
        }
    }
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
/// 떨었다. 책상, 벽, 베이스 쪽(밖의 것)은 30 mm 창 그대로다. 서는 검사(여유)는 모든 짝이 같다
pub const SELF_WINDOW_MM: f32 = 8.0;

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
}

/// 지금 자세 `q`에서 관절 속도 `qd`로 반응 시간만큼 더 가고 가속 한계로 서는 길 위의 자세들이 여유 안에 드는지,
/// 30 mm 창 안에서 다가가는지 본다. 이미 여유 안에 있으면(예: 서고 난 자리) 멀어지는 쪽은 받는다.
///
/// 다가가는지는 짝마다 본다: 가장 가까운 짝 하나만 보면, 움직여도 거리가 그대로인 짝(예: 손목 안의 두 부품,
/// 11 mm)이 다가오는 책상을 가린다 (2026-11-29 시뮬레이션 시험에서 느려지지 않고 바로 섰다). 팔 자기 부품끼리는
/// [`SELF_WINDOW_MM`] 안에서만 본다. 느리게 하는 몫은 다가가는 짝마다 (지금 거리 - 여유) / (그 짝의 창 - 여유)이고,
/// 그 가운데 가장 작은 것이다.
pub fn assess(model: &Model, q: &[f64; 6], qd: &[f64; 6], acceleration: f64, seq: u64) -> Watch {
    let now = model.all_within(q, WINDOW_MM);
    let nearest = now.iter().map(|(_, d)| *d).fold(WINDOW_MM, f32::min);
    let mut watch = Watch {
        seq,
        stop: None,
        scale: 1.0,
        distance: nearest,
        approaching: false,
    };
    if qd.iter().all(|v| *v == 0.0) {
        return watch;
    }
    let ahead: [f64; 6] = std::array::from_fn(|k| q[k] + qd[k] * LOOK_AHEAD_S);
    let margin = model.margin();
    // 다가가는 짝마다 느리게 할 몫 (지금 그 짝의 창 밖이던 짝은 보지 않는다)
    let closing = model
        .all_within(&ahead, WINDOW_MM)
        .iter()
        .filter_map(|(contact, later)| {
            let window = if model.is_self(contact) {
                SELF_WINDOW_MM
            } else {
                WINDOW_MM
            };
            let before = now
                .iter()
                .find(|(known, _)| known == contact)
                .map_or(WINDOW_MM, |(_, d)| *d);
            (before < window && *later < before - APPROACH_MM)
                .then(|| f64::from((before - margin) / (window - margin)))
        })
        .reduce(f64::min);
    watch.approaching = closing.is_some();
    if nearest > margin || watch.approaching {
        let path: [f64; 6] = std::array::from_fn(|k| {
            qd[k] * REACTION_S + qd[k] * qd[k].abs() / (2.0 * acceleration)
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

/// 계산 스레드에 맡기는 일: 가장 최근의 (차례, 자세, 관절 속도)만 남긴다
type Mailbox = Arc<Mutex<Option<(u64, [f64; 6], [f64; 6])>>>;

enum GuardWork {
    Inline {
        model: Box<Model>,
        acceleration: f64,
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
    /// 맡긴 자리에서 바로 계산한다 (시험과 시뮬레이션: 박자마다 같은 답).
    pub fn inline(model: Model, acceleration: f64) -> Self {
        Self::with(GuardWork::Inline {
            model: Box::new(model),
            acceleration,
        })
    }

    /// 계산 스레드를 띄운다. 실행 루프 스레드가 아닌 곳에서 부른다 (새 스레드는 부른 스레드의 실시간 설정을
    /// 물려받는다). 이 값이 사라지면 스레드도 끝난다.
    pub fn spawn(model: Model, acceleration: f64) -> Result<Self, String> {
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
                        Some((seq, q, qd)) => {
                            let watch = assess(&model, &q, &qd, acceleration, seq);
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

    /// 지금 자세와 조그의 관절 속도를 맡긴다 (기다리지 않는다: 앞서 맡긴 것을 아직 보지 않았으면 새것으로 바꾼다).
    /// 차례를 돌려준다.
    pub fn watch(&mut self, q: &[f64; 6], qd: &[f64; 6]) -> u64 {
        self.seq += 1;
        match &mut self.work {
            GuardWork::Inline {
                model,
                acceleration,
            } => self.latest = Some(assess(model, q, qd, *acceleration, self.seq)),
            GuardWork::Thread { mailbox, .. } => {
                if let Ok(mut slot) = mailbox.try_lock() {
                    *slot = Some((self.seq, *q, *qd));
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

/// 아래팔이 선반에 앉아 있는가: J1 ~ J3이 쉬는 자세와 쉬는 자세 위를 잇는 곧은 길에서 `within` 안이다 (아래팔의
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

/// 조그 단계에 쓰는 것. 실행 명령이 만들어 순서에 넘긴다 (`Runner::set_jog`).
pub struct JogKit {
    pub settings: JogSettings,
    /// 도구 끝점을 단 기구학 (도구 기준의 축, 자세 남기기, 직교 조그의 관절 속도)
    pub kinematics: Kinematics,
    /// 쉬는 자세, 쉬는 자세 위, 홈 자세 [rad]
    pub rest: [f64; 6],
    pub rest_above: [f64; 6],
    pub home: [f64; 6],
    /// 선반에 앉았다고 보는 폭 [rad] (로봇 설정의 rest_contact.within_deg)
    pub seat_within: f64,
    /// 홈 자세로 갈 빠르기 (실행 루프의 한계에 곱한다. 순서의 speed_percent)
    pub home_speed: f64,
    pub guard: Guard,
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

/// 조그 단계: 박자마다 게임패드 상태를 조그 명령으로 바꿔 실행 루프에 넣고, 부딪힘 지킴이의 답으로 느리게 하거나
/// 세우고, 홈 버튼이면 홈 자세로 데려간다.
pub struct JogSession {
    pad: PadJog,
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
            doing: Doing::Jogging,
            shown,
            last_seq: 0,
            guarded: None,
            refused_by_loop: false,
            next_tick: 0.0,
            ticks: 0,
            notes: Vec::new(),
            seen: None,
        }
    }

    /// 기록에만 남길 것 (버튼 누름, LT를 쥠과 놓음, 다른 버튼, 떨림)을 가져간다.
    pub fn take_notes(&mut self) -> Vec<String> {
        std::mem::take(&mut self.notes)
    }

    /// 게임패드가 끊겼을 때 (0043): 조그든 홈 자세로 가는 중이든 감속해 세우고, 다시 붙으면 처음부터 조그를 받는다.
    pub fn pause<B: ServoBus>(&mut self, run: &mut RunLoop<B>) {
        run.stop();
        self.doing = Doing::Jogging;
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
            "조그 ({}): LT를 쥔 채 스틱과 십자 키로 움직인다. LT를 뗀 채 Y 관절↔직교, X 베이스↔도구, RB·LB 빠르기, \
             +는 조그 끝. LT를 쥔 채 홈 버튼은 홈 자세로. A는 지금 자세를 남긴다. B는 멈춤",
            self.shown.describe()
        )
    }

    /// 지금 조그 상태 (펜던트가 그대로 보인다).
    pub fn status(&self) -> JogStatus {
        self.pad.status()
    }

    /// 한 박자. 실행 루프의 [`RunLoop::tick`] 뒤에 부른다. `now`는 시작부터의 시간 [s]이다.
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
        let targets = run.targets();
        if targets.len() < 6 {
            return JogOutcome::Stop("조그에는 팔 관절 여섯을 다 켠다".to_owned());
        }
        let q: [f64; 6] = std::array::from_fn(|k| targets[k]);
        let on_shelf = seated(&q, &kit.rest, &kit.rest_above, kit.seat_within);
        let tool = kit.kinematics.forward(&q).rotation;
        self.note_inputs(&pad);
        let update = self.pad.update(&pad, on_shelf, &tool);
        for feel in &update.feels {
            let buzz = match feel {
                Feel::Count(n) => Buzz::Count(*n),
                Feel::Refused => Buzz::Refuse,
            };
            self.buzz(console, buzz);
        }
        if let Some(why) = update.refused {
            console.say(why);
        }
        let status = self.pad.status();
        if status != self.shown {
            self.shown = status;
            console.say(&format!("조그: {}", status.describe()));
        }
        if update.mark {
            console.say(&mark_text(&kit.kinematics, &q));
        }
        let held = pad.lt > DEADMAN;
        match std::mem::replace(&mut self.doing, Doing::Jogging) {
            Doing::Jogging => {
                return self.jog(run, console, kit, now, &q, on_shelf, update.command);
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
            Command::Finish => {
                if *run.mode() == Mode::Jogging {
                    self.halt(run);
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
            self.last_seq = kit.guard.watch(&ahead, &qd);
        }
        let watch = kit.guard.latest().cloned();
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
        match planner.request(run.targets(), &waypoints[index], kit.home_speed) {
            Ok(()) => self.doing = Doing::PlanningHome { waypoints, index },
            Err(e) => {
                self.buzz(console, Buzz::Refuse);
                console.say(&format!("홈 자세로 가는 궤적을 맡기지 못했다: {e}"));
            }
        }
    }
}

/// 직교 조그에서 지킴이에 맡길 관절 속도를 셀 때의 감쇠 (실행 루프와 같다)
const CARTESIAN_DAMPING: f64 = 0.02;

/// 두 자세가 같은가 (계산 끝자리는 봐준다).
fn same_pose(a: &[f64; 6], b: &[f64; 6]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() <= 1e-9)
}

/// A를 눌러 남기는 줄: 관절 각과 도구 끝점의 자리.
pub fn mark_text(kinematics: &Kinematics, q: &[f64; 6]) -> String {
    let angles: Vec<String> = q
        .iter()
        .map(|a| format!("{:.1}", a.to_degrees() + 0.0))
        .collect();
    let tcp = kinematics.tool_pose(q).position;
    format!(
        "자세 (A): J1~J6 {} ° | 끝점 x {:.1}, y {:.1}, z {:.1} mm",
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

    /// 로봇 설정의 처음 값 (0043): 책상 앞에서 팔을 보고, 느림 5 mm/s·3°/s·관절 2°/s
    fn settings() -> JogSettings {
        JogSettings::default()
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
        // 가운데로 돌아왔다가 밀면 움직인다: 느림의 관절 2°/s로 J1
        assert_eq!(
            joint(&jog.update(&held(|_| {}), false, &HOME_TOOL)),
            [0.0; 6]
        );
        let v = joint(&jog.update(&held(pushed), false, &HOME_TOOL));
        assert!(
            close(&v, &[2f64.to_radians(), 0.0, 0.0, 0.0, 0.0, 0.0]),
            "{v:?}"
        );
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
        let s = 2f64.to_radians();
        assert!(
            close(&v, &[s, s, -s, -s / 3.0, -s / 3.0, -s]),
            "{:?}",
            v.map(f64::to_degrees)
        );
    }

    /// 종류, 기준, 빠르기는 LT를 뗀 동안에만 바뀌고 순번만큼 떤다. LT를 쥔 채 누르면 길게 두 번.
    #[test]
    fn modes_change_only_while_lt_is_released() {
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
        // LT를 쥔 채 누르면 받지 않는다
        let update = press(&mut jog, button::Y, 1.0);
        assert_eq!(update.feels, [Feel::Refused]);
        assert!(update.refused.is_some());
        assert_eq!(jog.status().kind, Kind::Cartesian);
        assert_eq!(jog.status().describe(), "직교 조그 (도구 기준), 보통");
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

    /// 선반에 앉아 있으면 움직이는 키를 받지 않고 한 번 떤다 (가운데로 돌아와 다시 밀면 다시 떤다). 홈 버튼은 받는다.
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
        let lin = 5e-3;
        let rot = 3f64.to_radians();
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
        assert!(close(&v, &[5e-3, 0.0, 0.0, 0.0, 0.0, 0.0]), "{v:?}");
    }
}
