//! 게임패드 (0023의 8, 0034의 실행 명령, 0043의 조그): 컨트롤러 파이에 동글을 꽂은 무선 게임패드를 evdev로 읽고
//! 떨게 한다.
//!
//! 실행 명령에서는 사람이 팔 옆에서 쥐는 리모컨이다. 순서의 단계 사이에서는 버튼 둘만 뜻이 있다: A는 다음(시작,
//! 멈춤에서 넘어가기), B는 멈춤(언제든 그 자리에 서서 순서를 끝낸다). 조그 단계에서는 스틱, 트리거, 십자 키, 다른
//! 버튼도 쓴다 ([`crate::jog`]). 그래서 읽기 스레드는 누름(A, B)을 알리는 것과 따로, 모든 입력의 지금 상태를
//! [`PadShared`]에 늘 고쳐 둔다. 게임패드가 사라지면(끔, 배터리, 잠듦, 동글이 빠짐) 읽기가 ENODEV로 끝난다.
//!
//! 번호는 리눅스 입력 번호다. 8BitDo Ultimate 2C를 2.4 GHz 동글로 쓰면 커널의 xpad가 Xbox 360 게임패드로 잡아,
//! A는 BTN_SOUTH(304), B는 BTN_EAST(305), 홈은 316, LT는 축 2(0 ~ 255)다 (실물에서 봤다, docs/hardware.md, 0043).
//! 나머지는 xpad의 배치를 따른다: X 307, Y 308, LB 310, RB 311, − 314, + 315, 스틱 누름 317·318, 스틱 축 0·1(왼),
//! 3·4(오른, -32768 ~ 32767, 위가 -), RT 축 5, 십자 키 축 16·17(-1, 0, 1, 위가 -). 게임패드를 바꾸면 다시 본다.
//!
//! evdev는 리눅스에서만 돈다. 다른 운영 체제에서는 [`Gamepad::find`]가 오류를 내고, 실행 명령은 Enter만 쓴다.

use std::sync::atomic::{AtomicI32, AtomicU32, Ordering};

/// 게임패드 버튼 ([`PadState::buttons`]의 비트).
pub mod button {
    pub const A: u32 = 1 << 0;
    pub const B: u32 = 1 << 1;
    pub const X: u32 = 1 << 2;
    pub const Y: u32 = 1 << 3;
    pub const LB: u32 = 1 << 4;
    pub const RB: u32 = 1 << 5;
    /// − (보기)
    pub const MINUS: u32 = 1 << 6;
    /// + (시작)
    pub const PLUS: u32 = 1 << 7;
    /// 가운데의 홈
    pub const HOME: u32 = 1 << 8;
    pub const LEFT_STICK: u32 = 1 << 9;
    pub const RIGHT_STICK: u32 = 1 << 10;
}

/// 게임패드 입력의 지금 상태. 스틱은 -1 ~ 1(오른쪽과 위가 +), 트리거는 0 ~ 1, 십자 키는 -1, 0, 1(오른쪽과 위가 +)이다.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PadState {
    /// 왼 스틱 [가로, 세로]
    pub left: [f64; 2],
    /// 오른 스틱 [가로, 세로]
    pub right: [f64; 2],
    /// 십자 키 [가로, 세로]
    pub dpad: [i32; 2],
    pub lt: f64,
    pub rt: f64,
    /// 누르고 있는 버튼 ([`button`]의 비트)
    pub buttons: u32,
    /// [`button`]에 없는 버튼(★, 뒤 버튼 같은 것)을 누른 횟수와 마지막에 누른 것의 번호. 조그는 쓰지 않고 기록에만
    /// 남긴다 (2026-11-29 조그 중에 동글이 혼자 다시 붙었을 때 바로 앞에 무엇을 눌렀는지 알 수 없었다)
    pub others: u32,
    pub other_code: u16,
}

/// 버튼 비트들의 이름 (기록에 쓴다).
pub fn button_names(bits: u32) -> Vec<&'static str> {
    const NAMES: [(u32, &str); 11] = [
        (button::A, "A"),
        (button::B, "B"),
        (button::X, "X"),
        (button::Y, "Y"),
        (button::LB, "LB"),
        (button::RB, "RB"),
        (button::MINUS, "−"),
        (button::PLUS, "+"),
        (button::HOME, "홈"),
        (button::LEFT_STICK, "왼 스틱 누름"),
        (button::RIGHT_STICK, "오른 스틱 누름"),
    ];
    NAMES
        .iter()
        .filter(|(bit, _)| bits & bit != 0)
        .map(|(_, name)| *name)
        .collect()
}

const EV_KEY: u16 = 0x01;
const EV_ABS: u16 = 0x03;
const BTN_SOUTH: u16 = 0x130;
const BTN_EAST: u16 = 0x131;
/// 버튼 번호와 [`button`]의 비트
const BUTTONS: [(u16, u32); 11] = [
    (304, button::A),
    (305, button::B),
    (307, button::X),
    (308, button::Y),
    (310, button::LB),
    (311, button::RB),
    (314, button::MINUS),
    (315, button::PLUS),
    (316, button::HOME),
    (317, button::LEFT_STICK),
    (318, button::RIGHT_STICK),
];
/// 축 번호와 [`PadShared`]의 자리: 왼 스틱 가로·세로, LT, 오른 스틱 가로·세로, RT, 십자 키 가로·세로
const AXES: [u16; 8] = [0, 1, 2, 3, 4, 5, 16, 17];
/// 스틱 축의 가장 큰 값 (xpad), 트리거의 가장 큰 값
const STICK_MAX: f64 = 32767.0;
const TRIGGER_MAX: f64 = 255.0;

/// 읽기 스레드가 이벤트마다 고치고 실행 루프가 박자마다 읽는 게임패드 상태. 잠그지 않는다 (실행 루프가 기다리지
/// 않게). 축마다 따로 고쳐서, 한 박자에 읽은 값이 서로 다른 이벤트 사이의 것일 수 있다 (사람 손의 빠르기에 견주면
/// 한 박자 10 ms는 작다).
#[derive(Debug, Default)]
pub struct PadShared {
    /// 날 값: [`AXES`] 순서
    axes: [AtomicI32; 8],
    buttons: AtomicU32,
    /// [`BUTTONS`]에 없는 버튼을 누른 횟수와 마지막 번호 ([`PadState::others`])
    others: AtomicU32,
    other_code: AtomicU32,
}

impl PadShared {
    pub fn new() -> Self {
        Self::default()
    }

    /// 입력 이벤트 하나(종류, 번호, 값)를 상태에 반영한다. 모르는 이벤트는 버린다.
    pub fn apply(&self, kind: u16, code: u16, value: i32) {
        match kind {
            EV_KEY => {
                if let Some(&(_, bit)) = BUTTONS.iter().find(|(known, _)| *known == code) {
                    // 1은 누름, 2는 누르고 있는 동안의 되풀이, 0은 뗌
                    if value == 0 {
                        self.buttons.fetch_and(!bit, Ordering::Relaxed);
                    } else {
                        self.buttons.fetch_or(bit, Ordering::Relaxed);
                    }
                } else if value == 1 {
                    self.other_code.store(u32::from(code), Ordering::Relaxed);
                    self.others.fetch_add(1, Ordering::Release);
                }
            }
            EV_ABS => {
                if let Some(index) = AXES.iter().position(|known| *known == code) {
                    self.axes[index].store(value, Ordering::Relaxed);
                }
            }
            _ => {}
        }
    }

    /// 지금 상태 (단위를 맞춘 값).
    pub fn state(&self) -> PadState {
        let raw: [i32; 8] = std::array::from_fn(|i| self.axes[i].load(Ordering::Relaxed));
        let stick = |value: i32| (f64::from(value) / STICK_MAX).clamp(-1.0, 1.0);
        let trigger = |value: i32| (f64::from(value) / TRIGGER_MAX).clamp(0.0, 1.0);
        PadState {
            left: [stick(raw[0]), -stick(raw[1])],
            right: [stick(raw[3]), -stick(raw[4])],
            dpad: [raw[6].signum(), -raw[7].signum()],
            lt: trigger(raw[2]),
            rt: trigger(raw[5]),
            buttons: self.buttons.load(Ordering::Relaxed),
            others: self.others.load(Ordering::Acquire),
            other_code: u16::try_from(self.other_code.load(Ordering::Relaxed)).unwrap_or(0),
        }
    }

    /// 모든 입력을 뗀 상태로 돌린다 (게임패드가 끊겼을 때: 잡고 있던 LT가 남지 않게). 다른 버튼을 누른 횟수는
    /// 그대로 둔다 (늘어난 것만 기록한다).
    pub fn clear(&self) {
        for axis in &self.axes {
            axis.store(0, Ordering::Relaxed);
        }
        self.buttons.store(0, Ordering::Relaxed);
    }
}

/// 버튼 하나를 누른 뜻.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Press {
    /// A: 다음 (시작, 멈춤에서 넘어가기)
    Next,
    /// B: 멈춤 (언제든 그 자리에 서서 끝낸다)
    Stop,
}

/// 떨림의 모양.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Buzz {
    /// 짧게 한 번: 게임패드가 붙었다 (시작할 때)
    Ready,
    /// 짧게 두 번: 사람이 A를 누를 차례다 (멈춤)
    Turn,
    /// 길게 한 번: 순서가 끝났다 (마쳤거나 섰다), 조그가 섰다. 화면을 본다
    End,
    /// 짧게 n번: 조그의 종류, 기준, 빠르기를 바꾼 뒤 그 순번 (0043의 손으로 알기)
    Count(u8),
    /// 길게 두 번: 받지 않은 누름 (0043)
    Refuse,
    /// 아주 짧게 한 번: 부딪힐 것에 다가가 조그가 느려지는 동안 거리에 따라 거듭 튼다 (주차 센서, 0043)
    Tick,
    /// 길게 세 번: 꺼도 된다 (끄기를 마쳤다, 0047의 2). 서보 전원의 + 플러그를 빼고 멀티탭을 끈다
    PowerOff,
}

/// 떨림 효과: 짧은 것, 긴 것, 거절, 톡, 틈을 둔 긴 것
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Effect {
    Pulse,
    Long,
    Refuse,
    Tick,
    LongApart,
}

/// 떨림 효과마다 한 번 떠는 길이와 그 앞에 쉬는 틈 (ms). 여러 번 틀면 틈을 두고 거듭 떤다
const PULSE_MS: u16 = 150;
const PULSE_GAP_MS: u16 = 120;
const LONG_MS: u16 = 700;
const LONG_GAP_MS: u16 = 300;
const REFUSE_MS: u16 = 400;
const REFUSE_GAP_MS: u16 = 200;
const TICK_MS: u16 = 50;

impl Effect {
    /// (떠는 길이, 그 앞에 쉬는 틈) [ms]
    fn timing(self) -> (u16, u16) {
        match self {
            Effect::Pulse => (PULSE_MS, PULSE_GAP_MS),
            Effect::Long => (LONG_MS, 0),
            Effect::Refuse => (REFUSE_MS, REFUSE_GAP_MS),
            Effect::Tick => (TICK_MS, 0),
            Effect::LongApart => (LONG_MS, LONG_GAP_MS),
        }
    }
}

impl Buzz {
    /// 어느 효과를 몇 번 트는지.
    fn plan(self) -> (Effect, u16) {
        match self {
            Buzz::Ready => (Effect::Pulse, 1),
            Buzz::Turn => (Effect::Pulse, 2),
            Buzz::End => (Effect::Long, 1),
            Buzz::Count(n) => (Effect::Pulse, u16::from(n.max(1))),
            Buzz::Refuse => (Effect::Refuse, 2),
            Buzz::Tick => (Effect::Tick, 1),
            Buzz::PowerOff => (Effect::LongApart, 3),
        }
    }

    /// 기록에 쓰는 이름.
    pub fn describe(self) -> String {
        match self {
            Buzz::Ready => "짧게 한 번".to_owned(),
            Buzz::Turn => "짧게 두 번".to_owned(),
            Buzz::End => "길게 한 번".to_owned(),
            Buzz::Count(n) => format!("짧게 {n}번"),
            Buzz::Refuse => "길게 두 번 (받지 않음)".to_owned(),
            Buzz::Tick => "톡".to_owned(),
            Buzz::PowerOff => "길게 세 번 (꺼도 된다)".to_owned(),
        }
    }

    /// 틀고 나서 다 떨 때까지 걸리는 시간 (ms).
    pub fn total_ms(self) -> u64 {
        let (effect, count) = self.plan();
        let (length, gap) = effect.timing();
        u64::from(length + gap) * u64::from(count)
    }
}

/// 입력 이벤트 하나(종류, 번호, 값)를 누름으로 바꾼다. 누를 때(값 1)만 센다: 뗄 때(0)와 누르고 있을 때의
/// 되풀이(2)는 버린다.
pub fn press_of(kind: u16, code: u16, value: i32) -> Option<Press> {
    match (kind, code, value) {
        (EV_KEY, BTN_SOUTH, 1) => Some(Press::Next),
        (EV_KEY, BTN_EAST, 1) => Some(Press::Stop),
        _ => None,
    }
}

#[cfg(target_os = "linux")]
mod device {
    use std::io;
    use std::path::{Path, PathBuf};
    use std::thread;
    use std::time::{Duration, Instant};

    use std::sync::Arc;

    use evdev::{Device, FFEffect, FFEffectCode, FFEffectData, FFEffectKind, FFReplay, FFTrigger};

    use super::{Buzz, Effect, PadShared, Press, press_of};

    /// 게임패드를 찾는 곳: 이름이 [`SUFFIX`]로 끝나는 링크가 게임패드의 입력 장치다.
    const BY_ID: &str = "/dev/input/by-id";
    const SUFFIX: &str = "-event-joystick";
    const HINT: &str = "게임패드를 켠다 (동글은 컨트롤러 파이에 꽂혀 있어야 한다)";
    const ENODEV: i32 = 19;
    /// 올리는 떨림 효과 (이 순서로 [`Gamepad::effects`]에 둔다)
    const EFFECTS: [Effect; 5] = [
        Effect::Pulse,
        Effect::Long,
        Effect::Refuse,
        Effect::Tick,
        Effect::LongApart,
    ];

    /// 연 게임패드: 읽기는 [`Gamepad::wait_press`]로 하다가 [`Gamepad::spawn`]으로 스레드에 넘기고, 떨림은 이쪽에
    /// 남는다 (떨림 효과는 장치 파일을 따로 복제해 쥔다).
    pub struct Gamepad {
        name: String,
        path: PathBuf,
        device: Option<Device>,
        /// 떨림 효과 ([`EFFECTS`] 순서). 효과마다 앞에 쉬는 틈이 있어 여러 번 틀면 그만큼 떤다
        effects: Vec<Option<FFEffect>>,
        /// 마지막에 튼 떨림이 끝나는 때. 놓을 때 여기까지 기다린다 (아래 Drop)
        buzz_until: Option<Instant>,
    }

    impl Gamepad {
        /// `/dev/input/by-id/`에서 게임패드(이름이 `-event-joystick`으로 끝나는 첫 장치)를 찾아 연다.
        pub fn find() -> Result<Self, String> {
            let entries = std::fs::read_dir(BY_ID)
                .map_err(|e| format!("{BY_ID}를 읽지 못했다: {e}. {HINT}"))?;
            let mut paths: Vec<PathBuf> = entries
                .filter_map(Result::ok)
                .map(|entry| entry.path())
                .filter(|path| {
                    path.file_name()
                        .and_then(|name| name.to_str())
                        .is_some_and(|name| name.ends_with(SUFFIX))
                })
                .collect();
            paths.sort();
            let path = paths
                .into_iter()
                .next()
                .ok_or_else(|| format!("게임패드가 없다 ({BY_ID}/*{SUFFIX}). {HINT}"))?;
            Self::open(&path)
        }

        /// 이 경로의 게임패드를 열고, 떨 수 있다고 답하면 떨림 효과를 올린다.
        pub fn open(path: &Path) -> Result<Self, String> {
            let mut device = Device::open(path)
                .map_err(|e| format!("게임패드 {}를 열지 못했다: {e}", path.display()))?;
            let name = device.name().unwrap_or("이름 없음").to_owned();
            let rumbles = device
                .supported_ff()
                .is_some_and(|ff| ff.contains(FFEffectCode::FF_RUMBLE));
            let effects = EFFECTS
                .iter()
                .map(|effect| {
                    let (length, gap) = effect.timing();
                    rumbles
                        .then(|| upload(&mut device, length, gap).ok())
                        .flatten()
                })
                .collect();
            Ok(Self {
                name,
                path: path.to_owned(),
                device: Some(device),
                effects,
                buzz_until: None,
            })
        }

        pub fn name(&self) -> &str {
            &self.name
        }

        pub fn path(&self) -> &Path {
            &self.path
        }

        /// 게임패드가 떨 수 있다고 답해 떨림 효과를 올렸다 (실제로 떨리는지는 사람이 본다).
        pub fn rumbles(&self) -> bool {
            self.effects.iter().all(Option::is_some)
        }

        /// A나 B를 누를 때까지 기다린다. 게임패드가 사라지면 오류다.
        pub fn wait_press(&mut self) -> Result<Press, String> {
            let device = self.device.as_mut().ok_or("게임패드 읽기를 이미 넘겼다")?;
            loop {
                let events = device.fetch_events().map_err(gone_text)?;
                for event in events {
                    if let Some(press) = press_of(event.event_type().0, event.code(), event.value())
                    {
                        return Ok(press);
                    }
                }
            }
        }

        /// 읽기를 스레드로 넘긴다: 이벤트마다 `shared`의 상태를 고치고, A나 B를 누를 때마다 `press`를 부르고,
        /// 게임패드가 사라지면 상태를 뗀 것으로 돌리고 `gone`을 부르고 끝난다.
        pub fn spawn(
            &mut self,
            shared: Arc<PadShared>,
            mut press: impl FnMut(Press) + Send + 'static,
            gone: impl FnOnce(String) + Send + 'static,
        ) -> Result<(), String> {
            let mut device = self.device.take().ok_or("게임패드 읽기를 이미 넘겼다")?;
            // 넘기기 전의 상태에서 시작한다 (이미 누르고 있는 버튼, 기운 스틱)
            if let Ok(keys) = device.get_key_state() {
                for key in keys.iter() {
                    shared.apply(super::EV_KEY, key.code(), 1);
                }
            }
            if let Ok(axes) = device.get_abs_state() {
                for &code in &super::AXES {
                    if let Some(info) = axes.get(usize::from(code)) {
                        shared.apply(super::EV_ABS, code, info.value);
                    }
                }
            }
            thread::Builder::new()
                .name("gamepad".to_owned())
                .spawn(move || {
                    crate::system::make_background_thread();
                    loop {
                        match device.fetch_events() {
                            Ok(events) => {
                                for event in events {
                                    let (kind, code, value) =
                                        (event.event_type().0, event.code(), event.value());
                                    shared.apply(kind, code, value);
                                    if let Some(pressed) = press_of(kind, code, value) {
                                        press(pressed);
                                    }
                                }
                            }
                            Err(error) => {
                                shared.clear();
                                gone(gone_text(error));
                                return;
                            }
                        }
                    }
                })
                .map(|_| ())
                .map_err(|e| format!("게임패드 스레드를 띄우지 못했다: {e}"))
        }

        /// 떤다. 떨지 못하면 그냥 둔다 (떨림이 없거나 게임패드가 사라졌다).
        pub fn buzz(&mut self, buzz: Buzz) {
            let (effect, count) = buzz.plan();
            let Some(index) = EFFECTS.iter().position(|known| *known == effect) else {
                return;
            };
            let Some(Some(effect)) = self.effects.get_mut(index) else {
                return;
            };
            if effect.play(i32::from(count)).is_ok() {
                self.buzz_until = Some(Instant::now() + Duration::from_millis(buzz.total_ms()));
            }
        }
    }

    impl Drop for Gamepad {
        /// 틀어 둔 떨림이 끝날 때까지 기다린 뒤 놓는다. 떨림 효과를 놓으면(EVIOCRMFF) 커널이 도는 떨림을 바로
        /// 끊는데, 순서가 끝날 때의 긴 떨림은 틀자마자 프로그램이 끝나 느껴지지 않았다 (2026-11-28 hori1).
        fn drop(&mut self) {
            if let Some(until) = self.buzz_until {
                thread::sleep(until.saturating_duration_since(Instant::now()));
            }
        }
    }

    /// 두 모터를 3/4 세기로 `length_ms` 동안 떠는 효과. `delay_ms`는 틀 때마다 앞에 쉬는 틈이다.
    fn upload(device: &mut Device, length_ms: u16, delay_ms: u16) -> io::Result<FFEffect> {
        device.upload_ff_effect(FFEffectData {
            direction: 0,
            trigger: FFTrigger::default(),
            replay: FFReplay {
                length: length_ms,
                delay: delay_ms,
            },
            kind: FFEffectKind::Rumble {
                strong_magnitude: 0xC000,
                weak_magnitude: 0xC000,
            },
        })
    }

    fn gone_text(error: io::Error) -> String {
        if error.raw_os_error() == Some(ENODEV) {
            "게임패드가 끊겼다 (꺼졌거나 잠들었거나 동글이 빠졌다)".to_owned()
        } else {
            format!("게임패드를 읽지 못했다: {error}")
        }
    }
}

#[cfg(not(target_os = "linux"))]
mod device {
    use std::convert::Infallible;
    use std::path::Path;
    use std::sync::Arc;

    use super::{Buzz, PadShared, Press};

    /// 리눅스가 아니면 게임패드를 읽지 않는다: 값을 만들 수 없는 꼴이라 아래 메서드는 불리지 않는다.
    pub struct Gamepad {
        never: Infallible,
    }

    impl Gamepad {
        pub fn find() -> Result<Self, String> {
            Err("게임패드는 리눅스(컨트롤러 파이)에서만 읽는다".to_owned())
        }

        pub fn name(&self) -> &str {
            match self.never {}
        }

        pub fn path(&self) -> &Path {
            match self.never {}
        }

        pub fn rumbles(&self) -> bool {
            match self.never {}
        }

        pub fn wait_press(&mut self) -> Result<Press, String> {
            match self.never {}
        }

        pub fn spawn(
            &mut self,
            _shared: Arc<PadShared>,
            _press: impl FnMut(Press) + Send + 'static,
            _gone: impl FnOnce(String) + Send + 'static,
        ) -> Result<(), String> {
            match self.never {}
        }

        pub fn buzz(&mut self, _buzz: Buzz) {
            match self.never {}
        }
    }
}

pub use device::Gamepad;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_and_b_count_and_only_when_pressed() {
        assert_eq!(press_of(EV_KEY, BTN_SOUTH, 1), Some(Press::Next));
        assert_eq!(press_of(EV_KEY, BTN_EAST, 1), Some(Press::Stop));
        // 누르고 있는 동안의 되풀이와 뗄 때는 세지 않는다
        for value in [0, 2] {
            assert_eq!(press_of(EV_KEY, BTN_SOUTH, value), None);
            assert_eq!(press_of(EV_KEY, BTN_EAST, value), None);
        }
        // X(307), Y(308), LB(310), RB(311), 홈(316)은 쓰지 않는다
        for code in [307, 308, 310, 311, 316] {
            assert_eq!(press_of(EV_KEY, code, 1), None);
        }
        // 트리거(축 2, 5), 십자 키(축 16, 17), 스틱(축 0, 1, 3, 4)도 쓰지 않는다
        for code in [2, 5, 16, 17, 0, 1, 3, 4] {
            assert_eq!(press_of(0x03, code, 255), None);
        }
    }

    #[test]
    fn buzz_lengths_cover_every_pulse() {
        // 짧게 한 번은 틈 120 ms + 150 ms, 두 번은 그 두 배, 길게 한 번은 700 ms다
        assert_eq!(Buzz::Ready.total_ms(), 270);
        assert_eq!(Buzz::Turn.total_ms(), 540);
        assert_eq!(Buzz::End.total_ms(), 700);
        assert_eq!(Buzz::Count(3).total_ms(), 810);
        // 거절은 틈 200 ms + 400 ms를 두 번, 톡은 50 ms
        assert_eq!(Buzz::Refuse.total_ms(), 1200);
        assert_eq!(Buzz::Tick.total_ms(), 50);
        // 꺼도 된다는 틈 300 ms + 700 ms를 세 번
        assert_eq!(Buzz::PowerOff.total_ms(), 3000);
    }

    /// 이벤트가 상태를 고친다: 스틱은 -1 ~ 1(위가 +), 트리거는 0 ~ 1, 십자 키는 위가 +, 버튼은 누르는 동안만.
    #[test]
    fn events_update_the_pad_state() {
        let shared = PadShared::new();
        assert_eq!(shared.state(), PadState::default());
        shared.apply(EV_ABS, 0, 32767); // 왼 스틱 오른쪽 끝
        shared.apply(EV_ABS, 1, -32768); // 왼 스틱 위 끝
        shared.apply(EV_ABS, 4, 16384); // 오른 스틱 반쯤 아래
        shared.apply(EV_ABS, 2, 255); // LT 끝까지
        shared.apply(EV_ABS, 17, -1); // 십자 키 위
        shared.apply(EV_ABS, 16, 1); // 십자 키 오른쪽
        shared.apply(EV_KEY, 316, 1); // 홈
        shared.apply(EV_KEY, 315, 1); // +
        shared.apply(EV_KEY, 315, 2); // 누르고 있는 동안의 되풀이
        let state = shared.state();
        assert_eq!(state.left, [1.0, 1.0]);
        assert!((state.right[1] + 0.5).abs() < 1e-3, "{state:?}");
        assert_eq!(state.lt, 1.0);
        assert_eq!(state.dpad, [1, 1]);
        assert_eq!(state.buttons, button::HOME | button::PLUS);
        shared.apply(EV_KEY, 316, 0);
        assert_eq!(shared.state().buttons, button::PLUS);
        // 모르는 축은 버린다. 모르는 버튼은 누를 때만 세고 마지막 번호를 남긴다 (기록에 쓴다)
        shared.apply(EV_ABS, 9, 100);
        shared.apply(EV_KEY, 999, 1);
        shared.apply(EV_KEY, 999, 2);
        shared.apply(EV_KEY, 999, 0);
        let state = shared.state();
        assert_eq!(state.buttons, button::PLUS);
        assert_eq!((state.others, state.other_code), (1, 999));
        // 끊기면 모두 뗀 상태로 돌린다 (센 것은 그대로)
        shared.clear();
        assert_eq!(
            shared.state(),
            PadState {
                others: 1,
                other_code: 999,
                ..PadState::default()
            }
        );
    }
}
