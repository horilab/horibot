//! 열 (docs/decisions/0032-run-loop.md의 온도): 서보 온도와 전압의 판단 값, 그리고 쉬는 까닭이 사는 곳.
//!
//! - 판단 값: 서보마다 최근 [`READING_TICKS`]번 읽은 값의 가운데 값이다 (둘 다 한두 박자씩 튀어 읽힌다). 토크가 켜진
//!   동안은 실행 루프가 박자마다, 꺼진 동안은 동작 층의 꺼짐 읽기가 같은 창([`Monitor`])에 넣는다. 실행 루프의 판단,
//!   토크를 켜기 전 점검([`crate::joints::Joints::check_all_ready`]), 상태의 온도와 열 칸이 모두 이 값을 본다. 읽은
//!   값 그대로는 기록에 남는다.
//! - 쉬기: 가장 뜨거운 서보가 쉬는 기준에 닿으면 쉬는 까닭을 걸고([`Monitor::rest`]), 알림 기준 아래로 식으면 푼다
//!   ([`Monitor::recover`]). 걸린 동안 무엇을 세우고 무엇을 받을지는 창을 쥔 쪽이 정한다: 실행 루프는 마지막 보호로
//!   세우고 받지 않으며, 동작 층이 허락한 움직임만 지나간다 ([`crate::runloop::RunLoop::pass_heat`]).
//! - 열 모형의 자리: 관절마다 데워지고 식는 모형(실측 기록으로 맞춘 값)은 이 모듈에 붙인다. [`Monitor::observe`]가
//!   박자마다 받는 서보 상태(부하, 토크 스위치, 온도)가 모형의 입력이고, "기준까지 남은 시간"과 "이 길을 가면 얼마나
//!   오르나"가 모형의 출력이다. 셈 자체는 로봇 모듈과 같이 쓰게 크레이트로 뗀다.

use std::collections::VecDeque;

use crate::joints::Snapshot;
use crate::settings::LoopSettings;

/// 서보 온도와 전압은 최근 이만큼 읽은 값(실행 루프의 박자로 100 Hz에서 약 1초)의 가운데 값으로 보고, 창이 다 찬
/// 뒤에야 판단한다. 둘 다 한두 박자씩 튀어 읽힌다:
///
/// - 온도: 2026-11-18 실물 J5는 실제 35~38°C인데 많게는 76°C로 읽혔다 (움직인 박자의 약 3 %, 잇달아 많아야 3박자,
///   이만큼의 박자 안에 많아야 13번. 같은 박자의 위치, 전압, 전류, 상태 바이트는 멀쩡했다). 2026-11-13 맨 서보 확인
///   기록에도 34°C가 많게는 128°C로 읽힌 줄이 있다. 2026-11-28 처음 전원(순서 셋, 서보 7개)에서는 버틸 때도 튀었고,
///   잇달아 많아야 3박자, 이만큼의 박자 안에 많아야 13번이었다.
/// - 전압: 2026-11-28 처음 전원에서 J4 ~ J6과 그리퍼(STS3215)가 12 V를 많게는 9.4 V로 읽었다 (잇달아 많아야 2박자,
///   이만큼의 박자 안에 많아야 4번. 그 박자의 전류와 부하는 평소와 같았다). 가운데 값으로는 가장 낮아도 11.7 V였다.
///
/// 가운데 값이 틀리려면 창의 반 넘게(51번) 튀어야 한다. 실제 온도는 몇 분에 걸쳐 오르고 전압 알림은 오래 낮은
/// 전원을 알리는 것이라, 창의 반만큼 늦게 알아도 된다 (실행 루프의 박자로 약 0.5초, 꺼짐의 읽기로 약 5초).
pub const READING_TICKS: usize = 101;

/// 온도 기준 [°C] (로봇 설정의 `[run_loop]`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    /// 알림 기준: 닿으면 알리고, 쉬던 팔은 이 아래로 식어야 쉬기를 푼다
    pub warn: f64,
    /// 쉬는 기준: 닿으면 쉰다
    pub rest: f64,
}

impl Limits {
    pub fn of(settings: &LoopSettings) -> Self {
        Self {
            warn: settings.temperature_warn,
            rest: settings.temperature_rest,
        }
    }
}

/// 가장 뜨거운 서보의 판단 값이 기준의 어디에 있는가.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Level {
    /// 알림 기준 아래
    Normal,
    /// 알림 기준 이상, 쉬는 기준 아래
    Warn,
    /// 쉬는 기준 이상
    Rest,
}

/// 서보 하나의 최근에 읽은 온도 [°C]와 전압 [0.1 V] (오래된 것부터 [`READING_TICKS`]개까지).
#[derive(Debug, Clone)]
struct Window {
    id: u8,
    temperature: VecDeque<i32>,
    voltage: VecDeque<i32>,
}

impl Window {
    fn push(&mut self, state: &Snapshot) {
        for (window, value) in [
            (&mut self.temperature, state.temperature),
            (&mut self.voltage, state.voltage),
        ] {
            if window.len() == READING_TICKS {
                window.pop_front();
            }
            window.push_back(value);
        }
    }

    fn full(&self) -> bool {
        self.temperature.len() == READING_TICKS
    }
}

/// 서보마다의 판단 창과 쉬는 까닭.
#[derive(Debug, Clone, Default)]
pub struct Monitor {
    windows: Vec<Window>,
    /// 서보마다 판단에 쓰는 온도 [°C]: 최근 온도의 가운데 값 (마지막에 넣은 상태와 같은 순서)
    temperatures: Vec<(u8, i32)>,
    /// 서보마다 판단에 쓰는 전압 [0.1 V]: 최근 전압의 가운데 값 (같은 순서)
    voltages: Vec<(u8, i32)>,
    /// 마지막에 넣은 모든 서보의 창이 찼다
    settled: bool,
    /// 서보가 뜨거워 쉬는 까닭
    resting: Option<String>,
}

impl Monitor {
    pub fn new() -> Self {
        Self::default()
    }

    /// 새로 읽은 상태의 온도와 전압을 쌓고, 서보마다 판단 값(최근 값의 가운데 값)을 다시 낸다. 창은 실제로 읽은
    /// 값으로만 채운다: 첫 값 하나로 창을 채우면 그 값이 튀었을 때 창 전체가 튄 값이 된다.
    pub fn observe(&mut self, states: &[(u8, Snapshot)]) {
        let mut temperatures = Vec::with_capacity(states.len());
        let mut voltages = Vec::with_capacity(states.len());
        let mut settled = true;
        for (id, state) in states {
            let index = match self.windows.iter().position(|known| known.id == *id) {
                Some(index) => index,
                None => {
                    self.windows.push(Window {
                        id: *id,
                        temperature: VecDeque::with_capacity(READING_TICKS),
                        voltage: VecDeque::with_capacity(READING_TICKS),
                    });
                    self.windows.len() - 1
                }
            };
            let window = &mut self.windows[index];
            window.push(state);
            temperatures.push((*id, median(&window.temperature)));
            voltages.push((*id, median(&window.voltage)));
            settled &= window.full();
        }
        self.temperatures = temperatures;
        self.voltages = voltages;
        self.settled = settled;
    }

    /// 읽은 값을 버린다 (서보가 답하지 않는다: 서보 전원이 돌아오면 새로 읽은 값으로 다시 채운다). 쉬는 까닭은 둔다.
    pub fn forget_readings(&mut self) {
        self.windows.clear();
        self.temperatures.clear();
        self.voltages.clear();
        self.settled = false;
    }

    /// 서보마다 판단에 쓰는 온도 [°C] (마지막에 넣은 상태와 같은 순서). 창이 차기 전에는 그때까지 읽은 값의 가운데
    /// 값이다.
    pub fn temperatures(&self) -> &[(u8, i32)] {
        &self.temperatures
    }

    /// 서보 하나의 판단에 쓰는 온도 [°C]. 읽은 적이 없으면 없다.
    pub fn temperature_of(&self, id: u8) -> Option<i32> {
        value_of(&self.temperatures, id)
    }

    /// 서보 하나의 판단에 쓰는 전압 [0.1 V]. 읽은 적이 없으면 없다.
    pub fn voltage_of(&self, id: u8) -> Option<i32> {
        value_of(&self.voltages, id)
    }

    /// 서보마다 (ID, 판단 온도 [°C], 판단 전압 [0.1 V]).
    pub fn judged(&self) -> impl Iterator<Item = (u8, i32, i32)> + '_ {
        self.temperatures
            .iter()
            .zip(&self.voltages)
            .map(|(&(id, temperature), &(_, voltage))| (id, temperature, voltage))
    }

    /// 마지막에 넣은 모든 서보의 판단 창([`READING_TICKS`])이 다 찼다. 그 전에는 쉬지도 알리지도 않는다: 몇 번만 읽은
    /// 가운데 값은 튀어 읽힌 값 하나에 흔들린다 (2026-11-28 처음 전원: 토크를 켜며 처음 읽은 J6이 45°C로 튀어, 그 값으로
    /// 창을 채우던 때 어깨 버티기가 시작하지 않았다).
    pub fn settled(&self) -> bool {
        self.settled
    }

    /// 가장 뜨거운 서보와 판단에 쓰는 그 온도 [°C].
    pub fn hottest(&self) -> Option<(u8, i32)> {
        self.temperatures
            .iter()
            .copied()
            .max_by_key(|&(_, temperature)| temperature)
    }

    /// 가장 뜨거운 서보, 그 온도 [°C], 기준의 어디인지. 판단 창이 차기 전에는 없다.
    pub fn level(&self, limits: &Limits) -> Option<(u8, i32, Level)> {
        if !self.settled {
            return None;
        }
        let (id, temperature) = self.hottest()?;
        let level = if f64::from(temperature) >= limits.rest {
            Level::Rest
        } else if f64::from(temperature) >= limits.warn {
            Level::Warn
        } else {
            Level::Normal
        };
        Some((id, temperature, level))
    }

    /// 서보가 뜨거워 쉬는 까닭.
    pub fn resting(&self) -> Option<&str> {
        self.resting.as_deref()
    }

    /// 쉬는 까닭을 건다 (쉬는 기준에 닿았다).
    pub fn rest(&mut self, why: String) {
        self.resting = Some(why);
    }

    /// 쉬기를 푼다 (알림 기준 아래로 식었다).
    pub fn recover(&mut self) {
        self.resting = None;
    }

    /// 상태에 낼 열 상태: 쉬는 까닭이 걸렸거나 쉬는 기준 이상이면 쉬기, 알림 기준 이상이면 알림, 아니면 정상. 판단
    /// 창이 차기 전에는 걸린 까닭만 본다.
    pub fn state(&self, limits: &Limits) -> Level {
        if self.resting.is_some() {
            return Level::Rest;
        }
        self.level(limits)
            .map_or(Level::Normal, |(_, _, level)| level)
    }
}

fn value_of(values: &[(u8, i32)], id: u8) -> Option<i32> {
    values
        .iter()
        .find(|(known, _)| *known == id)
        .map(|&(_, value)| value)
}

/// 가운데 값 (짝수 개면 위쪽 가운데). 비어 있으면 0이다.
fn median(values: &VecDeque<i32>) -> i32 {
    if values.is_empty() {
        return 0;
    }
    let mut sorted: Vec<i32> = values.iter().copied().collect();
    let middle = sorted.len() / 2;
    *sorted.select_nth_unstable(middle).1
}

#[cfg(test)]
mod tests {
    use horibot_servo::feetech::registers::Fault;

    use super::*;

    fn state(temperature: i32, voltage: i32) -> Snapshot {
        Snapshot {
            torque_enable: 0,
            acceleration: 0,
            goal_position: 0,
            goal_speed: 0,
            torque_limit: 0,
            lock: 1,
            position: 2048,
            speed: 0,
            load: 0,
            voltage,
            temperature,
            status: Fault(0),
            moving: false,
            current: 0,
        }
    }

    const LIMITS: Limits = Limits {
        warn: 45.0,
        rest: 50.0,
    };

    #[test]
    fn spikes_do_not_move_the_judged_values() {
        let mut monitor = Monitor::new();
        for k in 0..READING_TICKS {
            // 여덟 번에 한 번 튄다 (온도 76°C, 전압 9.4 V)
            let spike = k % 8 == 0;
            let reading = if spike { state(76, 94) } else { state(36, 121) };
            assert!(!monitor.settled());
            assert_eq!(
                monitor.level(&LIMITS),
                None,
                "창이 차기 전에는 판단하지 않는다"
            );
            monitor.observe(&[(1, reading), (2, state(30, 120))]);
        }
        assert!(monitor.settled());
        assert_eq!(monitor.temperature_of(1), Some(36));
        assert_eq!(monitor.voltage_of(1), Some(121));
        assert_eq!(monitor.hottest(), Some((1, 36)));
        assert_eq!(monitor.level(&LIMITS), Some((1, 36, Level::Normal)));
        assert_eq!(monitor.temperature_of(3), None);
        assert_eq!(
            monitor.judged().collect::<Vec<_>>(),
            vec![(1, 36, 121), (2, 30, 120)]
        );
    }

    #[test]
    fn the_level_follows_the_hottest_servo_and_resting_holds_until_recovered() {
        let mut monitor = Monitor::new();
        let fill = |monitor: &mut Monitor, temperature: i32| {
            for _ in 0..READING_TICKS {
                monitor.observe(&[(1, state(30, 120)), (2, state(temperature, 120))]);
            }
        };
        fill(&mut monitor, 46);
        assert_eq!(monitor.level(&LIMITS), Some((2, 46, Level::Warn)));
        assert_eq!(monitor.state(&LIMITS), Level::Warn);
        fill(&mut monitor, 50);
        assert_eq!(monitor.level(&LIMITS), Some((2, 50, Level::Rest)));
        monitor.rest("j2가 뜨겁다".to_owned());
        // 쉬는 기준 아래로 내려와도 걸린 까닭이 있으면 쉬기다 (푸는 것은 쥔 쪽이 알림 기준 아래에서 한다)
        fill(&mut monitor, 47);
        assert_eq!(monitor.level(&LIMITS), Some((2, 47, Level::Warn)));
        assert_eq!(monitor.state(&LIMITS), Level::Rest);
        assert_eq!(monitor.resting(), Some("j2가 뜨겁다"));
        fill(&mut monitor, 44);
        monitor.recover();
        assert_eq!(monitor.state(&LIMITS), Level::Normal);
    }

    #[test]
    fn forgetting_readings_starts_the_windows_again_but_keeps_resting() {
        let mut monitor = Monitor::new();
        for _ in 0..READING_TICKS {
            monitor.observe(&[(1, state(52, 120))]);
        }
        monitor.rest("뜨겁다".to_owned());
        monitor.forget_readings();
        assert!(!monitor.settled());
        assert_eq!(monitor.hottest(), None);
        assert_eq!(monitor.state(&LIMITS), Level::Rest);
        monitor.observe(&[(1, state(30, 121))]);
        assert_eq!(monitor.temperature_of(1), Some(30));
    }
}
