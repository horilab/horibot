//! 컨트롤러가 도는 컴퓨터의 실행 환경 (docs/decisions/0026-pi-runtime-deploy-records.md의 2, 5): 실행 루프
//! 스레드의 실시간 설정과, 컨트롤러 파이의 부팅 인자, 클럭 정책, 시각. 실제로 걸렸는지 스스로 보고 기록에 남긴다.
//!
//! - 실행 루프 스레드는 코어 3에 묶고 SCHED_FIFO 80으로 돈다. 메모리는 스레드를 띄우기 전에 모두 잠근다.
//! - 다른 스레드(기록 쓰기, 터미널)는 코어 3을 피하고 가장 낮은 우선순위로 돈다.
//! - 부팅 인자 `isolcpus=3 irqaffinity=0-2`로 코어 3을 떼어 두고, 클럭 정책은 performance다. 둘 다 파이 처음
//!   설정(`pi/controller/setup.sh`)이 넣는다.
//! - 컨트롤러 파이에서는 서비스가 systemd 유닛([`SERVICE_UNIT`])으로 늘 돈다 (0047의 8). 서비스는 systemd에 떴다,
//!   살아 있다, 지금 흐름을 알리고([`notify`]), 끄기를 마치면 남은 기록을 올리고 카메라 파이를 끈 뒤
//!   ([`upload_records`], [`power_off_camera`]) 파이를 끈다([`power_off`], sudo 규칙은 처음 설정이 넣는다). 서보
//!   포트를 쓰는 명령은 서비스가 돌고 있으면 돌지 않는다.
//! - 죽으면(패닉) 그 자리와 역추적을 표준 오류에 남긴다 ([`install_panic_hook`]).

use std::backtrace::Backtrace;
use std::ffi::OsStr;
use std::fs;
use std::io::{self, Write};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};
use std::thread;
use std::time::{Duration, Instant};

use chrono::Local;
use horibot_api::CameraOff;
use serde_json::{Value, json};

use crate::rt;

/// 컨트롤러 서비스의 systemd 유닛 (`pi/controller/horilab-controller.service`, 0047의 8)
pub const SERVICE_UNIT: &str = "horilab-controller.service";
/// 끄기 때 남은 기록을 올리는 유닛 (`pi/controller/horilab-upload-now.service.in`, 0047의 2)
pub const UPLOAD_NOW_UNIT: &str = "horilab-upload-now.service";
/// systemctl의 자리. sudo 규칙(`pi/controller/setup.sh`)이 이 자리와 인자로 적혀 있어 그대로 부른다
pub const SYSTEMCTL: &str = "/usr/bin/systemctl";
/// 서비스가 돌고 있어 서보 포트를 쓰는 명령이 돌지 않을 때 할 일
pub const SERVICE_RUNS: &str = "컨트롤러 서비스(horilab-controller)가 서보 포트와 실행 루프 코어를 쓰고 있다. \
     팔이 꺼짐(쉬는 자세, 토크 꺼짐)일 때 PC에서 `uv run tools/deploy.py stop <파이>`로 멈춘 뒤 다시 하고, 끝나면 \
     `uv run tools/deploy.py start <파이>`로 띄운다";

/// 실행 루프 스레드의 SCHED_FIFO 우선순위 (0026의 2. 99는 커널 감시 스레드 몫이다)
pub const LOOP_PRIORITY: i32 = 80;
/// 실행 루프 스레드를 묶는 코어 (부팅 인자로 떼어 둔다)
pub const LOOP_CPU: usize = 3;
/// 컨트롤러 파이의 부팅 인자
pub const BOOT_ARGS: [&str; 2] = ["isolcpus=3", "irqaffinity=0-2"];
/// 컨트롤러 파이의 클럭 정책
pub const GOVERNOR: &str = "performance";
/// 뒤에서 도는 스레드(기록 쓰기 등)의 nice 값 (가장 낮다)
pub const BACKGROUND_NICE: i32 = 19;
/// 실시간 설정을 걸지 못했을 때 볼 것
pub const LIMITS_HINT: &str =
    "파이 처음 설정(horilab 그룹의 rtprio, memlock 한도)을 했는지, 그 뒤 다시 로그인했는지 본다";

/// 깨어나는 지연의 기준 (0026의 2의 통과 기준) [µs]. 넘은 박자를 센다
pub const WAKE_LIMIT_US: u64 = 1_000;

/// 실행 루프의 박자 시간 (실행 명령과 서비스가 기록에 남긴다).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct LoopStats {
    pub ticks: u64,
    /// 정한 때보다 늦게 깬 시간의 가장 큰 것 [µs]
    pub wake_max_us: u64,
    /// 한 박자 일의 가장 긴 것 [µs]
    pub tick_max_us: u64,
    /// 깨어나는 지연이 기준([`WAKE_LIMIT_US`])을 넘은 박자
    pub wake_over: u64,
    /// 한 주기보다 늦게 깬 박자
    pub late: u64,
}

impl LoopStats {
    pub fn add(&mut self, wake_us: u64, tick_us: u64, period_us: u64) {
        self.ticks += 1;
        self.wake_max_us = self.wake_max_us.max(wake_us);
        self.tick_max_us = self.tick_max_us.max(tick_us);
        self.wake_over += u64::from(wake_us > WAKE_LIMIT_US);
        self.late += u64::from(wake_us > period_us);
    }

    /// 다른 동안의 것을 더한다.
    pub fn merge(&mut self, other: &Self) {
        self.ticks += other.ticks;
        self.wake_max_us = self.wake_max_us.max(other.wake_max_us);
        self.tick_max_us = self.tick_max_us.max(other.tick_max_us);
        self.wake_over += other.wake_over;
        self.late += other.late;
    }

    pub fn to_json(self) -> Value {
        json!({
            "ticks": self.ticks,
            "wake_max_us": self.wake_max_us,
            "tick_max_us": self.tick_max_us,
            "wake_limit_us": WAKE_LIMIT_US,
            "wake_over_limit": self.wake_over,
            "late_ticks": self.late,
        })
    }
}

/// 실행 루프 스레드에 실제로 걸린 설정.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoopThread {
    pub policy: String,
    pub priority: i32,
    pub affinity: Vec<usize>,
}

impl LoopThread {
    pub fn to_json(&self) -> Value {
        json!({
            "policy": self.policy,
            "priority": self.priority,
            "affinity": self.affinity,
            "memory_locked": true,
        })
    }
}

/// 부른 스레드를 실행 루프 스레드로 만든다: 코어 3에 묶고 SCHED_FIFO 80을 건 뒤 스택을 미리 쓴다. 메모리는
/// 먼저 잠가 둔다 ([`rt::lock_memory`]).
pub fn make_loop_thread() -> Result<LoopThread, String> {
    rt::pin_to_cpus(&[LOOP_CPU])
        .map_err(|e| format!("실행 루프를 코어 {LOOP_CPU}에 묶지 못했다: {e}"))?;
    rt::set_fifo(LOOP_PRIORITY).map_err(|e| {
        format!("실행 루프에 SCHED_FIFO {LOOP_PRIORITY}를 걸지 못했다: {e}. {LIMITS_HINT}")
    })?;
    rt::prefault_stack();
    let (policy, priority) = rt::current_sched();
    Ok(LoopThread {
        policy,
        priority,
        affinity: rt::affinity(),
    })
}

/// 부른 스레드를 뒤에서 도는 스레드로 만든다: 코어 3을 피하고 가장 낮은 우선순위로 둔다. 못 해도 그대로 돈다.
pub fn make_background_thread() {
    avoid_loop_cpu();
    let _ = rt::lower_priority(BACKGROUND_NICE);
}

/// 부른 스레드가 실행 루프의 코어(3)를 피하게 한다. 우선순위는 그대로 둔다 (경로 계획처럼 실행 루프가 결과를
/// 기다리는 일). 못 해도 그대로 돈다.
pub fn avoid_loop_cpu() {
    let cores = rt::affinity();
    let others: Vec<usize> = cores.iter().copied().filter(|&c| c != LOOP_CPU).collect();
    if others.len() < cores.len() && !others.is_empty() {
        let _ = rt::pin_to_cpus(&others);
    }
}

/// 자가 점검 하나.
#[derive(Debug, Clone, PartialEq)]
pub struct Finding {
    pub name: &'static str,
    pub ok: bool,
    pub detail: String,
}

/// 실행 환경: 부팅 인자, 떼어 둔 코어, 클럭 정책, 시각.
#[derive(Debug, Clone, PartialEq)]
pub struct Environment {
    pub host: String,
    pub kernel: Option<String>,
    /// 부팅 인자 (`/proc/cmdline`). 리눅스가 아니면 없다
    pub cmdline: Option<String>,
    /// 커널이 떼어 둔 코어 (`/sys/devices/system/cpu/isolated`)
    pub isolated: Option<String>,
    /// 클럭 정책 (cpufreq 묶음마다. 파이 4는 네 코어가 한 묶음이다)
    pub governors: Vec<String>,
    pub realtime_kernel: bool,
    /// 시스템 시계가 시각 서버에 맞춰졌나 (못 읽으면 없다)
    pub clock_synced: Option<bool>,
}

fn read_trimmed(path: impl AsRef<Path>) -> Option<String> {
    fs::read_to_string(path).ok().map(|s| s.trim().to_owned())
}

impl Environment {
    /// 이 컴퓨터의 값을 읽는다.
    pub fn read() -> Self {
        let mut governors: Vec<(String, String)> = fs::read_dir("/sys/devices/system/cpu/cpufreq")
            .into_iter()
            .flatten()
            .flatten()
            .filter(|entry| entry.file_name().to_string_lossy().starts_with("policy"))
            .filter_map(|entry| {
                let name = entry.file_name().to_string_lossy().into_owned();
                read_trimmed(entry.path().join("scaling_governor")).map(|g| (name, g))
            })
            .collect();
        governors.sort();
        Self {
            host: crate::record::hostname(),
            kernel: read_trimmed("/proc/version"),
            cmdline: read_trimmed("/proc/cmdline"),
            isolated: read_trimmed("/sys/devices/system/cpu/isolated"),
            governors: governors.into_iter().map(|(_, g)| g).collect(),
            realtime_kernel: Path::new("/sys/kernel/realtime").exists(),
            clock_synced: rt::clock_synchronized(),
        }
    }

    /// 코어 3 떼어 두기: 부팅 인자(`isolcpus=3 irqaffinity=0-2`)가 있고 커널이 코어 3을 떼어 뒀는지. 리눅스가
    /// 아니면 없다. 서비스는 실물로 뜰 때 이것이 빠졌으면 살필 것에 올린다 (0048의 6).
    pub fn cores_finding(&self) -> Option<Finding> {
        let cmdline = self.cmdline.as_ref()?;
        let args: Vec<&str> = cmdline.split_whitespace().collect();
        let missing: Vec<&str> = BOOT_ARGS
            .iter()
            .copied()
            .filter(|arg| !args.contains(arg))
            .collect();
        let isolated = self.isolated.as_deref().unwrap_or("");
        Some(if !missing.is_empty() {
            Finding {
                name: "코어 3 떼어 두기",
                ok: false,
                detail: format!("부팅 인자에 {}가 없다", missing.join(" ")),
            }
        } else if isolated != LOOP_CPU.to_string() {
            Finding {
                name: "코어 3 떼어 두기",
                ok: false,
                detail: format!("부팅 인자는 있는데 커널이 떼어 둔 코어가 '{isolated}'이다"),
            }
        } else {
            Finding {
                name: "코어 3 떼어 두기",
                ok: true,
                detail: BOOT_ARGS.join(" "),
            }
        })
    }

    /// 컨트롤러 파이의 설정이 걸렸는지. 시각은 맞지 않아도 돌지만 기록에 표시가 남는다 (0026의 5).
    pub fn findings(&self) -> Vec<Finding> {
        let Some(cores) = self.cores_finding() else {
            return vec![Finding {
                name: "실행 환경",
                ok: false,
                detail: "리눅스가 아니다 (컨트롤러 파이의 설정을 보지 않는다)".to_owned(),
            }];
        };
        let governor = if self.governors.is_empty() {
            Finding {
                name: "클럭 정책",
                ok: false,
                detail: "읽지 못했다".to_owned(),
            }
        } else if self.governors.iter().all(|g| g == GOVERNOR) {
            Finding {
                name: "클럭 정책",
                ok: true,
                detail: GOVERNOR.to_owned(),
            }
        } else {
            Finding {
                name: "클럭 정책",
                ok: false,
                detail: format!("{} ({GOVERNOR}이어야 한다)", self.governors.join(", ")),
            }
        };
        let clock = Finding {
            name: "시각",
            ok: self.clock_synced == Some(true),
            detail: match self.clock_synced {
                Some(true) => "시각 서버에 맞췄다".to_owned(),
                Some(false) => "아직 맞추지 못했다 (기록에 표시가 남는다)".to_owned(),
                None => "맞췄는지 읽지 못했다".to_owned(),
            },
        };
        vec![cores, governor, clock]
    }

    pub fn to_json(&self) -> Value {
        json!({
            "host": self.host,
            "kernel": self.kernel,
            "cmdline": self.cmdline,
            "isolated": self.isolated,
            "governors": self.governors,
            "realtime_kernel": self.realtime_kernel,
            "clock_synced": self.clock_synced,
            "target": format!(
                "{}-{} ({})",
                std::env::consts::ARCH,
                std::env::consts::OS,
                if cfg!(target_env = "musl") { "musl 정적" } else { "동적" }
            ),
        })
    }
}

/// 프로그램 판: 이름, 판 번호, 빌드한 커밋.
pub fn version() -> String {
    let uncommitted = match env!("HORIBOT_UNCOMMITTED") {
        "true" => ", 커밋하지 않은 변경 있음",
        "false" => "",
        _ => ", 변경 여부 모름",
    };
    format!(
        "horibot-controller {} (커밋 {}{uncommitted})",
        env!("CARGO_PKG_VERSION"),
        env!("HORIBOT_COMMIT")
    )
}

/// 서보 어댑터의 고정 경로 (`/dev/serial/by-id/`). 다시 꽂거나 다시 켜도 같은 이름이라 컨트롤러 파이에서는
/// 이 경로를 `--port`로 준다. 리눅스가 아니거나 없으면 비어 있다.
pub fn serial_by_id() -> Vec<String> {
    let mut paths: Vec<String> = fs::read_dir("/dev/serial/by-id")
        .into_iter()
        .flatten()
        .flatten()
        .map(|entry| entry.path().display().to_string())
        .collect();
    paths.sort();
    paths
}

/// `--port` 없이 띄운 서비스가 붙을 서보 어댑터: 고정 경로([`serial_by_id`])가 하나면 그것이다 (0047의 8). 없거나
/// 둘 이상이면 까닭을 낸다 (둘 이상이면 `--port`로 고른다).
pub fn pick_adapter(paths: &[String]) -> Result<String, String> {
    match paths {
        [one] => Ok(one.clone()),
        [] => Err(
            "서보 어댑터가 /dev/serial/by-id/에 없다: USB를 꽂았는지 본다 (다른 포트는 --port로 준다)"
                .to_owned(),
        ),
        many => Err(format!(
            "서보 어댑터가 둘 이상이다 ({}): --port로 고른다",
            many.join(", ")
        )),
    }
}

/// systemd가 띄운 프로세스인가 (유닛 안에서 돈다).
pub fn under_systemd() -> bool {
    std::env::var_os("INVOCATION_ID").is_some()
}

/// systemd가 알림을 받는가 (`Type=notify`의 유닛 안: `NOTIFY_SOCKET`이 있다).
pub fn notifying() -> bool {
    std::env::var_os("NOTIFY_SOCKET").is_some()
}

/// systemd에 알린다 (sd_notify의 `READY=1`, `WATCHDOG=1`, `STATUS=…`, `STOPPING=1`. 여럿은 줄바꿈으로 잇는다).
/// 라이브러리 없이 알림 소켓에 글 하나를 보낸다 (0047의 10). 유닛 밖이거나 보내지 못하면 아무것도 하지 않고
/// false다.
pub fn notify(state: &str) -> bool {
    match std::env::var_os("NOTIFY_SOCKET") {
        Some(socket) => notify_to(&socket, state).is_ok(),
        None => false,
    }
}

/// 알림 소켓(`NOTIFY_SOCKET`의 값: 파일 경로나 `@`로 시작하는 추상 이름)에 보낸다.
#[cfg(unix)]
fn notify_to(socket: &OsStr, state: &str) -> std::io::Result<()> {
    use std::os::unix::ffi::OsStrExt;
    use std::os::unix::net::{SocketAddr, UnixDatagram};
    let address = match socket.as_bytes().strip_prefix(b"@") {
        #[cfg(target_os = "linux")]
        Some(name) => {
            use std::os::linux::net::SocketAddrExt;
            SocketAddr::from_abstract_name(name)?
        }
        #[cfg(not(target_os = "linux"))]
        Some(_) => return Err(std::io::ErrorKind::Unsupported.into()),
        None => SocketAddr::from_pathname(socket)?,
    };
    UnixDatagram::unbound()?.send_to_addr(state.as_bytes(), &address)?;
    Ok(())
}

#[cfg(not(unix))]
fn notify_to(_socket: &OsStr, _state: &str) -> std::io::Result<()> {
    Err(std::io::ErrorKind::Unsupported.into())
}

/// 살아 있다는 신호를 보낼 간격: systemd가 기다리는 시간(`WATCHDOG_USEC`, 유닛의 `WatchdogSec`)의 절반이다. 그
/// 기다림이 이 프로세스 몫일 때만 있다 (`WATCHDOG_PID`가 있으면 이 프로세스여야 한다, sd_watchdog_enabled와 같다).
pub fn watchdog_every() -> Option<Duration> {
    watchdog_every_of(
        std::env::var("WATCHDOG_USEC").ok().as_deref(),
        std::env::var("WATCHDOG_PID").ok().as_deref(),
        std::process::id(),
    )
}

fn watchdog_every_of(usec: Option<&str>, pid: Option<&str>, me: u32) -> Option<Duration> {
    let usec: u64 = usec?.trim().parse().ok()?;
    if let Some(pid) = pid
        && pid.trim().parse::<u32>().ok() != Some(me)
    {
        return None;
    }
    (usec > 0).then(|| Duration::from_micros(usec / 2))
}

/// 컨트롤러 서비스(유닛)가 돌고 있나. systemctl이 없으면(리눅스가 아니다) 돌지 않는 것으로 본다.
pub fn service_running() -> bool {
    cfg!(target_os = "linux")
        && Command::new(SYSTEMCTL)
            .args(["is-active", "--quiet", SERVICE_UNIT])
            .stdin(Stdio::null())
            .status()
            .is_ok_and(|status| status.success())
}

/// 서보 포트를 쓰는 명령(`run`, `zero`, `apply`, `check`, `check-state`, `timing`, 손으로 띄운 `serve`)은 서비스가
/// 돌고 있으면 돌지 않는다 (0047의 8): 서비스가 포트와 실행 루프의 코어를 쥐고 있다.
pub fn refuse_if_service_runs() -> Result<(), String> {
    if !under_systemd() && service_running() {
        return Err(SERVICE_RUNS.to_owned());
    }
    Ok(())
}

/// 명령을 돌려 `limit` 안에 끝나기를 기다린다. 넘으면 그 프로세스를 끝내고 까닭을 낸다. 표준 입력은 닫는다.
pub fn run_with_limit(command: &mut Command, limit: Duration) -> Result<(), String> {
    let name = format!("{command:?}");
    let mut child = command
        .stdin(Stdio::null())
        .spawn()
        .map_err(|e| format!("{name}을 돌리지 못했다: {e}"))?;
    let deadline = Instant::now() + limit;
    loop {
        match child.try_wait() {
            Ok(Some(status)) if status.success() => return Ok(()),
            Ok(Some(status)) => return Err(format!("{name}이 실패했다 ({status})")),
            Ok(None) if Instant::now() >= deadline => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!(
                    "{name}이 {:.0}초 안에 끝나지 않아 멈췄다",
                    limit.as_secs_f64()
                ));
            }
            Ok(None) => thread::sleep(Duration::from_millis(100)),
            Err(e) => return Err(format!("{name}을 기다리지 못했다: {e}")),
        }
    }
}

/// 끄기 때 남은 기록을 올린다 (0047의 2): 업로드 유닛을 띄워 끝나기를 `limit`까지 기다린다 (sudo 규칙). NAS
/// 연결 전이라 유닛이 돌지 않았으면(조건) 올리지 못한 것이다.
pub fn upload_records(limit: Duration) -> Result<(), String> {
    run_with_limit(
        Command::new("sudo").args(["-n", SYSTEMCTL, "start", UPLOAD_NOW_UNIT]),
        limit,
    )?;
    let condition = Command::new(SYSTEMCTL)
        .args(["show", "-p", "ConditionResult", "--value", UPLOAD_NOW_UNIT])
        .stdin(Stdio::null())
        .output()
        .map_err(|e| format!("{UPLOAD_NOW_UNIT}의 결과를 읽지 못했다: {e}"))?;
    if String::from_utf8_lossy(&condition.stdout).trim() == "no" {
        return Err("NAS 연결 전이라 올리지 않았다 (uv run tools/deploy.py login)".to_owned());
    }
    Ok(())
}

/// 이 컴퓨터를 끈다 (0047의 2): systemd가 서비스들을 멈추고 끈다 (sudo 규칙). 끄기를 받으면 바로 돌아온다.
pub fn power_off() -> Result<(), String> {
    run_with_limit(
        Command::new("sudo").args(["-n", SYSTEMCTL, "poweroff"]),
        Duration::from_secs(30),
    )
}

// ===== 죽을 때 남기는 것 (0026의 3) =====

/// 죽을 때(패닉) 그 자리(소스 파일과 줄)와 역추적을 표준 오류에 남긴다. 컨트롤러 파이에서는 표준 오류가 systemd
/// 기록(journald)에 간다. 파이용 실행 파일은 줄 정보를 가져서 역추적에도 소스 줄이 나온다 (레포 Cargo.toml의
/// `[profile.release]`). 평소에는 아무것도 하지 않는다: 실행 루프가 더 하는 일이 없다.
pub fn install_panic_hook() {
    install_panic_hook_with(|text| {
        let mut stderr = io::stderr().lock();
        let _ = stderr.write_all(text.as_bytes());
        let _ = stderr.flush();
    });
}

/// 패닉 훅을 건다: 죽은 스레드, 자리(파일:줄:칸), 글, 역추적을 한 덩어리 글로 `write`에 넘긴다 (시험은 모아 본다).
/// 역추적은 환경 변수(`RUST_BACKTRACE`) 없이도 늘 남긴다: 죽은 서비스는 다시 띄울 때까지 기다려 주지 않는다.
pub fn install_panic_hook_with(write: impl Fn(&str) + Send + Sync + 'static) {
    std::panic::set_hook(Box::new(move |info| {
        let thread = thread::current();
        let name = thread.name().unwrap_or("이름 없는 스레드");
        let place = info.location().map_or_else(
            || "자리를 모른다".to_owned(),
            |l| format!("{}:{}:{}", l.file(), l.line(), l.column()),
        );
        let message = info.payload_as_str().unwrap_or("(글이 아닌 패닉)");
        let backtrace = Backtrace::force_capture();
        write(&format!(
            "{} 죽었다 (패닉): 스레드 '{name}', {place}: {message}\n역추적:\n{backtrace}\n",
            Local::now().format("%H:%M:%S%.3f")
        ));
    }));
}

// ===== 카메라 파이 끄기 (0026의 7) =====

/// 카메라 파이를 끄는 SSH 클라이언트. 서비스 사용자가 하위 프로세스로 부른다
pub const SSH: &str = "/usr/bin/ssh";
/// 이름을 주소로 바꾸는 도구: glibc의 NSS로 `.local` 이름(mDNS)도 찾는다. 컨트롤러는 musl 정적 실행 파일이라
/// 스스로는 mDNS 이름을 찾지 못한다 (ssh는 glibc라 찾는다)
pub const GETENT: &str = "/usr/bin/getent";
/// SSH 포트
const SSH_PORT: u16 = 22;
/// ssh가 붙기를 기다리는 시간 [s] (ssh의 ConnectTimeout)
const SSH_CONNECT_S: u32 = 5;
/// ssh가 끝나기를 기다리는 상한: 강제 명령은 끄기를 맡기고 바로 끝난다
const SSH_LIMIT: Duration = Duration::from_secs(20);
/// 이름 찾기를 기다리는 상한 (없는 이름은 mDNS가 몇 초 묻고 포기한다)
const RESOLVE_LIMIT: Duration = Duration::from_secs(10);
/// 끄라고 하기 전에 SSH 포트를 두드려 보는 시간
const FIRST_KNOCK: Duration = Duration::from_secs(2);
/// 지켜보는 동안 한 번 두드려 보는 시간이자 두드리는 간격 (그 안에 답이 없으면 답하지 않은 것이다)
const KNOCK: Duration = Duration::from_secs(1);
/// SSH 포트가 이만큼 이어서 답하지 않으면 꺼진 것으로 본다. sshd가 먼저 멈춘 뒤에도 커널은 잠깐 돌며 거절(RST)로
/// 답하므로, 거절은 아직 꺼진 것이 아니다
const SILENT_FOR: Duration = Duration::from_secs(3);
/// 꺼진 것을 본 뒤 더 두는 시간 (커널이 마저 끈다)
const SETTLE: Duration = Duration::from_secs(5);
/// ssh가 끝난 뒤에도 SSH 포트가 이만큼 내내 열려 있으면 끄라는 명령이 들어가지 않은 것으로 본다 (끄기에서 sshd는
/// 몇 초 안에 멈춘다)
const STILL_OPEN: Duration = Duration::from_secs(20);

/// 카메라 파이 (`serve --camera-off`): 끄기만 할 수 있는 열쇠로 붙으면 카메라 파이의 강제 명령이 끈다.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CameraPi {
    /// SSH 대상 `사용자@호스트` (파이: `horilab-poweroff@hori2.local`)
    pub target: String,
    /// 끄기만 할 수 있는 열쇠 (서비스 사용자만 읽는다)
    pub key: PathBuf,
    /// 카메라 파이의 호스트 키 (모르는 호스트에는 붙지 않는다)
    pub known_hosts: PathBuf,
}

impl CameraPi {
    /// 호스트 (`사용자@` 뒤).
    pub fn host(&self) -> &str {
        self.target
            .rsplit_once('@')
            .map_or(self.target.as_str(), |(_, host)| host)
    }

    /// ssh 인자: 명령 없이 붙는다 (카메라 파이의 강제 명령이 끈다). 비밀번호를 묻지 않고, 호스트 키가 known_hosts와
    /// 다르면 붙지 않는다.
    pub fn ssh_args(&self) -> Vec<String> {
        [
            "-i".to_owned(),
            self.key.display().to_string(),
            "-o".to_owned(),
            "BatchMode=yes".to_owned(),
            "-o".to_owned(),
            format!("ConnectTimeout={SSH_CONNECT_S}"),
            "-o".to_owned(),
            "StrictHostKeyChecking=yes".to_owned(),
            "-o".to_owned(),
            format!("UserKnownHostsFile={}", self.known_hosts.display()),
            self.target.clone(),
        ]
        .into()
    }
}

/// SSH 포트를 두드려 본 답.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Port {
    /// 붙었다 (sshd가 돈다)
    Open,
    /// 거절했다 (sshd는 멈췄고 커널은 돈다)
    Refused,
    /// 답이 없다 (꺼졌거나 망에 없다)
    Silent,
}

fn knock(address: SocketAddr, timeout: Duration) -> Port {
    match TcpStream::connect_timeout(&address, timeout) {
        Ok(_) => Port::Open,
        Err(error) if error.kind() == io::ErrorKind::ConnectionRefused => Port::Refused,
        Err(_) => Port::Silent,
    }
}

/// 지켜본 판단.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Verdict {
    Waiting,
    /// 꺼졌다
    Down,
    /// 끄는 기미가 없다 (SSH 포트가 내내 열려 있다)
    StillUp,
}

/// 끄라고 한 뒤 SSH 포트를 지켜보며 꺼졌는지 가른다.
#[derive(Debug, Default)]
struct DownWatch {
    /// 이어서 답하지 않기 시작한 때 (지켜보기 시작한 뒤)
    silent_since: Option<Duration>,
    /// 열려 있지 않은 것을 본 적이 있다 (sshd가 멈췄다: 끄는 중이다)
    stopping: bool,
}

impl DownWatch {
    /// 지켜보기 시작한 뒤 `at`에 두드려 본 답.
    fn feed(&mut self, at: Duration, port: Port) -> Verdict {
        match port {
            Port::Silent => {
                self.stopping = true;
                let since = *self.silent_since.get_or_insert(at);
                if at.saturating_sub(since) >= SILENT_FOR {
                    Verdict::Down
                } else {
                    Verdict::Waiting
                }
            }
            Port::Refused => {
                self.stopping = true;
                self.silent_since = None;
                Verdict::Waiting
            }
            Port::Open => {
                self.silent_since = None;
                if !self.stopping && at >= STILL_OPEN {
                    Verdict::StillUp
                } else {
                    Verdict::Waiting
                }
            }
        }
    }
}

/// 명령을 돌려 `limit` 안에 끝나기를 기다리고 출력을 받는다. 넘으면 그 프로세스를 끝내고 까닭을 낸다. 출력은 짧은
/// 것만 받는다 (파이프가 차면 기다리다 상한에 걸린다).
fn output_with_limit(command: &mut Command, limit: Duration) -> Result<Output, String> {
    let name = format!("{command:?}");
    let mut child = command
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("{name}을 돌리지 못했다: {e}"))?;
    let deadline = Instant::now() + limit;
    loop {
        match child.try_wait() {
            Ok(Some(_)) => {
                return child
                    .wait_with_output()
                    .map_err(|e| format!("{name}의 출력을 읽지 못했다: {e}"));
            }
            Ok(None) if Instant::now() >= deadline => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!(
                    "{name}이 {:.0}초 안에 끝나지 않아 멈췄다",
                    limit.as_secs_f64()
                ));
            }
            Ok(None) => thread::sleep(Duration::from_millis(50)),
            Err(e) => return Err(format!("{name}을 기다리지 못했다: {e}")),
        }
    }
}

/// `getent ahostsv4`의 첫 주소 (줄마다 `주소  STREAM 이름`).
fn parse_getent(text: &str) -> Option<Ipv4Addr> {
    text.lines()
        .find_map(|line| line.split_whitespace().next()?.parse().ok())
}

/// 호스트의 IPv4 주소 ([`GETENT`]: `.local` 이름도 찾는다). 주소를 주면 그대로다.
fn resolve_v4(host: &str, limit: Duration) -> Result<Ipv4Addr, String> {
    if let Ok(ip) = host.parse() {
        return Ok(ip);
    }
    let output = output_with_limit(Command::new(GETENT).args(["ahostsv4", host]), limit)?;
    if !output.status.success() {
        return Err(format!("이름 {host}을 찾지 못했다"));
    }
    parse_getent(&String::from_utf8_lossy(&output.stdout))
        .ok_or_else(|| format!("이름 {host}의 주소를 읽지 못했다"))
}

/// 글의 마지막 줄 (빈 줄은 건너뛴다).
fn last_line(bytes: &[u8]) -> Option<String> {
    String::from_utf8_lossy(bytes)
        .lines()
        .rev()
        .map(str::trim)
        .find(|line| !line.is_empty())
        .map(str::to_owned)
}

/// 카메라 파이를 끄고 꺼지기를 `limit`까지 지켜본다 (0026의 7): 결과와 사람이 읽는 글. 이름을 찾지 못하거나 SSH
/// 포트가 답하지 않으면 바로 닿지 않음이다. 끄라고 한 뒤에는 SSH 포트가 몇 초 이어서 답하지 않을 때 꺼진 것으로
/// 보고 몇 초 더 둔다. 상한 안에 못 보면 못 봄이다 (부르는 쪽은 그대로 끈다).
pub fn power_off_camera(camera: &CameraPi, limit: Duration) -> (CameraOff, String) {
    let deadline = Instant::now() + limit;
    let host = camera.host();
    let ip = match resolve_v4(host, RESOLVE_LIMIT.min(limit)) {
        Ok(ip) => ip,
        Err(why) => {
            return (
                CameraOff::Unreachable,
                format!("카메라 파이({host})에 닿지 않는다: {why}"),
            );
        }
    };
    let address = SocketAddr::new(IpAddr::V4(ip), SSH_PORT);
    match knock(address, FIRST_KNOCK) {
        Port::Open => {}
        Port::Refused => {
            return (
                CameraOff::Unreachable,
                format!("카메라 파이({host}, {ip})의 SSH가 연결을 거절했다"),
            );
        }
        Port::Silent => {
            return (
                CameraOff::Unreachable,
                format!("카메라 파이({host}, {ip})가 답하지 않는다 (꺼져 있거나 망에 없다)"),
            );
        }
    }
    let left = deadline.saturating_duration_since(Instant::now());
    let sent = output_with_limit(
        Command::new(SSH).args(camera.ssh_args()),
        SSH_LIMIT.min(left),
    );
    // 끄라는 명령이 들어가면 sshd가 멈추며 연결이 끊겨 ssh가 실패로 끝날 수 있다: 끝난 모양이 아니라 포트로 가른다
    let ssh_note = match &sent {
        Ok(output) if output.status.success() => String::new(),
        Ok(output) => format!(
            " (ssh: {})",
            last_line(&output.stderr).unwrap_or_else(|| output.status.to_string())
        ),
        Err(why) => format!(" (ssh: {why})"),
    };
    let watching = Instant::now();
    let mut watch = DownWatch::default();
    loop {
        let round = Instant::now();
        match watch.feed(watching.elapsed(), knock(address, KNOCK)) {
            Verdict::Down => {
                thread::sleep(SETTLE.min(deadline.saturating_duration_since(Instant::now())));
                return (CameraOff::Seen, format!("카메라 파이({host})가 꺼졌다"));
            }
            Verdict::StillUp => {
                return (
                    CameraOff::NotSeen,
                    format!(
                        "카메라 파이({host})가 꺼지지 않는다: 끄라는 명령이 들어가지 않았다{ssh_note}"
                    ),
                );
            }
            Verdict::Waiting => {}
        }
        if Instant::now() + KNOCK >= deadline {
            return (
                CameraOff::NotSeen,
                format!(
                    "카메라 파이({host})가 {:.0}초 안에 꺼지는 것을 보지 못했다{ssh_note}",
                    limit.as_secs_f64()
                ),
            );
        }
        thread::sleep(KNOCK.saturating_sub(round.elapsed()));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pi(cmdline: &str, isolated: &str, governors: &[&str], clock: Option<bool>) -> Environment {
        Environment {
            host: "hori1".to_owned(),
            kernel: None,
            cmdline: Some(cmdline.to_owned()),
            isolated: Some(isolated.to_owned()),
            governors: governors.iter().map(|g| (*g).to_owned()).collect(),
            realtime_kernel: false,
            clock_synced: clock,
        }
    }

    #[test]
    fn a_set_up_pi_passes_every_finding() {
        let env = pi(
            "console=tty1 root=LABEL=writable rootwait fixrtc isolcpus=3 irqaffinity=0-2",
            "3",
            &["performance"],
            Some(true),
        );
        assert!(env.findings().iter().all(|f| f.ok), "{:?}", env.findings());
    }

    #[test]
    fn missing_boot_args_and_governor_are_named() {
        let env = pi("console=tty1 isolcpus=3", "3", &["ondemand"], Some(false));
        let findings = env.findings();
        assert!(!findings[0].ok);
        assert!(
            findings[0].detail.contains("irqaffinity=0-2"),
            "{findings:?}"
        );
        assert!(!findings[1].ok);
        assert!(findings[1].detail.contains("ondemand"));
        assert!(!findings[2].ok);
        // 비슷한 인자(isolcpus=2,3)는 같은 것으로 보지 않는다
        let env = pi(
            "isolcpus=2,3 irqaffinity=0-2",
            "2-3",
            &["performance"],
            None,
        );
        assert!(!env.findings()[0].ok);
    }

    #[test]
    fn args_present_but_not_applied_are_caught() {
        let env = pi(
            "isolcpus=3 irqaffinity=0-2",
            "",
            &["performance"],
            Some(true),
        );
        let findings = env.findings();
        assert!(!findings[0].ok);
        assert!(findings[0].detail.contains("떼어 둔 코어"), "{findings:?}");
    }

    #[test]
    fn off_linux_there_is_one_note() {
        let env = Environment {
            cmdline: None,
            ..pi("", "", &[], None)
        };
        let findings = env.findings();
        assert_eq!(findings.len(), 1);
        assert!(!findings[0].ok);
    }

    #[test]
    fn the_service_reads_the_cores_finding_on_its_own() {
        let missing = pi("console=tty1 isolcpus=3", "3", &["performance"], Some(true));
        let found = missing.cores_finding().unwrap();
        assert!(!found.ok);
        assert_eq!(found.detail, "부팅 인자에 irqaffinity=0-2가 없다");
        let set_up = pi(
            "isolcpus=3 irqaffinity=0-2",
            "3",
            &["performance"],
            Some(true),
        );
        assert!(set_up.cores_finding().unwrap().ok);
        // 리눅스가 아니면 보지 않는다
        let pc = Environment {
            cmdline: None,
            ..set_up
        };
        assert_eq!(pc.cores_finding(), None);
    }

    fn camera() -> CameraPi {
        CameraPi {
            target: "horilab-poweroff@hori2.local".to_owned(),
            key: PathBuf::from("/var/lib/horilab/keys/camera-pi-poweroff"),
            known_hosts: PathBuf::from("/var/lib/horilab/keys/known_hosts"),
        }
    }

    #[test]
    fn the_camera_pi_is_reached_with_the_poweroff_key_and_no_command() {
        let camera = camera();
        assert_eq!(camera.host(), "hori2.local");
        assert_eq!(
            camera.ssh_args().join(" "),
            "-i /var/lib/horilab/keys/camera-pi-poweroff -o BatchMode=yes -o ConnectTimeout=5 \
             -o StrictHostKeyChecking=yes -o UserKnownHostsFile=/var/lib/horilab/keys/known_hosts \
             horilab-poweroff@hori2.local"
        );
        let bare = CameraPi {
            target: "hori2.local".to_owned(),
            ..camera
        };
        assert_eq!(bare.host(), "hori2.local");
    }

    #[test]
    fn getent_gives_the_first_address() {
        let text = "192.0.2.12      STREAM hori2.local\n192.0.2.12      DGRAM  \n";
        assert_eq!(parse_getent(text), Some(Ipv4Addr::new(192, 0, 2, 12)));
        assert_eq!(parse_getent(""), None);
        assert_eq!(
            resolve_v4("192.0.2.7", Duration::from_secs(1)),
            Ok(Ipv4Addr::new(192, 0, 2, 7))
        );
        assert_eq!(
            last_line(
                b"Warning: x\nhorilab-poweroff@hori2.local: Permission denied (publickey).\n\n"
            ),
            Some("horilab-poweroff@hori2.local: Permission denied (publickey).".to_owned())
        );
    }

    /// 초마다 두드린 답을 넣어 판단을 본다.
    fn watch(ports: &[Port]) -> Vec<Verdict> {
        let mut watch = DownWatch::default();
        ports
            .iter()
            .enumerate()
            .map(|(k, port)| watch.feed(Duration::from_secs(k as u64), *port))
            .collect()
    }

    #[test]
    fn the_camera_pi_is_off_after_a_few_silent_seconds_not_at_the_first_refusal() {
        use Port::{Open, Refused, Silent};
        use Verdict::{Down, StillUp, Waiting};
        // sshd가 멈추면 커널이 거절로 답하고, 그 뒤 몇 초 이어서 답이 없으면 꺼졌다
        assert_eq!(
            watch(&[Open, Refused, Refused, Silent, Silent, Silent, Silent]),
            [Waiting, Waiting, Waiting, Waiting, Waiting, Waiting, Down]
        );
        // 잠깐 답이 없다 다시 답하면 처음부터 다시 센다
        assert_eq!(
            watch(&[Silent, Silent, Refused, Silent, Silent, Silent, Silent]),
            [Waiting, Waiting, Waiting, Waiting, Waiting, Waiting, Down]
        );
        // 거절만 이어지면(커널이 돈다) 꺼진 것이 아니다
        assert!(watch(&[Refused; 30]).iter().all(|v| *v == Waiting));
        // 끄는 기미 없이 내내 열려 있으면 끄라는 명령이 들어가지 않았다
        let open = watch(&[Open; 21]);
        assert_eq!(open[19], Waiting);
        assert_eq!(open[20], StillUp);
    }

    #[test]
    fn version_names_the_commit() {
        assert!(version().starts_with("horibot-controller "));
        assert!(version().contains("커밋"));
    }

    #[test]
    fn the_service_takes_the_only_adapter() {
        let one = vec!["/dev/serial/by-id/usb-1a86_USB_Single_Serial-if00".to_owned()];
        assert_eq!(pick_adapter(&one).unwrap(), one[0]);
        assert!(pick_adapter(&[]).unwrap_err().contains("없다"));
        let two = vec![
            "/dev/serial/by-id/a".to_owned(),
            "/dev/serial/by-id/b".to_owned(),
        ];
        let error = pick_adapter(&two).unwrap_err();
        assert!(
            error.contains("--port") && error.contains("/dev/serial/by-id/b"),
            "{error}"
        );
    }

    #[test]
    fn the_watchdog_is_fed_at_half_its_time_and_only_for_this_process() {
        let half = Some(Duration::from_millis(1500));
        assert_eq!(watchdog_every_of(Some("3000000"), None, 42), half);
        assert_eq!(watchdog_every_of(Some("3000000"), Some("42"), 42), half);
        assert_eq!(watchdog_every_of(Some("3000000"), Some("41"), 42), None);
        assert_eq!(watchdog_every_of(Some("0"), None, 42), None);
        assert_eq!(watchdog_every_of(Some("3 s"), None, 42), None);
        assert_eq!(watchdog_every_of(None, None, 42), None);
    }

    #[test]
    fn commands_run_within_a_limit() {
        #[cfg(windows)]
        let (ok, fail, slow) = (
            ["cmd", "/C", "exit 0"],
            ["cmd", "/C", "exit 3"],
            ["cmd", "/C", "ping -n 6 127.0.0.1"],
        );
        #[cfg(unix)]
        let (ok, fail, slow) = (
            ["sh", "-c", "exit 0"],
            ["sh", "-c", "exit 3"],
            ["sh", "-c", "sleep 5"],
        );
        let run = |words: [&str; 3], limit| {
            run_with_limit(
                Command::new(words[0])
                    .args(&words[1..])
                    .stdout(Stdio::null()),
                limit,
            )
        };
        assert_eq!(run(ok, Duration::from_secs(10)), Ok(()));
        let failed = run(fail, Duration::from_secs(10)).unwrap_err();
        assert!(failed.contains("실패"), "{failed}");
        let started = Instant::now();
        let slow = run(slow, Duration::from_millis(300)).unwrap_err();
        assert!(slow.contains("끝나지 않아"), "{slow}");
        assert!(started.elapsed() < Duration::from_secs(3));
    }

    #[cfg(unix)]
    #[test]
    fn notifications_reach_the_socket() {
        use std::os::unix::net::UnixDatagram;
        let path = std::env::temp_dir().join(format!("horibot-notify-{}", std::process::id()));
        let _ = fs::remove_file(&path);
        let socket = UnixDatagram::bind(&path).unwrap();
        let state = "READY=1\nSTATUS=off: 꺼짐, 정상";
        notify_to(path.as_os_str(), state).unwrap();
        let mut buffer = [0u8; 256];
        let n = socket.recv(&mut buffer).unwrap();
        assert_eq!(&buffer[..n], state.as_bytes());
        let _ = fs::remove_file(&path);
    }
}
