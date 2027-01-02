//! 명령 줄 도구 (docs/decisions/0047-controller-service.md의 9): 컨트롤러 서비스에 붙어 일어나기, 쉬러 가기, 끄기,
//! 확인, 모드, 상태, 이동을 한다. PC는 게임패드를 읽지 못해서(0023의 8) 시뮬레이션의 서비스를 이것으로 쓴다.
//!
//!     cargo run -p horibot-client -- wake
//!     cargo run -p horibot-client -- --url ws://hori1.local:5700/api state
//!
//! 움직이는 명령은 조종권을 받아 보내고, 끝날 때까지 이벤트를 보이며 기다린 뒤 조종권을 놓는다. 기다리는 동안
//! Ctrl+C로 끊으면 컨트롤러가 팔을 세운다: 조종하던 연결이 끊기면 서고, 움직이던 중이었으면 보호 정지라 `recover`로
//! 확인한다 (0047의 3). 조그와 걸음은 펜던트 화면처럼 허용 신호를 보내며 보낸다 (0048의 2). `--pendant`로 붙으면
//! 펜던트의 규칙(수동 모드에서는 허용을 누르는 동안만 움직인다)을 그대로 받아, 움직이는 명령마다 허용을 누른 채
//! 보낸다.

use std::process::ExitCode;
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use horibot_api::{
    Backend, ClientKind, CommandRef, Event, FaultCause, Frame, Grip, GripperGrasp, GripperOpen,
    GripperRelease, Guard, GuardCause, GuardThen, GuardTrip, Jog, JogFrame, JogKind, JogSpeed,
    JogStatus, JogStep, Lock, Mode, Motion, MoveJoint, MoveLine, PauseCause, Payload, Phase,
    ReasonKind, RecordsStatus, ReplyCode, Safety, SetMode, SetPayload, SetSpeed, State, StepSize,
    StopCause, Target, ToController, Urgency,
};
use horibot_client::{
    DEFAULT_URL, ENABLE_PERIOD, Enabling, Finished, Robot, StateAt, code_name, end_of,
};

const USAGE: &str = "\
쓰는 법: horibot-remote [옵션] <명령> [값]

명령:
  state                         지금 상태를 한 번 보인다
  watch                         이벤트와 상태를 계속 보인다 (Ctrl+C로 끝낸다)

  움직이는 명령은 끝날 때까지 기다린다. 그 사이 Ctrl+C로 끊으면 팔이 서고 보호 정지가 된다 (recover로 확인한다)

  wake                          일어나기: 점검하고 토크를 켜서 홈 자세로 간다 (설치 설정에 준비 자세가 있으면 준비
                                자세로). 준비가 될 때까지 기다린다
  wake-above                    쉬는 자세 위로 일어나기: 쉬는 자세에 앉아 있을 때만 받고, 쉬는 자세 위에서 선다
  rest                          쉬러 가기: 쉬는 자세에 앉아 토크를 끈다
  shutdown                      끄기: 쉬러 가서 토크를 끈다. 컨트롤러 파이는 남은 기록을 올리고(2분까지) 카메라
                                파이를 끈 뒤(1분까지) \"꺼도 된다\"를 보이고 파이를 끈다 (시뮬레이션은 서비스만
                                끝난다)
  recover                       확인: 보호 정지나 고장의 까닭을 본 뒤 준비로 돌린다
  mode <manual|auto>            모드를 바꾼다 (응용은 자동 모드에서만 움직인다)
  move-joint <자세 | J1 … J6>    관절 이동: 이름 붙은 자세(home 등)나 관절 각 여섯 [°]
  move-line <자세 | x y z>       직선 이동: 이름 붙은 자세나, 끝점을 지금 자리에서 옮길 거리 [mm] (방향은 그대로).
                                --guard-load나 --guard-lag를 주면 지킴이에 걸릴 때 감속해 선다
  gripper open [폭]             그리퍼를 연다 (폭 [mm]을 주지 않으면 다 연다)
  gripper grasp <폭>            그 폭 [mm]을 향해 닫아 잡는다
  gripper spread <폭>           그 폭 [mm]을 향해 벌려 잡는다 (블록 홈에 손가락을 넣고 벌린다)
  gripper release [폭]          쥔 것을 푼다: 잡은 쪽의 반대로 간다 (폭을 주지 않으면 로봇 설정의 풀기 거리만큼)
  stop                          정지: 서고 줄을 비운다 (조종권 없이 된다)
  speed <%>                     속도 비율 (1 ~ 100): 모든 이동과 조그의 빠르기에 곱한다
  lock <까닭>                   사람 확인 잠금을 건다: 응용의 움직임을 막는다 (조종권 없이 된다. 사람 쪽은 그대로
                                움직인다)
  unlock                        사람 확인 잠금을 푼다: 팔이 서 있고 건 지 1초가 지났을 때
  payload <g> <x> <y> <z>       든 짐을 알린다: 무게 [g]와 링크 6 좌표계의 무게 중심 [mm] (팔이 서 있을 때)
  payload clear                 든 짐을 지운다
  jog <joint|cartesian> <a1 … a6>
                                조그: 축마다 -1 ~ 1을 --for 초 동안 50 ms마다 보낸다 (허용을 누른 채). 관절은
                                J1 ~ J6, 직교는 오른쪽·멀리·위로 옮기기와 그 축 둘레로 돌리기다
  step <joint|cartesian> <a1 … a6>
                                정밀 조그 한 걸음: 축마다 -1, 0, 1 (허용을 누른 채)

옵션:
  --url <주소>     컨트롤러 API. 기본 ws://127.0.0.1:5700/api (컨트롤러 파이는 ws://hori1.local:5700/api)
  --name <이름>    조종권 주인으로 보일 이름. 기본 remote@<컴퓨터 이름>
  --pendant        펜던트로 붙는다: 수동 모드에서는 허용을 누르는 동안만 움직이므로, 움직이는 명령마다 허용을
                   누른 채 보낸다 (시뮬레이션에서 펜던트의 규칙을 볼 때)
  --speed <값>     move-joint의 빠르기 [%] (기본 50), move-line의 끝점 빠르기 [mm/s] (기본은 로봇 설정)
  --tool           move-line의 거리를 도구 좌표계로 본다 (기본은 베이스 좌표계)
  --guard-load <%> move-line의 지킴이: 팔 관절 하나라도 부하가 직선을 시작할 때보다 이만큼 넘게 바뀌면 선다
  --guard-lag <°>  move-line의 지킴이: 팔 관절 하나라도 목표보다 이만큼 넘게 뒤처지면 선다
  --retreat <mm>   지킴이에 걸려 선 뒤 들어온 길로 이만큼 물러난다 (주지 않으면 선 자리에서 버틴다)
  --json           state를 JSON 한 줄로 보인다 (관절 각을 자르지 않고: 다른 프로그램이 읽는다)
  --frame <base|tool>
                   직교 조그와 걸음의 기준 (기본 base: 사람이 선 자리에서 본 쪽)
  --level <단>     조그의 빠르기 slow|normal|fast (기본 slow), 걸음의 크기 small|medium|large (기본 small)
  --for <초>       조그를 보내는 시간 (기본 1)
";
/// 조그를 보내는 기본 시간 [s]
const DEFAULT_JOG_SECONDS: f64 = 1.0;
/// 조그를 보내는 간격 (펜던트 화면과 같다, 0048의 2)
const JOG_PERIOD: Duration = Duration::from_millis(50);
/// 걸음이 끝나기를 기다리는 시간
const STEP_WAIT: Duration = Duration::from_secs(10);

/// move-joint의 기본 빠르기 [%]: 일어나기, 쉬러 가기와 같다 (0047)
const DEFAULT_JOINT_SPEED: f64 = 50.0;
/// 한 번 보는 상태를 기다리는 시간
const STATE_WAIT: Duration = Duration::from_secs(3);
/// 끄기 뒤 컨트롤러가 "꺼도 된다"를 보내거나 연결을 닫기를 기다리는 시간: 컨트롤러 파이는 그 사이 남은 기록을
/// 2분까지 올리고 카메라 파이를 1분까지 끈다. 둘을 합쳐 170초 안이다 (0047의 2, 0026의 7, 컨트롤러의
/// `service::STOP_LIMIT`)
const SHUTDOWN_WAIT: Duration = Duration::from_secs(200);

#[derive(Debug, Clone, PartialEq)]
enum Command {
    State,
    Watch,
    Wake,
    /// 쉬는 자세 위로 일어나기
    WakeAbove,
    Rest,
    Shutdown,
    Recover,
    Mode(Mode),
    MoveJoint(Target),
    /// 직선 이동과 지킴이
    MoveLine(Target, Option<Guard>),
    GripperOpen(Option<f64>),
    /// 잡을 폭 [mm]과 벌려 잡기
    GripperGrasp {
        width: f64,
        outward: bool,
    },
    /// 풀어 갈 폭 [mm] (없으면 로봇 설정의 풀기 거리)
    GripperRelease(Option<f64>),
    Stop,
    Speed(f64),
    /// 조그와 보내는 시간 [s]
    Jog(Jog, f64),
    Step(JogStep),
    /// 사람 확인 잠금 걸기와 그 까닭
    Lock(String),
    Unlock,
    /// 든 짐 (없으면 지운다)
    Payload(Option<Payload>),
}

#[derive(Debug, Clone, PartialEq)]
struct Args {
    url: String,
    name: String,
    /// 펜던트로 붙는다 (움직이는 명령마다 허용을 누른다)
    pendant: bool,
    speed: Option<f64>,
    /// state를 JSON 한 줄로 보인다
    json: bool,
    command: Command,
}

/// 명령이 끝나지 못한 까닭 (사람이 읽는 글).
#[derive(Debug, Clone, PartialEq)]
struct Failure(String);

impl From<horibot_client::Error> for Failure {
    fn from(error: horibot_client::Error) -> Self {
        Failure(error.to_string())
    }
}

/// 이 컴퓨터의 이름 (기본 손님 이름).
fn host() -> String {
    std::env::var("COMPUTERNAME")
        .or_else(|_| std::env::var("HOSTNAME"))
        .ok()
        .or_else(|| {
            std::fs::read_to_string("/etc/hostname")
                .ok()
                .map(|text| text.trim().to_owned())
        })
        .filter(|name| !name.is_empty())
        .unwrap_or_else(|| "pc".to_owned())
}

fn number(text: &str, what: &str) -> Result<f64, String> {
    text.parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or_else(|| format!("{what}은 수다: {text}"))
}

/// 조그와 걸음의 종류와 축 여섯.
fn jog_axes(values: &[&str], what: &str) -> Result<(JogKind, [f64; 6]), String> {
    let (kind, axes) = values
        .split_first()
        .ok_or_else(|| format!("{what} 뒤에는 joint나 cartesian과 축 여섯이다"))?;
    let kind = match *kind {
        "joint" => JogKind::Joint,
        "cartesian" => JogKind::Cartesian,
        other => return Err(format!("{what}의 종류는 joint나 cartesian이다: {other}")),
    };
    if axes.len() != 6 {
        return Err(format!("{what} 뒤에는 축 여섯이다"));
    }
    let mut out = [0.0; 6];
    for (slot, text) in out.iter_mut().zip(axes) {
        *slot = number(text, "축")?;
    }
    Ok((kind, out))
}

fn parse(args: impl IntoIterator<Item = String>) -> Result<Args, String> {
    let mut url = DEFAULT_URL.to_owned();
    let mut name = None;
    let mut speed = None;
    let mut tool = false;
    let mut pendant = false;
    let mut json = false;
    let mut frame = None;
    let mut level = None;
    let mut seconds = None;
    let mut guard_load = None;
    let mut guard_lag = None;
    let mut retreat = None;
    let mut words: Vec<String> = Vec::new();
    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--url" => url = args.next().ok_or("--url 뒤에 주소가 없다")?,
            "--name" => name = Some(args.next().ok_or("--name 뒤에 이름이 없다")?),
            "--speed" => {
                let text = args.next().ok_or("--speed 뒤에 값이 없다")?;
                speed = Some(number(&text, "빠르기")?);
            }
            "--tool" => tool = true,
            "--pendant" => pendant = true,
            "--json" => json = true,
            "--frame" => {
                frame = Some(match args.next().as_deref() {
                    Some("base") => JogFrame::Base,
                    Some("tool") => JogFrame::Tool,
                    _ => return Err("--frame 뒤에는 base나 tool이다".to_owned()),
                });
            }
            "--level" => level = Some(args.next().ok_or("--level 뒤에 단이 없다")?),
            "--for" => {
                let text = args.next().ok_or("--for 뒤에 초가 없다")?;
                let value = number(&text, "시간")?;
                if !(value > 0.0 && value <= 60.0) {
                    return Err(format!("--for는 0보다 크고 60초 이하다: {text}"));
                }
                seconds = Some(value);
            }
            "--guard-load" => {
                let text = args.next().ok_or("--guard-load 뒤에 값이 없다")?;
                guard_load = Some(number(&text, "부하 바뀜")?);
            }
            "--guard-lag" => {
                let text = args.next().ok_or("--guard-lag 뒤에 값이 없다")?;
                guard_lag = Some(number(&text, "뒤처짐")?);
            }
            "--retreat" => {
                let text = args.next().ok_or("--retreat 뒤에 거리가 없다")?;
                retreat = Some(number(&text, "물러남")?);
            }
            "-h" | "--help" => return Err(String::new()),
            // 음수(-30)는 값이다
            other if other.starts_with("--") => return Err(format!("모르는 옵션이다: {other}")),
            _ => words.push(arg),
        }
    }
    let (first, rest) = words.split_first().ok_or("명령이 없다")?;
    let values: Vec<&str> = rest.iter().map(String::as_str).collect();
    let none = |command: Command| {
        if values.is_empty() {
            Ok(command)
        } else {
            Err(format!("{first} 뒤에는 값이 없다: {}", values.join(" ")))
        }
    };
    // 지킴이: 기준을 하나라도 주면 생기고, 물러나기는 기준과 같이 준다 (값의 범위는 컨트롤러가 본다)
    let guard = if guard_load.is_some() || guard_lag.is_some() {
        Some(Guard {
            load_change_percent: guard_load,
            lag_deg: guard_lag,
            then: retreat.map_or(GuardThen::Hold, |distance_mm| GuardThen::Retreat {
                distance_mm,
            }),
        })
    } else if retreat.is_some() {
        return Err("--retreat는 --guard-load나 --guard-lag와 같이 쓴다".to_owned());
    } else {
        None
    };
    let command = match first.as_str() {
        "state" => none(Command::State)?,
        "watch" => none(Command::Watch)?,
        "wake" => none(Command::Wake)?,
        "wake-above" => none(Command::WakeAbove)?,
        "unlock" => none(Command::Unlock)?,
        "lock" => {
            if values.is_empty() {
                return Err("lock 뒤에는 까닭을 글로 준다 (예: lock 사람 차례)".to_owned());
            }
            Command::Lock(values.join(" "))
        }
        "payload" => match values.as_slice() {
            ["clear"] => Command::Payload(None),
            [mass, x, y, z] => Command::Payload(Some(Payload {
                mass_g: number(mass, "무게")?,
                center_mm: [
                    number(x, "무게 중심")?,
                    number(y, "무게 중심")?,
                    number(z, "무게 중심")?,
                ],
            })),
            _ => {
                return Err(
                    "payload 뒤에는 무게 [g]와 무게 중심 x y z [mm], 또는 clear다".to_owned(),
                );
            }
        },
        "rest" => none(Command::Rest)?,
        "shutdown" => none(Command::Shutdown)?,
        "recover" => none(Command::Recover)?,
        "stop" => none(Command::Stop)?,
        "mode" => match values.as_slice() {
            ["manual"] => Command::Mode(Mode::Manual),
            ["auto"] => Command::Mode(Mode::Auto),
            _ => return Err("mode 뒤에는 manual이나 auto다".to_owned()),
        },
        "speed" => match values.as_slice() {
            [percent] => Command::Speed(number(percent, "속도 비율")?),
            _ => return Err("speed 뒤에는 속도 비율 [%] 하나다".to_owned()),
        },
        "move-joint" => Command::MoveJoint(match values.as_slice() {
            [pose] if pose.parse::<f64>().is_err() => Target::Named {
                name: (*pose).to_owned(),
            },
            angles if angles.len() == 6 => {
                let mut q_deg = [0.0; 6];
                for (slot, text) in q_deg.iter_mut().zip(angles) {
                    *slot = number(text, "관절 각")?;
                }
                Target::Joints { q_deg }
            }
            _ => {
                return Err("move-joint 뒤에는 자세 이름 하나나 관절 각 여섯 [°]이다".to_owned());
            }
        }),
        "move-line" => Command::MoveLine(
            match values.as_slice() {
                [pose] if pose.parse::<f64>().is_err() => Target::Named {
                    name: (*pose).to_owned(),
                },
                [x, y, z] => Target::Offset {
                    frame: if tool { Frame::Tool } else { Frame::Base },
                    offset_mm: [number(x, "거리")?, number(y, "거리")?, number(z, "거리")?],
                },
                _ => {
                    return Err(
                        "move-line 뒤에는 자세 이름 하나나 옮길 거리 x y z [mm]다".to_owned()
                    );
                }
            },
            guard.clone(),
        ),
        "gripper" => match values.as_slice() {
            ["open"] => Command::GripperOpen(None),
            ["open", width] => Command::GripperOpen(Some(number(width, "폭")?)),
            ["grasp", width] => Command::GripperGrasp {
                width: number(width, "폭")?,
                outward: false,
            },
            ["spread", width] => Command::GripperGrasp {
                width: number(width, "폭")?,
                outward: true,
            },
            ["release"] => Command::GripperRelease(None),
            ["release", width] => Command::GripperRelease(Some(number(width, "폭")?)),
            _ => {
                return Err(
                    "gripper 뒤에는 open [폭], grasp <폭>, spread <폭>, release [폭]이다"
                        .to_owned(),
                );
            }
        },
        "jog" => {
            let (kind, axes) = jog_axes(&values, "jog")?;
            if axes.iter().any(|a| a.abs() > 1.0) {
                return Err("조그의 축은 -1 ~ 1이다".to_owned());
            }
            let speed = match level.as_deref() {
                None | Some("slow") => JogSpeed::Slow,
                Some("normal") => JogSpeed::Normal,
                Some("fast") => JogSpeed::Fast,
                Some(other) => {
                    return Err(format!("조그의 --level은 slow, normal, fast다: {other}"));
                }
            };
            let jog = Jog {
                kind,
                frame: frame.unwrap_or(JogFrame::Base),
                axes,
                speed,
            };
            Command::Jog(jog, seconds.unwrap_or(DEFAULT_JOG_SECONDS))
        }
        "step" => {
            let (kind, axes) = jog_axes(&values, "step")?;
            if axes.iter().any(|a| ![-1.0, 0.0, 1.0].contains(a)) || axes == [0.0; 6] {
                return Err("걸음의 축은 -1, 0, 1이고 하나는 0이 아니다".to_owned());
            }
            let size = match level.as_deref() {
                None | Some("small") => StepSize::Small,
                Some("medium") => StepSize::Medium,
                Some("large") => StepSize::Large,
                Some(other) => {
                    return Err(format!("걸음의 --level은 small, medium, large다: {other}"));
                }
            };
            #[allow(clippy::cast_possible_truncation)]
            Command::Step(JogStep {
                kind,
                frame: frame.unwrap_or(JogFrame::Base),
                axes: axes.map(|a| a as i32),
                size,
            })
        }
        other => return Err(format!("모르는 명령이다: {other}")),
    };
    if tool && !matches!(command, Command::MoveLine(Target::Offset { .. }, _)) {
        return Err("--tool은 move-line에서 거리를 줄 때만 쓴다".to_owned());
    }
    if speed.is_some() && !matches!(command, Command::MoveJoint(_) | Command::MoveLine(..)) {
        return Err("--speed는 move-joint와 move-line에서만 쓴다".to_owned());
    }
    if guard.is_some() && !matches!(command, Command::MoveLine(..)) {
        return Err("--guard-load, --guard-lag, --retreat는 move-line에서만 쓴다".to_owned());
    }
    let jogging = matches!(command, Command::Jog(..) | Command::Step(_));
    if (frame.is_some() || level.is_some()) && !jogging {
        return Err("--frame과 --level은 jog와 step에서만 쓴다".to_owned());
    }
    if seconds.is_some() && !matches!(command, Command::Jog(..)) {
        return Err("--for는 jog에서만 쓴다".to_owned());
    }
    if json && command != Command::State {
        return Err("--json은 state에서만 쓴다".to_owned());
    }
    Ok(Args {
        url,
        name: name.unwrap_or_else(|| format!("remote@{}", host())),
        pendant,
        speed,
        json,
        command,
    })
}

fn main() -> ExitCode {
    let args = match parse(std::env::args().skip(1)) {
        Ok(args) => args,
        Err(error) => {
            if !error.is_empty() {
                eprintln!("{error}\n");
            }
            eprint!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    let runtime = match tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
    {
        Ok(runtime) => runtime,
        Err(error) => {
            eprintln!("오류: 실행기를 만들지 못했다: {error}");
            return ExitCode::FAILURE;
        }
    };
    match runtime.block_on(run(args)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(Failure(error)) => {
            eprintln!("오류: {error}");
            ExitCode::FAILURE
        }
    }
}

async fn run(args: Args) -> Result<(), Failure> {
    let kind = if args.pendant {
        ClientKind::Pendant
    } else {
        ClientKind::Tool
    };
    let mut robot = Robot::connect(&args.url, kind, &args.name).await?;
    let welcome = robot.welcome();
    println!(
        "{} ({}, 도구 {}): 연결 {}",
        welcome.robot,
        match welcome.backend {
            Backend::Real => "실물",
            Backend::Sim => "시뮬레이션",
        },
        welcome.tool,
        welcome.session
    );
    // 펜던트로 붙었으면 움직이는 명령 동안 허용을 누른다 (수동 모드의 펜던트는 누르는 동안만 움직인다)
    let moves = matches!(
        args.command,
        Command::Wake
            | Command::WakeAbove
            | Command::Rest
            | Command::Shutdown
            | Command::MoveJoint(_)
            | Command::MoveLine(..)
            | Command::GripperOpen(_)
            | Command::GripperGrasp { .. }
            | Command::GripperRelease(_)
    );
    let enabling = (args.pendant && moves).then(|| robot.press_enable());
    if enabling.is_some() {
        tokio::time::sleep(ENABLE_PERIOD * 2).await;
    }
    let result = match args.command.clone() {
        Command::State => show_state(&mut robot, args.json).await,
        Command::Watch => watch(&robot).await,
        Command::Wake => wake(&mut robot, false).await,
        Command::WakeAbove => wake(&mut robot, true).await,
        Command::Lock(reason) => {
            let (_, reply) = robot.request(ToController::Lock(Lock { reason })).await?;
            let detail = reply.detail.unwrap_or_default();
            if reply.code == ReplyCode::Ok {
                // 이미 걸려 있었으면 답의 글이 그것을 알린다
                if detail.is_empty() {
                    println!("사람 확인 잠금을 걸었다");
                } else {
                    println!("{detail}");
                }
                Ok(())
            } else {
                Err(Failure(format!("{detail} ({})", code_name(reply.code))))
            }
        }
        Command::Unlock => {
            robot.command(ToController::Unlock).await?;
            println!("사람 확인 잠금을 풀었다");
            Ok(())
        }
        Command::Payload(payload) => {
            let text = payload.as_ref().map_or_else(
                || "든 짐을 지웠다".to_owned(),
                |p| format!("든 짐: {} g, 무게 중심 {:?} mm", p.mass_g, p.center_mm),
            );
            with_control(&mut robot, async |robot: &mut Robot| {
                robot
                    .command(ToController::SetPayload(SetPayload { payload }))
                    .await?;
                println!("{text}");
                Ok(())
            })
            .await
        }
        Command::Rest => rest(&mut robot).await,
        Command::Shutdown => shutdown(&mut robot).await,
        Command::Recover => {
            robot.command(ToController::Recover).await?;
            println!("확인했다: 준비로 돌아왔다");
            Ok(())
        }
        Command::Mode(mode) => {
            robot
                .command(ToController::SetMode(SetMode { mode }))
                .await?;
            println!("모드: {}", mode_name(mode));
            Ok(())
        }
        Command::Stop => {
            robot.command(ToController::Stop).await?;
            println!("정지했다 (줄을 비우고 조종권을 풀었다)");
            Ok(())
        }
        Command::Speed(percent) => {
            with_control(&mut robot, async |robot: &mut Robot| {
                robot
                    .command(ToController::SetSpeed(SetSpeed { percent }))
                    .await?;
                println!("속도 비율: {percent} %");
                Ok(())
            })
            .await
        }
        Command::MoveJoint(to) => {
            let speed_percent = Some(args.speed.unwrap_or(DEFAULT_JOINT_SPEED));
            let command = ToController::MoveJoint(MoveJoint {
                to,
                speed_percent,
                accel_percent: None,
            });
            with_control(&mut robot, async |robot: &mut Robot| {
                run_motion(robot, command).await
            })
            .await
        }
        Command::MoveLine(to, guard) => {
            let command = ToController::MoveLine(MoveLine {
                to,
                speed_mm_s: args.speed,
                guard,
            });
            with_control(&mut robot, async |robot: &mut Robot| {
                run_motion(robot, command).await
            })
            .await
        }
        Command::GripperOpen(width_mm) => {
            let command = ToController::GripperOpen(GripperOpen {
                width_mm,
                queued: false,
            });
            with_control(&mut robot, async |robot: &mut Robot| {
                run_motion(robot, command).await
            })
            .await
        }
        Command::GripperGrasp { width, outward } => {
            let command = ToController::GripperGrasp(GripperGrasp {
                width_mm: width,
                outward,
                queued: false,
            });
            with_control(&mut robot, async |robot: &mut Robot| {
                run_motion(robot, command).await
            })
            .await
        }
        Command::GripperRelease(width_mm) => {
            let command = ToController::GripperRelease(GripperRelease {
                width_mm,
                queued: false,
            });
            with_control(&mut robot, async |robot: &mut Robot| {
                run_motion(robot, command).await
            })
            .await
        }
        Command::Jog(jog, seconds) => jog_for(&mut robot, jog, seconds).await,
        Command::Step(step) => step_once(&mut robot, step).await,
    };
    drop(enabling);
    robot.close().await;
    result
}

/// 쌓인 이벤트를 보인다: 받지 않은 입력(거절)이 있으면 그 까닭으로 끝낸다.
fn drain(events: &mut tokio::sync::broadcast::Receiver<Event>) -> Result<(), Failure> {
    while let Ok(event) = events.try_recv() {
        println!("  {}", describe(&event));
        if let Event::Refused { detail, .. } = &event {
            return Err(Failure(detail.clone()));
        }
    }
    Ok(())
}

/// 조그가 섰거나 받지 않은 까닭이 `since` [ms] 뒤에 생겼으면 그 글.
fn jog_reason(robot: &Robot, since: u64) -> Option<String> {
    let at = robot.state()?;
    let reason = at.state.reason.as_ref()?;
    (matches!(reason.kind, ReasonKind::JogStopped | ReasonKind::Seated) && reason.at_ms >= since)
        .then(|| reason.detail.clone())
}

/// 조그 뒤의 자리를 보인다.
fn show_where(robot: &Robot) {
    if let Some(at) = robot.state() {
        println!("{}", summary(&at.state));
    }
}

/// 조그 (0048의 8): 허용을 누른 채 `seconds` 동안 50 ms마다 보내고, 놓은 뒤 팔이 서기를 기다린다.
async fn jog_for(robot: &mut Robot, jog: Jog, seconds: f64) -> Result<(), Failure> {
    let enabling: Enabling = robot.press_enable();
    tokio::time::sleep(ENABLE_PERIOD * 2).await;
    let result = with_control(robot, async |robot: &mut Robot| {
        robot.subscribe(20.0).await?;
        let mut events = robot.events();
        let since = robot.state().map_or(0, |at| at.t_ms);
        let mut ticker = tokio::time::interval(JOG_PERIOD);
        let end = Instant::now() + Duration::from_secs_f64(seconds);
        let mut moved = false;
        while Instant::now() < end {
            ticker.tick().await;
            robot.send(ToController::Jog(jog.clone())).await?;
            drain(&mut events)?;
            moved |= robot
                .state()
                .is_some_and(|at| at.state.motion == Motion::Jogging);
        }
        // 놓는다: 축 0을 보내 감속해 서게 한다
        robot
            .send(ToController::Jog(Jog {
                axes: [0.0; 6],
                ..jog
            }))
            .await?;
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            tokio::time::sleep(JOG_PERIOD).await;
            if robot
                .state()
                .is_some_and(|at| at.state.motion == Motion::Still)
            {
                break;
            }
        }
        drain(&mut events)?;
        show_where(robot);
        if let Some(why) = jog_reason(robot, since) {
            return Err(Failure(why));
        }
        if moved {
            println!("조그했다 ({seconds} s)");
            Ok(())
        } else {
            Err(Failure("조그 중이 되지 않았다".to_owned()))
        }
    })
    .await;
    enabling.release();
    result
}

/// 정밀 조그 한 걸음 (0048의 8): 허용을 누른 채 보내고, 길 검사와 궤적 계산을 거쳐 간 뒤 서기를 기다린다.
async fn step_once(robot: &mut Robot, step: JogStep) -> Result<(), Failure> {
    let enabling = robot.press_enable();
    tokio::time::sleep(ENABLE_PERIOD * 2).await;
    let result = with_control(robot, async |robot: &mut Robot| {
        robot.subscribe(20.0).await?;
        let mut events = robot.events();
        let since = robot.state().map_or(0, |at| at.t_ms);
        robot.send(ToController::JogStep(step.clone())).await?;
        let deadline = Instant::now() + STEP_WAIT;
        let mut moved = false;
        loop {
            tokio::time::sleep(JOG_PERIOD).await;
            drain(&mut events)?;
            if let Some(why) = jog_reason(robot, since) {
                show_where(robot);
                return Err(Failure(why));
            }
            let motion = robot.state().map(|at| at.state.motion);
            if matches!(motion, Some(Motion::Moving | Motion::Stopping)) {
                moved = true;
            } else if moved && motion == Some(Motion::Still) {
                break;
            }
            if Instant::now() > deadline {
                return Err(Failure(format!(
                    "{} s 안에 걸음이 끝나지 않았다",
                    STEP_WAIT.as_secs()
                )));
            }
        }
        show_where(robot);
        println!("한 걸음 갔다");
        Ok(())
    })
    .await;
    enabling.release();
    result
}

/// 조종권을 받아 `work`를 하고 놓는다 (못 끝내도 놓는다).
async fn with_control(
    robot: &mut Robot,
    work: impl AsyncFnOnce(&mut Robot) -> Result<(), Failure>,
) -> Result<(), Failure> {
    robot.command(ToController::TakeControl).await?;
    let result = work(robot).await;
    if robot.closed().is_none() {
        let _ = robot.request(ToController::ReleaseControl).await;
    }
    result
}

/// 이벤트를 보이며 `check`가 끝을 낼 때까지 기다린다.
async fn until(
    robot: &mut Robot,
    check: impl Fn(&Event) -> Option<Result<(), String>>,
) -> Result<(), Failure> {
    loop {
        let event = robot.next_event().await?;
        println!("  {}", describe(&event));
        if let Some(done) = check(&event) {
            return done.map_err(Failure);
        }
    }
}

/// 이동이나 그리퍼 명령을 보내고 끝날 때까지 기다린다.
async fn run_motion(robot: &mut Robot, command: ToController) -> Result<(), Failure> {
    let (id, reply) = robot.request(command).await?;
    if reply.code != ReplyCode::Ok {
        return Err(Failure(format!(
            "{} ({})",
            reply.detail.unwrap_or_default(),
            code_name(reply.code)
        )));
    }
    match reply.detail {
        Some(detail) => println!("줄에 넣었다: {detail}"),
        None => println!("줄에 넣었다"),
    }
    let command = CommandRef {
        session: robot.session(),
        id,
    };
    until(robot, |event| {
        end_of(event, command).map(|finished| match finished {
            Finished::Done | Finished::Gripper { .. } => Ok(()),
            Finished::Failed(why) => Err(why),
            Finished::Cancelled => Err("시작하지 않고 버렸다".to_owned()),
        })
    })
    .await
}

/// 흐름을 끝내지 못하게 하는 이벤트 (보호 정지, 고장).
fn tripped(event: &Event) -> Option<Result<(), String>> {
    match event {
        Event::ProtectiveStop { detail, .. } | Event::Fault { detail, .. } => {
            Some(Err(detail.clone()))
        }
        _ => None,
    }
}

/// 일어나기. `above`면 쉬는 자세 위로 일어나기다 (쉬는 자세 위에서 선다). 가는 길이 막혀 그 자리에서 준비가 되면
/// (준비의 글이 있으면) 실패로 알린다: 팔은 토크를 켠 채 그 자리에서 버틴다.
async fn wake(robot: &mut Robot, above: bool) -> Result<(), Failure> {
    let (command, goal) = if above {
        (ToController::WakeAbove, "쉬는 자세 위")
    } else {
        (
            ToController::Wake,
            "홈 자세(설치 설정에 준비 자세가 있으면 준비 자세)",
        )
    };
    with_control(robot, async |robot: &mut Robot| {
        robot.command(command).await?;
        println!("일어나는 중: 점검을 마치고 토크를 켰다. {goal}로 간다");
        until(robot, |event| match event {
            Event::PhaseChanged {
                phase: Phase::Ready,
                detail: None,
            } => Some(Ok(())),
            Event::PhaseChanged {
                phase: Phase::Ready,
                detail: Some(detail),
            } => Some(Err(format!("준비가 됐지만 {goal}에 가지 못했다: {detail}"))),
            Event::PhaseChanged {
                phase: Phase::Off,
                detail,
            } => Some(Err(detail
                .clone()
                .unwrap_or_else(|| "꺼짐으로 돌아갔다".to_owned()))),
            other => tripped(other),
        })
        .await?;
        println!("준비: {goal}에서 버틴다");
        Ok(())
    })
    .await
}

async fn rest(robot: &mut Robot) -> Result<(), Failure> {
    with_control(robot, async |robot: &mut Robot| {
        // 길을 고른 뒤에 답한다
        robot.command(ToController::Rest).await?;
        println!("쉬러 가는 중");
        until(robot, |event| match event {
            Event::PhaseChanged {
                phase: Phase::Off, ..
            } => Some(Ok(())),
            Event::PhaseChanged {
                phase: Phase::Ready,
                detail,
            } => Some(Err(detail
                .clone()
                .unwrap_or_else(|| "쉬러 가지 못하고 준비로 돌아왔다".to_owned()))),
            other => tripped(other),
        })
        .await?;
        println!("꺼짐: 쉬는 자세에 앉아 토크를 껐다");
        Ok(())
    })
    .await
}

async fn shutdown(robot: &mut Robot) -> Result<(), Failure> {
    // 끄기는 사람 쪽이 보내면 조종권을 스스로 가져간다
    robot.command(ToController::Shutdown).await?;
    println!("끄는 중: 쉬러 가서 토크를 끈 뒤 컨트롤러를 끈다");
    until(robot, |event| match event {
        Event::PhaseChanged {
            phase: Phase::ShuttingDown,
            ..
        } => Some(Ok(())),
        Event::PhaseChanged {
            phase: Phase::Ready,
            detail,
        } => Some(Err(detail
            .clone()
            .unwrap_or_else(|| "쉬러 가지 못하고 준비로 돌아왔다".to_owned()))),
        other => tripped(other),
    })
    .await?;
    // 컨트롤러 파이는 기록을 닫고 남은 기록을 올리고 카메라 파이를 끈 뒤 "꺼도 된다"를 보내고 연결을 닫는다.
    // 시뮬레이션은 바로 닫는다
    println!("기록을 닫는 중 (컨트롤러 파이는 남은 기록을 올리고 카메라 파이를 끈다, 3분 안)");
    let notice = tokio::time::timeout(SHUTDOWN_WAIT, async {
        loop {
            match robot.next_event().await {
                Ok(Event::PowerOff { detail, .. }) => return Some(detail),
                Ok(_) => {}
                Err(_) => return None,
            }
        }
    })
    .await;
    match (notice, robot.welcome().backend) {
        (Ok(Some(detail)), _) => println!("{detail}"),
        (Err(_), _) => println!(
            "{} 초 안에 \"꺼도 된다\"가 오지 않았다: 컨트롤러 파이의 로그를 본다",
            SHUTDOWN_WAIT.as_secs()
        ),
        (Ok(None), Backend::Sim) => println!("서비스가 끝났다 (시뮬레이션은 컨트롤러만 끝난다)"),
        (Ok(None), Backend::Real) => println!(
            "컨트롤러가 끝났다 (컴퓨터는 켜 둔다). 서보 전원의 + 플러그를 빼고 멀티탭을 끈다"
        ),
    }
    Ok(())
}

async fn show_state(robot: &mut Robot, json: bool) -> Result<(), Failure> {
    robot.subscribe(10.0).await?;
    let state = tokio::time::timeout(STATE_WAIT, robot.next_state())
        .await
        .map_err(|_| Failure("상태가 오지 않았다".to_owned()))??;
    if json {
        // 다른 프로그램이 읽는 줄 (tools/dial_teach.py): 관절 각을 자르지 않는다
        let line = serde_json::to_string(&state.state)
            .map_err(|e| Failure(format!("상태를 JSON으로 쓰지 못했다: {e}")))?;
        println!("{line}");
    } else {
        print!("{}", state_text(&state));
    }
    Ok(())
}

async fn watch(robot: &Robot) -> Result<(), Failure> {
    let mut events = robot.events();
    let mut states = robot.states();
    robot.subscribe(1.0).await?;
    println!("이벤트와 상태를 보인다 (Ctrl+C로 끝낸다)");
    let mut last = String::new();
    // 연결이 닫히면 (서비스를 끝냈을 때 등) 까닭을 보이고 끝낸다
    let closed = |robot: &Robot| {
        println!(
            "{}",
            robot.closed().unwrap_or_else(|| "연결이 끊겼다".to_owned())
        );
        Ok(())
    };
    loop {
        tokio::select! {
            event = events.recv() => match event {
                Ok(event) => println!("{}", describe(&event)),
                Err(tokio::sync::broadcast::error::RecvError::Lagged(_)) => {}
                Err(tokio::sync::broadcast::error::RecvError::Closed) => return closed(robot),
            },
            changed = states.changed() => {
                if changed.is_err() {
                    return closed(robot);
                }
                let state: Option<Arc<StateAt>> = states.borrow_and_update().clone();
                if let Some(state) = state {
                    let line = summary(&state.state);
                    if line != last {
                        println!("{line}");
                        last = line;
                    }
                }
            }
        }
    }
}

fn phase_name(phase: Phase) -> &'static str {
    match phase {
        Phase::Off => "꺼짐",
        Phase::Waking => "일어나는 중",
        Phase::Ready => "준비",
        Phase::Resting => "쉬러 가는 중",
        Phase::ShuttingDown => "끄는 중",
    }
}

fn safety_name(safety: Safety) -> &'static str {
    match safety {
        Safety::Normal => "정상",
        Safety::Stopped => "보호 정지",
        Safety::Fault => "고장",
    }
}

fn mode_name(mode: Mode) -> &'static str {
    match mode {
        Mode::Manual => "수동",
        Mode::Auto => "자동",
    }
}

fn motion_name(motion: Motion) -> &'static str {
    match motion {
        Motion::Still => "서 있다",
        Motion::Moving => "움직인다",
        Motion::Paused => "멈춤",
        Motion::Stopping => "서는 중",
        Motion::Jogging => "조그 중",
    }
}

fn kind_name(kind: ClientKind) -> &'static str {
    match kind {
        ClientKind::Pendant => "펜던트",
        ClientKind::Gamepad => "게임패드",
        ClientKind::RobotModule => "로봇 모듈",
        ClientKind::Script => "순서 파일",
        ClientKind::Tool => "명령 줄 도구",
        ClientKind::Test => "시험",
    }
}

fn joint_text(joint: Option<u8>) -> String {
    match joint {
        Some(7) => ", 그리퍼".to_owned(),
        Some(k) => format!(", J{k}"),
        None => String::new(),
    }
}

/// 지킴이에 걸린 까닭 (컨트롤러가 까닭 카드에 쓰는 글과 같은 꼴).
fn trip_text(trip: &GuardTrip) -> String {
    let (what, unit) = match trip.cause {
        GuardCause::Load => ("부하 바뀜", "%"),
        GuardCause::Lag => ("뒤처짐", "°"),
    };
    format!(
        "J{} {what} {:.1}{unit}, 기준 {:.1}{unit}, {:.1} mm 간 자리",
        trip.joint, trip.value, trip.limit, trip.traveled_mm
    )
}

/// 이벤트 한 줄.
fn describe(event: &Event) -> String {
    match event {
        Event::Done {
            command,
            guard: None,
        } => format!("끝났다 (명령 {})", command.id),
        Event::Done {
            command,
            guard: Some(trip),
        } => format!(
            "지킴이에 걸려 섰다 (명령 {}): {}",
            command.id,
            trip_text(trip)
        ),
        Event::GripperDone {
            grasped, width_mm, ..
        } => format!(
            "그리퍼가 섰다: {} ({width_mm:.1} mm)",
            if *grasped {
                "잡았다"
            } else {
                "가려던 폭에 닿았다"
            }
        ),
        Event::Failed { detail, .. } => format!("끝내지 못했다: {detail}"),
        Event::Cancelled { command } => format!("시작하지 않고 버렸다 (명령 {})", command.id),
        Event::ProtectiveStop {
            cause,
            joint,
            detail,
        } => format!(
            "보호 정지 ({}{}): {detail}",
            match cause {
                StopCause::Collision => "부딪힘",
                StopCause::Overheat => "과열",
                StopCause::Disconnected => "연결 끊김",
                StopCause::Other => "그 밖",
            },
            joint_text(*joint)
        ),
        Event::Fault {
            cause,
            joint,
            detail,
        } => format!(
            "고장 ({}{}): {detail}",
            match cause {
                FaultCause::ServoProtection => "서보 보호",
                FaultCause::TorqueLost => "토크 꺼짐",
                FaultCause::Comms => "통신",
                FaultCause::Loop => "실행 루프",
                FaultCause::Other => "그 밖",
            },
            joint_text(*joint)
        ),
        Event::Recovered { by } => format!("확인으로 준비로 돌아왔다 ({})", by.name),
        Event::ControlChanged { owner } => match owner {
            Some(owner) => format!("조종권: {} ({})", owner.name, kind_name(owner.kind)),
            None => "조종권: 없음".to_owned(),
        },
        Event::ModeChanged { mode } => format!("모드: {}", mode_name(*mode)),
        Event::PhaseChanged { phase, detail } => match detail {
            Some(detail) => format!("흐름: {} ({detail})", phase_name(*phase)),
            None => format!("흐름: {}", phase_name(*phase)),
        },
        Event::Warning { detail, .. } => format!("알림: {detail}"),
        Event::PowerOff { detail, .. } => detail.clone(),
        Event::Paused { cause, by, detail } => format!(
            "멈춤 ({}, {}): {detail}",
            match cause {
                PauseCause::Released => "허용을 놓음",
                PauseCause::SignalLost => "허용 신호 끊김",
            },
            by.name
        ),
        Event::Refused { by, input, detail } => {
            format!("받지 않음 ({input}, {}): {detail}", by.name)
        }
        Event::Noted { by, q_deg, tcp } => {
            let angles: Vec<String> = q_deg.iter().map(|a| format!("{a:.1}")).collect();
            let [x, y, z] = tcp.xyz_mm;
            format!(
                "자세를 적어 두었다 ({}): J1~J6 {} ° | 끝점 x {x:.1}, y {y:.1}, z {z:.1} mm",
                by.name,
                angles.join(" ")
            )
        }
        Event::Locked { reason, by } => format!("사람 확인 잠금이 걸렸다 ({by}): {reason}"),
        Event::Unlocked { by, via } => match via {
            Some(via) => format!("사람 확인 잠금이 풀렸다 ({}, {via})", by.name),
            None => format!("사람 확인 잠금이 풀렸다 ({})", by.name),
        },
        Event::PoseChanged { name, deleted, by } => {
            let what = if *deleted { "지웠다" } else { "넣었다" };
            format!("응용 자세 {name}를 {what} ({})", by.name)
        }
    }
}

fn reason_name(kind: ReasonKind) -> &'static str {
    match kind {
        ReasonKind::NoServoPower => "서보 전원 없음",
        ReasonKind::CheckFailed => "점검에 걸림",
        ReasonKind::EnableReleased => "허용을 놓음",
        ReasonKind::EnableLost => "허용 신호 끊김",
        ReasonKind::Blocked => "길이 막힘",
        ReasonKind::JogStopped => "조그가 섬",
        ReasonKind::Seated => "쉬는 자리에 앉음",
        ReasonKind::HoldingObject => "물건을 쥠",
        ReasonKind::ProtectiveStop => "보호 정지",
        ReasonKind::Overheat => "과열",
        ReasonKind::Fault => "고장",
        ReasonKind::ClientAction => "손님이 한 일",
        ReasonKind::Other => "그 밖",
    }
}

/// 까닭 한 줄: [종류] 글 (관절)
fn reason_text(state: &State) -> Option<String> {
    state.reason.as_ref().map(|reason| {
        format!(
            "[{}{}] {}",
            reason_name(reason.kind),
            joint_text(reason.joint),
            reason.detail
        )
    })
}

/// 상태 한 줄 (watch).
fn summary(state: &State) -> String {
    let mut line = format!(
        "{} · {} · {} · {}",
        phase_name(state.phase),
        safety_name(state.safety),
        mode_name(state.mode),
        motion_name(state.motion)
    );
    if let Some(tcp) = &state.tcp {
        line.push_str(&format!(
            " · 끝점 {:.1}, {:.1}, {:.1} mm",
            tcp.xyz_mm[0], tcp.xyz_mm[1], tcp.xyz_mm[2]
        ));
    }
    if state.enable.is_some() {
        line.push_str(" · 허용 누름");
    }
    if let Some(reason) = reason_text(state) {
        line.push_str(&format!(" · {reason}"));
    }
    if !state.notices.is_empty() {
        line.push_str(&format!(" · 살필 것 {}", state.notices.len()));
    }
    line
}

fn urgency_name(urgency: Urgency) -> &'static str {
    match urgency {
        Urgency::Info => "알아 두기",
        Urgency::Warning => "손볼 일",
        Urgency::Critical => "바로 손볼 일",
    }
}

/// 지금 유닉스 시각 [ms] (이 컴퓨터의 시계).
fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| u64::try_from(d.as_millis()).unwrap_or(u64::MAX))
}

/// 언제를 사람이 읽는 말로 ("3분 전", "2시간 전", "6일 전").
fn ago(now_ms: u64, then_ms: u64) -> String {
    let s = now_ms.saturating_sub(then_ms) / 1000;
    if s < 3600 {
        format!("{}분 전", s / 60)
    } else if s < 2 * 86_400 {
        format!("{}시간 전", s / 3600)
    } else {
        format!("{}일 전", s / 86_400)
    }
}

/// 기록 칸 한 줄: 쓰는지(안 쓰면 까닭), 남은 공간, 시계, 올리기.
fn records_text(records: &RecordsStatus, now_ms: u64) -> String {
    let mut parts = vec![if records.recording {
        format!("쓰는 중 {}", records.folder.as_deref().unwrap_or("?"))
    } else {
        records
            .note
            .clone()
            .unwrap_or_else(|| "쓰지 않는다".to_owned())
    }];
    if let Some(gb) = records.free_gb {
        parts.push(format!("남은 공간 {gb:.1} GB"));
    }
    match records.clock_synced {
        Some(true) => parts.push("시계 맞음".to_owned()),
        Some(false) => parts.push("시계 안 맞음".to_owned()),
        None => {}
    }
    if let Some(upload) = &records.upload {
        parts.push(match upload.last_ms {
            Some(ms) => format!("마지막으로 올린 때 {}", ago(now_ms, ms)),
            None => "올린 적 없음".to_owned(),
        });
        parts.push(format!("못 올린 기록 {}", upload.unsent));
    }
    parts.join(" · ")
}

fn jog_text(jog: &JogStatus) -> String {
    let mut text = format!("{:?} {:?} {:?}", jog.kind, jog.frame, jog.mode).to_lowercase();
    if let Some(input) = jog.input {
        text.push_str(&format!(" · 입력 {input:?}"));
    }
    text
}

/// 상태 (state).
fn state_text(at: &StateAt) -> String {
    let state = &at.state;
    let mut out = String::new();
    out.push_str(&format!(
        "흐름 {} · 안전 {} · 모드 {} · 움직임 {} · 속도 비율 {:.0} % · 줄 {}\n",
        phase_name(state.phase),
        safety_name(state.safety),
        mode_name(state.mode),
        motion_name(state.motion),
        state.speed_percent,
        state.queued
    ));
    out.push_str(&format!(
        "조종권     {}{}\n",
        state.control.as_ref().map_or_else(
            || "없음".to_owned(),
            |owner| format!("{} ({})", owner.name, kind_name(owner.kind))
        ),
        if state.enable.is_some() {
            " · 허용을 누르고 있다"
        } else {
            ""
        }
    ));
    let angles: Vec<String> = state
        .q_deg
        .iter()
        .enumerate()
        .map(|(k, q)| match q {
            Some(q) => format!("J{} {q:.1}", k + 1),
            None => format!("J{} -", k + 1),
        })
        .collect();
    out.push_str(&format!("관절 각 [°] {}\n", angles.join("  ")));
    if let Some(tcp) = &state.tcp {
        out.push_str(&format!(
            "끝점 [mm]  x {:.1}  y {:.1}  z {:.1}\n",
            tcp.xyz_mm[0], tcp.xyz_mm[1], tcp.xyz_mm[2]
        ));
    }
    let temps: Vec<String> = state
        .temp_c
        .iter()
        .map(|t| t.map_or_else(|| "-".to_owned(), |t| t.to_string()))
        .collect();
    out.push_str(&format!("온도 [°C]  {}\n", temps.join(" ")));
    if let Some(gripper) = &state.gripper {
        out.push_str(&format!(
            "그리퍼     {:.1} mm ({})\n",
            gripper.width_mm,
            match gripper.grip {
                Grip::Idle => "기다림",
                Grip::Moving => "움직임",
                Grip::Reached => "닿음",
                Grip::Grasped => "잡음",
            }
        ));
    }
    if let Some(payload) = &state.payload {
        out.push_str(&format!(
            "든 짐      {} g, 무게 중심 {:?} mm (링크 6)\n",
            payload.mass_g, payload.center_mm
        ));
    }
    out.push_str(&format!("도구       {}\n", state.tool));
    if let Some(lock) = &state.lock {
        out.push_str(&format!(
            "잠금       사람 확인 잠금 ({}, {}): unlock이나 게임패드 A 1초로 푼다\n",
            lock.reason, lock.by
        ));
    }
    out.push_str(&format!("조그       {}\n", jog_text(&state.jog)));
    if let Some(reason) = reason_text(state) {
        out.push_str(&format!("까닭       {reason}\n"));
    }
    out.push_str(&format!(
        "기록       {}\n",
        records_text(&state.records, now_ms())
    ));
    if state.notices.is_empty() {
        out.push_str("살필 것    없음\n");
    }
    for notice in &state.notices {
        out.push_str(&format!(
            "살필 것    [{}] {}\n",
            urgency_name(notice.urgency),
            notice.detail
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use horibot_api::UploadStatus;

    use super::*;

    fn args(text: &str) -> Result<Args, String> {
        parse(text.split_whitespace().map(str::to_owned))
    }

    #[test]
    fn the_records_line_shows_where_and_how_uploads_go() {
        let now = 10 * 86_400_000;
        let writing = RecordsStatus {
            recording: true,
            note: None,
            folder: Some("controller/2026-12-01_093012_serve-hori1".to_owned()),
            free_gb: Some(41.83),
            clock_synced: Some(true),
            upload: Some(UploadStatus {
                last_ms: Some(now - 3 * 60_000),
                unsent: 0,
                oldest_unsent_ms: None,
            }),
        };
        assert_eq!(
            records_text(&writing, now),
            "쓰는 중 controller/2026-12-01_093012_serve-hori1 · 남은 공간 41.8 GB · 시계 맞음 · \
             마지막으로 올린 때 3분 전 · 못 올린 기록 0"
        );
        let refused = RecordsStatus {
            recording: false,
            note: Some("남은 공간 4.2 GB: 기록을 열지 않았다".to_owned()),
            folder: None,
            free_gb: None,
            clock_synced: None,
            upload: None,
        };
        assert_eq!(
            records_text(&refused, now),
            "남은 공간 4.2 GB: 기록을 열지 않았다"
        );
        assert_eq!(ago(now, now - 6 * 86_400_000), "6일 전");
    }

    /// 잠금, 든 짐, 쉬는 자세 위로 일어나기 (0050의 7, 8, 10).
    #[test]
    fn lock_payload_and_wake_above_parse() {
        assert_eq!(args("wake-above").unwrap().command, Command::WakeAbove);
        assert!(args("wake-above now").is_err());
        assert_eq!(
            args("lock 사람 차례").unwrap().command,
            Command::Lock("사람 차례".to_owned())
        );
        assert!(args("lock").is_err(), "까닭이 없다");
        assert_eq!(args("unlock").unwrap().command, Command::Unlock);
        assert_eq!(
            args("payload 11.93 0 0 118.5").unwrap().command,
            Command::Payload(Some(Payload {
                mass_g: 11.93,
                center_mm: [0.0, 0.0, 118.5]
            }))
        );
        assert_eq!(
            args("payload clear").unwrap().command,
            Command::Payload(None)
        );
        assert!(args("payload 12").is_err());
        assert!(args("payload 12 a 0 0").is_err());
    }

    #[test]
    fn commands_parse() {
        assert_eq!(args("wake").unwrap().command, Command::Wake);
        assert_eq!(args("wake").unwrap().url, DEFAULT_URL);
        assert!(args("state --json").unwrap().json);
        assert!(!args("state").unwrap().json);
        assert!(args("wake --json").is_err());
        let parsed = args("--url ws://hori1.local:5700/api --name 시험 state").unwrap();
        assert_eq!(parsed.url, "ws://hori1.local:5700/api");
        assert_eq!(parsed.name, "시험");
        assert_eq!(parsed.command, Command::State);
        assert_eq!(
            args("mode auto").unwrap().command,
            Command::Mode(Mode::Auto)
        );
        assert_eq!(args("speed 30").unwrap().command, Command::Speed(30.0));
        assert_eq!(
            args("gripper open").unwrap().command,
            Command::GripperOpen(None)
        );
        assert_eq!(
            args("gripper grasp 12.5").unwrap().command,
            Command::GripperGrasp {
                width: 12.5,
                outward: false
            }
        );
    }

    #[test]
    fn grippers_spread_and_release() {
        assert_eq!(
            args("gripper spread 30").unwrap().command,
            Command::GripperGrasp {
                width: 30.0,
                outward: true
            }
        );
        assert_eq!(
            args("gripper release").unwrap().command,
            Command::GripperRelease(None)
        );
        assert_eq!(
            args("gripper release 20").unwrap().command,
            Command::GripperRelease(Some(20.0))
        );
        assert!(args("gripper spread").is_err(), "벌려 잡기는 폭을 준다");
        assert!(args("gripper release 1 2").is_err());
    }

    #[test]
    fn lines_take_a_guard() {
        let down = Target::Offset {
            frame: Frame::Base,
            offset_mm: [0.0, 0.0, -40.0],
        };
        assert_eq!(
            args("move-line 0 0 -40 --guard-load 15 --retreat 5")
                .unwrap()
                .command,
            Command::MoveLine(
                down.clone(),
                Some(Guard {
                    load_change_percent: Some(15.0),
                    lag_deg: None,
                    then: GuardThen::Retreat { distance_mm: 5.0 },
                })
            )
        );
        assert_eq!(
            args("move-line 0 0 -40 --guard-lag 2").unwrap().command,
            Command::MoveLine(
                down.clone(),
                Some(Guard {
                    load_change_percent: None,
                    lag_deg: Some(2.0),
                    then: GuardThen::Hold,
                })
            )
        );
        assert_eq!(
            args("move-line 0 0 -40").unwrap().command,
            Command::MoveLine(down, None)
        );
        assert!(
            args("move-line 0 0 -40 --retreat 5").is_err(),
            "물러나기만으로는 지킴이가 아니다"
        );
        assert!(
            args("move-joint home --guard-load 15").is_err(),
            "지킴이는 직선에만"
        );
        assert!(args("gripper open --guard-lag 2").is_err());
    }

    #[test]
    fn a_guard_trip_shows_on_done() {
        let command = CommandRef { session: 1, id: 7 };
        assert_eq!(
            describe(&Event::Done {
                command,
                guard: None
            }),
            "끝났다 (명령 7)"
        );
        let trip = GuardTrip {
            cause: GuardCause::Load,
            joint: 3,
            value: 18.24,
            limit: 15.0,
            traveled_mm: 22.5,
        };
        assert_eq!(
            describe(&Event::Done {
                command,
                guard: Some(trip)
            }),
            "지킴이에 걸려 섰다 (명령 7): J3 부하 바뀜 18.2%, 기준 15.0%, 22.5 mm 간 자리"
        );
    }

    #[test]
    fn moves_take_names_angles_and_offsets() {
        assert_eq!(
            args("move-joint home").unwrap().command,
            Command::MoveJoint(Target::Named {
                name: "home".to_owned()
            })
        );
        // 음수는 옵션이 아니라 값이다
        assert_eq!(
            args("move-joint 0 -30 100 20 90 0").unwrap().command,
            Command::MoveJoint(Target::Joints {
                q_deg: [0.0, -30.0, 100.0, 20.0, 90.0, 0.0]
            })
        );
        let line = args("move-line 0 0 30 --tool --speed 20").unwrap();
        assert_eq!(
            line.command,
            Command::MoveLine(
                Target::Offset {
                    frame: Frame::Tool,
                    offset_mm: [0.0, 0.0, 30.0]
                },
                None
            )
        );
        assert_eq!(line.speed, Some(20.0));
        assert!(args("move-joint 1 2 3").is_err());
        assert!(args("move-line 1 2").is_err());
    }

    #[test]
    fn jogs_and_steps_take_a_kind_and_six_axes() {
        let jog = args("jog joint 0 0 0 0 0 1 --for 2 --level normal").unwrap();
        assert_eq!(
            jog.command,
            Command::Jog(
                Jog {
                    kind: JogKind::Joint,
                    frame: JogFrame::Base,
                    axes: [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
                    speed: JogSpeed::Normal,
                },
                2.0
            )
        );
        assert_eq!(
            args("step cartesian 0 0 -1 0 0 0 --frame tool --level large")
                .unwrap()
                .command,
            Command::Step(JogStep {
                kind: JogKind::Cartesian,
                frame: JogFrame::Tool,
                axes: [0, 0, -1, 0, 0, 0],
                size: StepSize::Large,
            })
        );
        assert!(args("--pendant wake").unwrap().pendant);
        assert!(args("jog joint 0 0 0 0 0 2").is_err(), "축은 -1 ~ 1");
        assert!(args("step joint 0 0 0 0 0 0.5").is_err(), "걸음은 -1, 0, 1");
        assert!(
            args("step joint 0 0 0 0 0 0").is_err(),
            "걸음은 한 축은 민다"
        );
        assert!(args("jog joint 0 0 0 0 0 1 --level small").is_err());
        assert!(args("step joint 0 0 0 0 0 1 --for 2").is_err());
        assert!(args("wake --frame tool").is_err());
    }

    #[test]
    fn mistakes_are_refused() {
        assert!(args("").is_err());
        assert!(args("fly").is_err());
        assert!(args("wake now").is_err());
        assert!(args("mode fast").is_err());
        assert!(args("--tool wake").is_err());
        assert!(args("--speed 50 rest").is_err());
        assert!(args("move-joint home --frobnicate").is_err());
        assert_eq!(args("--help"), Err(String::new()));
    }
}
