//! 컨트롤러 쪽: 로봇 모듈 손님으로 붙고, 판을 맞추고, 상태와 이벤트를 버스로 옮긴다. 끊기면 다시 붙는다
//! (0050의 11, 12).
//!
//! - 컨트롤러에서 [`SILENCE`] 동안 아무것도 오지 않으면 끊긴 것으로 보고 끊은 뒤 다시 붙는다: 상대가 닫지 못하고
//!   죽으면(전원, 선) 연결이 닫히지 않는다. 컨트롤러도 같은 시간 동안 이 손님에게서 아무것도 오지 않으면 끊고 팔을
//!   세운다.
//! - 컨트롤러 이벤트를 놓치면(쌓아 둘 수를 넘으면) 끝 이벤트의 짝을 믿을 수 없어 끊고 다시 붙는다 (컨트롤러가 팔을
//!   세우고, 기다리던 명령은 `failed`다).

use std::sync::Arc;
use std::time::Duration;

use horibot_api::bus::{FromRobot, RobotEvent};
use horibot_api::{Backend, ClientKind, Event, ReplyCode};
use horibot_client::{Error, Robot, StateAt, Welcome};
use horibot_collision::{Fingers, RobotFile};
use tokio::sync::{broadcast, watch};

use super::control::stop_lock;
use super::shared::{Link, Waiting};
use super::{Core, LINK_RETRY, Options, STATE_HZ};
use crate::frames::CellFrame;
use crate::path::EXTRA_MARGIN_MM;

/// 컨트롤러에서 이만큼 아무것도(상태, 이벤트) 오지 않으면 끊긴 것으로 본다: 컨트롤러가 손님을 보는 시간(5 s)과 같다.
/// 상태는 [`STATE_HZ`]로 온다
pub const SILENCE: Duration = Duration::from_secs(5);

/// 붙은 뒤의 일이 끝난 까닭.
enum Ended {
    /// 연결이 끊겼다: 다시 붙는다
    Lost(String),
    /// 판이 맞지 않는다: 로봇 모듈이 끝난다 (0046의 9)
    Fatal(String),
}

/// 컨트롤러에 붙어 있는 동안 상태와 이벤트를 옮기고, 끊기면 [`LINK_RETRY`]마다 다시 붙는다. 판이 맞지 않으면
/// 오류로 끝난다.
pub async fn run(core: Arc<Core>, options: Options, collision_hash: String) -> Result<(), String> {
    let name = format!("로봇 모듈 ({})", options.robot);
    let mut failures = 0u64;
    loop {
        let robot = match Robot::connect(&options.controller, ClientKind::RobotModule, &name).await
        {
            Ok(robot) => robot,
            Err(Error::Refused { detail, .. }) => {
                // 컨트롤러가 인사를 받지 않았다: API 판이 다르다 (0046의 9)
                return Err(format!("컨트롤러가 인사를 받지 않았다: {detail}"));
            }
            Err(e) => {
                if failures == 0 {
                    eprintln!(
                        "컨트롤러 {}에 붙지 못했다: {e}. {} s마다 다시 붙는다",
                        options.controller,
                        LINK_RETRY.as_secs_f64()
                    );
                }
                failures += 1;
                tokio::time::sleep(LINK_RETRY).await;
                continue;
            }
        };
        failures = 0;
        match serve_link(&core, &options, &collision_hash, robot).await {
            Ended::Fatal(why) => return Err(why),
            Ended::Lost(why) => {
                eprintln!("컨트롤러 연결이 끊겼다: {why}");
                tokio::time::sleep(LINK_RETRY).await;
            }
        }
    }
}

/// 판 맞추기 (0046의 9): 로봇 이름과 부딪힘 형상 지문. API 판은 컨트롤러가 인사에서 본다.
fn check(welcome: &Welcome, robot: &str, collision_hash: &str) -> Result<(), String> {
    if welcome.robot != robot {
        return Err(format!(
            "컨트롤러의 로봇 이름이 {}인데 이 로봇 모듈은 {robot}이다 (--robot)",
            welcome.robot
        ));
    }
    if welcome.collision_hash != collision_hash {
        return Err(format!(
            "부딪힘 형상 지문이 다르다: 컨트롤러 {}, 로봇 모듈 {collision_hash} (--collision의 자료). 같은 판의 \
             data/collision을 쓴다",
            welcome.collision_hash
        ));
    }
    Ok(())
}

/// 컨트롤러의 로봇 모델: 기구학 지문이 인사와 같아야 한다.
async fn model_of(robot: &Robot, welcome: &Welcome) -> Result<RobotFile, Ended> {
    let value = match robot.robot_model().await {
        Ok(value) => value,
        Err(Error::Closed(why)) => return Err(Ended::Lost(why)),
        Err(Error::Timeout) => return Err(Ended::Lost("로봇 모델의 답이 오지 않았다".to_owned())),
        Err(e) => return Err(Ended::Fatal(format!("로봇 모델을 받지 못했다: {e}"))),
    };
    let model = RobotFile::from_value(serde_json::Value::Object(value))
        .map_err(|e| Ended::Fatal(format!("컨트롤러의 로봇 모델: {e}")))?;
    if model.kinematics_hash != welcome.kinematics_hash {
        return Err(Ended::Fatal(format!(
            "로봇 모델의 기구학 지문 {}이 인사의 {}와 다르다",
            model.kinematics_hash, welcome.kinematics_hash
        )));
    }
    Ok(model)
}

/// 붙은 연결 하나: 판을 맞추고, 끊길 때까지 상태와 이벤트를 옮긴다.
async fn serve_link(core: &Core, options: &Options, collision_hash: &str, robot: Robot) -> Ended {
    let welcome = robot.welcome().clone();
    if let Err(why) = check(&welcome, &options.robot, collision_hash) {
        return Ended::Fatal(why);
    }
    // 이벤트는 붙은 때부터 받는다 (모델을 받는 동안 온 것도 옮긴다)
    let events = robot.events();
    let states = robot.states();
    let model = match model_of(&robot, &welcome).await {
        Ok(model) => model,
        Err(ended) => return ended,
    };
    let Some(frame) = welcome.base.as_ref().and_then(CellFrame::new) else {
        return Ended::Fatal("인사의 베이스 자세(base)가 없거나 틀리다".to_owned());
    };
    // 컨트롤러와 같은 형상(지문을 봤다)과 기구학, 쓸고 간 손가락
    let collision = match model.model(&options.collision, Fingers::Swept) {
        Ok(collision) => collision,
        Err(e) => return Ended::Fatal(format!("부딪힘 검사를 만들지 못했다: {e}")),
    };
    if let Err(e) = robot.subscribe(STATE_HZ).await {
        return Ended::Lost(format!("상태를 받지 못했다: {e}"));
    }
    let robot = Arc::new(robot);
    let (bus, shared) = (&core.bus, &core.shared);
    let session = welcome.session;
    bus.clock.set_sim(welcome.backend == Backend::Sim);
    println!(
        "컨트롤러에 붙었다: {} ({}, {})",
        welcome.robot,
        welcome.controller,
        match welcome.backend {
            Backend::Sim => "시뮬레이션",
            Backend::Real => "실물",
        }
    );
    let planning = collision.with_margin(collision.margin() + EXTRA_MARGIN_MM);
    shared.connected(Link {
        robot: Arc::clone(&robot),
        welcome,
        model: Arc::new(model),
        collision: Arc::new(collision),
        planning: Arc::new(planning),
        frame,
    });
    let missed = lock_missed_stop(core, &robot).await;
    bus.put(
        &bus.keys.info,
        FromRobot::Info(Box::new(shared.info())),
        false,
    )
    .await;
    bus.put(
        &bus.keys.events,
        FromRobot::Event(RobotEvent::ControllerLink {
            connected: true,
            detail: None,
        }),
        false,
    )
    .await;
    let why = match missed {
        Ok(()) => forward(core, &robot, session, states, events).await,
        Err(why) => {
            robot.abort();
            why
        }
    };
    let orphans = shared.disconnected();
    bus.put(
        &bus.keys.info,
        FromRobot::Info(Box::new(shared.info())),
        false,
    )
    .await;
    // 끝을 기다리던 응용 명령: 끝 이벤트가 오지 않는다 (컨트롤러가 움직이던 팔을 보호 정지로 세웠다, 0047의 3)
    for Waiting { module, request } in orphans {
        bus.put(
            &bus.keys.events,
            FromRobot::Event(RobotEvent::Failed {
                module,
                request,
                detail: format!("컨트롤러 연결이 끊겼다: {why}"),
            }),
            false,
        )
        .await;
    }
    bus.put(
        &bus.keys.state,
        FromRobot::State(Box::new(shared.robot_state())),
        false,
    )
    .await;
    bus.put(
        &bus.keys.events,
        FromRobot::Event(RobotEvent::ControllerLink {
            connected: false,
            detail: Some(why.clone()),
        }),
        false,
    )
    .await;
    Ended::Lost(why)
}

/// 끊긴 동안 누른 정지 키: 다시 붙으면 잠금부터 건다 (모듈 설명의 [`super::control`]). 잠금을 보내지 못했으면 그
/// 까닭이다 (끊고 다시 붙는다).
async fn lock_missed_stop(core: &Core, robot: &Robot) -> Result<(), String> {
    let Some(sender) = core.shared.missed_stop() else {
        return Ok(());
    };
    match robot.request(stop_lock(&sender)).await {
        Ok((_, reply)) => {
            if reply.code != ReplyCode::Ok {
                eprintln!(
                    "끊긴 동안 누른 정지 키의 잠금을 컨트롤러가 받지 않았다: {}",
                    reply.detail.unwrap_or_default()
                );
            }
            core.shared.clear_missed_stop();
            Ok(())
        }
        Err(e) => Err(format!("끊긴 동안 누른 정지 키의 잠금을 걸지 못했다: {e}")),
    }
}

/// 끊길 때까지 상태와 이벤트를 버스로 옮긴다. 끊긴 까닭을 돌려준다.
async fn forward(
    core: &Core,
    robot: &Robot,
    session: u64,
    mut states: watch::Receiver<Option<Arc<StateAt>>>,
    mut events: broadcast::Receiver<Event>,
) -> String {
    let (bus, shared) = (&core.bus, &core.shared);
    let closed = || robot.closed().unwrap_or_else(|| "연결이 끊겼다".to_owned());
    let mut heard = tokio::time::Instant::now();
    loop {
        tokio::select! {
            () = tokio::time::sleep_until(heard + SILENCE) => {
                robot.abort();
                return format!(
                    "컨트롤러에서 {} s 동안 아무것도 오지 않았다",
                    SILENCE.as_secs()
                );
            }
            changed = states.changed() => {
                if changed.is_err() {
                    return closed();
                }
                heard = tokio::time::Instant::now();
                let Some(at) = states.borrow_and_update().clone() else {
                    continue;
                };
                if bus.clock.is_sim() {
                    bus.clock.advance(at.t_ms);
                }
                let state = shared.on_state(&at.state);
                bus.put(&bus.keys.state, FromRobot::State(Box::new(state)), true).await;
                // 시뮬레이션의 셀 시계는 상태마다 낸다 (실행 루프의 박자가 시뮬레이션 시각을 따른다)
                if bus.clock.is_sim() {
                    bus.put(&bus.keys.clock, FromRobot::Clock, true).await;
                }
            }
            event = events.recv() => match event {
                Ok(event) => {
                    heard = tokio::time::Instant::now();
                    core.on_controller_event(&event, session).await;
                    let event = core.bus_event(event, session);
                    bus.put(&bus.keys.events, FromRobot::Event(event), false).await;
                }
                Err(broadcast::error::RecvError::Lagged(missed)) => {
                    robot.abort();
                    return format!(
                        "컨트롤러 이벤트 {missed}개를 놓쳐 끝 이벤트의 짝을 믿을 수 없다"
                    );
                }
                Err(broadcast::error::RecvError::Closed) => return closed(),
            },
        }
    }
}
