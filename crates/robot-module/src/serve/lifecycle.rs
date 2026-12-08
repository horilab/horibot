//! 버스의 쉬러 보내기와 일어나기 (0050의 10): 탑이 있어도 응용이 팔을 깨우고 쉬게 한다.
//!
//! - 쉬러 보내기: 장면을 피하는 길로 쉬는 자세 위까지 간 뒤 컨트롤러가 앉고 토크를 끈다 (쉬는 자세 위에서 컨트롤러의
//!   첫 후보는 J2만 움직이는 곧은 길이라 장면에 닿지 않는다). 답은 쉬는 자세 위까지의 계획이고, 끝(`done`)은 앉아
//!   토크를 끈 뒤다. 그리퍼가 물건을 쥐었으면 받지 않는다. 이미 꺼져 있으면 바로 끝이다.
//! - 일어나기: 쉬는 자세 위에서 갈 곳까지의 길을 먼저 찾는다 (막히면 깨우지 않는다). 컨트롤러가 쉬는 자세 위로
//!   일어나 서면, 선 자세에서 지금 장면으로 길을 다시 찾아 간다. 그 이동의 끝이 일어나기의 끝이다. 이미 일어나
//!   있으면 갈 곳까지 가기만 한다. 갈 곳을 주지 않으면 준비 자세(설치 설정에 있으면), 없으면 홈 자세다.
//! - 컨트롤러의 쉬러 가기와 쉬는 자세 위로 일어나기는 끝을 흐름 바뀜으로 알린다: 이 모듈이 컨트롤러 이벤트를 보며
//!   기다려 버스의 끝 이벤트로 바꾼다. 이벤트는 보내기 전에 듣기 시작한다 (끝을 놓치지 않는다).
//! - 뒤 걸음(쉬는 자세 위에서 앉기, 일어난 뒤 갈 곳까지 가기)은 줄과 같은 차례를 잡고, 그 명령을 보낸 모듈이 아직
//!   임대를 쥐었을 때만 간다 (그사이 임대가 바뀌었으면 `failed`).

use std::sync::Arc;
use std::time::Duration;

use horibot_api::bus::{BusAnswer, BusReply, FromRobot, MoveTarget, RobotEvent, Wake};
use horibot_api::{CommandRef, Event, Phase, PlanMotion, ReplyCode, ToController};
use horibot_client::{Finished, end_of};
use horibot_collision::Rules;
use tokio::sync::{MutexGuard, broadcast};

use super::Core;
use super::moves::{PathWork, ROUTE_BLEND_MM, fingers_of};
use super::requests::{answer, from_controller, from_error, ok};
use super::shared::{Link, Waiting};

/// 쉬는 자세 위 (로봇 설정의 공통 자세)
const ABOVE: &str = "rest_above";
/// 일어난 뒤 선 자세가 상태에 보이기를 기다리는 상한
const STAND_WAIT: Duration = Duration::from_secs(5);

fn done(waiting: Waiting) -> RobotEvent {
    RobotEvent::Done {
        module: waiting.module,
        request: waiting.request,
        guard: None,
        grip: None,
    }
}

fn failed(waiting: Waiting, detail: String) -> RobotEvent {
    RobotEvent::Failed {
        module: waiting.module,
        request: waiting.request,
        detail,
    }
}

/// 흐름의 이름 (사람이 읽는 글).
fn phase_name(phase: Phase) -> &'static str {
    match phase {
        Phase::Off => "꺼짐",
        Phase::Waking => "일어나는 중",
        Phase::Ready => "준비",
        Phase::Resting => "쉬러 가는 중",
        Phase::ShuttingDown => "파이를 끄는 중",
    }
}

/// 컨트롤러 명령 하나의 끝 이벤트를 기다린다. 연결이 끊기면 없다.
async fn wait_end(
    events: &mut broadcast::Receiver<Event>,
    command: CommandRef,
) -> Option<Finished> {
    loop {
        match events.recv().await {
            Ok(event) => {
                if let Some(end) = end_of(&event, command) {
                    return Some(end);
                }
            }
            Err(broadcast::error::RecvError::Lagged(_)) => {}
            Err(broadcast::error::RecvError::Closed) => return None,
        }
    }
}

/// 켜고 끄는 흐름의 바뀜을 `judge`가 판정할 때까지 기다린다 (`Ok`: 끝, `Err`: 그만둔 까닭). 보호 정지·고장이나 연결
/// 끊김도 그만둔 것이다.
async fn wait_phase(
    events: &mut broadcast::Receiver<Event>,
    judge: impl Fn(Phase, Option<String>) -> Option<Result<(), String>>,
) -> Result<(), String> {
    loop {
        match events.recv().await {
            Ok(Event::PhaseChanged { phase, detail }) => {
                if let Some(end) = judge(phase, detail) {
                    return end;
                }
            }
            Ok(Event::ProtectiveStop { detail, .. } | Event::Fault { detail, .. }) => {
                return Err(detail);
            }
            Ok(_) | Err(broadcast::error::RecvError::Lagged(_)) => {}
            Err(broadcast::error::RecvError::Closed) => {
                return Err("컨트롤러 연결이 끊겼다".to_owned());
            }
        }
    }
}

/// 일어나 준비가 된 팔의 자세 [rad] (실행 루프의 목표): 상태에 보일 때까지 기다린다.
async fn stood(link: &Link) -> Option<[f64; 6]> {
    let mut states = link.robot.states();
    let search = async {
        loop {
            let found = states.borrow_and_update().as_ref().and_then(|at| {
                (at.state.phase == Phase::Ready)
                    .then_some(at.state.target_deg)
                    .flatten()
            });
            if let Some(target) = found {
                return Some(target.map(f64::to_radians));
            }
            if states.changed().await.is_err() {
                return None;
            }
        }
    };
    tokio::time::timeout(STAND_WAIT, search)
        .await
        .ok()
        .flatten()
}

impl Core {
    /// 버스 명령의 끝을 이벤트 키로 낸다.
    async fn emit(&self, event: RobotEvent) {
        self.bus
            .put(&self.bus.keys.events, FromRobot::Event(event), false)
            .await;
    }

    /// 뒤 걸음의 차례를 잡는다: 그 명령을 보낸 모듈이 아직 임대를 쥐었을 때만 (아니면 그 까닭).
    async fn step_turn(&self, waiting: &Waiting) -> Result<MutexGuard<'_, ()>, String> {
        let turn = self.turn.lock().await;
        match self.shared.lease() {
            Some(holder) if holder.module == waiting.module => Ok(turn),
            _ => Err("그사이 임대가 풀렸다 (조종권이 바뀌었거나 임대 신호가 끊겼다)".to_owned()),
        }
    }

    /// 장면을 피하는 길 (길 찾기, 계획 여유): 시작을 뺀 경유 자세 [°]. 이미 그 자리면 비었다. 못 찾으면 막힌 답.
    async fn find_path(
        &self,
        link: &Arc<Link>,
        start: [f64; 6],
        goal: [f64; 6],
    ) -> Result<Vec<[f64; 6]>, Box<BusReply>> {
        let work = PathWork {
            link: Arc::clone(link),
            scene: self.shared.scene(),
            rules: Rules::default(),
            fingers: fingers_of(self.shared.line_fingers()),
            start,
            goal,
            search: true,
            precise: false,
            payload: None,
            keep: None,
        };
        match tokio::task::spawn_blocking(move || work.run()).await {
            Ok(Ok((path, _))) if path.found => Ok(path.waypoints_deg),
            Ok(Ok((path, detail))) => Err(Box::new(BusReply {
                code: ReplyCode::Blocked,
                detail,
                blocked: path.blocked,
                tilt: path.tilt,
                result: None,
            })),
            Ok(Err(why)) => Err(Box::new(answer(ReplyCode::Failed, why))),
            Err(e) => Err(Box::new(answer(
                ReplyCode::Failed,
                format!("길 찾기가 멈췄다: {e}"),
            ))),
        }
    }

    /// 쉬러 보내기 (모듈 설명).
    pub async fn rest_request(&self, sender: &str, id: Option<u64>) -> BusReply {
        if let Err(reply) = self.check_lease(sender) {
            return *reply;
        }
        let Some(id) = id else {
            return answer(
                ReplyCode::BadValue,
                "쉬러 보내기에는 번호(id)가 있어야 한다: 끝 이벤트를 그 번호로 짝짓는다",
            );
        };
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        let Some(state) = self.shared.last_state() else {
            return answer(ReplyCode::BadState, "아직 팔의 상태를 받지 못했다");
        };
        let waiting = Waiting {
            module: sender.to_owned(),
            request: id,
        };
        match state.phase {
            Phase::Off => {
                // 이미 앉아 토크를 껐다
                self.emit(done(waiting)).await;
                return ok();
            }
            Phase::Ready => {}
            phase => {
                return answer(
                    ReplyCode::BadState,
                    format!("준비가 아니다 ({})", phase_name(phase)),
                );
            }
        }
        if state
            .gripper
            .as_ref()
            .is_some_and(|gripper| gripper.held.is_some())
        {
            return answer(
                ReplyCode::BadState,
                "그리퍼가 물건을 쥐고 있다: 내려놓고 편 뒤 쉬러 보낸다 (컨트롤러의 부딪힘 검사가 그 물건을 모른다)",
            );
        }
        let Some(above) = link.model.pose(ABOVE) else {
            return answer(
                ReplyCode::Failed,
                "로봇 모델에 쉬는 자세 위(rest_above)가 없다",
            );
        };
        let Some(start) = self.shared.line_start() else {
            return answer(
                ReplyCode::BadState,
                "지금 자세를 모른다 (관절 각을 다 읽지 못했다)",
            );
        };
        let waypoints = match self.find_path(&link, start, above).await {
            Ok(waypoints) => waypoints,
            Err(reply) => return *reply,
        };
        // 이동과 쉬러 가기의 끝을 놓치지 않게 보내기 전에 듣는다
        let events = link.robot.events();
        let (command, result) = if waypoints.is_empty() {
            (None, None)
        } else {
            let motion = PlanMotion::Waypoints {
                q_deg: waypoints,
                speed_percent: None,
                accel_percent: None,
                blend_mm: Some(ROUTE_BLEND_MM),
            };
            let scene = self.shared.scene();
            match self
                .queue_motion(&link, motion, false, scene, Rules::default(), None, None)
                .await
            {
                Ok(queued) => (
                    Some(queued.command),
                    Some(BusAnswer::Move { plan: queued.plan }),
                ),
                Err(reply) => return *reply,
            }
        };
        let core = self.clone();
        tokio::spawn(async move { core.finish_rest(link, events, command, waiting).await });
        BusReply {
            code: ReplyCode::Ok,
            detail: None,
            blocked: None,
            tilt: None,
            result,
        }
    }

    /// 쉬는 자세 위까지 간 뒤 컨트롤러가 앉고 토크를 끄면 끝을 낸다.
    async fn finish_rest(
        &self,
        link: Arc<Link>,
        mut events: broadcast::Receiver<Event>,
        command: Option<u64>,
        waiting: Waiting,
    ) {
        if let Some(id) = command {
            let command = CommandRef {
                session: link.robot.session(),
                id,
            };
            match wait_end(&mut events, command).await {
                Some(Finished::Done | Finished::Gripper { .. }) => {}
                Some(Finished::Cancelled) => {
                    return self
                        .emit(RobotEvent::Cancelled {
                            module: waiting.module,
                            request: waiting.request,
                        })
                        .await;
                }
                Some(Finished::Failed(detail)) => {
                    return self
                        .emit(failed(
                            waiting,
                            format!("쉬는 자세 위로 가지 못했다: {detail}"),
                        ))
                        .await;
                }
                None => {
                    return self
                        .emit(failed(waiting, "컨트롤러 연결이 끊겼다".to_owned()))
                        .await;
                }
            }
        }
        // 앉기: 줄과 같은 차례로, 임대를 다시 보고 보낸다
        let turn = match self.step_turn(&waiting).await {
            Ok(turn) => turn,
            Err(why) => {
                return self
                    .emit(failed(waiting, format!("쉬러 가지 않았다: {why}")))
                    .await;
            }
        };
        let sent = link.robot.request(ToController::Rest).await;
        drop(turn);
        match sent {
            Ok((_, reply)) if reply.code == ReplyCode::Ok => {}
            Ok((_, reply)) => {
                let why = from_controller(&reply).detail.unwrap_or_default();
                return self
                    .emit(failed(waiting, format!("쉬러 가기를 받지 않았다: {why}")))
                    .await;
            }
            Err(e) => {
                let why = from_error(&e).detail.unwrap_or_default();
                return self
                    .emit(failed(waiting, format!("쉬러 가기를 보내지 못했다: {why}")))
                    .await;
            }
        }
        // 앉아 토크를 끄면 꺼짐이다. 그만두면 준비로 돌아온다 (까닭이 실린다)
        let seated = wait_phase(&mut events, |phase, detail| match phase {
            Phase::Off => Some(Ok(())),
            Phase::Ready => Some(Err(
                detail.unwrap_or_else(|| "쉬러 가다 그만뒀다".to_owned())
            )),
            _ => None,
        })
        .await;
        let event = match seated {
            Ok(()) => done(waiting),
            Err(why) => failed(waiting, format!("앉지 못했다: {why}")),
        };
        self.emit(event).await;
    }

    /// 일어나기 (모듈 설명).
    pub async fn wake_request(&self, sender: &str, id: Option<u64>, wake: &Wake) -> BusReply {
        if let Err(reply) = self.check_lease(sender) {
            return *reply;
        }
        let Some(id) = id else {
            return answer(
                ReplyCode::BadValue,
                "일어나기에는 번호(id)가 있어야 한다: 끝 이벤트를 그 번호로 짝짓는다",
            );
        };
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        let Some(state) = self.shared.last_state() else {
            return answer(ReplyCode::BadState, "아직 팔의 상태를 받지 못했다");
        };
        let waiting = Waiting {
            module: sender.to_owned(),
            request: id,
        };
        // 갈 곳: 주지 않으면 준비 자세(설치 설정에 있으면), 없으면 홈 자세
        let to = wake.to.clone().unwrap_or_else(|| MoveTarget::Named {
            name: if link.welcome.poses.iter().any(|name| name == "ready") {
                "ready"
            } else {
                "home"
            }
            .to_owned(),
        });
        match state.phase {
            Phase::Off => {
                let Some(above) = link.model.pose(ABOVE) else {
                    return answer(
                        ReplyCode::Failed,
                        "로봇 모델에 쉬는 자세 위(rest_above)가 없다",
                    );
                };
                let goal = match self.resolve(&link, &to, Some(&above)).await {
                    Ok(goal) => goal,
                    Err(reply) => return *reply,
                };
                // 쉬는 자세 위에서 갈 곳까지 길이 있어야 깨운다
                if let Err(reply) = self.find_path(&link, above, goal).await {
                    return *reply;
                }
                let events = link.robot.events();
                match link.robot.request(ToController::WakeAbove).await {
                    Ok((_, reply)) if reply.code == ReplyCode::Ok => {}
                    Ok((_, reply)) => return from_controller(&reply),
                    Err(e) => return from_error(&e),
                }
                let core = self.clone();
                tokio::spawn(async move { core.finish_wake(link, events, goal, waiting).await });
                ok()
            }
            Phase::Ready => {
                let Some(start) = self.shared.line_start() else {
                    return answer(
                        ReplyCode::BadState,
                        "지금 자세를 모른다 (관절 각을 다 읽지 못했다)",
                    );
                };
                let goal = match self.resolve(&link, &to, Some(&start)).await {
                    Ok(goal) => goal,
                    Err(reply) => return *reply,
                };
                match self.go_to(&link, start, goal, waiting).await {
                    Ok(result) => BusReply {
                        code: ReplyCode::Ok,
                        detail: None,
                        blocked: None,
                        tilt: None,
                        result,
                    },
                    Err(reply) => *reply,
                }
            }
            phase => answer(
                ReplyCode::BadState,
                format!("꺼짐이나 준비가 아니다 ({})", phase_name(phase)),
            ),
        }
    }

    /// 쉬는 자세 위에 서면, 선 자세에서 지금 장면으로 길을 다시 찾아 갈 곳까지 보낸다.
    async fn finish_wake(
        &self,
        link: Arc<Link>,
        mut events: broadcast::Receiver<Event>,
        goal: [f64; 6],
        waiting: Waiting,
    ) {
        let woke = wait_phase(&mut events, |phase, detail| match (phase, detail) {
            (Phase::Ready, None) => Some(Ok(())),
            (Phase::Ready, Some(why)) => {
                Some(Err(format!("일어났으나 쉬는 자세 위로 가지 못했다: {why}")))
            }
            (Phase::Off, why) => Some(Err(format!("일어나지 못했다: {}", why.unwrap_or_default()))),
            _ => None,
        })
        .await;
        if let Err(why) = woke {
            return self.emit(failed(waiting, why)).await;
        }
        let Some(start) = stood(&link).await else {
            return self
                .emit(failed(
                    waiting,
                    "일어난 뒤 선 자세가 상태에 보이지 않았다".to_owned(),
                ))
                .await;
        };
        // 갈 곳까지: 줄과 같은 차례로, 임대를 다시 보고 간다 (그사이 받은 그리퍼 명령의 폭으로 검사한다)
        let turn = match self.step_turn(&waiting).await {
            Ok(turn) => turn,
            Err(why) => {
                return self
                    .emit(failed(
                        waiting,
                        format!("쉬는 자세 위에서 갈 곳으로 가지 않았다: {why}"),
                    ))
                    .await;
            }
        };
        let went = self.go_to(&link, start, goal, waiting.clone()).await;
        drop(turn);
        if let Err(reply) = went {
            let why = reply.detail.unwrap_or_else(|| "길이 막혔다".to_owned());
            self.emit(failed(
                waiting,
                format!("쉬는 자세 위에서 갈 곳으로 가지 못했다: {why}"),
            ))
            .await;
        }
    }

    /// 장면을 피하는 길로 갈 곳까지 간다: 그 이동의 끝이 `waiting`의 끝이다. 이미 그 자리면 바로 끝을 낸다. 받은
    /// 이동의 계획을 돌려준다.
    async fn go_to(
        &self,
        link: &Arc<Link>,
        start: [f64; 6],
        goal: [f64; 6],
        waiting: Waiting,
    ) -> Result<Option<BusAnswer>, Box<BusReply>> {
        let waypoints = self.find_path(link, start, goal).await?;
        if waypoints.is_empty() {
            self.emit(done(waiting)).await;
            return Ok(None);
        }
        let motion = PlanMotion::Waypoints {
            q_deg: waypoints,
            speed_percent: None,
            accel_percent: None,
            blend_mm: Some(ROUTE_BLEND_MM),
        };
        let scene = self.shared.scene();
        let queued = self
            .queue_motion(
                link,
                motion,
                false,
                scene,
                Rules::default(),
                Some(waiting),
                None,
            )
            .await?;
        Ok(Some(BusAnswer::Move { plan: queued.plan }))
    }
}
