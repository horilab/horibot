//! 응용의 명령 (0050의 3, 12): 묻고 답 키(`robot/<로봇>/request`, `cell/scene`)로 받아 답하고, 묻고 답한 것을 기록
//! 키(`robot/<로봇>/record`)로 다시 낸다 (Zenoh의 묻고 답은 구독하는 기록기에 가지 않는다).
//!
//! - 팔과 장면을 바꾸는 명령은 받은 차례대로 하나씩 한다 (줄 하나): 이동은 앞 이동의 끝 자세에서 계획하고, 장면을
//!   바꾸기 전에 받은 이동은 바꾸기 전 장면으로 본다.
//! - 움직이지 않고 묻기만 하는 것(길, 자세 목록)은 따로 돌린다 (길 찾기가 줄을 붙잡지 않는다).
//! - 조종권이 드는 명령은 봉투의 `sender`가 임대를 쥔 모듈이어야 받는다 (0050의 12).

use std::sync::Arc;

use horibot_api::bus::{BusEnvelope, BusReply, FromRobot, LeaseHolder, Record, ToRobot};
use horibot_api::{Reply, ReplyCode, ToController};
use horibot_client::Error;
use tokio::sync::mpsc;
use zenoh::query::Query;

use super::Core;

/// 받은 명령 하나.
pub struct Incoming {
    /// 받은 키
    pub key: String,
    pub request: BusEnvelope<ToRobot>,
    pub query: Query,
}

/// 답을 만든다.
pub fn answer(code: ReplyCode, detail: impl Into<String>) -> BusReply {
    BusReply {
        code,
        detail: Some(detail.into()),
        blocked: None,
        tilt: None,
        result: None,
    }
}

pub fn ok() -> BusReply {
    BusReply {
        code: ReplyCode::Ok,
        detail: None,
        blocked: None,
        tilt: None,
        result: None,
    }
}

/// 컨트롤러의 답 → 버스의 답 (결과는 명령마다 따로 옮긴다).
pub fn from_controller(reply: &Reply) -> BusReply {
    BusReply {
        code: reply.code,
        detail: reply.detail.clone(),
        blocked: None,
        tilt: None,
        result: None,
    }
}

/// 클라이언트 오류 → 버스의 답.
pub fn from_error(error: &Error) -> BusReply {
    match error {
        Error::Refused { code, detail } => answer(*code, detail.clone()),
        Error::Closed(why) | Error::Connect(why) => answer(
            ReplyCode::BadState,
            format!("컨트롤러 연결이 끊겼다: {why}"),
        ),
        Error::Timeout => answer(ReplyCode::Failed, error.to_string()),
        Error::Protocol(why) => answer(ReplyCode::Failed, why.clone()),
    }
}

/// 받은 키의 이름 (봉투의 갈래가 그 키로 오는 것인지 본다).
fn wrong_key(core: &Core, key: &str, request: &ToRobot) -> Option<String> {
    let keys = &core.bus.keys;
    let scene = matches!(
        request,
        ToRobot::SceneAdd(_)
            | ToRobot::SceneRemove(_)
            | ToRobot::SceneMove(_)
            | ToRobot::SceneGroup(_)
            | ToRobot::SceneAttach(_)
            | ToRobot::SceneDetach(_)
            | ToRobot::SceneClear
    );
    let streamed = matches!(
        request,
        ToRobot::Lease | ToRobot::Stop | ToRobot::Confirm(_)
    );
    if streamed {
        return Some("임대 신호, 정지, 사람 확인은 흘림 키로 보낸다 (묻고 답이 아니다)".to_owned());
    }
    match (scene, key == keys.scene) {
        (true, false) => Some(format!("장면 바꾸기는 {}로 보낸다", keys.scene)),
        (false, true) => Some(format!("{}는 장면 바꾸기만 받는다", keys.scene)),
        _ => None,
    }
}

/// 묻고 답 콜백: 읽어서 줄이나 따로 된 작업으로 넘긴다. 읽지 못하면 바로 답한다.
pub fn receive(core: &Arc<Core>, lane: &mpsc::UnboundedSender<Incoming>, query: Query) {
    let key = query.key_expr().as_str().to_owned();
    let bytes = query
        .payload()
        .map(|payload| payload.to_bytes().into_owned())
        .unwrap_or_default();
    let request: BusEnvelope<ToRobot> = match serde_json::from_slice(&bytes) {
        Ok(request) => request,
        Err(e) => {
            // 번호만이라도 읽어 답에 싣는다
            let id = serde_json::from_slice::<serde_json::Value>(&bytes)
                .ok()
                .and_then(|v| v.get("id").and_then(serde_json::Value::as_u64));
            let reply = answer(ReplyCode::BadValue, format!("명령을 읽지 못했다: {e}"));
            let payload = core
                .bus
                .envelope(&key, id, FromRobot::Reply(Box::new(reply)));
            let reply_key = query.key_expr().clone();
            tokio::spawn(async move {
                if let Err(e) = query.reply(reply_key, payload).await {
                    eprintln!("답하지 못했다: {e}");
                }
            });
            return;
        }
    };
    let incoming = Incoming {
        key,
        request,
        query,
    };
    if matches!(
        incoming.request.msg,
        ToRobot::Path(_)
            | ToRobot::Chain(_)
            | ToRobot::Ik(_)
            | ToRobot::Fk(_)
            | ToRobot::PoseList(_)
    ) {
        let core = Arc::clone(core);
        tokio::spawn(async move { core.handle(incoming).await });
    } else if let Err(mpsc::error::SendError(incoming)) = lane.send(incoming) {
        // 줄이 닫혔다: 끝나는 중이다
        let core = Arc::clone(core);
        tokio::spawn(async move {
            core.reply(
                &incoming,
                answer(ReplyCode::BadState, "로봇 모듈이 끝나는 중이다"),
            )
            .await;
        });
    }
}

/// 줄: 받은 차례대로 하나씩 한다 (쉬러 보내기·일어나기의 뒤 걸음과 같은 차례를 잡는다).
pub async fn lane(core: Arc<Core>, mut rx: mpsc::UnboundedReceiver<Incoming>) {
    while let Some(incoming) = rx.recv().await {
        let _turn = core.turn.lock().await;
        core.handle(incoming).await;
    }
}

impl Core {
    /// 명령 하나를 하고 답한 뒤 기록 키로 낸다.
    pub async fn handle(&self, incoming: Incoming) {
        let reply = match wrong_key(self, &incoming.key, &incoming.request.msg) {
            Some(why) => answer(ReplyCode::BadValue, why),
            None => self.dispatch(&incoming.request).await,
        };
        self.reply(&incoming, reply).await;
    }

    /// 답하고, 묻고 답한 것을 기록 키로 낸다.
    pub async fn reply(&self, incoming: &Incoming, reply: BusReply) {
        let payload = self.bus.envelope(
            &incoming.key,
            incoming.request.id,
            FromRobot::Reply(Box::new(reply.clone())),
        );
        if let Err(e) = incoming
            .query
            .reply(incoming.query.key_expr().clone(), payload)
            .await
        {
            eprintln!("{}에 답하지 못했다: {e}", incoming.key);
        }
        let record = Record {
            key: incoming.key.clone(),
            request: incoming.request.clone(),
            reply,
            reply_t: self.bus.clock.now(),
        };
        self.bus
            .put(
                &self.bus.keys.record,
                FromRobot::Record(Box::new(record)),
                false,
            )
            .await;
    }

    /// 명령의 갈래마다.
    async fn dispatch(&self, request: &BusEnvelope<ToRobot>) -> BusReply {
        let sender = request.sender.as_str();
        match &request.msg {
            ToRobot::TakeControl(take) => self.take_control(sender, &take.app).await,
            ToRobot::ReleaseControl => self.release_control(sender).await,
            ToRobot::Lock(lock) => {
                self.controller(ToController::Lock(lock.clone()), false, sender)
                    .await
            }
            ToRobot::SetSpeed(speed) => {
                self.controller(ToController::SetSpeed(speed.clone()), true, sender)
                    .await
            }
            ToRobot::ClearQueue => {
                self.controller(ToController::ClearQueue, true, sender)
                    .await
            }
            ToRobot::Move(request_move) => {
                self.move_request(sender, request.id, request_move).await
            }
            ToRobot::Path(query) => self.path_request(query).await,
            ToRobot::Chain(query) => self.chain_request(query).await,
            ToRobot::Ik(query) => self.ik_request(query).await,
            ToRobot::Fk(query) => self.fk_request(query).await,
            ToRobot::Gripper(command) => self.gripper_request(sender, request.id, command).await,
            ToRobot::PoseSet(set) => self.pose_set(sender, set).await,
            ToRobot::PoseDelete(name) => self.pose_delete(sender, name).await,
            ToRobot::PoseList(list) => self.pose_list(list).await,
            ToRobot::SceneAdd(_)
            | ToRobot::SceneRemove(_)
            | ToRobot::SceneMove(_)
            | ToRobot::SceneGroup(_)
            | ToRobot::SceneAttach(_)
            | ToRobot::SceneDetach(_)
            | ToRobot::SceneClear => self.scene_request(sender, &request.msg).await,
            ToRobot::Rest => self.rest_request(sender, request.id).await,
            ToRobot::Wake(wake) => self.wake_request(sender, request.id, wake).await,
            ToRobot::Lease | ToRobot::Stop | ToRobot::Confirm(_) => answer(
                ReplyCode::BadValue,
                "임대 신호, 정지, 사람 확인은 흘림 키로 보낸다",
            ),
        }
    }

    /// 조종권이 드는 명령이면 보낸 모듈이 임대를 쥐었는지 본다. 거절하는 답은 커서 상자에 둔다.
    pub fn check_lease(&self, sender: &str) -> Result<LeaseHolder, Box<BusReply>> {
        match self.shared.lease() {
            Some(holder) if holder.module == sender => Ok(holder),
            Some(holder) => Err(Box::new(answer(
                ReplyCode::NoControl,
                format!("조종권은 {}({})가 쥐었다", holder.module, holder.app),
            ))),
            None => Err(Box::new(answer(
                ReplyCode::NoControl,
                "조종권을 먼저 받는다 (take_control)",
            ))),
        }
    }

    /// 컨트롤러에 그대로 보내고 답을 옮긴다. `leased`면 임대를 쥔 모듈만 보낸다.
    async fn controller(&self, command: ToController, leased: bool, sender: &str) -> BusReply {
        if leased && let Err(reply) = self.check_lease(sender) {
            return *reply;
        }
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        match link.robot.request(command).await {
            Ok((_, reply)) => from_controller(&reply),
            Err(e) => from_error(&e),
        }
    }

    /// 조종권 받기 (0050의 12): 비었거나 이미 이 모듈이 쥐었을 때만. 컨트롤러 조종권은 로봇 모듈 손님으로 받는다.
    async fn take_control(&self, sender: &str, app: &str) -> BusReply {
        if let Err(why) = check_app(app) {
            return answer(ReplyCode::BadValue, why);
        }
        if let Some(holder) = self.shared.lease()
            && holder.module != sender
        {
            return answer(
                ReplyCode::NoControl,
                format!("조종권은 {}({})가 쥐었다", holder.module, holder.app),
            );
        }
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        self.shared.begin_take();
        match link.robot.request(ToController::TakeControl).await {
            Ok((_, reply)) if reply.code == ReplyCode::Ok => {
                self.shared.take_lease(LeaseHolder {
                    module: sender.to_owned(),
                    app: app.to_owned(),
                });
                // 붙인 물체가 있으면 든 짐을 다시 알린다 (컨트롤러가 다시 떴으면 잊었다)
                let scene = self.shared.scene();
                if !scene.attachments().is_empty() {
                    let reply = self.send_payload(&link, &scene).await;
                    if reply.code != ReplyCode::Ok {
                        eprintln!(
                            "붙인 물체의 든 짐을 다시 알리지 못했다: {}",
                            reply.detail.unwrap_or_default()
                        );
                    }
                }
                self.publish_state().await;
                ok()
            }
            Ok((_, reply)) => from_controller(&reply),
            Err(e) => from_error(&e),
        }
    }

    /// 조종권 돌려주기: 쥔 모듈만.
    async fn release_control(&self, sender: &str) -> BusReply {
        if let Err(reply) = self.check_lease(sender) {
            return *reply;
        }
        self.shared.end_lease();
        let reply = match self.shared.link() {
            Some(link) => match link.robot.request(ToController::ReleaseControl).await {
                Ok((_, reply)) => from_controller(&reply),
                Err(e) => from_error(&e),
            },
            None => ok(),
        };
        self.publish_state().await;
        reply
    }
}

/// 응용 이름: 소문자, 숫자, `-`, `_` (응용 자세의 이름 공간 `<응용>/…`, 0050의 6).
pub fn check_app(app: &str) -> Result<(), String> {
    let good = !app.is_empty()
        && app.len() <= 64
        && app
            .chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-' || c == '_');
    if good {
        Ok(())
    } else {
        Err(format!(
            "응용 이름은 소문자, 숫자, -, _만 쓴다 (64자까지): {app:?}"
        ))
    }
}
