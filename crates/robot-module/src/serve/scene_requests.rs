//! 장면 바꾸기 (0050의 5): `cell/scene`으로 받는다. 임대를 쥔 모듈만 바꾼다. 틀린 명령은 장면을 그대로 둔다.
//!
//! - 붙이기와 떼기는 팔이 서 있을 때만 받는다 (지금 팔 자세로 물체와 링크 6 사이 자세를 정한다). 무게는 컨트롤러의
//!   든 짐으로 보내고, 컨트롤러가 받지 않으면 장면도 바꾸지 않는다.
//! - 바뀐 장면은 `cell/scene/state`로 내고, 로봇 상태의 장면 지문도 바뀐다.

use horibot_api::bus::{BusAnswer, BusReply, FromRobot, SceneAttach, SceneDetach, ToRobot};
use horibot_api::{Motion, Payload, ReplyCode, SetPayload, State, ToController};

use super::Core;
use super::requests::{answer, from_controller, from_error};
use super::shared::{Link, joints};
use crate::scene::BusScene;

/// 팔이 서 있다: 움직이지 않고, 도는 명령도 줄에 선 명령도 없다.
fn still(state: &State) -> bool {
    state.motion == Motion::Still && state.running.is_none() && state.queued == 0
}

impl Core {
    /// 장면 바꾸기 하나.
    pub async fn scene_request(&self, sender: &str, request: &ToRobot) -> BusReply {
        if let Err(reply) = self.check_lease(sender) {
            return *reply;
        }
        let mut scene = self.shared.scene();
        let changed = match request {
            ToRobot::SceneAdd(add) => scene.add(&add.objects),
            ToRobot::SceneRemove(remove) => scene.remove(&remove.names),
            ToRobot::SceneMove(moved) => scene.move_object(&moved.name, &moved.pose),
            ToRobot::SceneGroup(group) => scene.replace_group(&group.group, &group.objects),
            ToRobot::SceneClear => {
                let held = !scene.attachments().is_empty();
                scene.clear();
                if held {
                    // 붙인 물체도 떼었다: 든 짐을 지운다
                    let Some(link) = self.shared.link() else {
                        return answer(
                            ReplyCode::BadState,
                            "컨트롤러에 붙지 않아 든 짐을 지우지 못한다",
                        );
                    };
                    let reply = self.send_payload(&link, &scene).await;
                    if reply.code != ReplyCode::Ok {
                        return reply;
                    }
                }
                Ok(())
            }
            ToRobot::SceneAttach(attach) => return self.attach(scene, attach).await,
            ToRobot::SceneDetach(detach) => return self.detach(scene, detach).await,
            _ => return answer(ReplyCode::BadValue, "장면 바꾸기가 아니다"),
        };
        match changed {
            Ok(()) => self.commit_scene(scene).await,
            Err(why) => answer(ReplyCode::BadValue, why),
        }
    }

    /// 붙이기: 팔이 섰을 때, 지금 자세의 링크 6에.
    async fn attach(&self, mut scene: BusScene, attach: &SceneAttach) -> BusReply {
        if attach.robot != self.shared.robot() {
            return answer(
                ReplyCode::BadValue,
                format!(
                    "{}: 이 로봇 모듈은 {}의 것이다",
                    attach.robot,
                    self.shared.robot()
                ),
            );
        }
        let (link, q) = match self.still_arm() {
            Ok(found) => found,
            Err(reply) => return *reply,
        };
        let link6 = link.link6_in_cell(&q);
        if let Err(why) = scene.attach(
            &attach.name,
            &attach.robot,
            attach.mass_g,
            attach.center_mm,
            &link6,
        ) {
            return answer(ReplyCode::BadValue, why);
        }
        let reply = self.send_payload(&link, &scene).await;
        if reply.code != ReplyCode::Ok {
            return reply;
        }
        self.commit_scene(scene).await
    }

    /// 떼기: 팔이 섰을 때, 지금 자리에 놓는다.
    async fn detach(&self, mut scene: BusScene, detach: &SceneDetach) -> BusReply {
        let (link, q) = match self.still_arm() {
            Ok(found) => found,
            Err(reply) => return *reply,
        };
        let link6 = link.link6_in_cell(&q);
        if let Err(why) = scene.detach(&detach.name, &link6) {
            return answer(ReplyCode::BadValue, why);
        }
        let reply = self.send_payload(&link, &scene).await;
        if reply.code != ReplyCode::Ok {
            return reply;
        }
        self.commit_scene(scene).await
    }

    /// 붙은 컨트롤러와, 서 있는 팔의 관절 각 [rad]. 거절하는 답은 커서 상자에 둔다.
    fn still_arm(&self) -> Result<(std::sync::Arc<Link>, [f64; 6]), Box<BusReply>> {
        let refuse = |why: &str| Box::new(answer(ReplyCode::BadState, why));
        let link = self
            .shared
            .link()
            .ok_or_else(|| refuse("컨트롤러에 붙지 않았다"))?;
        let state = self
            .shared
            .last_state()
            .ok_or_else(|| refuse("아직 팔의 상태를 받지 못했다"))?;
        if !still(&state) {
            return Err(refuse(
                "팔이 선 뒤에 붙이고 뗀다 (도는 명령과 줄에 선 명령이 없을 때)",
            ));
        }
        let q = joints(&state).ok_or_else(|| refuse("관절 각을 다 읽지 못했다"))?;
        Ok((link, q))
    }

    /// 장면의 든 짐을 컨트롤러에 보낸다 (0050의 8): 붙인 물체 모두의 무게와 링크 6 좌표계의 무게 중심. 없거나 무게가
    /// 0이면 지운다.
    pub async fn send_payload(&self, link: &Link, scene: &BusScene) -> BusReply {
        let payload = scene
            .payload()
            .filter(|(mass, _)| *mass > 0.0)
            .map(|(mass_g, center_mm)| Payload { mass_g, center_mm });
        match link
            .robot
            .request(ToController::SetPayload(SetPayload { payload }))
            .await
        {
            Ok((_, reply)) => from_controller(&reply),
            Err(e) => from_error(&e),
        }
    }

    /// 바뀐 장면을 두고 내고, 지문을 답한다.
    async fn commit_scene(&self, scene: BusScene) -> BusReply {
        let fingerprint = scene.fingerprint();
        self.shared.set_scene(scene);
        self.publish_scene().await;
        self.publish_state().await;
        BusReply {
            code: ReplyCode::Ok,
            detail: None,
            blocked: None,
            tilt: None,
            result: Some(BusAnswer::Scene { fingerprint }),
        }
    }

    /// 지금 장면을 `cell/scene/state`로 낸다.
    pub async fn publish_scene(&self) {
        self.bus
            .put(
                &self.bus.keys.scene_state,
                FromRobot::Scene(Box::new(self.shared.scene_state())),
                false,
            )
            .await;
    }
}
