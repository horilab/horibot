//! 이동, 길 물음, 그리퍼, 응용 자세 (0050의 4, 6, 8, 9).
//!
//! - 이동: 컨트롤러에서 계획만 받아(계획 번호와, 길을 관절 공간의 곧은 토막으로 나눈 자세) 장면과 견주고, 지나면 그
//!   번호로 실행시킨다. 로봇 자신·책상·벽은 컨트롤러와 같은 모형(쓸고 간 손가락, 컨트롤러의 여유)으로, 장면의 물체는
//!   줄 동안 손가락이 있을 수 있는 폭으로 본다. 길 전체를 한 번에 본다: 처음부터 여유 안인 짝은 길의 시작에서 한
//!   번만 정한다 ([`SceneCheck::polyline`]. 토막마다 정하면 조금씩 다가가는 길이 지난다).
//! - 길 물음: 조종권 없이 묻고 움직이지 않는다. 갈 곳은 이 모듈이 푼다: 관절, 이름 붙은 자세(로봇 모델의 공통 자세,
//!   없으면 컨트롤러의 자세 목록), 끝점 자세(시작에 가장 가까운 IK 해, 컨트롤러와 같은 셈). 상대 이동은 받지 않는다.
//!   로봇 자신·책상·벽은 계획 여유를 더한 모형으로 본다 ([`crate::path`]): 곧은 길로 지난다고 답한 길은 이동에서도
//!   지난다. 찾지 못한 까닭은 답의 `detail`에 쓴다.
//! - 끝 이벤트: 계획 실행과 그리퍼 명령의 (컨트롤러 연결, 명령 번호) → (보낸 모듈, 버스 번호)를 보내기 바로 전에
//!   넣고 ([`horibot_client::Robot::request_noted`]: 움직이지 않는 이동은 끝 이벤트가 답보다 먼저 온다), 끝 이벤트를
//!   `done`, `failed`, `cancelled`로 바꿔 낸다. 받지 않았거나 보내지 못한(연결이 닫힌) 명령의 짝은 뺀다. 컨트롤러
//!   연결이 끊기면 기다리던 명령은 `failed`다.
//! - 줄 동안의 손가락 폭: 줄이 비면 지금 폭 ± 1 mm. 그리퍼 명령을 보내면 그 목표 폭까지 넓히고, 폭을 주지 않은 쥔
//!   것 풀기는 ± [`RELEASE_SPAN_MM`] 넓힌다.
//! - 그리퍼 명령은 컨트롤러 줄에 세운다. 바로(`queued: false`)는 줄에 응용 명령이 없을 때만 받는다: 줄의 이동은 그
//!   폭으로 검사했고, 컨트롤러는 이동 중에 바로 움직인 그리퍼의 끝을 알리지 않는다. 줄이 비었으면 줄에 세워도 바로
//!   움직인다.
//! - 응용 자세: 넣기·고치기·지우기는 임대를 쥔 모듈이 제 응용의 이름 공간(`<응용>/…`)만 한다. 목록은 누구나 묻는다.
//! - 든 물체의 방향 조건 (`keep`, 0055의 2): 이동·사슬은 컨트롤러가 준 길, 길 물음은 찾은 길을 장면 검사와 같이
//!   따라 재고([`crate::keep`]), 넘으면 `blocked`로 받지 않는다. 답에 가장 기운 곳(`tilt`)을 싣는다. 정밀하게 서기와는
//!   같이 받지 않는다 ([`KEEP_PRECISE`]).

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use horibot_api::bus::{
    Blocked, BusAnswer, BusReply, ChainAnswer, ChainQuery, ChainStep, ChainStepAnswer, FkAnswer,
    FkQuery, GripEnd, GripperCommand, IkAnswer, IkQuery, Keep, MarginOverride, Move, MoveKind,
    MovePlan, MoveTarget, Nearness, OffsetFrame, PathAnswer, PathQuery, RobotEvent, Tilt,
    TouchPair,
};
use horibot_api::{
    Answer, Event, Frame, GripperGrasp, GripperOpen, GripperRelease, Plan, PlanMotion, PoseList,
    PoseName, PoseSet, Reply, ReplyCode, RunPlan, Target, ToController, TorqueBand,
};
use horibot_collision::{
    ArmSide, Clearance, Fingers, Model, OtherSide, PathReport, RobotFile, Rules, SceneCheck,
};
use horibot_kinematics::statics::{Masses, Payload};
use horibot_kinematics::{Vec3, precise, rotation};

use super::Core;
use super::requests::{answer, from_controller, from_error, ok};
use super::shared::{Link, Shared, Waiting};
use crate::keep::{Leaning, Upright};
use crate::path::{PathCost, plan_best};
use crate::scene::{BusScene, FINGERS, MARGIN_LIMIT, TABLE};

/// 폭을 주지 않은 쥔 것 풀기가 손가락을 데려갈 수 있는 폭 [mm]: 잡은 폭에서 로봇 설정의 풀기 거리(6 mm 가정)를
/// 넉넉히 덮는다
pub const RELEASE_SPAN_MM: f64 = 10.0;

/// [°] → [rad]
fn rad(q: &[f64; 6]) -> [f64; 6] {
    q.map(f64::to_radians)
}

/// [rad] → [°] (0.0001° 단위, 컨트롤러의 계획 답과 같다)
fn deg(q: &[f64; 6]) -> [f64; 6] {
    q.map(|v| (v.to_degrees() * 1e4).round() / 1e4 + 0.0)
}

/// 끝점 자세(셀 좌표계)의 IK 해 가운데 관절 한계 안인 것을 `near` [rad]에 가까운 차례로 (0055). 안 되면 답의 코드와
/// 까닭.
fn pose_solutions(
    link: &Link,
    xyz_mm: &[f64; 3],
    quat_xyzw: &[f64; 4],
    near: &[f64; 6],
) -> Result<Vec<[f64; 6]>, (ReplyCode, String)> {
    if !near.iter().all(|v| v.is_finite()) {
        return Err((
            ReplyCode::BadValue,
            format!("기준 자세에 수가 아닌 값이 있다: {near:?}"),
        ));
    }
    let base = link
        .frame
        .to_base(&horibot_api::Pose {
            xyz_mm: *xyz_mm,
            quat_xyzw: *quat_xyzw,
        })
        .ok_or_else(|| {
            (
                ReplyCode::BadValue,
                format!("끝점 자세가 틀리다: {xyz_mm:?}, {quat_xyzw:?}"),
            )
        })?;
    let turn = rotation(base.quat_xyzw).ok_or_else(|| {
        (
            ReplyCode::BadValue,
            format!("사원수가 틀렸다: {quat_xyzw:?}"),
        )
    })?;
    let kinematics = link
        .model
        .kinematics()
        .map_err(|e| (ReplyCode::Failed, e))?;
    let flange = kinematics.flange_for_tool(&horibot_kinematics::Pose {
        rotation: turn,
        position: base.xyz_mm.map(|v| v * 1e-3),
    });
    let limits = link.model.limits_rad.map(|[low, high]| (low, high));
    Ok(kinematics.solutions_near(&flange, near, &limits))
}

/// 끝점 자세에 닿는 해가 없을 때의 까닭
const NO_SOLUTION: &str = "끝점 자세에 닿는 해가 관절 한계 안에 없다";

/// 방향 조건과 정밀하게 서기를 같이 받지 않는 까닭 (0055의 2): 정밀하게 서기의 마지막 다가감은 J2 ~ J4를 모두
/// 아래에서 오게 해 J2+J3+J4가 12° 바뀌고, 든 물체가 그만큼 기운다. 셋 다 아래에서 오면서 합을 두는 길은 없다.
/// 물체에 닿는 마지막은 UR처럼 바로 위의 다가가는 점에서 직선으로 내려간다 (상대 직선 이동은 방향을 그대로 둔다).
pub const KEEP_PRECISE: &str = "방향 조건(keep)과 정밀하게 서기(precise)는 같이 받지 않는다: 마지막 다가감(J1 ~ J5를 4° 아래에서)이 J2+J3+J4를 12° 바꿔 든 물체가 기운다. 든 물체로 정확히 서려면 바로 위의 다가가는 점까지 간 뒤 상대 직선 이동(offset, 방향은 그대로)으로 내려간다";

/// 버스의 방향 조건 → 링크 6과 베이스 좌표계로 푼 조건 (0055의 2). 축의 좌표계는 붙인 물체(붙일 때의 링크 6
/// 자세)이고, 없으면 도구(플랜지의 회전)다. 틀리면 까닭.
fn upright(link: &Link, scene: &BusScene, keep: &Keep) -> Result<Upright, String> {
    let kinematics = link.model.kinematics()?;
    let axis = match &keep.frame {
        None => {
            let flange = kinematics.flange_rotation();
            std::array::from_fn(|i| (0..3).map(|j| flange[i][j] * keep.axis[j]).sum())
        }
        Some(name) => scene
            .attachments()
            .iter()
            .find(|a| a.object.name == *name)
            .ok_or_else(|| format!("방향 조건의 좌표계 {name}은 붙인 물체가 아니다"))?
            .in_link6
            .turn(&keep.axis),
    };
    let toward = link
        .frame
        .direction_to_base(&keep.toward.unwrap_or([0.0, 0.0, 1.0]));
    Upright::new(kinematics, axis, toward, keep.max_deg)
}

/// 이동·사슬·길 물음의 방향 조건을 푼다: 없으면 없다. 정밀하게 서기와 같이 오면 받지 않는다.
fn keep_for(
    link: &Link,
    scene: &BusScene,
    keep: Option<&Keep>,
    precise: bool,
) -> Result<Option<Upright>, String> {
    let Some(keep) = keep else {
        return Ok(None);
    };
    if precise {
        return Err(KEEP_PRECISE.to_owned());
    }
    upright(link, scene, keep).map(Some)
}

/// 가장 기운 곳 (버스).
fn tilt(keep: &Upright, leaning: &Leaning) -> Tilt {
    Tilt {
        angle_deg: (leaning.angle.to_degrees() * 1e3).round() / 1e3,
        max_deg: keep.max_deg(),
        q_deg: deg(&leaning.q),
        along: leaning.at,
    }
}

/// 방향 조건을 넘은 곳의 사람이 읽는 글.
fn tilt_detail(tilt: &Tilt) -> String {
    format!(
        "방향 조건을 넘었다: {:.1}° 기운다 (받는 각 {}°, 길의 {:.0}%)",
        tilt.angle_deg,
        tilt.max_deg,
        tilt.along * 100.0
    )
}

/// 버스의 갈 곳 → 컨트롤러의 갈 곳 (셀 좌표계 → 베이스 좌표계). 기준 자세가 있는 끝점 자세는 로봇 모듈이 그 기준에
/// 가장 가까운 해로 풀어 관절 각으로 보낸다 (0055): 컨트롤러는 같은 로봇 모델로 앞 자세에 가장 가까운 해를 고르므로,
/// 기준이 없으면 끝점 자세 그대로 넘긴다.
fn target(link: &Link, to: &MoveTarget) -> Result<Target, String> {
    Ok(match to {
        MoveTarget::Joints { q_deg } => Target::Joints { q_deg: *q_deg },
        MoveTarget::Pose {
            xyz_mm,
            quat_xyzw,
            near_deg: Some(near),
        } => {
            let solutions =
                pose_solutions(link, xyz_mm, quat_xyzw, &rad(near)).map_err(|(_, why)| why)?;
            let q = solutions.first().ok_or_else(|| NO_SOLUTION.to_owned())?;
            Target::Joints { q_deg: deg(q) }
        }
        MoveTarget::Pose {
            xyz_mm,
            quat_xyzw,
            near_deg: None,
        } => {
            let base = link
                .frame
                .to_base(&horibot_api::Pose {
                    xyz_mm: *xyz_mm,
                    quat_xyzw: *quat_xyzw,
                })
                .ok_or_else(|| format!("끝점 자세가 틀리다: {xyz_mm:?}, {quat_xyzw:?}"))?;
            Target::Pose {
                xyz_mm: base.xyz_mm,
                quat_xyzw: base.quat_xyzw,
            }
        }
        MoveTarget::Named { name } => Target::Named { name: name.clone() },
        MoveTarget::Offset {
            frame: OffsetFrame::Cell,
            offset_mm,
        } => Target::Offset {
            frame: Frame::Base,
            offset_mm: link.frame.direction_to_base(offset_mm),
        },
        MoveTarget::Offset {
            frame: OffsetFrame::Tool,
            offset_mm,
        } => Target::Offset {
            frame: Frame::Tool,
            offset_mm: *offset_mm,
        },
    })
}

/// 버스의 이동 → 컨트롤러가 계획할 이동.
fn plan_motion(link: &Link, motion: &MoveKind) -> Result<PlanMotion, String> {
    Ok(match motion {
        MoveKind::Joint {
            to,
            speed_percent,
            accel_percent,
        } => PlanMotion::Joint {
            to: target(link, to)?,
            speed_percent: *speed_percent,
            accel_percent: *accel_percent,
        },
        MoveKind::Line {
            to,
            speed_mm_s,
            guard,
        } => {
            if let MoveTarget::Pose {
                near_deg: Some(_), ..
            } = to
            {
                return Err(
                    "직선 이동은 기준 자세(near_deg)를 받지 않는다: 출발한 팔 꼴을 지키며 푼다"
                        .to_owned(),
                );
            }
            PlanMotion::Line {
                to: target(link, to)?,
                speed_mm_s: *speed_mm_s,
                guard: guard.clone(),
            }
        }
        MoveKind::Waypoints {
            q_deg,
            speed_percent,
            accel_percent,
            blend_mm,
        } => PlanMotion::Waypoints {
            q_deg: q_deg.clone(),
            speed_percent: *speed_percent,
            accel_percent: *accel_percent,
            blend_mm: *blend_mm,
        },
    })
}

/// 블렌드가 막히면 줄여 볼 거리 [mm] (0033의 블렌드: 준 값 → 이 값 → 0)
pub const FALLBACK_BLEND_MM: f64 = 5.0;
/// 이 모듈이 찾은 길로 가는 이동(쉬러 가기, 일어난 뒤 갈 곳으로)의 블렌드 [mm]: 찾은 길의 경유 자세에서 서지 않는다
pub const ROUTE_BLEND_MM: f64 = 20.0;

/// 계획해 볼 차례 (0033의 블렌드): 경유 자세 묶음에 `blend_mm`이 있으면 그 값, [`FALLBACK_BLEND_MM`](준 값보다 작을
/// 때만), 0(경유 자세마다 선다)의 차례로 계획해 장면과 견주고 처음 지나는 것으로 간다. 같은 물음이면 같은 답이다.
/// 그 밖의 이동은 하나다.
fn blend_tries(motion: PlanMotion) -> Vec<PlanMotion> {
    let PlanMotion::Waypoints {
        q_deg,
        speed_percent,
        accel_percent,
        blend_mm: Some(asked),
    } = &motion
    else {
        return vec![motion];
    };
    if !(asked.is_finite() && *asked > 0.0) {
        return vec![motion];
    }
    let mut blends = vec![*asked];
    if *asked > FALLBACK_BLEND_MM {
        blends.push(FALLBACK_BLEND_MM);
    }
    blends.push(0.0);
    blends
        .into_iter()
        .map(|blend| PlanMotion::Waypoints {
            q_deg: q_deg.clone(),
            speed_percent: *speed_percent,
            accel_percent: *accel_percent,
            blend_mm: Some(blend),
        })
        .collect()
}

/// 이동 하나의 짝 규칙 (0050의 5): 닿아도 되는 짝과 바꾼 여유. 장면에 없는 이름은 받지 않는다.
fn rules(
    scene: &BusScene,
    touch: &[TouchPair],
    margins: &[MarginOverride],
) -> Result<Rules, String> {
    let mut out = Rules::default();
    for pair in touch {
        let arm = if pair.arm == FINGERS {
            ArmSide::Fingers
        } else if scene
            .attachments()
            .iter()
            .any(|a| a.object.name == pair.arm)
        {
            ArmSide::Attached(pair.arm.clone())
        } else {
            return Err(format!(
                "닿아도 되는 짝의 팔 쪽은 {FINGERS}이나 붙인 물체다: {}",
                pair.arm
            ));
        };
        let other = if pair.object == TABLE {
            if arm == ArmSide::Fingers {
                return Err(format!(
                    "{FINGERS}과 {TABLE}은 닿아도 되는 짝이 아니다: 컨트롤러가 늘 제 여유로 막는다"
                ));
            }
            OtherSide::Plane(TABLE.to_owned())
        } else if scene.knows(&pair.object) {
            OtherSide::Object(pair.object.clone())
        } else {
            return Err(format!(
                "닿아도 되는 짝의 물체 쪽이 장면에 없다: {}",
                pair.object
            ));
        };
        out.touch.push((arm, other));
    }
    for change in margins {
        if !scene.knows(&change.object) {
            return Err(format!("여유를 바꿀 물체가 장면에 없다: {}", change.object));
        }
        if !(change.margin_mm.is_finite() && (0.0..=MARGIN_LIMIT).contains(&change.margin_mm)) {
            return Err(format!(
                "{}: 여유는 0 ~ {MARGIN_LIMIT} mm다: {}",
                change.object, change.margin_mm
            ));
        }
        out.margins
            .push((change.object.clone(), change.margin_mm as f32));
    }
    Ok(out)
}

/// 이동 하나의 길 검사.
struct Checked {
    /// 장면 검사 (막히면 막힌 자리)
    scene: Result<PathReport, Box<PathReport>>,
    /// 방향 조건이 있으면 가장 기운 곳과, 받는 각을 넘었는지
    tilt: Option<(Tilt, bool)>,
}

/// 길(자세 [rad], 시작 포함)을 장면과 견주고 방향 조건을 잰다: 로봇 자신·책상·벽은 `own`, 장면의 물체는 손가락을
/// `fingers` 폭에 둔 모형. 기울기의 길의 몫은 장면 검사와 같은 잣대다. 장면을 베이스 좌표계로 바꾸지 못하면 `Err`.
fn scene_check(
    link: &Link,
    own: &Model,
    scene: &BusScene,
    rules: &Rules,
    fingers: Fingers,
    path: &[[f64; 6]],
    keep: Option<&Upright>,
) -> Result<Checked, String> {
    let (first, rest) = path.split_first().ok_or("검사할 길에 자세가 없다")?;
    let collision = scene.collision(&link.frame)?;
    let grip = own.with_fingers(fingers)?;
    let check = SceneCheck {
        own,
        grip: &grip,
        scene: &collision,
        rules,
    };
    let tilt = keep.map(|keep| {
        let leaning = keep.measure(path, &check.reach());
        (tilt(keep, &leaning), leaning.angle > keep.max())
    });
    Ok(Checked {
        scene: check.polyline(first, rest),
        tilt,
    })
}

/// 컨트롤러에 보내되, 보내기 바로 전에 끝 이벤트의 짝을 넣는다 (`waiting`이 있을 때). 받지 않았거나 보내지
/// 못했으면(연결이 닫혔다) 짝을 뺀다: 끝 이벤트가 오지 않는다. 답이 오지 않은 것(시간 넘김)은 짝을 둔다: 실행됐으면
/// 끝 이벤트가 짝을 찾고, 연결이 끊기면 `failed`로 나간다.
async fn request_tracked(
    shared: &Arc<Shared>,
    link: &Link,
    command: ToController,
    waiting: Option<Waiting>,
    widen: Option<(f64, f64)>,
) -> Result<(u64, Reply), horibot_client::Error> {
    let session = link.robot.session();
    let tracked = waiting.is_some();
    let noted = Arc::new(AtomicU64::new(0));
    let result = {
        let (shared, noted) = (Arc::clone(shared), Arc::clone(&noted));
        link.robot
            .request_noted(command, move |id| {
                noted.store(id, Ordering::Relaxed);
                if let Some(waiting) = waiting {
                    shared.expect_end(session, id, waiting, widen);
                }
            })
            .await
    };
    if tracked {
        match &result {
            Ok((id, reply)) if reply.code != ReplyCode::Ok => {
                shared.take_end(session, *id);
            }
            Err(horibot_client::Error::Closed(_) | horibot_client::Error::Connect(_)) => {
                shared.take_end(session, noted.load(Ordering::Relaxed));
            }
            _ => {}
        }
    }
    result
}

/// 줄 동안 손가락이 있을 수 있는 폭 → 손가락 자리. 모르면 쓸고 간 모양이다.
pub(super) fn fingers_of(range: Option<(f64, f64)>) -> Fingers {
    range.map_or(Fingers::Swept, |(low, high)| Fingers::Between(low, high))
}

/// 막힌 곳 (버스).
fn blocked(report: &PathReport) -> Blocked {
    let tightest = &report.tightest;
    Blocked {
        arm: tightest.arm.clone(),
        other: tightest.other.clone(),
        distance_mm: f64::from(tightest.distance.max(0.0)),
        margin_mm: f64::from(tightest.margin),
        q_deg: deg(&report.q),
        along: report.at,
    }
}

/// 막힌 곳의 사람이 읽는 글.
fn blocked_detail(report: &PathReport) -> String {
    let tightest = &report.tightest;
    if tightest.slack >= 0.0 {
        format!(
            "길이 길어 자세 {}개까지 보고 멈췄다 (길의 {:.0}%)",
            report.samples,
            report.at * 100.0
        )
    } else {
        format!(
            "장면에 막혔다: {} {:.1} mm (여유 {:.1} mm, 길의 {:.0}%)",
            tightest.what,
            tightest.distance.max(0.0),
            tightest.margin,
            report.at * 100.0
        )
    }
}

/// 가장 빠듯한 짝 (창 안에 아무것도 없으면 없다).
/// 사슬의 걸음 하나가 지났다 (이동 아닌 걸음).
fn step_ok() -> ChainStepAnswer {
    ChainStepAnswer {
        ok: true,
        end_deg: None,
        duration_s: None,
        nearest: None,
        controller_nearest: None,
        blocked: None,
        tilt: None,
        refused: None,
    }
}

/// 사슬의 걸음 하나를 받지 않았다.
fn step_refused(why: String) -> ChainStepAnswer {
    ChainStepAnswer {
        ok: false,
        refused: Some(why),
        ..step_ok()
    }
}

fn nearness(tightest: &Clearance) -> Option<Nearness> {
    (!tightest.arm.is_empty()).then(|| Nearness {
        arm: tightest.arm.clone(),
        other: tightest.other.clone(),
        slack_mm: f64::from(tightest.slack),
    })
}

/// 정밀하게 서는 자세의 버팀 토크가 든 띠 (컨트롤러의 계획 답과 같은 꼴). 토크에는 든 짐이 든다. 로봇 모델에 무게
/// 모형이 없으면(보정을 껐을 때) 보지 못한다.
fn bands(model: &RobotFile, q: &[f64; 6], payload: Option<(f64, Vec3)>) -> Vec<TorqueBand> {
    let Some(correction) = &model.correction else {
        return Vec::new();
    };
    let (Ok(kinematics), Ok(masses)) = (
        model.kinematics(),
        Masses::new(
            correction.gravity_m_s2,
            correction.mass_kg,
            correction.center_m,
        ),
    ) else {
        return Vec::new();
    };
    let payload = payload.map(|(mass_g, center_mm)| Payload {
        mass: mass_g * 1e-3,
        center: center_mm.map(|v| v * 1e-3),
    });
    precise::bands(&masses, &kinematics.untilted(), q, payload)
        .iter()
        .map(|band| TorqueBand {
            joint: band.joint,
            torque_mnm: (band.torque * 1e4).round() / 10.0,
            band_mnm: [band.band.0 * 1e3, band.band.1 * 1e3],
            detail: band.describe(),
        })
        .collect()
}

/// 줄에 세운 이동 하나.
pub(super) struct Queued {
    /// 계획 실행의 컨트롤러 명령 번호: 끝 이벤트가 이 번호로 온다
    pub command: u64,
    /// 버스에 낼 계획
    pub plan: MovePlan,
}

/// 장면 검사를 지난 계획 ([`Core::checked_plan`]).
struct CheckedPlan {
    /// 컨트롤러의 계획 번호
    plan: u64,
    /// 끝 자세 [rad]
    end: Option<[f64; 6]>,
    /// 버스에 낼 계획
    plan_answer: MovePlan,
}

/// 계획하지 않은 까닭: 버스 답과, 막힌 것(컨트롤러나 장면의 막힘, 방향 조건)이라 블렌드를 줄여 볼 만한지.
struct NotPlanned {
    reply: Box<BusReply>,
    blocked: bool,
}

/// 길 물음 하나 (무거운 셈: 실행기 밖에서 돈다).
pub(super) struct PathWork {
    pub link: Arc<Link>,
    pub scene: BusScene,
    pub rules: Rules,
    pub fingers: Fingers,
    pub start: [f64; 6],
    pub goal: [f64; 6],
    pub search: bool,
    pub precise: bool,
    /// 든 짐 (무게 g, 링크 6 좌표계의 무게 중심 mm): 정밀하게 서는 자세의 토크 띠에 든다
    pub payload: Option<(f64, Vec3)>,
    /// 든 물체의 방향 조건 (정밀하게 서기와는 같이 오지 않는다)
    pub keep: Option<Upright>,
}

impl PathWork {
    /// 답과, 찾지 못했으면 그 까닭.
    pub(super) fn run(self) -> Result<(PathAnswer, Option<String>), String> {
        let link = &self.link;
        let limits = link.model.limits_rad;
        let not_found =
            |blocked: Option<Blocked>, bands: Vec<TorqueBand>, tilt: Option<Tilt>| PathAnswer {
                found: false,
                direct: false,
                waypoints_deg: Vec::new(),
                nearest: None,
                blocked,
                bands,
                tilt,
            };
        // 정밀하게 서기: 다가가는 자리까지 가고, 거기서 곧게 다가간다
        let (stop, last) = if self.precise {
            match precise::approach_point(&self.goal, &limits.map(|[low, _]| low)) {
                Some(pre) => (pre, Some(self.goal)),
                None => {
                    return Ok((
                        not_found(None, Vec::new(), None),
                        Some(format!(
                            "다가가는 자리(J1 ~ J5 −{}°)가 관절 한계 밖이다",
                            precise::APPROACH_DEG
                        )),
                    ));
                }
            }
        } else {
            (self.goal, None)
        };
        let bands = if self.precise {
            bands(&link.model, &self.goal, self.payload)
        } else {
            Vec::new()
        };
        let collision = self.scene.collision(&link.frame)?;
        let grip = link.collision.with_fingers(self.fingers)?;
        let check = SceneCheck {
            own: &link.planning,
            grip: &grip,
            scene: &collision,
            rules: &self.rules,
        };
        let keep = self.keep.as_ref();
        let (mut waypoints, direct) = if self.search {
            // 씨앗마다 따로 찾아 가장 싼 길 (0055의 3): 같은 장면, 같은 물음이면 같은 길이다
            let cost = PathCost::of_motion(&link.model.motion);
            match plan_best(check, limits, keep, &cost, self.start, stop) {
                Ok(plan) => (plan.waypoints, plan.direct),
                Err(no) => {
                    let leaning = keep.zip(no.tilt).map(|(keep, l)| tilt(keep, &l));
                    return Ok((
                        not_found(no.blocked.as_deref().map(blocked), bands, leaning),
                        Some(no.detail),
                    ));
                }
            }
        } else {
            let within = |q: &[f64; 6]| {
                q.iter()
                    .zip(&limits)
                    .all(|(v, [low, high])| *v >= low - 1e-9 && *v <= high + 1e-9)
            };
            if !within(&self.start) || !within(&stop) {
                return Ok((
                    not_found(None, bands, None),
                    Some("시작이나 끝 자세가 관절 한계 밖이다".to_owned()),
                ));
            }
            (vec![self.start, stop], true)
        };
        waypoints.extend(last);
        // 방향 조건: 길 전체를 장면 검사와 같은 잣대로 잰다
        let leaning = keep.map(|keep| {
            let leaning = keep.measure(&waypoints, &check.reach());
            (tilt(keep, &leaning), leaning.angle > keep.max())
        });
        let over = leaning.as_ref().is_some_and(|(_, over)| *over);
        let leaning = leaning.map(|(tilt, _)| tilt);
        // 길 전체 (정밀하게 서면 다가가는 마지막 곧은 길까지)를 시작부터 한 번에 본다
        match check.polyline(&waypoints[0], &waypoints[1..]) {
            Ok(_) if over => {
                let detail = leaning.as_ref().map(tilt_detail);
                Ok((not_found(None, bands, leaning), detail))
            }
            Ok(report) => Ok((
                PathAnswer {
                    found: true,
                    direct,
                    waypoints_deg: waypoints[1..].iter().map(deg).collect(),
                    nearest: nearness(&report.tightest),
                    blocked: None,
                    bands,
                    tilt: leaning,
                },
                None,
            )),
            Err(report) => {
                let detail = blocked_detail(&report);
                Ok((
                    not_found(Some(blocked(&report)), bands, leaning),
                    Some(detail),
                ))
            }
        }
    }
}

impl Core {
    /// 이동 (0050의 4): 계획만 받기 → 장면 견주기 → 계획 실행. 답의 결과는 계획한 길이고 끝은 이벤트다.
    pub async fn move_request(&self, sender: &str, id: Option<u64>, request: &Move) -> BusReply {
        if let Err(reply) = self.check_lease(sender) {
            return *reply;
        }
        let Some(id) = id else {
            return answer(
                ReplyCode::BadValue,
                "이동에는 번호(id)가 있어야 한다: 끝 이벤트를 그 번호로 짝짓는다",
            );
        };
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        let scene = self.shared.scene();
        let rules = match rules(&scene, &request.touch, &request.margins) {
            Ok(rules) => rules,
            Err(why) => return answer(ReplyCode::BadValue, why),
        };
        let motion = match plan_motion(&link, &request.motion) {
            Ok(motion) => motion,
            Err(why) => return answer(ReplyCode::BadValue, why),
        };
        let keep = match keep_for(&link, &scene, request.keep.as_ref(), request.precise) {
            Ok(keep) => keep,
            Err(why) => return answer(ReplyCode::BadValue, why),
        };
        let waiting = Waiting {
            module: sender.to_owned(),
            request: id,
        };
        match self
            .queue_motion(
                &link,
                motion,
                request.precise,
                scene,
                rules,
                Some(waiting),
                keep,
            )
            .await
        {
            Ok(queued) => BusReply {
                code: ReplyCode::Ok,
                detail: None,
                blocked: None,
                tilt: None,
                result: Some(BusAnswer::Move { plan: queued.plan }),
            },
            Err(reply) => *reply,
        }
    }

    /// 계획만 받기 → 장면 견주기(방향 조건이 있으면 그것도) → 계획 실행 (0050의 4). `waiting`이 있으면 끝 이벤트를
    /// 그 버스 명령의 끝으로 짝짓는다. 없으면 끝은 컨트롤러 이벤트 그대로 나가고 부른 쪽이 기다린다 (쉬러 보내기의
    /// 한 걸음).
    #[allow(clippy::too_many_arguments)]
    pub(super) async fn queue_motion(
        &self,
        link: &Arc<Link>,
        motion: PlanMotion,
        precise: bool,
        scene: BusScene,
        rules: Rules,
        waiting: Option<Waiting>,
        keep: Option<Upright>,
    ) -> Result<Queued, Box<BusReply>> {
        // 블렌드는 준 값 → 5 mm → 0의 차례로 보고 처음 지나는 것으로 간다 (0033)
        let tries = blend_tries(motion);
        let count = tries.len();
        let mut accepted = None;
        for (index, motion) in tries.into_iter().enumerate() {
            match self
                .checked_plan(link, motion, precise, &scene, &rules, keep.clone())
                .await
            {
                Ok(checked) => {
                    accepted = Some(checked);
                    break;
                }
                Err(not) if not.blocked && index + 1 < count => {}
                Err(not) => return Err(not.reply),
            }
        }
        let Some(CheckedPlan {
            plan: plan_id,
            end,
            plan_answer,
        }) = accepted
        else {
            return Err(Box::new(answer(ReplyCode::Failed, "계획할 이동이 없다")));
        };
        // 계획 실행: 끝 이벤트의 짝을 보내기 바로 전에 넣는다
        let tracked = waiting.is_some();
        let run = ToController::RunPlan(RunPlan { plan: plan_id });
        match request_tracked(&self.shared, link, run, waiting, None).await {
            Ok((command, reply)) if reply.code == ReplyCode::Ok => {
                if tracked && let Some(end) = end {
                    self.shared.queued_move(end);
                }
                Ok(Queued {
                    command,
                    plan: plan_answer,
                })
            }
            Ok((_, reply)) => Err(Box::new(from_controller(&reply))),
            Err(e) => Err(Box::new(from_error(&e))),
        }
    }

    /// 계획만 받기 → 장면 견주기(방향 조건이 있으면 그것도). 지나면 계획 번호와 버스에 낼 계획.
    async fn checked_plan(
        &self,
        link: &Arc<Link>,
        motion: PlanMotion,
        precise: bool,
        scene: &BusScene,
        rules: &Rules,
        keep: Option<Upright>,
    ) -> Result<CheckedPlan, NotPlanned> {
        let refused = |reply: BusReply| NotPlanned {
            blocked: reply.code == ReplyCode::Blocked,
            reply: Box::new(reply),
        };
        let plan = ToController::Plan(Plan {
            motion,
            precise,
            from_deg: None,
        });
        let (plan_id, waypoints_deg, path_deg, duration_s, plan_bands) =
            match link.robot.request(plan).await {
                Ok((_, reply)) if reply.code == ReplyCode::Ok => {
                    match reply.result.map(|result| *result) {
                        Some(Answer::Plan {
                            plan,
                            waypoints_deg,
                            path_deg,
                            duration_s,
                            bands,
                            ..
                        }) => (plan, waypoints_deg, path_deg, duration_s, bands),
                        _ => {
                            return Err(refused(answer(
                                ReplyCode::Failed,
                                "계획만 받기의 답에 계획이 없다",
                            )));
                        }
                    }
                }
                Ok((_, reply)) => return Err(refused(from_controller(&reply))),
                Err(e) => return Err(refused(from_error(&e))),
            };
        // 장면과 견주기: 무거운 셈은 실행기 밖에서
        let path: Vec<[f64; 6]> = path_deg.iter().map(rad).collect();
        let end = path.last().copied();
        let fingers = fingers_of(self.shared.line_fingers());
        let checked = {
            let link = Arc::clone(link);
            let (scene, rules) = (scene.clone(), rules.clone());
            tokio::task::spawn_blocking(move || {
                scene_check(
                    &link,
                    &link.collision,
                    &scene,
                    &rules,
                    fingers,
                    &path,
                    keep.as_ref(),
                )
            })
            .await
        };
        let (report, tilt) = match checked {
            Ok(Ok(Checked { scene, tilt })) => (scene, tilt),
            Ok(Err(why)) => return Err(refused(answer(ReplyCode::Failed, why))),
            Err(e) => {
                return Err(refused(answer(
                    ReplyCode::Failed,
                    format!("장면 검사가 멈췄다: {e}"),
                )));
            }
        };
        let over = tilt.as_ref().is_some_and(|(_, over)| *over);
        let tilt = tilt.map(|(tilt, _)| tilt);
        let nearest = match report {
            Err(report) => {
                return Err(refused(BusReply {
                    code: ReplyCode::Blocked,
                    detail: Some(blocked_detail(&report)),
                    blocked: Some(blocked(&report)),
                    tilt,
                    result: None,
                }));
            }
            Ok(_) if over => {
                return Err(refused(BusReply {
                    code: ReplyCode::Blocked,
                    detail: tilt.as_ref().map(tilt_detail),
                    blocked: None,
                    tilt,
                    result: None,
                }));
            }
            Ok(report) => nearness(&report.tightest),
        };
        Ok(CheckedPlan {
            plan: plan_id,
            end,
            plan_answer: MovePlan {
                duration_s,
                waypoints_deg,
                nearest,
                bands: plan_bands,
                tilt,
            },
        })
    }

    /// 길 찾기와 길 보기 (0050의 4): 조종권 없이, 움직이지 않는다.
    pub async fn path_request(&self, query: &PathQuery) -> BusReply {
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        let scene = self.shared.scene();
        let rules = match rules(&scene, &query.touch, &query.margins) {
            Ok(rules) => rules,
            Err(why) => return answer(ReplyCode::BadValue, why),
        };
        if let Some(width) = query.fingers_mm
            && !(width.is_finite() && width >= 0.0)
        {
            return answer(
                ReplyCode::BadValue,
                format!("그리퍼 폭은 0 이상의 mm다: {width}"),
            );
        }
        let keep = match keep_for(&link, &scene, query.keep.as_ref(), query.precise) {
            Ok(keep) => keep,
            Err(why) => return answer(ReplyCode::BadValue, why),
        };
        let start = match &query.from {
            Some(from) => match self.resolve(&link, from, None).await {
                Ok(q) => q,
                Err(reply) => return *reply,
            },
            None => match self.shared.line_start() {
                Some(q) => q,
                None => {
                    return answer(
                        ReplyCode::BadState,
                        "지금 자세를 모른다 (관절 각을 다 읽지 못했다)",
                    );
                }
            },
        };
        let goal = match self.resolve(&link, &query.to, Some(&start)).await {
            Ok(q) => q,
            Err(reply) => return *reply,
        };
        // 그 길 동안의 손가락: 준 폭, 시작이 지금(줄의 끝)이면 줄 동안의 폭, 아니면 쓸고 간 모양
        let fingers = match (query.fingers_mm, &query.from) {
            (Some(width), _) => Fingers::At(width),
            (None, None) => fingers_of(self.shared.line_fingers()),
            (None, Some(_)) => Fingers::Swept,
        };
        let work = PathWork {
            link,
            payload: scene.payload(),
            scene,
            rules,
            fingers,
            start,
            goal,
            search: query.search,
            precise: query.precise,
            keep,
        };
        match tokio::task::spawn_blocking(move || work.run()).await {
            Ok(Ok((path, detail))) => BusReply {
                code: ReplyCode::Ok,
                detail,
                blocked: None,
                tilt: None,
                result: Some(BusAnswer::Path { path }),
            },
            Ok(Err(why)) => answer(ReplyCode::Failed, why),
            Err(e) => answer(ReplyCode::Failed, format!("길 찾기가 멈췄다: {e}")),
        }
    }

    /// IK 물음 (0055): 끝점 자세의 해를 기준 자세(없으면 지금 자세, 줄에 선 이동이 있으면 그 끝)에 가까운 차례로
    /// 답한다. 관절 한계만 보고 장면은 보지 않는다. 움직이지 않고 조종권 없이 묻는다.
    pub async fn ik_request(&self, query: &IkQuery) -> BusReply {
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        let near = match query.near_deg {
            Some(q) => rad(&q),
            None => match self.shared.line_start() {
                Some(q) => q,
                None => {
                    return answer(
                        ReplyCode::BadState,
                        "지금 자세를 모른다 (관절 각을 다 읽지 못했다)",
                    );
                }
            },
        };
        match pose_solutions(&link, &query.xyz_mm, &query.quat_xyzw, &near) {
            Ok(mut solutions) => {
                if !query.all {
                    solutions.truncate(1);
                }
                BusReply {
                    code: ReplyCode::Ok,
                    detail: solutions.is_empty().then(|| NO_SOLUTION.to_owned()),
                    blocked: None,
                    tilt: None,
                    result: Some(BusAnswer::Ik {
                        ik: IkAnswer {
                            solutions_deg: solutions.iter().map(deg).collect(),
                        },
                    }),
                }
            }
            Err((code, why)) => answer(code, why),
        }
    }

    /// FK 물음 (0055): 관절 각의 끝점 자세(셀 좌표계)를 IK와 같은 기구학으로 답한다. 움직이지 않고 조종권 없이
    /// 묻는다.
    pub async fn fk_request(&self, query: &FkQuery) -> BusReply {
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        if !query.q_deg.iter().all(|v| v.is_finite()) {
            return answer(
                ReplyCode::BadValue,
                format!("관절 각에 수가 아닌 값이 있다: {:?}", query.q_deg),
            );
        }
        let kinematics = match link.model.kinematics() {
            Ok(kinematics) => kinematics,
            Err(why) => return answer(ReplyCode::Failed, why),
        };
        let tool = kinematics.tool_pose(&rad(&query.q_deg));
        let base = horibot_api::Pose {
            xyz_mm: tool.position.map(|v| v * 1e3),
            quat_xyzw: horibot_kinematics::quaternion(&tool.rotation),
        };
        BusReply {
            code: ReplyCode::Ok,
            detail: None,
            blocked: None,
            tilt: None,
            result: Some(BusAnswer::Fk {
                fk: FkAnswer {
                    pose: link.frame.to_cell(&base),
                },
            }),
        }
    }

    /// 사슬 물음 (0050의 4): 걸음을 차례로, 이동마다 앞 걸음의 끝 자세에서 컨트롤러에 계획만 받고(시작 자세를 준
    /// 계획, 컨트롤러가 들지 않는다) 이동과 같은 장면 검사([`scene_check`], 같은 짝 규칙)로 본다. 로봇 자신·책상·벽과
    /// 쉬는 자세 선반은 컨트롤러가 계획할 때 본다. 손가락 폭·붙이기·떼기는 이 물음 안의 장면 사본에만 한다. 조종권
    /// 없이, 움직이지 않고, 첫 막힘에서 멈춘다.
    pub async fn chain_request(&self, query: &ChainQuery) -> BusReply {
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        let mut scene = self.shared.scene();
        let mut at = match &query.from {
            Some(MoveTarget::Offset { .. }) => {
                return answer(
                    ReplyCode::BadValue,
                    "사슬의 시작 자세에 offset은 받지 않는다",
                );
            }
            Some(from) => match self.resolve(&link, from, None).await {
                Ok(q) => q,
                Err(reply) => return *reply,
            },
            None => match self.shared.line_start() {
                Some(q) => q,
                None => {
                    return answer(
                        ReplyCode::BadState,
                        "지금 자세를 모른다 (관절 각을 다 읽지 못했다)",
                    );
                }
            },
        };
        let mut fingers = match query.fingers_mm {
            Some(width) if width.is_finite() && width >= 0.0 => Fingers::At(width),
            Some(width) => {
                return answer(
                    ReplyCode::BadValue,
                    format!("그리퍼 폭은 0 이상의 mm다: {width}"),
                );
            }
            None => fingers_of(self.shared.line_fingers()),
        };
        let mut steps = Vec::with_capacity(query.steps.len());
        let mut passed = true;
        for step in &query.steps {
            let (done, end) = match step {
                ChainStep::Move {
                    motion,
                    touch,
                    margins,
                    precise,
                    keep,
                } => {
                    self.chain_move(
                        &link,
                        &scene,
                        &at,
                        fingers,
                        motion,
                        touch,
                        margins,
                        *precise,
                        keep.as_ref(),
                    )
                    .await
                }
                ChainStep::Fingers { width_mm } => {
                    if width_mm.is_finite() && *width_mm >= 0.0 {
                        fingers = Fingers::At(*width_mm);
                        (step_ok(), None)
                    } else {
                        (
                            step_refused(format!("그리퍼 폭은 0 이상의 mm다: {width_mm}")),
                            None,
                        )
                    }
                }
                ChainStep::Attach { name } => {
                    let link6 = link.link6_in_cell(&at);
                    match scene.attach(name, self.shared.robot(), 0.0, None, &link6) {
                        Ok(()) => (step_ok(), None),
                        Err(why) => (step_refused(why), None),
                    }
                }
                ChainStep::Detach { name } => {
                    let link6 = link.link6_in_cell(&at);
                    match scene.detach(name, &link6) {
                        Ok(()) => (step_ok(), None),
                        Err(why) => (step_refused(why), None),
                    }
                }
            };
            let ok = done.ok;
            steps.push(done);
            if let Some(end) = end {
                at = end;
            }
            if !ok {
                passed = false;
                break;
            }
        }
        BusReply {
            code: ReplyCode::Ok,
            detail: None,
            blocked: None,
            tilt: None,
            result: Some(BusAnswer::Chain {
                chain: ChainAnswer { passed, steps },
            }),
        }
    }

    /// 사슬의 이동 걸음: `at`(rad)에서 계획만 받고 장면(방향 조건이 있으면 그것도)과 견준다. 지나면 끝 자세(rad)를
    /// 같이 낸다. 방향 조건의 붙인 물체는 이 사슬 안의 붙이기도 본다.
    #[allow(clippy::too_many_arguments)]
    async fn chain_move(
        &self,
        link: &Arc<Link>,
        scene: &BusScene,
        at: &[f64; 6],
        fingers: Fingers,
        motion: &MoveKind,
        touch: &[TouchPair],
        margins: &[MarginOverride],
        precise: bool,
        keep: Option<&Keep>,
    ) -> (ChainStepAnswer, Option<[f64; 6]>) {
        let refused = |why: String| (step_refused(why), None);
        let rules = match rules(scene, touch, margins) {
            Ok(rules) => rules,
            Err(why) => return refused(why),
        };
        let motion = match plan_motion(link, motion) {
            Ok(motion) => motion,
            Err(why) => return refused(why),
        };
        let keep = match keep_for(link, scene, keep, precise) {
            Ok(keep) => keep,
            Err(why) => return refused(why),
        };
        // 이동과 같이 블렌드는 준 값 → 5 mm → 0의 차례로 본다 (0033)
        let tries = blend_tries(motion);
        let count = tries.len();
        let mut last = None;
        for (index, motion) in tries.into_iter().enumerate() {
            let (answer, end, blocked) = self
                .chain_try(
                    link,
                    scene,
                    at,
                    fingers,
                    motion,
                    &rules,
                    precise,
                    keep.clone(),
                )
                .await;
            if !(blocked && index + 1 < count) {
                return (answer, end);
            }
            last = Some((answer, end));
        }
        last.unwrap_or_else(|| refused("계획할 이동이 없다".to_owned()))
    }

    /// 사슬의 이동 걸음 하나를 한 번 계획해 장면과 견준다: (답, 끝 자세, 막혀서 블렌드를 줄여 볼 만한지).
    #[allow(clippy::too_many_arguments)]
    async fn chain_try(
        &self,
        link: &Arc<Link>,
        scene: &BusScene,
        at: &[f64; 6],
        fingers: Fingers,
        motion: PlanMotion,
        rules: &Rules,
        precise: bool,
        keep: Option<Upright>,
    ) -> (ChainStepAnswer, Option<[f64; 6]>, bool) {
        let refused = |why: String| (step_refused(why), None, false);
        let plan = ToController::Plan(Plan {
            motion,
            precise,
            from_deg: Some(deg(at)),
        });
        let (path_deg, duration_s, controller_nearest) = match link.robot.request(plan).await {
            Ok((_, reply)) if reply.code == ReplyCode::Ok => {
                match reply.result.map(|result| *result) {
                    Some(Answer::Plan {
                        path_deg,
                        duration_s,
                        nearest,
                        ..
                    }) => (path_deg, duration_s, nearest),
                    _ => return refused("계획만 받기의 답에 계획이 없다".to_owned()),
                }
            }
            Ok((_, reply)) => {
                let blocked = reply.code == ReplyCode::Blocked;
                let why = format!(
                    "컨트롤러가 계획하지 않았다 ({:?}): {}",
                    reply.code,
                    reply.detail.unwrap_or_default()
                );
                return (step_refused(why), None, blocked);
            }
            Err(e) => return refused(format!("컨트롤러에 묻지 못했다: {e}")),
        };
        let path: Vec<[f64; 6]> = path_deg.iter().map(rad).collect();
        let end = path.last().copied();
        let checked = {
            let link = Arc::clone(link);
            let (scene, rules) = (scene.clone(), rules.clone());
            tokio::task::spawn_blocking(move || {
                scene_check(
                    &link,
                    &link.collision,
                    &scene,
                    &rules,
                    fingers,
                    &path,
                    keep.as_ref(),
                )
            })
            .await
        };
        let planned = ChainStepAnswer {
            end_deg: end.as_ref().map(deg),
            duration_s: Some(duration_s),
            controller_nearest: Some(controller_nearest),
            ..step_ok()
        };
        match checked {
            Ok(Ok(Checked { scene, tilt })) => {
                let over = tilt.as_ref().is_some_and(|(_, over)| *over);
                let tilt = tilt.map(|(tilt, _)| tilt);
                match scene {
                    Ok(report) if !over => (
                        ChainStepAnswer {
                            nearest: nearness(&report.tightest),
                            tilt,
                            ..planned
                        },
                        end,
                        false,
                    ),
                    Ok(_) => (
                        ChainStepAnswer {
                            ok: false,
                            tilt,
                            ..planned
                        },
                        None,
                        true,
                    ),
                    Err(report) => (
                        ChainStepAnswer {
                            ok: false,
                            blocked: Some(blocked(&report)),
                            tilt,
                            ..planned
                        },
                        None,
                        true,
                    ),
                }
            }
            Ok(Err(why)) => refused(why),
            Err(e) => refused(format!("장면 검사가 멈췄다: {e}")),
        }
    }

    /// 길 물음의 갈 곳 → 관절 각 [rad]. 끝점 자세는 `near`(시작)에 가장 가까운 IK 해다 (시작에는 쓰지 않는다).
    /// 거절하는 답은 커서 상자에 둔다.
    pub(super) async fn resolve(
        &self,
        link: &Link,
        to: &MoveTarget,
        near: Option<&[f64; 6]>,
    ) -> Result<[f64; 6], Box<BusReply>> {
        let bad = |why: String| Box::new(answer(ReplyCode::BadValue, why));
        match to {
            MoveTarget::Joints { q_deg } => {
                if q_deg.iter().all(|v| v.is_finite()) {
                    Ok(rad(q_deg))
                } else {
                    Err(bad(format!("관절 각에 수가 아닌 값이 있다: {q_deg:?}")))
                }
            }
            MoveTarget::Named { name } => {
                if let Some(q) = link.model.pose(name) {
                    return Ok(q);
                }
                // 응용 자세와 준비 자세: 컨트롤러의 자세 목록
                let poses = link
                    .robot
                    .poses(None)
                    .await
                    .map_err(|e| Box::new(from_error(&e)))?;
                poses
                    .iter()
                    .find(|pose| pose.name == *name)
                    .map(|pose| rad(&pose.q_deg))
                    .ok_or_else(|| bad(format!("이름 붙은 자세 {name}가 없다")))
            }
            MoveTarget::Pose {
                xyz_mm,
                quat_xyzw,
                near_deg,
            } => {
                let near = match (near_deg, near) {
                    (Some(q), _) => rad(q),
                    (None, Some(q)) => *q,
                    (None, None) => {
                        return Err(bad(
                            "길의 시작은 관절 각, 이름 붙은 자세, 기준 자세(near_deg)를 준 끝점 자세로 준다 (기준이 없는 끝점 자세는 앞 자세에 가장 가까운 IK 해다)"
                                .to_owned(),
                        ));
                    }
                };
                pose_solutions(link, xyz_mm, quat_xyzw, &near)
                    .map_err(|(code, why)| Box::new(answer(code, why)))?
                    .into_iter()
                    .next()
                    .ok_or_else(|| Box::new(answer(ReplyCode::Blocked, NO_SOLUTION)))
            }
            MoveTarget::Offset { .. } => Err(bad(
                "길 물음은 상대 이동을 받지 않는다: 끝점 자세나 관절 각으로 준다".to_owned(),
            )),
        }
    }

    /// 그리퍼 (0050의 8): 끝은 이벤트로 온다 (`done`의 `grip`, 못 잡으면 `failed`).
    pub async fn gripper_request(
        &self,
        sender: &str,
        id: Option<u64>,
        command: &GripperCommand,
    ) -> BusReply {
        if let Err(reply) = self.check_lease(sender) {
            return *reply;
        }
        let Some(id) = id else {
            return answer(
                ReplyCode::BadValue,
                "그리퍼 명령에는 번호(id)가 있어야 한다: 끝 이벤트를 그 번호로 짝짓는다",
            );
        };
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        let Some(max) = link
            .welcome
            .limits
            .as_ref()
            .and_then(|limits| limits.gripper_max_width_mm)
        else {
            return answer(ReplyCode::BadState, "단 도구에 그리퍼가 없다");
        };
        // 바로 움직이기는 줄이 비었을 때만 (모듈 설명): 컨트롤러에는 늘 줄로 보낸다
        let (GripperCommand::Open { queued, .. }
        | GripperCommand::Grasp { queued, .. }
        | GripperCommand::Release { queued, .. }) = command;
        if !queued && self.shared.line_busy() {
            return answer(
                ReplyCode::BadState,
                "줄에 응용 명령이 있는 동안은 그리퍼를 바로(queued: false) 움직이지 않는다: 줄의 이동은 지금 폭으로 \
                 검사했다. 줄에 세운다 (queued: true)",
            );
        }
        // 이 명령이 손가락을 데려갈 수 있는 폭
        let (controller, widen) = match command {
            GripperCommand::Open { width_mm, .. } => {
                let width = width_mm.unwrap_or(max);
                (
                    ToController::GripperOpen(GripperOpen {
                        width_mm: *width_mm,
                        queued: true,
                    }),
                    (width, width),
                )
            }
            GripperCommand::Grasp {
                width_mm, outward, ..
            } => (
                ToController::GripperGrasp(GripperGrasp {
                    width_mm: *width_mm,
                    outward: *outward,
                    queued: true,
                }),
                (*width_mm, *width_mm),
            ),
            GripperCommand::Release { width_mm, .. } => {
                let widen = match width_mm {
                    Some(width) => (*width, *width),
                    None => {
                        let (low, high) = self.shared.line_fingers().unwrap_or((0.0, max));
                        (low - RELEASE_SPAN_MM, high + RELEASE_SPAN_MM)
                    }
                };
                (
                    ToController::GripperRelease(GripperRelease {
                        width_mm: *width_mm,
                        queued: true,
                    }),
                    widen,
                )
            }
        };
        let waiting = Waiting {
            module: sender.to_owned(),
            request: id,
        };
        match request_tracked(&self.shared, &link, controller, Some(waiting), Some(widen)).await {
            Ok((_, reply)) if reply.code == ReplyCode::Ok => ok(),
            Ok((_, reply)) => from_controller(&reply),
            Err(e) => from_error(&e),
        }
    }

    /// 응용 자세 넣기·고치기 (0050의 6): 임대를 쥔 모듈이 제 응용의 이름 공간만. 답에 둔 자세가 온다.
    pub async fn pose_set(&self, sender: &str, set: &PoseSet) -> BusReply {
        if let Err(reply) = self.own_pose(sender, &set.name) {
            return *reply;
        }
        self.poses(ToController::PoseSet(set.clone())).await
    }

    /// 응용 자세 지우기: 임대를 쥔 모듈이 제 응용의 이름 공간만.
    pub async fn pose_delete(&self, sender: &str, name: &PoseName) -> BusReply {
        if let Err(reply) = self.own_pose(sender, &name.name) {
            return *reply;
        }
        self.poses(ToController::PoseDelete(name.clone())).await
    }

    /// 자세 목록: 누구나.
    pub async fn pose_list(&self, list: &PoseList) -> BusReply {
        self.poses(ToController::PoseList(list.clone())).await
    }

    /// 보낸 모듈이 임대를 쥐었고, 자세 이름이 그 응용의 이름 공간(`<응용>/…`)이다.
    fn own_pose(&self, sender: &str, name: &str) -> Result<(), Box<BusReply>> {
        let holder = self.check_lease(sender)?;
        let bad = |why: String| Box::new(answer(ReplyCode::BadValue, why));
        match name.split_once('/') {
            Some((app, _)) if app == holder.app => Ok(()),
            Some((app, _)) => Err(bad(format!(
                "{name}: 응용 {}의 자세만 바꾼다 ({app}의 이름 공간이다)",
                holder.app
            ))),
            None => Err(bad(format!("응용 자세 이름은 <응용>/<자세>다: {name}"))),
        }
    }

    /// 자세 명령을 컨트롤러에 보내고 결과(자세 목록)를 옮긴다.
    async fn poses(&self, command: ToController) -> BusReply {
        let Some(link) = self.shared.link() else {
            return answer(ReplyCode::BadState, "컨트롤러에 붙지 않았다");
        };
        match link.robot.request(command).await {
            Ok((_, reply)) if reply.code == ReplyCode::Ok => {
                let result = match reply.result.map(|result| *result) {
                    Some(Answer::Poses { poses }) => Some(BusAnswer::Poses { poses }),
                    _ => None,
                };
                BusReply {
                    code: ReplyCode::Ok,
                    detail: None,
                    blocked: None,
                    tilt: None,
                    result,
                }
            }
            Ok((_, reply)) => from_controller(&reply),
            Err(e) => from_error(&e),
        }
    }

    /// 컨트롤러 이벤트 → 버스 이벤트: 응용 명령의 끝은 `done`·`failed`·`cancelled`로 바꾸고, 그 밖은 그대로.
    pub fn bus_event(&self, event: Event, session: u64) -> RobotEvent {
        let command = match &event {
            Event::Done { command, .. }
            | Event::GripperDone { command, .. }
            | Event::Failed { command, .. }
            | Event::Cancelled { command } => *command,
            _ => return RobotEvent::Controller { event },
        };
        if command.session != session {
            return RobotEvent::Controller { event };
        }
        let Some(Waiting { module, request }) = self.shared.take_end(command.session, command.id)
        else {
            return RobotEvent::Controller { event };
        };
        match event {
            Event::Done { guard, .. } => RobotEvent::Done {
                module,
                request,
                guard,
                grip: None,
            },
            Event::GripperDone {
                grasped, width_mm, ..
            } => RobotEvent::Done {
                module,
                request,
                guard: None,
                grip: Some(GripEnd { grasped, width_mm }),
            },
            Event::Failed { detail, .. } => RobotEvent::Failed {
                module,
                request,
                detail,
            },
            _ => RobotEvent::Cancelled { module, request },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn waypoints(blend: Option<f64>) -> PlanMotion {
        PlanMotion::Waypoints {
            q_deg: vec![[0.0; 6], [10.0; 6]],
            speed_percent: Some(50.0),
            accel_percent: None,
            blend_mm: blend,
        }
    }

    fn blends(motion: PlanMotion) -> Vec<Option<f64>> {
        blend_tries(motion)
            .into_iter()
            .map(|motion| match motion {
                PlanMotion::Waypoints {
                    q_deg,
                    speed_percent,
                    blend_mm,
                    ..
                } => {
                    assert_eq!((q_deg.len(), speed_percent), (2, Some(50.0)));
                    blend_mm
                }
                other => panic!("경유 자세 묶음이어야 한다: {other:?}"),
            })
            .collect()
    }

    /// 블렌드 차례 (0033): 준 값 → 5 mm(준 값보다 작을 때만) → 0. 없거나 0이면 한 번이고, 틀린 값은 컨트롤러가
    /// 거절하도록 그대로 한 번 보낸다. 그 밖의 이동도 한 번이다.
    #[test]
    fn blends_are_tried_from_the_asked_distance_down_to_stopping() {
        assert_eq!(
            blends(waypoints(Some(20.0))),
            [Some(20.0), Some(5.0), Some(0.0)]
        );
        assert_eq!(blends(waypoints(Some(5.0))), [Some(5.0), Some(0.0)]);
        assert_eq!(blends(waypoints(Some(3.0))), [Some(3.0), Some(0.0)]);
        assert_eq!(blends(waypoints(Some(0.0))), [Some(0.0)]);
        assert_eq!(blends(waypoints(None)), [None]);
        assert_eq!(blends(waypoints(Some(-1.0))), [Some(-1.0)]);
        let joint = PlanMotion::Joint {
            to: Target::Joints { q_deg: [0.0; 6] },
            speed_percent: None,
            accel_percent: None,
        };
        assert_eq!(blend_tries(joint.clone()), vec![joint]);
    }
}
