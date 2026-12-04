//! 부딪힘 검사 (docs/decisions/0041-collision-checking.md). 검사는 로봇 모듈과 같이 쓰려고 뗀
//! `horibot-collision` 크레이트이고 (0046의 7), 여기에는 로봇 설정에서 검사에 드는 값을 꺼내 읽는 일만 있다.
//! 경로는 그대로 `crate::collision`이다.

use std::path::Path;

pub use horibot_collision::*;

use crate::correction::Correction;
use crate::settings::Settings;

/// 로봇 모델 파일의 값 (0046의 5, 0050의 1): 로봇 설정에 설치 설정과 관절 각 보정을 단 값. `model` 명령이 파일로
/// 쓰고, 서비스는 로봇 모델 받기 명령에 답한다. 이름 붙은 자세에는 설치 설정의 준비 자세(`ready`)가 든다.
pub fn robot_file(settings: &Settings) -> Result<RobotFile, String> {
    let collision = settings
        .collision
        .as_ref()
        .ok_or("로봇 설정에 [collision]이 없다 (0041)")?;
    let mut limits = [[0.0; 2]; 6];
    for (slot, joint) in limits.iter_mut().zip(&settings.joints) {
        *slot = [joint.lower, joint.upper];
    }
    Ok(RobotFile::new(
        &settings.kinematics,
        collision,
        limits,
        &settings.poses,
        settings.gripper.as_ref().map(|gripper| gripper.max_width),
    )
    .with_correction(correction_file(&settings.correction)))
}

/// 로봇 모델 파일에 싣는 관절 각 보정 (보정이 없으면 없다).
fn correction_file(correction: &Correction) -> Option<CorrectionFile> {
    let masses = correction.masses()?;
    if !correction.active() {
        return None;
    }
    Some(CorrectionFile {
        fingerprint: correction.fingerprint().to_owned(),
        gravity_m_s2: masses.gravity,
        mass_kg: masses.mass,
        center_m: masses.center,
        offsets_rad: correction.offsets(),
        tables: correction.tables().clone().map(|table| {
            table.map(|table| {
                let (torque, add) = table.knots();
                TableFile {
                    torque_nm: torque.to_vec(),
                    add_rad: add.to_vec(),
                }
            })
        }),
    })
}

/// 로봇 설정 옆의 `collision/`을 읽는다. 로봇 설정에 `[collision]`이 있어야 한다. 그리퍼는 로봇 설정에 있을 때만
/// 넣고, 손가락은 `fingers`대로 둔다.
pub fn load(dir: &Path, settings: &Settings, fingers: Fingers) -> Result<Model, String> {
    let collision = settings
        .collision
        .as_ref()
        .ok_or("로봇 설정에 [collision]이 없다 (0041)")?;
    let robot = Robot {
        kinematics: &settings.kinematics,
        collision,
        poses: &settings.poses,
        gripper_max_width: settings.gripper.as_ref().map(|gripper| gripper.max_width),
    };
    Model::load(dir, &robot, fingers)
}
