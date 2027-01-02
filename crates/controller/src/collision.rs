//! 부딪힘 검사 (docs/decisions/0041-collision-checking.md). 검사는 로봇 모듈과 같이 쓰려고 뗀
//! `horibot-collision` 크레이트이고 (0046의 7), 여기에는 로봇 설정에서 검사에 드는 값을 꺼내 읽는 일만 있다.
//! 경로는 그대로 `crate::collision`이다.

use std::path::Path;

pub use horibot_collision::*;

use crate::correction::Correction;
use crate::plan::MotionLimits;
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
    // 자동 모드의 관절 이동을 계획하는 한계 (빠르기 몫 100 %)
    let motion = MotionLimits::arm(settings, false)?;
    let array = |values: &[f64]| -> [f64; 6] { std::array::from_fn(|k| values[k]) };
    Ok(RobotFile::new(
        &settings.kinematics,
        collision,
        limits,
        MotionFile {
            speed_rad_s: array(&motion.velocity),
            acceleration_rad_s2: array(&motion.acceleration),
            jerk_rad_s3: array(&motion.jerk),
        },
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
        waves_rad: correction.waves().clone(),
        sides_rad_per_nm: correction.sides(),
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

#[cfg(test)]
mod tests {
    use super::*;

    /// 로봇 모델 파일의 이동 한계는 컨트롤러가 자동 모드의 관절 이동을 계획하는 한계다: 관절에 적은 값이 있으면 그
    /// 관절만 그 값이다.
    #[test]
    fn the_robot_model_carries_the_motion_limits_of_each_joint() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let (mut settings, _) =
            Settings::load_installed(&data.join("robot.toml"), &data.join("installation.toml"))
                .unwrap();
        let j5 = settings.joints.iter_mut().find(|j| j.name == "j5").unwrap();
        j5.limits.max_speed = Some(0.3);
        let file = robot_file(&settings).unwrap();
        let motion = MotionLimits::arm(&settings, false).unwrap();
        assert_eq!(file.motion.speed_rad_s.to_vec(), motion.velocity);
        assert_eq!(
            file.motion.acceleration_rad_s2.to_vec(),
            motion.acceleration
        );
        assert_eq!(file.motion.jerk_rad_s3.to_vec(), motion.jerk);
        assert_eq!(file.motion.speed_rad_s[4], 0.3);
        // 관절에 값이 없으면 run_loop의 값이다 (설치된 파일의 어느 관절에 값이 있는지는 이동 확인 판마다 바뀐다)
        for (joint, speed) in settings.joints.iter().zip(file.motion.speed_rad_s.iter()) {
            let want = joint
                .limits
                .max_speed
                .unwrap_or(settings.run_loop.max_speed);
            assert_eq!(*speed, want, "{}", joint.name);
        }
        // 파일로 쓰고 다시 읽어도 같다
        let back = RobotFile::from_value(serde_json::to_value(&file).unwrap()).unwrap();
        assert_eq!(back.motion, file.motion);
    }
}
