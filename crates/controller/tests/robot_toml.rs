//! 레포의 로봇 설정(data/robot.toml)과 설치 설정의 처음 값(data/installation.toml)이 컨트롤러에 읽히는지 본다.
//! 설계(params/arm.toml)와 맞는지는 tests/test_robot_settings.py가 본다.

use std::path::Path;

use horibot_controller::installation::Installation;
use horibot_controller::settings::Settings;

#[test]
fn repo_settings_load() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/robot.toml");
    let settings = Settings::load(&path).unwrap_or_else(|error| panic!("{error}"));
    // 옛 관절 시험의 J3부터 있다. UR식 관절(0028)로 다시 설계하며 바꾼다
    let j3 = settings.joint("j3").expect("j3");
    assert_eq!((j3.id, j3.model), (3, "STS3250"));
    // 시험 순서가 부르는 자세 (0034): 쉬는 자세와 홈 자세
    for name in ["rest", "home"] {
        assert!(settings.pose(name).is_some(), "자세 {name}이 없다");
    }
}

#[test]
fn repo_installation_loads() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/installation.toml");
    let installation = Installation::load(&path).unwrap_or_else(|error| panic!("{error}"));
    assert_eq!(installation.robot, "horibot");
    // 책상(베이스를 놓은 면)과 벽은 처음부터 막는다 (0023의 1, 0041)
    let names: Vec<&str> = installation
        .planes
        .iter()
        .map(|p| p.name.as_str())
        .collect();
    assert_eq!(names, ["책상", "벽"]);
    // 로봇 설정에 달면 도구 끝점이 기구학에 들어간다
    let robot = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/robot.toml");
    let settings = Settings::load(&robot).unwrap().install(&installation);
    assert_eq!(settings.kinematics.tool(), installation.tcp);
}
