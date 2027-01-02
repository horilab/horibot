//! 버스 통합 시험의 틀: 시뮬레이션 서버(Python), 컨트롤러 서비스(프로세스 안, `tests/serve.rs`와 같은 꼴), Zenoh
//! 라우터(프로세스 안), 로봇 모듈(프로세스 안)을 띄우고, `horibot_bus`로 짠 Python 시나리오를 돌린다
//! (`packages/bus/tests/scenarios/`). 시나리오는 응용이 쓸 길 그대로 버스로만 말한다.
//!
//! 시나리오와는 줄로 주고받는다: 시나리오가 `부탁 <할 일>`을 쓰면 시험이 그 일(컨트롤러 끊기 등)을 하고 `됨`을
//! 보낸다. 시나리오는 `끝`을 쓰고 0으로 끝나야 한다.

#![allow(dead_code)]

#[path = "../../../controller/tests/common/mod.rs"]
mod common;

use std::io::{BufRead, BufReader, Write};
use std::net::{SocketAddr, TcpListener};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::time::{Duration, Instant};

use horibot_controller::collision::{self, Fingers};
use horibot_controller::installation::Installation;
use horibot_controller::service::{Config, Pace, Service, UpkeepSetup};
use horibot_controller::settings::{JOINT_NAMES, Settings};
use horibot_controller::tls;
use horibot_controller::upkeep::Probes;
use horibot_robot_module::serve;
use horibot_servo::sim::{SimBus, SimServo};
use tokio::sync::oneshot;

/// 실행 루프의 박자
const PERIOD: Duration = Duration::from_millis(10);
/// 시나리오 하나의 상한
const SCENARIO_LIMIT: Duration = Duration::from_secs(300);

pub fn repo() -> PathBuf {
    common::repo()
}

fn data() -> PathBuf {
    repo().join("data")
}

/// 시뮬레이션 서보: 팔 여섯과 그리퍼를 로봇 설정의 방향과 위치 오프셋으로 단다 (`tests/serve.rs`와 같다)
fn sim_servos(settings: &Settings) -> Vec<SimServo> {
    let mut joints: Vec<_> = JOINT_NAMES
        .iter()
        .map(|name| settings.joint(name).unwrap())
        .collect();
    joints.push(&settings.gripper.as_ref().unwrap().joint);
    joints
        .into_iter()
        .map(|joint| SimServo {
            id: joint.id,
            joint: joint.name.to_owned(),
            model: joint.model_number,
            direction: joint.calibration.map_or(1, |c| c.direction.number()),
            position_offset: joint.calibration.map_or(0, |c| c.position_offset),
            p_gain: joint.p_gain(),
        })
        .collect()
}

/// 빈 TCP 포트.
fn free_port() -> u16 {
    TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port()
}

/// 띄운 것들.
pub struct Rig {
    /// 시뮬레이션 서버: 컨트롤러를 띄울 때마다 새로 띄운다 (서버는 연결을 하나씩 받는데, 끝낸 서비스의 서보 연결이
    /// 바로 닫히지 않아 다음 연결을 받지 못했다)
    server: Option<common::Server>,
    /// 컨트롤러 API의 자리 (다시 띄울 때 같은 자리에 묶는다)
    api: SocketAddr,
    service: Option<Service>,
    runtime: tokio::runtime::Runtime,
    router: Option<zenoh::Session>,
    pub router_endpoint: String,
    module: Option<Module>,
    pub robot: String,
}

/// 프로세스 안에 띄운 로봇 모듈: 멈춤 신호와 그 작업.
struct Module {
    stop: oneshot::Sender<()>,
    task: tokio::task::JoinHandle<Result<(), String>>,
}

impl Rig {
    /// 시뮬레이션 서버, 자동 모드의 컨트롤러 서비스, 라우터, 로봇 모듈을 띄운다.
    pub fn start() -> Self {
        let runtime = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
            .unwrap();
        let router_endpoint = format!("tcp/127.0.0.1:{}", free_port());
        let router = runtime.block_on(async {
            let mut config = zenoh::Config::default();
            config.insert_json5("mode", "\"router\"").unwrap();
            config
                .insert_json5("listen/endpoints", &format!("[\"{router_endpoint}\"]"))
                .unwrap();
            config
                .insert_json5("scouting/multicast/enabled", "false")
                .unwrap();
            zenoh::open(config).await.unwrap()
        });
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let api = listener.local_addr().unwrap();
        let installation = Installation::load(&data().join("installation.toml")).unwrap();
        let mut rig = Self {
            server: None,
            api,
            service: None,
            runtime,
            router: Some(router),
            router_endpoint,
            module: None,
            robot: installation.robot,
        };
        rig.start_controller_on(listener);
        rig.start_module();
        rig
    }

    /// 컨트롤러 API 주소.
    pub fn controller_url(&self) -> String {
        format!("ws://{}/api", self.api)
    }

    fn start_controller_on(&mut self, listener: TcpListener) {
        let (server, sim_address) = common::start_server();
        self.server = Some(server);
        let (settings, installation) = Settings::load_installed(
            &data().join("robot.toml"),
            &data().join("installation.toml"),
        )
        .unwrap();
        // 실물 서보에 맞춘 출발 밀어 주기와 목표 앞당김을 끈다 (serve --sim과 같다)
        let (settings, _) = settings.simulated();
        // 서버는 서보를 흉내 내므로 관절 각 보정을 뺀 서보 각으로 쉬는 자세에서 시작한다
        let rest = settings
            .servo_angles(settings.pose("rest").unwrap())
            .unwrap();
        let start: Vec<(String, f64)> = JOINT_NAMES
            .iter()
            .zip(rest)
            .map(|(name, angle)| ((*name).to_owned(), angle))
            .collect();
        let bus = SimBus::connect_at(&sim_address, PERIOD, &sim_servos(&settings), &start).unwrap();
        let dir = data().join("collision");
        let model = collision::load(&dir, &settings, Fingers::Swept).unwrap();
        let service = Service::start(Config {
            bus,
            settings,
            installation,
            model,
            collision_hash: collision::fingerprint(&dir).unwrap(),
            sim: true,
            auto: true,
            realtime: false,
            pace: Pace::Fast,
            gamepad: false,
            listener,
            period: PERIOD,
            liveness: Duration::from_secs(5),
            records: None,
            power_off: None,
            upkeep: UpkeepSetup {
                upload_status: None,
                boot: None,
                probes: Probes {
                    clock: std::sync::Arc::new(|| Some(true)),
                    free_space: std::sync::Arc::new(|_| Some(20_000_000_000)),
                },
                clock_wait: Duration::from_secs(1),
                scan_every: Duration::from_secs(5),
            },
            pendant: None,
            https: tls::Setup::Off,
            poses: None,
        })
        .unwrap_or_else(|e| panic!("{e}"));
        self.service = Some(service);
    }

    /// 컨트롤러 서비스를 끝낸다 (로봇 모듈에는 연결이 끊긴 것이다).
    pub fn stop_controller(&mut self) {
        if let Some(service) = self.service.take() {
            service.stop();
            service.wait().unwrap();
        }
        self.server = None;
    }

    /// 같은 자리에 컨트롤러 서비스를 다시 띄운다 (쉬는 자세의 꺼짐에서 시작한다).
    pub fn start_controller(&mut self) {
        let deadline = Instant::now() + Duration::from_secs(10);
        let listener = loop {
            match TcpListener::bind(self.api) {
                Ok(listener) => break listener,
                Err(e) if Instant::now() < deadline => {
                    let _ = e;
                    std::thread::sleep(Duration::from_millis(100));
                }
                Err(e) => panic!("{}에 다시 묶지 못했다: {e}", self.api),
            }
        };
        self.start_controller_on(listener);
    }

    fn start_module(&mut self) {
        let options = serve::Options {
            robot: self.robot.clone(),
            router: self.router_endpoint.clone(),
            namespace: None,
            controller: self.controller_url(),
            collision: data().join("collision"),
        };
        let (stop, stopped) = oneshot::channel::<()>();
        let task = self.runtime.spawn(serve::run(options, async move {
            let _ = stopped.await;
        }));
        self.module = Some(Module { stop, task });
    }

    /// 로봇 모듈을 멈추고 끝난 결과를 돌려준다.
    pub fn stop_module(&mut self) -> Result<(), String> {
        let Some(Module { stop, task }) = self.module.take() else {
            return Ok(());
        };
        let _ = stop.send(());
        self.runtime
            .block_on(async { tokio::time::timeout(Duration::from_secs(10), task).await })
            .map_err(|_| "로봇 모듈이 10초 안에 끝나지 않았다".to_owned())?
            .map_err(|e| format!("로봇 모듈 작업이 죽었다: {e}"))?
    }

    /// 시나리오(`packages/bus/tests/scenarios/<이름>`)를 띄운다.
    pub fn scenario(&self, name: &str) -> Scenario {
        Scenario::start(
            &repo().join("packages/bus/tests/scenarios").join(name),
            &self.router_endpoint,
            &self.robot,
        )
    }
}

impl Drop for Rig {
    fn drop(&mut self) {
        let _ = self.stop_module();
        self.stop_controller();
        if let Some(router) = self.router.take() {
            let _ = self.runtime.block_on(async { router.close().await });
        }
    }
}

/// 돌고 있는 시나리오.
pub struct Scenario {
    child: Child,
    stdin: ChildStdin,
    lines: std::sync::mpsc::Receiver<String>,
    name: String,
    deadline: Instant,
}

impl Scenario {
    fn start(path: &Path, router: &str, robot: &str) -> Self {
        let mut child = Command::new(common::python())
            .arg("-X")
            .arg("utf8")
            .arg(path)
            .args(["--router", router, "--robot", robot])
            .current_dir(repo())
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .unwrap_or_else(|e| panic!("시나리오 {}를 띄우지 못했다: {e}", path.display()));
        let stdin = child.stdin.take().unwrap();
        let stdout: ChildStdout = child.stdout.take().unwrap();
        let (tx, lines) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                if tx.send(line).is_err() {
                    break;
                }
            }
        });
        Self {
            child,
            stdin,
            lines,
            name: path.file_name().unwrap().to_string_lossy().into_owned(),
            deadline: Instant::now() + SCENARIO_LIMIT,
        }
    }

    /// 다음 줄. 시나리오가 끝났으면 없다.
    pub fn next_line(&mut self) -> Option<String> {
        let left = self.deadline.saturating_duration_since(Instant::now());
        match self.lines.recv_timeout(left) {
            Ok(line) => {
                println!("[{}] {line}", self.name);
                Some(line)
            }
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => None,
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                let _ = self.child.kill();
                panic!(
                    "시나리오 {}가 {} s 안에 끝나지 않았다",
                    self.name,
                    SCENARIO_LIMIT.as_secs()
                );
            }
        }
    }

    /// 부탁에 답한다.
    pub fn reply(&mut self, text: &str) {
        writeln!(self.stdin, "{text}").unwrap();
        self.stdin.flush().unwrap();
    }

    /// 부탁을 `act`로 처리하며 끝까지 돌리고, 0으로 끝났는지 본다. `act`가 모르는 부탁이면 거짓을 돌려준다.
    pub fn run(mut self, mut act: impl FnMut(&str) -> bool) {
        let mut ended = false;
        while let Some(line) = self.next_line() {
            if let Some(ask) = line.strip_prefix("부탁 ") {
                assert!(act(ask), "모르는 부탁이다: {ask}");
                self.reply("됨");
            } else if line == "끝" {
                ended = true;
            }
        }
        let status = self.child.wait().unwrap();
        assert!(
            status.success() && ended,
            "시나리오 {}가 끝까지 가지 못했다 ({status})",
            self.name
        );
    }
}
