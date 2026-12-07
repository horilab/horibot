//! 통합 시험이 같이 쓰는 것: 시뮬레이션 서버 띄우기 (docs/decisions/0033).

use std::collections::hash_map::DefaultHasher;
use std::fs::{self, OpenOptions};
use std::hash::Hasher;
use std::io::{BufRead, BufReader, ErrorKind};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant, SystemTime};

/// 띄운 시뮬레이션 서버. 시험이 끝나면 끈다.
pub struct Server(Child);

impl Drop for Server {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// 레포의 뿌리.
pub fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// 가상환경의 Python (`uv sync`로 만든다).
pub fn python() -> PathBuf {
    if cfg!(windows) {
        repo().join(".venv/Scripts/python.exe")
    } else {
        repo().join(".venv/bin/python")
    }
}

/// 설계 MJCF가 기대는 것: 설계 코드, 설계 값, 잰 값과 로봇·설치 설정, 잠근 꾸러미 판 (`horibot_design.mjcf`가 읽는
/// 것을 넉넉히 덮는다. 다 합쳐 3.5 MB라 지문은 몇 ms다)
const MODEL_INPUTS: [&str; 6] = [
    "packages/design/src",
    "params",
    "data/measured.toml",
    "data/robot.toml",
    "data/installation.toml",
    "uv.lock",
];
/// 쓰는 쪽이 이보다 오래 자물쇠를 쥐고 있으면 멈춘 것으로 본다 (조용할 때 MJCF 쓰기 91 s, 2026-12-08)
const MODEL_LOCK_STALE: Duration = Duration::from_secs(600);

/// 입력 파일의 지문: 자리와 내용을 차례로 넣는다 (`__pycache__`는 뺀다. Python이 불러올 때 고쳐 쓴다).
fn model_key(root: &Path) -> String {
    fn walk(path: &Path, out: &mut Vec<PathBuf>) {
        if path.is_dir() {
            if path.file_name().is_some_and(|n| n == "__pycache__") {
                return;
            }
            let Ok(entries) = fs::read_dir(path) else {
                return;
            };
            for entry in entries.flatten() {
                walk(&entry.path(), out);
            }
        } else {
            out.push(path.to_path_buf());
        }
    }
    let mut files = Vec::new();
    for input in MODEL_INPUTS {
        walk(&root.join(input), &mut files);
    }
    files.sort();
    let mut hasher = DefaultHasher::new();
    for file in &files {
        hasher.write(
            file.strip_prefix(root)
                .unwrap_or(file)
                .to_string_lossy()
                .as_bytes(),
        );
        hasher.write(&fs::read(file).unwrap_or_default());
    }
    format!("{:016x}", hasher.finish())
}

/// 설계가 쓴 시뮬레이션 MJCF. MJCF를 쓰는 명령은 설계의 부품 형상을 불러와 한 번에 수십 초가 들어, 시험마다 다시
/// 쓰지 않고 입력의 지문으로 이름 지은 파일을 같이 쓴다 (입력이 바뀌면 새 이름으로 새로 쓴다). 여러 시험이 같이
/// 돌면 하나만 쓰고 나머지는 다 쓰기를 기다린다.
pub fn sim_model() -> PathBuf {
    let root = repo();
    let key = model_key(&root);
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("sim-model");
    fs::create_dir_all(&dir).expect("MJCF를 둘 폴더를 만들지 못했다");
    let model = dir.join(format!("horibot-{key}.xml"));
    let lock = dir.join(format!("horibot-{key}.lock"));
    loop {
        if model.exists() {
            return model;
        }
        match OpenOptions::new().write(true).create_new(true).open(&lock) {
            Ok(_) => {
                let partial = dir.join(format!("horibot-{key}-{}.part.xml", std::process::id()));
                let written = Command::new(python())
                    .args(["-m", "horibot_design.mjcf", "--out"])
                    .arg(&partial)
                    .current_dir(&root)
                    .stdout(Stdio::null())
                    .stderr(Stdio::null())
                    .status()
                    .map(|status| status.success())
                    .unwrap_or(false);
                let placed = written && fs::rename(&partial, &model).is_ok();
                let _ = fs::remove_file(&partial);
                let _ = fs::remove_file(&lock);
                assert!(placed, "설계 MJCF를 쓰지 못했다");
                return model;
            }
            Err(e) if e.kind() == ErrorKind::AlreadyExists => {
                // 다른 시험이 쓰는 중이다: 다 쓰거나 자물쇠를 놓을 때까지 기다린다
                let stale = fs::metadata(&lock)
                    .and_then(|m| m.modified())
                    .ok()
                    .and_then(|t| SystemTime::now().duration_since(t).ok())
                    .is_some_and(|age| age > MODEL_LOCK_STALE);
                if stale {
                    let _ = fs::remove_file(&lock);
                    continue;
                }
                let until = Instant::now() + Duration::from_millis(500);
                while Instant::now() < until && !model.exists() && lock.exists() {
                    std::thread::sleep(Duration::from_millis(50));
                }
            }
            Err(e) => panic!("{}을 만들지 못했다: {e}", lock.display()),
        }
    }
}

/// 가상환경의 Python으로 서버를 바로 띄운다. `uv run`을 거치면 시험이 끝나 uv를 꺼도 Python 서버가 남아
/// (Windows는 손자 프로세스를 같이 끄지 않는다) 출력 통로를 붙잡는다. 가상환경은 `uv sync`로 만든다.
pub fn start_server() -> (Server, String) {
    let root = repo();
    let python = python();
    // 시뮬레이션은 설계를 불러오지 않고 설계가 쓴 MJCF만 읽는다 (0007)
    let model = sim_model();
    let mut child = Command::new(&python)
        .args(["-m", "horibot_sim", "--port", "0", "--model"])
        .arg(&model)
        .arg("--servos")
        .arg(root.join("params/servos.toml"))
        .current_dir(&root)
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap_or_else(|e| {
            panic!(
                "{}로 시뮬레이션 서버를 띄우지 못했다: {e}",
                python.display()
            )
        });
    let stdout = child.stdout.take().expect("서버의 출력");
    let mut line = String::new();
    BufReader::new(stdout)
        .read_line(&mut line)
        .expect("서버가 준비됐다는 줄");
    let port = line
        .trim()
        .strip_prefix("listening ")
        .unwrap_or_else(|| panic!("서버의 첫 줄이 다르다: {line}"));
    (Server(child), format!("127.0.0.1:{port}"))
}
