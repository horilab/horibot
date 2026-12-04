//! 기록: `records/<종류>/<날짜시각>_<명령>-<컴퓨터>/meta.json` (docs/decisions/0022-records-and-sync.md,
//! 0024의 기록 형식). 서보 기록은 Python 기준 구현의 기록과 같은 꼴로 남겨 두 구현의 결과를 견줄 수 있게 한다.

use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

use chrono::{DateTime, Local, SecondsFormat};
use horibot_servo::feetech::registers as reg;
use horibot_servo::feetech::{Garbled, LinkStats};
use serde_json::{Map, Value, json};

use crate::joints::Snapshot;
use crate::prepare::{model_name, value_in};
use crate::runloop::Mode;

/// 실행 기록의 서보마다 칸 (실행 명령의 `samples.csv`, 서비스 기록의 관절 값): 목표, 위치, 속도, 부하, 온도, 전압,
/// 전류, 상태, 토크 스위치, 노린 자리. goal은 서보에서 읽은 목표(지난 박자에 쓴 것, 처짐 보정 포함)이고, target은
/// 이 박자에 실행 루프가 노린 자리(처짐 보정을 뺀 목표, [`crate::runloop::RunLoop::intended`])다: 처짐과 뒤처짐은
/// target으로 잰다 (0042)
pub const SERVO_FIELDS: [&str; 10] = [
    "goal",
    "position",
    "speed",
    "load",
    "temperature",
    "voltage",
    "current",
    "status",
    "torque",
    "target",
];

/// 서보 하나의 기록 값 ([`SERVO_FIELDS`] 순서). 노린 자리를 모르면 서보에서 읽은 목표를 쓴다.
pub fn servo_values(state: &Snapshot, target: Option<i32>) -> [i32; SERVO_FIELDS.len()] {
    [
        state.goal_position,
        state.position,
        state.speed,
        state.load,
        state.temperature,
        state.voltage,
        state.current,
        i32::from(state.status.0),
        state.torque_enable,
        target.unwrap_or(state.goal_position),
    ]
}

/// 기록의 실행 루프 상태: 0 붙잡기, 1 궤적, 2 정지, 3 조그, 4 멈춤, 5 토크를 끄고 식히기, 9 고장
/// (`tools/run_metrics.py`가 읽는다).
pub fn mode_code(mode: &Mode) -> i32 {
    match mode {
        Mode::Holding => 0,
        Mode::Moving => 1,
        Mode::Stopping => 2,
        Mode::Jogging => 3,
        Mode::Paused => 4,
        Mode::Cooling => 5,
        Mode::Fault(_) => 9,
    }
}

/// 이 컴퓨터의 이름 (소문자, 폴더 이름에 쓸 수 있는 글자만).
pub fn hostname() -> String {
    let name = fs::read_to_string("/proc/sys/kernel/hostname")
        .ok()
        .map(|text| text.trim().to_owned())
        .or_else(|| std::env::var("COMPUTERNAME").ok())
        .or_else(|| std::env::var("HOSTNAME").ok())
        .unwrap_or_else(|| "host".to_owned());
    name.to_lowercase()
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || "_.-".contains(c) {
                c
            } else {
                '_'
            }
        })
        .collect()
}

/// 기록 폴더를 새로 만든다. 같은 이름이 있으면 뒤에 -2, -3을 붙인다.
pub fn new_record_dir(
    root: &Path,
    kind: &str,
    command: &str,
    started: &DateTime<Local>,
) -> Result<PathBuf, String> {
    new_record_dir_marked(root, kind, command, started, None)
}

/// 기록 폴더를 새로 만든다: `<날짜시각>_<명령>-<컴퓨터>`. `mark`가 있으면 날짜시각 바로 뒤에 붙인다
/// (`<날짜시각>-<표시>_<명령>-<컴퓨터>`: 그 날짜시각을 믿지 못한다는 표시, 서비스는 시계가 맞기 전에 열면
/// `unsynced`를 단다). 같은 이름이 있으면 뒤에 -2, -3을 붙인다.
pub fn new_record_dir_marked(
    root: &Path,
    kind: &str,
    command: &str,
    started: &DateTime<Local>,
    mark: Option<&str>,
) -> Result<PathBuf, String> {
    let time = started.format("%Y-%m-%d_%H%M%S");
    let base = match mark {
        Some(mark) => format!("{time}-{mark}_{command}-{}", hostname()),
        None => format!("{time}_{command}-{}", hostname()),
    };
    let parent = root.join(kind);
    let mut path = parent.join(&base);
    let mut n = 1;
    while path.exists() {
        n += 1;
        path = parent.join(format!("{base}-{n}"));
    }
    fs::create_dir_all(&path).map_err(|e| format!("{}를 만들지 못했다: {e}", path.display()))?;
    Ok(path)
}

/// 기록에 남길 시각 (세계 시각, 사진·영상 시각과 맞춘다).
pub fn time_text(time: &DateTime<Local>) -> String {
    time.to_rfc3339_opts(SecondsFormat::Secs, false)
}

/// 어디서 어떤 코드로 돌렸나. 기록만 보고 다른 PC에서 분석할 수 있게 남긴다 (0022).
pub fn run_info(port: &str, baud: u32) -> Value {
    let uncommitted = match env!("HORIBOT_UNCOMMITTED") {
        "true" => json!(true),
        "false" => json!(false),
        _ => Value::Null,
    };
    json!({
        "host": hostname(),
        "system": format!("{}-{}", std::env::consts::OS, std::env::consts::ARCH),
        "program": format!("horibot-controller {}", env!("CARGO_PKG_VERSION")),
        "commit": env!("HORIBOT_COMMIT"),
        "uncommitted_changes": uncommitted,
        "port": port,
        "baud": baud,
    })
}

/// 바이트를 빈칸으로 띄운 16진수로 (덤프, 깨진 응답).
pub fn hex_bytes(bytes: &[u8]) -> String {
    let hex: Vec<String> = bytes.iter().map(|byte| format!("{byte:02x}")).collect();
    hex.join(" ")
}

/// 서보마다 통신 성적: ID → 성공, 응답 없음, 깨진 응답, 끝날 때의 잇단 실패 (통신 시간 기록과 실행 기록).
pub fn link_stats_json(stats: &BTreeMap<u8, LinkStats>) -> Value {
    let stats: Map<String, Value> = stats
        .iter()
        .map(|(id, s)| {
            let stat = json!({
                "ok": s.ok,
                "no_reply": s.no_reply,
                "bad_reply": s.bad_reply,
                "consecutive_failures": s.consecutive_failures,
            });
            (id.to_string(), stat)
        })
        .collect();
    Value::Object(stats)
}

/// 최근의 깨진 응답: 받은 때 [유닉스 s], 주고받은 것, 기다린 바이트 수, 받은 바이트(16진수).
pub fn garbled_json(garbled: &[Garbled]) -> Value {
    garbled
        .iter()
        .map(|g| {
            json!({
                "at_unix_s": g.at_unix_s,
                "what": g.what,
                "expected": g.expected,
                "received": g.bytes.len(),
                "bytes": hex_bytes(&g.bytes),
            })
        })
        .collect()
}

/// 깨진 응답 하나를 한 줄로 (서비스 기록의 글).
pub fn garbled_text(g: &Garbled) -> String {
    format!(
        "서보 응답이 깨졌다: {}, {}/{}바이트 받음: {}",
        g.what,
        g.bytes.len(),
        g.expected,
        hex_bytes(&g.bytes)
    )
}

/// 통신이 실패한 서보만 한 줄로 ("서보 2 깨짐 1, 서보 5 답 없음 2"). 실패가 없으면 없다.
pub fn link_failures_text(stats: &BTreeMap<u8, LinkStats>) -> Option<String> {
    let parts: Vec<String> = stats
        .iter()
        .filter(|(_, s)| s.ok > 0 && s.no_reply + s.bad_reply > 0)
        .map(|(id, s)| {
            let mut kinds = Vec::new();
            if s.bad_reply > 0 {
                kinds.push(format!("깨짐 {}", s.bad_reply));
            }
            if s.no_reply > 0 {
                kinds.push(format!("답 없음 {}", s.no_reply));
            }
            format!("서보 {id} {}", kinds.join(" "))
        })
        .collect();
    (!parts.is_empty()).then(|| parts.join(", "))
}

/// 답한 적 있는 서보마다 통신 성적을 한 줄로 ("서보 1 성공 1200 깨짐 0 답 없음 0, ...").
pub fn link_stats_text(stats: &BTreeMap<u8, LinkStats>) -> String {
    let parts: Vec<String> = stats
        .iter()
        .filter(|(_, s)| s.ok > 0)
        .map(|(id, s)| {
            format!(
                "서보 {id} 성공 {} 깨짐 {} 답 없음 {}",
                s.ok, s.bad_reply, s.no_reply
            )
        })
        .collect();
    parts.join(", ")
}

/// 서보 하나의 덤프: memory는 16진수, values는 레지스터 이름 → 값 (Python 덤프 기록과 같은 꼴).
pub fn dump_json(memory: &[u8]) -> Value {
    let hex: Vec<String> = memory.iter().map(|byte| format!("{byte:02x}")).collect();
    let values: Map<String, Value> = reg::ALL
        .iter()
        .filter_map(|&register| {
            value_in(memory, register).map(|v| (register.name.to_owned(), json!(v)))
        })
        .collect();
    let mut dump = json!({ "memory": hex.join(" "), "values": values });
    if let Some(model) = value_in(memory, reg::MODEL).and_then(|model| u16::try_from(model).ok()) {
        dump["model"] = json!(model);
        dump["model_name"] = json!(model_name(model));
    }
    dump
}

/// 실행 중에 이어 쓰는 기록 둘: `samples.csv`(시각, 단계, 서보 값)와 `events.csv`(시각, 단계, 알림).
/// [`Log::create`]는 줄마다 바로 내보내서, 중간에 끊겨도 앞부분이 남는다 (0024의 기록 형식). 실행 루프의
/// 기록은 [`Log::create_batched`]로 열어 기록 스레드가 1초쯤마다 [`Log::sync`]로 디스크에 확정한다 (0026의 5, 7).
pub struct Log {
    samples: BufWriter<File>,
    events: BufWriter<File>,
    /// 줄마다 내보내나
    flush_each: bool,
}

impl Log {
    /// 기록 폴더에 두 파일을 만들고 머리줄을 쓴다. `columns`는 samples.csv의 값 칸 이름이다.
    pub fn create(folder: &Path, columns: &[&str]) -> Result<Self, String> {
        Self::open(folder, columns, true)
    }

    /// 줄마다 내보내지 않는 기록: [`Log::sync`]를 부를 때 내보내고 디스크에 확정한다.
    pub fn create_batched(folder: &Path, columns: &[&str]) -> Result<Self, String> {
        let mut log = Self::open(folder, columns, false)?;
        log.sync()?;
        Ok(log)
    }

    fn open(folder: &Path, columns: &[&str], flush_each: bool) -> Result<Self, String> {
        let open = |name: &str| {
            let path = folder.join(name);
            File::create(&path)
                .map(BufWriter::new)
                .map_err(|e| format!("{}를 만들지 못했다: {e}", path.display()))
        };
        let mut log = Self {
            samples: open("samples.csv")?,
            events: open("events.csv")?,
            flush_each,
        };
        let header = format!("t_s,step,{}", columns.join(","));
        write_line(&mut log.samples, &header, flush_each)?;
        write_line(&mut log.events, "t_s,step,text", flush_each)?;
        Ok(log)
    }

    pub fn sample(&mut self, t: f64, step: &str, values: &[i32]) -> Result<(), String> {
        let values: Vec<String> = values.iter().map(i32::to_string).collect();
        write_line(
            &mut self.samples,
            &format!("{t:.3},{},{}", csv_text(step), values.join(",")),
            self.flush_each,
        )
    }

    pub fn event(&mut self, t: f64, step: &str, text: &str) -> Result<(), String> {
        write_line(
            &mut self.events,
            &format!("{t:.3},{},{}", csv_text(step), csv_text(text)),
            self.flush_each,
        )
    }

    /// 쌓인 줄을 내보내고 디스크에 확정한다 (전원이 끊겨도 여기까지는 남는다).
    pub fn sync(&mut self) -> Result<(), String> {
        for writer in [&mut self.samples, &mut self.events] {
            writer
                .flush()
                .and_then(|()| writer.get_ref().sync_data())
                .map_err(|e| format!("기록을 디스크에 확정하지 못했다: {e}"))?;
        }
        Ok(())
    }
}

fn write_line(writer: &mut BufWriter<File>, line: &str, flush: bool) -> Result<(), String> {
    writeln!(writer, "{line}")
        .and_then(|()| if flush { writer.flush() } else { Ok(()) })
        .map_err(|e| format!("기록을 쓰지 못했다: {e}"))
}

/// CSV 칸 하나: 쉼표, 따옴표, 줄바꿈이 있으면 따옴표로 감싼다.
fn csv_text(text: &str) -> String {
    if text.contains([',', '"', '\n']) {
        format!("\"{}\"", text.replace('"', "\"\""))
    } else {
        text.to_owned()
    }
}

/// JSON을 임시 파일에 쓰고 이름을 바꾼다. 중간에 끊겨도 반쯤 쓴 파일이 남지 않는다.
pub fn write_json(path: &Path, value: &Value) -> Result<(), String> {
    let text = serde_json::to_string_pretty(value).map_err(|e| e.to_string())? + "\n";
    let temporary = path.with_extension("json.tmp");
    fs::write(&temporary, text)
        .and_then(|()| fs::rename(&temporary, path))
        .map_err(|e| format!("{}를 쓰지 못했다: {e}", path.display()))
}

#[cfg(test)]
mod tests {
    use horibot_servo::feetech::fake::FakeServo;

    use super::*;

    #[test]
    fn dump_json_matches_the_python_record_shape() {
        let memory = FakeServo::with(3, 2825, 3093).read(0, reg::MEMORY_SIZE as u8);
        let dump = dump_json(&memory);
        assert_eq!(dump["values"]["present_position"], json!(3093));
        assert_eq!(dump["model"], json!(2825));
        assert_eq!(dump["model_name"], json!("STS3250"));
        let hex = dump["memory"].as_str().unwrap();
        assert_eq!(hex.split(' ').count(), reg::MEMORY_SIZE);
        assert!(hex.starts_with("03 0a 00 09 0b 03"), "{hex}"); // 펌웨어 3.10, 모델 2825, ID 3
    }

    #[test]
    fn record_dirs_do_not_collide() {
        let root = std::env::temp_dir().join(format!("horibot-record-test-{}", std::process::id()));
        let started = Local::now();
        let first = new_record_dir(&root, "servo", "apply", &started).unwrap();
        let second = new_record_dir(&root, "servo", "apply", &started).unwrap();
        assert_ne!(first, second);
        assert!(
            second
                .file_name()
                .unwrap()
                .to_string_lossy()
                .ends_with("-2")
        );
        let path = first.join("meta.json");
        write_json(&path, &json!({ "a": 1 })).unwrap();
        assert_eq!(fs::read_to_string(&path).unwrap(), "{\n  \"a\": 1\n}\n");
        // 믿지 못하는 날짜시각에는 그 바로 뒤에 표시를 단다
        let marked =
            new_record_dir_marked(&root, "controller", "serve", &started, Some("unsynced"))
                .unwrap();
        let name = marked.file_name().unwrap().to_string_lossy().into_owned();
        let time = started.format("%Y-%m-%d_%H%M%S").to_string();
        assert_eq!(
            name,
            format!("{time}-unsynced_serve-{}", hostname()),
            "날짜시각은 맨 앞 그대로다"
        );
        fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn log_writes_csv_lines_as_it_goes() {
        let root = std::env::temp_dir().join(format!("horibot-log-test-{}", std::process::id()));
        fs::create_dir_all(&root).unwrap();
        let mut log = Log::create(&root, &["present_position", "status"]).unwrap();
        log.sample(0.0204, "boundary", &[3900, 0]).unwrap();
        log.event(1.5, "boundary", "경계를 넘었다, \"한 바퀴\"")
            .unwrap();
        let samples = fs::read_to_string(root.join("samples.csv")).unwrap();
        assert_eq!(
            samples,
            "t_s,step,present_position,status\n0.020,boundary,3900,0\n"
        );
        let events = fs::read_to_string(root.join("events.csv")).unwrap();
        assert_eq!(
            events,
            "t_s,step,text\n1.500,boundary,\"경계를 넘었다, \"\"한 바퀴\"\"\"\n"
        );
        fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn a_batched_log_writes_when_synced() {
        let root =
            std::env::temp_dir().join(format!("horibot-batched-test-{}", std::process::id()));
        fs::create_dir_all(&root).unwrap();
        let mut log = Log::create_batched(&root, &["position"]).unwrap();
        log.sample(0.5, "hold", &[2048]).unwrap();
        log.event(0.5, "hold", "버틴다").unwrap();
        // 확정하기 전에는 머리줄만 있다
        let samples = || fs::read_to_string(root.join("samples.csv")).unwrap();
        assert_eq!(samples(), "t_s,step,position\n");
        log.sync().unwrap();
        assert_eq!(samples(), "t_s,step,position\n0.500,hold,2048\n");
        let events = fs::read_to_string(root.join("events.csv")).unwrap();
        assert_eq!(events, "t_s,step,text\n0.500,hold,버틴다\n");
        drop(log);
        fs::remove_dir_all(&root).unwrap();
    }
}
