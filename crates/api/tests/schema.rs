//! 정의 파일이 Rust 타입과 같은지, 예 메시지(`schema/examples/`)를 읽고 다시 써도 같은지 본다. 틀린 예(`bad_*`)는
//! 읽기가 실패해야 한다. Python 쪽은 `packages/bus/tests/test_api.py`가 같은 예로 본다. 버스 메시지(0050)는
//! `schema/horibot-bus.json`과 `schema/examples/bus/`이고, Python 쪽은 `packages/bus/tests/test_bus.py`다.

use std::fs;
use std::path::{Path, PathBuf};

use horibot_api::Message;
use horibot_api::bus::{BusMessage, keys};
use serde_json::Value;

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// 예 메시지: (이름, 글)
fn examples() -> Vec<(String, String)> {
    examples_in("schema/examples")
}

/// 한 폴더의 예 메시지: (이름, 글). 아래 폴더는 보지 않는다
fn examples_in(relative: &str) -> Vec<(String, String)> {
    let folder = repo().join(relative);
    let mut found: Vec<(String, String)> = fs::read_dir(&folder)
        .unwrap_or_else(|e| panic!("{}: {e}", folder.display()))
        .map(|entry| entry.expect("폴더 읽기").path())
        .filter(|path| path.extension().is_some_and(|e| e == "json"))
        .map(|path| {
            let name = path
                .file_name()
                .expect("파일 이름")
                .to_string_lossy()
                .into_owned();
            let text = fs::read_to_string(&path).expect("예 읽기");
            (name, text)
        })
        .collect();
    found.sort();
    assert!(found.len() > 10, "예가 너무 적다: {}개", found.len());
    found
}

/// 숫자를 값으로 견주게 모두 f64로 (TypeScript는 -90.0을 -90으로 쓴다)
fn numbers_as_f64(value: Value) -> Value {
    match value {
        Value::Number(n) => Value::from(n.as_f64().expect("숫자")),
        Value::Array(items) => Value::Array(items.into_iter().map(numbers_as_f64).collect()),
        Value::Object(map) => Value::Object(
            map.into_iter()
                .map(|(key, item)| (key, numbers_as_f64(item)))
                .collect(),
        ),
        other => other,
    }
}

#[test]
fn schema_file_matches_rust_types() {
    let path = repo().join("schema/horibot-api.json");
    let text = fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let committed: Value = serde_json::from_str(&text).expect("정의 파일은 JSON이다");
    assert!(
        committed == horibot_api::schema(),
        "정의 파일이 crates/api의 타입과 다르다. `uv run tools/api_types.py`로 다시 만든다"
    );
}

#[test]
fn good_examples_round_trip() {
    for (name, text) in examples()
        .into_iter()
        .filter(|(n, _)| !n.starts_with("bad_"))
    {
        let message: Message =
            serde_json::from_str(&text).unwrap_or_else(|e| panic!("{name}: 읽지 못했다: {e}"));
        let back = numbers_as_f64(serde_json::to_value(&message).expect("다시 쓰기"));
        let original = numbers_as_f64(serde_json::from_str(&text).expect("JSON"));
        assert_eq!(back, original, "{name}: 다시 쓴 것이 다르다");
    }
}

#[test]
fn bad_examples_are_rejected() {
    for (name, text) in examples()
        .into_iter()
        .filter(|(n, _)| n.starts_with("bad_"))
    {
        let read = serde_json::from_str::<Message>(&text);
        assert!(read.is_err(), "{name}: 읽혔다 (막아야 한다): {read:?}");
    }
}

/// 앞자리가 0인 동안은 판이 다 같아야 같이 쓴다 (뒷자리를 올리며 바꾼다, 0046의 9).
#[test]
fn versions_must_match_while_major_is_zero() {
    use horibot_api::compatible;
    assert!(compatible("0.2", "0.2"));
    assert!(!compatible("0.1", "0.2"));
    assert!(compatible("1.2", "1.5"));
    assert!(!compatible("1.2", "2.2"));
    assert!(!compatible("2", "2.0"));
    assert!(!compatible("x.1", "0.1"));
}

#[test]
fn version_is_in_schema() {
    assert_eq!(
        horibot_api::schema()["x-api-version"],
        Value::from(horibot_api::API_VERSION)
    );
}

#[test]
fn bus_schema_file_matches_rust_types() {
    let path = repo().join("schema/horibot-bus.json");
    let text = fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let committed: Value = serde_json::from_str(&text).expect("정의 파일은 JSON이다");
    assert!(
        committed == horibot_api::bus_schema(),
        "버스 정의 파일이 crates/api의 타입과 다르다. `uv run tools/api_types.py`로 다시 만든다"
    );
}

#[test]
fn good_bus_examples_round_trip() {
    let found = examples_in("schema/examples/bus");
    for (name, text) in found.into_iter().filter(|(n, _)| !n.starts_with("bad_")) {
        let message: BusMessage =
            serde_json::from_str(&text).unwrap_or_else(|e| panic!("{name}: 읽지 못했다: {e}"));
        let back = numbers_as_f64(serde_json::to_value(&message).expect("다시 쓰기"));
        let original = numbers_as_f64(serde_json::from_str(&text).expect("JSON"));
        assert_eq!(back, original, "{name}: 다시 쓴 것이 다르다");
    }
}

#[test]
fn bad_bus_examples_are_rejected() {
    let found = examples_in("schema/examples/bus");
    let bad: Vec<_> = found
        .into_iter()
        .filter(|(n, _)| n.starts_with("bad_"))
        .collect();
    assert!(bad.len() >= 5, "틀린 예가 너무 적다: {}개", bad.len());
    for (name, text) in bad {
        let read = serde_json::from_str::<BusMessage>(&text);
        assert!(read.is_err(), "{name}: 읽혔다 (막아야 한다): {read:?}");
    }
}

/// 버스 정의 파일에 판, 키 표, 시간 값이 실린다 (Python 쪽이 같은 값을 쓴다).
#[test]
fn bus_schema_carries_version_keys_and_timing() {
    let schema = horibot_api::bus_schema();
    assert_eq!(
        schema["x-api-version"],
        Value::from(horibot_api::API_VERSION)
    );
    for (name, pattern) in keys::ALL {
        assert_eq!(schema["x-bus-keys"][name], Value::from(pattern), "{name}");
    }
    assert_eq!(
        keys::for_robot(keys::STATE, "horibot"),
        "robot/horibot/state"
    );
}
