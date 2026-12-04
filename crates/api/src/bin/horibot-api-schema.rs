//! 정의 파일(JSON Schema)을 표준 출력에 쓴다. 파일은 `uv run tools/api_types.py`가 쓴다 (Python 타입도 같이 뽑는다).
//!
//!     horibot-api-schema          컨트롤러 API (schema/horibot-api.json)
//!     horibot-api-schema --bus    버스 (schema/horibot-bus.json, 0050)

fn main() {
    let bus = std::env::args().skip(1).any(|arg| arg == "--bus");
    let schema = if bus {
        horibot_api::bus_schema()
    } else {
        horibot_api::schema()
    };
    let text = serde_json::to_string_pretty(&schema).expect("JSON으로 쓴다");
    println!("{text}");
}
