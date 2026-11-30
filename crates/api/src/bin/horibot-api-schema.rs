//! 정의 파일(JSON Schema)을 표준 출력에 쓴다. 파일은 `uv run tools/api_types.py`가 쓴다 (Python 타입도 같이 뽑는다).

fn main() {
    let text = serde_json::to_string_pretty(&horibot_api::schema()).expect("JSON으로 쓴다");
    println!("{text}");
}
