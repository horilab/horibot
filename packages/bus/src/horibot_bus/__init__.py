"""버스 패키지 (docs/decisions/0046-software-foundation.md): 응용이 horibot과 말할 때 쓰는 것.

- `horibot_bus.api`: 컨트롤러 API(WSS)의 메시지 타입. crates/api(Rust)에서 뽑은 파일이라 고치지 않는다
  (`uv run tools/api_types.py`로 다시 만든다). 봉투는 타입 별칭이라 `pydantic.TypeAdapter`로 읽고 쓴다.
- `horibot_bus.bus`: 버스(Zenoh)의 메시지 타입과 키 표, 임대 시간, 정의 지문 (docs/decisions/0050). 같은 식으로
  뽑은 파일이다.
- 로봇과 말할 때 지킬 절차(조종권 임대 신호, 묻고 답 기다리기, 뜰 때 판 맞추기)는 로봇 모듈을 만들 때 더한다
  (0050의 만드는 순서 5).
"""
