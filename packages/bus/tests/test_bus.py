"""버스 Python 타입(horibot_bus.bus)이 버스 정의 파일에서 뽑은 것과 같은지, 예 메시지를 읽고 다시 써도 같은지 본다.

틀린 예(bad_*)는 읽기가 실패해야 한다. Rust 쪽은 crates/api/tests/schema.rs가 같은 예로 본다 (docs/decisions/0050).
"""

import json
from pathlib import Path

import pytest
from pydantic import TypeAdapter, ValidationError
from tools import api_types

from horibot_bus import bus

EXAMPLES = sorted((api_types.ROOT / "schema" / "examples" / "bus").glob("*.json"))
GOOD = [path for path in EXAMPLES if not path.name.startswith("bad_")]
BAD = [path for path in EXAMPLES if path.name.startswith("bad_")]
MESSAGE = TypeAdapter(bus.BusMessage)


def _name(path: Path) -> str:
    return path.stem


def test_bus_types_match_schema() -> None:
    expected = api_types.python_types(api_types.BUS_SCHEMA.read_text(encoding="utf-8"), bus=True)
    assert api_types.BUS_PYTHON.read_text(encoding="utf-8") == expected, (
        "horibot_bus/bus.py가 버스 정의 파일에서 뽑은 것과 다르다. `uv run tools/api_types.py`로 다시 만든다"
    )


def test_constants_match_schema() -> None:
    text = api_types.BUS_SCHEMA.read_text(encoding="utf-8")
    schema = json.loads(text)
    assert bus.API_VERSION == schema["x-api-version"]
    assert bus.KEYS == schema["x-bus-keys"]
    assert bus.LEASE_PERIOD_MS == schema["x-lease-period-ms"]
    assert bus.LEASE_TIMEOUT_MS == schema["x-lease-timeout-ms"]
    assert bus.CLOCK_PERIOD_MS == schema["x-clock-period-ms"]
    assert bus.SAME_POSE_DEG == schema["x-same-pose-deg"]
    assert bus.TABLE_FIX_MAX_TILT_DEG == schema["x-table-fix-max-tilt-deg"]
    assert bus.TABLE_FIX_MAX_DZ_MM == schema["x-table-fix-max-dz-mm"]
    # 로봇 모듈은 정의 파일의 글을 그대로 해시해 로봇 정보에 싣는다: 줄바꿈이 바뀌면 지문이 어긋난다
    assert bus.SCHEMA_HASH == api_types.schema_hash(text)


def test_examples_exist() -> None:
    assert len(GOOD) > 30 and len(BAD) >= 5


@pytest.mark.parametrize("path", GOOD, ids=_name)
def test_good_example_round_trips(path: Path) -> None:
    text = path.read_text(encoding="utf-8")
    message = MESSAGE.validate_json(text)
    # 보내는 꼴(`Robot`이 별칭으로 덤프한다): `from`은 Python 이름이 `from_`이다
    dumped = MESSAGE.dump_python(message, mode="json", exclude_none=True, by_alias=True)
    assert dumped == json.loads(text)


@pytest.mark.parametrize("path", BAD, ids=_name)
def test_bad_example_is_rejected(path: Path) -> None:
    with pytest.raises(ValidationError):
        MESSAGE.validate_json(path.read_text(encoding="utf-8"))
