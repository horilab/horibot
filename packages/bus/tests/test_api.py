"""Python 타입(horibot_bus.api)이 정의 파일에서 뽑은 것과 같은지, 예 메시지를 읽고 다시 써도 같은지 본다.

틀린 예(bad_*)는 읽기가 실패해야 한다. Rust 쪽은 crates/api/tests/schema.rs가 같은 예로 본다.
"""

import json
from pathlib import Path

import pytest
from pydantic import TypeAdapter, ValidationError
from tools import api_types

from horibot_bus import api

EXAMPLES = sorted((api_types.ROOT / "schema" / "examples").glob("*.json"))
GOOD = [path for path in EXAMPLES if not path.name.startswith("bad_")]
BAD = [path for path in EXAMPLES if path.name.startswith("bad_")]
MESSAGE = TypeAdapter(api.Message)


def _name(path: Path) -> str:
    return path.stem


def test_python_types_match_schema() -> None:
    expected = api_types.python_types(api_types.SCHEMA.read_text(encoding="utf-8"))
    assert api_types.PYTHON.read_text(encoding="utf-8") == expected, (
        "horibot_bus/api.py가 정의 파일에서 뽑은 것과 다르다. `uv run tools/api_types.py`로 다시 만든다"
    )


def test_version_matches_schema() -> None:
    schema = json.loads(api_types.SCHEMA.read_text(encoding="utf-8"))
    assert api.API_VERSION == schema["x-api-version"]


def test_examples_exist() -> None:
    assert len(GOOD) > 10 and len(BAD) > 5


@pytest.mark.parametrize("path", GOOD, ids=_name)
def test_good_example_round_trips(path: Path) -> None:
    text = path.read_text(encoding="utf-8")
    message = MESSAGE.validate_json(text)
    assert MESSAGE.dump_python(message, mode="json", exclude_none=True) == json.loads(text)


@pytest.mark.parametrize("path", BAD, ids=_name)
def test_bad_example_is_rejected(path: Path) -> None:
    with pytest.raises(ValidationError):
        MESSAGE.validate_json(path.read_text(encoding="utf-8"))
