"""부품표 문서가 구매 데이터와 맞는지 본다 (docs/decisions/0006)."""

from __future__ import annotations

import datetime as dt

import pytest
from pydantic import ValidationError

from horibot_design import bom


def test_bom_document_matches_the_purchase_data() -> None:
    # 데이터를 고치고 문서를 다시 만들지 않으면 실패한다: uv run python -m horibot_design.bom
    expected = bom.render(bom.load_purchases())
    assert bom.BOM_FILE.read_text(encoding="utf-8") == expected


def test_every_item_says_why_it_is_needed() -> None:
    for item in bom.load_purchases().item:
        assert item.why.strip(), item.name


def test_an_item_to_buy_has_a_link_or_search_words_and_a_time() -> None:
    with pytest.raises(ValidationError, match="검색어"):
        bom.Item(name="나사", qty=1, stage=3, why="체결", when="stage")
    with pytest.raises(ValidationError, match="since"):
        bom.Item(name="저울", qty=1, stage=0, why="무게", when="now", search="저울")
    with pytest.raises(ValidationError, match="when"):
        bom.Item(name="저울", qty=1, stage=0, why="무게", search="저울")
    # 주문한 것은 언제 살지와 링크가 없어도 된다
    bom.Item(name="서보", qty=1, stage=2, why="어깨", ordered=dt.date(2026, 11, 7))


def test_an_item_bought_when_money_allows_is_listed_outside_the_budget() -> None:
    disk = bom.Item(
        name="외장하드",
        qty=1,
        stage=6,
        why="둘째 사본",
        when="later",
        search="외장하드 2TB",
        unit_price_krw=175000,
        priced="2026-12-27",
    )
    text = bom.render(bom.Purchases(item=[disk]))
    head = text.partition("## 지금 주문할 것")[0]
    assert "| **0개** (0원) | 0개 | 1개 |" in head
    assert "### 여유가 생기면" in text
    assert "| 외장하드 | 1 | 6 실물과 시뮬레이션 연동 | 175,000원 (2026-12-27) |" in text
    # 이 예산(0004)에 넣을지 정하지 않은 품목이라 합에 넣지 않는다
    assert "| 나중에 살 것 | - |" in text
    assert "| **합** | **0원** |" in text


def test_received_items_stay_in_the_budget() -> None:
    got = bom.Item(
        name="서보",
        qty=1,
        stage=2,
        why="어깨",
        ordered=dt.date(2026, 11, 7),
        received=dt.date(2026, 11, 14),
        unit_price_krw=155960,
    )
    text = bom.render(bom.Purchases(item=[got]))
    assert "## 배송 중" not in text
    assert "| 받은 것 | 155,960원 |" in text
    assert "| **합** | **155,960원** |" in text
    assert "144,040원 남는다" in text
    assert "| 서보 | 1 | 2026-11-14 |" in text


def test_the_same_item_received_twice_is_one_row() -> None:
    first = bom.Item(
        name="베어링",
        qty=2,
        stage=3,
        why="J1",
        ordered=dt.date(2026, 11, 8),
        received=dt.date(2026, 11, 10),
        vendor="미스미",
        unit_price_krw=10340,
    )
    second = first.model_copy(
        update={"qty": 4, "ordered": dt.date(2026, 11, 12), "received": dt.date(2026, 11, 14)}
    )
    text = bom.render(bom.Purchases(item=[second, first]))
    assert "| 베어링 | 6 | 2026-11-10 2개, 2026-11-14 4개 | 미스미 | 62,040원 |" in text
    assert text.count("| 베어링 |") == 1
    assert "| 받은 것 | 62,040원 |" in text


def test_an_empty_buy_now_list_says_so() -> None:
    sent = bom.Item(name="서보", qty=1, stage=2, why="어깨", ordered=dt.date(2026, 11, 7))
    head = bom.render(bom.Purchases(item=[sent])).partition("## 배송 중")[0]
    assert "지금 주문할 것이 없다." in head
    assert "사는 곳별" not in head


def test_ordered_items_leave_the_buy_now_list() -> None:
    now = bom.Item(
        name="저울",
        qty=1,
        stage=0,
        why="무게",
        when="now",
        since=dt.date(2026, 11, 8),
        search="저울",
    )
    sent = now.model_copy(update={"ordered": dt.date(2026, 11, 9)})
    text = bom.render(bom.Purchases(item=[sent]))
    head, _, rest = text.partition("## 배송 중")
    assert "| 저울 |" not in head
    assert "| 저울 | 1 | 2026-11-09 |" in rest
