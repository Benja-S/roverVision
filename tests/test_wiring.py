"""tests/test_wiring.py - tools/wiring.py against the fake board (no hardware)."""
import time

import pytest

from rover.link_fake import FakeBoard
from tools.wiring import Conn, flip_all, from_answers, identify, show, swap_sides

CUR = {"lf": "a1", "lb": "a2", "rf": "b1", "rb": "b2"}


def test_flip_and_swap_are_their_own_inverse():
    assert flip_all(CUR) == {"lf": "a2", "lb": "a1", "rf": "b2", "rb": "b1"}
    assert swap_sides(CUR) == {"lf": "b1", "lb": "b2", "rf": "a1", "rb": "a2"}
    assert flip_all(flip_all(CUR)) == CUR and swap_sides(swap_sides(CUR)) == CUR


def test_from_answers_needs_four_different_roles():
    assert from_answers({"a1": "rb", "a2": "lf", "b1": "lb", "b2": "rf"}) == {"rb": "a1", "lf": "a2", "lb": "b1", "rf": "b2"}
    assert from_answers({"a1": "lf", "a2": "lf", "b1": "lb", "b2": "rf"}) is None


def rig():
    board = FakeBoard(time.time)
    board.mute = False
    conn = Conn(board, board)
    board.connect()
    return board, conn


def test_show_reads_stored_wiring():
    board, conn = rig()
    assert show(conn) == CUR


def test_identify_stores_the_observed_wiring():
    board, conn = rig()
    seen = iter(["", "rb", "", "lf", "", "lb", "", "rf"])           # Enter / answer, for a1 a2 b1 b2
    identify(conn, input_fn=lambda prompt: next(seen), ms=100)
    assert board.pin_log == ["a1", "a2", "b1", "b2"]
    assert board.wiring == {"lf": "a2", "lb": "b1", "rf": "b2", "rb": "a1"}


def test_identify_stores_nothing_when_a_pin_moves_nothing():
    board, conn = rig()
    seen = iter(["", "lf", "", "n"])
    with pytest.raises(SystemExit):
        identify(conn, input_fn=lambda prompt: next(seen), ms=100)
    assert board.wiring == CUR


def test_board_rejects_bad_wiring():
    board, conn = rig()
    r = conn.ask("wiring", lf="a1", lb="a1", rf="b1", rb="b2")
    assert r["ok"] is False and board.wiring == CUR


def test_identify_works_when_board_is_armed_and_heartbeat_went_stale():
    """Real case: the board was armed by an earlier program, then the user took a while to press Enter."""
    board, conn = rig()
    board.armed, board.last_hb = True, time.time() - 5
    seen = iter(["", "rb", "", "lf", "", "lb", "", "rf"])
    identify(conn, input_fn=lambda prompt: next(seen), ms=100)
    assert board.wiring == {"lf": "a2", "lb": "b1", "rf": "b2", "rb": "a1"}
