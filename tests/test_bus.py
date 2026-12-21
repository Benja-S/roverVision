import pytest
from rover.bus import Bus

def test_publish_latest_and_subscribe():
    b, got = Bus(), []
    unsub = b.subscribe("mode", got.append)
    assert b.latest("mode") is None
    b.publish("mode", "manual"); b.publish("mode", "auto")
    assert got == ["manual", "auto"] and b.latest("mode") == "auto"
    unsub(); b.publish("mode", "estop")
    assert got == ["manual", "auto"]

def test_bad_subscriber_does_not_break_others():
    b, got = Bus(), []
    b.subscribe("mode", lambda o: 1 / 0)
    b.subscribe("mode", got.append)
    b.publish("mode", "x")
    assert got == ["x"]

def test_unknown_topic():
    with pytest.raises(KeyError):
        Bus().publish("nope", 1)
