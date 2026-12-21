"""rover/bus.py - tiny thread-safe pub/sub.
    bus.publish("ranges", Ranges(...))      # any thread
    bus.subscribe("ranges", callback)       # callback(obj) runs in the publisher's thread: keep it fast
    bus.latest("ranges")                    # last published object or None
Callbacks that raise are logged and never stop other subscribers or the publisher."""
import logging
import threading
from collections import defaultdict
from .contracts import TOPICS

log = logging.getLogger("rover.bus")

class Bus:
    def __init__(self):
        self._lock = threading.Lock()
        self._subs = defaultdict(list)
        self._latest = {}

    def _check(self, topic):
        if topic not in TOPICS:
            raise KeyError(f"unknown topic {topic!r}; add it to contracts.TOPICS first")

    def subscribe(self, topic, callback):
        """Returns a function that removes this subscription."""
        self._check(topic)
        with self._lock:
            self._subs[topic].append(callback)
        def unsubscribe():
            with self._lock:
                if callback in self._subs[topic]:
                    self._subs[topic].remove(callback)
        return unsubscribe

    def publish(self, topic, obj):
        self._check(topic)
        with self._lock:
            self._latest[topic] = obj
            callbacks = list(self._subs[topic])
        for cb in callbacks:
            try:
                cb(obj)
            except Exception:
                log.exception("subscriber for %r failed", topic)

    def latest(self, topic):
        self._check(topic)
        with self._lock:
            return self._latest.get(topic)

bus = Bus()   # shared instance used by all modules
