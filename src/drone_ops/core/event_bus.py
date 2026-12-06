"""ROS-inspired typed in-process Publish/Subscribe EventBus for decoupled telemetry & alerts."""

from __future__ import annotations

import copy
import threading
import uuid
from collections import defaultdict
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from drone_ops.models import utc_now_iso

CORE_TOPICS: tuple[str, ...] = (
    "telemetry.frame",
    "mission.state",
    "safety.estop",
    "perception.recovery",
    "audit.entry",
    "site.changed",
    "fleet.updated",
    "memory.changed",
)


@dataclass(slots=True, frozen=True)
class EventEnvelope:
    """Immutable message envelope delivered to topic subscribers."""

    seq: int
    topic: str
    payload: dict[str, Any]
    timestamp: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "seq": self.seq,
            "topic": self.topic,
            "payload": copy.deepcopy(self.payload),
            "timestamp": self.timestamp,
        }


SubscriberCallback = Callable[[EventEnvelope], None]


class EventBus:
    """Thread-safe typed Pub/Sub broker supporting exact topics and `*` wildcard observers."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._subscribers: dict[str, dict[str, SubscriberCallback]] = defaultdict(dict)
        self._seq = 0
        self._topic_counts: dict[str, int] = defaultdict(int)

    def subscribe(self, topic: str, callback: SubscriberCallback) -> Callable[[], None]:
        """Register a subscriber for `topic` (or `*` for all topics); returns unsubscribe handle."""
        sub_id = uuid.uuid4().hex
        with self._lock:
            self._subscribers[topic][sub_id] = callback

        def _unsubscribe() -> None:
            with self._lock:
                self._subscribers.get(topic, {}).pop(sub_id, None)

        return _unsubscribe

    def publish(self, topic: str, payload: dict[str, Any]) -> EventEnvelope:
        """Publish a copy-safe event envelope to exact and wildcard subscribers."""
        with self._lock:
            self._seq += 1
            self._topic_counts[topic] += 1
            envelope = EventEnvelope(
                seq=self._seq,
                topic=topic,
                payload=copy.deepcopy(payload),
                timestamp=utc_now_iso(),
            )
            callbacks = list(self._subscribers.get(topic, {}).values()) + list(
                self._subscribers.get("*", {}).values()
            )

        for cb in callbacks:
            try:
                cb(envelope)
            except Exception:
                # Never allow a slow/broken observer to crash critical flight control paths
                continue
        return envelope

    def topic_stats(self) -> dict[str, Any]:
        """Return published message counts and active subscriber counts per topic."""
        with self._lock:
            all_topics = sorted(set(CORE_TOPICS) | set(self._topic_counts.keys()))
            return {
                "total_published": self._seq,
                "topics": {t: self._topic_counts.get(t, 0) for t in all_topics},
                "subscribers": {t: len(subs) for t, subs in self._subscribers.items() if subs},
            }
