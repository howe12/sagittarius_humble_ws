"""Pure policy for bounded gesture playback (no ROS imports, testable offline)."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class GestureDecision:
    action: str
    gesture: str = ""
    reason: str = ""


class GestureQueuePolicy:
    """Never buffers requests while offline; optionally buffers only short-lived
    requests while online and busy. A reconnect can therefore not flush a
    historical backlog. ``on_stop`` always clears pending requests and the
    playing flag; it is a queue/request cancellation, not a physical stop."""

    def __init__(
        self,
        *,
        max_size: int = 10,
        ttl_s: float = 2.0,
        allow_queue: bool = False,
    ) -> None:
        if max_size < 1:
            raise ValueError("max_size must be positive")
        if ttl_s < 0:
            raise ValueError("ttl_s must be non-negative")
        self.max_size = max_size
        self.ttl_s = float(ttl_s)
        self.allow_queue = bool(allow_queue)
        self.online = False
        self.playing = False
        self._pending: deque[tuple[str, float]] = deque()

    @property
    def pending_count(self) -> int:
        return len(self._pending)

    def set_online(self, online: bool, now_s: float) -> None:
        online = bool(online)
        if not online:
            self._pending.clear()
            self.playing = False
        self.online = online

    def finish_play(self) -> None:
        self.playing = False

    def on_stop(self) -> int:
        flushed = len(self._pending)
        self._pending.clear()
        self.playing = False
        return flushed

    def on_request(self, gesture: str, now_s: float) -> GestureDecision:
        if not gesture:
            return GestureDecision("none")
        if not self.online:
            return GestureDecision("dropped", gesture, "offline")
        if not self.playing:
            self.playing = True
            return GestureDecision("play", gesture)
        if not self.allow_queue or self.ttl_s <= 0.0:
            return GestureDecision("dropped", gesture, "busy")
        self._expire(now_s)
        self._pending = deque(
            item for item in self._pending if item[0] != gesture
        )
        if len(self._pending) >= self.max_size:
            return GestureDecision("dropped", gesture, "queue_full")
        self._pending.append((gesture, float(now_s)))
        return GestureDecision("queued", gesture)

    def next_playable(self, now_s: float) -> str | None:
        if not self.online or self.playing:
            return None
        self._expire(now_s)
        if not self._pending:
            return None
        gesture, _ = self._pending.popleft()
        self.playing = True
        return gesture

    def _expire(self, now_s: float) -> None:
        while self._pending and (now_s - self._pending[0][1]) > self.ttl_s:
            self._pending.popleft()
