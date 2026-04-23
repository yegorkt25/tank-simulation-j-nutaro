"""Driver interface: ``Display`` and ``DisplayEventListener`` (Fig. 2.10, §2.3)."""

from __future__ import annotations

from collections import deque
from typing import Any, Optional

from tank_sim.listeners import DisplayEventListener


class Display:
    """
    Renders the tank; receives user input via ``DisplayEventListener`` (Fig. 2.10).
    ``poll_events`` drains injected keys (for tests) or a minimal stdin hook; a real UI
    can subclass or replace ``draw`` / ``poll_events``.
    """

    def __init__(self) -> None:
        self._msecs: int = 0
        self._listeners: list[DisplayEventListener] = []
        self._tank_pose: Optional[tuple[float, float, float]] = None
        self._key_queue: deque[str] = deque()

    @property
    def msecs(self) -> int:
        return self._msecs

    @property
    def listeners(self) -> list[DisplayEventListener]:
        return self._listeners

    def add_event_listener(self, listener: DisplayEventListener) -> None:
        if not isinstance(listener, DisplayEventListener):
            raise TypeError("listener must implement DisplayEventListener")
        if listener not in self._listeners:
            self._listeners.append(listener)

    def inject_key(self, ch: str) -> None:
        """Test hook: queue a single character (e.g. ``'q'``, ``'r'``, ``'+'``, ``'-'``)."""
        if ch:
            self._key_queue.append(ch[0])

    def set_tank_state(self, state: Any) -> None:
        """Pose or arbitrary state for ``draw`` (§2.3 ``setTankState``)."""
        if state is not None and hasattr(state, "__len__") and len(state) >= 3:
            self._tank_pose = (float(state[0]), float(state[1]), float(state[2]))
        else:
            self._tank_pose = None

    def clear_stored_traj(self) -> None:
        self._tank_pose = None

    def draw(self) -> None:
        """Redraw using ``_tank_pose``; default is a no-op (override for graphics)."""
        return

    def poll_events(self) -> None:
        """
        §2.3: process pending UI events and invoke ``DisplayEventListener`` callbacks
        (``q`` quit, ``r`` reset, ``+`` / ``-`` frequency).
        """
        while self._key_queue:
            ch = self._key_queue.popleft().lower()
            for L in self._listeners:
                if ch == "q":
                    L.quit()
                elif ch == "r":
                    L.reset()
                elif ch in ("+", "="):
                    L.increase_freq()
                elif ch == "-":
                    L.decrease_freq()

    def _raise_event(self) -> None:
        """Reserved for internal UI routing (Fig. 2.10)."""
        return

    def _setup(self) -> None:
        """Reserved for one-time graphics setup (Fig. 2.10)."""
        return
