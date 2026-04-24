"""
Packet-processing *server* with an infinite queue and 1.6 ms service, Fig. 2.7, §2.2.4.
When ``InterruptHandler.interrupt`` is *true* (Start..End, 0.432 μs),  σ  does
not decrease: when the interrupt handler is executing, the server is forced to pause
(§2.2.4).
"""

from __future__ import annotations

import math
from collections import deque

from tank_sim.computer.constants import SERVICE_TIME
from tank_sim.computer.motor_config import MotorRegisters
from tank_sim.computer.handler import InterruptHandler
from tank_sim.model.base import AtomicModel

__all__ = ["PacketProcessing"]


class PacketProcessing(AtomicModel):
    """
    FIFO queue, fixed service time *SERVICE_TIME*; head of queue is the packet
    in service with remaining time  ``sigma``  (0 < σ ≤ 1.6 ms when active).
    """

    def __init__(self, handler: InterruptHandler) -> None:
        self._h = handler
        self._q: deque[MotorRegisters] = deque()
        self._sigma: float = math.inf  # time left on the packet at the head

    @property
    def sigma(self) -> float:
        return self._sigma

    def __len__(self) -> int:
        return len(self._q)

    def enqueue(self, reg: MotorRegisters) -> None:
        """*Packet arrive*; insert at the back (S2, S3; Fig. 2.7). If idle, start service."""
        was_idle = not self._q
        self._q.append(reg)
        if was_idle:
            self._sigma = SERVICE_TIME

    def replace_queue_with(self, reg: MotorRegisters) -> None:
        """
        Abandon the FIFO and apply *reg* **directly** to the handler (``set_registers``),
        with no 1.6 ms service wait.  Use when the (simulated) operator’s *latest* command
        should win (e.g. local keyboard).  Relying on a fresh :meth:`enqueue` after a clear
        can starve completion if the packet server’s σ does not get enough *non-interrupt* time
        in one display frame, which looked like a dead tank.  The strict FIFO path remains
        :meth:`enqueue` for UDP and batch experiments.
        """
        self._q.clear()
        self._sigma = float("inf")
        self._h.set_registers(reg)

    def _finish_head(self) -> None:
        """*Packet processed* (S4): pop head, apply, schedule next  σ  or idle."""
        if not self._q:
            self._sigma = math.inf
            return
        ap = self._q.popleft()
        self._h.set_registers(ap)
        if self._q:
            self._sigma = SERVICE_TIME
        else:
            self._sigma = math.inf

    def elapse_if_not_interrupted(self, free_dt: float) -> None:
        """
        Advance  σ  only for ``free_dt`` of *wall-clock* time in which
        ``handler.interrupt`` is false. May complete and apply several packets.
        """
        t = free_dt
        if t <= 0.0:
            return
        while t > 0.0 and self._q and math.isfinite(self._sigma):
            if self._h.interrupt:
                return
            d = min(t, self._sigma)
            self._sigma -= d
            t -= d
            if self._sigma <= 1e-15:
                self._finish_head()

    def is_idle(self) -> bool:
        return not self._q
