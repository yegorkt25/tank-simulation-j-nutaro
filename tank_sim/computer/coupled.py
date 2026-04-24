"""
Couple the interrupt handler and packet service (Fig. 2.8) on a common time axis.
"""

from __future__ import annotations

from tank_sim.computer.handler import InterruptHandler
from tank_sim.computer.motor_config import MotorRegisters
from tank_sim.computer.packet_processing import PacketProcessing

__all__ = ["CoupledComputer"]


class CoupledComputer:
    """
    *Computer* from §2.2.4, Fig. 2.8: packet path  e_l, e_r.
    The packet *server* advances  σ  only when ``not handler.interrupt`` (§2.2.4).
    """

    def __init__(self, machine_cycles_n: int = 8, reg0: MotorRegisters | None = None) -> None:
        self.handler: InterruptHandler = InterruptHandler(
            machine_cycles_n=machine_cycles_n,
            counter_c0=0,
            registers=reg0,
        )
        self.packet: PacketProcessing = PacketProcessing(self.handler)
        self.t: float = 0.0

    def motor_voltages(self) -> tuple[float, float]:
        return self.handler.voltages()

    def enqueue_motor_register_packet(self, reg: MotorRegisters, replace_queue: bool = False) -> None:
        if replace_queue:
            self.packet.replace_queue_with(reg)
        else:
            self.packet.enqueue(reg)

    def advance(self, t1: float) -> None:
        t = self.t
        h, p = self.handler, self.packet
        while t < t1 - 1e-18:
            h.process_until(t)
            nxt = min(t1, h.t_next)
            d = nxt - t
            if d > 0.0 and not h.interrupt:
                p.elapse_if_not_interrupted(d)
            h.process_until(nxt)
            t = nxt
        h.process_until(t1)
        self.t = t1
        h.t = t1
