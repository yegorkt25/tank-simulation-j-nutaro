"""
Interrupt handler, Fig. 2.5–2.6, §2.2.4: 8-bit counter, PWM, Start/End events, voltages to motors.
"""

from __future__ import annotations

from tank_sim.computer.constants import TAU_MACHINE_S, T_END_INTERRUPT, interrupt_period_s
from tank_sim.computer.motor_config import MotorRegisters, switch_s, voltage_for_switch
from tank_sim.model.base import AtomicModel

__all__ = ["InterruptHandler"]


class InterruptHandler(AtomicModel):
    """
    Two-event cycle: *Start* (interrupt = true, 0.432 μs) then *End* (update c, s, e,
    schedule next *Start* after 0.0533 N s). Counter c <- (c + 32) mod 256 (8-bit) at
    each *End* (the book’s ‘mod 255’ with c in 0..255 is emulated with mod 256; see
    the counter roll-over in Fig. 2.5).
    """

    def __init__(
        self,
        machine_cycles_n: int = 8,
        counter_c0: int = 0,
        registers: MotorRegisters | None = None,
    ) -> None:
        self.N: int = machine_cycles_n
        self.c: int = counter_c0 & 0xFF
        self.reg: MotorRegisters = registers or MotorRegisters()
        self.e_l: float = 0.0
        self.e_r: float = 0.0
        self.interrupt: bool = False
        # Simulation clock (last *processed* time)
        self.t: float = 0.0
        # Next discrete event: absolute time and which transition fires there
        self.t_next: float = 0.0
        self._next_is_start: bool = True

    def period_s(self) -> float:
        return interrupt_period_s(self.N)

    def _end_body(self) -> None:
        self.c = (self.c + 32) & 0xFF
        s_l = switch_s(self.c, self.reg.left_on_time, self.reg.left_dir)
        s_r = switch_s(self.c, self.reg.right_on_time, self.reg.right_dir)
        self.e_l = voltage_for_switch(s_l)
        self.e_r = voltage_for_switch(s_r)
        self.interrupt = False

    def _fire(self) -> None:
        t_ev = self.t_next
        if self._next_is_start:
            self.interrupt = True
            self.t_next = t_ev + T_END_INTERRUPT
            self._next_is_start = False
        else:
            self._end_body()
            # Next Start after gap 0.0533·N  s (book §2.2.4; Fig. 2.6)
            self.t_next = t_ev + TAU_MACHINE_S * float(self.N)
            self._next_is_start = True
        # Keep book voltages: during Start..End, e is unchanged; updated only at *End*.

    def process_until(self, t_abs: float) -> None:
        """Run all events with time ≤ t_abs, then set ``self.t = t_abs``."""
        while self.t_next <= t_abs + 1e-18:
            self._fire()
        self.t = t_abs

    def set_registers(self, reg: MotorRegisters) -> None:
        """New *register* set is applied on the *next* End (§2.2.4)."""
        self.reg = reg

    def voltages(self) -> tuple[float, float]:
        return (self.e_l, self.e_r)
