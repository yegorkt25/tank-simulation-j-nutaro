"""``SimControl`` — main application loop, experimental frame, listener glue (§2.3, Fig. 2.10)."""

from __future__ import annotations

import time
from typing import Any, Optional

from tank_sim.computer.constants import voltage_frequency_hz
from tank_sim.display import Display
from tank_sim.listeners import DisplayEventListener, SimEventListener
from tank_sim.model.atomic import AtomicModel
from tank_sim.model.network import Tank
from tank_sim.simulator import Simulator
from tank_sim.udp import CommandPacket, UDPSocket


class SimControl(SimEventListener, DisplayEventListener):
    """
    Coordinates ``Display``, ``Simulator``, ``Tank``, and ``UDPSocket``; implements
    ``run``, listener callbacks, and the fields shown in Fig. 2.10 (§2.3).

    Pass ``display=`` to plug in a custom ``Display`` (e.g. ``PygameDisplay`` in ``tank_sim.viz``).
    """

    def __init__(self, *, display: Optional[Display] = None) -> None:
        self._has_quit: bool = False
        self._tzero: float = 0.0
        self._addr: Optional[str] = None
        self.display: Display = display if display is not None else Display()
        self.sock: UDPSocket = UDPSocket()
        self.tank: Tank = Tank()
        self.sim: Simulator = Simulator(model=self.tank)
        self._listeners_wired: bool = False

    def _wire_listeners(self) -> None:
        if self._listeners_wired:
            return
        self.display.add_event_listener(self)
        self.sim.add_event_listener(self)
        self._listeners_wired = True

    @property
    def has_quit(self) -> bool:
        return self._has_quit

    @property
    def freq(self) -> float:
        """Approximate motor voltage frequency (Hz) from Eq. (2.32) using the current ``N``."""
        n = self.tank.primary_computer.interrupt_handler.N
        return float(voltage_frequency_hz(n))

    @property
    def tzero(self) -> float:
        return self._tzero

    @property
    def addr(self) -> Optional[str]:
        return self._addr

    def run(
        self,
        time_step: float = 0.02,
        *,
        physics_substep: Optional[float] = None,
        use_wall_clock: bool = False,
        max_iterations: Optional[int] = None,
    ) -> None:
        """
        Main loop (§2.3): advance the simulation clock in step with ``time_step``, update the
        ``Display``, poll ``Simulator`` / ``Display`` / ``UDPSocket`` for work, and inject
        network packets into the model via ``Simulator`` / ``Tank``.

        * ``use_wall_clock``: sleep roughly ``time_step`` seconds each iteration (real-time).
        * ``max_iterations``: stop after *N* steps (useful in tests); ``None`` runs until ``quit``.
        """
        self._wire_listeners()
        sub = physics_substep if physics_substep is not None else max(1e-6, time_step / 20.0)
        n = 0
        while not self._has_quit:
            if max_iterations is not None and n >= max_iterations:
                break
            self.display.poll_events()
            while self.sock.pending_input():
                raw = self.sock.receive()
                if raw is not None and len(raw) >= 10:
                    self.tank.enqueue_command(CommandPacket.from_bytes_10(raw))
            t1 = self.tank.t + float(time_step)
            self.sim.advance_to(t1, physics_substep=sub)
            self.display.set_tank_state(self.tank.pose())
            self.display.draw()
            if use_wall_clock:
                time.sleep(float(time_step))
            n += 1

    def reset(self) -> None:
        """``DisplayEventListener`` / user reset (``r``)."""
        self._reset_tank()

    def quit(self) -> None:
        """``DisplayEventListener`` / user quit (``q``)."""
        self._has_quit = True

    def increase_freq(self) -> None:
        """Higher voltage frequency  smaller ``N`` (Eq. 2.32, §2.2.4)."""
        h = self.tank.primary_computer.interrupt_handler
        if h.N > 1:
            h.N -= 1

    def decrease_freq(self) -> None:
        """Lower voltage frequency  larger ``N``."""
        h = self.tank.primary_computer.interrupt_handler
        if h.N < 10_000:
            h.N += 1

    def output_event(self, model_input: Any, time: float) -> None:
        """``SimEventListener`` — model outputs (pose, voltages) at *time* (§2.3)."""
        return

    def state_change(self, model: AtomicModel, time: float) -> None:
        """``SimEventListener`` — an atomic component changed state at *time* (§2.3, §2.4)."""
        return

    def _reset_tank(self) -> None:
        self.tank = Tank()
        self.sim.set_model(self.tank)
        self._tzero = self.tank.t
        self.display.clear_stored_traj()
