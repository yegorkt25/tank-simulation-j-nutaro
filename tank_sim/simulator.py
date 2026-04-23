"""The simulation engine (``Simulator`` class, Fig. 2.10, §2.3)."""

from __future__ import annotations

from typing import Any

from tank_sim.listeners import SimEventListener
from tank_sim.model.atomic import AtomicModel
from tank_sim.model.base import BasicModel, NetworkModel
from tank_sim.model.network import Tank

__all__ = ["Simulator"]


class Simulator:
    """
    Drives the model, advances the logical clock, and notifies ``SimEventListener`` objects
    (§2.3: constructor, ``next_event_time``, ``add_event_listener``, ``exec_next_event``,
    ``compute_next_state``, ``compute_next_output``).
    """

    def __init__(self, model: NetworkModel | BasicModel | None = None) -> None:
        self._model: NetworkModel | BasicModel | None = model
        self._listener_list: list[SimEventListener] = []
        self._time: float = 0.0
        if isinstance(model, Tank):
            self._time = float(model.t)

    @property
    def model(self) -> NetworkModel | BasicModel | None:
        return self._model

    @property
    def time(self) -> float:
        """Simulation clock (s); kept in step with ``Tank.t`` when the model is a ``Tank``)."""
        if isinstance(self._model, Tank):
            return float(self._model.t)
        return self._time

    def set_model(self, model: NetworkModel | BasicModel | None) -> None:
        """Replace the operated model (e.g. after ``SimControl`` reset)."""
        self._model = model
        self._time = float(model.t) if isinstance(model, Tank) else 0.0

    @property
    def listeners(self) -> list[SimEventListener]:
        """``ListenerList`` (Fig. 2.10)."""
        return self._listener_list

    def add_event_listener(self, listener: SimEventListener) -> None:
        if not isinstance(listener, SimEventListener):
            raise TypeError("listener must implement SimEventListener")
        if listener not in self._listener_list:
            self._listener_list.append(listener)

    def _require_tank(self) -> Tank:
        m = self._model
        if not isinstance(m, Tank):
            raise TypeError("Simulator requires a Tank model for this implementation (§2.3, Fig. 2.10).")
        return m

    def next_event_time(self) -> float:
        """
        Next absolute time at which a *discrete* computer event occurs (interrupt Start/End),
        in the absence of other inputs — aligned with §2.3 / Fig. 2.10 (next-event scheduling).
        """
        tank = self._require_tank()
        h = tank.primary_computer.impl.handler
        h.process_until(tank.t)
        return float(h.t_next)

    def compute_next_output(self) -> None:
        """
        Model outputs at the current time *without* advancing the state (§2.3).
        Notifies ``output_event`` on all listeners with ``(pose, motor voltages)``.
        """
        tank = self._require_tank()
        t = tank.t
        payload: dict[str, Any] = {
            "pose": tank.pose(),
            "motor_voltages": tank.motor_voltages(),
        }
        for L in self._listener_list:
            L.output_event(payload, t)

    def compute_next_state(self, model_input: Any = None) -> None:
        """
        Advance the simulation clock to the next discrete event time, optionally *injecting*
        external input (§2.3).  For a ``Tank``, input may be ``CommandPacket``, ``bytes`` (10),
        or ``MotorRegisters``.  Notifies ``state_change`` for each atomic piece (Fig. 2.11).
        """
        tank = self._require_tank()
        self._apply_model_input(tank, model_input)
        t0 = tank.t
        t_next = self.next_event_time()
        if t_next <= t0 + 1e-15:
            t_next = t0 + 1e-9
        dt = t_next - t0
        # Fixed substeps per interrupt slice: using a 1e-7 s floor (old logic) made §2.4’s
        # 3 s run ~10^8 RK4 steps; ~12 steps per slice matches the book’s coarser integrator feel.
        n_sub = 12
        sub = max(1e-15, dt / float(n_sub))
        tank.advance(t_next, physics_substep=sub)
        self._time = tank.t
        self._notify_state_change(tank)

    def exec_next_event(self) -> None:
        """
        One logical *event* step: ``compute_next_output`` then ``compute_next_state`` with no
        new input (Fig. 2.10 ``execNextEvent`` / §2.3 ordering for listeners).
        """
        self.compute_next_output()
        self.compute_next_state(None)

    def run_until(self, t_end: float) -> None:
        """
        Repeatedly :meth:`exec_next_event` while :meth:`next_event_time` ≤ *t_end* (§2.4 main
        program: ``while (sim->nextEventTime() <= 3.0) sim->execNextEvent()``).
        """
        while self.next_event_time() <= float(t_end) + 1e-12:
            self.exec_next_event()

    def advance_to(
        self,
        t1: float,
        *,
        physics_substep: float = 1e-5,
    ) -> None:
        """
        Advance the ``Tank`` to absolute time *t1* (wall-clock style step used by ``SimControl.run``),
        then notify listeners once.  This is the practical *continuous-time* coordinator alongside
        the discrete ``compute_next_state`` / ``next_event_time`` API above.
        """
        tank = self._require_tank()
        tank.advance(t1, physics_substep=physics_substep)
        self._time = tank.t
        self._notify_state_change(tank)
        self.compute_next_output()

    @staticmethod
    def _apply_model_input(tank: Tank, model_input: Any) -> None:
        if model_input is None:
            return
        if isinstance(model_input, bytes):
            from tank_sim.udp import CommandPacket

            tank.enqueue_command(CommandPacket.from_bytes_10(model_input))
            return
        tank.enqueue_command(model_input)  # CommandPacket or MotorRegisters

    def _notify_state_change(self, tank: Tank) -> None:
        t = tank.t
        for atom in tank.iter_atomic_components():
            for L in self._listener_list:
                L.state_change(atom, t)
