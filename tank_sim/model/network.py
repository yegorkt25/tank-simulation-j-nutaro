"""Network models: onboard computer and full tank (Figs. 2.8–2.9, 2.11)."""

from __future__ import annotations

from collections.abc import Iterator, Sequence
from typing import Union

from tank_sim.computer.coupled import CoupledComputer
from tank_sim.computer.handler import InterruptHandler
from tank_sim.computer.motor_config import MotorRegisters
from tank_sim.computer.packet_processing import PacketProcessing
from tank_sim.model.atomic import TankPhysics
from tank_sim.model.base import AtomicModel, BasicModel, NetworkModel
from tank_sim.udp import CommandPacket


class Computer(NetworkModel):
    """
    *Computer* from §2.2.4, Fig. 2.8: a ``CoupledComputer`` (interrupt  packet service  e_l, e_r).
    The original case study’s “one of each” list is a single *CoupledComputer*  ``_impl`` .
    """

    def __init__(
        self,
        machine_cycles_n: int = 8,
        impl: CoupledComputer | None = None,
    ) -> None:
        self._impl: CoupledComputer = impl or CoupledComputer(
            machine_cycles_n=machine_cycles_n
        )

    @property
    def impl(self) -> CoupledComputer:
        return self._impl

    @property
    def interrupt_handler(self) -> InterruptHandler:
        return self._impl.handler

    @property
    def packet_processing(self) -> PacketProcessing:
        return self._impl.packet

    def motor_voltages(self) -> tuple[float, float]:
        return self._impl.motor_voltages()

    def atomic_subcomponents(self) -> tuple[InterruptHandler, PacketProcessing]:
        """Fig. 2.11: ``InterruptHandler`` and ``PacketProcessing`` inside the computer."""
        return (self.interrupt_handler, self.packet_processing)

    def advance(self, t1: float) -> None:
        self._impl.advance(t1)

    @property
    def time(self) -> float:
        return self._impl.t


class Tank(NetworkModel):
    """
    *Complete* tank model, §2.2.5, Fig. 2.9: **Computer**  (e_l, e_r)  **Tank physics**
    (x, y, theta). The *operator* and display are in the *experimental frame*, not the model
    (§2.2.5).  ``advance``  connects computer outputs to the physics *inputs* with a
    substep of fixed duration (zero-order hold of ``e_l``, ``e_r``).
    """

    def __init__(
        self,
        computers: Sequence[Computer] | None = None,
        tank_physics: Sequence[TankPhysics] | None = None,
    ) -> None:
        self._computers: list[Computer] = list(computers or ())
        if not self._computers:
            self._computers.append(Computer())
        self._primary_computer: Computer = self._computers[0]

        self._tank_physics: list[TankPhysics] = list(tank_physics or ())
        if not self._tank_physics:
            self._tank_physics.append(TankPhysics())
        self._primary_tank_physics: TankPhysics = self._tank_physics[0]

        # One logical clock for the coupled *model*; keep equal to ``primary_computer.impl.t`` when using ``advance``.
        self._t: float = 0.0

    @property
    def t(self) -> float:
        """Model time (s) of the complete tank (computer + physics)."""
        return self._t

    @property
    def computers(self) -> list[Computer]:
        return self._computers

    @property
    def tank_physics_parts(self) -> list[TankPhysics]:
        return self._tank_physics

    @property
    def primary_computer(self) -> Computer:
        return self._primary_computer

    def get_components(self) -> list[BasicModel]:
        """Submodels in Fig. 2.9 / 2.11: *Computer* then *Tank physics* (top to bottom)."""
        return [self._primary_computer, self._primary_tank_physics]

    def get_physics(self) -> TankPhysics:
        return self._primary_tank_physics

    def iter_atomic_components(self) -> Iterator[AtomicModel]:
        """
        All ``AtomicModel`` instances under this ``Tank`` (Fig. 2.11): ``TankPhysics``,
        then the computer’s ``InterruptHandler`` and ``PacketProcessing``.
        """
        yield self._primary_tank_physics
        yield self._primary_computer.interrupt_handler
        yield self._primary_computer.packet_processing

    def motor_voltages(self) -> tuple[float, float]:
        """Instantaneous (e_l, e_r) from the computer: inputs to the physics block (Fig. 2.9)."""
        return self._primary_computer.motor_voltages()

    def pose(self) -> tuple[float, float, float]:
        """
        (x, y, theta) from ``TankPhysics`` to the *driver* display (Fig. 2.9, §2.2.5).
        """
        return self._primary_tank_physics.pose()

    def enqueue_motor_register_packet(
        self, reg: MotorRegisters, replace_queue: bool = False
    ) -> None:
        """*Packet* into the computer’s **Packet processing** queue (Fig. 2.9, §2.2.4)."""
        self._primary_computer.impl.enqueue_motor_register_packet(
            reg, replace_queue=replace_queue
        )

    def enqueue_command(
        self,
        cmd: Union[MotorRegisters, CommandPacket],
        *,
        replace_queue: bool = False,
    ) -> None:
        """
        *Packet* from the (real or simulated) operator: ``CommandPacket`` or
        ``MotorRegisters`` (§2.2.4; 10 bytes in the C++ case study).
        If ``replace_queue`` is true, any packets still waiting in the packet server are
        dropped so *cmd* is applied as soon as service can run (keyboard / game-style).
        """
        if isinstance(cmd, CommandPacket):
            self.enqueue_motor_register_packet(
                cmd.to_motor_registers(), replace_queue=replace_queue
            )
        else:
            self.enqueue_motor_register_packet(cmd, replace_queue=replace_queue)

    def advance(
        self,
        t1: float,
        *,
        physics_substep: float = 1e-5,
    ) -> None:
        """
        Advance the **complete** model (§2.2.5) from ``self.t`` to *t1* in wall-clock
        (simulation) seconds.  For each [sub)step, the computer’s (e_l, e_r) at the
        *current* time (piecewise-constant between interrupt updates) is applied to
        ``TankPhysics``  ``step_rk4`` (zero-order hold).
        The computer submodel is moved forward on the same time axis in lockstep; use a
        ``physics_substep`` smaller than the computer’s interrupt period if the voltage
        waveform should be well resolved in the *physics* integrator.
        """
        t0 = self._t
        if t1 < t0 - 1e-18:
            raise ValueError(f"t1 ({t1}) < current model time ({t0})")
        t = t0
        c = self._primary_computer.impl
        p = self._primary_tank_physics
        step = max(1e-15, float(physics_substep))
        if c.t < t0 - 1e-12:
            c.advance(t0)
        elif c.t > t0 + 1e-5:
            raise ValueError(
                "computer time is ahead of tank model time; drive the coupled system only with Tank.advance"
            )
        while t < t1 - 1e-18:
            s = min(step, t1 - t)
            el, er = c.motor_voltages()
            p.step_rk4(s, el, er)
            c.advance(t + s)
            t += s
        self._t = t1

    def route(self) -> None:
        """
        Fig. 2.9: **Computer**  e_l, e_r  **Tank physics**; x, y, theta out of the physics
        to the (non-model) driver.  I/O is performed in :meth:`advance` and
        :meth:`enqueue_motor_register_packet` / :meth:`enqueue_command`.
        """
        return
