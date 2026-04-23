"""Robotic tank simulation (after Nutaro, *Building Software for Simulation*, Ch. 2)."""

from __future__ import annotations

from typing import Any

from tank_sim.model import (
    AtomicModel,
    BasicModel,
    Computer,
    InterruptHandler,
    NetworkModel,
    PacketProcessing,
    Tank,
    TankPhysics,
)
from tank_sim.display import Display
from tank_sim.sim_control import SimControl
from tank_sim.listeners import DisplayEventListener, SimEventListener
from tank_sim.simulator import Simulator
from tank_sim.udp import CommandPacket, UDPSocket
from tank_sim.experiments import SECTION_2_5_SUMMARY, TankEventListener


def run_power_dissipation_experiment(*args: Any, **kwargs: Any) -> Any:
    """Delegate to :mod:`tank_sim.experiments.power_dissipation` (lazy import)."""
    from tank_sim.experiments.power_dissipation import (
        run_power_dissipation_experiment as _run,
    )

    return _run(*args, **kwargs)

__all__ = [
    "AtomicModel",
    "BasicModel",
    "Computer",
    "Display",
    "DisplayEventListener",
    "InterruptHandler",
    "CommandPacket",
    "NetworkModel",
    "PacketProcessing",
    "SimControl",
    "SimEventListener",
    "Simulator",
    "Tank",
    "TankEventListener",
    "TankPhysics",
    "UDPSocket",
    "SECTION_2_5_SUMMARY",
    "run_power_dissipation_experiment",
]
