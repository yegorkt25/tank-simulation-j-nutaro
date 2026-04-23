"""
§2.4 batch experiments (power in motors) and §2.5 chapter summary strings.

``run_power_dissipation_experiment`` is loaded lazily so ``python -m
tank_sim.experiments.power_dissipation`` does not pre-import that module as a submodule.
"""

from __future__ import annotations

from typing import Any

from tank_sim.experiments.chapter2_section_25 import SECTION_2_5_SUMMARY
from tank_sim.experiments.tank_event_listener import TankEventListener

__all__ = [
    "SECTION_2_5_SUMMARY",
    "TankEventListener",
    "run_power_dissipation_experiment",
]


def __getattr__(name: str) -> Any:
    if name == "run_power_dissipation_experiment":
        from tank_sim.experiments import power_dissipation

        return power_dissipation.run_power_dissipation_experiment
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
