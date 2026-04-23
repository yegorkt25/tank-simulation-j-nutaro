"""Continuous tank physics (§2.2–2.2.3, Eqs. 2.19–2.31, Fig. 2.4)."""

from tank_sim.physics.parameters import TankPhysicalParameters
from tank_sim.physics.state import STATE_NAMES, STATE_SIZE, TankPhysicsState
from tank_sim.physics.derivatives import (
    apply_turning_to_omega_discontinuity,
    compute_derivatives,
    is_turning,
    make_dynamics,
    track_speeds,
)
from tank_sim.physics.integration import (
    integrate_constant_input,
    rk4_step,
)

__all__ = [
    "TankPhysicalParameters",
    "TankPhysicsState",
    "STATE_SIZE",
    "STATE_NAMES",
    "apply_turning_to_omega_discontinuity",
    "compute_derivatives",
    "integrate_constant_input",
    "is_turning",
    "make_dynamics",
    "rk4_step",
    "track_speeds",
]
