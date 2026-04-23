"""Atomic submodels: tank physics (Ch. 2) — computer *atomic* models are in ``tank_sim.computer``."""

from __future__ import annotations

from typing import List, Optional, Tuple

from tank_sim.model.base import AtomicModel
from tank_sim.physics.derivatives import compute_derivatives, is_turning, track_speeds
from tank_sim.physics.integration import rk4_step
from tank_sim.physics.parameters import TankPhysicalParameters
from tank_sim.physics.state import TankPhysicsState

__all__ = ["TankPhysics"]


class TankPhysics(AtomicModel):
    """
    Lumped continuous “tank physics” model: inputs e_l, e_r; outputs x, y, θ (§2.2.3, Fig. 2.4;
    11 state variables, Eqs. 2.20–2.24, 2.26–2.31; Ḟ_l, Ḟ_r from 2.13/2.16, 2.28/2.31).
    Track speeds use (2.8)–(2.9) inside 2.28, 2.31.
    """

    def __init__(
        self,
        parameters: Optional[TankPhysicalParameters] = None,
        state: Optional[TankPhysicsState] = None,
    ) -> None:
        self._parameters: TankPhysicalParameters = (
            parameters or TankPhysicalParameters()
        )
        self._state: TankPhysicsState = state or TankPhysicsState()

    @property
    def parameters(self) -> TankPhysicalParameters:
        return self._parameters

    @property
    def state(self) -> TankPhysicsState:
        return self._state

    def set_state(self, s: TankPhysicsState) -> None:
        self._state = s.copy()

    @property
    def turning(self) -> bool:
        t = self._state
        return is_turning(t.F_l, t.F_r, self._parameters)

    def track_speeds_ground(self) -> Tuple[float, float]:
        """Tread speeds v_l, v_r (Eqs. 2.8, 2.9)."""
        t = self._state
        return track_speeds(t.v, t.omega, self._parameters)

    def left_motor_current(self) -> float:
        return self._state.i_l

    def right_motor_current(self) -> float:
        return self._state.i_r

    def get_motor_ohms(self) -> float:
        """R_m (Table 2.2) — for §2.4-style power experiments."""
        return self._parameters.R_m

    def pose(self) -> Tuple[float, float, float]:
        """``(x, y, theta)`` to the driver (§2.2.3, Fig. 2.4)."""
        t = self._state
        return t.x, t.y, t.theta

    def output_derivative_vector(self, e_l: float, e_r: float) -> List[float]:
        return compute_derivatives(self._state, e_l, e_r, self._parameters)

    def step_rk4(self, dt: float, e_l: float, e_r: float) -> None:
        """One RK4 substep; enforces not-turning in §2.2.1, Eq. 2.25 (see ``rk4_step``)."""
        self._state = rk4_step(self._state, dt, e_l, e_r, self._parameters)

    @staticmethod
    def angular_mass_hull(m_t: float, w: float, l: float) -> float:
        """J_t = m_t/12 (w^2 + l^2) (§2.2.1, after Table 2.1)."""
        return TankPhysicalParameters.J_t_from_uniform_box(m_t, w, l)
