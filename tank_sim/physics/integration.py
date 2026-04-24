"""Fixed-step explicit Runge–Kutta for the coupled tank ODE (§2.2.3)."""

from __future__ import annotations

import math

from tank_sim.physics.derivatives import is_turning, make_dynamics
from tank_sim.physics.parameters import TankPhysicalParameters
from tank_sim.physics.state import STATE_SIZE, TankPhysicsState


def _vadd(a: list[float], b: list[float]) -> list[float]:
    return [a[i] + b[i] for i in range(STATE_SIZE)]


def _svmul(s: float, a: list[float]) -> list[float]:
    return [s * t for t in a]


def wrap_pi(angle: float) -> float:
    """Map heading to ``(-π, π]`` so trig in the kinematic block stays well-conditioned."""
    if not math.isfinite(angle):
        return 0.0
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def finalize_omega_for_not_turning(
    s: TankPhysicsState, p: TankPhysicalParameters
) -> TankPhysicsState:
    """Enforce :math:`\\omega = 0` when the tank is not turning (Eq. 2.25)."""
    if not is_turning(s.F_l, s.F_r, p):
        return s.with_values(omega=0.0)
    return s


def rk4_step(
    s: TankPhysicsState,
    dt: float,
    e_l: float,
    e_r: float,
    p: TankPhysicalParameters,
) -> TankPhysicsState:
    """
    One RK4 step, then :math:`\\omega \\leftarrow 0` if not in a turn
    (Eq. 2.25; numerical support for :math:`\\dot{\\omega} = 0` when not turning, §2.2.1).
    """
    y0 = s.to_vector()
    f = make_dynamics(e_l, e_r, p)
    k1 = f(y0)
    k2 = f(_vadd(y0, _svmul(0.5 * dt, k1)))
    k3 = f(_vadd(y0, _svmul(0.5 * dt, k2)))
    k4 = f(_vadd(y0, _svmul(dt, k3)))
    h = dt / 6.0
    y1 = [y0[i] + h * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) for i in range(STATE_SIZE)]
    if not all(math.isfinite(c) for c in y1):
        return finalize_omega_for_not_turning(s.copy(), p)
    out = TankPhysicsState.from_vector(y1)
    # Viz / aggressive inputs: keep body rates bounded so θ does not overflow into inf (sin domain error).
    out = out.with_values(
        theta=wrap_pi(out.theta),
        omega=max(-80.0, min(80.0, out.omega)),
        v=max(-8.0, min(8.0, out.v)),
    )
    return finalize_omega_for_not_turning(out, p)


def integrate_constant_input(
    s0: TankPhysicsState,
    t_end: float,
    dt: float,
    e_l: float,
    e_r: float,
    p: TankPhysicalParameters,
) -> list[TankPhysicsState]:
    """
    March from ``s0`` to ``t_end`` with step ``dt`` and fixed voltages, recording each state.
    """
    hist: list[TankPhysicsState] = [s0.copy()]
    t = 0.0
    s = s0.copy()
    while t + 1e-15 < t_end:
        s = rk4_step(s, dt, e_l, e_r, p)
        t += dt
        hist.append(s.copy())
    return hist
