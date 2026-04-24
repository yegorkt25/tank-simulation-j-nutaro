"""
Right-hand side of the coupled ODE (Eqs. 2.8–2.9, 2.19–2.31).

Track speeds v_l, v_r follow Eqs. 2.8–2.9; the lumped dynamics are Eqs. 2.19–2.31.
When `turning` is false, :math:`\\dot{\\omega} = 0` (2.21); the constraint
:math:`\\omega = 0` (2.25) is applied after the step in ``physics.integration`` /
``finalize_omega_for_not_turning`` (see §2.2.1 on instantaneous ω at stick/slip change).
"""

from __future__ import annotations

import math
from typing import List, Sequence, Union

from tank_sim.physics.parameters import TankPhysicalParameters
from tank_sim.physics.state import STATE_SIZE, TankPhysicsState

__all__ = [
    "apply_turning_to_omega_discontinuity",
    "compute_derivatives",
    "is_turning",
    "make_dynamics",
    "track_speeds",
]


def is_turning(F_l: float, F_r: float, p: TankPhysicalParameters) -> bool:
    """`turning` Boolean from Eqs. (2.1) / (2.19)."""
    return (0.5 * p.B) * abs(F_l - F_r) >= p.S_l


def track_speeds(
    v: float,
    omega: float,
    p: TankPhysicalParameters,
) -> tuple[float, float]:
    """Tread / track speeds (Eqs. 2.8, 2.9)."""
    h = 0.5 * p.B * omega
    return v + h, v - h


def apply_turning_to_omega_discontinuity(
    prev_turning: bool, turning: bool, state: TankPhysicsState
) -> TankPhysicsState:
    """
    If `turning` just became false, set ω to zero; otherwise return `state` unchanged
    (§2.2.1: when a turn ends, ω changes instantaneously to 0 and remains 0).
    """
    if prev_turning and not turning:
        return state.with_values(omega=0.0)
    return state


def _unpack(
    s: Union[TankPhysicsState, Sequence[float]],
) -> tuple[float, float, float, float, float, float, float, float, float, float, float]:
    if isinstance(s, TankPhysicsState):
        t = s
        return t.v, t.omega, t.theta, t.x, t.y, t.i_l, t.w_ml, t.F_l, t.i_r, t.w_mr, t.F_r
    a = list(s)
    if len(a) != STATE_SIZE:
        raise ValueError(f"expected {STATE_SIZE} state components, got {len(a)}")
    v, om, th, x, y, i_l, w_l, f_l, i_r, w_r, f_r = (float(u) for u in a)
    return v, om, th, x, y, i_l, w_l, f_l, i_r, w_r, f_r


def compute_derivatives(
    y: Union[Sequence[float], TankPhysicsState],
    e_l: float,
    e_r: float,
    p: TankPhysicalParameters,
) -> List[float]:
    """
    :math:`dy/dt` for the 11 state variables, given motor voltages `e_l`, `e_r`
    (§2.2.3, Eqs. 2.20–2.24, 2.26–2.31).  ``d_f_l`` / ``d_f_r`` are
    the time-derivatives :math:`\\dot{F}_l`, :math:`\\dot{F}_r` of (2.13), (2.16), (2.28), (2.31).
    Returns 11 first-order ODEs.

    The discrete change of ω at stick/slip (§2.2.1) is not applied in this
    function; use ``apply_turning_to_omega_discontinuity`` if you recompute
    `turning` in an event-based loop.
    """
    (v, omega, th, _x, _y, i_l, w_l, f_l, i_r, w_r, f_r) = _unpack(y)

    turn = is_turning(f_l, f_r, p)
    m_t, j_t, B, br, bs, bl = p.m_t, p.J_t, p.B, p.B_r, p.B_s, p.B_l
    L, R, jg, Bg, g_gr, a_m, r, K = p.L_m, p.R_m, p.J_g, p.B_g, p.g, p.alpha, p.r, p.K_t
    rg = r / g_gr

    if turn:
        dv = (1.0 / m_t) * (f_l + f_r - (br + bs) * v)
        d_omega = (1.0 / j_t) * (0.5 * B * (f_l - f_r) - bl * omega)
    else:
        dv = (1.0 / m_t) * (f_l + f_r - br * v)
        d_omega = 0.0

    d_theta = omega
    # Use wrapped heading for ẋ, ẏ so very large θ (e.g. before post-step wrap) never hits sin/cos domain errors.
    th_k = th if math.isfinite(th) else 0.0
    th_k = (th_k + math.pi) % (2.0 * math.pi) - math.pi
    d_x = v * math.sin(th_k)
    d_y = v * math.cos(th_k)

    d_i_l = (1.0 / L) * (e_l - i_l * R - a_m * w_l)
    d_w_l = (1.0 / jg) * (a_m * i_l - w_l * Bg - rg * f_l)
    v_l, v_r = track_speeds(v, omega, p)
    d_f_l = (1.0 / K) * (rg * w_l - v_l)

    d_i_r = (1.0 / L) * (e_r - i_r * R - a_m * w_r)
    d_w_r = (1.0 / jg) * (a_m * i_r - w_r * Bg - rg * f_r)
    d_f_r = (1.0 / K) * (rg * w_r - v_r)

    return [
        dv,
        d_omega,
        d_theta,
        d_x,
        d_y,
        d_i_l,
        d_w_l,
        d_f_l,
        d_i_r,
        d_w_r,
        d_f_r,
    ]


def make_dynamics(
    e_l: float, e_r: float, p: TankPhysicalParameters
) -> "callable":  # noqa: A002
    """Build ``f`` such that ``f(y) = dy/dt`` for a generic ODE stepper."""

    def f(yn: Sequence[float]) -> List[float]:
        return compute_derivatives(yn, e_l, e_r, p)

    return f