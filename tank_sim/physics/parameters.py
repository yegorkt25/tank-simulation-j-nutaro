"""Physical parameters: Table 2.1 (hull) and Table 2.2 (motors, gearbox, tracks)."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class TankPhysicalParameters:
    """
    Book notation: m_t, J_t, B, B_r, B_s, B_l, S_l (Table 2.1);
    L_m, R_m, J_g, B_g, g, α, r, K_t (Table 2.2).
    """

    # — Table 2.1: equations of motion —
    m_t: float = 0.8
    J_t: float = 5e-4
    B: float = 0.1
    B_r: float = 1.0
    B_s: float = 14.0
    B_l: float = 0.7
    S_l: float = 0.3

    # — Table 2.2: motors, gearbox, tracks (§2.2.2) —
    L_m: float = 1e-3
    R_m: float = 3.1
    J_g: float = 1.2e-6
    B_g: float = 6.7e-7
    g: float = 204.0
    alpha: float = 1e-3
    r: float = 0.015
    K_t: float = 1e-3

    @staticmethod
    def J_t_from_uniform_box(m_t: float, w: float, l: float) -> float:
        """J_t = m_t/12 (w^2 + l^2) for a uniformly dense box (§2.2.1, after Table 2.1)."""
        return m_t / 12.0 * (w * w + l * l)
