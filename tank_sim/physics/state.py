"""State vector layout for the lumped continuous model (Eqs. 2.19–2.31, end of §2.2.3)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import ClassVar, Sequence

STATE_SIZE: int = 11
STATE_NAMES: tuple[str, ...] = (
    "v",  # body forward speed
    "omega",  # body angular rate
    "theta",  # heading
    "x",
    "y",
    "i_l",  # left motor current
    "w_ml",  # left motor (armature) angular velocity — book: ω_l
    "F_l",  # left track force
    "i_r",
    "w_mr",  # right motor armature angular velocity
    "F_r",
)


@dataclass
class TankPhysicsState:
    """
    11 state variables: v, ω, θ, x, y, i_l, ω_l, F_l, i_r, ω_r, F_r
    (§2.2.3, end of section).
    """

    v: float = 0.0
    omega: float = 0.0
    theta: float = 0.0
    x: float = 0.0
    y: float = 0.0
    i_l: float = 0.0
    w_ml: float = 0.0
    F_l: float = 0.0
    i_r: float = 0.0
    w_mr: float = 0.0
    F_r: float = 0.0

    @classmethod
    def from_vector(cls, y: Sequence[float]) -> "TankPhysicsState":
        a = list(y)
        if len(a) != STATE_SIZE:
            raise ValueError(f"expected {STATE_SIZE} state components, got {len(a)}")
        return cls(
            v=a[0],
            omega=a[1],
            theta=a[2],
            x=a[3],
            y=a[4],
            i_l=a[5],
            w_ml=a[6],
            F_l=a[7],
            i_r=a[8],
            w_mr=a[9],
            F_r=a[10],
        )

    def to_vector(self) -> list[float]:
        return [
            self.v,
            self.omega,
            self.theta,
            self.x,
            self.y,
            self.i_l,
            self.w_ml,
            self.F_l,
            self.i_r,
            self.w_mr,
            self.F_r,
        ]

    def copy(self) -> "TankPhysicsState":
        return TankPhysicsState(
            v=self.v,
            omega=self.omega,
            theta=self.theta,
            x=self.x,
            y=self.y,
            i_l=self.i_l,
            w_ml=self.w_ml,
            F_l=self.F_l,
            i_r=self.i_r,
            w_mr=self.w_mr,
            F_r=self.F_r,
        )

    _FIELDS: ClassVar[tuple[str, ...]] = (
        "v",
        "omega",
        "theta",
        "x",
        "y",
        "i_l",
        "w_ml",
        "F_l",
        "i_r",
        "w_mr",
        "F_r",
    )

    def with_values(self, **kwargs: float) -> "TankPhysicsState":
        d = {name: getattr(self, name) for name in self._FIELDS}
        for k, val in kwargs.items():
            if k not in d:
                raise TypeError(f"unknown field {k!r}")
            d[k] = val
        return TankPhysicsState(**d)
