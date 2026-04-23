"""
Motor *register* values (§2.2.4): on-time 0..255, direction per the three software
switch positions in Fig. 2.6 (1 = forward, 2 = reverse, 3 = off / motor disconnected).
"""

from __future__ import annotations

from dataclasses import dataclass

from tank_sim.computer.constants import BATTERY_V

DIR_FORWARD: int = 1
DIR_REVERSE: int = 2
DIR_OFF: int = 3


@dataclass
class MotorRegisters:
    """
    What the **interrupt handler** reads to set the PWM-related switches; updated when
    the packet service completes (§2.2.4, Fig. 2.6–2.7).
    """

    left_on_time: int = 0
    right_on_time: int = 0
    left_dir: int = DIR_FORWARD
    right_dir: int = DIR_FORWARD

    def __post_init__(self) -> None:
        for name, v in (("left_on_time", self.left_on_time), ("right_on_time", self.right_on_time)):
            if not 0 <= v <= 255:
                raise ValueError(f"{name} must be in 0..255, got {v!r}")
        for name, d in (("left_dir", self.left_dir), ("right_dir", self.right_dir)):
            if d not in (DIR_FORWARD, DIR_REVERSE, DIR_OFF):
                raise ValueError(f"{name} must be 1 (fwd), 2 (rev) or 3 (off)")

    @staticmethod
    def from_duties(
        left_duty: float,
        right_duty: float,
        left_forward: bool = True,
        right_forward: bool = True,
    ) -> "MotorRegisters":
        """Map 0..1 *duty* to 8-bit on-time; *forward* is False to request reverse (when on)."""
        lo = max(0, min(255, int(round(255.0 * left_duty))))
        ro = max(0, min(255, int(round(255.0 * right_duty))))
        return MotorRegisters(
            left_on_time=lo,
            right_on_time=ro,
            left_dir=DIR_OFF if left_duty <= 0.0 else (DIR_FORWARD if left_forward else DIR_REVERSE),
            right_dir=DIR_OFF if right_duty <= 0.0 else (DIR_FORWARD if right_forward else DIR_REVERSE),
        )


def switch_s(c: int, on_time: int, direction: int) -> int:
    """
    Integer switch position 1, 2, or 3 (Fig. 2.6), after the counter c is known,
    for one motor. If direction is *off* (3), the motor is disconnected: s = 3.
    """
    if direction == DIR_OFF or on_time <= 0:
        return 3
    if c < on_time:
        return 1 if direction == DIR_FORWARD else 2
    return 3


def voltage_for_switch(s: int) -> float:
    """e_l or e_r from the position s (book: +7.2, −7.2, 0) — see Fig. 2.6."""
    if s == 1:
        return BATTERY_V
    if s == 2:
        return -BATTERY_V
    return 0.0