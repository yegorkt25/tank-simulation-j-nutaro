"""
``TankEventListener`` — §2.4 / Eq. (2.33): accumulate motor dissipated energy from
``state_change`` samples on ``TankPhysics`` (C++ listing in the book).
"""

from __future__ import annotations

from typing import Any, Optional, TextIO, Union

from tank_sim.listeners import SimEventListener
from tank_sim.model.atomic import TankPhysics
from tank_sim.model.base import AtomicModel
from tank_sim.model.network import Tank


class TankEventListener(SimEventListener):
    """
    Tracks :math:`E = \\sum_k (t_{k+1}-t_k)(i_{l,k}^2 R_m + i_{r,k}^2 R_m)` when the physics
    atomic model changes state; :meth:`get_power_lost` returns :math:`E / t_M` with :math:`t_M`
    the last sample time (§2.4, Eq. 2.33).
    """

    def __init__(
        self,
        tank: Tank,
        *,
        current_log: Optional[Union[str, TextIO]] = "current.dat",
    ) -> None:
        self._tank = tank
        phy = tank.get_physics()
        self._E: float = 0.0
        self._tl: float = 0.0
        self._il: float = phy.left_motor_current()
        self._ir: float = phy.right_motor_current()
        self._own_file = False
        self._fout: Optional[TextIO]
        if current_log is None:
            self._fout = None
        elif isinstance(current_log, str):
            self._fout = open(current_log, "w", encoding="utf-8")
            self._own_file = True
        else:
            self._fout = current_log
        if self._fout is not None:
            self._fout.write(f"{self._tl} {self._il} {self._ir}\n")

    def close(self) -> None:
        if self._own_file and self._fout is not None:
            self._fout.close()
            self._fout = None
            self._own_file = False

    def output_event(self, model_input: Any, time: float) -> None:
        """Unused for this experiment (book listing)."""
        return

    def state_change(self, model: AtomicModel, time: float) -> None:
        if not isinstance(model, TankPhysics) or model is not self._tank.get_physics():
            return
        phy = self._tank.get_physics()
        rm = phy.get_motor_ohms()
        self._E += (time - self._tl) * (self._il * self._il * rm + self._ir * self._ir * rm)
        self._il = phy.left_motor_current()
        self._ir = phy.right_motor_current()
        self._tl = time
        if self._fout is not None:
            self._fout.write(f"{self._tl} {self._il} {self._ir}\n")

    def get_power_lost(self) -> float:
        """
        Average dissipated power :math:`E / t_M` (Eq. 2.33); :math:`t_M` is the last sample time
        ``_tl`` (may be slightly less than the requested horizon, as in the book).
        """
        if self._tl <= 0.0:
            return 0.0
        return self._E / self._tl
