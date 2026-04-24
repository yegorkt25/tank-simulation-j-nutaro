"""Run ``SimControl`` with :class:`~tank_sim.viz.pygame_display.PygameDisplay`."""

from __future__ import annotations

from typing import Optional

from tank_sim.sim_control import SimControl
from tank_sim.viz.pygame_display import PygameDisplay


def run_pygame_visualization(
    *,
    time_step: float = 0.02,
    use_wall_clock: bool = True,
    physics_substep: Optional[float] = None,
    max_iterations: Optional[int] = None,
) -> None:
    """
    Build ``PygameDisplay``  ``SimControl`` (with ``display=``), bind HUD, run until quit.

    * ``use_wall_clock`` — ``True`` recommended so the window matches real time.
    * If ``physics_substep`` is omitted, a finer default than the generic ``SimControl`` is
      used to stabilise the coupled ODE during local keyboard driving.
    """
    pg = PygameDisplay()
    ctrl = SimControl(display=pg)
    pg.bind(ctrl)
    if physics_substep is None:
        physics_substep = max(5e-7, time_step / 50.0)
    try:
        ctrl.run(
            time_step=time_step,
            use_wall_clock=use_wall_clock,
            physics_substep=physics_substep,
            max_iterations=max_iterations,
        )
    finally:
        pg.shutdown()
