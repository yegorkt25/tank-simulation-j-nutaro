"""Pygame (and future) visualization for the tank experimental frame."""

from __future__ import annotations

from typing import Any

__all__ = ["PygameDisplay", "run_pygame_visualization"]


def __getattr__(name: str) -> Any:
    if name == "PygameDisplay":
        from tank_sim.viz.pygame_display import PygameDisplay

        return PygameDisplay
    if name == "run_pygame_visualization":
        from tank_sim.viz.run import run_pygame_visualization

        return run_pygame_visualization
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
