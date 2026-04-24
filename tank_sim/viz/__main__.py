"""``python -m tank_sim.viz`` — pygame top-down visualization."""

from __future__ import annotations

import argparse

from tank_sim.viz.run import run_pygame_visualization


def main() -> int:
    p = argparse.ArgumentParser(description="Pygame top-down tank visualization (§2.3 experimental frame).")
    p.add_argument(
        "--step",
        type=float,
        default=0.02,
        help="Simulation time advance per frame (s), default 0.02",
    )
    p.add_argument(
        "--no-realtime",
        action="store_true",
        help="Do not sleep per frame (run as fast as possible; useful for headless smoke tests)",
    )
    p.add_argument(
        "--max-iter",
        type=int,
        default=None,
        help="Stop after this many steps (for tests)",
    )
    args = p.parse_args()
    run_pygame_visualization(
        time_step=args.step,
        use_wall_clock=not args.no_realtime,
        max_iterations=args.max_iter,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
