"""
§2.4 *Experiments*: inject duties at :math:`t=0`, run discrete steps for 3 s, report average
motor dissipated power (Eq. 2.33) — same structure as the book’s ``main``.
"""

from __future__ import annotations

import sys

from tank_sim.computer.constants import (
    machine_cycles_n_for_voltage_frequency_hz,
    voltage_frequency_hz,
)
from tank_sim.experiments.tank_event_listener import TankEventListener
from tank_sim.model.network import Computer, Tank
from tank_sim.simulator import Simulator
from tank_sim.udp import CommandPacket


def run_power_dissipation_experiment(
    freq_hz: float,
    left_throttle: float,
    right_throttle: float,
    *,
    duration_s: float = 3.0,
    current_dat: str | None = "current.dat",
) -> tuple[float, float]:
    """
    Run the §2.4 power experiment. *freq_hz* is the requested voltage frequency (Eq. 2.32).

    Returns ``(f_e_hz, average_power_w)`` where *f_e_hz* is the frequency implied by the
    integer ``N`` used after rounding (may differ slightly from *freq_hz*).
    """
    n = machine_cycles_n_for_voltage_frequency_hz(freq_hz)
    fe = voltage_frequency_hz(n)
    tank = Tank(computers=[Computer(machine_cycles_n=n)])
    sim = Simulator(tank)
    listener = TankEventListener(tank, current_log=current_dat)
    try:
        sim.add_event_listener(listener)
        sim.compute_next_state(
            CommandPacket(left_throttle=left_throttle, right_throttle=right_throttle)
        )
        sim.run_until(duration_s)
        return fe, listener.get_power_lost()
    finally:
        listener.close()


def main(argv: list[str] | None = None) -> int:
    if argv is None:
        argv = sys.argv[1:]
    if len(argv) != 3:
        print("freq left_throttle right_throttle", file=sys.stderr)
        return 2
    freq = float(argv[0])
    left_p = float(argv[1])
    right_p = float(argv[2])
    _, power = run_power_dissipation_experiment(freq, left_p, right_p)
    print(freq, power)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
