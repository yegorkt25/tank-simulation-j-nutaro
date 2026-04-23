"""Constants for §2.2.4 (Figs. 2.5–2.6, 2.7, Eq. 2.32)."""

from __future__ import annotations

# Interrupt handler: timing (seconds)
# §2.2.4, Fig. 2.6: End interrupt 0.432 · 10^−6 s, gap before next Start: 0.0533 N · 10^−6 s
T_END_INTERRUPT: float = 0.432e-6
TAU_MACHINE_S: float = 0.0533e-6
COUNTER_INCR: int = 32
COUNTER_MASK: int = 255
BATTERY_V: float = 7.2

# Packet service (seconds); §2.2.4: 1.6 ms
SERVICE_TIME: float = 0.0016
PACKET_PAYLOAD_FORMAT = "§2.2.4: 10-byte UDP, two FP values + 2 other bytes; model: duty left/right in [0,1]."
PACKET_SIZE: int = 10


def interrupt_period_s(machine_cycles_n: int) -> float:
    """
    Full period of one start→end cycle plus gap, §2.2.4, Fig. 2.5/2.6:
    ``(0.432 + 0.0533 N) · 10^−6`` s (text between Start and next Start, without averaging).
    The book also gives eight calls per full voltage period (Fig. 2.5) — the overall
    PWM period is 8·(0.432·10^−6 + 0.0533·N·10^−6) (same section).
    """
    return T_END_INTERRUPT + TAU_MACHINE_S * float(machine_cycles_n)


def voltage_frequency_hz(machine_cycles_n: int) -> float:
    """
    Equation (2.32), §2.2.4: ``f_e ≈ 10^6 / (3.46 + 0.426 N)`` Hz
    (approx. frequency of the *voltage* waveform from the interrupt / counter model).
    """
    n = float(machine_cycles_n)
    return 1.0e6 / (3.46 + 0.426 * n)


def machine_cycles_n_for_voltage_frequency_hz(target_hz: float) -> int:
    """
    Integer ``N`` (machine cycles between interrupt handler invocations, §2.2.4) that inverts
    Eq. (2.32) for a target voltage frequency *target_hz* (§2.4 experiments).
    """
    if target_hz <= 0.0:
        raise ValueError("target_hz must be positive")
    n = (1.0e6 / float(target_hz) - 3.46) / 0.426
    return max(1, int(round(n)))
