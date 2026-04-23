"""
Onboard *computer* (§2.2.4): interrupt PWM (Figs. 2.5–2.6) and packet server (Fig. 2.7) wired as Fig. 2.8.
"""

from tank_sim.computer.constants import (
    BATTERY_V,
    COUNTER_INCR,
    COUNTER_MASK,
    PACKET_SIZE,
    SERVICE_TIME,
    TAU_MACHINE_S,
    T_END_INTERRUPT,
    interrupt_period_s,
    machine_cycles_n_for_voltage_frequency_hz,
    voltage_frequency_hz,
)
from tank_sim.computer.coupled import CoupledComputer
from tank_sim.computer.handler import InterruptHandler
from tank_sim.computer.motor_config import (
    DIR_FORWARD,
    DIR_OFF,
    DIR_REVERSE,
    MotorRegisters,
    switch_s,
    voltage_for_switch,
)
from tank_sim.computer.packet_processing import PacketProcessing

__all__ = [
    "BATTERY_V",
    "COUNTER_INCR",
    "COUNTER_MASK",
    "CoupledComputer",
    "DIR_FORWARD",
    "DIR_OFF",
    "DIR_REVERSE",
    "InterruptHandler",
    "MotorRegisters",
    "PACKET_SIZE",
    "PacketProcessing",
    "SERVICE_TIME",
    "TAU_MACHINE_S",
    "T_END_INTERRUPT",
    "switch_s",
    "voltage_for_switch",
    "voltage_frequency_hz",
    "interrupt_period_s",
    "machine_cycles_n_for_voltage_frequency_hz",
]
