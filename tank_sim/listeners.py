"""``SimEventListener`` and ``DisplayEventListener`` (Fig. 2.10, §2.3)."""

from __future__ import annotations

import abc
from typing import Any

from tank_sim.model.base import AtomicModel


class SimEventListener(abc.ABC):
    """Notified when a model changes state or produces output (``Simulator`` callbacks, §2.3)."""

    @abc.abstractmethod
    def output_event(self, model_input: Any, time: float) -> None:
        ...

    @abc.abstractmethod
    def state_change(self, model: AtomicModel, time: float) -> None:
        ...


class DisplayEventListener(abc.ABC):
    """Display input / control (quit, reset, frequency; ``pollEvents`` in §2.3)."""

    @abc.abstractmethod
    def reset(self) -> None:
        ...

    @abc.abstractmethod
    def quit(self) -> None:
        ...

    @abc.abstractmethod
    def increase_freq(self) -> None:
        ...

    @abc.abstractmethod
    def decrease_freq(self) -> None:
        ...
