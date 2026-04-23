"""Fundamental model classes: Figure 2.11 (tank as composed atomic/network models)."""

from __future__ import annotations


class BasicModel:
    """Base class for functional models in the tank simulation (§2.3, Fig. 2.11)."""

    pass


class AtomicModel(BasicModel):
    """A functional model with internal state, transition, and output (§2.1, Fig. 2.11)."""

    pass


class NetworkModel(BasicModel):
    """A model built from interconnected functional models (§2.1, Fig. 2.11)."""

    pass
