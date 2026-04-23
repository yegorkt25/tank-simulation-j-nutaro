"""
§2.5 *Summary* (verbatim themes from the book, Ch. 2 tank example).
"""

# Condensed from Nutaro, *Building Software for Simulation*, §2.5 (FIRST EXAMPLE chapter).
SECTION_2_5_SUMMARY = """
This example illustrates three features of the simulation engine developed later in the book:
(1) modular, bottom-up construction of models; (2) separation of the model and its simulator;
and (3) inclusion of discrete-event and continuous components together.

Modular construction: atomic models encapsulate basic behaviors; network models compose them.
Well-decomposed pieces can be built, tested, and maintained in isolation, then combined and
re-tested independently.

Separation of model and simulator: scheduling, routing, integration, and related algorithms
operate on abstract AtomicModel / NetworkModel interfaces without knowing specific dynamics.
The simulator can be tested on simple reference models; the modeler relies on the engine’s
documented class of systems. Engine improvements stay transparent to models, which eases
long-term maintenance.

Hybrid discrete-event and continuous modeling is essential for many engineered systems
(including the tank). Accuracy matters: for an idealized model there should be a correct
outcome checkable without the simulator—so separating the model from the algorithms that
compute its behavior is central to modeling and simulation.
""".strip()
