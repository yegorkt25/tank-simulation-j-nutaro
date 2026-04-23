# Chapter 2 experiments (tank case study)

This package implements material from **Nutaro**, *Building Software for Simulation*, **Chapter 2** (“First example: simulating a robotic tank”), especially **§2.4 Experiments** and the themes of **§2.5 Summary**.

The interactive driver / UDP loop lives elsewhere (`SimControl`, `Display`). Here we only describe **batch-style** experiments that reuse the same **model** and **simulator** stack (Fig. 2.10–2.11 in the book).

---

## What §2.4 is for

In the book, §2.4 motivates choosing a **PWM / interrupt frequency** for the onboard computer:

1. **Upper bound** — With the CPU doing nothing but the interrupt handler, Eq. (2.32) gives a very high limiting frequency (on the order of hundreds of kHz); at that point the machine cannot service driver commands, so the tank is not *controllable* in practice.

2. **Lower bound (this code)** — Simulate the tank at a chosen frequency, hold fixed **left/right duties** (throttles), and **measure average electrical power dissipated in the motors** over a few seconds. Repeating for several frequencies supports picking a frequency where higher rates do not meaningfully improve efficiency while the computer still has time for packets.

The Python port follows the same **structure** as the book’s C++ `main`: build a `Tank`, wrap it in a `Simulator`, attach a `TankEventListener`, inject a command at \(t = 0\), then step discrete events until the horizon (default **3 s**).

---

## How the power experiment works

### 1. Frequency → machine cycles `N`

The book relates approximate **voltage waveform frequency** \(f_e\) (Hz) to the interrupt parameter **`N`** (machine cycles between handler invocations) by **Eq. (2.32)**:

\[
f_e \approx \frac{10^6}{3.46 + 0.426\,N}
\]

This repo exposes:

- `voltage_frequency_hz(N)` — forward direction.
- `machine_cycles_n_for_voltage_frequency_hz(freq_hz)` — **inverse** (rounded integer `N ≥ 1`) so you can pass a **target** frequency from the command line, as in the book’s experiment driver.

The `Tank` is built with `Computer(machine_cycles_n=N)` so the interrupt model matches that frequency (up to rounding).

### 2. Command at time zero

The experiment injects a **`CommandPacket`** (left/right throttle in \([0,1]\), same semantics as the UDP case study) at the first `Simulator.compute_next_state` call, which corresponds to enqueueing the driver’s duty command at simulation start.

### 3. Discrete-event loop

`Simulator.run_until(duration_s)` repeats:

1. `compute_next_output` — listener `output_event` (unused in this experiment).
2. `compute_next_state(None)` — advance the coupled **computer + physics** to the next scheduled interrupt-related time, integrate continuous dynamics over that slice, then notify listeners with `state_change` for each atomic submodel.

That mirrors the book’s `while (nextEventTime() <= 3.0) execNextEvent()`.

### 4. Energy and average power (Eq. 2.33)

**`TankEventListener`** implements the book’s `TankEventListener` idea:

- Whenever the **`TankPhysics`** atomic model is notified of a state change at time \(t_k\), it adds a rectangle to the dissipated-energy sum:

  \[
  E \mathrel{+}= (t_k - t_{k-1})\bigl(i_{\ell,k-1}^2 R_m + i_{r,k-1}^2 R_m\bigr)
  \]

  using the **previous** sample currents over the elapsed interval (piecewise-constant approximation), matching Eq. **(2.33)** in the text.

- **`get_power_lost()`** returns \(E / t_M\), where \(t_M\) is the time of the **last** sample (the book notes \(t_M\) may be slightly below the requested horizon, depending on stepping).

Optionally, each sample is appended to **`current.dat`** as three columns: `time`, `i_left`, `i_right` (same role as in the listing). Pass `current_log=None` to `TankEventListener` (or `current_dat=None` to `run_power_dissipation_experiment`) to skip the file.

### 5. Runtime (Python)

A full **3 s** run executes a large number of micro-scale interrupt transitions and RK4 substeps. Expect **on the order of one to two minutes** for a typical frequency on a normal laptop. For quick checks, call `run_power_dissipation_experiment(..., duration_s=1e-3)` (or similar) from Python.

---

## Running the CLI

From the project root (or any directory on `PYTHONPATH`):

```bash
python -m tank_sim.experiments.power_dissipation <freq_hz> <left_throttle> <right_throttle>
```

Example:

```bash
python -m tank_sim.experiments.power_dissipation 7400 0.5 0.5
```

- **Stdout:** two numbers — the requested `freq_hz` (as passed in) and the reported **average lost power** (watts), same spirit as the book’s `cout << freq << " " << l->getPowerLost()`.
- **Side effect:** creates **`current.dat`** in the current working directory unless you use the API below with `current_dat=None`.

---

## Programmatic use

```python
from tank_sim.experiments.power_dissipation import run_power_dissipation_experiment

fe_hz, power_w = run_power_dissipation_experiment(
    7400.0,
    0.5,
    0.5,
    duration_s=3.0,
    current_dat=None,  # omit current.dat
)
# fe_hz is the frequency implied by the rounded N; power_w is get_power_lost().
```

You can also attach **`TankEventListener`** yourself to a `Simulator` driving a custom `Tank` if you build a different scenario but want the same energy accounting.

---

## §2.5 summary in code

A short prose summary of the book’s §2.5 (modular models, separation of model vs simulator, hybrid discrete/continuous systems) lives in:

`chapter2_section_25.py` → **`SECTION_2_5_SUMMARY`**

```python
from tank_sim.experiments.chapter2_section_25 import SECTION_2_5_SUMMARY
print(SECTION_2_5_SUMMARY)
```

It is also re-exported from `tank_sim` for convenience.

---

## Files in this folder

| File | Role |
|------|------|
| `tank_event_listener.py` | `TankEventListener` — `SimEventListener` for motor dissipation and optional `current.dat`. |
| `power_dissipation.py` | §2.4 experiment driver and `python -m` entry point. |
| `chapter2_section_25.py` | `SECTION_2_5_SUMMARY` text. |
| `__init__.py` | Package exports; `run_power_dissipation_experiment` is loaded lazily so `python -m tank_sim.experiments.power_dissipation` behaves cleanly. |

For the rest of the tank stack (physics, computer, UDP, interactive `SimControl`), see the parent `tank_sim` package and its modules.
