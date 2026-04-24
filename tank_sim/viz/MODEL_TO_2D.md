# How the simulation model maps to the 2D view

This document ties **Nutaro Ch. 2** concepts and this codebase to the **pygame** top-down window (`tank_sim.viz`).

## Roles (Fig. 2.10)

| Piece | In the book | In code | What the window uses |
|--------|-------------|---------|------------------------|
| **Model** | Tank (computer + physics) | `Tank` | Pose `(x, y, θ)`, motor voltages `(e_l, e_r)` |
| **Simulator** | Advances model, listeners | `Simulator` | `advance_to` each frame; optional `SimEventListener` |
| **Experimental frame** | Driver, display, network | `SimControl` | Main loop: UDP → advance → **display** |
| **Display** | Operator view | `Display` / **`PygameDisplay`** | `set_tank_state` / `draw` / `poll_events` |

The **model does not know about pygame**. Only `SimControl` pushes **already computed** outputs into the display interface from §2.3.

## Data flow each frame

1. **`SimControl.run`** polls **`PygameDisplay.poll_events`** → keyboard → `DisplayEventListener` on `SimControl` (`q`, `r`, `+`, `-`), and **WASD** → **`Tank.enqueue_command(CommandPacket(...))`** when the implied duties change.
2. Pending **UDP** packets (if any) are decoded and passed to **`Tank.enqueue_command`** (motor duties).
3. **`Simulator.advance_to(t + Δt)`** advances the **coupled** computer and continuous physics to the same simulation time `t` (hybrid co-simulation as in §2.2.5 / §2.3).
4. **`display.set_tank_state(self.tank.pose())`** passes the physics **output** the operator is meant to see: **`(x, y, θ)`** from §2.2.3 / Fig. 2.4.
5. **`display.draw()`** turns that pose (and optional HUD fields read from `SimControl`) into pixels.

So the 2D view is driven **only** by outputs that already exist for the driver: position, heading, and (in the HUD) applied motor voltages and clock time.

## World axes and heading

The **physics** state uses **plan** coordinates:

- **`x`, `y`** — position in the ground plane (meters).
- **`θ`** — heading used in the kinematic relations **ẋ = v sin θ**, **ẏ = v cos θ** (Eqs. 2.23–2.24 in the text).

We treat the **mathematical** ground plane as **x to the right** and **y up**. Pygame’s **y increases downward**, so the view applies a **vertical flip** when converting world `(x, y)` to screen coordinates.

The **tank glyph** is a simple triangle:

- The **nose** points along the same direction as motion when driving forward: unit vector **(sin θ, cos θ)** in the *world* frame (consistent with the derivatives above).
- The hull size in meters is a **visual scale only** (not Table 2.1 hull geometry); it is chosen so the robot is readable next to the grid.

## Trail

Each time **`draw`** runs with a valid pose, the current **`(x, y)`** is appended to a bounded deque. That is a **history of the model’s reported position**, not a separate dynamical system. On **reset** (`r`), `clear_stored_traj` clears that history; the new `Tank` starts again from the default origin.

## HUD (time, frequency, voltages)

**Simulation time** comes from **`Tank.t`**, the common clock after **`Tank.advance`**.

**`f_e`** is the approximate voltage frequency from **Eq. (2.32)** via **`SimControl.freq`** (derived from interrupt parameter **`N`**).

**`e_l`, `e_r`** come from **`Tank.motor_voltages()`** — the piecewise voltages from the **computer** block (Fig. 2.9) that are **inputs** to the physics. They are shown so you can relate PWM behavior to motion.

## WASD (keyboard driver)

`PygameDisplay` samples **W A S D** via **`pygame.key.get_pressed()`** after SDL events and maps them to **`CommandPacket`** (duties in \([0,1]\) and per-track forward/reverse flags), then **`SimControl.tank.enqueue_command`**. That is the same intake as UDP-decoded packets, so the **model** still only sees **operator-style** motor commands; pygame is just a second driver implementation.

The mapping (forward / reverse / steer / pivot) is a **small game-style heuristic**, not from the book. Adjust **`wasd_drive_duty`** and **`wasd_turn_delta`** on **`PygameDisplay`** if you want softer or stronger inputs. On **`r`** (reset), **`clear_stored_traj`** clears the last sent WASD signature so held keys enqueue again for the new **`Tank`**.

## What is *not* drawn

- Full **11-state** physics (track forces, motor currents, etc.) is integrated internally but **not** overlaid by default (you could extend `PygameDisplay` or add a `SimEventListener` to plot them).
- The **interrupt timeline** (Start/End events) is finer than one display frame; the window shows **snapshots every `time_step`**, which matches the book’s idea of periodic display updates (e.g. 20 ms).

## Running

```bash
pip install pygame
python -m tank_sim.viz
```

Use **`q`** to quit, **`r`** to reset the tank, **`+` / `-`** to change **`N`** (and thus **`f_e`**), **WASD** to drive locally. Send **UDP command packets** through the in-memory **`UDPSocket`** queue only if you extend the app to enqueue datagrams (the stock pygame entry point does not open a UDP port).
