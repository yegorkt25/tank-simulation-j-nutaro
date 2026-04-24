# Pygame visualization

Top-down view of the tank **model outputs** driven by the same **`SimControl`** loop as the headless experimental frame (§2.3).

## Quick start

```bash
pip install pygame   # or: see ../requirements.txt
python -m tank_sim.viz
```

- **`W` / `S`** — forward / reverse (both tracks; duty from `wasd_drive_duty`, default ~0.42).  
- **`A` / `D`** — with `W` or `S`: steer (differential throttle). With neither: slow pivot (one track forward, one reverse).  
- **`W`+`S` together** — coast (zero duty).  
- **`q`** — quit  
- **`r`** — reset tank (`Tank` + trajectory)  
- **`+` / `-`** — decrease / increase interrupt `N` (motor voltage frequency, Eq. 2.32)  

Driving uses **`pygame.key.get_pressed()`** each frame and sends a **`CommandPacket`** only when the command changes (same logical path as UDP packets in `SimControl.run`).

With **`--no-realtime`**, the loop does not sleep (useful for automated smoke tests, e.g. with `SDL_VIDEODRIVER=dummy`).

## Code layout

| Module | Purpose |
|--------|---------|
| `pygame_display.py` | `PygameDisplay` — subclasses `Display`, implements `poll_events` / `draw`. |
| `run.py` | Wires `PygameDisplay` → `SimControl(display=…)` and `bind` for HUD. |
| `__main__.py` | CLI entry: `python -m tank_sim.viz`. |

## What **+ / −** changes (this is *not* gas)

The keys **+** and **−** adjust the interrupt’s **machine-cycle gap `N`** and therefore the approximate **motor-voltage (PWM) frequency `f_e` Hz** in **Eq. (2.32)**. That is a **time scale inside the computer model** (how often the counter / PWM is updated), **not** a throttle. Throttle is **WASD** (or a UDP `CommandPacket` in a wired-up driver).

WASD changes are applied with **replace_queue=True** so the packet **FIFO (§2.2.4)** from many key events does not delay the command you *just* pressed; strict FIFO is kept for the normal **UDP** path in `SimControl` (one datagram = one new packet).

## How this connects to the model

See **[MODEL_TO_2D.md](MODEL_TO_2D.md)** for the mapping from `Tank` state, `Simulator.advance_to`, and motor voltages to screen coordinates and the HUD.
