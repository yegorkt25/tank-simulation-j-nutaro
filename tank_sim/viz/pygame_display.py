"""
Top-down Pygame view: maps ``Tank`` pose ``(x, y, θ)`` and motor voltages to the screen.
"""

from __future__ import annotations

import math
from collections import deque
from typing import TYPE_CHECKING, Deque, Optional

import pygame

from tank_sim.display import Display
from tank_sim.udp import CommandPacket

if TYPE_CHECKING:
    from tank_sim.sim_control import SimControl


def _world_forward(theta: float) -> tuple[float, float]:
    """Unit vector along the tank's velocity heading (matches ``x' = v sin θ``, ``y' = v cos θ``)."""
    return (math.sin(theta), math.cos(theta))


def _world_perp_left(theta: float) -> tuple[float, float]:
    """Left-hand unit normal in the same world frame as :func:`_world_forward`."""
    return (-math.cos(theta), math.sin(theta))


class PygameDisplay(Display):
    """
    Renders the tank in **plan view**: world *x* right, *y* up (math axes); screen *y* is flipped.
    Camera follows ``(x, y)``. Trail, HUD (sim time, ``f_e``, motor voltages), keys **q r + -**,
    and **WASD** keyboard driving (``CommandPacket`` into the tank, same path as UDP commands).
    """

    def __init__(
        self,
        *,
        width: int = 960,
        height: int = 720,
        pixels_per_meter: float = 220.0,
        trail_max: int = 6000,
        body_length_m: float = 0.18,
        body_width_m: float = 0.14,
        wasd_drive_duty: float = 0.32,
        wasd_turn_delta: float = 0.14,
    ) -> None:
        super().__init__()
        self._width = int(width)
        self._height = int(height)
        self._ppm = float(pixels_per_meter)
        self._trail: Deque[tuple[float, float]] = deque(maxlen=int(trail_max))
        self._L = float(body_length_m)
        self._W = float(body_width_m)
        self._sim: Optional[SimControl] = None
        self._pg_ready = False
        self._screen: Optional[pygame.Surface] = None
        self._font: Optional[pygame.font.Font] = None
        self._bg = (18, 22, 28)
        self._trail_color = (80, 120, 160)
        self._hull_color = (200, 90, 70)
        self._grid_color = (40, 48, 58)
        self._wasd_drive = max(0.0, min(1.0, float(wasd_drive_duty)))
        self._wasd_turn = max(0.0, min(1.0, float(wasd_turn_delta)))
        self._last_wasd_sig: tuple[float, float, bool, bool] | None = None
        # If both A and D are held (pivot), prefer the *last* key down so we are not dead in the water.
        self._turn_latch: str = "a"

    def bind(self, sim_control: SimControl) -> None:
        """Provide ``SimControl`` for HUD (time, frequency, voltages). Call once after ``SimControl`` exists."""
        self._sim = sim_control

    def _ensure_pygame(self) -> None:
        if self._pg_ready:
            return
        pygame.init()
        pygame.display.set_caption("Tank Sim — pygame (WASD drive | q r +/-)")
        self._screen = pygame.display.set_mode((self._width, self._height))
        self._font = pygame.font.Font(None, 22)
        self._pg_ready = True

    def world_to_screen(self, wx: float, wy: float, cam_x: float, cam_y: float) -> tuple[int, int]:
        if not all(math.isfinite(v) for v in (wx, wy, cam_x, cam_y)):
            return (self._width // 2, self._height // 2)
        sx = self._width * 0.5 + (wx - cam_x) * self._ppm
        sy = self._height * 0.5 - (wy - cam_y) * self._ppm
        if not (math.isfinite(sx) and math.isfinite(sy)):
            return (self._width // 2, self._height // 2)
        return (int(round(sx)), int(round(sy)))

    def clear_stored_traj(self) -> None:
        """Clear path history on reset; re-send WASD command after ``SimControl`` rebuilds the ``Tank``."""
        self._trail.clear()
        self._last_wasd_sig = None

    def poll_events(self) -> None:
        self._ensure_pygame()
        assert self._screen is not None
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                for L in self._listeners:
                    L.quit()
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_a:
                    self._turn_latch = "a"
                elif event.key == pygame.K_d:
                    self._turn_latch = "d"
                ch: str | None = None
                uni = event.unicode or ""
                key = event.key
                plus_keys = [pygame.K_PLUS, pygame.K_EQUALS]
                if hasattr(pygame, "K_KP_PLUS"):
                    plus_keys.append(pygame.K_KP_PLUS)
                minus_keys = [pygame.K_MINUS]
                if hasattr(pygame, "K_KP_MINUS"):
                    minus_keys.append(pygame.K_KP_MINUS)
                # Scancode first (unicode is often empty on keypad / Wayland); then unicode fallbacks.
                if key == pygame.K_q or (len(uni) == 1 and uni.lower() == "q"):
                    ch = "q"
                elif key == pygame.K_r or (len(uni) == 1 and uni.lower() == "r"):
                    ch = "r"
                elif key in plus_keys:
                    ch = "+"
                elif key in minus_keys:
                    ch = "-"
                elif len(uni) == 1 and uni in "+=":
                    ch = "+" if uni == "+" else "="
                elif len(uni) == 1 and uni in ("-", "\u2212", "\u2013", "\u2014"):
                    ch = "-"
                if ch:
                    self.inject_key(ch)
        self._apply_wasd_throttle()
        super().poll_events()

    def _wasd_command(self, w: bool, a: bool, s: bool, d: bool) -> tuple[float, float, bool, bool]:
        """
        Map held WASD to (left_duty, right_duty, left_forward, right_forward).

        * **W** — forward both; **S** — reverse both; **W+S** — coast (zero duty).
        * **A / D** while moving — differential (steer); **A** or **D** alone — slow pivot
          (one tread forward, one reverse; tank keeps spinning while held, like a real
          differential skid steer).
        * If **A** and **D** with no W/S, the **last** of A/D down wins (avoids a dead
          “both pressed” state). With **W** or **S**, A+D cancels steering (go straight).
        """
        if a and d and not w and not s:
            if self._turn_latch == "a":
                d = False
            else:
                a = False
        fr = self._wasd_drive
        tr = self._wasd_turn
        lt = 0.0
        rt = 0.0
        lf = True
        rf = True

        forward = w and not s
        backward = s and not w

        if forward:
            lt = rt = fr
        elif backward:
            lt = rt = fr
            lf = rf = False
        elif a and not d:
            # Gentle pivot: avoid huge ω from equal-and-opposite full battery.
            pv = min(0.22, fr * 0.5)
            lt = rt = pv
            lf, rf = False, True
        elif d and not a:
            pv = min(0.22, fr * 0.5)
            lt = rt = pv
            lf, rf = True, False

        if w and s:
            lt = rt = 0.0
            lf = rf = True

        if forward or backward:
            # Do not apply opposite steer keys at once (avoids fighting / odd duty spikes).
            if a and not d:
                lt = max(0.0, lt - tr)
                rt = min(1.0, rt + tr)
            elif d and not a:
                lt = min(1.0, lt + tr)
                rt = max(0.0, rt - tr)

        lt = max(0.0, min(1.0, lt))
        rt = max(0.0, min(1.0, rt))
        return lt, rt, lf, rf

    def _apply_wasd_throttle(self) -> None:
        if self._sim is None or not self._pg_ready:
            return
        keys = pygame.key.get_pressed()
        w, a, s, d = keys[pygame.K_w], keys[pygame.K_a], keys[pygame.K_s], keys[pygame.K_d]
        if not (w or a or s or d):
            sig = (0.0, 0.0, True, True)
        else:
            sig = self._wasd_command(w, a, s, d)
        if sig == self._last_wasd_sig:
            return
        self._last_wasd_sig = sig
        lt, rt, lf, rf = sig
        self._sim.tank.enqueue_command(
            CommandPacket(
                left_throttle=lt,
                right_throttle=rt,
                left_forward=lf,
                right_forward=rf,
            ),
            replace_queue=True,
        )

    def draw(self) -> None:
        self._ensure_pygame()
        assert self._screen is not None and self._font is not None
        surf = self._screen
        surf.fill(self._bg)

        pose = self._tank_pose
        if pose is not None:
            x, y, th = pose
            if math.isfinite(x) and math.isfinite(y):
                self._trail.append((x, y))
            cam_x, cam_y = (x, y) if math.isfinite(x) and math.isfinite(y) else (0.0, 0.0)
        else:
            cam_x, cam_y = 0.0, 0.0

        self._draw_grid(surf, cam_x, cam_y)

        if len(self._trail) >= 2:
            pts = []
            for px, py in self._trail:
                if not (math.isfinite(px) and math.isfinite(py)):
                    continue
                pts.append(self.world_to_screen(px, py, cam_x, cam_y))
            if len(pts) >= 2:
                pygame.draw.lines(surf, self._trail_color, False, pts, 2)

        if pose is not None:
            x, y, th = pose
            th = th if math.isfinite(th) else 0.0
            th = (th + math.pi) % (2.0 * math.pi) - math.pi
            hx, hy = _world_forward(th)
            px, py = _world_perp_left(th)
            nose = (x + 0.55 * self._L * hx, y + 0.55 * self._L * hy)
            rear_c = (x - 0.45 * self._L * hx, y - 0.45 * self._L * hy)
            rl = (rear_c[0] + 0.5 * self._W * px, rear_c[1] + 0.5 * self._W * py)
            rr = (rear_c[0] - 0.5 * self._W * px, rear_c[1] - 0.5 * self._W * py)
            poly = [
                self.world_to_screen(nose[0], nose[1], cam_x, cam_y),
                self.world_to_screen(rl[0], rl[1], cam_x, cam_y),
                self.world_to_screen(rr[0], rr[1], cam_x, cam_y),
            ]
            pygame.draw.polygon(surf, self._hull_color, poly)
            pygame.draw.polygon(surf, (40, 40, 40), poly, 2)

        self._draw_hud(surf)

        pygame.display.flip()

    def _draw_grid(self, surf: pygame.Surface, cam_x: float, cam_y: float) -> None:
        step = 0.5
        span_m = max(self._width, self._height) / self._ppm * 0.55
        i0 = int(math.floor((cam_x - span_m) / step))
        i1 = int(math.ceil((cam_x + span_m) / step))
        j0 = int(math.floor((cam_y - span_m) / step))
        j1 = int(math.ceil((cam_y + span_m) / step))
        for i in range(i0, i1 + 1):
            wx = i * step
            p1 = self.world_to_screen(wx, cam_y - span_m, cam_x, cam_y)
            p2 = self.world_to_screen(wx, cam_y + span_m, cam_x, cam_y)
            pygame.draw.line(surf, self._grid_color, p1, p2, 1)
        for j in range(j0, j1 + 1):
            wy = j * step
            p1 = self.world_to_screen(cam_x - span_m, wy, cam_x, cam_y)
            p2 = self.world_to_screen(cam_x + span_m, wy, cam_x, cam_y)
            pygame.draw.line(surf, self._grid_color, p1, p2, 1)

    def _draw_hud(self, surf: pygame.Surface) -> None:
        assert self._font is not None
        lines: list[str] = [
            "WASD: W/S Fwd/Rev, A/D steer; pivot = spin in place (release keys to stop)",
        ]
        sim = self._sim
        if sim is not None:
            el, er = sim.tank.motor_voltages()
            n = sim.tank.primary_computer.interrupt_handler.N
            lines.append(
                f"t = {sim.tank.t:.3f} s  |  N = {n}  (interrupt gap machine cycles)  f_e ≈ {sim.freq:.0f} Hz"
            )
            lines.append(
                "+ / − : change N → PWM voltage frequency (Eq. 2.32, §2.2.4) — not throttle"
            )
            lines.append(f"e_l = {el:.3f} V   e_r = {er:.3f} V")
        y = 8
        for line in lines:
            tex = self._font.render(line, True, (220, 224, 230))
            surf.blit(tex, (10, y))
            y += 24

    def shutdown(self) -> None:
        if self._pg_ready:
            pygame.quit()
            self._pg_ready = False
            self._screen = None
            self._font = None
