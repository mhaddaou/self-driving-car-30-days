"""
Day 05 / 30 — Self-Driving Car From Zero: Smooth PID Steering Controller
-----------------------------------------------------------------------
Upgrades Day 04's 4-line if/else bang-bang autopilot into a continuous PD
(Proportional + Derivative) controller:

    error   = right_dist - left_dist
    d_error = error - prev_error
    steer   = Kp * error + Kd * d_error

Press 1, 2, or 3 live to compare:
    1 : PD SMOOTH CONTROLLER (Kp=0.0075, Kd=0.14) — carves curves at 120 km/h with 0 crashes!
    2 : P-ONLY HIGH-SPEED BUG (Kp=0.055, Kd=0.0)  — undamped spring oscillation -> crash!
    3 : DAY 04 IF/ELSE BANG-BANG (±100%)          — drunk ping-pong wobble -> crash!

Controls:
    1 / 2 / 3   : Switch Controller Mode
    SPACE / TAB : Toggle between Autopilot and Manual Drive
    UP / W      : Accelerate (Manual mode)
    DOWN / S    : Brake / Reverse (Manual mode)
    LEFT / A    : Steer Left (Manual mode)
    RIGHT / D   : Steer Right (Manual mode)
    R           : Reset Car Position
    ESC         : Quit
"""

import math
import random
from pathlib import Path

import pygame

WIDTH, HEIGHT = 1100, 740
FPS = 60

ROOT = Path(__file__).resolve().parent.parent
CAR_SPRITE_PATH = ROOT / "assets" / "supercar_topdown.png"

RAY_ANGLES = [-60, -30, 0, 30, 60]
MAX_RAY_DIST = 340.0

MODE_PD = "pd"
MODE_PBUG = "pbug"
MODE_IFELSE = "ifelse"


def autopilot_controller(
    rays: list[tuple[float, float, float, bool]],
    prev_error: float,
    mode: str,
) -> tuple[float, float, float, float, float, float]:
    """
    Day 05 Core Controller:
    Returns (accel, steer_cmd, error, p_term, d_term, d_error).
    """
    left_dist = min(rays[0][2], rays[1][2])
    right_dist = min(rays[3][2], rays[4][2])
    error = right_dist - left_dist
    d_error = error - prev_error

    if mode == MODE_PD:
        kp, kd = 0.0075, 0.14
        p_term = kp * error
        d_term = kd * d_error
        steer = max(-1.0, min(1.0, p_term + d_term))
        return 1.0, steer, error, p_term, d_term, d_error

    if mode == MODE_PBUG:
        kp = 0.055
        p_term = kp * error
        steer = max(-1.0, min(1.0, p_term))
        return 1.0, steer, error, p_term, 0.0, d_error

    # Day 04 bang-bang comparison
    steer = 1.0 if left_dist < right_dist else -1.0
    return 1.0, steer, error, steer, 0.0, d_error


def build_oval_circuit(cx: float, cy: float, rx: float, ry: float, half_w: float, steps: int = 180):
    outer, inner, center, lamps, curbs_out, curbs_in = [], [], [], [], [], []
    for i in range(steps):
        t = (i / steps) * math.tau
        x = cx + math.cos(t) * rx + math.cos(3 * t) * 55
        y = cy + math.sin(t) * ry
        t_next = ((i + 1) / steps) * math.tau
        nx_p = cx + math.cos(t_next) * rx + math.cos(3 * t_next) * 55
        ny_p = cy + math.sin(t_next) * ry

        tx, ty = nx_p - x, ny_p - y
        mag = math.hypot(tx, ty) or 1.0
        nx, ny = ty / mag, -tx / mag

        outer.append((x + nx * half_w, y + ny * half_w))
        inner.append((x - nx * half_w, y - ny * half_w))
        center.append((x, y))

        if i % 10 == 0:
            lamps.append((x + nx * (half_w + 78), y + ny * (half_w + 78)))
        if i % 15 == 0:
            lamps.append((x - nx * (half_w + 78), y - ny * (half_w + 78)))

    for i in range(steps):
        j = (i + 1) % steps
        curbs_out.append((outer[i], outer[j], i % 2 == 0))
        curbs_in.append((inner[i], inner[j], i % 2 == 0))

    return {
        "outer": outer,
        "inner": inner,
        "center": center,
        "curbs_out": curbs_out,
        "curbs_in": curbs_in,
        "lamps": lamps,
        "half_w": half_w,
        "half_w_sq": half_w * half_w,
    }


def min_dist_sq_to_center(px: float, py: float, track_center: list[tuple[float, float]]) -> float:
    min_d2 = float("inf")
    for cx, cy in track_center:
        dx = px - cx
        dy = py - cy
        d2 = dx * dx + dy * dy
        if d2 < min_d2:
            min_d2 = d2
    return min_d2


def is_outside_track(px: float, py: float, track_center: list[tuple[float, float]], half_w_sq: float) -> bool:
    return min_dist_sq_to_center(px, py, track_center) > half_w_sq


def cast_lidar_rays(
    x: float,
    y: float,
    car_angle_deg: float,
    track: dict,
) -> list[tuple[float, float, float, bool]]:
    """5-Ray Step Raycasting (8px) + 4-step Binary Search refinement (60 FPS)."""
    results = []
    center = track["center"]
    hw_sq = track["half_w_sq"]

    for offset_deg in RAY_ANGLES:
        rad = math.radians(car_angle_deg + offset_deg)
        dx = math.sin(rad)
        dy = -math.cos(rad)

        step = 8.0
        lo = 0.0
        hi = MAX_RAY_DIST
        hit = False
        d = step
        while d <= MAX_RAY_DIST:
            if is_outside_track(x + dx * d, y + dy * d, center, hw_sq):
                lo = d - step
                hi = d
                hit = True
                break
            d += step

        if hit:
            for _ in range(4):
                mid = (lo + hi) * 0.5
                if is_outside_track(x + dx * mid, y + dy * mid, center, hw_sq):
                    hi = mid
                else:
                    lo = mid
            hit_dist = hi
        else:
            hit_dist = MAX_RAY_DIST

        results.append((x + dx * hit_dist, y + dy * hit_dist, hit_dist, hit))

    return results


def make_radial_glow(radius: int, color: tuple[int, int, int], peak: float = 0.35) -> pygame.Surface:
    surf = pygame.Surface((radius * 2, radius * 2))
    surf.fill((0, 0, 0))
    for r in range(radius, 0, -2):
        ratio = 1.0 - (r / radius)
        intensity = (ratio ** 2.4) * peak
        col = (int(color[0] * intensity), int(color[1] * intensity), int(color[2] * intensity))
        pygame.draw.circle(surf, col, (radius, radius), r)
    return surf


def make_headlight_surface(length: int = 330, spread: int = 120) -> pygame.Surface:
    w, h = spread * 2 + 80, length + 80
    surf = pygame.Surface((w, h))
    surf.fill((0, 0, 0))
    cx, base_y = w // 2, h - 30
    steps = 32
    for s in range(steps):
        f0, f1 = s / steps, (s + 1) / steps
        y0, y1 = int(base_y - f0 * length), int(base_y - f1 * length)
        intensity = ((1.0 - f0) ** 1.8) * 0.36
        col = (int(186 * intensity), int(230 * intensity), int(253 * intensity))
        out0, out1 = int(24 + f0 * (spread - 24)), int(24 + f1 * (spread - 24))
        in0, in1 = int(10 + f0 * 6), int(10 + f1 * 6)
        pygame.draw.polygon(surf, col, [(cx - out0, y0), (cx - in0, y0), (cx - in1, y1), (cx - out1, y1)])
        pygame.draw.polygon(surf, col, [(cx + in0, y0), (cx + out0, y0), (cx + out1, y1), (cx + in1, y1)])
    return surf


class Car:
    def __init__(self, x: float, y: float, angle: float = 0.0):
        self.start_pos = (x, y, angle)
        self.reset()

    def reset(self):
        self.x, self.y, self.angle = self.start_pos
        self.speed = 0.0
        self.max_speed = 10.0  # 120 km/h telemetry scale across Day 05 controller modes
        self.crashed = False
        self.crash_shake = 0.0
        self.steer_cmd = 0.0
        self.wheel_angle = 0.0
        self.wheel_slew = 0.055  # Realistic lock-to-lock steering actuator rate
        self.prev_error = 0.0
        self.trail: list[tuple[float, float]] = []
        self.sparks: list[list[float]] = []

    def update(self, accel: float, steer: float, track: dict, use_inertia: bool = True, max_spd: float | None = None):
        self.steer_cmd = steer
        top_speed = max_spd if max_spd is not None else self.max_speed

        if not self.crashed:
            if accel > 0:
                self.speed = min(top_speed, self.speed + 0.16)
            elif accel < 0:
                self.speed = max(-3.2, self.speed - 0.32)
            else:
                self.speed *= 0.975
                if abs(self.speed) < 0.05:
                    self.speed = 0.0

            if use_inertia:
                delta = max(-self.wheel_slew, min(self.wheel_slew, steer - self.wheel_angle))
                self.wheel_angle += delta
            else:
                self.wheel_angle = steer

            if abs(self.speed) > 0.25:
                self.angle = (self.angle + self.wheel_angle * 3.6 * (1 if self.speed > 0 else -1)) % 360.0

            rad = math.radians(self.angle)
            fx, fy = math.sin(rad), -math.cos(rad)
            rx, ry = math.cos(rad), math.sin(rad)
            self.x += fx * self.speed
            self.y += fy * self.speed

            # True 6-point rotated body collision (front bumper, rear bumper, and all 4 corners!)
            body_points = (
                (self.x + fx * 60.0, self.y + fy * 60.0),                 # Front bumper center
                (self.x + fx * 54.0 - rx * 23.0, self.y + fy * 54.0 - ry * 23.0),  # Front-left
                (self.x + fx * 54.0 + rx * 23.0, self.y + fy * 54.0 + ry * 23.0),  # Front-right
                (self.x - fx * 54.0 - rx * 23.0, self.y - fy * 54.0 - ry * 23.0),  # Rear-left
                (self.x - fx * 54.0 + rx * 23.0, self.y - fy * 54.0 + ry * 23.0),  # Rear-right
                (self.x - fx * 58.0, self.y - fy * 58.0),                 # Rear bumper center
            )
            wall_limit_sq = (track["half_w"] - 4.0) ** 2
            hit_pt = None
            for px, py in body_points:
                if min_dist_sq_to_center(px, py, track["center"]) > wall_limit_sq:
                    hit_pt = (px, py)
                    break

            if hit_pt is not None:
                self.crashed = True
                self.crash_shake = 16.0
                self.speed = 0.0
                hx, hy = hit_pt
                for _ in range(28):
                    ang = random.uniform(0, math.tau)
                    spd = random.uniform(2.5, 9.5)
                    self.sparks.append([hx, hy, math.cos(ang) * spd, math.sin(ang) * spd, 1.0])
        else:
            self.crash_shake *= 0.86

        alive = []
        for sp in self.sparks:
            sp[0] += sp[2]
            sp[1] += sp[3]
            sp[2] *= 0.94
            sp[3] *= 0.94
            sp[4] -= 0.032
            if sp[4] > 0:
                alive.append(sp)
        self.sparks = alive

        if abs(self.speed) > 0.4:
            self.trail.append((self.x, self.y))
            if len(self.trail) > 95:
                self.trail.pop(0)


def ray_color(dist: float, hit: bool) -> tuple[int, int, int]:
    if not hit:
        return (56, 189, 248)
    if dist < 110:
        return (239, 68, 68)
    if dist < 195:
        return (250, 204, 21)
    return (52, 211, 153)


def draw_pid_telemetry_bar(
    screen: pygame.Surface,
    font: pygame.font.Font,
    wheel_angle: float,
    error: float,
    p_term: float,
    d_term: float,
    autopilot: bool,
    mode: str,
):
    bar_w, bar_h = 560, 62
    bx = WIDTH // 2 - bar_w // 2
    by = HEIGHT - 104

    if not autopilot:
        col = (56, 189, 248)
        mode_tag = "MANUAL"
    elif mode == MODE_PD:
        col = (52, 211, 153)
        mode_tag = "PD SMOOTH"
    elif mode == MODE_PBUG:
        col = (239, 68, 68)
        mode_tag = "P-ONLY (Kd=0)"
    else:
        col = (250, 204, 21)
        mode_tag = "IF/ELSE"

    panel = pygame.Surface((bar_w, bar_h), pygame.SRCALPHA)
    pygame.draw.rect(panel, (8, 14, 30, 228), panel.get_rect(), border_radius=12)
    pygame.draw.rect(panel, (*col, 215), panel.get_rect(), 2, border_radius=12)
    screen.blit(panel, (bx, by))

    pct = int(round(wheel_angle * 100))
    sign = "+" if pct > 0 else ""
    lbl_txt = f"STEER: {sign}{pct}% ({mode_tag})   ERR:{error:+5.0f}px   P:{p_term:+.2f}   D:{d_term:+.2f}"
    lbl = font.render(lbl_txt, True, (226, 232, 240))
    screen.blit(lbl, (WIDTH // 2 - lbl.get_width() // 2, by + 8))

    track_x, track_y, track_w, track_h = bx + 20, by + 36, bar_w - 40, 11
    pygame.draw.rect(screen, (30, 41, 59), (track_x, track_y, track_w, track_h), border_radius=5)
    mid_x = track_x + track_w // 2
    pygame.draw.line(screen, (148, 163, 184), (mid_x, track_y - 2), (mid_x, track_y + track_h + 2), 2)

    fill_w = min(track_w // 2, int(abs(wheel_angle) * (track_w // 2)))
    if wheel_angle > 0.01:
        pygame.draw.rect(screen, col, (mid_x, track_y, fill_w, track_h), border_radius=4)
    elif wheel_angle < -0.01:
        pygame.draw.rect(screen, col, (mid_x - fill_w, track_y, fill_w, track_h), border_radius=4)


def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Day 05 / 30 — Smooth PID Steering Controller (Python + Pygame)")
    clock = pygame.time.Clock()

    font_sm = pygame.font.SysFont("monospace", 14, bold=True)
    font_lg = pygame.font.SysFont("monospace", 18, bold=True)

    if CAR_SPRITE_PATH.exists():
        car_img = pygame.transform.smoothscale(
            pygame.image.load(str(CAR_SPRITE_PATH)).convert_alpha(), (72, 144)
        )
    else:
        car_img = pygame.Surface((72, 144), pygame.SRCALPHA)
        pygame.draw.rect(car_img, (56, 189, 248), (8, 8, 56, 128), border_radius=18)

    headlight_img = make_headlight_surface(330, 120)
    lamp_glow = make_radial_glow(110, (56, 189, 248), peak=0.32)
    tail_glow = make_radial_glow(60, (239, 68, 68), peak=0.55)

    track = build_oval_circuit(cx=1200, cy=900, rx=920, ry=620, half_w=170)
    p0 = track["center"][90]
    p1 = track["center"][91]
    start_ang = math.degrees(math.atan2(p1[0] - p0[0], -(p1[1] - p0[1]))) % 360.0
    car = Car(p0[0], p0[1], angle=start_ang)

    autopilot = True
    mode = MODE_PD
    running = True
    last_err = 0.0
    last_p = 0.0
    last_d = 0.0

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_1:
                    mode = MODE_PD
                    autopilot = True
                    car.reset()
                elif event.key == pygame.K_2:
                    mode = MODE_PBUG
                    autopilot = True
                    car.reset()
                elif event.key == pygame.K_3:
                    mode = MODE_IFELSE
                    autopilot = True
                    car.reset()
                elif event.key in (pygame.K_SPACE, pygame.K_TAB):
                    autopilot = not autopilot
                    car.reset()
                elif event.key == pygame.K_r:
                    car.reset()

        rays = cast_lidar_rays(car.x, car.y, car.angle, track)

        if autopilot:
            accel, steer, last_err, last_p, last_d, _ = autopilot_controller(rays, car.prev_error, mode)
            car.prev_error = last_err
            car.update(accel, steer, track, use_inertia=True, max_spd=10.0)
        else:
            keys = pygame.key.get_pressed()
            accel = (1 if (keys[pygame.K_UP] or keys[pygame.K_w]) else 0) - (
                1 if (keys[pygame.K_DOWN] or keys[pygame.K_s]) else 0
            )
            steer = (1 if (keys[pygame.K_RIGHT] or keys[pygame.K_d]) else 0) - (
                1 if (keys[pygame.K_LEFT] or keys[pygame.K_a]) else 0
            )
            last_err = min(rays[3][2], rays[4][2]) - min(rays[0][2], rays[1][2])
            last_p, last_d = float(steer), 0.0
            car.update(accel, steer, track, use_inertia=False, max_spd=7.6)

        screen.fill((5, 8, 18))
        shk_x = random.uniform(-car.crash_shake, car.crash_shake) if car.crash_shake > 0.5 else 0.0
        shk_y = random.uniform(-car.crash_shake, car.crash_shake) if car.crash_shake > 0.5 else 0.0
        cam_x = car.x - WIDTH / 2 + shk_x
        cam_y = car.y - HEIGHT / 2 + shk_y

        def to_screen(wx: float, wy: float) -> tuple[int, int]:
            return int(wx - cam_x), int(wy - cam_y)

        for gx in range(int(cam_x // 90) * 90, int(cam_x + WIDTH + 90), 90):
            pygame.draw.line(screen, (14, 22, 42), (int(gx - cam_x), 0), (int(gx - cam_x), HEIGHT), 1)
        for gy in range(int(cam_y // 90) * 90, int(cam_y + HEIGHT + 90), 90):
            pygame.draw.line(screen, (14, 22, 42), (0, int(gy - cam_y)), (WIDTH, int(gy - cam_y)), 1)

        pygame.draw.polygon(screen, (17, 24, 39), [to_screen(x, y) for x, y in track["outer"]])
        pygame.draw.polygon(screen, (5, 8, 18), [to_screen(x, y) for x, y in track["inner"]])
        center_pts = [to_screen(x, y) for x, y in track["center"]]
        for i in range(0, len(center_pts), 2):
            pygame.draw.line(screen, (148, 163, 184), center_pts[i], center_pts[(i + 1) % len(center_pts)], 3)

        for p1, p2, accent in track["curbs_out"] + track["curbs_in"]:
            if car.crashed:
                col = (239, 68, 68) if accent else (241, 245, 249)
            elif autopilot and mode == MODE_PD:
                col = (52, 211, 153) if accent else (51, 65, 85)
            else:
                col = (56, 189, 248) if accent else (51, 65, 85)
            pygame.draw.line(screen, col, to_screen(*p1), to_screen(*p2), 9)

        lw, lh = lamp_glow.get_size()
        for lx, ly in track["lamps"]:
            sx, sy = to_screen(lx, ly)
            if -lw <= sx <= WIDTH + lw and -lh <= sy <= HEIGHT + lh:
                screen.blit(lamp_glow, (sx - lw // 2, sy - lh // 2), special_flags=pygame.BLEND_RGB_ADD)
                pygame.draw.circle(screen, (186, 230, 253), (sx, sy), 5)

        if len(car.trail) > 2:
            t_col = (52, 211, 153) if (not autopilot or mode == MODE_PD) else (239, 68, 68)
            pygame.draw.lines(screen, t_col, False, [to_screen(x, y) for x, y in car.trail], 7)

        car_sx, car_sy = to_screen(car.x, car.y)
        rad = math.radians(car.angle)
        hl_rot = pygame.transform.rotozoom(headlight_img, -car.angle, 1.0)
        screen.blit(
            hl_rot,
            hl_rot.get_rect(center=(car_sx + math.sin(rad) * 145, car_sy - math.cos(rad) * 145)),
            special_flags=pygame.BLEND_RGB_ADD,
        )
        tw, th = tail_glow.get_size()
        screen.blit(
            tail_glow,
            (car_sx - math.sin(rad) * 56 - tw // 2, car_sy + math.cos(rad) * 56 - th // 2),
            special_flags=pygame.BLEND_RGB_ADD,
        )

        for hx, hy, dist, hit in rays:
            col = ray_color(dist, hit)
            hsx, hsy = to_screen(hx, hy)
            pygame.draw.line(screen, col, (car_sx, car_sy), (hsx, hsy), 3)
            if hit:
                pygame.draw.circle(screen, col, (hsx, hsy), 7)
                pygame.draw.circle(screen, (255, 255, 255), (hsx, hsy), 3)
                lbl = font_sm.render(f"{int(dist)}px", True, col)
                screen.blit(lbl, (hsx + 10, hsy - 10))

        rot_car = pygame.transform.rotozoom(car_img, -car.angle, 1.0)
        shadow = rot_car.copy()
        shadow.fill((0, 0, 0, 165), special_flags=pygame.BLEND_RGBA_MULT)
        screen.blit(shadow, shadow.get_rect(center=(car_sx + 6, car_sy + 10)))
        screen.blit(rot_car, rot_car.get_rect(center=(car_sx, car_sy)))
        dome_col = (
            (239, 68, 68)
            if car.crashed
            else (52, 211, 153)
            if (not autopilot or mode == MODE_PD)
            else (250, 204, 21)
        )
        pygame.draw.circle(screen, dome_col, (car_sx, car_sy), 7)
        pygame.draw.circle(screen, (255, 255, 255), (car_sx, car_sy), 3)

        for sp in car.sparks:
            spx, spy = to_screen(sp[0], sp[1])
            col = (250, 204, 21) if sp[4] > 0.5 else (251, 146, 60)
            pygame.draw.circle(screen, col, (spx, spy), max(2, int(6 * sp[4])))

        hud_bg = pygame.Surface((WIDTH - 36, 62), pygame.SRCALPHA)
        pygame.draw.rect(hud_bg, (8, 14, 30, 225), hud_bg.get_rect(), border_radius=16)
        b_col = (
            (239, 68, 68)
            if (car.crashed or (autopilot and mode != MODE_PD))
            else (52, 211, 153)
        )
        pygame.draw.rect(hud_bg, (*b_col, 210), hud_bg.get_rect(), 2, border_radius=16)
        screen.blit(hud_bg, (18, 16))

        if car.crashed:
            txt, col = "WALL CRASH! (Undamped overshoot) — Press R to Reset or 1 for PD Fix", (252, 165, 165)
        elif not autopilot:
            txt, col = "MANUAL DRIVE MODE (Arrows/WASD) — Press 1 for PD Smooth Autopilot", (125, 211, 252)
        elif mode == MODE_PD:
            txt, col = "DAY 05 AUTOPILOT: PD SMOOTH CONTROLLER (Kp=0.0075, Kd=0.14)", (110, 231, 183)
        elif mode == MODE_PBUG:
            txt, col = "DAY 05 BUG TEST: P-ONLY AT 120 KM/H (Kp=0.055, Kd=0.0 -> DRIFT!)", (253, 164, 175)
        else:
            txt, col = "DAY 04 COMPARISON: IF/ELSE BANG-BANG (±100%)", (253, 224, 71)

        screen.blit(font_lg.render(txt, True, col), (34, 29))

        fps_now = clock.get_fps() or FPS
        st_surf = font_sm.render(f"{int(round(abs(car.speed) * 12)):3d} km/h  |  {fps_now:4.1f} FPS", True, (226, 232, 240))
        screen.blit(st_surf, (WIDTH - st_surf.get_width() - 34, 36))

        draw_pid_telemetry_bar(screen, font_sm, car.wheel_angle, last_err, last_p, last_d, autopilot, mode)

        help_surf = font_sm.render(
            "1: PD Smooth Fix  |  2: P-Only Crash Bug  |  3: Day 04 if/else  |  SPACE: Manual  |  R: Reset  |  ESC: Quit",
            True,
            (148, 163, 184),
        )
        screen.blit(help_surf, (WIDTH // 2 - help_surf.get_width() // 2, HEIGHT - 28))

        pygame.display.flip()
        clock.tick(FPS)

    pygame.quit()


if __name__ == "__main__":
    main()
