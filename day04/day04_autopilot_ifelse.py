"""
Day 04 / 30 — Self-Driving Car From Zero: First Autonomous Drive (if/else Rules)
--------------------------------------------------------------------------------
Connects Day 03's 5-Ray LiDAR (Step 8px + Binary Search) to a 4-line if/else
autopilot controller so you can watch bang-bang steering oscillate like a drunk
driver and crash into the curve!

Controls:
    SPACE / TAB : Toggle between IF/ELSE AUTOPILOT and MANUAL DRIVE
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


def autopilot_ifelse(rays: list[tuple[float, float, float, bool]]) -> tuple[float, float]:
    """
    Day 04 Core Controller (4 lines):
    Reads the left (-60, -30) vs right (+30, +60) LiDAR distances and outputs
    binary bang-bang steering: FULL RIGHT (+1.0) or FULL LEFT (-1.0).
    """
    left_dist = min(rays[0][2], rays[1][2])
    right_dist = min(rays[3][2], rays[4][2])

    if left_dist < right_dist:
        return 1.0, 1.0   # Wall closer on left -> FULL RIGHT (+100%)
    else:
        return 1.0, -1.0  # Wall closer on right -> FULL LEFT (-100%)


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
        self.max_speed = 7.2
        self.crashed = False
        self.crash_shake = 0.0
        self.steer_cmd = 0.0
        self.wheel_angle = 0.0
        self.wheel_slew = 0.06  # Realistic lock-to-lock steering inertia
        self.trail: list[tuple[float, float]] = []
        self.sparks: list[list[float]] = []

    def update(self, accel: float, steer: float, track: dict, use_inertia: bool = True):
        self.steer_cmd = steer

        if not self.crashed:
            if accel > 0:
                self.speed = min(self.max_speed, self.speed + 0.22)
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
                self.angle = (self.angle + self.wheel_angle * 3.5 * (1 if self.speed > 0 else -1)) % 360.0

            rad = math.radians(self.angle)
            self.x += math.sin(rad) * self.speed
            self.y -= math.cos(rad) * self.speed

            dist_center = math.sqrt(min_dist_sq_to_center(self.x, self.y, track["center"]))
            if dist_center > track["half_w"] - 26:
                self.crashed = True
                self.crash_shake = 16.0
                self.speed = 0.0
                for _ in range(28):
                    ang = random.uniform(0, math.tau)
                    spd = random.uniform(2.5, 9.5)
                    self.sparks.append([self.x, self.y, math.cos(ang) * spd, math.sin(ang) * spd, 1.0])
        else:
            self.crash_shake *= 0.86

        # Update sparks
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
            if len(self.trail) > 90:
                self.trail.pop(0)


def ray_color(dist: float, hit: bool) -> tuple[int, int, int]:
    if not hit:
        return (56, 189, 248)
    if dist < 110:
        return (239, 68, 68)
    if dist < 195:
        return (250, 204, 21)
    return (52, 211, 153)


def draw_steering_bar(screen: pygame.Surface, font: pygame.font.Font, steer: float, autopilot: bool):
    bar_w, bar_h = 420, 44
    bx = WIDTH // 2 - bar_w // 2
    by = HEIGHT - 94

    panel = pygame.Surface((bar_w, bar_h), pygame.SRCALPHA)
    pygame.draw.rect(panel, (8, 14, 30, 225), panel.get_rect(), border_radius=12)
    border = (239, 68, 68, 220) if autopilot else (56, 189, 248, 200)
    pygame.draw.rect(panel, border, panel.get_rect(), 2, border_radius=12)
    screen.blit(panel, (bx, by))

    track_x, track_y, track_w, track_h = bx + 16, by + 24, bar_w - 32, 10
    pygame.draw.rect(screen, (30, 41, 59), (track_x, track_y, track_w, track_h), border_radius=5)
    mid_x = track_x + track_w // 2
    pygame.draw.line(screen, (148, 163, 184), (mid_x, track_y - 2), (mid_x, track_y + track_h + 2), 2)

    fill_w = int(abs(steer) * (track_w // 2))
    col = (239, 68, 68) if autopilot else (52, 211, 153)
    if steer > 0.01:
        pygame.draw.rect(screen, col, (mid_x, track_y, fill_w, track_h), border_radius=4)
    elif steer < -0.01:
        pygame.draw.rect(screen, col, (mid_x - fill_w, track_y, fill_w, track_h), border_radius=4)

    lbl_txt = (
        "STEER: FULL RIGHT (+100%)"
        if steer > 0.5
        else "STEER: FULL LEFT (-100%)"
        if steer < -0.5
        else "STEER: CENTER (0%)"
    )
    lbl = font.render(lbl_txt, True, col if abs(steer) > 0.5 else (203, 213, 225))
    screen.blit(lbl, (WIDTH // 2 - lbl.get_width() // 2, by + 5))


def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Day 04 / 30 — First Autonomous Drive: if/else Rules (Python + Pygame)")
    clock = pygame.time.Clock()

    font_sm = pygame.font.SysFont("monospace", 15, bold=True)
    font_lg = pygame.font.SysFont("monospace", 19, bold=True)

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
    start_x, start_y = track["center"][len(track["center"]) // 2]
    car = Car(start_x, start_y, angle=0.0)

    autopilot = True  # Starts directly in Day 04 IF/ELSE Autopilot mode!
    running = True

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key in (pygame.K_SPACE, pygame.K_TAB):
                    autopilot = not autopilot
                    car.reset()
                elif event.key == pygame.K_r:
                    car.reset()

        rays = cast_lidar_rays(car.x, car.y, car.angle, track)

        if autopilot:
            accel, steer = autopilot_ifelse(rays)
        else:
            keys = pygame.key.get_pressed()
            accel = (1 if (keys[pygame.K_UP] or keys[pygame.K_w]) else 0) - (
                1 if (keys[pygame.K_DOWN] or keys[pygame.K_s]) else 0
            )
            steer = (1 if (keys[pygame.K_RIGHT] or keys[pygame.K_d]) else 0) - (
                1 if (keys[pygame.K_LEFT] or keys[pygame.K_a]) else 0
            )

        car.update(accel, steer, track, use_inertia=autopilot)

        screen.fill((5, 8, 18))
        shk_x = random.uniform(-car.crash_shake, car.crash_shake) if car.crash_shake > 0.5 else 0.0
        shk_y = random.uniform(-car.crash_shake, car.crash_shake) if car.crash_shake > 0.5 else 0.0
        cam_x = car.x - WIDTH / 2 + shk_x
        cam_y = car.y - HEIGHT / 2 + shk_y

        def to_screen(wx: float, wy: float) -> tuple[int, int]:
            return int(wx - cam_x), int(wy - cam_y)

        # Grid
        for gx in range(int(cam_x // 90) * 90, int(cam_x + WIDTH + 90), 90):
            pygame.draw.line(screen, (14, 22, 42), (int(gx - cam_x), 0), (int(gx - cam_x), HEIGHT), 1)
        for gy in range(int(cam_y // 90) * 90, int(cam_y + HEIGHT + 90), 90):
            pygame.draw.line(screen, (14, 22, 42), (0, int(gy - cam_y)), (WIDTH, int(gy - cam_y)), 1)

        # Track asphalt + curbs + center line
        pygame.draw.polygon(screen, (17, 24, 39), [to_screen(x, y) for x, y in track["outer"]])
        pygame.draw.polygon(screen, (5, 8, 18), [to_screen(x, y) for x, y in track["inner"]])
        center_pts = [to_screen(x, y) for x, y in track["center"]]
        for i in range(0, len(center_pts), 2):
            pygame.draw.line(screen, (148, 163, 184), center_pts[i], center_pts[(i + 1) % len(center_pts)], 3)

        for p1, p2, accent in track["curbs_out"] + track["curbs_in"]:
            if car.crashed:
                col = (239, 68, 68) if accent else (241, 245, 249)
            else:
                col = (56, 189, 248) if accent else (51, 65, 85)
            pygame.draw.line(screen, col, to_screen(*p1), to_screen(*p2), 9)

        # Streetlights
        lw, lh = lamp_glow.get_size()
        for lx, ly in track["lamps"]:
            sx, sy = to_screen(lx, ly)
            if -lw <= sx <= WIDTH + lw and -lh <= sy <= HEIGHT + lh:
                screen.blit(lamp_glow, (sx - lw // 2, sy - lh // 2), special_flags=pygame.BLEND_RGB_ADD)
                pygame.draw.circle(screen, (186, 230, 253), (sx, sy), 5)

        # Tire trail (red/orange in bang-bang autopilot so the drunk zig-zag stands out!)
        if len(car.trail) > 2:
            t_col = (239, 68, 68) if autopilot else (52, 211, 153)
            pygame.draw.lines(screen, t_col, False, [to_screen(x, y) for x, y in car.trail], 7)

        # Headlights + tail glow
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

        # LiDAR Lasers
        for hx, hy, dist, hit in rays:
            col = ray_color(dist, hit)
            hsx, hsy = to_screen(hx, hy)
            pygame.draw.line(screen, col, (car_sx, car_sy), (hsx, hsy), 3)
            if hit:
                pygame.draw.circle(screen, col, (hsx, hsy), 7)
                pygame.draw.circle(screen, (255, 255, 255), (hsx, hsy), 3)
                lbl = font_sm.render(f"{int(dist)}px", True, col)
                screen.blit(lbl, (hsx + 10, hsy - 10))

        # Car sprite + roof LiDAR dome
        rot_car = pygame.transform.rotozoom(car_img, -car.angle, 1.0)
        shadow = rot_car.copy()
        shadow.fill((0, 0, 0, 165), special_flags=pygame.BLEND_RGBA_MULT)
        screen.blit(shadow, shadow.get_rect(center=(car_sx + 6, car_sy + 10)))
        screen.blit(rot_car, rot_car.get_rect(center=(car_sx, car_sy)))
        dome_col = (239, 68, 68) if car.crashed else (250, 204, 21) if autopilot else (52, 211, 153)
        pygame.draw.circle(screen, dome_col, (car_sx, car_sy), 7)
        pygame.draw.circle(screen, (255, 255, 255), (car_sx, car_sy), 3)

        # Crash sparks
        for sp in car.sparks:
            spx, spy = to_screen(sp[0], sp[1])
            col = (250, 204, 21) if sp[4] > 0.5 else (251, 146, 60)
            pygame.draw.circle(screen, col, (spx, spy), max(2, int(6 * sp[4])))

        # Top HUD Bar
        hud_bg = pygame.Surface((WIDTH - 36, 62), pygame.SRCALPHA)
        pygame.draw.rect(hud_bg, (8, 14, 30, 225), hud_bg.get_rect(), border_radius=16)
        b_col = (239, 68, 68) if (car.crashed or autopilot) else (52, 211, 153)
        pygame.draw.rect(hud_bg, (*b_col, 210), hud_bg.get_rect(), 2, border_radius=16)
        screen.blit(hud_bg, (18, 16))

        if car.crashed:
            txt, col = "CRASHED INTO WALL! (if/else overshot curve) — Press R to Reset", (252, 165, 165)
        elif autopilot:
            txt, col = "DAY 04 AUTOPILOT: 4-LINE IF/ELSE (BANG-BANG STEERING)", (253, 224, 71)
        else:
            txt, col = "MANUAL DRIVE MODE (Arrows/WASD) — Press SPACE for IF/ELSE AI", (110, 231, 183)

        screen.blit(font_lg.render(txt, True, col), (36, 29))

        fps_now = clock.get_fps() or FPS
        st_surf = font_sm.render(f"{int(abs(car.speed) * 14):3d} km/h  |  {fps_now:4.1f} FPS", True, (226, 232, 240))
        screen.blit(st_surf, (WIDTH - st_surf.get_width() - 36, 36))

        draw_steering_bar(screen, font_sm, car.steer_cmd, autopilot)

        help_surf = font_sm.render(
            "SPACE/TAB: Toggle IF/ELSE Autopilot vs Manual  |  Arrows/WASD: Drive  |  R: Reset  |  ESC: Quit",
            True,
            (148, 163, 184),
        )
        screen.blit(help_surf, (WIDTH // 2 - help_surf.get_width() // 2, HEIGHT - 32))

        pygame.display.flip()
        clock.tick(FPS)

    pygame.quit()


if __name__ == "__main__":
    main()
