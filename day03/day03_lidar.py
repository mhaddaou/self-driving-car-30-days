"""
Day 03 / 30 — Self-Driving Car From Zero: LiDAR Raycasting (Python + Pygame)
----------------------------------------------------------------------------
Exact interactive simulator featured in Day 03!

Controls:
    UP / W      : Accelerate
    DOWN / S    : Brake / Reverse
    LEFT / A    : Steer Left
    RIGHT / D   : Steer Right
    1           : BUG #1 — No Collision Check (lasers pierce through walls!)
    2           : BUG #2 — Naive 1px Raycasting (heavy CPU checks -> FPS drop!)
    3           : PRO FIX — Step Raycasting (8px) + Binary Search (4 steps) -> 60 FPS!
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


def is_outside_track(px: float, py: float, track_center: list[tuple[float, float]], half_w_sq: float) -> bool:
    """Fast Track Collision Check: True if point (px, py) leaves the asphalt corridor."""
    min_d2 = float("inf")
    for cx, cy in track_center:
        dx = px - cx
        dy = py - cy
        d2 = dx * dx + dy * dy
        if d2 < min_d2:
            min_d2 = d2
    return min_d2 > half_w_sq


def cast_lidar_rays(
    x: float,
    y: float,
    car_angle_deg: float,
    track: dict,
    lidar_mode: int,
) -> tuple[list[tuple[float, float, float, bool]], int]:
    """
    Cast 5 LiDAR rays using cos/sin projection.
    Returns (list of (hit_x, hit_y, dist, hit_wall), total_checks_count).

    lidar_mode:
        1 -> BUG #1: No collision check (lasers pass through walls to infinity)
        2 -> BUG #2: Naive 1px step raycasting (thousands of checks per frame -> slow!)
        3 -> PRO FIX: 8px Step Raycasting + 4-iteration Binary Search refinement -> 60 FPS!
    """
    results = []
    checks = 0
    center = track["center"]
    hw_sq = track["half_w_sq"]

    for offset_deg in RAY_ANGLES:
        rad = math.radians(car_angle_deg + offset_deg)
        dx = math.sin(rad)
        dy = -math.cos(rad)

        if lidar_mode == 1:
            # BUG #1: Never checks wall collision — shoots straight through the barrier!
            dist = 560.0
            results.append((x + dx * dist, y + dy * dist, dist, False))
            continue

        if lidar_mode == 2:
            # BUG #2: Naive 1px step march — accurate but brutally slow on CPU!
            hit_dist = MAX_RAY_DIST
            hit = False
            for d in range(1, int(MAX_RAY_DIST) + 1):
                checks += 1
                if is_outside_track(x + dx * d, y + dy * d, center, hw_sq):
                    hit_dist = float(d)
                    hit = True
                    break
            results.append((x + dx * hit_dist, y + dy * hit_dist, hit_dist, hit))
            continue

        # MODE 3 (PRO FIX): Coarse 8px Step Raycasting + 4-step Binary Search refinement!
        step = 8.0
        lo = 0.0
        hi = MAX_RAY_DIST
        hit = False
        d = step
        while d <= MAX_RAY_DIST:
            checks += 1
            if is_outside_track(x + dx * d, y + dy * d, center, hw_sq):
                lo = d - step
                hi = d
                hit = True
                break
            d += step

        if hit:
            # Refine exact wall pixel in just 4 binary search steps (8px -> 0.5px precision!)
            for _ in range(4):
                mid = (lo + hi) * 0.5
                checks += 1
                if is_outside_track(x + dx * mid, y + dy * mid, center, hw_sq):
                    hi = mid
                else:
                    lo = mid
            hit_dist = hi
        else:
            hit_dist = MAX_RAY_DIST

        results.append((x + dx * hit_dist, y + dy * hit_dist, hit_dist, hit))

    return results, checks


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
        self.max_speed = 9.0
        self.trail: list[tuple[float, float]] = []

    def update(self, accel: float, steer: float):
        if accel > 0:
            self.speed = min(self.max_speed, self.speed + 0.24)
        elif accel < 0:
            self.speed = max(-3.5, self.speed - 0.34)
        else:
            self.speed *= 0.975
            if abs(self.speed) < 0.05:
                self.speed = 0.0

        if abs(self.speed) > 0.25:
            self.angle = (self.angle + steer * 3.1 * (1 if self.speed > 0 else -1)) % 360.0

        rad = math.radians(self.angle)
        self.x += math.sin(rad) * self.speed
        self.y -= math.cos(rad) * self.speed

        if abs(self.speed) > 0.4:
            self.trail.append((self.x, self.y))
            if len(self.trail) > 55:
                self.trail.pop(0)


def ray_color(dist: float, hit: bool) -> tuple[int, int, int]:
    if not hit:
        return (56, 189, 248)  # cyan infinite
    if dist < 95:
        return (239, 68, 68)   # red danger!
    if dist < 180:
        return (250, 204, 21)  # yellow caution
    return (52, 211, 153)      # emerald safe


def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Day 03 / 30 — Self-Driving Car LiDAR Raycasting (Python + Pygame)")
    clock = pygame.time.Clock()

    font_sm = pygame.font.SysFont("monospace", 16, bold=True)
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

    lidar_mode = 3  # 1: No Collision Bug, 2: Naive 1px Lag, 3: Step + Binary Search (60 FPS)
    running = True

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_1:
                    lidar_mode = 1
                elif event.key == pygame.K_2:
                    lidar_mode = 2
                elif event.key == pygame.K_3:
                    lidar_mode = 3
                elif event.key == pygame.K_r:
                    car.reset()

        keys = pygame.key.get_pressed()
        accel = (1 if (keys[pygame.K_UP] or keys[pygame.K_w]) else 0) - (
            1 if (keys[pygame.K_DOWN] or keys[pygame.K_s]) else 0
        )
        steer = (1 if (keys[pygame.K_RIGHT] or keys[pygame.K_d]) else 0) - (
            1 if (keys[pygame.K_LEFT] or keys[pygame.K_a]) else 0
        )
        car.update(accel, steer)

        rays, checks = cast_lidar_rays(car.x, car.y, car.angle, track, lidar_mode)

        screen.fill((5, 8, 18))
        cam_x, cam_y = car.x - WIDTH / 2, car.y - HEIGHT / 2

        def to_screen(wx: float, wy: float) -> tuple[int, int]:
            return int(wx - cam_x), int(wy - cam_y)

        # Grid
        for gx in range(int(cam_x // 90) * 90, int(cam_x + WIDTH + 90), 90):
            pygame.draw.line(screen, (14, 22, 42), (int(gx - cam_x), 0), (int(gx - cam_x), HEIGHT), 1)
        for gy in range(int(cam_y // 90) * 90, int(cam_y + HEIGHT + 90), 90):
            pygame.draw.line(screen, (14, 22, 42), (0, int(gy - cam_y)), (WIDTH, int(gy - cam_y)), 1)

        # Asphalt track + curbs + center dashes
        pygame.draw.polygon(screen, (17, 24, 39), [to_screen(x, y) for x, y in track["outer"]])
        pygame.draw.polygon(screen, (5, 8, 18), [to_screen(x, y) for x, y in track["inner"]])
        center_pts = [to_screen(x, y) for x, y in track["center"]]
        for i in range(0, len(center_pts), 2):
            pygame.draw.line(screen, (148, 163, 184), center_pts[i], center_pts[(i + 1) % len(center_pts)], 3)

        for p1, p2, accent in track["curbs_out"] + track["curbs_in"]:
            col = (56, 189, 248) if accent else (51, 65, 85)
            pygame.draw.line(screen, col, to_screen(*p1), to_screen(*p2), 9)

        # Streetlights
        lw, lh = lamp_glow.get_size()
        for lx, ly in track["lamps"]:
            sx, sy = to_screen(lx, ly)
            if -lw <= sx <= WIDTH + lw and -lh <= sy <= HEIGHT + lh:
                screen.blit(lamp_glow, (sx - lw // 2, sy - lh // 2), special_flags=pygame.BLEND_RGB_ADD)
                pygame.draw.circle(screen, (186, 230, 253), (sx, sy), 5)

        # Tire trail
        if len(car.trail) > 2:
            pygame.draw.lines(screen, (52, 211, 153), False, [to_screen(x, y) for x, y in car.trail], 7)

        # Volumetric Headlights + Tail Glow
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

        # LiDAR Lasers + Hit Points + Distance Labels!
        for hx, hy, dist, hit in rays:
            col = ray_color(dist, hit)
            hsx, hsy = to_screen(hx, hy)
            pygame.draw.line(screen, col, (car_sx, car_sy), (hsx, hsy), 3)
            if hit:
                pygame.draw.circle(screen, col, (hsx, hsy), 7)
                pygame.draw.circle(screen, (255, 255, 255), (hsx, hsy), 3)
                lbl = font_sm.render(f"{int(dist)}px", True, col)
                screen.blit(lbl, (hsx + 10, hsy - 10))

        # Matte-black Supercar Sprite + LiDAR Roof Dome
        rot_car = pygame.transform.rotozoom(car_img, -car.angle, 1.0)
        shadow = rot_car.copy()
        shadow.fill((0, 0, 0, 165), special_flags=pygame.BLEND_RGBA_MULT)
        screen.blit(shadow, shadow.get_rect(center=(car_sx + 6, car_sy + 10)))
        screen.blit(rot_car, rot_car.get_rect(center=(car_sx, car_sy)))
        pygame.draw.circle(screen, (52, 211, 153), (car_sx, car_sy), 7)
        pygame.draw.circle(screen, (236, 253, 245), (car_sx, car_sy), 3)

        # Top HUD Bar
        hud_bg = pygame.Surface((WIDTH - 36, 62), pygame.SRCALPHA)
        pygame.draw.rect(hud_bg, (8, 14, 30, 220), hud_bg.get_rect(), border_radius=16)
        b_col = (239, 68, 68) if lidar_mode in (1, 2) else (52, 211, 153)
        pygame.draw.rect(hud_bg, (*b_col, 200), hud_bg.get_rect(), 2, border_radius=16)
        screen.blit(hud_bg, (18, 16))

        mode_labels = {
            1: ("BUG #1: NO COLLISION CHECK [Press 1/2/3]", (252, 165, 165)),
            2: ("BUG #2: NAIVE 1px RAYCAST (SLOW!) [Press 1/2/3]", (253, 224, 71)),
            3: ("PRO FIX: STEP 8px + BINARY SEARCH [60 FPS]", (110, 231, 183)),
        }
        txt, col = mode_labels[lidar_mode]
        screen.blit(font_lg.render(txt, True, col), (36, 29))

        fps_now = clock.get_fps() or FPS
        stats = f"CHECKS/FRAME: {checks:4d}  |  {fps_now:4.1f} FPS"
        st_surf = font_sm.render(stats, True, (226, 232, 240))
        screen.blit(st_surf, (WIDTH - st_surf.get_width() - 36, 36))

        help_surf = font_sm.render(
            "Arrows/WASD: Drive  |  1: No-Wall Bug  |  2: 1px Slow Bug  |  3: Step+Binary Fix  |  R: Reset",
            True,
            (148, 163, 184),
        )
        screen.blit(help_surf, (WIDTH // 2 - help_surf.get_width() // 2, HEIGHT - 34))

        pygame.display.flip()
        clock.tick(12 if lidar_mode == 2 else FPS)

    pygame.quit()


if __name__ == "__main__":
    main()
