"""
Day 02 / 30 — Self-Driving Car From Zero (Python + Pygame)
----------------------------------------------------------
Exact interactive simulator featured in Day 02!

Controls:
    UP / W      : Accelerate
    DOWN / S    : Brake / Reverse
    LEFT / A    : Steer Left
    RIGHT / D   : Steer Right
    B           : Toggle BUG_MODE (Fridge Slide Bug vs cos/sin Fix)
    V           : Toggle cos(theta) / sin(theta) Velocity Vectors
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


def build_oval_circuit(cx: float, cy: float, rx: float, ry: float, half_w: float, steps: int = 180):
    """Generate outer/inner edges, racing curbs, centerline dashes, and roadside streetlamps."""
    outer = []
    inner = []
    center = []
    lamps = []
    curbs_out = []
    curbs_in = []

    for i in range(steps):
        t = (i / steps) * math.tau
        # Smooth superellipse-like racing circuit with long straights & sweeping curves
        x = cx + math.cos(t) * rx + math.cos(3 * t) * 55
        y = cy + math.sin(t) * ry
        t_next = ((i + 1) / steps) * math.tau
        nx_p = cx + math.cos(t_next) * rx + math.cos(3 * t_next) * 55
        ny_p = cy + math.sin(t_next) * ry

        tx = nx_p - x
        ty = ny_p - y
        mag = math.hypot(tx, ty) or 1.0
        # Outward normal
        nx = ty / mag
        ny = -tx / mag

        ox, oy = x + nx * half_w, y + ny * half_w
        ix, iy = x - nx * half_w, y - ny * half_w

        outer.append((ox, oy))
        inner.append((ix, iy))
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
    }


def make_radial_glow(radius: int, color: tuple[int, int, int], peak: float = 0.35) -> pygame.Surface:
    """Create a smooth feathered RGB glow surface (black edges) for true BLEND_RGB_ADD."""
    surf = pygame.Surface((radius * 2, radius * 2))
    surf.fill((0, 0, 0))
    for r in range(radius, 0, -2):
        ratio = 1.0 - (r / radius)
        intensity = (ratio ** 2.4) * peak
        col = (int(color[0] * intensity), int(color[1] * intensity), int(color[2] * intensity))
        pygame.draw.circle(surf, col, (radius, radius), r)
    return surf


def make_headlight_surface(length: int = 340, spread: int = 125) -> pygame.Surface:
    """Create soft volumetric feathered twin headlight cones for BLEND_RGB_ADD."""
    w, h = spread * 2 + 80, length + 80
    surf = pygame.Surface((w, h))
    surf.fill((0, 0, 0))
    cx = w // 2
    base_y = h - 30
    steps = 32
    for s in range(steps):
        frac0 = s / steps
        frac1 = (s + 1) / steps
        y0 = int(base_y - frac0 * length)
        y1 = int(base_y - frac1 * length)
        # Smooth cubic fadeout with distance
        intensity = ((1.0 - frac0) ** 1.8) * 0.42
        col = (int(186 * intensity), int(230 * intensity), int(253 * intensity))
        out0 = int(24 + frac0 * (spread - 24))
        out1 = int(24 + frac1 * (spread - 24))
        in0 = int(10 + frac0 * 6)
        in1 = int(10 + frac1 * 6)
        # Left beam slice
        pygame.draw.polygon(surf, col, [(cx - out0, y0), (cx - in0, y0), (cx - in1, y1), (cx - out1, y1)])
        # Right beam slice
        pygame.draw.polygon(surf, col, [(cx + in0, y0), (cx + out0, y0), (cx + out1, y1), (cx + in1, y1)])
    return surf


class Car:
    def __init__(self, x: float, y: float, angle: float = 0.0):
        self.start_pos = (x, y, angle)
        self.reset()

    def reset(self):
        self.x, self.y, self.angle = self.start_pos
        self.speed = 0.0
        self.max_speed = 9.5
        self.braking = False
        self.crashed = False
        self.trail: list[tuple[float, float]] = []
        self.sparks: list[list[float]] = []

    def update(self, accel: float, steer: float, bug_mode: bool, track_center: list[tuple[float, float]], half_w: float):
        self.braking = accel < 0
        if accel > 0:
            self.speed = min(self.max_speed, self.speed + 0.24)
        elif accel < 0:
            self.speed = max(-3.5, self.speed - 0.34)
        else:
            self.speed *= 0.975
            if abs(self.speed) < 0.05:
                self.speed = 0.0

        if abs(self.speed) > 0.25:
            turn_rate = 3.1 * (1 if self.speed > 0 else -1)
            self.angle = (self.angle + steer * turn_rate) % 360.0

        if bug_mode:
            # BUG: Car body rotates, but movement ignores self.angle -> slides straight like a fridge!
            self.y -= self.speed
        else:
            # FIX: Project velocity along real heading angle (0 deg = UP, +90 deg = RIGHT)
            rad = math.radians(self.angle)
            self.x += math.sin(rad) * self.speed
            self.y -= math.cos(rad) * self.speed

        # Check distance to nearest centerline point for barrier spark collision feedback
        min_d2 = min((self.x - px) ** 2 + (self.y - py) ** 2 for px, py in track_center)
        hit_wall = math.sqrt(min_d2) > (half_w - 28)
        self.crashed = hit_wall
        if hit_wall and abs(self.speed) > 1.2:
            self.speed *= 0.82
            for _ in range(4):
                ang = random.uniform(0, math.tau)
                spd = random.uniform(2.5, 7.5)
                self.sparks.append([self.x, self.y, math.cos(ang) * spd, math.sin(ang) * spd, 1.0])

        # Update sparks
        alive_sparks = []
        for sp in self.sparks:
            sp[0] += sp[2]
            sp[1] += sp[3]
            sp[4] -= 0.055
            if sp[4] > 0:
                alive_sparks.append(sp)
        self.sparks = alive_sparks

        if abs(self.speed) > 0.4:
            self.trail.append((self.x, self.y))
            if len(self.trail) > 55:
                self.trail.pop(0)


def render_frame(
    screen: pygame.Surface,
    car: Car,
    track: dict,
    car_img: pygame.Surface,
    headlight_img: pygame.Surface,
    lamp_glow: pygame.Surface,
    tail_glow: pygame.Surface,
    font_sm: pygame.font.Font,
    font_lg: pygame.font.Font,
    bug_mode: bool,
    show_vectors: bool,
    fps_val: float,
):
    screen.fill((5, 8, 18))

    # Smooth chase camera centered on the car with slight impact shake on barrier hit
    shake_x = random.uniform(-6, 6) if car.crashed and abs(car.speed) > 1.5 else 0
    shake_y = random.uniform(-6, 6) if car.crashed and abs(car.speed) > 1.5 else 0
    cam_x = car.x - WIDTH / 2 + shake_x
    cam_y = car.y - HEIGHT / 2 + shake_y

    def to_screen(wx: float, wy: float) -> tuple[int, int]:
        return int(wx - cam_x), int(wy - cam_y)

    # 1. Background cyber blueprint grid
    grid_step = 90
    start_gx = int(cam_x // grid_step) * grid_step
    start_gy = int(cam_y // grid_step) * grid_step
    for gx in range(start_gx, int(cam_x + WIDTH + grid_step), grid_step):
        sx = int(gx - cam_x)
        pygame.draw.line(screen, (14, 22, 42), (sx, 0), (sx, HEIGHT), 1)
    for gy in range(start_gy, int(cam_y + HEIGHT + grid_step), grid_step):
        sy = int(gy - cam_y)
        pygame.draw.line(screen, (14, 22, 42), (0, sy), (WIDTH, sy), 1)

    # 2. Dark textured asphalt circuit polygon (outer filled, inner cut out)
    outer_pts = [to_screen(x, y) for x, y in track["outer"]]
    inner_pts = [to_screen(x, y) for x, y in track["inner"]]
    pygame.draw.polygon(screen, (17, 24, 39), outer_pts)
    pygame.draw.polygon(screen, (5, 8, 18), inner_pts)

    # Subtle asphalt center sheen
    center_pts = [to_screen(x, y) for x, y in track["center"]]
    for i in range(0, len(center_pts), 2):
        j = (i + 1) % len(center_pts)
        pygame.draw.line(screen, (148, 163, 184), center_pts[i], center_pts[j], 3)

    # 3. Racing / neon highway curbs
    for p1, p2, accent in track["curbs_out"]:
        col = ((239, 68, 68) if accent else (241, 245, 249)) if bug_mode else ((56, 189, 248) if accent else (51, 65, 85))
        pygame.draw.line(screen, col, to_screen(*p1), to_screen(*p2), 9)
    for p1, p2, accent in track["curbs_in"]:
        col = ((239, 68, 68) if accent else (241, 245, 249)) if bug_mode else ((56, 189, 248) if accent else (51, 65, 85))
        pygame.draw.line(screen, col, to_screen(*p1), to_screen(*p2), 9)

    # 4. Passing streetlights with soft feathered cyan light pools
    lw, lh = lamp_glow.get_size()
    for lx, ly in track["lamps"]:
        sx, sy = to_screen(lx, ly)
        if -lw <= sx <= WIDTH + lw and -lh <= sy <= HEIGHT + lh:
            screen.blit(lamp_glow, (sx - lw // 2, sy - lh // 2), special_flags=pygame.BLEND_RGB_ADD)
            pygame.draw.circle(screen, (186, 230, 253), (sx, sy), 5)

    # 5. Glowing emerald/red tire motion trail
    if len(car.trail) > 2:
        trail_pts = [to_screen(x, y) for x, y in car.trail]
        trail_col = (239, 68, 68) if bug_mode else (52, 211, 153)
        pygame.draw.lines(screen, trail_col, False, trail_pts, 8)

    # 6. Soft Volumetric Headlight Cones + Tail-light glow rotated to car heading
    car_sx, car_sy = to_screen(car.x, car.y)
    rad = math.radians(car.angle)
    hl_rot = pygame.transform.rotozoom(headlight_img, -car.angle, 1.0)
    hl_offset = 145
    hl_cx = car_sx + math.sin(rad) * hl_offset
    hl_cy = car_sy - math.cos(rad) * hl_offset
    screen.blit(hl_rot, hl_rot.get_rect(center=(hl_cx, hl_cy)), special_flags=pygame.BLEND_RGB_ADD)

    # Tail-light soft red glow behind rear bumper
    tl_offset = -56
    tl_cx = car_sx + math.sin(rad) * tl_offset
    tl_cy = car_sy - math.cos(rad) * tl_offset
    tw, th = tail_glow.get_size()
    screen.blit(tail_glow, (tl_cx - tw // 2, tl_cy - th // 2), special_flags=pygame.BLEND_RGB_ADD)

    # 7. Photorealistic Matte-Black Supercar Sprite + soft drop shadow
    rot_car = pygame.transform.rotozoom(car_img, -car.angle, 1.0)
    shadow = rot_car.copy()
    shadow.fill((0, 0, 0, 165), special_flags=pygame.BLEND_RGBA_MULT)
    screen.blit(shadow, shadow.get_rect(center=(car_sx + 6, car_sy + 10)))
    screen.blit(rot_car, rot_car.get_rect(center=(car_sx, car_sy)))

    # 8. Optional Live cos(theta) / sin(theta) Velocity Vector Overlay (Toggle with V)
    if show_vectors:
        vlen = 135
        if bug_mode:
            # Red wrong arrow showing straight slide ignoring angle
            pygame.draw.line(screen, (239, 68, 68), (car_sx, car_sy), (car_sx, car_sy - vlen), 5)
            pygame.draw.circle(screen, (239, 68, 68), (car_sx, car_sy - vlen), 7)
        else:
            vx = math.sin(rad) * vlen
            vy = -math.cos(rad) * vlen
            pygame.draw.line(screen, (56, 189, 248), (car_sx, car_sy), (car_sx + vx, car_sy), 4)
            pygame.draw.line(screen, (244, 114, 182), (car_sx + vx, car_sy), (car_sx + vx, car_sy + vy), 4)
            pygame.draw.line(screen, (52, 211, 153), (car_sx, car_sy), (car_sx + vx, car_sy + vy), 5)
            pygame.draw.circle(screen, (250, 204, 21), (int(car_sx + vx), int(car_sy + vy)), 6)

    # 9. Crash Sparks
    for sp in car.sparks:
        sx, sy = to_screen(sp[0], sp[1])
        col = (250, 204, 21) if sp[4] > 0.5 else (251, 146, 60)
        pygame.draw.circle(screen, col, (sx, sy), max(2, int(6 * sp[4])))

    # 10. Clean Autopilot Telemetry HUD Bar
    hud_bg = pygame.Surface((WIDTH - 36, 62), pygame.SRCALPHA)
    pygame.draw.rect(hud_bg, (8, 14, 30, 215), hud_bg.get_rect(), border_radius=16)
    border_col = (239, 68, 68) if bug_mode else (56, 189, 248)
    pygame.draw.rect(hud_bg, (*border_col, 190), hud_bg.get_rect(), 2, border_radius=16)
    screen.blit(hud_bg, (18, 16))

    mode_text = "BUG MODE: FRIDGE SLIDE [Press B]" if bug_mode else "COS/SIN FIXED [Press B for Bug]"
    mode_col = (252, 165, 165) if bug_mode else (110, 231, 183)
    screen.blit(font_lg.render(mode_text, True, mode_col), (36, 28))

    kmh = abs(car.speed) * 12.0
    stats = f"X:{car.x:6.0f}  Y:{car.y:6.0f}  ANGLE:{car.angle:5.1f}deg  {kmh:4.0f} KM/H  {fps_val:2.0f} FPS"
    stats_surf = font_sm.render(stats, True, (226, 232, 240))
    screen.blit(stats_surf, (WIDTH - stats_surf.get_width() - 36, 36))

    help_surf = font_sm.render(
        "Arrows/WASD: Drive  |  B: Toggle Bug/Fix  |  V: Toggle cos/sin Vectors  |  R: Reset",
        True,
        (148, 163, 184),
    )
    screen.blit(help_surf, (WIDTH // 2 - help_surf.get_width() // 2, HEIGHT - 34))


def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Day 02 / 30 — Self-Driving Car Simulator (Python + Pygame)")
    clock = pygame.time.Clock()

    font_sm = pygame.font.SysFont("monospace", 17, bold=True)
    font_lg = pygame.font.SysFont("monospace", 20, bold=True)

    # Load photorealistic top-down supercar sprite (fallback vector car if missing)
    if CAR_SPRITE_PATH.exists():
        raw_car = pygame.image.load(str(CAR_SPRITE_PATH)).convert_alpha()
        car_img = pygame.transform.smoothscale(raw_car, (72, 144))
    else:
        car_img = pygame.Surface((72, 144), pygame.SRCALPHA)
        pygame.draw.rect(car_img, (56, 189, 248), (8, 8, 56, 128), border_radius=18)

    headlight_img = make_headlight_surface(length=330, spread=120)
    lamp_glow = make_radial_glow(110, (56, 189, 248), peak=0.34)
    tail_glow = make_radial_glow(60, (239, 68, 68), peak=0.55)

    track = build_oval_circuit(cx=1200, cy=900, rx=920, ry=620, half_w=170)
    # Start car on the left straight heading UP (0 deg)
    start_x, start_y = track["center"][len(track["center"]) // 2]
    car = Car(start_x, start_y, angle=0.0)

    bug_mode = False
    show_vectors = True
    running = True

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_b:
                    bug_mode = not bug_mode
                elif event.key == pygame.K_v:
                    show_vectors = not show_vectors
                elif event.key == pygame.K_r:
                    car.reset()

        keys = pygame.key.get_pressed()
        accel = (1 if (keys[pygame.K_UP] or keys[pygame.K_w]) else 0) - (
            1 if (keys[pygame.K_DOWN] or keys[pygame.K_s]) else 0
        )
        steer = (1 if (keys[pygame.K_RIGHT] or keys[pygame.K_d]) else 0) - (
            1 if (keys[pygame.K_LEFT] or keys[pygame.K_a]) else 0
        )

        car.update(accel, steer, bug_mode, track["center"], track["half_w"])

        render_frame(
            screen,
            car,
            track,
            car_img,
            headlight_img,
            lamp_glow,
            tail_glow,
            font_sm,
            font_lg,
            bug_mode,
            show_vectors,
            clock.get_fps() or FPS,
        )
        pygame.display.flip()
        clock.tick(FPS)

    pygame.quit()


if __name__ == "__main__":
    main()
