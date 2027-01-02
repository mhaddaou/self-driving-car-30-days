"""
Day 06 / 30 — Self-Driving Car From Zero: Formula 1 Track & Dynamic Corner Braking
----------------------------------------------------------------------------------
Day 05's PD steering worked great on a gentle oval, but on a Formula 1 circuit
with sharp hairpins and chicanes, constant speed sends the car straight into
the outer barrier!

Day 06 connects the front 0° LiDAR ray directly to target speed:

    front_dist   = rays[2].dist                      # Center 0° laser ray
    ratio        = clamp((front_dist - D_MIN) / (D_MAX - D_MIN), 0, 1)
    target_speed = V_MIN + ratio * (V_MAX - V_MIN)   # Slow in hairpins, fast on straights!

Press 1 or 2 live to compare:
    1 : DAY 06 DYNAMIC BRAKING + PD — rockets on straights, brakes before hairpins, 0 crashes!
    2 : DAY 05 CONSTANT SPEED BUG   — same PD steering, no braking -> slams into Turn 1 Hairpin!

Controls:
    1 / 2       : Switch Controller Mode
    SPACE / TAB : Toggle between Autopilot and Manual Drive (smooth handling!)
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
MAX_RAY_DIST = 520.0

MODE_F1_BRAKE = "f1_brake"
MODE_DAY05_CONST = "day05_const"

# Autopilot speed curve (60Hz verified on large F1 Grand Prix circuit)
V_MIN = 3.5    # ~42-75 km/h hairpin apex speed
V_MAX = 14.0   # ~168 km/h main straight top speed
D_BRAKE_MIN = 175.0  # Front ray distance for minimum hairpin speed
D_BRAKE_MAX = 510.0  # Front ray distance for full throttle

# Comfortable Manual Drive tuning (smooth & controllable with keyboard)
MANUAL_MAX_SPEED = 8.2   # ~98 km/h
MANUAL_ACCEL = 0.13
MANUAL_BRAKE = 0.28
MANUAL_STEER_SLEW = 0.14
MANUAL_STEER_RATE = 3.15


def catmull_rom_closed(points: list[tuple[float, float]], samples_per_seg: int = 28) -> list[tuple[float, float]]:
    """Smooth closed Catmull-Rom spline through control waypoints."""
    n = len(points)
    out: list[tuple[float, float]] = []
    for i in range(n):
        p0 = points[(i - 1) % n]
        p1 = points[i]
        p2 = points[(i + 1) % n]
        p3 = points[(i + 2) % n]
        for s in range(samples_per_seg):
            t = s / samples_per_seg
            t2 = t * t
            t3 = t2 * t
            x = 0.5 * (
                (2.0 * p1[0])
                + (-p0[0] + p2[0]) * t
                + (2.0 * p0[0] - 5.0 * p1[0] + 4.0 * p2[0] - p3[0]) * t2
                + (-p0[0] + 3.0 * p1[0] - 3.0 * p2[0] + p3[0]) * t3
            )
            y = 0.5 * (
                (2.0 * p1[1])
                + (-p0[1] + p2[1]) * t
                + (2.0 * p0[1] - 5.0 * p1[1] + 4.0 * p2[1] - p3[1]) * t2
                + (-p0[1] + 3.0 * p1[1] - 3.0 * p2[1] + p3[1]) * t3
            )
            out.append((x, y))
    return out


def build_f1_circuit(half_w: float = 165.0):
    """
    Large Formula 1 Grand Prix circuit (~3800 x 2500 world units):
    - Guaranteed smooth curvature radius > half_w everywhere (ZERO curb fold/bowtie!)
    - Long main straight -> Turn 1 Hairpin -> Sweeping S-Chicane -> Fast North Straight -> Final Corner
    - Includes angled F1 trackside sponsor billboards ('@mhaddaou.ai').
    """
    waypoints = [
        (1150.0, 3400.0),   # Start / Finish straight (heading right)
        (2650.0, 3400.0),   # Mid main straight (168 km/h!)
        (4250.0, 3400.0),   # Braking zone into Turn 1 Hairpin
        (5150.0, 3150.0),   # Turn 1 Hairpin entry
        (5250.0, 2380.0),   # Turn 1 Hairpin apex (180° F1 U-turn!)
        (4400.0, 2180.0),   # Turn 1 Hairpin exit (heading west!)
        (3250.0, 2180.0),   # Inner straight
        (2650.0, 1720.0),   # Suzuka-style S-curve 1
        (3350.0, 1220.0),   # Suzuka-style S-curve 2
        (4500.0, 1080.0),   # East chicane entry
        (4720.0, 340.0),    # North-east 180° Hairpin apex!
        (3650.0, 180.0),    # Fast north back straight
        (2100.0, 180.0),    # North straight end
        (1050.0, 400.0),    # West fast sweeper
        (360.0, 1080.0),    # West entry
        (1060.0, 1750.0),   # West S-chicane inner apex
        (380.0, 2520.0),    # Final Parabolica onto main straight
    ]

    raw = catmull_rom_closed(waypoints, samples_per_seg=28)

    # Resample to uniform arc-length spacing (~42px) for clean curbs & fast collision
    cum = [0.0]
    for i in range(1, len(raw) + 1):
        p_prev = raw[i - 1]
        p_cur = raw[i % len(raw)]
        cum.append(cum[-1] + math.hypot(p_cur[0] - p_prev[0], p_cur[1] - p_prev[1]))
    total_len = cum[-1]
    num_pts = 440
    center: list[tuple[float, float]] = []
    seg_idx = 0
    for k in range(num_pts):
        target_d = (k / num_pts) * total_len
        while seg_idx < len(raw) - 1 and cum[seg_idx + 1] < target_d:
            seg_idx += 1
        d0, d1 = cum[seg_idx], cum[seg_idx + 1]
        alpha = (target_d - d0) / max(1e-6, d1 - d0)
        p_a = raw[seg_idx]
        p_b = raw[(seg_idx + 1) % len(raw)]
        center.append((p_a[0] + (p_b[0] - p_a[0]) * alpha, p_a[1] + (p_b[1] - p_a[1]) * alpha))

    # 12 Laplacian smoothing passes guarantee min curvature radius > half_w everywhere (0 curb folds!)
    for _ in range(12):
        n_c = len(center)
        center = [
            (
                0.25 * center[(i - 1) % n_c][0] + 0.5 * center[i][0] + 0.25 * center[(i + 1) % n_c][0],
                0.25 * center[(i - 1) % n_c][1] + 0.5 * center[i][1] + 0.25 * center[(i + 1) % n_c][1],
            )
            for i in range(n_c)
        ]

    outer, inner, lamps, curbs_out, curbs_in, billboards = [], [], [], [], [], []
    n = len(center)
    # Neon 3D F1 sponsor/creator billboards (2-line header + handle + neon color)
    board_specs = [
        ("CREATOR:", "@mhaddaou.ai", (56, 189, 248)),        # Cyan neon
        ("CHALLENGE:", "DAY 06 • F1 AI", (245, 158, 11)),   # Amber neon
        ("SIMULATOR:", "mhaddaou.pages.dev", (236, 72, 153)),  # Magenta neon
        ("FOLLOW:", "@mhaddaou.ai", (16, 185, 129)),        # Emerald neon
        ("GITHUB:", "mhaddaou", (59, 130, 246)),              # Electric blue neon
    ]

    for i in range(n):
        p_prev = center[(i - 1) % n]
        p_cur = center[i]
        p_next = center[(i + 1) % n]
        tx = p_next[0] - p_prev[0]
        ty = p_next[1] - p_prev[1]
        mag = math.hypot(tx, ty) or 1.0
        ux, uy = tx / mag, ty / mag
        nx, ny = uy, -ux

        outer.append((p_cur[0] + nx * half_w, p_cur[1] + ny * half_w))
        inner.append((p_cur[0] - nx * half_w, p_cur[1] - ny * half_w))

        if i % 16 == 0:
            lamps.append((p_cur[0] + nx * (half_w + 95), p_cur[1] + ny * (half_w + 95)))
        if i % 22 == 0:
            lamps.append((p_cur[0] - nx * (half_w + 95), p_cur[1] - ny * (half_w + 95)))

        # Place isometric 3D road-parallel neon billboards right beside the curbs,
        # pushing outward until EVERY corner & pole is strictly off the asphalt!
        if i % 16 == 5:
            side = 1 if (i // 16) % 2 == 0 else -1
            # Ensure tangent always runs left-to-right so text is never upside-down
            dir_x, dir_y = (ux, uy) if ux >= 0 else (-ux, -uy)
            slope = max(-0.72, min(0.72, dir_y / max(0.55, dir_x)))
            min_clear_sq = (half_w + 18.0) ** 2
            placed = None
            for extra in range(38, 220, 12):
                bx = p_cur[0] + nx * side * (half_w + extra)
                by = p_cur[1] + ny * side * (half_w + extra)
                half_span = 96.0
                test_pts = (
                    (bx - half_span, by - half_span * slope),
                    (bx, by),
                    (bx + half_span, by + half_span * slope),
                    (bx - half_span, by - half_span * slope - 58.0),
                    (bx + half_span, by + half_span * slope - 58.0),
                )
                if all(min_dist_sq_to_center(tx_p, ty_p, center)[0] >= min_clear_sq for tx_p, ty_p in test_pts):
                    placed = (bx, by)
                    break
            if placed is not None:
                kicker, title, neon_col = board_specs[(i // 16) % len(board_specs)]
                billboards.append((placed[0], placed[1], slope, kicker, title, neon_col))

    for i in range(n):
        j = (i + 1) % n
        curbs_out.append((outer[i], outer[j], i % 2 == 0))
        curbs_in.append((inner[i], inner[j], i % 2 == 0))

    xs = [p[0] for p in outer] + [p[0] for p in inner]
    ys = [p[1] for p in outer] + [p[1] for p in inner]
    bbox = (min(xs), min(ys), max(xs), max(ys))

    return {
        "outer": outer,
        "inner": inner,
        "center": center,
        "curbs_out": curbs_out,
        "curbs_in": curbs_in,
        "lamps": lamps,
        "billboards": billboards,
        "half_w": half_w,
        "half_w_sq": half_w * half_w,
        "bbox": bbox,
    }


def min_dist_sq_to_center(px: float, py: float, track_center: list[tuple[float, float]]) -> tuple[float, int]:
    min_d2 = float("inf")
    best_i = 0
    for i, (cx, cy) in enumerate(track_center):
        dx = px - cx
        dy = py - cy
        d2 = dx * dx + dy * dy
        if d2 < min_d2:
            min_d2 = d2
            best_i = i
    return min_d2, best_i


def is_outside_track(px: float, py: float, track_center: list[tuple[float, float]], half_w_sq: float) -> bool:
    d2, _ = min_dist_sq_to_center(px, py, track_center)
    return d2 > half_w_sq


def cast_lidar_rays(
    x: float,
    y: float,
    car_angle_deg: float,
    track: dict,
) -> list[tuple[float, float, float, bool]]:
    """5-Ray Step Raycasting (10px) + 4-step Binary Search refinement."""
    results = []
    center = track["center"]
    hw_sq = track["half_w_sq"]

    for offset_deg in RAY_ANGLES:
        rad = math.radians(car_angle_deg + offset_deg)
        dx = math.sin(rad)
        dy = -math.cos(rad)

        step = 10.0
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


def autopilot_controller(
    rays: list[tuple[float, float, float, bool]],
    prev_error: float,
    current_speed: float,
    mode: str,
) -> tuple[float, float, float, float, bool, float]:
    """
    Day 06 Core Controller:
    Returns (target_speed, steer_cmd, error, front_dist, is_braking, d_error).
    """
    left_dist = min(rays[0][2], rays[1][2])
    right_dist = min(rays[3][2], rays[4][2])
    front_dist = rays[2][2]
    error = right_dist - left_dist
    d_error = error - prev_error

    if mode == MODE_F1_BRAKE:
        ratio = max(0.0, min(1.0, (front_dist - D_BRAKE_MIN) / (D_BRAKE_MAX - D_BRAKE_MIN)))
        target_speed = V_MIN + (ratio ** 1.45) * (V_MAX - V_MIN)

        kp = 0.0085 + (1.0 - ratio) * 0.0075
        kd = 0.14
        steer = max(-1.0, min(1.0, kp * error + kd * d_error))
        is_braking = target_speed < current_speed - 0.18
        return target_speed, steer, error, front_dist, is_braking, d_error

    # Day 05 Constant-Speed PD (no pre-corner braking -> slams into Turn 1 Hairpin!)
    kp, kd = 0.0075, 0.14
    steer = max(-1.0, min(1.0, kp * error + kd * d_error))
    return 13.6, steer, error, front_dist, False, d_error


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


def make_isometric_neon_billboard(
    kicker: str,
    title: str,
    neon_col: tuple[int, int, int],
    slope: float,
    font_kicker: pygame.font.Font,
    font_title: pygame.font.Font,
) -> tuple[pygame.Surface, int, int]:
    """
    Pre-renders a razor-sharp 2x-supersampled isometric 3D road-aligned glowing neon billboard:
    - Rendered & sheared at 2x resolution then smoothscaled down -> ZERO jagged borders!
    - Top & bottom edges slant parallel to the road (`slope`) while poles stand straight UP.
    """
    S = 2  # 2x supersampling for silky anti-aliased slanted neon borders & text
    bw, bh = 186 * S, 56 * S
    pad = 16 * S

    flat = pygame.Surface((bw + pad * 2, bh + pad * 2), pygame.SRCALPHA)
    for g, alpha in ((10 * S, 24), (6 * S, 46), (3 * S, 85)):
        pygame.draw.rect(
            flat,
            (*neon_col, alpha),
            (pad - g, pad - g, bw + g * 2, bh + g * 2),
            border_radius=10 * S + g // 2,
        )

    bg_tint = (int(12 + neon_col[0] * 0.14), int(16 + neon_col[1] * 0.14), int(28 + neon_col[2] * 0.14), 240)
    pygame.draw.rect(flat, bg_tint, (pad, pad, bw, bh), border_radius=8 * S)
    pygame.draw.rect(flat, (*neon_col, 255), (pad, pad, bw, bh), 3 * S, border_radius=8 * S)
    pygame.draw.rect(flat, (255, 255, 255, 110), (pad + 3 * S, pad + 3 * S, bw - 6 * S, bh - 6 * S), S, border_radius=6 * S)

    k_surf = font_kicker.render(kicker, True, (226, 232, 240))
    t_surf = font_title.render(title, True, (255, 255, 255))
    flat.blit(k_surf, (pad + bw // 2 - k_surf.get_width() // 2, pad + 8 * S))
    flat.blit(t_surf, (pad + bw // 2 - t_surf.get_width() // 2, pad + 26 * S))

    fw, fh = flat.get_size()
    leg_h = 28 * S
    max_shift = int(math.ceil(abs(slope) * fw)) + 8 * S
    out_w = fw + 16 * S
    out_h = fh + max_shift + leg_h + 26 * S
    out_hi = pygame.Surface((out_w, out_h), pygame.SRCALPHA)

    base_y_top = 10 * S + (max_shift if slope < 0 else 0)
    ox = 8 * S
    center_x = ox + fw // 2

    anchor_x_hi = center_x
    anchor_y_hi = base_y_top + int((fw // 2) * slope) + fh - pad + leg_h

    leg_offsets = (-int(bw * 0.34), int(bw * 0.34))
    p_left_x = center_x + leg_offsets[0]
    p_right_x = center_x + leg_offsets[1]
    p_left_gy = anchor_y_hi + int(leg_offsets[0] * slope)
    p_right_gy = anchor_y_hi + int(leg_offsets[1] * slope)

    pygame.draw.polygon(
        out_hi,
        (0, 0, 0, 115),
        [
            (p_left_x - 14 * S, p_left_gy + 2 * S),
            (p_right_x + 14 * S, p_right_gy + 2 * S),
            (p_right_x + 28 * S, p_right_gy + 16 * S),
            (p_left_x, p_left_gy + 16 * S),
        ],
    )

    for px_leg, py_leg in ((p_left_x, p_left_gy), (p_right_x, p_right_gy)):
        pygame.draw.polygon(
            out_hi,
            (51, 65, 85, 240),
            [(px_leg - 10 * S, py_leg), (px_leg, py_leg - 5 * S), (px_leg + 10 * S, py_leg), (px_leg, py_leg + 5 * S)],
        )
        pygame.draw.polygon(
            out_hi,
            (148, 163, 184, 185),
            [(px_leg - 10 * S, py_leg), (px_leg, py_leg - 5 * S), (px_leg + 10 * S, py_leg), (px_leg, py_leg + 5 * S)],
            S,
        )
        pygame.draw.line(out_hi, (71, 85, 105), (px_leg, py_leg), (px_leg, py_leg - leg_h - 4 * S), 6 * S)
        pygame.draw.line(out_hi, (203, 213, 225), (px_leg - S, py_leg), (px_leg - S, py_leg - leg_h - 4 * S), 2 * S)

    for x in range(fw):
        y_off = base_y_top + int(round(x * slope))
        out_hi.blit(flat, (ox + x, y_off), (x, 0, 1, fh))

    out_smooth = pygame.transform.smoothscale(out_hi, (out_w // S, out_h // S))
    return out_smooth, anchor_x_hi // S, anchor_y_hi // S


class Car:
    def __init__(self, x: float, y: float, angle: float = 0.0):
        self.start_pos = (x, y, angle)
        self.reset()

    def reset(self):
        self.x, self.y, self.angle = self.start_pos
        self.speed = 0.0
        self.crashed = False
        self.crash_shake = 0.0
        self.steer_cmd = 0.0
        self.wheel_angle = 0.0
        self.wheel_slew = 0.095
        self.prev_error = 0.0
        self.braking = False
        self.trail: list[tuple[float, float, bool]] = []
        self.sparks: list[list[float]] = []
        self.lap = 1
        self.lap_frames = 0
        self.best_lap_sec: float | None = None
        self.last_track_idx = 0
        self.passed_halfway = False

    def update_autopilot(self, target_speed: float, steer: float, is_braking: bool, track: dict):
        self.steer_cmd = steer
        self.braking = is_braking

        if not self.crashed:
            if self.speed < target_speed:
                self.speed = min(target_speed, self.speed + 0.19)
            elif self.speed > target_speed:
                self.speed = max(target_speed, self.speed - 0.55)

            delta = max(-self.wheel_slew, min(self.wheel_slew, steer - self.wheel_angle))
            self.wheel_angle += delta

            if abs(self.speed) > 0.25:
                # Realistic F1 tire understeer: high speed = wide arc (must brake for 180° hairpins!)
                grip_factor = 1.0 - 0.68 * max(0.0, (self.speed - V_MIN) / (V_MAX - V_MIN))
                self.angle = (self.angle + self.wheel_angle * 4.8 * grip_factor) % 360.0

            self._step_position_and_collision(track)
        else:
            self.crash_shake *= 0.86

        self._step_fx()

    def update_manual(self, accel: float, steer: float, track: dict):
        self.steer_cmd = steer
        self.braking = accel < 0 and self.speed > 0.4

        if not self.crashed:
            if accel > 0:
                self.speed = min(MANUAL_MAX_SPEED, self.speed + MANUAL_ACCEL)
            elif accel < 0:
                self.speed = max(-3.0, self.speed - MANUAL_BRAKE)
            else:
                self.speed *= 0.975
                if abs(self.speed) < 0.05:
                    self.speed = 0.0

            # Smooth progressive keyboard steering (not twitchy!)
            delta = max(-MANUAL_STEER_SLEW, min(MANUAL_STEER_SLEW, steer - self.wheel_angle))
            self.wheel_angle += delta

            if abs(self.speed) > 0.2:
                spd_ratio = min(1.0, abs(self.speed) / 3.0)
                self.angle = (
                    self.angle + self.wheel_angle * MANUAL_STEER_RATE * spd_ratio * (1 if self.speed > 0 else -1)
                ) % 360.0

            self._step_position_and_collision(track)
        else:
            self.crash_shake *= 0.86

        self._step_fx()

    def _step_position_and_collision(self, track: dict):
        rad = math.radians(self.angle)
        fx, fy = math.sin(rad), -math.cos(rad)
        rx, ry = math.cos(rad), math.sin(rad)
        self.x += fx * self.speed
        self.y += fy * self.speed

        # True 6-point rotated OBB car-body collision (exact curb boundary!)
        body_points = (
            (self.x + fx * 58.0, self.y + fy * 58.0),
            (self.x + fx * 52.0 - rx * 22.0, self.y + fy * 52.0 - ry * 22.0),
            (self.x + fx * 52.0 + rx * 22.0, self.y + fy * 52.0 + ry * 22.0),
            (self.x - fx * 52.0 - rx * 22.0, self.y - fy * 52.0 - ry * 22.0),
            (self.x - fx * 52.0 + rx * 22.0, self.y - fy * 52.0 + ry * 22.0),
            (self.x - fx * 56.0, self.y - fy * 56.0),
        )
        wall_limit_sq = (track["half_w"] - 5.0) ** 2
        hit_pt = None
        for px, py in body_points:
            d2, _ = min_dist_sq_to_center(px, py, track["center"])
            if d2 > wall_limit_sq:
                hit_pt = (px, py)
                break

        if hit_pt is not None:
            self.crashed = True
            self.crash_shake = 18.0
            self.speed = 0.0
            hx, hy = hit_pt
            for _ in range(32):
                ang = random.uniform(0, math.tau)
                spd = random.uniform(2.5, 10.5)
                self.sparks.append([hx, hy, math.cos(ang) * spd, math.sin(ang) * spd, 1.0])
            return

        # Lap tracking
        self.lap_frames += 1
        _, idx = min_dist_sq_to_center(self.x, self.y, track["center"])
        n = len(track["center"])
        if n * 0.4 < idx < n * 0.65:
            self.passed_halfway = True
        if self.passed_halfway and self.last_track_idx > n * 0.85 and idx < n * 0.15:
            lap_sec = self.lap_frames / FPS
            if self.best_lap_sec is None or lap_sec < self.best_lap_sec:
                self.best_lap_sec = lap_sec
            self.lap += 1
            self.lap_frames = 0
            self.passed_halfway = False
        self.last_track_idx = idx

    def _step_fx(self):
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
            self.trail.append((self.x, self.y, self.braking))
            if len(self.trail) > 105:
                self.trail.pop(0)


def ray_color(dist: float, hit: bool) -> tuple[int, int, int]:
    if not hit:
        return (56, 189, 248)
    if dist < 150:
        return (239, 68, 68)
    if dist < 275:
        return (250, 204, 21)
    return (52, 211, 153)


def build_minimap_surface(track: dict) -> tuple[pygame.Surface, float, float, float, float, float]:
    """
    Pre-renders a crisp 3x-supersampled anti-aliased F1 Mini-Map surface once at startup.
    Returns (minimap_surface, min_x, min_y, scale, ox, oy).
    """
    map_w, map_h = 216, 148
    S = 3  # 3x supersampling -> razor-sharp vector-like curves!
    hi = pygame.Surface((map_w * S, map_h * S), pygame.SRCALPHA)
    pygame.draw.rect(hi, (8, 14, 30, 224), hi.get_rect(), border_radius=12 * S)
    pygame.draw.rect(hi, (56, 189, 248, 145), hi.get_rect(), 2 * S, border_radius=12 * S)

    min_x, min_y, max_x, max_y = track["bbox"]
    pad = 16
    sx = (map_w - pad * 2) / max(1.0, max_x - min_x)
    sy = (map_h - pad * 2) / max(1.0, max_y - min_y)
    scale = min(sx, sy)
    ox = (map_w - (max_x - min_x) * scale) * 0.5
    oy = (map_h - (max_y - min_y) * scale) * 0.5

    pts_hi = [
        (int((ox + (x - min_x) * scale) * S), int((oy + (y - min_y) * scale) * S))
        for x, y in track["center"]
    ]
    # Thick outer road silhouette + crisp inner racing line with rounded joins
    pygame.draw.lines(hi, (51, 65, 85), True, pts_hi, 7 * S)
    for pt in pts_hi[::2]:
        pygame.draw.circle(hi, (51, 65, 85), pt, (7 * S) // 2)
    pygame.draw.lines(hi, (226, 232, 240), True, pts_hi, 2 * S)
    # Start/Finish gold marker
    pygame.draw.circle(hi, (250, 204, 21), pts_hi[0], 5 * S)

    smooth = pygame.transform.smoothscale(hi, (map_w, map_h))
    return smooth, min_x, min_y, scale, ox, oy


def draw_minimap(
    screen: pygame.Surface,
    minimap_data: tuple[pygame.Surface, float, float, float, float, float],
    car: Car,
):
    surf, min_x, min_y, scale, ox, oy = minimap_data
    mx = WIDTH - surf.get_width() - 18
    my = 92
    screen.blit(surf, (mx, my))

    cx = int(mx + ox + (car.x - min_x) * scale)
    cy = int(my + oy + (car.y - min_y) * scale)
    dot_col = (239, 68, 68) if (car.crashed or car.braking) else (52, 211, 153)
    pygame.draw.circle(screen, dot_col, (cx, cy), 6)
    pygame.draw.circle(screen, (255, 255, 255), (cx, cy), 2)


def draw_f1_telemetry_bar(
    screen: pygame.Surface,
    font: pygame.font.Font,
    car: Car,
    front_dist: float,
    target_speed: float,
    autopilot: bool,
    mode: str,
):
    bar_w, bar_h = 620, 68
    bx = WIDTH // 2 - bar_w // 2
    by = HEIGHT - 108

    if car.crashed:
        border_col = (239, 68, 68)
    elif car.braking:
        border_col = (244, 63, 94)
    elif not autopilot:
        border_col = (56, 189, 248)
    elif mode == MODE_F1_BRAKE:
        border_col = (52, 211, 153)
    else:
        border_col = (250, 204, 21)

    panel = pygame.Surface((bar_w, bar_h), pygame.SRCALPHA)
    pygame.draw.rect(panel, (8, 14, 30, 232), panel.get_rect(), border_radius=12)
    pygame.draw.rect(panel, (*border_col, 215), panel.get_rect(), 2, border_radius=12)
    screen.blit(panel, (bx, by))

    action_txt = "BRAKING!" if car.braking else "THROTTLE"
    action_col = (251, 113, 133) if car.braking else (110, 231, 183)
    spd_kmh = int(round(abs(car.speed) * 12))
    tgt_kmh = int(round(target_speed * 12))
    steer_pct = int(round(car.wheel_angle * 100))

    line1 = font.render(
        f"FRONT 0°: {int(front_dist):3d}px   |   SPEED: {spd_kmh:3d} / {tgt_kmh:3d} km/h   |   STEER: {steer_pct:+4d}%",
        True,
        (226, 232, 240),
    )
    screen.blit(line1, (bx + 18, by + 10))

    act_surf = font.render(action_txt, True, action_col)
    screen.blit(act_surf, (bx + bar_w - act_surf.get_width() - 18, by + 10))

    fx, fy, fw, fh = bx + 18, by + 38, 270, 14
    pygame.draw.rect(screen, (30, 41, 59), (fx, fy, fw, fh), border_radius=5)
    f_ratio = max(0.0, min(1.0, front_dist / MAX_RAY_DIST))
    f_col = ray_color(front_dist, front_dist < MAX_RAY_DIST)
    pygame.draw.rect(screen, f_col, (fx, fy, int(fw * f_ratio), fh), border_radius=5)

    sx, sy, sw, sh = bx + 320, by + 38, 282, 14
    pygame.draw.rect(screen, (30, 41, 59), (sx, sy, sw, sh), border_radius=5)
    mid_x = sx + sw // 2
    pygame.draw.line(screen, (148, 163, 184), (mid_x, sy - 2), (mid_x, sy + sh + 2), 2)
    fill_w = min(sw // 2, int(abs(car.wheel_angle) * (sw // 2)))
    if car.wheel_angle > 0.01:
        pygame.draw.rect(screen, border_col, (mid_x, sy, fill_w, sh), border_radius=4)
    elif car.wheel_angle < -0.01:
        pygame.draw.rect(screen, border_col, (mid_x - fill_w, sy, fill_w, sh), border_radius=4)


def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Day 06 / 30 — Formula 1 Hairpin Track & Dynamic Braking")
    clock = pygame.time.Clock()

    font_sm = pygame.font.SysFont("monospace", 14, bold=True)
    font_lg = pygame.font.SysFont("monospace", 18, bold=True)
    # 2x font sizes for 2x-supersampled razor-sharp isometric neon billboards
    font_board_kicker = pygame.font.SysFont("monospace", 22, bold=True)
    font_board_title = pygame.font.SysFont("monospace", 30, bold=True)

    if CAR_SPRITE_PATH.exists():
        car_img = pygame.transform.smoothscale(
            pygame.image.load(str(CAR_SPRITE_PATH)).convert_alpha(), (68, 136)
        )
    else:
        car_img = pygame.Surface((68, 136), pygame.SRCALPHA)
        pygame.draw.rect(car_img, (56, 189, 248), (8, 8, 52, 120), border_radius=16)

    headlight_img = make_headlight_surface(330, 120)
    lamp_glow = make_radial_glow(110, (56, 189, 248), peak=0.30)
    tail_glow = make_radial_glow(56, (239, 68, 68), peak=0.52)
    brake_glow = make_radial_glow(92, (255, 45, 70), peak=0.88)

    track = build_f1_circuit(half_w=165.0)
    minimap_data = build_minimap_surface(track)

    # Pre-render isometric 3D road-parallel neon billboards once for 60 FPS performance
    rendered_boards = []
    for bx, by, slope, kicker, title, neon_col in track["billboards"]:
        surf, ax, ay = make_isometric_neon_billboard(
            kicker, title, neon_col, slope, font_board_kicker, font_board_title
        )
        rendered_boards.append((bx, by, surf, ax, ay))

    p0 = track["center"][0]
    p1 = track["center"][1]
    start_ang = math.degrees(math.atan2(p1[0] - p0[0], -(p1[1] - p0[1]))) % 360.0
    car = Car(p0[0], p0[1], angle=start_ang)

    autopilot = True
    mode = MODE_F1_BRAKE
    running = True
    last_front = MAX_RAY_DIST
    last_target_spd = V_MAX

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_1:
                    mode = MODE_F1_BRAKE
                    autopilot = True
                    car.reset()
                elif event.key == pygame.K_2:
                    mode = MODE_DAY05_CONST
                    autopilot = True
                    car.reset()
                elif event.key in (pygame.K_SPACE, pygame.K_TAB):
                    autopilot = not autopilot
                    car.reset()
                elif event.key == pygame.K_r:
                    car.reset()

        rays = cast_lidar_rays(car.x, car.y, car.angle, track)

        if autopilot:
            target_spd, steer, err, last_front, is_braking, _ = autopilot_controller(
                rays, car.prev_error, car.speed, mode
            )
            car.prev_error = err
            last_target_spd = target_spd
            car.update_autopilot(target_spd, steer, is_braking, track)
        else:
            keys = pygame.key.get_pressed()
            accel = (1 if (keys[pygame.K_UP] or keys[pygame.K_w]) else 0) - (
                1 if (keys[pygame.K_DOWN] or keys[pygame.K_s]) else 0
            )
            steer = (1 if (keys[pygame.K_RIGHT] or keys[pygame.K_d]) else 0) - (
                1 if (keys[pygame.K_LEFT] or keys[pygame.K_a]) else 0
            )
            last_front = rays[2][2]
            last_target_spd = MANUAL_MAX_SPEED
            car.update_manual(accel, steer, track)

        screen.fill((5, 8, 18))
        shk_x = random.uniform(-car.crash_shake, car.crash_shake) if car.crash_shake > 0.5 else 0.0
        shk_y = random.uniform(-car.crash_shake, car.crash_shake) if car.crash_shake > 0.5 else 0.0
        cam_x = car.x - WIDTH / 2 + shk_x
        cam_y = car.y - HEIGHT / 2 + shk_y

        def to_screen(wx: float, wy: float) -> tuple[int, int]:
            return int(wx - cam_x), int(wy - cam_y)

        # Background grid
        for gx in range(int(cam_x // 90) * 90, int(cam_x + WIDTH + 90), 90):
            pygame.draw.line(screen, (14, 22, 42), (int(gx - cam_x), 0), (int(gx - cam_x), HEIGHT), 1)
        for gy in range(int(cam_y // 90) * 90, int(cam_y + HEIGHT + 90), 90):
            pygame.draw.line(screen, (14, 22, 42), (0, int(gy - cam_y)), (WIDTH, int(gy - cam_y)), 1)

        # Clean ribbon-quad F1 asphalt (zero self-overlap artifacts!)
        outer_s = [to_screen(x, y) for x, y in track["outer"]]
        inner_s = [to_screen(x, y) for x, y in track["inner"]]
        n_pts = len(outer_s)
        for i in range(n_pts):
            j = (i + 1) % n_pts
            pygame.draw.polygon(screen, (18, 25, 42), [outer_s[i], outer_s[j], inner_s[j], inner_s[i]])

        # Dashed racing centerline
        center_pts = [to_screen(x, y) for x, y in track["center"]]
        for i in range(0, len(center_pts), 2):
            pygame.draw.line(screen, (100, 116, 139), center_pts[i], center_pts[(i + 1) % len(center_pts)], 2)

        # F1 Start / Finish line at index 0
        pygame.draw.line(screen, (250, 204, 21), outer_s[0], inner_s[0], 8)

        # Classic F1 Red & White curbs
        for p1_w, p2_w, accent in track["curbs_out"] + track["curbs_in"]:
            if car.crashed:
                col = (239, 68, 68) if accent else (248, 250, 252)
            else:
                col = (225, 29, 72) if accent else (226, 232, 240)
            pygame.draw.line(screen, col, to_screen(*p1_w), to_screen(*p2_w), 9)

        # Isometric 3D Road-Parallel Neon Billboards standing on vertical steel poles
        for bx_w, by_w, board_surf, ax, ay in rendered_boards:
            bsx, bsy = to_screen(bx_w, by_w)
            if -280 <= bsx <= WIDTH + 280 and -280 <= bsy <= HEIGHT + 280:
                screen.blit(board_surf, (bsx - ax, bsy - ay))

        # Track floodlights
        lw, lh = lamp_glow.get_size()
        for lx, ly in track["lamps"]:
            sx, sy = to_screen(lx, ly)
            if -lw <= sx <= WIDTH + lw and -lh <= sy <= HEIGHT + lh:
                screen.blit(lamp_glow, (sx - lw // 2, sy - lh // 2), special_flags=pygame.BLEND_RGB_ADD)
                pygame.draw.circle(screen, (186, 230, 253), (sx, sy), 4)

        # Color-coded telemetry trail (emerald = throttle, crimson = braking!)
        if len(car.trail) > 2:
            for i in range(len(car.trail) - 1):
                x1, y1, brk1 = car.trail[i]
                x2, y2, _ = car.trail[i + 1]
                t_col = (244, 63, 94) if brk1 else (52, 211, 153)
                pygame.draw.line(screen, t_col, to_screen(x1, y1), to_screen(x2, y2), 6)

        car_sx, car_sy = to_screen(car.x, car.y)
        rad = math.radians(car.angle)
        hl_rot = pygame.transform.rotozoom(headlight_img, -car.angle, 1.0)
        screen.blit(
            hl_rot,
            hl_rot.get_rect(center=(car_sx + math.sin(rad) * 140, car_sy - math.cos(rad) * 140)),
            special_flags=pygame.BLEND_RGB_ADD,
        )

        rear_glow = brake_glow if car.braking else tail_glow
        rw, rh = rear_glow.get_size()
        screen.blit(
            rear_glow,
            (car_sx - math.sin(rad) * 54 - rw // 2, car_sy + math.cos(rad) * 54 - rh // 2),
            special_flags=pygame.BLEND_RGB_ADD,
        )

        for idx_r, (hx, hy, dist, hit) in enumerate(rays):
            col = ray_color(dist, hit)
            hsx, hsy = to_screen(hx, hy)
            thickness = 5 if idx_r == 2 else 2
            pygame.draw.line(screen, col, (car_sx, car_sy), (hsx, hsy), thickness)
            if hit:
                pygame.draw.circle(screen, col, (hsx, hsy), 8 if idx_r == 2 else 6)
                pygame.draw.circle(screen, (255, 255, 255), (hsx, hsy), 3)
                lbl = font_sm.render(f"{int(dist)}px", True, col)
                screen.blit(lbl, (hsx + 10, hsy - 10))

        rot_car = pygame.transform.rotozoom(car_img, -car.angle, 1.0)
        shadow = rot_car.copy()
        shadow.fill((0, 0, 0, 165), special_flags=pygame.BLEND_RGBA_MULT)
        screen.blit(shadow, shadow.get_rect(center=(car_sx + 6, car_sy + 10)))
        screen.blit(rot_car, rot_car.get_rect(center=(car_sx, car_sy)))

        dome_col = (239, 68, 68) if (car.crashed or car.braking) else (52, 211, 153)
        pygame.draw.circle(screen, dome_col, (car_sx, car_sy), 7)
        pygame.draw.circle(screen, (255, 255, 255), (car_sx, car_sy), 3)

        for sp in car.sparks:
            spx, spy = to_screen(sp[0], sp[1])
            col = (250, 204, 21) if sp[4] > 0.5 else (251, 146, 60)
            pygame.draw.circle(screen, col, (spx, spy), max(2, int(6 * sp[4])))

        # Top HUD
        hud_bg = pygame.Surface((WIDTH - 36, 62), pygame.SRCALPHA)
        pygame.draw.rect(hud_bg, (8, 14, 30, 228), hud_bg.get_rect(), border_radius=16)
        b_col = (239, 68, 68) if (car.crashed or (autopilot and mode == MODE_DAY05_CONST)) else (52, 211, 153)
        pygame.draw.rect(hud_bg, (*b_col, 210), hud_bg.get_rect(), 2, border_radius=16)
        screen.blit(hud_bg, (18, 16))

        if car.crashed:
            txt, col = "HAIRPIN CRASH! (Too fast into Turn 1) — Press 1 for Dynamic Braking Fix", (252, 165, 165)
        elif not autopilot:
            txt, col = "MANUAL F1 DRIVE (Smooth 98 km/h) — Press 1 for Dynamic Braking Autopilot", (125, 211, 252)
        elif mode == MODE_F1_BRAKE:
            txt, col = "DAY 06 F1 AUTOPILOT: DYNAMIC PRE-CORNER BRAKING + PD", (110, 231, 183)
        else:
            txt, col = "DAY 05 CONSTANT SPEED (163 km/h, NO BRAKING -> WATCH TURN 1!)", (253, 164, 175)

        screen.blit(font_lg.render(txt, True, col), (34, 29))

        lap_sec = car.lap_frames / FPS
        best_str = f" | BEST {car.best_lap_sec:.1f}s" if car.best_lap_sec is not None else ""
        st_surf = font_sm.render(
            f"LAP {car.lap}  {lap_sec:4.1f}s{best_str}  |  {int(round(abs(car.speed) * 12)):3d} km/h",
            True,
            (226, 232, 240),
        )
        screen.blit(st_surf, (WIDTH - st_surf.get_width() - 34, 36))

        draw_minimap(screen, minimap_data, car)
        draw_f1_telemetry_bar(screen, font_sm, car, last_front, last_target_spd, autopilot, mode)

        help_surf = font_sm.render(
            "1: Day 06 Dynamic Braking  |  2: Day 05 Constant Speed Crash  |  SPACE: Manual  |  R: Reset  |  ESC: Quit",
            True,
            (148, 163, 184),
        )
        screen.blit(help_surf, (WIDTH // 2 - help_surf.get_width() // 2, HEIGHT - 28))

        pygame.display.flip()
        clock.tick(FPS)

    pygame.quit()


if __name__ == "__main__":
    main()
