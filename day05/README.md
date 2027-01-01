# Day 05 / 30 — Smooth PID Steering Controller (Proportional + Derivative)

Replaces Day 04's binary `if/else` bang-bang steering (`±100%`) with a continuous **PD Controller** driven by the 5-Ray LiDAR distances, allowing the car to carve smooth curves at `120 km/h` without oscillating or crashing.

## Core Math

```python
left_dist  = min(rays[0][2], rays[1][2])    # -60° and -30° rays
right_dist = min(rays[3][2], rays[4][2])    # +30° and +60° rays

error   = right_dist - left_dist            # Cross-track offset (+ right, - left)
d_error = error - prev_error                # Rate of change (damping / "shock absorber")

steer = max(-1.0, min(1.0, Kp * error + Kd * d_error))
```

## Why `P` Alone Crashes at High Speed (and Why `D` Fixes It)
- **Proportional (`P = Kp · error`):** Acts like a **spring** pulling the car back toward the centerline. At high speed (`120 km/h`), high `Kp` without damping (`Kd = 0`) causes phase lag — the car swings wider every oscillation until it slams into the outer barrier.
- **Derivative (`D = Kd · Δe`):** Acts like a **shock absorber (`Amortisseur`)**, braking the steering wheel as the error shrinks so the car settles dead-center with zero overshoot (`Kp = 0.0075, Kd = 0.14`).

## Run Locally

```bash
pip install pygame
python day05/day05_pid_steering.py
```

## Controls
- `1` — **PD Smooth Controller** (`Kp = 0.0075, Kd = 0.14` — clean high-speed laps)
- `2` — **P-Only High-Speed Bug** (`Kp = 0.055, Kd = 0.0` — watch undamped oscillation crash)
- `3` — **Day 04 `if/else` Comparison** (`±100%` bang-bang wobble)
- `SPACE` / `TAB` — Toggle **Manual Drive** (`Arrows` / `WASD`)
- `R` — Reset car to start line
- `ESC` — Quit

## Try It Live in Your Browser / Phone
No installation needed: [https://mhaddaou.pages.dev](https://mhaddaou.pages.dev)
