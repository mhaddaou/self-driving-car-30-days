# Day 04 / 30 — First Autonomous Drive (`if/else` Bang-Bang Controller)

Connects Day 03's 5-Ray LiDAR (`-60°, -30°, 0°, +30°, +60°`) directly to a 4-line `if/else` controller so the car drives hands-off for the very first time—and immediately exposes why binary steering fails on curves.

## Core Logic (4 Lines)

```python
left_dist = min(rays[0][2], rays[1][2])    # -60° and -30° rays
right_dist = min(rays[3][2], rays[4][2])   # +30° and +60° rays

if left_dist < right_dist:
    steer = +1.0   # Wall closer on left -> FULL RIGHT (+100%)
else:
    steer = -1.0   # Wall closer on right -> FULL LEFT (-100%)
```

## Why Does It Wobble & Crash?
Because `if/else` is a **bang-bang (ON/OFF)** controller: it only knows **full right (`+100%`)** or **full left (`-100%`)**—never *"turn just 15%"*. On a curve, each correction overshoots the centerline, causing violent ping-pong oscillation until the car slams into the outer wall.

## Run Locally

```bash
pip install pygame
python day04/day04_autopilot_ifelse.py
```

## Controls
- `SPACE` / `TAB` — Toggle between **IF/ELSE Autopilot** and **Manual Drive**
- `Arrows` / `WASD` — Drive manually
- `R` — Reset car to start line
- `ESC` — Quit

## Try It Live in Your Browser / Phone
No installation needed: [https://mhaddaou.pages.dev](https://mhaddaou.pages.dev)
