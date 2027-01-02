# Day 06 / 30 — Formula 1 Hairpin Track & Dynamic Corner Braking

Upgrades Day 05's PD steering controller onto a **Formula 1-style Grand Prix circuit** (long main straight, sharp Turn 1 hairpin, S-chicane, and tight final corner) by linking the **front `0°` LiDAR ray** directly to target speed.

## The Problem (Day 05 Constant Speed)
On a gentle oval, constant speed works fine. On an F1 hairpin, entering at `146 km/h` with zero pre-corner braking pushes the car straight into the outer barrier.

## The Fix (Dynamic Pre-Corner Braking)
```python
front_dist   = rays[2][2]  # Center 0° LiDAR ray
ratio        = clamp((front_dist - D_BRAKE_MIN) / (D_BRAKE_MAX - D_BRAKE_MIN), 0.0, 1.0)
target_speed = V_MIN + (ratio ** 1.35) * (V_MAX - V_MIN)
```
- **Main Straight (`front_dist >= 410px`):** Full throttle up to `162 km/h`.
- **Approaching Hairpin (`front_dist < 350px`):** Automatic pre-corner braking (red brake lights + crimson trail) down to `~50 km/h`, then full throttle on exit.

## Controls
- **`1`** — Day 06 Dynamic Braking + PD (completes clean F1 laps!)
- **`2`** — Day 05 Constant Speed Bug (crashes into Turn 1 Hairpin)
- **`SPACE` / `TAB`** — Manual Drive (WASD / Arrows — try to beat the AI lap time!)
- **`R`** — Reset Car
- **`ESC`** — Quit

## Run Locally
```bash
python day06/day06_f1_braking.py
```
