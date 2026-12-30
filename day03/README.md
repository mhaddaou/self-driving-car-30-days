# 🔴 Day 03 / 30 — LiDAR Raycasting Lasers (Python + Pygame)

Interactive 5-beam **LiDAR Raycasting** simulator built from scratch with **Python** and **Pygame** — comparing all 3 engineering iterations live:

- **Mode `1` (Bug #1):** No wall collision check (lasers pierce through barriers)
- **Mode `2` (Bug #2):** Naive 1px step raycasting (heavy CPU checks → FPS drop)
- **Mode `3` (Pro Fix):** **8px Step Raycasting + 4-step Binary Search** (0.5px precision at locked 60 FPS!)

## ▶️ How to Run

From the repository root:

```bash
pip install -r requirements.txt
python day03/day03_lidar.py
```

## 🎮 Controls

| Key | Action |
| :--- | :--- |
| `UP / W` | Accelerate |
| `DOWN / S` | Brake / Reverse |
| `LEFT / A` | Steer Left |
| `RIGHT / D` | Steer Right |
| `1` | **Bug #1:** No Collision Check |
| `2` | **Bug #2:** Naive 1px Raycasting (Slow FPS) |
| `3` | **Pro Fix:** Step 8px + Binary Search (60 FPS) |
| `R` | Reset Car Position |
| `ESC` | Quit |
