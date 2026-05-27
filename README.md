# CS225a Basketball Throw — Rizon4s

A Flexiv Rizon 4s robotic arm simulation that throws a basketball into a hoop.
SAI robotics libraries).

## What it does

The robot executes a 5-state throw sequence:

| State | Description |
|-------|-------------|
| **POSTURE** | Move to a neutral ready position |
| **WINDUP** | Pull arm back into throwing wind-up |
| **THROW** | High-gain drive toward follow-through target, generating ~6–7 m/s at the EE |
| **FOLLOWTHROUGH** | Continue motion after ball release |
| **DONE** | Hold final pose, print ball position |

Ball release is triggered when EE speed > 5.5 m/s at a launch angle between 35° and 65° above horizontal.
The ball is then a free rigid body under gravity and travels to the hoop at (4.0, 0, 3.05) m.

## Prerequisites

- [cs225a course framework](https://github.com/manips-sai-org) with SAI libraries built and installed
  - `sai-simulation`, `sai-graphics`, `sai-model`, `sai-primitives`, `sai-common`
- Redis (must be running: `redis-server`)
- CMake ≥ 3.16, C++17 compiler
- Eigen 3.4.x

## Setup

1. **Drop this folder** into `cs225a/project_starter/basket/`

2. **Add the subdirectory** to `cs225a/project_starter/CMakeLists.txt`:
   ```cmake
   add_subdirectory(basket)
   ```

3. **Create a mesh symlink** so the URDF can find the Rizon4s visual meshes:
   ```bash
   ln -sf /path/to/cs225a/urdf_models/flexiv/meshes/rizon4s \
          cs225a/project_starter/basket/rizon4s
   ```

4. **Build** from the cs225a build directory:
   ```bash
   cd cs225a/build
   cmake ..
   make simviz_basket controller_basket
   ```

## Running

Open two terminals from `cs225a/project_starter/basket`:

**Terminal 1 — simulation + visualization:**
```bash
cd ~/cs225_wd/cs225a/project_starter/basket
~/cs225_wd/cs225a/bin/basket/simviz_basket
```

**Terminal 2 — controller (after the window opens):**
```bash
cd ~/cs225_wd/cs225a/project_starter/basket
~/cs225_wd/cs225a/bin/basket/controller_basket
```

## Debug Logging

Each run writes CSV logs to `cs225a/project_starter/basket/logs/`:

- `controller_log_YYYYMMDD_HHMMSS.csv`
- `simviz_log_YYYYMMDD_HHMMSS.csv`

To plot the latest run:

```bash
cd ~/cs225_wd/cs225a/project_starter/basket
python3 plot_logs.py
```

The plotting script expects `matplotlib` and `pandas`.

## File overview

| File | Purpose |
|------|---------|
| `simviz.cpp` | Physics (ODE via SaiSimulation) + graphics + ball grip/release + score detection |
| `controller.cpp` | State-machine controller (JointTask PD, 5 states) |
| `redis_keys.h` | Shared Redis key constants |
| `world_basketball.urdf` | World: robot, basketball, hoop, court, lights, cameras |
| `Rizon4s_gripper.urdf` | Rizon4s arm — gripper geometry merged into flange link |
| `CMakeLists.txt` | Build configuration |

## Projectile motion math

Release point ≈ (0.90, 0, 2.10) m, hoop centre = (4.00, 0, 3.05) m:

```
Δx = 3.10 m,  Δz = 0.95 m,  θ = 50°
v² = g·Δx² / (2·cos²θ·(Δx·tanθ − Δz))  ≈  41.6
v  ≈ 6.45 m/s
```
