# Zero-Solver AL-SQP Nonlinear MPC (NMPC) — Quadrotor & Autonomous Vehicle Benchmark

[![Full 3-Lang Source on Gumroad](https://img.shields.io/badge/Gumroad-Full%203--Lang%20Source%20%2439%20Launch-FF90E8?style=for-the-badge&logo=gumroad&logoColor=black)](https://gumroadalbert.gumroad.com/l/nmpc-al-sqp-3lang)
[![Free ROS 2 Debug Skill](https://img.shields.io/badge/Free%20%240%2B-ROS%202%20Autonomy%20Debug%20Skill-22C55E?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **Showcase & Whitepaper Repository:** This public repository hosts the live demonstration media, verified 3-language benchmark results, and full LaTeX mathematical derivation whitepaper. Full **C++17 (Eigen3 only) + Pure-NumPy Python + 0-Toolbox Base MATLAB** source code is available on [Gumroad (Launch price: $39)](https://gumroadalbert.gumroad.com/l/nmpc-al-sqp-3lang).

![AL-SQP NMPC Live Demo](docs/media/nmpc_demo.gif)

---

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。

## Why Hand-Written Analytical-Jacobian AL-SQP?

Most open-source Nonlinear MPC stacks force you through `Ipopt`, `CasADi`, `acados`, or `OSQP` CMake/Fortran build chains — or require MATLAB's paid Optimization Toolbox (`fmincon` / `quadprog`).

This benchmark evaluates a clean, zero-external-solver **Single-Shooting Analytical-Jacobian Augmented Lagrangian SQP (AL-SQP) + O'Donoghue–Candès Adaptive-Restart FISTA Box-QP** engine with **0.000000 cross-language trajectory drift** across **C++17 (Eigen3 only)**, **Pure-NumPy Python**, and **Pure Base MATLAB (0 paid toolboxes)**.

---

## Verified Benchmark Results (C++17 `-O3` & Pure-NumPy Parity)

| Benchmark Project | Key Physical Constraints | Verified Accuracy & Safety | C++17 Mean Solve Time | C++ vs. Python Max Diff |
|---|---|---|---:|---:|
| **01 · Nonlinear Terminal-Equality NMPC** (`N=12`) | Hard box `\|u\| <= 5.0`, Hestenes–Powell AL `x(N)=0` | `max \|\|x(N)\|\| = 8.18e-6`, `\|u\|_max = 3.3469` | **`0.22–0.30 ms/step`** (>3,300 Hz) | `0.000000` |
| **02 · 6-State Underactuated 2D Quadrotor** (`25 Hz`, 3 WP) | Dual thrust `[0, 14] N`, pitch barrier `\|theta\| <= 30°` | Final hover error **`1.94 cm`**, peak pitch **`28.03°`** | **`0.84–1.00 ms/step`** (1,000+ Hz) | `0.000000` |
| **03 · 4-State Autonomous Vehicle 3-Obstacle Avoidance** (`20 Hz`) | Hard steering `\|delta\| <= 25°`, exact circular barriers | Min clearance **`+0.319 m`** (**0 collisions**), `v = 10.00 m/s` | **`0.59–0.64 ms/step`** (1,550+ Hz) | `0.000000` |

### 3-in-1 Benchmark Overview & Live Dark-HUD Captures

![3-in-1 Benchmark Overview](docs/media/03_Benchmark_Overview_EN.png)

![Live Dark-HUD Frames Showcase](docs/media/04_Live_Frames_Showcase_EN.png)

- **Full Technical Whitepaper (LaTeX Markdown):** [docs/Whitepaper_AL_SQP_NMPC_Analytical_Jacobians.md](docs/Whitepaper_AL_SQP_NMPC_Analytical_Jacobians.md)
- **Full 1080p MP4 Demo:** [docs/media/02_Demo_1080p_NMPC_3Lang_EN.mp4](docs/media/02_Demo_1080p_NMPC_3Lang_EN.mp4)

---

## Get the Complete 3-Language Source Package

👉 **[Download Full C++17 + Pure NumPy + 0-Toolbox MATLAB Source ZIP (Launch price: $39)](https://gumroadalbert.gumroad.com/l/nmpc-al-sqp-3lang)**

Includes:
- Pure C++17 Eigen3-only AL-SQP + Adaptive-Restart FISTA Box-QP solver (`common/EigenFistaBoxQP.hpp` + 3 CMake projects)
- Bit-exact Pure-NumPy Python parity port (zero SciPy/CasADi/Ipopt)
- Bit-exact Pure Base MATLAB (`R2018b+`, 0 paid toolboxes) parity port with dark-HUD animation
- Unified 1080p live streaming & replay HUD (`live_nmpc_visualizer.py`) + LaTeX whitepaper

---

## Related Autonomous Driving & Robotics Tools

| Project | Highlights | Links |
|---|---|---|
| **PNC-Diag MCP (OSS + Pro)** | Offline ROS 2 `.mcap`/`.db3` root-cause diagnosis & CI KPI gates (`uvx pnc-diag-mcp`) | [GitHub OSS](https://github.com/VictorLiu0725/pnc-diag-mcp) · [Pro ($39)](https://gumroadalbert.gumroad.com/l/pnc-diag-pro) |
| **Autonomy Debug (Agent Skill)** | **FREE ($0+ PWYW)** — 73-file evidence-gated ROS 2 debugging workflow for AI coding agents | [Free Download ($0+)](https://gumroadalbert.gumroad.com/l/autonomy-debug) |
| **3D Spatiotemporal DP + AL-iLQR** | 5-State RK4 (`7.71e-10`), `<= 0.5 mm` stop-line accuracy (`-225x` vs CILQR), >200 Hz 3-Lang | [GitHub Showcase](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark) · [Source ($39)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang) |
| **GameCILQR C++17 (6 Scenes)** | Continuous game-theoretic planner, `0.074–0.101 ms/step`, 60/60 Monte-Carlo 0 collisions | [GitHub Showcase](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving) · [Source ($39)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17) |
| **AL-SQP NMPC (Drone + Vehicle)** | Zero-solver C++17 + Pure NumPy + 0-Toolbox MATLAB (`0.22–1.00 ms/step`) | [GitHub Showcase](https://github.com/VictorLiu0725/nmpc-al-sqp-quadrotor-vehicle) · [Source ($39)](https://gumroadalbert.gumroad.com/l/nmpc-al-sqp-3lang) |
| **ROS-Free EUDM Behavioral Planner** | EPSILON-style 5-Layer DCP-Tree, `0.47–1.08 ms/step` C++17 + Python + MATLAB, 6 scenes | [GitHub Showcase](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner) · [Source ($39)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang) |
| **Vehicle Dynamics MPC & Tube-MPC** | Zero-OSQP `2.2 us/step` C++17, `-81.5%` wet+crosswind RMS + 12 Progressive MPC Labs | [GitHub Showcase](https://github.com/VictorLiu0725/vehicle-dynamics-tube-mpc-cpp17) · [Source ($39)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17) |
| **Anti-Carsickness Lattice Pro** | 3-tier 0-toolbox MATLAB multi-lane Lattice, `-61.6%` mean motion sickness at 70 km/h | [GitHub Showcase](https://github.com/VictorLiu0725/anti-carsickness-lattice-planner) · [Source ($34)](https://gumroadalbert.gumroad.com/l/anti-carsickness-lattice) |
| **Apollo EM Planner + Eigen3 FEM** | Standalone SL+ST closed-loop + `0.29 ms` Zero-OSQP Eigen3 FEM smoother (`-89.8%` peak `\|kappa\|`) | [GitHub Showcase](https://github.com/VictorLiu0725/apollo-em-planner-eigen-fem) · [Source ($34)](https://gumroadalbert.gumroad.com/l/apollo-em-planner-fem) |

> 🇨🇳 **国内用户便捷获取（B站小店 · 微信/支付宝）**：欢迎前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。
