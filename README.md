# Heading control of a mobile robot — PD vs fuzzy logic vs neural network

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![PyTorch](https://img.shields.io/badge/PyTorch-MLP-EE4C2C?logo=pytorch&logoColor=white)

A 133 kg differential-drive warehouse robot, simulated in Gazebo, has to **turn in place to a
target heading as fast as possible without overshooting**. Its turning speed is capped at
3.49 rad/s and it cannot stop instantly, so a controller tuned for one turn size can overshoot on
another.

Three controllers are compared in exactly the same 20 Hz ROS 2 loop, with the same inputs
(heading error *e* and its rate *de/dt*) — only the control law changes:

| Controller | Idea |
|---|---|
| **PD** | classic baseline, ω = Kp·e + Kd·de/dt (Kp = 3, Kd = 0.2) |
| **Mamdani fuzzy** | 25 rules written like a driver would say them: *"small error but already turning fast → slow down"* |
| **MLP 2-32-32-1** | neural network trained by **imitation** of the fuzzy controller (behavioral cloning) |

📄 Full paper (IEEE style): [paper/TASI_Paper.pdf](paper/TASI_Paper.pdf)

## Key results

| Test (Gazebo) | PD | Fuzzy | MLP |
|---|---|---|---|
| 90° turn — settling time | 1.35 s | 1.45 s | 1.50 s |
| 170° turn — overshoot | **22.3 %** | 0.2 % | **0 %** |
| 170° turn — settling time | 3.40 s | 2.00 s | 2.05 s |
| Computation time per command | — | 0.67 ms | **0.013 ms** |

- On small and medium turns the three controllers behave almost identically.
- On a large 170° turn the PD overshoots by 22 %; the fuzzy controller brakes according to the
  current speed and does not.
- The MLP copies the fuzzy controller with **R² = 0.998** on 22 unseen test turns
  (a linear model only reaches 0.922) and runs **51× faster** — but it is only reliable in
  situations covered by its training data.

<p align="center">
  <img src="paper/figures/fig6_step170.png" width="70%" alt="170 degree turn: PD overshoots, fuzzy and MLP do not">
</p>

## How it works

<p align="center">
  <img src="paper/figures/fig1_flowchart.png" width="80%" alt="Offline learning and online control loop">
</p>

1. **Offline** — the tuned fuzzy controller drives the robot through 151 random turns
   (9,000 samples at 20 Hz). The data are scaled to [−1, 1] and split *by turn*
   (70 / 15 / 15 %) so that near-identical neighbouring samples never leak into the test set.
2. **Training** — MSE loss, Adam, early stopping on validation (best epoch 174, ~17 s on CPU).
   Output layer `3.49·tanh(·)` so the command can never exceed the robot limit.
3. **Online** — a shared base node reads odometry, computes the wrapped error, calls
   `compute(e, dt) → ω`, saturates and publishes. On the robot, the MLP runs as three NumPy
   matrix products (same output as PyTorch to within 4×10⁻⁷ rad/s).

| Fuzzy membership functions | Fuzzy control surface |
|---|---|
| ![membership](paper/figures/fig3_membership.png) | ![surface](paper/figures/fig5_surface.png) |

## Repository structure

```
src/
  tasi_description/            robot model (amr_q3) and warehouse world
  tasi_bringup/                launch files, Gazebo ↔ ROS 2 bridge config
  tasi_control/                ROS 2 nodes
    controller_base.py         common 20 Hz loop (odometry, error, saturation, CSV log)
    pid_controller.py          PD / PID
    fuzzy_controller.py        Mamdani fuzzy controller
    nn_controller.py           MLP controller (NumPy inference)
    collect_data.py            dataset recorder
multilayer_perceptron_model/
  fuzzy_dataset.csv            9,000 samples (turn, e, de/dt, ω)
  train_mlp.py                 training script
  mlp.pt, mlp.npz              trained weights (PyTorch / NumPy)
  evaluate_mlp.py              offline accuracy, input-plane error, timing
  linear_baseline.py           linear least-squares baseline
scripts/
  compare.sh                   closed-loop tests: 3 controllers × 30°, 90°, 170°
  plot_results.py              metrics: rise time, overshoot, settling time, IAE
  paper_figures.py             all figures of the paper
results/                       CSV logs of every Gazebo run used in the paper
paper/                         paper (PDF + Word) and figures
```

## Getting started

Tested on Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Python 3.12.

```bash
colcon build && source install/setup.bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
```

**Run a single test**

```bash
# terminal 1 — simulation (add gui:=false for headless)
ros2 launch tasi_bringup sim.launch.py

# terminal 2 — one 90° step with the controller of your choice
ros2 run tasi_control pid   --ros-args -p kp:=3.0 -p kd:=0.2 -p step_deg:=90.0
ros2 run tasi_control fuzzy --ros-args -p step_deg:=90.0
ros2 run tasi_control nn    --ros-args -p step_deg:=90.0
```

**Rebuild the dataset and retrain the network**

```bash
ros2 run tasi_control collect --ros-args -p n_steps:=150 -p out:=multilayer_perceptron_model/fuzzy_dataset.csv
.venv/bin/python multilayer_perceptron_model/train_mlp.py
.venv/bin/python multilayer_perceptron_model/linear_baseline.py
source /opt/ros/jazzy/setup.bash && .venv/bin/python multilayer_perceptron_model/evaluate_mlp.py
```

**Full comparison and figures**

```bash
bash scripts/compare.sh        # starts Gazebo itself
source /opt/ros/jazzy/setup.bash && .venv/bin/python scripts/paper_figures.py
```

## Context

Project for the course *Advanced Techniques for Intelligent Systems* (TASI) — National
Engineering School of Sousse (ENISO), University of Sousse, supervised by Prof. Akkari Hanen.

Team: Amine Nsiri, Jasser Chaabane, Eya Selmi, Adim Jebali.
