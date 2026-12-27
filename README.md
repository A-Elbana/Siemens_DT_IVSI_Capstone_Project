<h1 align="center">Line Follower Digital Twin</h1>

<p align="center">
  <img src="docs/images/banner.png" alt="A robot following a curved line">
</p>

<p align="center"><b>A line-following robot, its PID controller and a live plot, running as three programs on a simulated network</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/Python-3-3a3a3a?style=flat-square&labelColor=1c1c1c" alt="Python: 3">
  <img src="https://img.shields.io/badge/Network-Siemens%20Innexis%20VSI-3a3a3a?style=flat-square&labelColor=1c1c1c" alt="Network: Siemens Innexis VSI">
  <img src="https://img.shields.io/badge/Control-PID-3a3a3a?style=flat-square&labelColor=1c1c1c" alt="Control: PID">
</p>

<p align="center">
  <a href="#overview">Overview</a> ·
  <a href="#how-it-works">How it works</a> ·
  <a href="#results">Results</a> ·
  <a href="#setup">Setup</a> ·
  <a href="#settings">Settings</a>
</p>

---

## Overview

From building the project to a full run:

https://github.com/user-attachments/assets/adc3870e-9654-4b52-8203-b4dc8ec7482d

- A two-wheeled robot starts away from a line, finds it, and follows it to the end.
- The robot is not perfect. Its sensors are noisy, its motors take time to react, and its right wheel always runs too fast.
- The robot and its controller share no memory. They only exchange messages, as they would on real hardware.
- The full write-up is in the [report](Experiment%20Results/Report.pdf).

## How it works

### Three programs, one network

![The robot sends its errors over the network to the controller and the plotter, and the controller sends steering back](docs/images/clients.png)

Siemens Innexis Virtual System Interconnect (VSI) connects the three programs over a simulated Ethernet network. Each one has its own MAC and IP address, and time moves in steps of 10 ms. When the robot reaches the end, it tells the other two to stop.

### The robot

The robot moves along a circle whose centre and radius follow from its two wheel speeds, the usual model for this kind of robot. Three faults are added:

| Fault | Value |
|---|---|
| Right wheel too fast | 25% to 55%, picked at random for each run |
| Slow motors | A time constant of 0.05 s |
| Sensor noise | A standard deviation of 3 cm and 0.1 rad |

### The controller

The robot has two errors to correct: how far it is from the line, and how far it points away from it. As in a Stanley controller, the distance becomes an angle, so that one PID controller can handle both.

![The lateral and heading errors combine into one error, which sets the steering and the two wheel speeds](docs/images/errors.png)

## Results

### Straight line

![P stays about 9 cm from the line, PI reaches it but swings, and PID reaches it with smaller swings](docs/images/straight.png)

- **P** stops beside the line. The fast wheel keeps pushing it away, and a constant error gives only a constant correction.
- **PI** adds up the error over time, which cancels the fast wheel, but the robot swings around the line.
- **PID** also reacts to how quickly the error changes, which calms the swings.

These were measured through VSI, for the report:

| Controller | Kp, Ki, Kd | Start (cm, cm, rad) | Overshoot | Settling time | Final error |
|---|---|---|---:|---:|---:|
| P | 8, 0, 0 | 100, 400, 0 | 0 cm | did not settle | 10.5 cm |
| PI | 5, 1.5, 0 | 100, 400, 0 | 17.7 cm | did not settle | 2.0 cm |
| PID | 4.5, 1.47, 9.8 | 100, 350, −0.6 | **0.5 cm** | **8.3 s** | **0.1 cm** |

The PID run started closer to the line, so its overshoot and settling time are not directly comparable. The picture above starts all three from the same place. *Settled* means staying within 2 cm of the line.

### Curved line

![On the curve, PD runs beside the path while PID gets back onto it](docs/images/curve.png)

Without the integral part (PD), the robot drives beside the curve and never gets onto it. With it, the robot stays within about 11 cm in the report's run, even in the bends.

<details>
<summary>How the two pictures were made</summary>

They use this project's own `robot_model.py` and `controller.py`, run directly in one Python loop without VSI, so that every controller gets the same start, noise and wheel fault (42%). The gains are those in the table, except Kp = 4.6 for PID, which is the value in `client2_stub.py`. PD uses the same gains with Ki = 0. They show the robot's true position, without the sensor noise.

</details>

The original plots of every experiment, including the runs with more noise, are in [`Experiment Results`](Experiment%20Results).

## Setup

You need Linux with **Siemens Innexis VSI**, which requires a license, and Python 3 with:

```bash
pip install numpy matplotlib pyqtgraph PyQt6
```

1. Generate the three programs:

```bash
vsiBuild -f vsiBuildCommands
```

2. Copy the robot, the controller and the plotter into them:

```bash
bash copy_components.bash
```

3. VSI has now written `client1.py`, `client2.py` and `client3.py`, in `line_follower/src/client1/` and so on. Paste the numbered blocks of `client1_stub.py`, `client2_stub.py` and `client3_stub.py` into the matching custom code regions. For client 3, also make the change described at the end of its stub.
4. Build and run:

```bash
cd line_follower
make build
make sim
```

A window plots both errors live. At the end, the overshoot, settling time and final error are printed, and the plot is saved as `plot_kpis.png`.

## Settings

| Setting | Where |
|---|---|
| Start position, speed, straight or curved line | `client1_stub.py` |
| PID gains | `client2_stub.py` |
| Noise, motor delay and wheel fault | `components/robot_model.py` |
| Time step and longest run | `vsiBuildCommands` |

## Project layout

| Path | Contents |
|---|---|
| `components/` | The robot, the controller and the plotter |
| `client1_stub.py` to `client3_stub.py` | The code to paste into each generated program |
| `vsiBuildCommands` | The network: addresses, ports and signals |
| `Experiment Results/` | The report and its plots |
