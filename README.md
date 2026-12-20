# UR5e Ball Pooler

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![Simulator](https://img.shields.io/badge/Simulator-MuJoCo_%7C_URSim-orange)
![Robot](https://img.shields.io/badge/Robot-Universal_Robots_UR5e-blue)

An autonomous robotic system built on **ROS 2 Jazzy** that enables a **Universal Robots UR5e** manipulator to perceive a billiards table, compute optimal shot trajectories, and execute pool shots in both simulation and real-world environments.

<p align="center">
  <img src="media/image/wallpaper1.jpg" alt="UR5e MuJoCo Simulation" width="700"/>
</p>

<p align="center">
  <img src="media/image/wallpaper2.png" alt="UR5e MuJoCo Simulation" width="700"/>
</p>


## Table of Contents
- [Overview & Pipeline](#overview--pipeline)
- [Tech Stack & Hardware](#tech-stack--hardware)
- [Prerequisites & Installation](#prerequisites--installation)
- [Configuration](#configuration)
- [Usage](#usage)
- [Academic Context](#academic-context)

---

## Overview & Pipeline

The system is structured into modular stages from visual perception to physical actuation:
1. **Perception:** RGB-D data acquisition via an **Intel RealSense** camera to detect ball positions and table boundaries.
2. **Game Engine:** Geometric calculation of target angles, cue ball trajectories, and impact parameters.
3. **Motion Planning & Control:** Collision-free trajectory generation and execution handled via **MoveIt 2**.


---

## Tech Stack & Hardware

* **Hardware:** Universal Robots UR5e robotic arm, Intel RealSense depth camera, custom cue/rod end-effector.
* **Framework & Motion:** ROS 2 Jazzy, MoveIt 2.
* **Simulation:** Rviz2, MuJoCo (physics engine), URSim (Teach Pendant emulator).
* **Data Analysis:** Python and rosbag2 parsing.

---

## Prerequisites & Installation

**Target OS:** Ubuntu Linux (compatible with ROS 2 Jazzy).

1. **Clone the repository:**
   ```bash
   git clone https://github.com/francesco1203/ur5e-ball-pooler
   cd ur5e-ball-pooler
   ```

2. **Grant execution permissions to the deployment scripts:**
   ```bash
   chmod +x scripts/*.sh
   ```

3. **Install dependencies** (see `scripts/install_dependencies.sh` for the full list of packages):
   ```bash
   ./scripts/install_dependencies.sh
   ```

4. **Build the ROS 2 workspace:**
   ```bash
   ./scripts/build_workspace.sh
   ```

---

## Configuration

Before launching the simulation or the real robot, review and adjust the parameters inside the launch scripts and the workspace configuration files:
* `shot_execution/game_engine/config/*` — Game loop logic and execution flags.
* `shot_execution/shot_planning/config/*` — Table geometry, ball radius, and shot physics parameters.

---

## Usage

### 1. Simulation (RViz / MuJoCo)
Launch the simulated environment using either RViz (Mock hardware) or the **MuJoCo** physics simulator:
```bash
./scripts/start_simulated_robot.sh
```
Alternatively, run a quick pre-configured single-shot demonstration in MuJoCo:
```bash
./scripts/run_demo_oneshot.sh
```

### 2. Real Robot Execution (or UrSim)
To deploy the pipeline on the physical **UR5e** arm or UrSim simulator*:
```bash
./scripts/start_real_robot.sh
```

*(*Ensure the URSim Docker container is running and properly configured in the script).*


### 3. Calibration

* **Tip Positioning Calibration:** Test real-world camera-to-robot calibration using the cue rod tip and balls:
  ```bash
  ./scripts/test_tip_positioning_real_robot.sh
  ```


### 4. Data analysis

* **Shot Parametrization Analysis:** Extract and analyze metrics from recorded rosbag files and CSV logs (outputs are saved in `data/results/`):
  ```bash
  ./scripts/analyze_shot_parametrization.sh <COLOR> <PREFIX>
  ```

* **Camera Bag Playback:** Replay recorded Intel RealSense streams (update the bagfile path inside the script first):
  ```bash
  ./scripts/bag_play_camera.sh
  ```

---

## Academic Context

Developed as the final project for the **Robotics** course — *Master's Degree in Computer Engineering (Automation and Robotics branch)*, **Università degli Studi della Campania Luigi Vanvitelli**, Academic Year **2025/2026**.

**Authors:**
* Schettini Francesco 
* Turco Francesco 