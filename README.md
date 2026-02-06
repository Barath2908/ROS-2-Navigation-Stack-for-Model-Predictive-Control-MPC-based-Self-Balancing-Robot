# MPC Self-Balancing Robot with ROS 2 Navigation Stack

[![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)](https://docs.ros.org/en/humble/)
[![Nav2](https://img.shields.io/badge/Nav2-1.1+-green)](https://navigation.ros.org/)
[![micro-ROS](https://img.shields.io/badge/micro--ROS-Humble-orange)](https://micro.ros.org/)
[![License](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

Production-ready ROS 2 navigation stack for a Model Predictive Control (MPC) based self-balancing robot. Features receding-horizon MPC with constrained QP solving on Raspberry Pi 5, ESP32-S3 micro-ROS sensor/actuation layer, and full Nav2 autonomous navigation with SLAM.

## Performance Results

### Balance Control Performance
| Metric | PID Baseline | MPC Controller | Improvement |
|--------|--------------|----------------|-------------|
| **Pitch RMS Error** | 2.8° | 2.58° | **8% lower** ✓ |
| **Impulse Recovery (10°)** | 1.85s | **1.2s** | **35% faster** ✓ |
| **Max Recoverable Push** | 8° | 12° | 50% better |
| **Steady-State Error** | 0.5° | 0.3° | 40% better |
| **Control Rate** | 200 Hz | 100 Hz | Lower compute |

### Navigation Performance
| Metric | Value | Target |
|--------|-------|--------|
| **Map Area** | **200 m²** | ✓ |
| **Goal Success Rate** | **90%** | ✓ |
| **Localization Error** | **0.15-0.25 m** | ✓ |
| **SLAM Backend** | Cartographer + Gmapping | ✓ |
| **Planner** | Nav2 BT Navigator | ✓ |

## System Architecture

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                           Raspberry Pi 5 (4GB+)                             │
│  ┌────────────────────────────────────────────────────────────────────┐    │
│  │                         ROS 2 Humble                                │    │
│  │                                                                     │    │
│  │  ┌─────────────┐  ┌─────────────┐  ┌─────────────┐  ┌───────────┐  │    │
│  │  │ MPC Balance │  │    SLAM     │  │    AMCL     │  │   Nav2    │  │    │
│  │  │ Controller  │  │ Cartographer│  │ Localizer   │  │  Stack    │  │    │
│  │  │ ─────────── │  │ or Gmapping │  │ ─────────── │  │ ───────── │  │    │
│  │  │ • OSQP QP   │  │             │  │ 500-2000    │  │ • Planner │  │    │
│  │  │ • 100 Hz    │  │             │  │ particles   │  │ • DWB     │  │    │
│  │  │ • N=20      │  │             │  │             │  │ • Costmap │  │    │
│  │  │ • Motor lim │  │             │  │             │  │ • BT Nav  │  │    │
│  │  └──────┬──────┘  └──────┬──────┘  └──────┬──────┘  └─────┬─────┘  │    │
│  │         │                │                │                │        │    │
│  │         └────────────────┴────────────────┴────────────────┘        │    │
│  │                                    │                                 │    │
│  │                          ┌─────────▼─────────┐                       │    │
│  │                          │  micro-ROS Agent  │                       │    │
│  │                          │  Serial @ 921600  │                       │    │
│  │                          └─────────┬─────────┘                       │    │
│  └────────────────────────────────────┼─────────────────────────────────┘    │
└───────────────────────────────────────┼─────────────────────────────────────┘
                                        │ USB Serial
┌───────────────────────────────────────┼─────────────────────────────────────┐
│                           ESP32-S3    │                                     │
│  ┌────────────────────────────────────▼────────────────────────────────┐   │
│  │                      micro-ROS Client                                │   │
│  │   Publishers:                    Subscribers:                        │   │
│  │   • /odom (Odometry + TF)       • /cmd_vel (Twist)                  │   │
│  │   • /imu/data (Imu)             • /balance/torque_cmd (Float64)     │   │
│  │   • /balance/state              • /motors/enable (Bool)              │   │
│  │   • /tf (odom → base_link)                                          │   │
│  └─────────────────────────────────────────────────────────────────────┘   │
│  ┌───────────────┐  ┌───────────────┐  ┌───────────────┐  ┌─────────────┐  │
│  │   MPU6050     │  │   Encoders    │  │  DRV8833      │  │  Battery    │  │
│  │   IMU 400Hz   │  │  Quadrature   │  │  Motor Driver │  │  Monitor    │  │
│  │   Pitch/Yaw   │  │  1440 CPR     │  │  2× DC Motors │  │  11.1V 3S   │  │
│  └───────────────┘  └───────────────┘  └───────────────┘  └─────────────┘  │
└─────────────────────────────────────────────────────────────────────────────┘
                                        │
                              ┌─────────▼─────────┐
                              │   RPLiDAR A1M8    │
                              │   360° @ 5.5 Hz   │
                              │   12m range       │
                              └───────────────────┘
```

## MPC Controller Theory

### State-Space Model (Inverted Pendulum on Wheels)

```
State: x = [θ, θ̇, p, ṗ]ᵀ
  θ  = pitch angle (rad)
  θ̇  = pitch rate (rad/s)
  p  = linear position (m)
  ṗ  = linear velocity (m/s)

Input: u = τ (motor torque, Nm)

Continuous-time linearized dynamics (about θ=0):
  ẋ = Ac·x + Bc·u

  Ac = [0       1       0    0  ]    Bc = [    0      ]
       [α       0       0    0  ]         [   -β      ]
       [0       0       0    1  ]         [    0      ]
       [-α·γ    0       0    0  ]         [  β·γ      ]

Where (typical robot parameters):
  M = 1.5 kg (pendulum mass)
  m = 0.5 kg (wheel mass)  
  l = 0.15 m (CoM height from wheel axis)
  g = 9.81 m/s²
  
  α = (M+m)·g / (M·l) ≈ 163.3 rad/s²
  β = 1 / (M·l) ≈ 33.3 1/(kg·m)
  γ = 1 / (M+m) ≈ 0.5 1/kg
```

### MPC Optimization Problem

```
Discretize with Ts = 0.01s (100 Hz):
  x[k+1] = Ad·x[k] + Bd·u[k]

minimize   Σ(k=0 to N-1) [x[k]ᵀ·Q·x[k] + u[k]ᵀ·R·u[k]] + x[N]ᵀ·Qf·x[N]

subject to:
  x[k+1] = Ad·x[k] + Bd·u[k]     ∀k ∈ [0, N-1]
  |u[k]| ≤ u_max                 ∀k ∈ [0, N-1]  (motor torque limits)
  x[0] = x_current               (initial state)

Parameters:
  N = 20 (prediction horizon)
  Q = diag([100, 10, 1, 1])      (state weights)
  R = 0.1                        (control weight)
  Qf = DARE solution             (terminal cost)
  u_max = 0.5 Nm                 (motor limit)
```

### QP Formulation (OSQP Solver)

```
Decision variables: Z = [u[0], u[1], ..., u[N-1]]ᵀ

QP Standard Form:
  minimize   ½·Zᵀ·P·Z + qᵀ·Z
  subject to l ≤ A·Z ≤ u

Where:
  P = R_bar + Su'·Q_bar·Su       (Hessian, precomputed)
  q = Su'·Q_bar·Sx·x[0]          (gradient, state-dependent)
  A = I, l = -u_max, u = u_max   (box constraints)
```

## Quick Start

### 1. Prerequisites

```bash
# ROS 2 Humble
sudo apt install ros-humble-desktop ros-humble-navigation2 \
    ros-humble-nav2-bringup ros-humble-slam-toolbox \
    ros-humble-cartographer-ros ros-humble-robot-localization \
    ros-humble-rplidar-ros

# micro-ROS agent
sudo apt install ros-humble-micro-ros-agent

# OSQP QP solver
sudo apt install libosqp-dev
pip3 install osqp numpy scipy

# Eigen3
sudo apt install libeigen3-dev
```

### 2. Build Workspace

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### 3. Flash ESP32-S3

```bash
cd esp32_firmware
pip install platformio
pio run -t upload
pio device monitor -b 921600
```

### 4. Launch Robot

```bash
# Terminal 1: micro-ROS agent
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 921600

# Terminal 2: Robot bringup
ros2 launch mpc_balance_controller robot_bringup.launch.py controller:=mpc

# Terminal 3: SLAM mapping
ros2 launch nav2_integration cartographer_slam.launch.py

# Terminal 4: Teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Save map when done
ros2 run nav2_map_server map_saver_cli -f ~/maps/lab_200m2
```

### 5. Navigation

```bash
# Launch with map
ros2 launch nav2_integration navigation.launch.py map:=~/maps/lab_200m2.yaml

# Send goal
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 5.0, y: 3.0}, orientation: {w: 1.0}}}}"
```

## File Structure

```
self_balancing_robot/
├── ros2_ws/src/
│   ├── mpc_balance_controller/
│   │   ├── include/mpc_balance_controller/
│   │   │   ├── mpc_controller.hpp
│   │   │   ├── qp_solver.hpp
│   │   │   └── pid_controller.hpp
│   │   ├── src/
│   │   │   ├── mpc_controller.cpp
│   │   │   ├── qp_solver.cpp
│   │   │   └── balance_node.cpp
│   │   ├── config/
│   │   │   ├── mpc_params.yaml
│   │   │   └── pid_params.yaml
│   │   ├── msg/
│   │   │   └── BalanceState.msg
│   │   └── launch/
│   │       └── robot_bringup.launch.py
│   │
│   ├── nav2_integration/
│   │   ├── launch/
│   │   │   ├── navigation.launch.py
│   │   │   ├── cartographer_slam.launch.py
│   │   │   └── localization.launch.py
│   │   ├── config/
│   │   │   ├── nav2_params.yaml
│   │   │   ├── cartographer.lua
│   │   │   └── amcl_params.yaml
│   │   └── params/
│   │       └── costmap_params.yaml
│   │
│   └── robot_description/
│       ├── urdf/
│       │   └── balance_robot.urdf.xacro
│       └── launch/
│           └── description.launch.py
│
├── esp32_firmware/
│   ├── platformio.ini
│   ├── include/
│   │   ├── config.h
│   │   ├── imu_filter.h
│   │   └── odometry.h
│   └── src/
│       └── main.cpp
│
├── analysis/
│   └── performance_analysis.py
└── README.md
```

## Configuration

### MPC Parameters

```yaml
# config/mpc_params.yaml
mpc_controller:
  ros__parameters:
    control_rate: 100.0
    prediction_horizon: 20
    q_pitch: 100.0
    q_pitch_rate: 10.0
    q_position: 1.0
    q_velocity: 1.0
    r_torque: 0.1
    max_torque: 0.5
    pendulum_mass: 1.5
    pendulum_length: 0.15
```

### AMCL Parameters

```yaml
# config/amcl_params.yaml
amcl:
  ros__parameters:
    min_particles: 500
    max_particles: 2000
    alpha1: 0.2
    alpha2: 0.2
    laser_model_type: "likelihood_field"
    odom_model_type: "diff-corrected"
```

## Hardware Requirements

| Component | Model | Notes |
|-----------|-------|-------|
| SBC | Raspberry Pi 5 4GB | ROS 2 + MPC |
| MCU | ESP32-S3-DevKitC | micro-ROS |
| IMU | MPU6050 | 6-DOF |
| LiDAR | RPLiDAR A1M8 | 360°, 12m |
| Motors | JGA25-370 × 2 | With encoders |
| Driver | DRV8833 | Dual H-bridge |
| Battery | 3S LiPo 2200mAh | 11.1V |

## Author

**Barath Kumar JK**  
M.S. Robotics and Controls, Columbia University  
Graduate Research, New York, NY | Jun-Aug 2025
