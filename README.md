# Generalized Kalman Filtering for Robotics

MATLAB implementations and datasets accompanying *Generalized Kalman Filtering for Robotics: A Multi-Kernel Correntropy Approach*. This repository covers robust state estimation and disturbance observation under non-Gaussian noise and model uncertainty, with applications to IMUs, exoskeletons, and quadruped robots.

**Detailed documentation:** [English](Readme_en.md) | [中文](Readme_zh.md)

## Examples

| Module | Application |
| --- | --- |
| [1_MKMCKF_VelocityTracking](1_MKMCKF_VelocityTracking/) | Velocity tracking under non-Gaussian noise and disturbances |
| [2_CMCESKF](2_CMCESKF/) | Robust error-state filtering for orientation estimation |
| [3_BiasVariance_Tradeoff](3_BiasVariance_Tradeoff/) | Bias–variance analysis of Kalman filter-based disturbance observers |
| [4_MKMCKF_OE](4_MKMCKF_OE/) | IMU orientation estimation under acceleration and magnetic disturbances |
| [5_CGD_CDOE](5_CGD_CDOE/) | Correntropy-based gradient descent for orientation estimation |
| [6_MKMCKF_6D_Foot](6_MKMCKF_6D_Foot/) | Inertial foot-motion tracking and smoothing |
| [7_GMKMCKF](7_GMKMCKF/) | Disturbance estimation using generalized correntropy kernels |
| [8_ImprovedEKF_DOB](8_ImprovedEKF_DOB/) | Improved EKF-based disturbance observers for exoskeletons |
| [9_IEKF_MKC_Quadruped](9_IEKF_MKC_Quadruped/) | Quadruped state estimation using IMU and leg-kinematic fusion |

## Quick Start

Install **MATLAB** (R2023a recommended) and **Git LFS**, then download the repository and data:

```bash
git lfs install
git clone https://github.com/State-Estimation/Generalized-Kalman-Filtering-for-Robotics.git
cd Generalized-Kalman-Filtering-for-Robotics
git lfs pull
```

From the repository root in MATLAB, run the velocity-tracking demos:

```matlab
cd('1_MKMCKF_VelocityTracking')
run_MKMCKF_VelocityTracking
```

Each module provides a `run_*.m` entry script. See the detailed documentation for module-specific toolboxes, dataset paths, and experiment settings.

## Citation

If you use this code or data in your research, please cite the corresponding publications identified in the detailed documentation.
