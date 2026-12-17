# Occlusion-Aware Safety-Critical Robot Navigation

![MATLAB](https://img.shields.io/badge/MATLAB-Numerical_Computing-orange)
![CoppeliaSim](https://img.shields.io/badge/CoppeliaSim-Robot_Simulation-blue)
![Robotics](https://img.shields.io/badge/Robotics-Autonomous_Navigation-2E7D32)
![Control](https://img.shields.io/badge/Control-Safety_Critical-546E7A)

A MATLAB and CoppeliaSim implementation of occlusion-aware safety-critical
navigation for a mobile robot operating in environments with potentially
hidden dynamic obstacles.

This project investigates backup-based Control Barrier Functions (CBFs),
reachable occupancy prediction, quadratic programming-based safety filters,
and adaptive constraint refinement for offline intersample verification.

**Author:** Luisa Chavez Vasquez  
**Institution:** North Carolina State University  
**Program:** M.S. in Electrical Engineering  
**Year:** 2026  

---

## Overview

Autonomous robots operating in partially observable environments may encounter
dynamic obstacles that remain hidden behind buildings or other structures.
Conventional reactive collision avoidance methods may intervene too late
when these obstacles suddenly become visible.

This project explores an occlusion-aware safety filter that anticipates
potential hidden obstacle motion and evaluates the recoverability of the
robot through a prescribed backup policy.

The implementation is based on the OcclusionCBF framework proposed by
Kim et al. (2026), adapted to a MATLAB-based control architecture and
evaluated using an omnidirectional mobile robot in CoppeliaSim.

<p align="center">
  <img src="figures/CoppeliaSim.png" width="85%"
       alt="CoppeliaSim simulation environment">
</p>

---

## Research Objectives

- Investigate safety-critical navigation under limited environmental visibility.
- Implement a backup-based Occlusion Control Barrier Function.
- Predict the reachable occupancy of potentially hidden dynamic obstacles.
- Integrate occlusion-aware and visible-obstacle safety constraints into a
  quadratic programming-based controller.
- Compare reactive and anticipatory safety filtering strategies.
- Investigate intersample constraint violations through offline adaptive
  constraint refinement.
- Evaluate navigation performance, safety margins, feasibility, and
  computational cost.

---

## Simulation Demonstrations

The following demonstrations compare three control strategies in a scenario
where a pedestrian emerges from behind a building.

| Nominal Controller | Visible HOCBF | Occlusion CBF |
| :---: | :---: | :---: |
| <img src="media/nominal.gif" width="260"> | <img src="media/visible_hocbf.gif" width="260"> | <img src="media/occlusion_cbf.gif" width="260"> |
| Goal-directed navigation without a safety filter | Reactive safety filtering for visible obstacles | Anticipatory safety filtering for potentially hidden obstacles |

---

## Methodology

### 1. Robot Dynamics

The high-level controller models the robot as a planar double-integrator
system with position and velocity states.

$$
x =
\begin{bmatrix}
p_x & p_y & v_x & v_y
\end{bmatrix}^{T}
$$

The system dynamics are defined as:

$$
\dot{p}=v, \qquad \dot{v}=u
$$

where the control input represents the commanded planar acceleration.

The filtered acceleration is integrated into a velocity reference, which
is tracked through a low-level PI velocity controller and converted into
individual wheel commands using the identified Omnirob kinematics.

### 2. Occlusion Geometry and Reachable Occupancy

Occluded regions are constructed from the robot position, sensing range,
and known building geometry.

The resulting occlusion region is represented using a convex polyhedral
approximation. Its facets are propagated over a finite prediction horizon
to account for the potential motion of hidden dynamic obstacles.

<p align="center">
  <img src="figures/01_occlusion_geometry.png" width="48%">
  <img src="figures/02_reachable_occupancy.png" width="48%">
</p>

The main simulation uses geometric line-of-sight visibility and
simulator-provided obstacle states rather than a fully sensor-driven
pedestrian detection pipeline.

### 3. Backup Controller and Recoverability

A prescribed backup controller generates a predicted robot trajectory
over a finite backup horizon.

The predicted trajectory is evaluated against the time-varying reachable
occupancy of potentially hidden obstacles.

Backup trajectory sensitivities are used to construct affine safety
constraints for the optimization-based safety filter.

A terminal constraint is included to evaluate the recoverability margin
at the end of the prediction horizon.

<p align="center">
  <img src="figures/03_backup_rollout.png" width="85%">
</p>

### 4. Quadratic Programming-Based Safety Filter

The safety filter computes a control input that minimizes the deviation
from the nominal controller while satisfying the implemented safety and
actuation constraints.

$$
u^{*} =
\underset{u}{\operatorname{argmin}}
\quad \|u-u_{\mathrm{nom}}\|^{2}
$$

Subject to:

$$
A_{\mathrm{occ}}u+b_{\mathrm{occ}}\geq 0
$$

$$
A_{\mathrm{vis}}u+b_{\mathrm{vis}}\geq 0
$$

The optimization also incorporates acceleration and predicted velocity
limits.

The implemented controller combines:

- Occlusion-aware backup CBF constraints.
- Higher-Order Control Barrier Function (HOCBF) constraints for visible
  dynamic obstacles.
- Acceleration and velocity constraints.
- Quadratic programming feasibility checks.

### 5. Adaptive Intersample Constraint Refinement

A finite discretization of the backup horizon may fail to capture
constraint violations occurring between consecutive evaluation nodes.

To investigate this limitation, an offline adaptive refinement procedure
is implemented.

The procedure:

1. Solves the original safety QP using the coarse backup discretization.
2. Recomputes the backup rollout and constraints on a finer temporal grid.
3. Identifies the most violated trajectory constraint.
4. Adds the corresponding constraint to the original QP.
5. Resolves the optimization problem.
6. Evaluates the refined control input on the fine verification grid.

<p align="center">
  <img src="figures/12_offline_intersample_recomputed.png" width="85%">
</p>

The original backup discretization uses a 50 ms timestep, while the
offline verification example uses a 1 ms timestep.

This procedure is intended to investigate numerical intersample
violations without imposing a uniformly dense constraint set on the
online optimization problem.

**The adaptive refinement is evaluated offline and is not integrated
into the closed-loop CoppeliaSim controller in this repository.**

---

## Control Architecture

<p align="center">
  <img src="figures/13_control_architecture.png" width="90%">
</p>

The overall control architecture integrates:

- Goal-directed nominal control.
- Geometric occlusion reconstruction.
- Reachable occupancy prediction.
- Backup trajectory and sensitivity computation.
- Visible-obstacle HOCBF constraints.
- Quadratic programming-based safety filtering.
- Low-level velocity tracking and wheel control.

---

## Experimental Evaluation

### Compared Controllers

| Controller | Visible Obstacles | Hidden Obstacles |
|---|---|---|
| Nominal Controller | No explicit safety filter | No |
| Visible HOCBF | Yes | No |
| Occlusion CBF | Yes | Predicted reachable occupancy |

### Simulation Parameters

| Parameter | Value |
|---|---:|
| Control timestep | 0.05 s |
| Simulation duration limit | 60 s |
| Robot radius | 0.40 m |
| Pedestrian radius | 0.35 m |
| Maximum robot speed | 0.60 m/s |
| Nominal robot speed | 0.40 m/s |
| Maximum acceleration | 1.00 m/s² |
| Sensing range | 5.00 m |
| Pedestrian speed | 0.70 m/s |
| Maximum assumed hidden obstacle speed | 0.80 m/s |
| Backup horizon | 1.00 s |
| Backup discretization | 0.05 s |
| Offline fine-grid discretization | 0.001 s |

The main comparative study considers five pedestrian emergence delays:

- 4 seconds
- 5 seconds
- 6 seconds
- 7 seconds
- 8 seconds

The experimental design consists of three controllers evaluated across
five pedestrian emergence configurations.

### Evaluation Metrics

- Minimum pedestrian clearance.
- Minimum building clearance.
- Safety intervention magnitude.
- Anticipation time.
- Goal completion.
- Navigation path length.
- QP feasibility.
- Minimum constraint residual.
- Computational runtime.
- Acceleration and velocity tracking performance.

---

## Results

### Navigation and Safety Intervention

<p align="center">
  <img src="figures/04_navigation_and_intervention.png" width="90%">
</p>

### Comparative Trajectories and Clearance

<p align="center">
  <img src="figures/06_comparative_trajectories.png" width="48%">
  <img src="figures/07_clearance_comparison.png" width="48%">
</p>

### Safety and Anticipation

<p align="center">
  <img src="figures/08_minimum_clearance.png" width="48%">
  <img src="figures/09_anticipation.png" width="48%">
</p>

### Computational Performance and Goal Completion

<p align="center">
  <img src="figures/10_computational_performance.png" width="48%">
  <img src="figures/11_goal_completion.png" width="48%">
</p>

The experiments investigate the trade-off between anticipatory safety
intervention, navigation performance, constraint feasibility, and
computational efficiency.

Detailed results and discussions are available in the final project report.

---

## Repository Structure

```text
.
├── backup/                 # Backup policy and trajectory sensitivities
├── config/                 # System parameters and wheel calibration
├── controllers/            # CBF, HOCBF, and QP safety filters
├── dynamics/               # Robot dynamics and simulation interfaces
├── perception/             # Occlusion geometry and perception utilities
├── experiments/            # Additional MATLAB experiments
├── figuras/                # Research figures and verification results
├── results/                # Selected experimental data
├── docs/                   # Final report and presentation
├── media/                  # Simulation demonstrations
│
├── testHiddenPedestrianCoppeliaSim.m
├── generatePaperFigures.m
├── analyzeHOCBFFeasibility.m
├── testObstacleSpeedSensitivity.m
├── final_scene.ttt
├── README.md
└── .gitignore
```

---

## Requirements

- MATLAB
- MATLAB Optimization Toolbox
- CoppeliaSim
- CoppeliaSim ZeroMQ Remote API for MATLAB
- Java dependencies required by the ZeroMQ MATLAB client

The MATLAB Optimization Toolbox is required to solve the quadratic
programs using `quadprog`.

CoppeliaSim is required for the closed-loop robotic simulation.
Offline figure generation can be performed using the recorded
experimental data without starting CoppeliaSim.

---

## Getting Started

### 1. Download the Repository

Clone or download this repository and open its root directory in MATLAB.

Add the project directories to the MATLAB path:

```matlab
addpath(genpath(pwd));
```

### 2. Configure CoppeliaSim

Install CoppeliaSim and configure its ZeroMQ Remote API MATLAB client.

Update the CoppeliaSim API path in
`testHiddenPedestrianCoppeliaSim.m` to match your local installation.

Open the provided scene:

```text
final_scene.ttt
```

Ensure that the simulation timestep matches the value defined in
`config/parameters.m`.

### 3. Select the Controller

Open:

```text
testHiddenPedestrianCoppeliaSim.m
```

Select one of the following methods:

```matlab
method = "Nominal";
```

```matlab
method = "Visible HOCBF";
```

```matlab
method = "OcclusionCBF";
```

The pedestrian motion is controlled by the Lua script in the CoppeliaSim
scene. Update the pedestrian speed and emergence delay in the scene
and ensure that the corresponding MATLAB experiment metadata matches
these settings.

### 4. Run the Simulation

From the MATLAB command window:

```matlab
testHiddenPedestrianCoppeliaSim
```

The simulation records robot and pedestrian trajectories, control inputs,
safety margins, constraint residuals, and computational performance.

Results are automatically saved under:

```text
results/coppeliasim/
```

### 5. Reproduce the Research Figures

To regenerate the figures using the recorded experimental data:

```matlab
generatePaperFigures
```

This script also performs the single-snapshot offline adaptive
constraint refinement example.

Generated figures are saved under:

```text
figuras/
```

The file `figure_sources.csv` identifies the experimental runs selected
during figure generation.

---

## Project Contributions

This project builds upon the original OcclusionCBF framework through:

- A MATLAB implementation adapted to an omnidirectional mobile robot.
- Integration with the CoppeliaSim simulation environment.
- A controlled hidden-pedestrian emergence scenario.
- Comparative evaluation of nominal, reactive HOCBF, and occlusion-aware
  controllers.
- Integration of high-level acceleration commands with low-level PI
  velocity tracking.
- Investigation of numerical intersample violations through offline
  adaptive constraint refinement.
- Experimental analysis of safety, feasibility, and computational
  performance.

---

## Limitations and Future Work

This implementation is a research-oriented simulation prototype.

Current limitations include:

- Geometric visibility estimation using known building geometry.
- Simulator-provided obstacle states when evaluating visible obstacles.
- Simplified planar robot dynamics.
- Bounded hidden-obstacle motion assumptions.
- Finite temporal discretization of backup trajectory constraints.
- Potential QP infeasibility in challenging configurations.
- Offline rather than online adaptive constraint refinement.

Fine-grid numerical verification does not constitute a formal
continuous-time safety proof.

Future research directions include:

- Sensor-driven occlusion reconstruction using LiDAR.
- Online adaptive constraint refinement.
- Continuous-time intersample safety certification.
- Improved backup policies and terminal-set verification.
- Robustness to perception and state-estimation uncertainty.
- Experimental validation on physical robotic platforms.

---

## Documentation

- [Final Project Report](docs/final_report.pdf)
- [Project Presentation](docs/presentation.pdf)

---

## References and Acknowledgments

This project is based on the original OcclusionCBF framework developed
by Taekyung Kim, Hun Kuk Park, Renya Wada, Nikolay Atanasov,
Shumon Koga, and Dimitra Panagou.

The original research provides the theoretical foundation for the
backup-based occlusion-aware safety filter investigated in this project.

### Original OcclusionCBF Research

- [Research Paper](https://arxiv.org/abs/2609.06342)
- [Original GitHub Repository](https://github.com/tkkim-robot/occlusion-cbf)
- [Official Project Page](https://www.taekyung.me/occlusion-cbf)

```bibtex
@article{kim2026occlusioncbf,
  title   = {OcclusionCBF: Backup Control Barrier Functions
             for Safe Navigation Among Hidden Dynamic Obstacles},
  author  = {Kim, Taekyung and
             Park, Hun Kuk and
             Wada, Renya and
             Atanasov, Nikolay and
             Koga, Shumon and
             Panagou, Dimitra},
  journal = {arXiv preprint arXiv:2609.06342},
  year    = {2026},
  url     = {https://arxiv.org/abs/2609.06342}
}
```

This repository is an academic implementation and experimental extension
of the original framework. It is not the official implementation of
OcclusionCBF and is not affiliated with the original authors.

---

## Author

**Luisa Chavez Vasquez**

M.S. in Electrical Engineering  
North Carolina State University

Research interests:

- Robotics and Autonomous Systems
- Nonlinear Control
- Safety-Critical Control
- Control Barrier Functions
- Autonomous Navigation
- Optimization-Based Control

---

Developed as a graduate-level Safety-Critical Control course project
at North Carolina State University.
