# Gimbal System Identification and Advanced Control via Model-Based Design

English Version |  [中文版本](README_zh.md)

## English Version

### Project Overview

This repository presents a comprehensive engineering workflow for the system identification and advanced control synthesis of a RoboMaster infantry robot gimbal (Yaw axis). The project bridges theoretical control algorithms with physical hardware implementations. The methodology encompasses data acquisition, black-box/grey-box system identification, and Model-Based Design (MBD), culminating in the deployment of Model Predictive Control (MPC) with Sim2Real validation.

### Repository Structure

Plaintext

```
.
├── data_sampling/      # Raw data (.csv)
├── doc/                # Mathematical derivations, Bode plot analysis, and physical modeling documentation.
├── matlab_code/        # MATLAB scripts for data preprocessing, ETFE analysis, and parameter estimation.
└── simulink_file/      # Simulink models for MBD, feedforward control.
```

### Core Methodology

#### 1. Data Acquisition and Processing

- **Excitation Signal Design:** Implemented varying frequency sweep (Chirp) signals ($0.5\text{ Hz}$ to $100\text{ Hz}$) and Pseudo-Random Binary Sequences (PRBS) in the embedded C environment to excite the system across its full frequency spectrum.  
- **Data Processing:** Utilized MATLAB for data truncation, removing initial and terminal zero-state data points to isolate the valid dynamic response sequence for identification.  

#### 2. Frequency Domain Analysis and Black-Box Identification

- **Transfer Function Estimation:** Identified a 2-pole, 0-zero continuous-time transfer function representing the relationship between the control current and the gyro angular velocity output.  
- **Resonance Isolation:** Conducted Empirical Transfer Function Estimate (ETFE) to compare the raw data's FFT against the fitted model. Successfully isolated the mechanical resonance frequency at approximately $160\text{ Hz}$ ($1000\text{ rad/s}$), establishing strict theoretical bounds for the closed-loop bandwidth ($< 80\text{ Hz}$) to ensure system stability.  

#### 3. Nonlinear Grey-Box Physical Modeling

- **Dynamics Formulation:** Established a nonlinear differential equation based on Newton's second law for rigid body rotation:

  

  $$J\cdot\dot{\omega} = K_u\cdot u - B\cdot\omega - T_c\cdot \tanh(100\cdot\omega)$$

    

- **Constraint Optimization:** To address the zero-crossing non-differentiability of the standard signum function for Coulomb friction, a hyperbolic tangent function ($\tanh$) was introduced for smooth approximation.  

- **Parameter Estimation:** Utilizing the `idnlgrey` estimator and fixing the a priori known moment of inertia ($J$), the solver successfully extracted precise, physically meaningful parameters including viscous friction ($B$), Coulomb friction ($T_c$), and the input torque gain ($K_u$).  

#### 4. Model-Based Design (MBD) and Advanced Control

- **Physics-Informed Feedforward Control:** Synthesized a feedforward control law based on the inverse dynamics of the identified grey-box model. By compensating for inertia and nonlinear frictions in advance, the phase lag inherent to pure feedback topologies was effectively eliminated.  
- **MPC Formulation and Deployment:** Developed a Model Predictive Controller in Simulink incorporating both soft and hard constraints for optimal state tracking. Through the MBD Sim2Real workflow, the Simulink model was directly compiled into C/C++ code and deployed to the embedded target, achieving superior dynamic tracking limits compared to heuristic PID tuning.