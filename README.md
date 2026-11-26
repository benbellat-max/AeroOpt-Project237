# AeroOpt – MathWorks Challenge Project 237

## Energy-Optimal Trajectory Planning for Multirotor Drones

**Participant:** BenBella Tawfik  
**University:** Suez Canal University, Egypt  
**Project Number:** 237  
**Software:** MATLAB R2022b  
**License:** MIT

## 1. Project Overview

AeroOpt is a MATLAB-based engineering framework for minimizing the modeled electrical energy consumption of multirotor drones under different wind and payload conditions.

The framework integrates mathematical trajectory generation, aerodynamic modeling, propulsion power estimation, battery energy estimation, and constrained numerical optimization.

## 2. Project Objectives

- Minimize modeled electrical energy consumption.
- Determine an energy-efficient flight duration.
- Evaluate the effects of wind and payload variations.
- Maintain operational flight constraints.
- Compare optimized and conventional flight trajectories.
- Provide reproducible numerical results.

## 3. How to Run

1. Download or clone this repository.
2. Open MATLAB R2022b.
3. Set the MATLAB Current Folder to the repository directory.
4. Execute the following command:

```matlab
main
```

The main script automatically loads six mission scenarios, performs constrained optimization, verifies the selected solutions, and generates numerical results and figures.

No additional MATLAB toolboxes or physical hardware are required for the current implementation.

## 4. Mathematical Methodology

The system uses a quintic rest-to-rest reference trajectory for a horizontal 300-meter mission.

The optimization evaluates flight durations from 30 to 120 seconds in increments of 0.5 seconds and trajectory shape parameters from -8 to 8 in increments of 2.

The objective is to minimize the integral of estimated electrical power over the mission duration.

The modeled constraints include:

- Maximum flight speed.
- Maximum acceleration.
- Maximum thrust.
- Airspeed limitations.
- Monotonic mission progress.
- Battery energy reserve.
- Initial and final position requirements.

## 5. Verified MATLAB R2022b Results

The program was successfully executed in MATLAB R2022b on November 26, 2026.

All six operating scenarios completed successfully, and the implemented feasibility and endpoint assertions passed.

| Scenario | Baseline (Wh) | Fastest Feasible (Wh) | Optimized (Wh) | Energy Saving (%) | Duration (s) |
|---|---:|---:|---:|---:|---:|
| Calm | 3.9102 | 2.3899 | 2.3528 | 39.829 | 35 |
| Headwind | 4.0012 | 3.4214 | 3.1600 | 21.025 | 42.5 |
| Tailwind | 4.0574 | 1.8556 | 1.8556 | 54.267 | 31.5 |
| Crosswind | 3.7754 | 2.4605 | 2.4092 | 36.189 | 36 |
| Heavy payload | 5.0650 | 2.7654 | 2.7634 | 45.442 | 32.5 |
| Light payload | 2.9160 | 2.0765 | 1.9631 | 32.679 | 39 |

Energy savings are calculated relative to the fixed 75-second baseline trajectory.

## 6. Simulation Figures

### Figure 1 – Optimized Reference Path

![Optimized Reference Path](results/Figure_1.png)

### Figure 2 – Speed, Power, Energy and Battery SOC

![Mission Performance](results/Figure_2.png)

### Figure 3 – Energy Consumption Comparison

![Energy Comparison](results/Figure_3.png)

## 7. Repository Structure

- main.m: Single MATLAB entry point.
- src/: Mathematical and aerodynamic modeling functions.
- data/: Mission input parameters.
- docs/: Technical documentation and reference results.
- tests/: Independent numerical verification code.
- results/: MATLAB simulation results and figures.
- LICENSE: MIT open-source license.

## 8. Verification

The MATLAB implementation was successfully executed in R2022b.

The numerical results are consistent with the independent Python reference calculations to the displayed precision.

The implemented feasibility and endpoint assertions passed for all six operating scenarios.

Python 3 and NumPy are optional for running the independent reference calculations.

## 9. Results and Discussion

The optimized trajectories demonstrate modeled energy savings ranging from 21.025% to 54.267% relative to the fixed-duration baseline.

Compared with the fastest feasible baseline, the energy optimization produces smaller improvements in five scenarios and equal energy consumption in the tailwind scenario.

All six selected trajectory shape parameters are zero. Therefore, the demonstrated improvement is primarily associated with flight-duration optimization.

## 10. Limitations and Future Work

The current implementation is a simulation-based solution using illustrative drone parameters.

The optimization identifies the minimum-energy candidate within the sampled trajectory family. It does not establish global optimality over arbitrary three-dimensional trajectories.

Physical drone measurements, aerodynamic model calibration, integration convergence studies, and experimental validation remain future work.

## 11. Generative AI Disclosure

ChatGPT was used to assist with mathematical formulation, initial source-code generation, numerical reference calculations, and technical documentation.

The participant executed the MATLAB implementation locally in R2022b and obtained the simulation results presented in this repository.

## 12. Conclusion

AeroOpt provides a reproducible MATLAB framework for investigating energy-efficient multirotor missions under different environmental and payload conditions.

The simulation results demonstrate the potential benefits of optimizing flight duration using a modeled electrical energy objective and operational constraints.

## 13. License

This project is distributed under the MIT License.

## 14. Acknowledgment

This project was developed in response to MathWorks Challenge Project 237: Energy-Optimal Trajectory Planning for Multirotor Drones.
