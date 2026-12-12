# AeroOpt V2 — Mathematical formulation

## Scope and convention

Inertial z points upward, R maps body to inertial coordinates, and the four rotors occupy +x, +y, -x, -y body positions. Rotor yaw torque signs alternate. The six missions use the original 300 m horizontal, 30 m altitude rest-to-rest route and wind/mass variations. All numerical parameters are illustrative SI values in `src/parameters.m`.

## Airframe and path

p_dot = v; m v_dot = R e3 F - mg e3 + D; D = -rho CdA |v-wind|(v-wind)/2 (norm is smoothly regularized). R_dot = R skew(Omega); J Omega_dot = tau - Omega x (J Omega).

The reference position is p0 + (pf-p0) S(s) + 20 a1 B(s) + 20 a2 B(s)(2s-1), s=t/T, with S=126s^5-420s^6+540s^7-315s^8+70s^9 and B=1024s^5(1-s)^5. Each a1,a2 is a free 3-D vector; derivatives through fourth order vanish at both endpoints. Heading is set by the inertial x-axis projected onto the thrust-normal plane. The force direction is determined by required acceleration and drag, with its norm equal to total thrust. Analytic derivatives of this frame give body rates and angular acceleration. Rotor thrust and reaction torque are kT*omega_i^2 and kQ*omega_i^2, respectively. The allocation matrix maps four squared rotor speeds to total thrust and body moments. This reduced inverse-dynamics transcription satisfies rigid-body dynamics on the reference by construction, with node equality constraints enforcing the four rotor speed values.

## Motors and battery

Jm omega_dot = Kt I - kQ omega^2 - Bm omega. Quasi-static electrical voltage Vm = Rm I + Ke omega. Motor inductance and switching transients are neglected; no regenerative operation is allowed. The motor equation is evaluated at the planning nodes using numerical speed derivatives. At each node I = (Jm omega_dot + kQ omega^2 + Bm omega)/Kt. In forward simulation, omega is an integrated dynamic state and current is set by the speed controller.

Pack power P = sum(Vm_i I_i)/eta_ESC + P_aux. Unlike adding winding currents directly, this averaged power balance accounts for ESC conversion between motor and battery voltage. Pack terminal V = OCV(SOC)-R0 Ipack, OCV=13.2+3.6 SOC, so Ipack = 2 P/(OCV + sqrt(OCV^2-4R0 P)). The physical low-current root is used and discriminant nonnegativity is constrained. SOC_dot = -Ipack/(3600 Q_Ah). The planning SOC is propagated by an implicit trapezoid fixed-point iteration; the independent forward simulation integrates it by RK4. Energy is the integral of terminal power divided by 3600 (Wh). Internal resistance loss affects current, voltage and SOC; chemical energy depletion is distinct from terminal energy. No explicit battery aging or polarization RC branch is included.

## Nonlinear program

Decision vector: [T/75, a1(3), a2(3), omega_1..4 at N nodes divided by 600]. The optimization minimizes terminal energy (Wh) + lambda*T/3600, with lambda=0 by default. `fmincon` SQP uses bounds, scaled nonlinear equalities from the rotor allocation, and inequalities on speed, airspeed, acceleration, tilt, altitude, rotor speed, current, motor voltage versus pack voltage, pack current, pack voltage, SOC and real battery discriminant. Initial and terminal positions and zero velocity are embedded in the polynomial; trim is wind dependent. Planning constraints are evaluated at 31 nodes and checked at 301 dense samples. This is a reduced nonlinear transcription, not a full-state direct collocation; no global optimum or continuous constraint proof is claimed.

## Controller and independent simulation

`trackMission.m` integrates position, velocity, 9 rotation components, body rates, 4 rotor speeds and SOC with RK4 (max step 0.02 s). The attitude is re-orthogonalized between steps. Position/velocity feedback generates a desired thrust vector; attitude and rate feedback plus feedforward torque generates body moments. Allocation generates four rotor speed commands and a motor speed controller calculates current subject to current and voltage limits. Initial states are the planned airborne trim. Both references are simulated using the same physical model and gains. The code checks endpoint error, RMS tracking error, final speed and electrical operating limits. Independent means a distinct forward integration, not independent experimental evidence.

## Numerical verification

The participant's MATLAB execution on December 12, 2026 produced the six mission results in `../results/metrics.csv` and the accompanying reference and solver-node CSVs, PNG figures and `validation.mat`. All six solver and forward-tracking gates passed; the participant also reported three passing MATLAB unit tests. See the repository README for the results table and numerical residuals. The function rename from `pack` to `batteryPackModel` does not change model equations; the attached results precede this rename and the final revision should be rerun.

## Further verification and limitations

Mesh refinement (e.g., 61 planning and 601 dense nodes), a smaller integration time step, equal-duration baseline comparisons, parameter calibration, and a time-weight sweep remain future work. The baseline is fixed at 75 s and is not a separately optimized trajectory. The reported zero inequality residual applies to the solver nodes; the dense reference uses finite sampled feasibility checks with explicit tolerances. No hardware validation or continuous-time proof is claimed. Battery aging/SoH and winding inductance are not modeled. A toolbox-backed airframe or Simulink validation model has not been implemented.

## Reference and relationship

MathWorks Project 237 official description: https://github.com/mathworks/MATLAB-Simulink-Challenge-Project-Hub/tree/main/projects/Energy-Optimal%20Trajectory%20Planning%20for%20Multirotor%20Drones

Schacht-Rodríguez, R., Ponsart, J. C., García-Beltrán, C. D., Astorga-Zaragoza, C. M., Theilliol, D., & Zhang, Y. (2018). Path planning generation algorithm for a class of UAV multirotor based on state of health of lithium polymer battery. Journal of Intelligent & Robotic Systems, 91(1), 115–131. Listed as reference [1] on the official project page. The present model implements the motor–battery energy coupling concept; exact reproduction of the paper's parameterization or SoH formulation is not claimed.
