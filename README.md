# AeroOpt — MathWorks Challenge Project 237

AI-assisted development draft for energy-optimal multirotor trajectory planning. Review, adapt and execute in MATLAB before public submission.

## Run
Open MATLAB R2022a or R2022b, navigate to this folder, and run `main`. Base MATLAB only; no hardware, downloads or optional toolboxes required. The main script loads six synthetic missions, performs a constrained discrete search, verifies the selected solutions and generates `results/metrics.csv` and three PNG figures. MATLAB execution has not yet been verified by the developer of this draft. Python 3 + NumPy is optional for the independent numerical check (`python tests/reference.py`).

## Method
A horizontal 300 m rest-to-rest mission uses a quintic reference plus a shape perturbation. The search examines duration 30–120 s in 0.5 s increments and shape -8 to 8 in increments of 2. The objective is modeled electrical energy. Sampled constraints cover speed, acceleration, thrust, monotonic progress, airspeed and battery reserve. Fixed 75 s and fastest feasible trajectories are comparators. The optimum is only over the finite sampled candidate set, not all possible trajectories. All input parameters are illustrative, not measured. See docs/TECHNICAL_REPORT.md and docs/reference_results.csv.

## Review checklist
- Execute main in MATLAB and compare its outputs to the Python reference values.
- Check parameter sensitivity, grid resolution and integration convergence. Change scenarios and explain the results.
- Calibrate the power model using a specific drone's measured data or published specifications. Assess model error and document it.
- Review full official project statement and add any missing deliverables. Do not claim hardware validation or general global optimality.
- Disclose ChatGPT assistance, document your own changes and retain verification logs.

## Layout
`main.m`: entry point; `src/`: numerical model; `data/sample/`: synthetic missions; `tests/`: independent Python check; `docs/`: results and technical report. Generated plots and metrics appear in `results/`.

## AI disclosure
ChatGPT generated this initial implementation, equations, documentation and independent check. The participant must review, refine, validate and take responsibility for the eventual submission, as required by MathWorks' Generative AI Guidelines. No claim of acceptance or reward is made.
