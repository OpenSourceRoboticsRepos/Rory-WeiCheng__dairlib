# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What it is

Fork of the DAIR Lab library `dairlib` (C++/Python, Bazel, Drake) with the code of "Adaptive Contact-Implicit Model
Predictive Control with Online Residual Learning" (Huang, Aydinoglu, Jin, Posa; ICRA 2024). `master` is the plain
library. **The code of the paper is on the branch `admm_adaptive`** and needs the companion repository
[Learning-LCS](https://github.com/Rory-WeiCheng/Learning-LCS), which holds the online residual learner.

## Build and run (upstream)

- Bazel; Drake is compiled as an external dependency at the commit pinned in `WORKSPACE` (March 2022, just before v1.1.0).
- `admm_adaptive` needs Gurobi (`solvers/c3_miqp.cc`); SNOPT can be switched off with `--define=WITH_SNOPT=OFF`.
- Simulation: start group "7.[SIM] C3" of `examples/franka_trajectory_following/procman_script_c3.pmd` from the
  repository root. Settings are in `examples/franka_trajectory_following/parameters.yaml`.
- A wrong prior model means `ball_model_radius` different from `ball_radius`, with the same radius in
  `robot_properties_fingers/urdf/sphere_model.urdf`.

## Architecture (branch admm_adaptive)

- `solvers/lcs*.{h,cc}`: linear complementarity systems; `lcs_factory_franka_cvx.cc` linearises the plant with
  Anitescu's convex contact model and adds the learned residual (`Res.c_`); the `_ref` version has no residual.
- `solvers/c3.cc`: consensus complementarity control (ADMM); `c3_miqp.cc` projects with a mixed-integer QP.
- `systems/controllers/c3_controller_franka.cc`: MPC, gait and reference; `data_generator.cc`: data for the learner.
- Processes talk over LCM: `simulate_franka_lcm` (FRANKA_OUTPUT) -> `run_state_estimator` (FRANKA_STATE_ESTIMATE) ->
  `lcm_control_demo` (CONTROLLER_INPUT) -> `run_c3_impedance_experiment` (FRANKA_INPUT); `lcm_data_generator`
  (LEARNING_DATASET, 200 Hz) -> `Learning-LCS/c3_velocity/adaptive_module.py` (RESIDUAL_LCS, 20 Hz).
- `solvers/test/c3_test.cc`: C3 on a cart-pole with soft walls, finger gaiting and pivoting.

## Docker

- `docker build -t dairlib-adaptive .` then `docker run --rm --cpus=3 dairlib-adaptive [all|cartpole|franka|nominal|sweep]`.
- `Dockerfile` fetches both repositories at pinned commits, so it works from any branch. It builds dairlib twice: last
  commit b0725a3 (cart-pole) and 5eea20d (ball rolling; `-e BALL_COMMIT=b0725a3` selects the last one, which fails there).
- `docker/CMakeLists.txt` builds only the needed targets with CMake against the binary release Drake v1.1.0.
- `docker/shims/gurobi_c++.h` replaces Gurobi by an exact branch and bound (checked against enumeration in the demo).
- `docker/demo/cartpole.py`: synthetic example (Fig. 3 and 4). `docker/demo/franka.py`: ball rolling in simulation with
  a 5 mm radius error, with and without adaptation. `docker/demo/run_demo.py` prints `[demo] RESULT: PASS|FAIL`.
