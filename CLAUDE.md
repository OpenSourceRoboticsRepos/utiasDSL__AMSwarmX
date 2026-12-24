# CLAUDE.md

AMSwarmX (ICRA 2024): distributed MPC for quadrotor swarms in cluttered 3D maps. Each agent solves its trajectory
QP by alternating minimization; static obstacles are handled with Octomap ray/distance queries around an attractor
point (implicit non-convex free space) instead of convex corridors. C++17-style ROS 1 (Melodic/Noetic) package.

## Layout
- `amswarmx/` – the planner. `src/main_am_swarm.cpp` loops over `trials`; `src/runner/run_am_swarm.cpp` is the
  simulation (start/goal sampling with seed 0, one thread per `cluster` drones, integration, collision check,
  metrics); `src/amswarmx/` has the optimizer (`run_trajectory_optimizer.cpp`, `solve_position_var.cpp`,
  `solve_polar_var.cpp`), path search (`run_grid_planner.cpp`), attractor/goal choice (`select_anchor_goal.cpp`)
  and obstacle handling (`obstacles_utils.cpp`).
- `amswarmx/params/config_am_swarm.yaml` – all planner settings. `sfcc: true` = AMSwarmED baseline (convex polyhedra).
- `amswarmx/world/*.bt` – Octomaps (`bookstore` and `room` are the two of the paper's Fig. 6).
- `amswarmx/data/config_sim_*.txt` – results of the default run shipped by the authors.
- `thirdparty/` – DecompUtil, jps3d, decomp_ros, RViz plugins (modified copies).

## Build and run (ROS)
Two steps, because `amswarmx/package.xml` does not declare its dependencies: build `thirdparty` first with
`catkin_make_isolated -DCMAKE_BUILD_TYPE=Release`, then add `amswarmx` and build again.
`roslaunch amswarmx simulation.launch` (opens RViz; node name must stay `swarm_am_nav`, parameters are absolute).

## Docker
- `Dockerfile` – Noetic, non-root, headless. In the image only: empties the idle busy-loop thread of
  `main()`, and skips the markers of the first `publishDataAlgorithm()` call (random segfault, see Notes).
- `docker/benchmark.py` – runs any part of Fig. 6 and compares with the paper; gives each run its own package copy
  (YAML + data) through `ROS_PACKAGE_PATH`. `docker/run_demo.sh` is the default demo.
```
docker build -t osrr/utiasdsl__amswarmx:demo .
docker run --rm --network none osrr/utiasdsl__amswarmx:demo
```

## Notes
- `publishDataAlgorithm()` reads `probData.sfcc` before `deployAgent()` sets it and then indexes the empty `x_anchor`:
  random segfault at step 0, frequent with 40-50 drones.
- The YAML is not the paper's setting. The supplementary PDF lists `weight_goal` 50000, `kappa` 2, `vel_max` 1.73
  (YAML: 5000, 10, 1.5); only these give the mission times of Fig. 6
  (`benchmark.py --set weight_goal=50000 kappa=2 vel_max=1.73`).
- With `trials` > 1 the result files go to `data/<world>/ours/amswarmX|amswarmED/`, which must already exist;
  otherwise they are lost without an error.
- "Average run time per agent" is the wall time of a step divided by the number of drones, so it depends on the cores.
- The loop is not real time; `display_freq` only caps its speed.
