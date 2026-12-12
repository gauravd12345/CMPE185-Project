# CMPE 185 Autonomous Indoor Delivery Robot

**Team:** Gaurav Dharmadhikari, Tanquang Tran, Alees Elshiek

**Course:** CMPE 185 Autonomous Mobile Robots, Fall 2026, San José State University

A simulated e-puck2 robot in Webots starts at HOME, delivers to goals A, B and C
in order, and returns to HOME. It localizes with a LiDAR particle filter on a
static occupancy grid, plans routes with A\*, avoids an unmapped obstacle with an
artificial potential field, replans when its route stays blocked, and recovers
from a kidnapped-robot pose change.

---

## 1. What we implemented

| File | Contents |
|---|---|
| `controllers/project_starter/localization.py` | Monte Carlo Localization: noisy odometry motion model, likelihood-field LiDAR model with free-space check, log-domain weights with zero-weight guard, ESS-triggered systematic resampling, circular-mean pose estimate, kidnap detection and global relocalization, and the **adaptive particle count (KLD-sampling) extension**. Also an `odometry_only` mode for the baseline comparison. |
| `controllers/project_starter/planning.py` | A\* on the inflated occupancy grid (8-connected, Euclidean heuristic, no diagonal corner cutting), path reconstruction and waypoint simplification. |
| `controllers/project_starter/navigation.py` | Waypoint follower; APF obstacle avoidance (attraction to the active waypoint, repulsion from unmapped obstacles, emergency stop, local-minimum escape and replan request); LiDAR/map split of known walls vs. unmapped obstacles; temporary obstacle layer for replanning. |
| `controllers/project_starter/project_starter.py` | Main loop: localization → A\* per goal → waypoint following → APF → wheels; replanning around a detected blocker; relocalization behaviour after a kidnap; telemetry and per-step localization statistics. |
| `tools/summarize_experiments.py` | Computes all required metrics from the evaluation logs and builds the summary tables used in the report. |
| `tools/make_figures.py` | Regenerates every figure in the report from the logs. |

All other files (world, maps, supervisor, odometry, visualization, original tools)
come from the course package.

---

## 2. Requirements

- **Webots R2025a.** On the first load, allow network access so Webots can download the e-puck PROTO.
- **Python 3**, using the interpreter Webots is configured with. The robot controllers need no third-party packages.
- **Results analysis only:** `numpy`, `pandas` and `matplotlib` (`pip install numpy pandas matplotlib`).

---

## 3. Running the mission

1. Clone or extract the repository and open `worlds/cmpe185_indoor_delivery.wbt` in Webots.
2. Press **Reset**, then **Play**. 
3. The robot drives HOME → A → B → C → HOME and stops. The console prints replanning and relocalization events.
4. The evaluation supervisor writes `results/run_YYYYMMDD_HHMMSS.csv` (ground truth, estimate and errors). The controller writes `results/loc_stats_YYYYMMDD_HHMMSS.csv` (particle count, ESS, scan-match quality, localization state and update time per step).
5. Optional health check of a finished run:
   ```bash
   python3 tools/check_run_health.py results/run_YYYYMMDD_HHMMSS.csv --require-complete
   ```

### Supervisor keys (click the 3D view first)

| Key | Effect |
|---|---|
| `1` / `2` / `3` | Move the red obstacle to test position 1 (centre corridor, default), 2 (−2.0, 1.3) or 3 (2.0, −1.3) |
| `K` | Kidnap: teleport the robot to (0.9, −2.1, π) |
| `N` | Start a new log file |
| `H` | Print the controls |

---

## 4. Configuration and scenarios

All settings are in `config/project_config.json`. The localization block used for
the nominal particle-filter runs is:

```json
"localization": {
  "mode": "particle_filter",
  "particle_count_recommendation": 300,
  "adaptive_particles": false,
  "min_particles": 100,
  "max_particles": 800,
  "initial_position_std_m": 0.10,
  "initial_heading_std_rad": 0.10,
  "lidar_points": 30,
  "seed": 185,
  "log_stats": true
}
```

Change only the keys listed for each scenario, then restore them.

| Scenario | Config change | During the run |
|---|---|---|
| Nominal | none | none (obstacle at position 1) |
| Uncertain start | `initial_position_std_m: 0.45`, `initial_heading_std_rad: 0.50` | none |
| Blocked route | none | press `2` after the robot leaves HOME, or `3` during B → C |
| Kidnapped robot | none | press `K` about 60 s into the run |
| Odometry baseline | `"mode": "odometry_only"` | as for the scenario |
| Adaptive particles (extension) | `"adaptive_particles": true` | as for the scenario |

Trials use `seed` values 185–189. Encoder odometry uses no random numbers, so
odometry-only trials are deterministic in Webots.

---

## 5. Reproducing the reported results

All 14 runs reported in the paper are in `experiments/`:

- `runs/`: evaluation-supervisor logs (ground truth, estimate, errors, goals, collisions)
- `loc_stats/`: per-step localization statistics (particle count, ESS, quality, update time) for the extension comparison
- `manifest.csv`: scenario, method, particle setting, seed and notes for every run
- `figures/`: the figures used in the report

```bash
pip install numpy pandas matplotlib
python3 tools/summarize_experiments.py     # metrics tables
python3 tools/make_figures.py              # report figures
```

This prints a per-run table and a per-scenario / per-method summary, and writes
`experiments/results_per_run.csv` and `experiments/results_summary.csv`. The
metrics are:

- position and heading RMSE
- success rate and goals reached
- completion time and path length
- collision episodes
- kidnap recovery time: from the pose change until the position error stays below 0.2 m for 2 s

To add a run, copy its CSV into `experiments/runs/` and add a row to the manifest.

---

## 6. Validation and tests

```bash
python3 tools/validate_project.py
python3 -m unittest discover -s tests -v
```

Known, expected results with the submitted code (the exact version used for all reported experiments):

- **Unit tests:** 24 of 25 pass. The failing test, `test_emergency_turn_direction_is_latched_until_clear`, checks the starter's placeholder safety layer (a fixed emergency turn followed by a forward escape), which the assignment requires teams to replace with their own avoidance method. Our APF layer uses its own states.
- **`validate_project.py`** passes its world, map, configuration and drive-model checks. It reports *"Safety layer must latch emergency state"*, a source-text check written for the starter's safety layer, which our APF layer replaces. (It would also stop on `docs/assignment_spec.md`, which the course package does not include.)

---

## 7. Running Required tests for Planning

```bash
python3 tests/test_planning.py
```

---

## 8. Known limitations

- **Symmetric building.** The world is exactly symmetric under a 180° rotation about its centre, and goals A and C are rotated copies of each other. Every LiDAR scan at a pose is identical to the scan at the rotated pose. After a kidnap the filter detects the disturbance and relocalizes, but with LiDAR and a static map alone it picks the true pose only about half the time. Otherwise it settles on the rotated twin and drives toward C instead of A.
- **Map vs. world wall thickness.** The occupancy grid draws walls thicker than the simulated ones: about 0.05 m per side for interior walls, and 0.15 m for the top and right outer walls. The measurement model treats LiDAR hits up to 0.16 m inside a mapped wall as surface hits.
- **Narrow lanes.** The centre obstacle leaves a lane of about 0.33 m on each side of the corridor. The robot passes it with roughly 0.1 m of clearance, which the odometry-only baseline could not do reliably.
- **Arrival radius.** The controller declares a goal reached with the same 0.20 m radius the evaluator uses, so a run can end just outside it (one blocked-route trial stopped 20.2 cm from HOME).

---

## 9. Repository layout

```
config/             project_config.json (robot, controller, localization, evaluation)
controllers/
  project_starter/  our controller: localization, planning, navigation, main loop
  evaluation_supervisor/  course ground-truth logger (unmodified)
docs/               course documentation
experiments/        manifest.csv, runs/, loc_stats/, figures/, generated result tables
maps/               occupancy grid, metadata, goals
reference/          course reference trace and plots
results/            new logs written by Webots runs
tests/              course unit tests + planner tests
tools/              course tools + summarize_experiments.py, make_figures.py
worlds/             Webots world
```
