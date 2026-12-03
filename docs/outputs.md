# Outputs and Plotting

This page covers what a run saves, what each output file contains, and how to plot and animate results with `CreatePlot`.

---

## Where results go

`params.immediatePlotting` decides what happens at the end of a run:

- **`1`:** `CreatePlot` is called automatically. The `_traj`, `_stats`, and `_params` files below are not saved (CMPC still writes its training CSV); figures and videos are saved if `saveVisualizations = 1`. Forced to `0` when the parallel pool is on.
- **`0`:** the data files are saved to `<repo>/<params.directory>/<controller>/`, where `<controller>` is `cmpc`, `dmpc`, or `decentralized`. Plot them later with `CreatePlot`.

All file names start with the config file's name (`<config>` below), so different configs never overwrite each other's results. Re-running the same config does overwrite them.

---

## Output files

| File | Written by | Contents |
|---|---|---|
| `<config>_traj_<runs>.mat` | All controllers | `traj` (one cell per run) and the `params` used |
| `<config>_stats.mat` | All controllers | `stats_trajs`: per-run statistics |
| `<config>_params.csv` | All controllers | Every parameter, plus summary metrics across runs |
| `<config><timestamp>_train.csv` | CMPC | One row per control step, all runs; neural-controller training data |

The placeholders in these names are:

- **`<config>`**: the config file's name without `.m`, e.g. `config_cmpc_2D`.
- **`<runs>`**: the value of `params.runs`, the number of runs in the job. A 10-run job writes `config_cmpc_2D_traj_10.mat`, holding all 10 runs.
- **`<timestamp>`**: the date and time the file was written, as `dd-mm-yyyy HH-MM`, appended directly to the config name, e.g. `config_cmpc_2D03-12-2026 10-15_train.csv`. Note that the name contains a space.

Only CMPC writes a training CSV, at the end of the job. Parallel CMPC jobs write two identical copies: `<config>_train.csv` (no timestamp) and `<config><timestamp>_train.csv`.

### `_traj_<runs>.mat`

`traj{i}` holds the time history of run `i`. The main fields:

| Field | Contents |
|---|---|
| `x`, `y`, `z` | Positions, one column per agent |
| `vx`, `vy`, `vz` | Velocities |
| `ax`, `ay`, `az` | Applied accelerations |
| `tx`, `ty`, `tz` | Active waypoint over time |
| `fitness`, `fitness_components`, `mpc_cost` | Optimizer cost, total and per term |
| `exit_flag`, `solver_iterations`, `solver_func_count` | `fmincon` diagnostics per control step |
| `collision_count`, `total_collision_counts` | Collisions by type |
| `min_agent_obstacle_distance` | Closest approach to any obstacle |

The saved `params` also records the seeds used and timing: `elapsedTime` is the wall-clock time spent in the simulation loops, excluding setup, code generation, pool startup, and saving. Each `traj{i}` also has its own `elapsedTime` and `cpuTime`.

### `_stats.mat`

`stats_trajs(i)` holds metrics computed from run `i` by `m-functions/makeTrajs.m`, including flock diameter (`diameter`), velocity convergence (`v_converg`), irregularity (`irreg`), minimum pairwise, obstacle, and predator distances, collision counts by type, connectivity, time to reach the target (`target_time`), and the number of agents that reached it.

### `_params.csv`

A table with columns `Parameter`, `Value`, `Description`, and `Type`: one row per parameter, with the description from `paramDescriptions`. It also includes summary metrics across all runs, named `avg_*` (mean across runs), `std_dev_*` (standard deviation across runs), and `dist_*` (the **distribution** across runs: every run's value, space-separated, in run order), for example `avg_number_of_pairwise_collisions`, `avg_target_time`, and `avg_final_num_alive`. This makes it the quickest file to compare experiments.

### `_train.csv`

Each row is a **snapshot of the whole simulation at one control step**: it doesn't single out any agent as "self". Rows from all runs follow one another in run order. All positions are in world coordinates, and agents are numbered `1 … n` as in the simulation (predators, if any, are the last `num_preds`).

For each agent `j` (e.g. `px1`, `px2`, …):

| Columns | Contents |
|---|---|
| `px<j>`, `vx<j>`, `py<j>`, `vy<j>` (and `pz<j>`, `vz<j>` in 3D) | Position and velocity |
| `ax<j>`, `ay<j>` (and `az<j>`) | Acceleration the controller applied at this step: the training label |
| `alive<j>` | Always `1` (see below) |
| `ox<j>`, `oy<j>` (and `oz<j>`), `min_distance<j>`, `angle_to_obstacle<j>` | Only if `wo > 0`: closest point on the nearest obstacle (within `obstacle_sensing_radius` if limited sensing is on), the distance to it, and the obstacle's direction in global degrees (the edge direction, or the bearing to the obstacle's center at a corner) |

If `wt > 0`, the current waypoint follows at the end of the row: `tx`, `ty` (and `tz`), shared by all agents.

A dead agent's obstacle columns are `NaN`. The `alive` column is written as `1` for every agent regardless, so the training scripts detect dead agents from non-finite positions or velocities instead.

**From snapshot to training samples.** The "self" (ego) agent is chosen later, by the training scripts (e.g. `attention_2d_final.py`). They turn each row into **one sample per agent present in that row**, with that agent as the ego:

- the ego's own velocity
- the other agents' positions and velocities **relative to the ego**, sorted by distance
- the obstacle features relative to the ego, with the angle measured relative to the ego's heading
- the target relative to the ego
- the ego's acceleration as the label

**Additional geometry features are not in the CSV.** They are computed during training from the CSV columns, and the definition is saved with the model's scaler file (`external_geometry_json`). At run time, `generate_nn_input.m` computes the same features from the live simulation state.

### Periodic saving

In sequential (non-parallel) runs, the `_traj`, `_stats`, and `_params` files are rewritten every `periodicSaveInterval` runs, so a long job that crashes keeps the runs it completed. Each save rewrites the whole `_traj` file with every run so far. `config_common.m` sets `periodicSaveInterval = 1` (save after every run); for long jobs, a larger value such as 10 saves time. CMPC and decentralized check only `periodicSaveInterval`, not the `periodicSave` flag.

---

## Plotting with `CreatePlot`

`CreatePlot` is used in one of two ways, depending on `params.immediatePlotting`:

- **`immediatePlotting = 1`: called automatically.** When the job finishes, the entry script calls `CreatePlot` once per run, or for every `visualizationSnapshotInterval`-th run if that is set. With `runs = 10`, expect 10 sets of figures and videos.
- **`immediatePlotting = 0`: called by you, later.** The job saves its data files, and you plot them afterwards by calling `CreatePlot` from the repo root with the config that produced them (still with `immediatePlotting = 0`). This plots **one run**, chosen by `params.traj_run_num`:

  ```matlab
  CreatePlot('ConfigFiles/config_cmpc_2D.m')
  ```

  The plotting flags are read from the config each time, so you can change them and replot without re-running the simulation.

In both cases, the flags below decide what is drawn.

### Figures

| Flag | Output |
|---|---|
| `trajectoryPlot` | Agent paths over the obstacle map (`trajectory.jpg`) |
| `combinedPlots` | Metrics over time in one figure (`combined_plots`). Each subplot has its own flag: `pairwiseDistanceCombPlot`, `flockDiameterCombPlot`, `accelerationCombPlot`, `velocityCombPlot`, `cbfCombPlot`, `fitnessCombPlot`. With predators, also `combined_predator_plots` |
| `plotCombinedPlotsSeparately` | Draws the combined plots as separate figures instead of subplots |
| `show_cumulative_obstacle_collisions`, `show_cumulative_pairwise_collisions`, `show_cumulative_predator_collisions` | Cumulative collision counts over time |
| `missionVelocityVsVmaxPlot` | 3D only: horizontal and vertical speed against their limits (`mission_velocity_vs_vmax`) |

### Animations (`showVideo = 1`)

**2D:** one video of the agents moving through the map (`<folder>-2.avi`). Useful options:

| Parameter | Effect |
|---|---|
| `skip_1` | Steps to skip between frames |
| `simulation_starting_state` | Step the video starts at |
| `drawTraj` | Draw paths: `0` off, `1` incremental, `2` trail (`trail_len` steps) |
| `showID`, `showText` | Agent IDs; minimum pairwise distance and agent count at the top |
| `showInterAgentSafetyCircles`, `showAgentObstacleSafetyCircles`, `showAgentPredatorSafetyCircles` | Safety-distance circles around agents |
| `showPredatorAttackCircles` | Ring of radius `pred_attack_threshold` around each predator's current target |
| `PlotEdges` | Lines between agents within sensing range (`2` = only `PlotEdgeId` agents) |
| `FullBox`, `BoxL` | Window size |
| `generate_live_plot` | Also animate the inter-agent collision count (`IA-Collisions.avi`) |

**3D:** each camera view is a separate video:

| Flag | Video |
|---|---|
| `generate_chase_video` | `chase.avi`: camera following the flock |
| `generate_top_down_video` | `top_down.avi` |
| `generate_iso_video` | `iso.avi`: isometric view |
| `generate_old_iso_video` | `old_iso.avi`: older isometric view |
| `generate_agent_chase_video` | `agent_chase.avi`: camera following agent `camera_agent_idx` |

`lower_quality = 1` makes smaller, faster-to-render 3D videos.

**Joining videos** (`join_videos = 1`): in 3D, the first two or three generated views are combined side by side into `combined.avi`. In 2D, the animation is combined with the live plot, which requires `generate_live_plot = 1`.

### Where figures and videos are saved

With `saveVisualizations = 1` (default), figures (`.jpg` and `.fig`) and videos (`.avi`) go to a folder in the results directory:

```
<repo>/<directory>/<controller>/(yyyy-mm-dd, hh-MM)<config>_Visualizations_run_<N>/
```

The date prefix is added when `addDatetimeStamp = 1`. With `saveVisualizations = 0`, figures are only shown on screen, and videos are written to `tempVideo.avi` in the current folder, overwritten each time.

## Other plotting tools

| Tool | Use |
|---|---|
| `CreatePlotFromTrainCSV(configFile)` | Rebuilds a run from a `_train.csv` (set `params.trainCsvFile`) and plots it. Needs `immediatePlotting = 1` |
| `CreatePlotFromCollisionTraj(configFile, archive)` | Replays a single run saved by `test_controller` (see below) |
| `obstacleVisualizer(map, dims)` | Draws an obstacle map on its own |

### Replaying a failed run from `test_controller`

`test_controller` (and its older alias `test_cmpc`) runs a config many times. With `params.test_cmpc_save_collision_trajs = 1`, it saves every run that had a collision as its own folder: `<directory>/test_cmpc_collision_trajs/<config>/callNNN_internalMM/` (with an extra `obstacleNNN_<map>/` level when testing across several obstacle maps), holding a one-run `_traj_1.mat`, its `_stats.mat`, a `README.txt` with the rollout seed, and a trajectory image. (Its `save_failed_run_trajs` option saves failed runs the same way, under `test_controller_trajs/`.)

`CreatePlotFromCollisionTraj` loads one of these archived runs and passes it to `CreatePlot`, so you get the full set of figures and animations for that run without re-simulating it:

```matlab
CreatePlotFromCollisionTraj('ConfigFiles/config_cmpc_2D.m', ...
    'MPCQP/Results/MPC_Tune_2D/test_cmpc_collision_trajs/config_cmpc_2D/call003_internal05')
```

- The second argument can be the run's folder or its `_traj_1.mat` file. If it is omitted, `params.collisionTrajPath` is used.
- The config must have `immediatePlotting = 1`, and its plotting flags decide what is drawn.
- If the folder has no `_stats.mat`, collision counts are taken from the trajectory itself, or shown as zero.