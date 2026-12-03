# MVAC
Mission vs. Attacker Controllers


## Overview

A MATLAB simulator for multi-agent missions with attackers. A flock of mission agents uses model predictive control (MPC) to reach a target while avoiding obstacles, each other, and predators (attacker agents with their own controllers). Simulations run in 2D or 3D.

Every run is driven by a config file (a MATLAB script in `ConfigFiles/`) that sets the scenario, controller, weights, and output options. There are 3 main types of controllers.

| Controller | `params.controller` | Entry script (`MPCQP/`) | What it is |
|---|---|---|---|
| Centralized | `'cmpc'` | `centralized.m` | One optimizer plans for all mission agents |
| Distributed | `'dmpc'` | `Distributed.m` | Each agent plans for itself using only its neighborhood. Also runs trained neural controllers. |
| Decentralized | `'decentralized'` | `decentralized.m` | One centralized MPC per agent group |

---

## 2. Requirements

MATLAB R2023 or newer. Older releases do not work. Most testing has been on R2023.

Required toolboxes:

- MATLAB Coder
- Optimization Toolbox
- Statistics and Machine Learning Toolbox
- Global Optimization Toolbox

Optional, depending on what you run:

| Dependency | Needed for |
|---|---|
| Parallel Computing Toolbox | Parallel runs (`params.useParallelPool = true`) |
| Deep Learning Toolbox + ONNX converter support package | Running trained neural controllers |
| [CasADi](https://web.casadi.org/get/) (installed separately) | The CasADi/IPOPT 3D controller |
| Python (conda env) with TensorFlow / Keras **2.14** | Training neural controllers |

---

## 3. Quick Start

### Run a simulation

From MATLAB:

```matlab
cd MPCQP
runConfig('../ConfigFiles/config_cmpc_2D.m')
```

From a terminal:

```bash
cd MPCQP
matlab -batch "runConfig('../ConfigFiles/config_cmpc_2D.m')"
```

`runConfig` reads `params.controller` from the config and calls the matching entry script. You can also call the entry scripts directly, e.g. `centralized('../ConfigFiles/config_cmpc_2D.m')`.

The first run of a config compiles the optimizer functions to MEX when `params.useCodeGen = true`, so expect it to be slow. Later runs reuse the compiled code and thus will be faster.

### Starter configs

These are good starting points to try out.

| Config | Controller | Dimension | Scenario |
|---|---|---|---|
| `config_cmpc_2D.m` | CMPC | 2D | 8 agents, obstacles, no predator |
| `config_cmpc_3D.m` | CMPC | 3D | 8 agents, obstacles, no predator |
| `config_cmpc_2D_pred.m` | CMPC | 2D | 9 agents + predator |
| `config_cmpc_3D_pred.m` | CMPC | 3D | 9 agents + predator |
| `config_dmpc_2D.m` | DMPC | 2D | 8 agents, obstacles |
| `config_decentralized_3D.m` | Decentralized | 3D | 8 agents, obstacles |

All of these have `params.immediatePlotting = 1`, so plots show up when each run finishes (see below).

### Viewing results

`params.immediatePlotting` decides whether a run plots or saves:

- `1`: Immediate plotting. `CreatePlot()` is automatically called. Data is not saved. Automatically `= 0` when parallel pool is on.
- `0`: Save, plot later. Results are written to `<repo>/<params.directory>/<controller>/`, and you can plot them afterwards with:

  ```matlab
  CreatePlot('../ConfigFiles/config_cmpc_2D.m')   % uses the same config that produced the run
  ```

  `params.traj_run_num` picks which run to plot, and `params.trajectoryPlot`, `params.combinedPlots`, and `params.showVideo` toggle each kind of plot.

Saved files are named after the config:

| File | Contents |
|---|---|
| `<config>_traj_<runs>.mat` | Trajectories for all runs, plus the `params` used |
| `<config>_stats.mat` | Per-run statistics (collisions, flock diameter, velocity convergence, …) |
| `<config>_params.csv` | Every parameter with its description, plus summary metrics |
| `<config><timestamp>_train.csv` | One row per control step (states and actions), used as neural-controller training data |

### Other high-level tools

| Tool | What it does |
|---|---|
| `test_controller.m` | Repeats a config many times and summarizes collisions, impacts, and flock diameter |
| `obstacleVisualizer.m` | Draws an obstacle map in 2D or 3D, e.g. `obstacleVisualizer('g5', 3)` |
| `*.sh` at the repo root | SLURM job scripts for running on SeaWulf |

### Training and running a neural controller

1. **Generate training data with CMPC.** Every CMPC run that saves results (`immediatePlotting = 0`) writes `<config>_train.csv` and `<config>_params.csv` to the results folder:

   ```matlab
   cd MPCQP
   runConfig('../ConfigFiles/my_data_gen_config.m')   % 100 runs on map g5
   ```

2. **Train the network** in Python (TensorFlow / Keras 2.14):

   ```bash
   cd MPCQP/controller_dnn_decentralized
   python dnn_training.py \
       --config_file_root /Results/BC_attention/cmpc/<config> \
       --model_output_name <model>
   ```
   > For training with attention, use `dnn_w_attention_training.py`

   > Outputs can be found in `MPCQP/controller_dnn_decentralized/models` and `MPCQP/controller_dnn_decentralized/scalers` 

3. **Run the trained controller.** Point `model_path` and `scalers_filepath` in your config at the new files, with all the other parameters the same as your data generation, then run:

   ```matlab
   runConfig('../ConfigFiles/config_dnn_2D_inference.m')
   ```

---

## 4. Config Files & Run Options

### How config files work

- Configs are MATLAB scripts in `ConfigFiles/` that fill in the `params` struct.

- `config_common.m` is the reference. It lists every parameter with a description. Use it to look up what a parameter does, not as a run config.
- **Making your own config:** copy the closest existing config, rename it, and edit it.
- **Adding your own parameter:** add it to `config_common.m` together with a `paramDescriptions(...)`.

### Common run options

Defaults are from `config_common.m`.

| Parameter | Example value | What it does |
|---|---|---|
| `controller` | `'cmpc'` | Which controller runs |
| `num_dims` | `2` | 2D or 3D simulation |
| `n` | `8` | Number of total agents (mission agents + predators) |
| `predator`, `num_preds`, `pred_mode` | `1`, `1`, `1` | Predators on/off, how many, and which strategy |
| `rectFile` | `'obstacles/g5/rectangles.txt'` | Obstacle map |
| `runs` | `1` | Number of simulations to run |
| `totalTimeSteps` | `400` | Run length |
| `dt`, `ct` | `0.1`, `0.2` | Simulation step length, Control step length |
| `immediatePlotting` | `0` | Plot right away (`1`) or save results (`0`) |
| `directory` | `'MPCQP/Results/MPC_Predator'` | Relative path to stored saved data or images/videos |
| `useParallelPool` | `false` | Run the `runs` simulations in parallel |
| `useCodeGen` | `true` | Compile optimizer functions to MEX for speed |
| `seed`, `generator` | `'shuffle'`, `'twister'` | Random seed. `'shuffle'` gives a new seed each time |

### Parallel runs

Set `params.useParallelPool = true` (needs Parallel Computing Toolbox). The `runs` simulations then run in a `parfor`, and a local pool starts if none is open. `params.runs` still sets the total number of simulations. If a run crashes and leaves a pool open, close it with `delete(gcp('nocreate'))`.

### Reproducibility

With `seed = 'shuffle'`, each execution draws a new seed. The seeds that were actually used are saved with the results, and specific runs can be replayed with fixed per-run seeds. See [docs/reproducibility.md](docs/reproducibility.md).

### Stale code generation

Compiled MEX files are tied to the agent count, dimensions, and other settings at compile time. If you change those and see errors or results that ignore your changes, delete the relevant `codegen/` folder to force a rebuild, e.g. `MPCQP/controller_cmpc_2d/common/codegen/` (likewise for `controller_dmpc_2d`, `controller_predator`, and so on).

---

## 5. Repo Layout

```
controller-attacker-games/
├── ConfigFiles/            # Configuration files
├── MPCQP/                  # Simulator core
│   ├── runConfig.m         #   Entry point: dispatches on params.controller
│   ├── centralized.m       #   CMPC entry script
│   ├── Distributed.m       #   DMPC entry script
│   ├── decentralized.m     #   Decentralized entry script
│   ├── controller_cmpc_2d/         # CMPC controller
│   ├── controller_dmpc_2d/         # DMPC controller
│   ├── controller_decentralized/   # Decentralized controller
│   ├── controller_predator/        # MPC predator controller
│   ├── controller_cmpc_casadi_3d/  # CasADi/IPOPT 3D controller
│   ├── controller_dnn_decentralized/ # Neural controller training (Python) and inference
│   ├── controller_*/               # Other controllers and baselines
│   ├── Darleen/            #   DAgger data-aggregation pipeline for neural controllers
│   └── Results/            #   Default output location
├── AutoTuner/              # Weight tuners, parameter-range CSVs, SLURM scripts (batch/)
├── Tests/                  # Regression testing framework
├── m-functions/            # Shared helpers (obstacle reading, init states, stats, saving)
├── performance_measures/   # Metrics computed for _stats.mat
├── Plotting/, m-scripts/   # Plot helpers used by CreatePlot.m
├── video_generation/       # 3D animation views (chase, isometric, top-down)
├── scripts/, util-scripts/ # One-off analysis and comparison scripts
├── Deprecated/             # Old code (quadcopter model, CreatePlots.m, old training scripts, etc); not maintained
├── folderConfig.m          # Loads a config and sets params.root
├── CreatePlot.m            # Plots and animations from saved results
├── test_controller.m       # Repeated-run controller stress test
├── obstacleVisualizer.m    # Obstacle map viewer
└── *.sh                    # SLURM job scripts for SeaWulf
```