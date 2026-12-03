# Controllers

The simulator has four kinds of mission-agent controller. Three are MPC controllers that share the same simulation loop, dynamics, and cost terms; they differ in **who plans for whom** and **what each optimizer assumes about everyone else**. The fourth is a **neural controller**: a trained network that replaces the optimizer. This page explains each one, how the MPC controllers predict other agents, and the optional CasADi solver for 3D CMPC.

| Controller | Config | Entry script (`MPCQP/`) | Controller code | Runs once per… |
|---|---|---|---|---|
| Centralized MPC | `controller = 'cmpc'` | `centralized.m` | `controller_cmpc_2d/` | whole flock |
| Distributed MPC | `controller = 'dmpc'`, `neural_controller = 0` | `Distributed.m` | `controller_dmpc_2d/` | agent |
| Decentralized MPC | `controller = 'decentralized'` | `decentralized.m` | `controller_decentralized/` | group of agents |
| Neural | `controller = 'neural_controller'`, `neural_controller > 0` | `Distributed.m` | `controller_dnn_decentralized/` | agent |

Despite the `_2d` folder names, the CMPC and decentralized code handles both 2D and 3D (`params.num_dims`).

---

## What the MPC controllers have in common

- **Control vs. simulation step.** The simulation advances every `dt` seconds, but the optimizer only runs every `ct` seconds. During non-calculating time steps, the last commanded accelerations are held.
- **Receding horizon.** Each solve plans accelerations for `h` control steps ahead. Only the first step is applied, and the rest of the plan warm-starts the next solve.
- **Single shooting with `fmincon`.** The decision variables are only the accelerations, bounded by `amax`. Predicted positions and velocities are rolled out inside the cost function by a dynamics model. 
- **Cost and constraints.** The cost is a weighted sum of terms (separation, cohesion, target seeking, obstacle avoidance, predator avoidance, …) plus a small acceleration penalty `lambda`. Hard constraints come from the `*_constraints` function. The weights (`ws`, `wc`, `wt`, `wo`, …) are in the config.
- **Predators** are controlled separately in all four controller types, by `controller_predator` (or a rule-based policy, depending on `params.pred_mode`). Mission agents see predators as part of the state. The mission-agent optimizers assume predators **apply no acceleration** over the horizon.
- **Cost and constraint functions are compiled to MEX** when `useCodeGen = true`.

---

## Centralized MPC (CMPC)

**One optimizer plans for every mission agent at once.** Each solve optimizes `num_dims × (n − num_preds) × h` accelerations jointly, with full knowledge of every agent's state.

- **Code:** `controller_cmpc_2d/controller_cmpc.m` calls `fmincon` on `common/cmpc_cost_sum.m` and `common/cmpc_constraints.m`. The cost terms are in `cost_functions/`, and the overall fitness is assembled in `cmpc_fitness.m`.
- **Prediction:** all mission agents move according to the planned accelerations through the full plant model (`common/dynamics.m`: drag, gravity in 3D, obstacle and inter-agent contact).
- **Line formation** (`params.formation = 'line'`) switches to `controller_cmpc_line/`.
- **Supports the most features:** waypoints, subgrouping, line formation, sequencing, path planning, coupled objectives, enhanced predator avoidance, sensor noise, and the CasADi solver below. Path planning, enhanced predator avoidance, and MPC-based sensor noise (`params.sensor_noise`) are only implemented in `centralized.m`.
- **Cost:** the problem grows with the number of agents, so CMPC gets slow for large flocks. It is the reference ("expert") controller that neural controllers are trained to imitate.

---

## Distributed MPC (DMPC)

**Every agent solves its own small MPC problem**, planning only its own `num_dims × h` accelerations from what it can sense locally.

- **Code:** `controller_dmpc_2d/controller_dmpc.m`, with `common/dmpc_cost_sum.m`, `common/dmpc_constraints.m`, and `dmpc_fitness.m`. `Distributed.m` loops over the alive mission agents each control step.
- **Neighborhoods:** each agent only considers nearby mission agents, chosen by `params.knn_mode`:

  | `knn_mode` | Neighborhood | Parameters |
  |---|---|---|
  | `0` | The `knn` nearest agents | `knn` (must be less than `n − num_preds`; the config asserts this) |
  | `1` | All agents within a radius | `neighborhoodRadius` (`knn` is an upper bound) |

  All predators are appended to every agent's neighborhood. Obstacles can also be limited to a sensing radius (`limited_obstacle_sensing`, `obstacle_sensing_radius`).
- **Prediction:** neighbors are assumed to keep their **current velocity** over the horizon: no acceleration and no drag (`controller_dmpc_2d/common/dynamics.m`). The assumption is that a neighbor's controller roughly cancels its own drag. Without this simpler model, agents would plan as though they controlled their neighbors, which causes many inter-agent collisions.
- **Radius-mode continuity:** in radius mode, the separation and cohesion terms subtract their value at the edge of the radius, so the cost doesn't jump when an agent enters or leaves the neighborhood.
- **Neural agents:** with `params.neural_controller > 0`, some or all agents use a trained network instead of DMPC.

---

## Neural controller

**Each agent queries a trained neural network instead of solving an optimization problem.** The network is trained offline, by behavior cloning, to imitate CMPC. At run time, each agent turns its local observation into a feature vector, and the network returns that agent's acceleration directly. Nothing is optimized during the run, so each step is much cheaper than MPC.

The neural controller runs inside `Distributed.m`: it uses the same per-agent loop, neighborhoods, and predator handling as DMPC, with the network in place of `fmincon`.

### Selecting it

```matlab
params.controller = 'dmpc';
params.neural_controller = 100;   % percentage of mission agents that use the network
params.model_path = fullfile(params.root, 'MPCQP/controller_dnn_decentralized/models/<model>');
params.scalers_filepath = fullfile(params.root, 'MPCQP/controller_dnn_decentralized/scalers/<model>/<scalers>.mat');
```

- **`neural_controller`** is a percentage from 0 to 100. `100` makes every mission agent neural, and `0` is plain DMPC. Anything in between gives a **mixed flock**: the first `neural_controller% × (n − num_preds)` agents (by index) use the network, and the rest use DMPC.
- **`model_path`** is an ONNX file, or a folder containing `model.onnx`. It is loaded once per call with `importNetworkFromONNX`, which needs the Deep Learning Toolbox and its ONNX converter support package.
- **`scalers_filepath`** is a `.mat` file with `input_mean`, `input_scale`, `output_mean`, and `output_scale`, saved by the training script alongside the model. Inputs are standardized with the first two, and outputs are un-scaled with the last two.

### How it runs

- **Inputs:** `generate_nn_input.m` builds each agent's feature vector from the same neighborhood DMPC would use (`knn_mode`, `knn`, `neighborhoodRadius`): relative positions and velocities of neighbors, obstacle features, and the current target.
- **Outputs:** the network's output is un-scaled and clipped to the acceleration limits, then applied like a DMPC command.
- **Batching:** without predators, all neural agents are evaluated in **one forward pass** per control step (`controller_dnn_batch.m`), and the run prints the average single-agent inference time. With predators, each agent is evaluated separately (`controller_dnn.m`).

### Matching the training setup

The network only works on inputs shaped like the ones it was trained on. In particular:

- **`n` and the neighborhood settings** must match training, since they set the length of the input vector. For example, `config_dnn_2D_inference.m` sets `knn = n − 1` because its policy was trained on CMPC data with one slot per other agent. A smaller `knn` zero-pads those slots and produces a different input.
- **Obstacle and target features** are only included when `wo > 0` and `wt > 0`, so keep those on if they were on during training.
- **`ct`** can differ from training. The example config trains with commands held for `ct = 0.2` but runs with `ct = 0.1`, which queries the network every simulation step.

### Example

`config_dnn_2D_inference.m` rolls out the trained attention policy on obstacle map `g5`, with every agent neural:

```matlab
cd MPCQP
runConfig('../ConfigFiles/config_dnn_2D_inference.m')
```

Training data comes from CMPC runs (the `_train.csv` files), and training is done in Python with the scripts in `MPCQP/controller_dnn_decentralized/`.

---

## Decentralized MPC

**The mission agents are split into groups, and each group gets its own centralized MPC.** It sits between CMPC and DMPC: agents within a group are planned jointly, while groups act independently of each other.

- **Code:** `controller_decentralized/controller_decentralized.m` (or `controller_decentralized_line.m` for line formation), with `common/decentralized_cost_sum.m`, `common/decentralized_constraints.m`, and `decentralized_fitness.m`. Each control step, `decentralized.m` solves every group in turn.
- **Groups:** `params.groups` sets how many. Mission agents are split evenly in index order, and the last group takes any remainder. With `params.dynamicGroupAssignment = 1`, agents are first sorted by x-position, so neighboring agents end up in the same group. Each group follows its own target: `target_loc(:, :, g)`.
- **Between groups:** each group's cost includes extra terms against the agents of other groups:
  - `wgs`: inter-group separation (keep away from other groups' agents)
  - `wgc`: inter-group cohesion (stay near other groups), applied only when `params.inter_group_cohesion` is on
- **Prediction:** a group's own agents move through the full plant model. Agents in **other groups are held at their current positions** over the horizon.

---

## How each MPC controller predicts other agents

| | Own agents | Other mission agents | Predators |
|---|---|---|---|
| **CMPC** | Planned accelerations, full plant model | — (all are "own") | No acceleration |
| **DMPC** | Planned accelerations (ego agent only), with drag | Constant velocity, no drag | No acceleration |
| **Decentralized (groups)** | Planned accelerations, full plant model | Fixed at current position | No acceleration |

These are only the **optimizer's internal predictions**. The actual simulation always advances every agent through the full plant model. The neural controller makes no explicit prediction; whatever it learned about other agents comes from the CMPC data it was trained on.

---

## CasADi solver for 3D CMPC

An alternative solver for **3D centralized** mission agents, using **CasADi + IPOPT** with **multiple shooting** instead of `fmincon` with single shooting. It lives in `MPCQP/controller_cmpc_casadi_3d/`.

### Installing CasADi

CasADi is not a MathWorks toolbox and is not part of the repo; each user installs it.

1. Download the MATLAB package for your platform and MATLAB release from <https://web.casadi.org/get/>.
2. Extract it outside the repo, e.g. `~/casadi`.
3. Add it to the path each session, before running:

   ```matlab
   addpath('~/casadi')
   casadi.SX.sym('probe');   % errors if CasADi isn't visible
   ```

Keep the `addpath` in your own `startup.m` or another untracked file, not in the repo. `centralized.m` checks for CasADi when the solver is selected and stops with an error if it is missing.

### Selecting it

`params.mission_controller` picks the mission-agent solver within CMPC:

- `'matlab'`: the `fmincon` controller (the default when the field is absent)
- `'casadi'`: `controller_cmpc_casadi_3d`

```matlab
cd MPCQP
runConfig('../ConfigFiles/config_cmpc_casadi_3D.m')   % mission_controller = 'casadi'
```

Predators always use the `fmincon` predator controller.

**Weights don't transfer between the two.** The CasADi controller works in a scaled space and needs the rebalanced weights in `config_cmpc_casadi_3D.m`. Setting `mission_controller = 'casadi'` in another config runs, but the result is badly tuned.

**Supported subset.** `centralized.m` asserts each of these at startup: `num_dims == 3`, `formation = 'none'`, and AMPC, `useSymbolicGradient`, `neural_controller`, and sequencing (`transition_cost_terms`) all off. Predators, waypoints, subgrouping, agent survival, obstacles, and path planning are supported.

### How it differs from the `fmincon` controller

- **Multiple shooting.** Both the accelerations and the predicted states are decision variables, with the dynamics imposed as equality constraints. The problem is larger but much sparser, which IPOPT handles well.
- **Built once per run.** `controller_cmpc_casadi_3d_init.m` builds the NLP at the start of a run. Each control step re-solves it with new parameter values, with no symbolic rebuild.
- **Scaled formulation.** Positions are divided by a length scale, and accelerations are normalized by `amax_hori`.
- **Cost terms** in `cost_functions_casadi/` are CasADi-compatible copies of the originals in `controller_cmpc_2d/cost_functions/`: the same math, rewritten without branching or shape-changing indexing. The dynamics model (`common/dynamics_casadi.m`) keeps gravity and drag but drops obstacle sliding and ground clamping.
- **Logging.** `traj.fitness` and `traj.fitness_components` come from the CasADi cost functions, and `traj.casadi_iterations` records IPOPT's iteration count per solve. Since these are scaled-space values, **fitness is not comparable** to `'matlab'` runs.

To check an installation, run `test_controller_cmpc_casadi_3d` (in `MPCQP/controller_cmpc_casadi_3d/`). It compares each CasADi cost term against its original, builds and solves the NLP, and checks the fitness logging.