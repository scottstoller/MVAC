# Weight Tuning (AutoTuner)

The AutoTuner searches for MPC cost weights (for example `ws`, `wc`, `wt`, `wo`) or predator parameters that give the best outcomes. Each candidate set of values is scored by running a config several times and measuring collisions, arrival time, and flock spread. Everything lives in `AutoTuner/`.

---

## How a tuning run works

1. **Read the parameter ranges** from a CSV file (format below).
2. **Build MEX files once** (`paramTuningCodegenOnce.m`) from the base config, so every evaluation can run with `useCodeGen = false`.
3. **For each candidate** the optimizer proposes:
   - write a temporary config, `ConfigFiles/tempConfig_<timestamp>.m`: a copy of the base config with the candidate values appended, plus `useCodeGen = false` and the rollout seeds
   - run it with `runConfig`, which uses whatever controller the base config selects
   - load the saved trajectories and compute a **score** (lower is better)
   - delete the temporary config and the run's result files
4. **Log** every evaluation and the best score so far.

---

## Running a tuner

Run from the `AutoTuner/` folder. File paths are relative to it:

```matlab
cd AutoTuner
addpath('.'); addpath('../MPCQP'); addpath('../performance_measures'); addpath('../m-scripts');

ParamTuningCMAES_API('csv/paramRangesCMPC2D.csv', ...
                     '../ConfigFiles/config_cmpc_2D_seawulf.m', ...
                     'fixed_rollout_seeds_40.csv')        % optional seed file
```

**The base config** decides what each evaluation runs. It needs:

- `immediatePlotting = 0`, so results are saved and can be scored
- `runs` set to the number of rollouts per evaluation. More rollouts give a less noisy score but take longer; the repo's tuning configs use 28–40.
- `useParallelPool = true`, recommended so the rollouts of one evaluation run in parallel

The `_tune` and `_seawulf` configs in `ConfigFiles/` are set up this way. `AutoTuner/batch/` has SLURM job scripts for running tuners on a cluster.

### Available tuners

| Function | Method | Seed file |
|---|---|---|
| `ParamTuningCMAES_API(csv, config, seeds)` | CMA-ES (`cmaes.m` is included in `AutoTuner/`) | Yes |
| `ParamTuningSurrogateOpt_API(csv, config, seeds)` | MATLAB `surrogateopt`, which tries to use as few evaluations as possible. Needs the Global Optimization Toolbox | Yes |
| `ParamTuningPatternSearch(csv, config)` | MATLAB `patternsearch`. Needs the Global Optimization Toolbox | No |
| `ParamTuningMPCTune_API(csv, config, ...)` | EM policy search: samples a population around a mean and updates it. Options: `'population'`, `'beta'`, `'seed'`, `'outDir'` | No |
| `ParamTuningCurriculumGrouped(csv, config)` | Two CMA-ES stages: first flocking without obstacles (3 parameters), then obstacle parameters (3 more) starting from the stage-1 result | No |
| `ParamTuningSingleEval(config, names, values)` | Scores one set of values with the same objective, without optimizing. Useful for checking a result | No |

CMA-ES and `surrogateopt` use the same objective, seeds, and logs, so they can be compared directly.

---

## Parameter-range CSV

```
300, 1.5
ws, 10, 300, 10
wc, 20, 300, 241
```

- **Line 1:** the maximum number of evaluations, then the function tolerance.
  - An **evaluation** is one candidate set of values: the tuner runs it for `params.runs` rollouts and averages them into one score. The first number caps how many candidates are tried.
  - The **function tolerance** applies to that score. CMA-ES stops early when the range of its recent scores falls below the tolerance. `surrogateopt` ignores it and stops only at the evaluation limit. Pattern search passes it to MATLAB as `FunctionTolerance`, and MPC-Tune stops when its best score changes by less than the tolerance from one iteration to the next.
- **Each further line:** a parameter name, lower bound, upper bound, and optionally a starting value. The name can be any `params` field.

`AutoTuner/csv/` has range files for most setups (`paramRangesCMPC2D.csv`, `paramRangesCMPC3D_coupled.csv`, `paramRangesCMPC2D_pred_base.csv`, …).

**Tuning the predator instead of the mission agents:** if any parameter name starts with `pred_`, the tuner switches to predator mode, with a different objective (next section).

---

## The objective

Each evaluation's score is the **average over its rollouts** of a per-run score. The terms and their weights come from the `tuner_w_*` parameters in the base config:

**Mission-agent mode** (no `pred_` parameters): lower is safer and faster.

| Weight | Term |
|---|---|
| `tuner_w_agent_agent` | Agent–agent collisions |
| `tuner_w_agent_obstacle` | Agent–obstacle collisions |
| `tuner_w_agent_predator_avoidance` | Agent–predator collisions |
| `tuner_w_agent_target_time` | Arrival time, as a fraction of the run length, squared |
| `tuner_w_flocking_diameter` | Average flock diameter: linear up to `1.5 × n`, five times steeper beyond |

**Predator mode** (`pred_` parameters): lower means a more effective predator.

| Weight | Term |
|---|---|
| `tuner_w_agent_predator_lethality` | Agent–predator collisions, **subtracted** (more hits = better) |
| `tuner_w_predator_obstacle` | Predator–obstacle collisions |
| `tuner_w_predator_predator` | Predator–predator collisions |
| `tuner_w_predator_max_speed` | How far the predator's top speed is from its limit |
| `tuner_w_target_guarding` | Rewards a late arrival of the mission agents |

**How collisions are counted.** Each collision is scored by its **impact ratio**: impact speed divided by the maximum speed (`vmax`). A collision whose impact ratio is at or above its fatal threshold, meaning it kills the agent in the dynamics, counts extra: **2×** for agent–agent and agent–obstacle collisions, and **3×** for agent–predator and predator–obstacle collisions, since collisions involving a predator are treated as more serious. The multiplier is needed because impact ratios mostly fall between about 0.2 and 0.6, so without it a fatal hit and a graze at a similar speed would score almost the same. A run whose metrics are missing or invalid scores `inf`.

---

## Rollout seeds

Every candidate in a job is evaluated on the **same set of random scenarios** (common random numbers), so differences in score come from the weights, not from luck. The seeds are drawn once per job. To control them, pass a seed file as the third argument to the CMA-ES or `surrogateopt` tuner:

- **One integer per line**, with `#` comment lines allowed. Files are looked up in the current folder, the repo root, `SeedsCsv/`, and `AutoTuner/`.
- **As many seeds as `runs`:** the same scenarios are used for the whole job.
- **More seeds than `runs`:** the file is a pool. Each CMA-ES generation uses the next block of `runs` seeds, so the weights can't overfit to one unlucky set while candidates within a generation are still compared fairly.

`SeedsCsv/` has ready-made files (`fixed_rollout_seeds_40.csv`, `fixed_rollout_seeds_560.csv`, …), including separate holdout sets (`*_holdout.csv`) for checking a result on scenarios it wasn't tuned on.

---

## Outputs

The CMA-ES and `surrogateopt` tuners write three files to the repo root, named after the config and range file (`<stem>` = `<config>_<csv>`):

| File | Contents |
|---|---|
| `CMAES_API_<stem>.txt` | Full log: settings, seeds, and every evaluation's values and score breakdown |
| `CMAES_API_<stem>_best_progress.csv` | Best score so far after each generation |
| `CMAES_API_<stem>_per_run_scores.csv` | Every evaluation's per-rollout scores and final score |

The `surrogateopt` tuner writes the same three files as the CMA-ES tuner, except that the file names start with `SURROGATE_API_` instead of `CMAES_API_`.

The best values are also printed at the end. **They are not written back into a config**: copy them into your config by hand. The curriculum tuner is the exception; it returns the path of a final config.

---

## Things to know

- **MEX files are built once, at the start.** If you edit a cost or constraint function, restart the tuner. Set `tunerSkipInitialCodegen = true` in the config to skip the build when the MEX files are already current.
- **The results folder is cleared during tuning.** Before each evaluation, the tuner deletes **every** `*_traj_*.mat`, `*_stats.mat`, `*_params.csv`, and `*train*.csv` in `<directory>/<controller>/`, not just its own. Give tuning configs their own `directory`, separate from any results you want to keep.
- **`ConfigFiles/tempConfig.m`** is a copy of the base config made at startup, and it is left behind afterwards. It can be deleted.