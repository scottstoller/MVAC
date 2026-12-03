# Configuration

Every simulation is driven by a config file: a MATLAB script in `ConfigFiles/` that fills in the `params` struct. This page covers how configs are loaded, how to write and maintain them, how to add new parameters, and how code generation (MEX) depends on them.

For the basics (running a config, the most common options), see the [README](../README.md#4-config-files--run-options).

---

## How a config is loaded

Every entry point (`runConfig`, `centralized`, `Distributed`, `decentralized`, `CreatePlot`, the tuners) loads a config through the repo-root **`folderConfig.m`**:

```matlab
[params, paramDescriptions, optim_params] = folderConfig(params, paramDescriptions, configFile);
```

In order, it:

1. **Sets `params.root`** from the location of `folderConfig.m`, so configs never need machine-specific paths. All paths in configs (`rectFile`, `directory`, …) are relative to the repo root.
2. **Runs your config script** with `evalc('run(configFile)')`. Because of `evalc`, anything your config prints (`disp`, `fprintf`) is hidden. Errors still surface.
3. **Builds `optim_params`**: the subset of parameters passed into the optimizer's cost, constraint, and dynamics functions (see [Parameters used inside the optimizer](#parameters-used-inside-the-optimizer)).
4. **Seeds the global RNG** from `params.seed` / `params.generator` (`'shuffle'` gives a fresh seed). This step is skipped when `params.tuner_skip_folderconfig_rng` is set.

> `folderConfig.m` reads about 100 fields directly (`params.wo`, `params.groups`, `params.formation`, …). If your config is missing one, loading fails with `Unrecognized field name "..."`. This is why most configs carry the full parameter list. See [Keeping configs in sync](#keeping-configs-in-sync).


## Creating a config

Copy the closest starter config into `ConfigFiles/`, rename it, and edit the values. Copying a full config means every field `folderConfig` reads is already present. The output files are named after the config file, so a renamed copy never overwrites the original's results.

### Naming

Use `config_<controller>_<dims>D_<features>.m`, e.g. `config_cmpc_3D_pred.m`. If a feature tag is missing, assume that feature is off. Common suffixes:

| Suffix | Meaning |
|---|---|
| `_pred` | Predators present |
| `_coupled`, `_cohes` | Coupled objectives on (with cohesion coupling) |
| `_groups`, `_line`, `_seq` | Subgrouping, line formation, sequencing |
| `_tune` | Starting point for an AutoTuner weight search |

Some older configs (dated names, personal names, `SC_*`) predate this scheme.

### Re-running from a saved `_params.csv`

`config_common.m` starts with a `loadCSV` block. Copying it into a config, setting `loadCSV = true`, and pointing it at a run's `_params.csv` loads every parameter from that file through `m-functions/loadParamsFromCSV.m` and returns before the rest of the config runs.

---

## Keeping configs in sync

Most full configs were copied from `config_common.m` at some point, so they fall behind as new parameters are added. Two things protect against that:

1. **Defaults in code.** Newer parameters are read with an `isfield` check and a default, so old configs keep working (see [Adding a new parameter](#adding-a-new-parameter)).
2. **`updateConfig`** copies parameters a config is missing from a reference config.

### `updateConfig`

Run it from `MPCQP/`. Both files must be in `ConfigFiles/`.

```matlab
cd MPCQP
updateConfig myConfig.m                     % fill in from config_common.m
updateConfig myConfig.m config_cmpc_3D.m    % fill in from another config
```

- It **edits the target file in place**, inserting each missing parameter line (with its description) next to its neighbors from the reference. Commit or back up first.
- Inserted lines carry the **reference's values**. Review them, especially when the reference is `config_common.m`, whose defaults (e.g. `n = 6`, `predator = 1`) may not suit your scenario.
- `target_loc` is never copied (see the `ignoreParams` list in `updateConfig.m`).
- It compares text only: lines starting with `params.<name> =`.

Regression test configs under `Tests/` have their own helper, `Tests/addParamToConfigFiles.m`.

---

## Adding a new parameter

1. **Add it to `config_common.m`** in the matching section, with a `paramDescriptions` entry, so it is documented and appears in every run's `_params.csv`.
2. **Read it defensively** wherever it is used, so configs without it keep working:

   ```matlab
   if isfield(params, 'my_param')
       my_param = params.my_param;
   else
       my_param = 0;   % default = old behavior
   end
   ```

3. **If the optimizer uses it** (anything inside a cost, constraint, or dynamics function), add it to `optim_params` in `folderConfig.m` (next section).
4. **Add it to configs that need a non-default value.** `updateConfig` can do this for you.

### Parameters used inside the optimizer

The cost, constraint, and dynamics functions (`cmpc_cost_sum`, `cmpc_constraints`, `dmpc_cost_sum`, …) only receive **`optim_params`**, not `params`. `optim_params` is assembled at the end of `folderConfig.m`. To make a parameter visible inside the optimizer, add it there, with a fallback for older configs:

```matlab
if isfield(params, 'my_param')
    optim_params.my_param = params.my_param;
else
    optim_params.my_param = 0;
end
```

Always set the field, even to a default. MEX code is compiled against the exact set of fields in `optim_params`, so a field that is sometimes missing breaks code generation. Adding a field also means the MEX files must be rebuilt (next section).

---

## Code generation

For speed, the optimizer's cost and constraint functions are compiled to MEX with MATLAB Coder. Each controller has a `create_mex.m` in its `common/` folder:

| Controller | Build script | Compiled functions |
|---|---|---|
| CMPC | `MPCQP/controller_cmpc_2d/common/create_mex.m` | `cmpc_cost_sum`, `cmpc_constraints` |
| CMPC line formation | `MPCQP/controller_cmpc_line/common/create_mex.m` | `cmpc_cost_sum_line` |
| DMPC | `MPCQP/controller_dmpc_2d/common/create_mex.m` | `dmpc_cost_sum`, `dmpc_constraints` |
| Decentralized | `MPCQP/controller_decentralized/common/create_mex.m` | `decentralized_cost_sum`, `decentralized_constraints` |
| MPC predator | `MPCQP/controller_predator/common/create_mex.m` | `cmpc_pred_cost_sum`, `pred_constraints` |

The MEX files are written into the same `common/` folder, with the **same names as the `.m` files**, alongside a `codegen/` build folder. When both exist in one folder, **MATLAB calls the MEX file instead of the `.m` file.**

### What `params.useCodeGen` does

- **`true`:** the entry script runs the relevant `create_mex.m` scripts **at the start of every call**. Each function takes roughly 10–15 s to compile, after which the run uses fresh MEX files.
- **`false`:** nothing is compiled. MATLAB uses **whatever MEX files are already in `common/`**. It falls back to the plain `.m` files only if no MEX exists.

The automatic tuners and `test_controller` rely on the `false` behavior. They build MEX files once at startup (`AutoTuner/paramTuningCodegenOnce.m`) and then run every evaluation with `useCodeGen = false`.

### When MEX files go stale

The MEX files are compiled for fixed array sizes and a fixed set of `optim_params` fields. They must be rebuilt after you change:

- `n`, `num_preds`, `num_dims`, `h` (or `hmax` with AMPC)
- the set of fields in `optim_params` (e.g. after adding a parameter)
- the **source** of any compiled function or anything it calls (cost terms, constraints, `dynamics.m`, …)

Changing a parameter's **value**, such as a cost weight, does not require a rebuild: values are passed in at run time.

With `useCodeGen = false`, stale MEX files cause either type/size errors when the run starts, or, after a source edit, **the old code running silently**. To fix:

- run the config once with `useCodeGen = true`, or
- delete the compiled files so MATLAB falls back to the `.m` sources:

  ```bash
  rm -r MPCQP/controller_cmpc_2d/common/codegen MPCQP/controller_cmpc_2d/common/*.mex*
  ```

  (likewise for the other controllers in the table)

MEX files are platform-specific (`.mexa64` on Linux, `.mexw64` on Windows, `.mexmaca64` on Apple silicon), so each machine or cluster needs its own build. On SeaWulf, the `codegen/` folders count toward your disk quota and are safe to delete.