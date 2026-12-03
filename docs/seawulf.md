# Running on SeaWulf

SeaWulf is Stony Brook's HPC cluster. Large jobs (many runs, weight tuning, controller statistics) run there as SLURM batch jobs. This page covers getting set up, submitting a job, the repo's ready-made job scripts, and managing storage. For SeaWulf itself (accounts, Duo, queues), see the [RCI SeaWulf docs](https://rci.stonybrook.edu/HPC/docs).

---

## Logging in

You need a SeaWulf account under a faculty member's project, and Duo two-factor authentication.

```bash
ssh <netid>@milan.seawulf.stonybrook.edu
```

Use the **milan** login nodes. The older `login.seawulf.stonybrook.edu` nodes and the 28-core queues were retired in November 2026. Login nodes are for editing files and submitting jobs; run anything heavy as a job.

---

## One-time setup

```bash
cd ~
git clone <repo-url> controller-attacker-games
module load matlab/2023a          # the version the repo's scripts use
```

For neural-network training, create the Python environment once:

```bash
module load anaconda/3
conda env create -f ~/controller-attacker-games/environment.yml
```

If a job script fails with errors mentioning `^M` (Windows line endings), convert it with `module load dos2unix; dos2unix <script>.sh`.

---

## Queues

The repo's scripts use the 40-core Skylake queues, requesting a whole node (`--ntasks-per-node=40`) so the parallel pool can use all 40 cores.

| Queue | Max time | Use for |
|---|---|---|
| `debug-40core` | 1 hour | Quick tests |
| `short-40core` | 4 hours | Most jobs |
| `medium-40core` | 12 hours | Longer runs |
| `long-40core` | 48 hours | Tuning and large batches |
| `short-40core-shared`, `long-40core-shared` | 4 / 24 hours | A few cores instead of a whole node |

The full list, including the 96-core AMD queues, is on the [SeaWulf queues page](https://rci.stonybrook.edu/HPC/faqs/seawulf-queues).

---

## Running a config as a job

Use a `_seawulf` config, or set these in your own: `useParallelPool = true`, `immediatePlotting = 0`, and `runs` ideally a multiple of the number of workers, so no worker sits idle (the `_seawulf` configs use 28 or 40). A minimal job script, submitted from the repo root:

```bash
#!/bin/bash
#SBATCH --job-name=cag_cmpc
#SBATCH --output=cag_%j.txt
#SBATCH -p short-40core
#SBATCH --nodes=1
#SBATCH --ntasks-per-node=40
#SBATCH --time=4:00:00

module load matlab/2023a
cd "$SLURM_SUBMIT_DIR"
./run_isolated_matlab.sh \
    "cd('MPCQP'); runConfig('../ConfigFiles/config_cmpc_2D_seawulf.m');" \
    "cag_${SLURM_JOB_ID}.log" \
    "MPCQP/Results/MPC_Tune_2D/cmpc/*"
```

```bash
sbatch my_job.sh            # submit; prints the job ID
squeue -u $USER             # your queued and running jobs
scancel <jobid>             # cancel a job
tail -f cag_<jobid>.log     # follow the MATLAB log
```

### Isolated runs (`run_isolated_matlab.sh`)

Several jobs running from the same checkout can interfere: they compile the same MEX files, share MATLAB's parallel-pool settings, and overwrite each other's results. `run_isolated_matlab.sh` avoids this by giving each job its own copy of the repo:

```
./run_isolated_matlab.sh "<MATLAB command>" "<log file>" [output patterns...]
```

1. Copies the repo to `$SCRATCH/<user>_cag_<jobid>` (or `/gpfs/scratch/<user>/…`), leaving out `.git`, `MPCQP/Results`, `MPCQP/controller_dnn_decentralized`, and media, `.mat`, and model files.
2. Runs the command with `matlab -batch` from the root of the copy, with `MPCQP/`, `AutoTuner/`, `performance_measures/`, and `m-scripts/` on the path.
3. When MATLAB exits, or the job is cancelled, copies the log and any files matching the **output patterns** back into the repo, then deletes the copy. Patterns are paths relative to the repo root; `**` matches recursively.

Results not matched by a pattern are deleted with the copy. The copy also has no `.mat`, `.onnx`, or `controller_dnn_decentralized/` files, so **neural-controller runs can't be isolated** this way.

If a job is killed hard (out of time or memory), the copy can be left behind. `./cleanup_isolated_workspaces.sh` lists leftover copies, and `--delete` removes them (add `--keep-running` to skip jobs that are still running).

---

## Ready-made job scripts

| Scripts | What they run |
|---|---|
| `matlab_test_cmpc_*.sh`, `matlab_test_decentralized_*.sh` (repo root) | `test_controller` statistics for one config, e.g. `matlab_test_cmpc_2d_pred_seawulf.sh`: 15 calls × 40 runs with fixed seeds. All share `matlab_test_cmpc_common.sh` |
| `AutoTuner/batch/*.sh` | Weight tuners (CMA-ES, `surrogateopt`, …), one script per setup |
| `MPCQP/Darleen/slurm/` | DAgger (Darleen) jobs. These are written for the lab's NVWulf GPU cluster; see `MPCQP/Darleen/Darleen_orchastrator.md` |

They are submitted from the repo root:

```bash
sbatch matlab_test_cmpc_2d_pred_seawulf.sh
sbatch AutoTuner/batch/cmaes_2d.sh
```

Most of them take an email address as an argument for job notifications, but this doesn't work: SLURM ignores `#SBATCH` lines that come after the first command in the script. To get emails, add `#SBATCH --mail-type=END,FAIL` and `#SBATCH --mail-user=<you>@stonybrook.edu` to the header.

---

## Storage

Your home directory (`/gpfs/home/<netid>`) is limited to 20 GB, and results, videos, and compiled code fill it quickly. Keep an eye on:

- `MPCQP/Results/`: move finished results off the cluster, or to scratch
- `codegen/` folders under each controller's `common/` folder: safe to delete; they are rebuilt when needed (see [configuration.md](configuration.md#code-generation))
- leftover isolated copies (`cleanup_isolated_workspaces.sh`)

Large temporary files belong in scratch (`/gpfs/scratch/<netid>`).

### Getting results back

From your own computer:

```bash
rsync -avz <netid>@milan.seawulf.stonybrook.edu:~/controller-attacker-games/MPCQP/Results/MPC_Tune_2D/ ./Results/
```