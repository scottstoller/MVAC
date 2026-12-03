# Training a Neural Controller

A neural controller is a network trained to imitate CMPC (behavior cloning). The workflow has three steps:

1. **Generate data:** run CMPC many times and record every control decision.
2. **Train:** fit a network in Python that maps one agent's view of the world to the acceleration CMPC chose for it, and export it to ONNX.
3. **Run:** load the network in `Distributed.m`, where it replaces the optimizer.

For how the trained controller runs and which settings must match training, see [controllers.md](controllers.md#neural-controller).

---

## Setup

**Python:** create the conda environment from the repo root:

```bash
conda env create -f environment.yml    # creates the env "CAG-new": Python 3.9, TensorFlow/Keras 2.14, tf2onnx
conda activate CAG-new
```

**MATLAB:** running the trained model needs the Deep Learning Toolbox and its "Deep Learning Toolbox Converter for ONNX Model Format" support package.

---

## 1. Generate training data

Any CMPC run that saves its results writes the two files training needs: `<config>_train.csv`, with one row per control step, and `<config>_params.csv`. The CSV layout is described in [outputs.md](outputs.md#_traincsv).

`ConfigFiles/neural_datagen/config_cmpc_2D_datagen_1112.m` is the tuned data-generation config: 8 agents on map `g5`, 100 runs, `dt = 0.1`, `ct = 0.2`, with the parallel pool on.

```matlab
cd MPCQP
runConfig('../ConfigFiles/neural_datagen/config_cmpc_2D_datagen_1112.m')
```

Results go to `MPCQP/Results/<directory>/cmpc/`. Because the parallel pool is on, CMPC writes two identical copies of the training CSV; keep `<config>_train.csv`.

**More data, more maps.** To train on several obstacle maps, run the config once per map and concatenate the `_train.csv` files into one (all files must share the same `n`, `num_dims`, and `wo`/`wt` settings, so they have the same columns), keeping one matching `_params.csv`. The repo has a launcher that does this for maps `35`, `41`, `42`, and `g5`. It was written for the lab's Aegis machine (18 workers):

```bash
bash Aegis_Bash_Scripts/datagen_cmpc_2D_1112.sh
```

It runs each map with `MPCQP/run_datagen_1112_map.m`, then merges the results with `Aegis_Bash_Scripts/finalize_datagen_1112.py` into `MPCQP/Results/Model_Training_Data/datagen_1112_neural_<timestamp>_<pid>/`. It runs in the background and prints its PID; pass the output folder to the script again to resume after a failure.

---

## 2. Train

```bash
cd MPCQP/controller_dnn_decentralized
python attention_2d_final.py \
    --config_file_root /Results/<directory>/cmpc/<config> \
    --model_output_name <model>
```

`--config_file_root` is a path **prefix**, relative to `MPCQP/`: the script reads `<prefix>_train.csv` and `<prefix>_params.csv`.

### Arguments

| Argument | Default | Meaning |
|---|---|---|
| `--config_file_root` | — | Prefix of the training files, relative to `--root` |
| `--root` | the `MPCQP/` folder | Base folder for the prefix and for all outputs |
| `--train_csv`, `--params_csv` | from the prefix | Point at the two files explicitly instead |
| `--model_output_name` | `model_<config>_…<timestamp>` | Name for the model, scaler, and feature-list folders |
| `--nn_train_config` | built-in settings | JSON file overriding training settings; `test_config.json` sets 200 epochs |
| `--checkpoint_interval` | `100` | Save a checkpoint every N epochs |
| `--seed` | `42` | Training seed. `--split-seed`, `--augmentation-seed`, and `--geometry-sample-seed` set the other seeds |
| `--nan_mode` | `sanitize` | How missing values (dead agents, absent obstacles) are handled: `sanitize` fills them, `strict` errors |

Reusing a `--model_output_name` resumes from that model's latest checkpoint and replaces its saved model at the end. Use a new name for a new model.

### Training scripts

| Script | Model |
|---|---|
| `attention_2d_final.py` | **Attention network, 2D.** The current best 2D policy (Huber loss, AdamW) |
| `baseline_mlp_2d_final.py` | **Fully connected network, 2D.** The baseline it is compared against (MSE loss, Adam) |
| `dnn_training.py`, `dnn_training_attn.py` | Earlier general-purpose MLP and attention scripts |
| `dnn_w_attention_training_3D.py`, `dnn_training_3D*.py`, `mlp_wide_3D.py` | 3D variants |

All of them take the same main arguments. `Aegis_Bash_Scripts/attention_2d_final.sh` and `baseline_mlp_2d_final.sh` launch the two final scripts in the background on a GPU machine.

### What the training script does

1. **Builds ego-centric samples.** Each CSV row becomes one sample per agent present in that row, with that agent as the ego: its own velocity, the other agents' positions and velocities relative to it (sorted by distance), obstacle features relative to it, and the target relative to it. The label is the ego's acceleration. Rows that aren't control decisions, and the last few steps before an agent dies, are dropped.
2. **Adds geometry features** computed from these inputs. Their definition is saved with the scalers, so `generate_nn_input.m` computes the same features at run time.
3. **Splits by whole run:** 10% of the runs go to validation, so no run is split between training and validation.
4. **Augments the training set** (never validation): each run gets three random rotations plus a reflection, 8× the data in total.
5. **Fits the input and output scalers** on the training set only.
6. **Trains**, with early stopping on validation loss, then exports the model.

### Outputs

All under `MPCQP/controller_dnn_decentralized/`:

| Path | Contents |
|---|---|
| `models/<model>/model.onnx` | The model MATLAB loads (also a TensorFlow SavedModel in the same folder, and `<model>.keras`) |
| `scalers/<model>/scaler_params_<config><timestamp>.mat` | Scalers and geometry definition for MATLAB (`scaler_x_*.pkl` and `scaler_y_*.pkl` for Python) |
| `io/<model>/input_features_*.txt`, `output_labels_*.txt` | The input and output feature names, in order |

---

## 3. Run the trained controller

Point `params.model_path` at the model folder (or its `model.onnx`) and `params.scalers_filepath` at the scaler `.mat`, then run with the DMPC controller and `neural_controller = 100`. `ConfigFiles/neural_datagen/config_dnn_2D_inference.m` is set up for this:

```matlab
cd MPCQP
runConfig('../ConfigFiles/neural_datagen/config_dnn_2D_inference.m')
```

Keep `n`, the neighborhood settings (`knn = n − 1`), and `wo`/`wt` the same as in the data-generation config: they decide the length of the network's input. See [controllers.md](controllers.md#neural-controller).

---

## DAgger (Darleen)

Behavior cloning only sees states CMPC visits. **Darleen**, the lab's risk-aware DAgger pipeline in `MPCQP/Darleen/`, repeats the loop: it runs the trained network, finds states where it gets into trouble (for example, just before collisions), asks CMPC what it would have done there, adds those labeled states to the training set, and retrains. Its setup and usage are described in `MPCQP/Darleen/Darleen_orchastrator.md`.