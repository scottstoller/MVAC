# Predators

Predators are attacker agents that try to reach and collide with the mission agents. They have their own controller, separate from the mission agents' controller, and are usually faster than the mission agents. This page covers how to enable them, predator modes, sensing, and how mission agents respond to them.

---

## Turning predators on

```matlab
params.predator = 1;                                 % predators on
params.num_preds = 1;                                % how many
params.n = 9;                                        % TOTAL agents: 8 mission agents + 1 predator
params.pred_mode = 1;                                % strategy (next section)
params.pFactor = 1.1;                                % predator speed/acceleration relative to mission agents
params.predator_initial_position = 'Halfway, Center'; % See table below
```

- **Predators count toward `n`.** They are the last `num_preds` agents in every state array (indices `n − num_preds + 1 … n`), so there are `n − num_preds` mission agents.
- **`pFactor`** scales the predator's acceleration and speed limits relative to the mission agents (`amax_hori × pFactor`, `vmax_hori × pFactor`, …).
- **`predator_initial_position`** sets where predators start, relative to the first target:

  | Value | Start position |
  |---|---|
  | `'Halfway, Center'` | Halfway to the target |
  | `'Quarter Way, Center'` | A quarter of the way to the target |
  | `'Halfway, Side'` | Halfway to the target, shifted along y by a quarter of the target's y |
  | `[x, y]` or `[x, y, z]` | Explicit coordinates (array length must equal `num_dims`) |

  Each predator gets a random offset of up to ±`num_preds` in each coordinate, and starts at rest.

`config_cmpc_2D_pred.m` and `config_cmpc_3D_pred.m` are the starter configs with a predator.

---

## Predator modes

`params.pred_mode` selects the strategy. Mode 0 is a hand-written rule; modes 1–3 are MPC controllers that differ only in what the predator is trying to reach.

| `pred_mode` | Name | Type | Goal |
|---|---|---|---|
| `0` | Centroid seeking | Rule-based | Head straight for the centroid of the alive mission agents |
| `1` | Agent seeking | MPC | Chase the nearest mission agent (default) |
| `2` | Target guarding | MPC | Chase the mission agents closest to reaching their final target |
| `3` | Centroid seeking | MPC | Minimize distance to the centroid of the alive mission agents |

All modes are implemented in `MPCQP/controller_predator/controller_predator.m`.

### Mode 0: rule-based

No optimization. Each control step, each predator:

1. accelerates toward the centroid of the alive mission agents,
2. switches to wall-following when an obstacle is close, sliding along the obstacle boundary with an outward bias to get around corners,
3. adds a repulsion term from the other predators,
4. clips the result to `amax`.

The final clip uses the mission agents' `amax`, not `amax × pFactor`, so `pFactor` doesn't raise a mode-0 predator's acceleration limit.

### Modes 1–3: MPC

All predators are planned by **one `fmincon` problem**, which optimizes `num_preds × num_dims × h` accelerations jointly. The cost is in `common/cmpc_pred_cost_sum.m`, the constraints in `common/pred_constraints.m`, and both are compiled to MEX like the mission-agent controllers (`common/create_mex.m`).

- **Prediction:** predators move through the full plant model. Mission agents are assumed to keep their **current velocity** over the horizon.
- **Cost terms** (`cmpc_pred_fitness.m`):

  | Weight | Term |
  |---|---|
  | `pred_wt` | The mode's seeking cost (distance to the chosen agent, target-guarding agents, or centroid) |
  | `pred_wtz` | Vertical part of the seeking cost (modes 1–2, 3D). Set via `pred_wtz_factor × pred_wt` |
  | `pred_wo` | Obstacle avoidance |
  | `pred_ws` | Separation between predators (only with 2+ predators) |
  | `wg` | Ground avoidance (3D; shared with the mission agents) |
  | `pred_lambda` | Acceleration penalty |

- **Constraints:** speed and acceleration limits, predator–predator separation, and obstacle constraints.
- **Acceleration bounds:** `amax_hori × pFactor` horizontally. In 3D, vertical acceleration is bounded by `thrust_vert_min` (or −1) below and `amax_vert × pFactor` above.
- **Coupled objectives** (`pred_coupled_objectives = 1`): while any predator is within `dSafeObstacle × pred_coupling_distance_factor` of an obstacle, `pred_wt` is multiplied by `pred_coupling_reduction_factor`, so obstacle avoidance wins near walls.
- **Re-planning on a kill:** in `centralized.m`, the warm start is rebuilt from scratch whenever a mission agent dies, so the predator doesn't keep accelerating toward the eliminated agent.

### Mode 1 extras: interception, kill reward, target lock

These only apply to agent seeking (`pred_mode = 1`):

- **Interception** (`pred_attack_threshold`, in meters; `0` turns it off). Once the nearest agent is within this horizontal distance, the predator aims at the agent's **predicted** position instead of its current one: `agent position + agent velocity × time to intercept`, where time to intercept is distance divided by closing speed, capped at 2 s. Interception is skipped while the predator is within `pred_obstacle_threshold` of an obstacle.
- **Kill reward** (`pred_wkill`, default `0`). During interception, within `dSafePredator × pred_kill_distance_factor` of the agent, the cost rewards a high relative velocity, encouraging a hard impact.
- **Target lock** (`pred_use_target_lock`, `centralized.m` only). Instead of always chasing whichever agent is nearest, each predator commits to an agent chosen by the lowest estimated time to reach it. It switches only after holding the lock for `pred_target_lock_dwell` control steps, and only if another agent is better by more than `pred_target_lock_eta_margin × ct`. If the locked agent dies, it picks a new one immediately.

### Mode 2: target guarding

Alive mission agents are ranked by distance to their final target (the last waypoint of their group). Predator `j` chases the `j`-th closest agent, wrapping around if there are more predators than agents. The cost uses `log(1 + d²)` rather than plain distance.

---

## Multiple predators

- **MPC modes:** every predator senses the flock separately, but the MPC solve uses the average of the predators' sensed states and plans all predators together. `pred_ws` keeps them apart.
- **Mode 0:** each predator is handled separately, with repulsion between predators.
- **Mode 2:** predators are assigned to different agents, as described above.

---

## Predator sensing

By default predators sense every mission agent exactly (`perfect_sensing_predator = 1`).

With `perfect_sensing_predator = 0`, mission agents farther than `predator_agent_sensing_radius` are sensed with a distance-scaled error:

- For each predator–agent pair, a factor is drawn once per run, uniformly from `pred_uncertainty_factor_mean ± pred_uncertainty_factor_spread / 2`, with a random sign.
- The sensed position (and velocity) is the true value plus `factor × distance` in every coordinate, so the error grows with distance.
- Agents inside the radius are sensed exactly. Dead agents are not sensed.

---
