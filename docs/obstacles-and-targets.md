# Obstacles and Targets

Every run takes place in an environment made of rectangular obstacles (`params.rectFile`) and one or more targets the mission agents fly to (`params.target_loc`). 

---

## Obstacles

### Obstacle files

An obstacle map is a plain-text `rectangles.txt` file. The first number is the obstacle count, followed by 7 numbers per obstacle:

```
2
10.0   20.0   25.0    6.0   4.0   50.0   30.0
40.0   15.0   25.0    3.0   8.0   50.0    0.0
```

| Field | Meaning |
|---|---|
| `cx`, `cy`, `cz` | Center coords of the obstacle |
| `w` | Width: extent along the obstacle's x-axis |
| `l` | Length: extent along the obstacle's local y-axis |
| `h` | Height (3D) |
| `theta` | Rotation about the vertical axis, in degrees, counterclockwise |

In 2D, `cz` and `h` are ignored. In 3D, each obstacle is a box spanning `cz ± h/2`, so an obstacle resting on the ground has `cz = h/2`.

**Legacy 2D format.** Files with 5 numbers per obstacle (`cx cy w l theta`) are still read. In 3D, these obstacles get `cz = 50` and `h = 100`, i.e. a box from the ground up to 100 m.


### Choosing a map

```matlab
params.rectFile = 'obstacles/g5/rectangles.txt';   % relative to the repo root
```

Obstacle maps live in `obstacles/<id>/rectangles.txt`. `g5` is the map most configs use; `33`, `3`, `1`, and `69` also appear. To look at a map before running it:

```matlab
obstacleVisualizer('g5', 2)    % map id, or a full path to rectangles.txt
obstacleVisualizer(33, 3)      % 3D view
```

**Running without obstacles:** point `rectFile` at a file that contains just `0`. Leaving `rectFile` empty doesn't work: any value that doesn't end in `.txt` triggers random generation (next section). Setting `wo = 0` only removes the avoidance cost; the obstacles are still there physically.

### How agents avoid obstacles

Obstacles affect the agents in two ways: a soft cost inside the optimizer, and hard physics in the simulation.

- **Obstacle cost** (`wo`): a penalty based on the distance `d` from an agent to each obstacle's surface. The penalty is very large inside a safety zone and decays as `1/(d − zone)²` beyond it. The details differ by controller:

  | | CMPC (and decentralized, per group) | DMPC |
  |---|---|---|
  | Agents penalized | Every alive mission agent | The ego agent only |
  | Safety zone | `2.5 × dSafeObstacle` | `dSafeObstacle` |
  | Beyond `obstacleCutoffDistance` | Constant penalty | No cutoff |
  | Normalization | Averaged over agents and obstacles | Summed over sensed obstacles, divided by the total number of obstacles |

  With limited obstacle sensing (below), DMPC also subtracts a constant for each sensed obstacle, so the penalty is close to zero when an obstacle is at the edge of the sensing radius.
- **Constraint-based avoidance** (`constraint_based_obst_avoidance = 1`): adds obstacle clearance as hard constraints in the optimizer, instead of relying on the cost alone.
- **`dSafeObstacle`** is the agent radius. Distances are measured from the agent's center to the nearest point on the obstacle, so contact happens at `d = dSafeObstacle`.
- **Physics:** with `obstacle_boundary_constraint = true`, the dynamics remove the velocity component pointing into an obstacle, so agents slide along obstacle surfaces instead of passing through. Whether an impact kills an agent is set by the `impactVelocityThreshold*` and `survivalProb*Obstacle` parameters.
- **Predators** use their own obstacle weight, `pred_wo`, and cutoff, `predObstacleCutoffDistance`.

### Limited obstacle sensing

By default, the optimizer considers every obstacle on the map. With `limited_obstacle_sensing = 1`, it only considers obstacles within `obstacle_sensing_radius` of the agent:

- **DMPC:** each agent senses from its own position.
- **CMPC:** the whole flock uses the obstacles within the radius of **agent 1 only**. Obstacles near other agents are ignored if agent 1 can't sense them.

---

## Targets

### `target_loc` layout

`params.target_loc` is an array of size **`num_dims × waypoints`**:

```matlab
% One target (2D)
params.target_loc = [50; 50];

% Three waypoints, visited in order (3D)
params.target_loc = [100 200 300;    % x
                      50 150 200;    % y
                      30  30  50];   % z
```

- **Rows** must match `num_dims`. Changing `num_dims` means changing `target_loc` too. A 2-row target in a 3D CMPC config is padded with z = 0, but a 3-row target in a 2D config is an error.
- **Columns** are waypoints, visited left to right. The last column is the final target.

**Starting positions.** Agent 1 always starts at the origin. The other mission agents are placed at random, uniformly in [`minP`, `maxP`] in each coordinate, at least `2 × dSafeAgent` apart. `minP` and `maxP` are absolute coordinates, not an offset and a size, so if you raise `minP`, raise `maxP` by the same amount to keep the box the same size. Agent 1 stays at the origin either way. `config_common.m` uses `minP = 0` and `maxP = 1.5 × n`, so the starting box grows with the flock. The starter configs use smaller boxes (`maxP = 0.7 × n` in `config_cmpc_2D.m`, `maxP = n` in `config_cmpc_3D.m`). Place targets well outside this box.

### Reaching a target

An agent has reached its current waypoint when it is within `target_reached_threshold` units of it (3D distance in 3D).

When an agent reaches a waypoint that isn't the last one, the next waypoint becomes active:

| Controller | Who advances |
|---|---|
| CMPC, `waypoint_advance_per_agent = 0` (default) | The whole flock, as soon as any one agent arrives |
| CMPC, `waypoint_advance_per_agent = 1` | Each agent individually |
| DMPC, decentralized | Each agent individually |

The final waypoint stays active for the rest of the run. The simulation does not stop when agents arrive; it always runs `totalTimeSteps` steps, unless `end_sim_when_all_reach_first_waypoint = 1`, which ends the run once every alive mission agent has cleared the first waypoint.

### Target cost

The target-seeking term depends on the controller:

- **CMPC (and decentralized, per group):** the mean distance from each alive mission agent to its current waypoint, split into two parts:
  - **`wt`** weights the horizontal (xy) distance.
  - **`wtz`** weights the vertical distance in 3D. It is set as `wtz_factor × wt`; the default `wtz_factor = 0` means agents get no vertical pull toward the target.

  With enhanced predator avoidance on (CMPC only), agents close to a predator are left out of this average.
- **DMPC:** the distance from the ego agent to its own current waypoint (the full 2D or 3D distance), weighted by `wt`. `wtz` is not used.

### Random targets

With `random_target_selection = 1`, each run replaces `target_loc` with a single random target, each coordinate uniform in [`min_target_P`, `max_target_P`].

### Path planning

With `enablePathPlanning = 1` (CMPC only), a planner inserts intermediate waypoints around the obstacles between the start and each target. The user's original targets are kept in `params.originalTargets`.