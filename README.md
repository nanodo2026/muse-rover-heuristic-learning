# Muse Rover heuristic-learning experiment (simulation only)

Can an LLM iterate a driving policy in simulation — no training, no neural
network — until a small wheeled rover drives place-to-place at home using
only a monocular camera and an IMU? This repo is that experiment, run
2026-12-31 in response to Jiayi Weng's heuristic-learning challenge.
Simulation only: the real car was not moved, connected to, or modified.

**Go round (2026-12-31 evening, frank's final call):** simulation and
policy are now both Go -- `policy/` is the exact package intended to
run on the nanodo board, imported unchanged by `sim/`. Camera:
1/3-inch sensor, 3.6 mm lens, 64 deg FOV, 640x480 grayscale. Car
speed ~10 cm/s. Go round 2 (v30-v42) attacked the sofa_side departure and uniform
heading. Final policy v39: tuning 88/63, held-out seeds 200-299
**90/100 perturb75, 64/100 uniform**, fresh seeds 300-399 84/57 --
no clear gain over v29 (92/65 held-out) beyond noise, because the
remaining failures are mostly geometrically impossible departures:
an oracle check puts the uniform-heading ceiling at ~67% (places hug
furniture; many headings point into it with no forward-only escape),
and an exhaustive arc-primitive search (`feasibility_search.py`)
finds **no forward-only path for the four-place loop at all** --
sofa_side is a dead-end pocket with a 37 cm feasible channel vs a
48 cm U-turn diameter. Reversing straight out ~82 cm then arcing
forward does work, but reversing is against the current rules and
is not implemented; that decision is frank's. See "Go round 2" in
`ITERATION_LOG.md`.

## Input constraint (the point)

The policy's only inputs are:

1. **Simulated monocular RGB observation** — a geometric projection, not a
   rendered image: target marker bearing + apparent size (when unoccluded
   and inside the 60 deg FOV), and for 61 image columns, where each
   obstacle's base edge sits in the image (row fraction). Perfect
   segmentation is assumed; texture, lighting and glass are not modelled.
2. **IMU yaw rate** — with gaussian noise and a drifting bias. No absolute
   heading.

No depth of any kind: no depth camera, no learned depth model, and no
geometric pseudo-depth as an input concept. Decisions use image bearings,
apparent size and its change, obstacle position/extent in the image, and
the IMU. The policy never sees ground-truth pose or global coordinates;
ground truth is used only to step physics and judge collision/success.
There is no neural network, training, or learned weight anywhere.

## Task

Home room as already mapped (317 x 350 cm; furniture and named places from
`rover-cloud-plan/planner.js`): door (20,175), long_table_side (64,306),
sofa_side (211,63), wall_side (262,136). Start at a random named place,
drive to another named place (visual marker there), stop within 10 cm,
without touching furniture (centre clearance >= 28 cm = car radius).
Vehicle: full-lock turn radius 24 cm, steering PWM centre 150
(>150 left, <150 right, on-car calibration). Door starts are shifted
12 cm into the room (the place is inside the car radius from the wall).

**Forward only** (frank, 2026-12-31): the camera faces one way, so there
is no reversing concept. Speed is clamped to >= 0 in the simulator; the
policy only drives forward and steers. The kinematic model is
bicycle-like, so turn-in-place is not supported either -- the tightest
manoeuvre is a forward full-lock arc.

Visualisations (`viz_trajectories.png`, `viz_animation.html`) put the
sofa at bottom-left, the way frank looks at his lab (display layer
only; simulation coordinates unchanged). Figure labels are in Chinese;
everything else in this repo is English.

Heading protocols, reported separately:
`uniform` = start heading uniform 360 deg;
`perturb75` = heading toward goal place +/- 75 deg perturbation.

## Run it

```bash
python3 evaluate.py --n 100 --seed0 0   --heading perturb75   # tuning seeds
python3 evaluate.py --n 100 --seed0 200 --heading perturb75   # held-out
python3 evaluate.py --n 100 --seed0 200 --heading uniform
python3 eval_variant.py policy_v17.py 200 100  # any policy_vN, both protocols
python3 make_viz.py   # viz_trajectories.png + viz_animation.html
```

Go round:

```bash
go run . -policy v39 -n 100 -seed0 0   -heading perturb75  # tuning
go run . -policy v39 -n 100 -seed0 200 -heading perturb75  # held-out
go run . -policy v39 -n 100 -seed0 200 -heading uniform
go run . -policy v17 -n 100 -seed0 200 -heading perturb75 -fov 60  # Python-equivalence check
go run . -policy v39 -loop -trials 20 -legs 8   # door->sofa->wall->long_table loop
python3 feasibility_search.py   # offline: does a forward-only loop path exist?
go test ./policy/ -run TestOracleCeiling -v   # uniform-heading ceiling
```

Go files: `policy/` (policy package for nanodo: `policy.go` map/obs,
`v17.go` Python port, `v20.go` particle-filter + planner v20-v42, `ceiling_test.go` oracle ceiling,
`hybrid.go` hybrid A*), `sim/sim.go` (simulator/evaluator),
`main.go` (CLI), `go.mod`.

Files: `sim.py` (scene, simulated camera/IMU, evaluator), `policy.py`
(final v17), `policy_v1.py` … `policy_v18.py` (every iteration, as run),
`evaluate.py`, `eval_variant.py`, `make_viz.py`, `results/*.json`,
`ITERATION_LOG.md`.

## Results (honest)

18 policy iterations, each evaluated on 100 random seeds; see
`ITERATION_LOG.md` for what changed and why, including regressions
(v3 0%, v5 1%, v10, v16) and the ablations that identified the harmful
parts. The last nine iterations (v10-v18) are forward-only: departure
scan arcs, IMU-bounded scan sweep, scan-direction split by episode type.

Final policy v17, held-out seeds 200-299:
**46/100 success (perturb75), 33/100 (uniform)**, all failures collisions,
0 timeouts. (v9 held-out on seeds 100-199 was 39/26.) That is still far
from the challenge bar (>=90% over 10 real-robot trials) and no real-car
result is claimed. The loop works; the policy does not, yet. Failures
concentrate on departures/arrivals at places next to furniture
(wall_side->sofa_side, sofa_side->door, long_table_side->door near 0),
with a 60 deg FOV, no side/rear sensing, and no reversing.

## What the real-car stage still needs

- **Localisation source**: this policy has none beyond target bearing.
  The real rover's options are visual landmarks / AprilTags against the
  known home map, or accepting place-to-place visual servoing only where
  the marker stays visible. This is the single biggest gap.
- **Real perception**: replace simulated columns with actual monocular
  obstacle/target detection from RGB (classical CV, no learned depth
  model, to stay inside the no-NN audit), and measure its error/latency.
- **Actuator reality**: steering/throttle mapping, turn-in-place drift,
  IMU bias on the actual board; re-tune speeds against measured motion.
- **10-trial protocol**: random start place + random heading perturbation
  (define the perturbation range before running), independent trials,
  success = arrive within 10 cm with no contact, video + logs published,
  zero-shot sim2real reported separately from any real-car iteration.
- **Safety**: a human beside the car, e-stop, and a speed cap for all
  real trials; glass and chair legs are invisible to this sensing model.
