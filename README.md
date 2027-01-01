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
speed ~10 cm/s. Go round 2 (v30-v42) proved the four-place loop has **no forward-only
path at all** (exhaustive arc search, `feasibility_search.py`):
sofa_side is a dead-end pocket with a 37 cm feasible channel vs a
48 cm U-turn diameter, and uniform-heading departures into furniture
cap success at ~67%. On 2026-12-31 22:10 EST frank changed the rule:
**forward-only except pocket-escape reverse** -- straight reverse out
of a pocket/departure trap (sofa_side: ~82 cm to y>=145), then forward
arcs, acceptance = reverse out and arrive safely with no contact.
Go round 3 (v43-v45) implements exactly that: held-out 95/100
perturb75, 65/100 uniform; loop 17/20 full cycles.

**Go round 4 (v46-v62, frank's curve-first correction):** draw the
real drivable curve first (`curve_loop.json`, `viz_curve_loop.png`),
then walk it: departure rotate-scan in place, align to the curve
tangent, heading PID inner loop (IMU heading error -> PID ->
steering, Kp 1.6 / Ki 0.15 / Kd 0.25) tracking the curve, turn in
place on big heading error, pocket-escape reverse only for
translation traps, and stop-and-wait for unknown dynamic obstacles
(a person in the path; no recognition). Calibre change labelled:
turn-in-place heading adjustment is now allowed, so v50+ scores are
not directly comparable with v45-and-earlier. Final policy v62,
clean simulation: tuning 100/100 perturb75, 97/100 uniform;
**held-out seeds 200-299: 100/100 perturb75, 100/100 uniform**;
four-place loop **20/20 full cycles (80/80 legs, 0 collisions)**,
two cycles on fresh seeds 15/20 (legs 135/140). Person scenarios:
standing 15/20, crossing 16/20. Perturbation tests show the weakest
link is perception-model mismatch (row bias / false-free
segmentation / observation noise collapse success), while steering
bias, speed scale and IMU bias are absorbed. First-person view +
synchronised IMU rendering: `viz_firstperson.html`,
`firstperson_loop.mp4` (geometric projection, not a real camera).
See "Go round 4" in `ITERATION_LOG.md`. Simulation only; no
real-car result is claimed.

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

**Forward-only except pocket-escape reverse** (frank, 2026-12-31
22:10 EST; earlier rounds were strictly no-reverse): the camera faces
one way and the car drives forward, tightest manoeuvre a forward
full-lock arc (round 4 adds turn-in-place heading adjustment at a
place, frank 2026-12-31 23:19). The one translation exception: if
no forward arc path exists from the estimated pose (dead-end pocket /
departure trap), the policy may reverse straight out -- steer centred,
-5 cm/s, distance capped by known-map clearance behind -- then drive
forward to the target. Simulator speed clamp is +/-10 cm/s; only the
escape manoeuvre commands negative speed.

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
go run . -policy v62 -n 100 -seed0 0   -heading perturb75  # tuning
go run . -policy v62 -n 100 -seed0 200 -heading perturb75  # held-out
go run . -policy v62 -n 100 -seed0 200 -heading uniform
go run . -policy v62 -loop -trials 20 -legs 4   # four-place loop
go run . -policy v62 -person standing -trials 20  # stop-and-wait
go run . -policy v62 -person crossing -trials 20
go run . -policy v62 -n 100 -seed0 0 -heading perturb75 -steerbias 8  # perturbation
go run . -curvejson curve_loop.json            # reference curve (draw first)
go run . -policy v62 -loopjson loop_trial.json -legs 4  # actual trial + frames
python3 make_curve_viz.py        # viz_curve_loop.png
python3 make_curve_animation.py  # viz_curve_animation.html
python3 make_firstperson.py      # viz_firstperson.html + firstperson_loop.mp4
go run . -policy v17 -n 100 -seed0 200 -heading perturb75 -fov 60  # Python-equivalence check
go run . -policy v45 -loop -trials 20 -legs 4   # one four-place cycle, per-leg counts
go run . -policy v45 -loop -trials 20 -legs 8 -seed0 100   # two cycles, fresh seeds
python3 feasibility_search.py   # offline: does a forward-only loop path exist?
go test ./policy/ -run TestOracleCeiling -v   # uniform-heading ceiling
```

Go files: `policy/` (policy package for nanodo: `policy.go` map/obs,
`v17.go` Python port, `v20.go` particle-filter + planner + pocket-escape + curve/PID/dynamic v20-v62, `ceiling_test.go` oracle ceiling,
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
