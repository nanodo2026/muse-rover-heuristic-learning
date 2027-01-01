# Iteration log — heuristic learning, monocular + IMU, no depth

Method: an LLM (Muse) writes a policy, runs it in simulation on 100 random
seeds, reads the failure list, changes the code, re-runs. No neural network,
no training, no learned weights, no depth camera, no learned depth model,
and no geometric pseudo-depth as an input concept. The policy decides from
image bearings, apparent size and its change, obstacle position/extent in
the image, and the IMU yaw rate only. It never sees ground-truth pose.

Scene/task (final, per frank 2026-12-31): frank's home room as already
mapped (317 x 350 cm, furniture rectangles and named places from
`../rover-cloud-plan/planner.js`): door (20,175), long_table_side (64,306),
sofa_side (211,63), wall_side (262,136). Start at a random named place,
drive to another named place (visual marker there), tolerance 10 cm,
collision = centre clearance < 28 cm (car radius). Door starts shifted
12 cm into the room (the place is 20 cm from the wall, inside the car
radius) — approximation, noted in sim.py.

Two heading protocols are reported separately, never mixed:
- `uniform`: start heading uniform over 360 deg (hardest).
- `perturb75`: start heading = direction to goal place +/- 75 deg
  (frank's wording: random heading *perturbation*).

Earlier discarded attempts (not counted): a global-pose policy in the same
room (54% -> 66% over two rounds) and an office scene were both dropped
when frank fixed the input constraint to monocular + IMU and the scene to
the home map. Their numbers are not comparable and are not claimed.

## v1 — visual servo only (18% uniform)
Steer proportionally to target bearing at constant speed; rotate to search
when the target is not visible; obstacle columns ignored.
Result: **18/100 success, 82 collisions** (uniform, seeds 0-99).
Failures: places sit next to furniture (sofa_side is exactly 28 cm from
the round table), so a random heading often points straight at furniture;
servoing at the target also drives through whatever is in between.

## v2 — image-space obstacle avoidance (27% uniform)
Obstacle "mass" per image side (how low obstacle bases sit in the image,
centre-weighted) offsets the desired bearing away from the heavier side;
speed scaled by centre obstacle row and by target apparent size.
Result: **27/100, 73 collisions**. Better, still mostly grazing collisions
(min clearance 27.x cm, just inside the radius).

## v3 — gap steering + reverse-arc escape + target memory (0% — regression)
Desired bearing = centre of widest free angular gap; reverse full-lock
escape when an obstacle fills the centre; IMU heading integration to
remember the last target bearing.
Result: **0/100, 68 collisions, 32 timeouts**. The free-column threshold
(row 0.78) marks every obstacle closer than ~2.2 m as blocking, so in a
3.2 m room almost nothing counted as free and gap steering thrashed.
Reversing is blind (no rear camera) and the escape fired constantly.

## v4 — v3 with corrected thresholds (1% — still bad)
Free row 0.93, escape only when the obstacle base is pinned to the image
bottom, 45 deg escape turn.
Result: **1/100, 78 collisions, 21 timeouts**. Gap steering itself was the
problem: the gap centre sits near the FOV edge and the car chases it in
circles.

## v5 — v2 base + strict escape + memory + stronger avoidance (1%)
Result: **1/100, 60 collisions, 39 timeouts**. Ablations (50 seeds):
v2 alone 26%, v5 2%, v5 minus escape 12%, v5 minus memory 2%.
Conclusion: the reverse escape is the main poison (obstacle base at the
image bottom is normal in a small room — anything closer than ~92 cm —
not imminent contact), and target memory / stronger gain also hurt.

## v6 — v2 with slower pace + steering smoothing (25% uniform, 39% perturb75)
Base speed 28 -> 17 cm/s, tighter caps near obstacles, avoidance gain
14 -> 18, low-pass steering. Escape and memory dropped.
Result: **25/100 uniform, 39/100 perturb75** (seeds 0-99).

## v7 — v6 + straight-backtrack escape with cooldown (22% uniform, 33% perturb75)
Reverse straight back along the path just travelled (known free) instead
of a blind reverse arc, strict trigger, 5 s cooldown.
Result: worse than v6 on both protocols. Escape dropped for good:
in this room, reversing costs more collisions than it saves.

## v8 — v6 + arrival commit + nearer obstacle focus (28% uniform, 34% perturb75)
Fade avoidance out as target apparent size grows (goal places sit next to
furniture; avoidance was pushing the car off the goal), obstacle mass
threshold row 0.62 -> 0.80.
Result: mixed — uniform up, perturb75 down.

## v9 — v8 with mass threshold reverted to 0.62 (final)
Ablation showed the 0.80 threshold caused the perturb75 drop; arrival
commit kept (neutral). Seeds 0-99: **25/100 uniform, 39/100 perturb75**.
Held-out seeds 100-199 (never used for tuning):
**39/100 perturb75, 26/100 uniform**, all failures collisions, 0 timeouts.
Mean successful run ~26 s, ~224 cm path.

## What the failures say (honest summary)
- Success is route-dependent: door->wall and long_table->sofa mostly work;
  routes *to* sofa_side from wall_side (0/11 held-out) and *to* door from
  sofa/long_table (0/16) almost never do. Goal places next to furniture
  plus a 60 deg FOV and no side/rear sensing make the final approach and
  the departure the hard parts, not the middle of the room.
- 39% (perturb75) is far from the challenge's >=90% over 10 real trials.
  This experiment shows the loop works and where it breaks; it does not
  show a policy ready for the real car. The biggest missing pieces are
  localisation (known map + visual landmarks / AprilTags, which the real
  rover already experiments with) and wider sensing — both outside the
  current "monocular bearing + IMU only" input constraint as simulated.
- Simulation is optimistic: perfect obstacle segmentation per image
  column, no texture/lighting/glass, exact kinematic model. Real RGB
  will be worse. No real-car claim is made.

## Forward-only round (frank, 2026-12-31 17:01 EST)

New rule: "no reversing concept -- the camera faces one way." Speed is
clamped to >= 0 in sim.py; the policy may only drive forward and steer.
The kinematic model is bicycle-like, so turn-in-place is not supported;
the tightest manoeuvre is a forward full-lock arc (24 cm radius).
Display: visualisations now put the sofa at bottom-left (display layer
only, frank 17:02 EST); simulation coordinates unchanged.

## v10 — departure/search scan arc + centre-break (38% perturb75, 15% uniform — regression)
Target not visible -> full-lock forward arc toward the freer side at
7 cm/s; obstacle pinned dead ahead -> hard steer to freer side.
Uniform dropped 25 -> 15 and door->sofa 9/12 -> 0/12: the scan also
fired on brief mid-route occlusions and threw the car off.

## v11 — scan restricted to departure / >2.5 s target loss (38% / 18%)
Brief occlusions keep the v9 gentle sweep. Still door->sofa 0/12.

## v12 — v11 minus centre-break (43% / 18%)
The centre-break fired repeatedly on the sofa_side approach, where the
round table legitimately fills the frame centre. Removing it: perturb75
up to 43, but door->sofa still 0/12 -- the freer-side departure scan at
the door turns away from sofa_side.

## v13 — scan direction fixed left (35% / 27%)
door->sofa back to 6/12 and uniform up, perturb75 down. Scan direction
is a real tradeoff, not a free win.

## v14 — v12 + IMU-bounded scan sweep (45% / 20%)
Freer-side initial scan, IMU yaw integration during the scan episode,
flip scan direction after ~80 deg without seeing the target.

## v15 — v14 + arrival precision (45% / 20%, no change)
Much slower final approach by apparent size, faster steering response
when close. Counts identical: failures are path geometry (grazing
corners), not final-approach speed.

## v16 — candidate-bearing scoring (34% / 17% — regression, discarded)
Local heading choice by candidate score (bearing deviation + obstacle
base row). Worse than mass-offset avoidance; dropped.

## v17 — scan direction split by episode type (51% / 23%) — final
Departure scan (target never seen) toward the freer side; long-loss
scan (seen before, lost >2.5 s) fixed left, where mid-route losses are
occlusions and the v9 left sweep worked. door->sofa back to 9/12,
perturb75 51/100 on tuning seeds 0-99.

## v18 — v17 with scan crawl 7 -> 9 cm/s (51% / 23%, no change)
Scan speed does not matter; v17 kept (slower scan, safer near furniture).

## Final held-out (v17, seeds 200-299, never used for tuning)
**46/100 success perturb75, 33/100 uniform**, all failures collisions,
0 timeouts. (v9 held-out on seeds 100-199 was 39/26; different seed
batch, so compare with care.) Still far from the challenge bar
(>=90% over 10 real trials). Remaining failure concentration:
wall_side->sofa_side 0/7, sofa_side->door 0/7, long_table_side->door
0/5 (perturb75 held-out) -- arrivals/departures at furniture-hugging
places with a 60 deg FOV and no side/rear sensing, forward-only.

## Go round (frank, 2026-12-31 evening): all Go, same code on nanodo

frank finalised: simulation and policy both in Go, one policy codebase
that later runs on the nanodo board (no Python->Go translation step).
Camera: 1/3-inch sensor + 3.6 mm lens, FOV 64 deg, 640x480 grayscale
(downsampled to columns). Car speed ~10 cm/s (frank: slow helps vision
react); simulator clamps speed to 10, leg timeout 150 s. Loop route:
door -> sofa -> wall -> long table -> door, chained legs, one policy
instance (localisation carries over). Layout unchanged: 317x350,
sofa bottom-left in display, L-shaped long table at top, wall side
right-middle (viz_sofa-bottom-left-1709.png).

Protocol correction, stated openly: door (20,175) is 20 cm from the
wall and sofa_side (211,63) is exactly 28 cm from the round table.
With a 28 cm car radius, arriving/departing there forward-only was a
collision by construction (Python round: those routes ~0% for every
policy). Go round shifts those two places to the nearest feasible
centre point -- door (32,175), sofa_side (203,63) -- tolerance still
10 cm. Numbers below are therefore not directly comparable to the
Python round on those routes.

### v19 -- Python v17 ported to Go (equivalence check)
policy/v17.go is a line-equivalent port; sim/sim.go mirrors sim.py.
At 60 deg FOV, held-out seeds 200-299: 55% perturb75 / 32% uniform
(Python v17: 46/33; different RNG stream, so statistical comparison
only -- same ballpark, same failure routes). At 64 deg FOV, 10 cm/s:
60/34 on the same seeds before the place correction.

### v20 -- particle-filter localisation + A* (38% / 26%, regression)
Known lab map (frank accepted environment-specific mapping), particle
filter over pose from camera columns + target marker, A* grid path,
pure pursuit, v17 fallback until localised. Global-uniform particles
collapsed onto a wrong mode within seconds; confident wrong pose is
worse than no pose.

### v21 -- named-place start prior (72% / 54% tuning)
80% of particles at the four named places (heading unknown), 20%
uniform; wider observation sigma, stronger roughening.

### v22 -- always-on safety overrides (5% perturb75, discarded)
Column-emergency + arc-clearance overrides fired constantly in a 3 m
room -- obstacle base at image bottom is normal here, the same lesson
as v5/v6. Overrides fought the planner's arcs.

### v23 -- particle injection 2% (81% / 59% tuning)
Uniform particle injection on resample: wrong-mode recovery without
fighting the planner. Biggest single win of the Go round.

### v24 -- injection 4% (83% tuning); v25 -- tighter sigma (76%, dropped)
### v26 -- injection 10% (86% tuning)
### v27 -- v24 + departure guard (85% / 63%); v28 -- v26 + guard (86% / 62%)
Departure guard: while unlocalised, obstacle pinned at image bottom
centre -> crawl, steer full toward freer side.

### v29 -- hybrid A* + arc guard + loop staging (84% / 62% tuning)
Hybrid A* over (x, y, heading) with forward arc primitives at the
24 cm turn radius; arc guard only on imminent contact (<29.5 cm
predicted clearance); trimmed particle spread (injected particles no
longer defeat the localisation gate); loop staging waypoints and
retargeting with localisation carry-over.

## Go final held-out (v29, seeds 200-299, never used for tuning)
**92/100 success perturb75, 65/100 uniform**, all failures collisions,
0 timeouts, 64 deg FOV, 10 cm/s. Tuning seeds 0-99 were 84/62, so the
held-out batch is not obviously harder; treat 92 as one batch of 100,
not a guarantee. Uniform-heading departures from furniture-hugging
places remain the weak spot (sofa_side->wall_side 1/4 held-out).

## Loop route result (honest failure)
Chained loop door->sofa->wall->long_table->door: leg 0 (door->sofa)
succeeds 20/20, leg 1 (sofa->wall) fails 20/20. Geometry: sofa_side
sits in a pocket between sofa, round table and north wall; arriving
heading north/east, no forward 24 cm arc escapes with 28 cm clearance
(the channel is 93 cm wide; a U-turn needs 48 cm arc diameter plus
radius margins on both sides), and the east/north corridors are too
narrow to thread reliably at this clearance. Options not yet tried:
approach sofa_side southbound via the east corridor with tighter
tracking, smaller effective car radius if the real car allows it, or
accepting a turn-in-place manoeuvre (real rover can, this model
cannot). The place-to-place protocol above does not have this problem
because each leg starts fresh at a place.

## Go round 2 (2026-12-31 evening): sofa-pocket departure + uniform heading

frank: keep iterating to 2027-01-03, rules unchanged (monocular
grayscale + IMU, 64 deg FOV, no depth, no NN, no reversing, forward
arcs only, 24 cm min radius, 10 cm/s, loop door->sofa->wall->long
table). frank mentioned the sofa pocket may need reversing out then
arcing; that is NOT implemented -- the no-reverse rule stands until
frank changes it. This round first asked whether the loop is
geometrically possible at all, then iterated the policy v30-v42.
Tuning seeds 0-99 unless stated. Baseline v29 reproduced: 84/62
(perturb75/uniform), loop leg0 door->sofa 20/20, leg1 sofa->wall 0/20.

### Feasibility: the loop has no forward-only path (evidence)

`feasibility_search.py` is an offline A* over (x, y, heading, stage)
with forward arc primitives (curvature <= 1/24 cm, 4 cm primitives,
3 cm / 7.5 deg discretisation, centre clearance checked every 2 cm).
It uses ground-truth geometry on purpose: does any path exist?

- Joint loop door->sofa->wall->long->door, clearance margin 28.05 cm:
  **no path** (search exhausted, ~184k nodes). Same at margin 26 and
  24; a path appears only at margin 20 (effective car radius ~20 cm).
  Even sofa tolerance 25 cm (instead of 10) does not help, and the
  reverse-order loop also has no path.
- Why: sofa_side sits in a dead-end pocket (sofa west x<=146, round
  table east x>=239, north wall), open only to the south. Feasible
  centre channel x 174..211 = 37 cm wide. Entering heading north/east,
  exiting south needs a heading reversal; a forward U-turn needs
  48 cm diameter. Departure from sofa_side works only if already
  heading >= ~60 deg (south-east/south: heading 60 and 90 have paths,
  45/30/0/-45/-90 do not), and that heading cannot be reached inside
  the pocket forward-only. East-corridor southbound approach does not
  exist either: the round table blocks the north-east corner, there
  is no corridor north/east of it. Arrival-heading control, staging
  points and tighter tracking cannot fix a missing path.
- frank's reverse-out idea, quantified: reversing straight south out
  of the pocket to y>=145 (about 82 cm from sofa_side) and then
  driving forward DOES have a path to wall_side; reversing only to
  y=113 or 130 does not (still trapped heading north). Options for
  frank to decide: (a) allow one reverse-out manoeuvre at sofa_side,
  (b) allow turn-in-place there (real rover can, this model cannot),
  (c) move sofa_side south out of the pocket, (d) accept the loop
  stops at sofa_side. Policy unchanged until frank picks.

### Uniform-heading ceiling is ~67%, not 90%

Oracle check (`policy/ceiling_test.go`): for each start place and
heading in 15 deg steps, does hybrid A* find any forward-only path to
another place? Feasible headings: door 17/24, sofa_side 10/24,
wall_side 19/24, long_table_side 18/24 -- average 64/96 = 67%.
The other headings point into the wall/furniture the place hugs
(door heading west has 4 cm before the collision boundary; sofa
heading east 8 cm; long_table heading south arcs into the south
wall): no policy can depart forward-only. Uniform success 63-65%
is already near that ceiling. A >=90% protocol must define feasible
initial conditions (e.g. perturb75, or random place + heading drawn
from feasible departures), or allow reversing/turn-in-place.

### v30 -- stop-to-localise (85/63)
Most collisions were in the first 1-4 s, before the particle filter
localised, while the v17 fallback servoed blind from a
furniture-hugging place. The camera works at rest: hold still up to
3 s (min 1 s) until the filter is tight, then plan the departure.
+1/+1 over v29.

### v31 -- safe crawl fallback (85/63, no change)
While unlocalised after the pause, crawl 3 cm/s toward the freer
image side instead of servoing at the target. Rarely triggered.

### v32 -- tighter tracking (84/63, discarded)
Replan 0.6 s, lookahead 24/14, faster steer, slower near furniture.
Mixed: one route gained, door->long lost. Not kept.

### v33 -- loop staging fix (85/63; loop still leg1 0/20)
The v29 wall_side stages (205,38)->(275,38)->(275,125) route through
the round table -- there is no north-east corridor. Stages dropped;
planner works directly. Loop unchanged, as feasibility predicts.

### v34 -- lower planner margin (85/63, neutral); v35 -- speed cap
6.5 cm/s (83/63, discarded)

### v36 -- 600 particles (88/63); v37 -- longer/tighter pause (86/63)
Finer heading/pose resolution at departure helps perturb75.

### v38 -- dominant-mode estimate (85/61 alone)
The weighted-mean pose of a multimodal filter is a point in the
middle of the room no particle believes in (debug: est=(138,178),
headSpread >80 deg for 14 s, car at wall_side). Estimate from the
dominant particle cluster and gate on its mass. Alone: perturb75
same, uniform -2 (confident wrong mode sometimes). Kept only in
combination below.

### v39 -- v36+v37+v38 combined (88/63 tuning) -- final this round
Held-out seeds 200-299: **90/100 perturb75, 64/100 uniform**
(v29 same seeds: 92/65). Fresh seeds 300-399, never used before:
**84/100 perturb75, 57/100 uniform**. Across the three batches
perturb75 averages 87; v29 averaged 88 over its two batches. Honest
read: no clear improvement over v29 beyond noise; the remaining
failures are mostly geometrically impossible departures (above),
not policy mistakes. Loop v39: leg0 door->sofa 20/20, leg1
sofa->wall 0/20, later legs never reached in-loop (place-to-place
wall->long and long->door are 8/8 and 6/6 on tuning perturb75).

### v40 -- v39 + lower margin (88/62, discarded)

### v41 -- v39 + IMU yaw-rate PF motion model (87/63, discarded)
The PF motion model used commanded steer; the gyro measures actual
turn. In simulation commanded steer is exact, so IMU bias only adds
error here (-1 perturb75). Worth retesting on the real car, where
drift/slip make commanded steer the fiction.

### v42 -- v39 + all 61 columns in PF weighting (88/62, discarded)
Sharper observation model, 3x compute, no gain.

## Round-2 conclusion

Final policy v39. The loop still stops at sofa_side, now with
evidence that no forward-only policy can do otherwise under the
current rules/geometry (37 cm channel vs 48 cm U-turn). Uniform
heading is at its ~67% geometric ceiling. Next step is frank's
call on the sofa pocket (reverse-out ~82 cm / turn-in-place / move
the place), then real-car perception and drift, which simulation
still assumes away (perfect segmentation, exact kinematics).

## Go round 3 (2026-12-31 22:10 EST): pocket-escape reverse allowed

frank's decision, after round 2's evidence: reversing straight out is
allowed for the pocket/departure-trap class of situation -- sofa_side
reverse ~82 cm to y>=145, then forward arc -- with the acceptance
criterion "reverse out, then drive safely to the target, no furniture
contact". Everything else unchanged: monocular grayscale + IMU, 64 deg
FOV, no depth, no NN, forward arcs (24 cm min radius), 10 cm/s,
four-place loop door->sofa->wall->long table. Public wording updated
honestly: this is no longer "no reverse"; it is forward-only except
pocket-escape reverse. (The X post still says "no reverse"; updating
it waits for frank's go-ahead.)

### v43 -- pocket-escape reverse (tuning 92/69; loop leg1 fixed)
Trigger, deliberately narrow: planner-localised, goal >25 cm away, and
hybrid A* finds no forward arc path from the estimated pose.
Manoeuvre: straight reverse, steer centred, -5 cm/s, chunks up to
45 cm (sofa pocket: one chunk straight to y>=145), re-checking for a
forward path after each chunk; distance capped by known-map clearance
behind the estimated pose (rear is blind); max 6 chunks per leg.
Simulator speed clamp is now +/-10 cm/s; only this manoeuvre commands
negative speed. Tuning seeds 0-99: **92/100 perturb75, 69/100
uniform** (v39: 88/63; uniform passes the ~67% forward-only ceiling).
Loop (20 trials, 4 legs): leg0 door->sofa 18/20, **leg1 sofa->wall
18/18** (was 0/20), leg2 wall->long 18/18, leg3 long->door 2/18 --
the door goal's staging waypoint blocked the escape trigger, so the
departure trap at long_table_side never escaped. Full loop 2/20.

### v44 -- escape trigger widened (91/69 tuning; loop 16/20)
Escape may trigger with stages pending; while unlocalised with a
dominant particle mode, check once a second for a forward path and
escape instead of safe-crawling forward; arc guard with neither arc
clear tries escape before crawling. Loop: 16/20 full cycle, legs
70/74, 4 collisions (leg0 18/20, leg1 18/18, leg2 18/18, leg3 16/18).

### v45 -- stricter stop-to-localise (92/70 tuning) -- final this round
Remaining collisions were departures on a confident wrong particle
mode. Pause up to 8 s, exit only at spread<6 cm / heading spread
<10 deg / mode mass>0.75. Loop seeds 0-19, 4 legs: **17/20 full
cycle, legs 68/71, 3 collisions** (leg0 door->sofa 17/20, leg1
sofa->wall 17/17, leg2 17/17, leg3 17/17). Loop fresh seeds 100-119,
8 legs (two cycles): **16/20 complete both cycles, legs 139/143,
4 collisions** (sofa->wall 20/20 and 16/16 in the two cycles;
remaining collisions are door/long_table departures, not the pocket).
Held-out seeds 200-299, never used for tuning: **95/100 perturb75
(5 collisions), 65/100 uniform (35 collisions)**, 0 timeouts.
Honest read: pocket-escape reverse fixes the loop (sofa->wall went
0/20 -> 17/17 and 20/20, reverse out + safe arrival, no contact on
that leg) and lifts perturb75 (90 -> 95 held-out). Uniform heading
barely moves on held-out (64 -> 65; tuning 70 was seed noise):
uniform failures are mostly wrong-mode localisation at departure,
not missing manoeuvres. Simulation still assumes perfect obstacle
segmentation and exact kinematics; no real-car result is claimed.

## Go round 4 (2026-12-31 23:10 EST - 2027-01-01, v46-v62): curve-first, heading PID, dynamic obstacle, first-person view

Frank's corrections this round: (1) draw the real drivable curve
first, then walk it repeatedly -- at a place, turn in place / large
arc to align, heading tangent to the trajectory, no furniture
penetration; sofa_side reverses out, then a large forward arc.
(2) Add a heading PID inner loop (IMU heading error -> PID ->
steering); the outer loop tracks the planned curve / target bearing.
v45 had particle-filter localisation + hybrid A* + pure-pursuit
proportional steering, no PID. (3) If a person enters the path, stop
and wait, then resume automatically; no NN, no person recognition --
a suddenly appearing unknown obstacle is the stop signal.
(4) Render the camera first-person view + synchronised IMU
parameters, because arrival is judged from that view.

Calibre change, labelled: scores from v50 on allow turn-in-place
heading adjustment (departure rotate-scan + align to curve tangent +
big-error turn-in-place). They are NOT directly comparable with
v45-and-earlier forward-arc-only scores. Forward-only except
pocket-escape reverse still holds for translation.

### v46-v49: localisation tweaks (tuning seeds 0-99, perturb75)
- v45 baseline reproduced: 92/100 perturb75, 70/100 uniform.
  Remaining failures: wrong-mode localisation at furniture-adjacent
  departures (saturated base rows look alike between named places).
- v46 sharper PF (sigma 0.03, injection 4%): 89/100. Discarded.
- v47 wider sigma 0.08: 89/100. Discarded.
- v48 robust capped per-column loss: 92/100. Kept (shape helps
  under imperfect segmentation / dynamic occlusion).
- v49 place-prior particle injection (injected particles at the
  four named places): 93/100.

### v50-v51: curve-first + rotate-scan + heading PID
- Reference curve: hybrid A* arc primitives rolled out to dense
  poses (x, y, heading), heading tangent everywhere
  (`curve_loop.json`, `viz_curve_loop.png`; sofa bottom-left, L-shaped
  long table at top, wall_side right-middle, black/white/red).
  Sofa arrival heading south into the pocket, dashed reverse-out
  north, then forward arc to wall_side.
- Policy: departure rotate-scan in place (25 deg/s) until confident
  (mode mass > 0.85, spread < 8 cm, heading spread < 12 deg) after
  >= 60 deg, or full 360 deg; plan one reference curve per leg,
  replan on > 32 cm deviation / escape / dynamic wait; align in
  place to curve tangent; heading PID outer loop: lookahead ~30 cm
  (20 near furniture), desired = tangent - atan(0.04 * cross-track),
  final marker servo < 35 cm; PID Kp 1.6, Ki 0.15, Kd 0.25
  (derivative from IMU yaw rate), integral clamped +-1.5.
- v50 tuning: perturb75 100/100, uniform 93/100, mean |heading
  err| 14.1 / 15.7 deg. Previously failing seeds 15/16/18 all pass.
- v51 = v50 + dynamic-obstacle stop-and-wait (unknown obstacle:
  >= 4 centre columns much closer than known-map prediction).
  Clean perturb75 still 100/100 (no false stops).

### v52-v58: regressions, ablation, loop bug
- v52 scan >= 180 deg + firmer PID (2.2/0.2/0.35) + planner cost
  change + sofa arrival-heading constraint: 94/100, heading err
  25.1 deg. Discarded.
- v53/v54 ablation: identical failures seed-for-seed; culprit was
  the sofa arrival-heading constraint in the driving policy (kept
  only in the reference-curve figure). Scan-180 alone also hurt
  (95/100): longer scan drifts the filter. Reverted.
- v55 planner clearance margin 33 cm (fallback 29.5): loop still
  13/20, leg long_table->door 13/18.
- v56 turn-in-place when heading error > 0.7 rad instead of driving
  the arc: loop 14/20, legs 74/80, all remaining collisions leg3.
- v57 align-to-goal before escape: loop 10/20. Discarded.
- v58 BUG FIX: reference curve was not cleared when a staging
  waypoint was reached, so the car kept tracking the curve to the
  old stage point and looped into the west wall. Loop 20/20 full
  cycles, legs 80/80, 0 collisions. Two cycles (fresh seeds
  100-119, 8 legs): 16/20, legs 144/148, 4 collisions.
- Planner parameters refactored from package globals to explicit
  params (parallel evaluation race removed).

### v59-v62: person stop-and-wait hardening
Person model (simulator ground truth only): 15 cm radius circle,
contact < 43 cm centre distance. Standing: appears at route
midpoint at t = 4-12 s, stands 15-25 s, walks away perpendicular
25-40 cm/s. Crossing: walks perpendicular through midpoint from
95 cm to one side, 25-40 cm/s, start t = 4-12 s. Person occludes
target marker and obstacle columns. No recognition anywhere.
- v58: standing 6/20, crossing 14/20. (v50 no-dyn standing 4/20.)
- v59 stop-and-wait also during scan/align + wider detection
  (+-24 deg, row >= 0.75): standing 9/20, crossing 13/20.
- v60 row-difference threshold 0.05 (was 0.10): standing 11/20,
  crossing 13/20; clean perturb75 still 100/100.
- v61 stop-and-wait during departure scan: no change (11/20, 13/20).
- v62 crawl 4 cm/s when something is close dead ahead, giving
  detection time to fire: standing 15/20 (4 collisions, 1 timeout,
  avg wait 13.9 s, avg person-min 73 cm), crossing 16/20
  (1 collision, 3 timeouts, avg wait 2.4 s, avg person-min 79 cm).
  Honest read: stop-and-wait works when detection fires; a person
  standing in front of a wall/table whose predicted row is already
  high is still the hard case. Not yet real-car grade.

### v62 final scores (clean simulation)
- Tuning seeds 0-99: perturb75 100/100, uniform 97/100
  (3 collisions, all sofa_side departures), heading err 9.1/8.8 deg.
- Held-out seeds 200-299: perturb75 100/100, uniform 100/100,
  0 collisions, 0 timeouts, heading err 9.0/8.6 deg.
- Four-place loop: 20/20 full cycles (80/80 legs, 0 collisions);
  two cycles fresh seeds: 15/20 (legs 135/140, 5 collisions).
- PID before/after: v45 no PID (pure pursuit); v50 PID heading err
  14.1 deg; v62 9.1 deg tuning perturb75 (big-error turn-in-place
  and close-ahead crawl included).

### Perturbation robustness (v62, tuning perturb75, n=100 each)
Simulator-only degradations; policy is not told the values.
No real-car conclusion is claimed.
- Observation noise x3: 0/100 (100 timeouts -- dynamic-obstacle
  false waits / filter never settles).
- Base-row bias +0.05: 10/100 (18 collisions, 72 timeouts).
- Column dropout 20%: 99/100.
- False-free segmentation 20%: 0/100 (9 collisions, 91 timeouts).
- Steering bias +8 PWM: 100/100; -8 PWM: 96/100.
- Speed scale 0.8: 100/100. IMU bias x5: 100/100.
- Combined (noise x2, row bias 0.03, dropout 10%, false-free 10%,
  steer bias +5, speed 0.9, IMU bias x3): 0/100 (90 timeouts).
- Weakest link is perception-model mismatch (row bias, false-free
  segmentation, observation noise), not steering/IMU/speed: the
  heading PID + scan localisation absorb actuation drift, but the
  particle filter and dynamic-obstacle detector assume the
  simulated base-row model. Real grayscale segmentation calibration
  is the Jan 2-3 real-car work.

### First-person view + IMU synchronisation
`make_firstperson.py` renders, from the exact observation the
policy received (61 base-row columns, target bearing/size, 64 deg
FOV): plan view with reference curve and car heading, first-person
grayscale view (furniture silhouette above base edge, red target
marker, stop-and-wait banner), and synchronised IMU readout
(true/estimated/desired heading, IMU yaw rate, PID error, steering
PWM, speed). Outputs `viz_firstperson.html` (playable, scrub bar)
and `firstperson_loop.mp4`. This is geometric-projection rendering,
NOT a real camera image. `viz_curve_animation.html` plays the
actual trajectory along the reference curve, heading tangent.
