package policy

import (
	"fmt"
	"math"
	"os"
)

// V20: known-map localisation + path planning.
//
// The v17 failures concentrate where a bearing-only servo cannot know
// where it is. frank accepted an environment-specific map (changing rooms
// means re-mapping), so v20 uses the known lab map with classical
// localisation -- still monocular grayscale + IMU only, no depth, no NN:
//
//   - Particle filter over pose (x, y, heading). Motion model from the
//     policy's own commanded steer/speed with process noise (real-car
//     slip/drift margin). Observation model predicts the camera columns
//     (obstacle base row per column) and target marker bearing/size from
//     each pose hypothesis by raycasting the known map, and weights by
//     agreement with the actual observation. The policy never sees
//     ground truth; hypotheses are its own.
//   - A* on a 4 cm grid with clearance margin, pure-pursuit following,
//     forward-only arcs (24 cm min radius), speed <= 10 cm/s (frank).
//   - Until the filter localises (particle spread small), fall back to
//     the v17 visual servo at crawl speed.
type particle struct{ x, y, phi, w float64 }

type V20 struct {
	placePrior           bool
	sigma                float64
	roughen              float64
	safety               bool
	inject               bool
	injectEvery          int
	departGuard          bool
	arcGuard             bool
	pauseLocalise        bool
	safeCrawl            bool
	tightTrack           bool
	fixStages            bool
	lowMargin            bool
	speedCap             float64
	pauseLong            bool
	modeEst              bool
	modeMass             float64
	imuMotion            bool
	allColumns           bool
	pocketEscape         bool
	colStep              int
	departProbe          bool
	dynStop              bool
	robustLoss           bool
	placeInject          bool
	dynWait              bool
	dynClearT            float64
	dynHits              int
	probed               bool
	curvePID             bool
	curve                [][3]float64
	curveIdx             int
	scannedLeg           bool
	scanDeg              float64
	aligned              bool
	pidInt               float64
	headErrSum           float64
	lastHeadErrDeg       float64
	lastDesiredDeg       float64
	lastEstPhiDeg        float64
	headErrN             int
	pidKp, pidKi, pidKd  float64
	scanMinDeg           float64
	sofaArriveSouth      bool
	alignBigErr          bool
	alignGoalFirst       bool
	triedAlignGoal       bool
	curveStage           int
	curveStageFix        bool
	dynEarly             bool
	dynDiff              float64
	dynScan              bool
	closeSlow            bool
	escapeWide           bool
	pauseStrict          bool
	escaping             bool
	escapeRemain         float64
	escapeCount          int
	loopMode             bool
	stages               [][2]float64
	stageIdx             int
	goal                 Place
	fallback             *V17
	parts                []particle
	rngState             uint64
	spare                *float64
	lastSteer, lastSpeed float64
	started              bool
	path                 [][2]float64
	pathIdx              int
	lastPlan             float64
	steer                float64
}

const nParticles = 300

func NewV20(goalName string) *V20 { return newPF(goalName, false, 0.03, 1.2) }

// NewV21: v20 + named-place start prior (80% of particles at the four
// places, heading unknown; 20% uniform), wider observation sigma and
// stronger roughening. v20's global-uniform filter collapsed onto a
// wrong mode within seconds (38% perturb75, worse than v17).
func NewV21(goalName string) *V21 { return &V21{newPF(goalName, true, 0.05, 2.0)} }

type V21 struct{ *V20 }

// NewV22: v21 + safety layer. Before executing a planner command, roll
// the commanded arc forward 1.5 s from the estimated pose; if predicted
// clearance drops under 30 cm (+ spread margin), steer toward the freer
// side and crawl. Column emergency (obstacle base pinned at image
// bottom centre) overrides even when localised. Stricter localisation
// gate for full speed; 2% uniform particle injection on resample so a
// wrong-mode collapse can recover.
func NewV22(goalName string) *V22 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.safety = true
	p.injectEvery = 50
	return &V22{p}
}

type V22 struct{ *V20 }

// NewV23: v21 + particle injection only. v22's safety overrides fired
// constantly in a 3 m room (obstacle base at image bottom is normal,
// as v5/v6 already taught) and destroyed the planner's arcs: 5%
// perturb75, discarded. Injection alone keeps wrong-mode recovery
// without fighting the planner.
func NewV23(goalName string) *V23 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.inject = true
	p.injectEvery = 50
	return &V23{p}
}

type V23 struct{ *V20 }

// NewV24: v23 with 4% injection (every 25th particle).
func NewV24(goalName string) *V24 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.inject = true
	p.injectEvery = 25
	return &V24{p}
}

type V24 struct{ *V20 }

// NewV25: v23 with tighter observation sigma 0.035.
func NewV25(goalName string) *V25 {
	p := newPF(goalName, true, 0.035, 2.0)
	p.inject = true
	p.injectEvery = 50
	return &V25{p}
}

type V25 struct{ *V20 }

// NewV26: v24 with 10% injection (every 10th particle).
func NewV26(goalName string) *V26 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.inject = true
	p.injectEvery = 10
	return &V26{p}
}

type V26 struct{ *V20 }

// NewV27: v24 + departure guard. While unlocalised, if an obstacle base
// is pinned at the image bottom centre (something <~35 cm dead ahead,
// the sofa_side/door departure trap), crawl and steer full toward the
// freer side instead of servoing into it. Guard only while unlocalised,
// unlike v22's always-on override.
func NewV27(goalName string) *V27 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.inject = true
	p.injectEvery = 25
	p.departGuard = true
	return &V27{p}
}

type V27 struct{ *V20 }

// NewV28: v26 (10% injection) + v27 departure guard.
func NewV28(goalName string) *V28 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.inject = true
	p.injectEvery = 10
	p.departGuard = true
	return &V28{p}
}

type V28 struct{ *V20 }

// NewV29: v28 + arc guard. Roll the commanded arc 2 s from the
// estimated pose; only if predicted clearance drops below 29.5 cm
// (imminent contact, not v22's hair trigger) try the opposite
// full-lock arc and take it if it is clearly safer. This is the
// kinodynamic bit pure pursuit lacks: departing sofa_side heading NE,
// the planner's right arc clips the round table, the left arc is open.
func NewV29(goalName string) *V29 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.inject = true
	p.injectEvery = 10
	p.departGuard = true
	p.arcGuard = true
	return &V29{p}
}

type V29 struct{ *V20 }

// NewV30: v29 + stop-to-localise. Failure analysis (tuning seeds):
// most collisions happen in the first 1-4 s, before the particle
// filter localises, while the v17 fallback servos/scans blind from a
// furniture-hugging place (door heading west, sofa heading east,
// wall heading north-east). The camera works at rest, so stop first:
// hold still up to 3 s (min 1 s) until the filter is tight, then let
// the planner choose the departure arc from a known pose. Speed 0 is
// forward-only legal; no reversing is introduced.
func NewV30(goalName string) *V30 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.inject = true
	p.injectEvery = 10
	p.departGuard = true
	p.arcGuard = true
	p.pauseLocalise = true
	return &V30{p}
}

type V30 struct{ *V20 }

// NewV31: v30 + safe crawl instead of v17 fallback while unlocalised.
// If the filter is still not planner-ready after the pause, do not
// servo at the target: crawl at 3 cm/s on a full-lock arc toward the
// freer image side (or straight if the centre is clear), which both
// avoids driving into the nearest furniture and gives motion parallax
// for the filter.
func NewV31(goalName string) *V31 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.inject = true
	p.injectEvery = 10
	p.departGuard = true
	p.arcGuard = true
	p.pauseLocalise = true
	p.safeCrawl = true
	return &V31{p}
}

type V31 struct{ *V20 }

// NewV32: v31 + tighter path tracking. Replan every 0.6 s instead of
// 2 s, pure-pursuit lookahead 24/14 cm instead of 38/20, faster steer
// response, slower (4 cm/s) when estimated clearance < 42 cm. The
// hybrid planner's arcs are only as good as the tracking that follows
// them past furniture corners.
func NewV32(goalName string) *V32 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.inject = true
	p.injectEvery = 10
	p.departGuard = true
	p.arcGuard = true
	p.pauseLocalise = true
	p.safeCrawl = true
	p.tightTrack = true
	return &V32{p}
}

type V32 struct{ *V20 }

func base31(goalName string) *V20 {
	p := newPF(goalName, true, 0.05, 2.0)
	p.inject = true
	p.injectEvery = 10
	p.departGuard = true
	p.arcGuard = true
	p.pauseLocalise = true
	p.safeCrawl = true
	return p
}

// NewV33: v31 + loop staging fix. The v29 wall_side stages
// (205,38)->(275,38)->(275,125) route through the round table
// (239..317, 0..83): there is no north-east corridor. The sofa pocket
// is a dead end open only to the south. v33 drops wall/long stages
// and lets the hybrid planner work directly.
func NewV33(goalName string) *V33 {
	p := base31(goalName)
	p.fixStages = true
	return &V33{p}
}

type V33 struct{ *V20 }

// NewV34: v33 + lower planner clearance margin (hybrid 29.5 -> 28.6,
// arc guard 29.5 -> 28.8). Departure arcs from furniture-hugging
// places often only exist with 28-29.5 cm clearance; demanding 29.5
// makes the planner give up and the grid fallback cut corners.
func NewV34(goalName string) *V34 {
	p := base31(goalName)
	p.fixStages = true
	p.lowMargin = true
	return &V34{p}
}

type V34 struct{ *V20 }

// NewV35: v33 + speed cap 6.5 cm/s (policy may drive slower than the
// car's ~10 cm/s; more observations per cm, less tracking overshoot).
func NewV35(goalName string) *V35 {
	p := base31(goalName)
	p.fixStages = true
	p.speedCap = 6.5
	return &V35{p}
}

type V35 struct{ *V20 }

// NewV36: v33 + 600 particles (finer heading/pose resolution at the
// departure pause).
func NewV36(goalName string) *V36 {
	p := newPFN(goalName, true, 0.05, 2.0, 600)
	p.inject = true
	p.injectEvery = 10
	p.departGuard = true
	p.arcGuard = true
	p.pauseLocalise = true
	p.safeCrawl = true
	p.fixStages = true
	return &V36{p}
}

type V36 struct{ *V20 }

// NewV37: v33 + longer/tighter stop-to-localise (up to 5 s, exit when
// spread < 8 cm and heading spread < 15 deg after 1 s).
func NewV37(goalName string) *V37 {
	p := base31(goalName)
	p.fixStages = true
	p.pauseLong = true
	return &V37{p}
}

type V37 struct{ *V20 }

// NewV38: v33 + dominant-mode pose estimate (see update). The mean
// estimate is meaningless while the filter is multimodal, which is
// exactly the departure situation in the uniform protocol.
func NewV38(goalName string) *V38 {
	p := base31(goalName)
	p.fixStages = true
	p.modeEst = true
	return &V38{p}
}

type V38 struct{ *V20 }

// NewV39: v38 + 600 particles + longer/tighter pause (combine the
// three changes that each helped perturb75: v36, v37, v38).
func NewV39(goalName string) *V39 {
	p := newPFN(goalName, true, 0.05, 2.0, 600)
	p.inject = true
	p.injectEvery = 10
	p.departGuard = true
	p.arcGuard = true
	p.pauseLocalise = true
	p.safeCrawl = true
	p.fixStages = true
	p.modeEst = true
	p.pauseLong = true
	return &V39{p}
}

type V39 struct{ *V20 }

// NewV40: v39 + lower planner margin (v34 was neutral alone).
func NewV40(goalName string) *V40 {
	p := NewV39(goalName).V20
	p.lowMargin = true
	return &V40{p}
}

type V40 struct{ *V20 }

// NewV41: v39 + IMU yaw-rate motion model in the particle filter.
func NewV41(goalName string) *V41 {
	p := NewV39(goalName).V20
	p.imuMotion = true
	return &V41{p}
}

type V41 struct{ *V20 }

// NewV42: v39 + all 61 columns in the observation weighting
// (was every 3rd), sharper localisation at 3x compute.
func NewV42(goalName string) *V42 {
	p := NewV39(goalName).V20
	p.allColumns = true
	return &V42{p}
}

type V42 struct{ *V20 }

// NewV43: v39 + pocket-escape reverse (frank, 2026-12-31 22:10 EST).
// Round 2 proved the four-place loop has NO forward-only path:
// sofa_side is a dead-end pocket (37 cm feasible channel vs 48 cm
// U-turn diameter), and uniform-heading departures into furniture are
// likewise impossible forward-only (~67% ceiling). frank's call:
// reversing straight out is allowed for this one class of situation --
// trapped in a pocket / departure trap with no forward path -- then
// forward arcs as before. Public wording updated accordingly:
// forward-only except pocket-escape reverse (no longer "no reverse").
//
// Trigger, deliberately narrow: localised enough for the planner, goal
// not near, and hybrid A* finds no forward arc path from the estimated
// pose. Manoeuvre: straight reverse (steer centred, -5 cm/s) in chunks
// of up to 45 cm (sofa pocket: straight to y>=145, ~82 cm, per the
// feasibility search), re-checking for a forward path after each chunk.
// Reverse distance is capped by known-map clearance behind the
// estimated pose -- the rear is blind, so never reverse toward a wall
// the map says is close. Max 6 escape chunks per leg.
func NewV43(goalName string) *V43 {
	p := NewV39(goalName).V20
	p.pocketEscape = true
	return &V43{p}
}

type V43 struct{ *V20 }

// NewV44: v43 + escape trigger widened where v43 still collided.
// v43 loop: leg1 sofa->wall 18/18 (escape works), but leg3
// long_table->door 2/18 -- the door goal has a staging waypoint and
// v43 only escaped when stages were done, so the departure trap at
// long_table_side never triggered escape. Also uniform departures
// heading into furniture collided before the planner gate opened
// (safe-crawl forward while unlocalised), and arc-guard crawls could
// still creep into a wall when neither arc was clear. v44: escape may
// trigger with stages pending; while unlocalised with a dominant mode,
// check for a forward path once a second and escape instead of
// crawling; arc guard with no clear arc tries escape before crawling.
func NewV44(goalName string) *V44 {
	p := NewV43(goalName).V20
	p.escapeWide = true
	return &V44{p}
}

type V44 struct{ *V20 }

// NewV45: v44 + stricter stop-to-localise. Remaining v44 loop
// collisions are departure collisions at door/long_table where the
// filter left the pause on a confident wrong mode and the planner
// arced into the wall the estimate did not believe in. v45 holds the
// pause up to 8 s, exits only at spread<6 / heading spread<10 /
// mode mass>0.75.
func NewV45(goalName string) *V45 {
	p := NewV44(goalName).V20
	p.pauseStrict = true
	return &V45{p}
}

type V45 struct{ *V20 }

// NewV46: v45 + sharper particle filter. Round-4 failure analysis
// (tuning seeds): remaining collisions are confident wrong-mode
// departures -- e.g. seed18 at door heading 148 deg, filter settled
// on wall_side heading -35 deg (spread 6, headSpread 16) and drove
// west into the wall 4 cm after the pause; seed16 at sofa_side
// heading east, filter cycled through long_table/wall modes. At rest
// the saturated base rows are ambiguous between places; v45's
// sigma 0.05 / every-3rd-column / 10% injection is too blunt to
// separate them. v46: sigma 0.03, every 2nd column, injection 4%.
func NewV46(goalName string) *V46 {
	p := newPFN(goalName, true, 0.03, 2.0, 600)
	p.inject = true
	p.injectEvery = 25
	p.departGuard = true
	p.arcGuard = true
	p.pauseLocalise = true
	p.safeCrawl = true
	p.fixStages = true
	p.modeEst = true
	p.pauseLong = true
	p.pocketEscape = true
	p.escapeWide = true
	p.pauseStrict = true
	p.colStep = 2
	return &V46{p}
}

type V46 struct{ *V20 }

// NewV47: v45 with wider observation sigma 0.08 (v46 sharpening
// collapsed onto wrong modes faster: 89/100 tuning perturb75 vs
// v45 92, discarded). Tempering the likelihood keeps competing
// place modes alive until motion disambiguates them.
func NewV47(goalName string) *V47 {
	p := NewV45(goalName).V20
	p.sigma = 0.08
	return &V47{p}
}

type V47 struct{ *V20 }

// NewV48: v45 + robust (capped) per-column loss. One saturated /
// mismatched column should not be able to kill the true mode;
// also the right shape for imperfect real segmentation.
func NewV48(goalName string) *V48 {
	p := NewV45(goalName).V20
	p.robustLoss = true
	return &V48{p}
}

type V48 struct{ *V20 }

// NewV49: v45 + place-prior particle injection (legs start at
// named places, so recovery particles belong there).
func NewV49(goalName string) *V49 {
	p := NewV45(goalName).V20
	p.placeInject = true
	return &V49{p}
}

type V49 struct{ *V20 }

// NewV50: curve-first + heading PID (frank 2026-12-31 23:19/23:20).
// frank's correction: draw the real drivable curve first, then walk
// it repeatedly; at a place adjust heading in place, align to the
// curve, then drive; heading tangent to the trajectory. And: is
// there PID? v45 had none -- particle-filter localisation + hybrid
// A* + pure-pursuit proportional steering. v50 adds:
//   - departure scan: rotate in place (25 deg/s) until the filter is
//     confident or a full turn is done. At-rest observations are
//     ambiguous between places (wrong-mode departures were the
//     remaining collisions); a rotating camera disambiguates, and
//     rotation at a named place cannot hit furniture (centre
//     clearance >= 32 cm there). IMU + PF track the rotation.
//   - one reference curve per leg (dense arc-primitive poses,
//     tangent heading), planned once from the localised pose;
//     replan only on >30 cm deviation, escape, or dynamic wait.
//   - align in place to the curve tangent before driving.
//   - heading PID inner loop: outer loop sets desired heading from
//     curve tangent + cross-track correction; PID on heading error
//     (derivative from IMU yaw rate) drives steering. This is the
//     same inner loop the real car needs (IMU heading PID).
//
// Calibre change vs v45: turn-in-place is now allowed at places
// (frank's call); earlier scores are pre-curve/pre-turn-in-place.
func NewV50(goalName string) *V50 {
	p := NewV49(goalName).V20 // v45 + place-prior injection (93/100 tuning)
	p.robustLoss = true
	p.curvePID = true
	p.pidKp, p.pidKi, p.pidKd = 1.6, 0.15, 0.25
	return &V50{p}
}

type V50 struct{ *V20 }

// NewV51: v50 + dynamic-obstacle stop-and-wait (frank 2026-12-31
// 23:11: if a person comes in while driving, wait until they leave,
// then continue to the target). No person recognition: compare
// observed centre columns against the known-map prediction from the
// estimated pose; several columns suddenly much closer than the map
// says = unknown obstacle on the path -> stop, hold, resume when
// the view matches the map again for 1 s. Do not swerve into
// furniture, do not reverse into the blind rear.
func NewV51(goalName string) *V51 {
	p := NewV50(goalName).V20
	p.dynStop = true
	return &V51{p}
}

type V51 struct{ *V20 }

// NewV52: v51 + scan at least 180 deg before departing on
// confidence (v50 uniform failures were early confident-wrong
// exits after ~60 deg of scan) + firmer PID (Kp 2.2, Ki 0.2,
// Kd 0.35; v50 mean |heading err| was 14.1 deg perturb75).
func NewV52(goalName string) *V52 {
	p := NewV51(goalName).V20
	p.sofaArriveSouth = true
	p.scanMinDeg = 180
	p.pidKp, p.pidKi, p.pidKd = 2.2, 0.2, 0.35
	return &V52{p}
}

type V52 struct{ *V20 }

// NewV53: v51 + scan at least 180 deg only. v52 combined scan180
// with firmer PID and a changed planner cost and regressed
// (94/100 tuning perturb75, heading err 25.1 deg vs v50 100/100,
// 14.1 deg) -- discarded; PID gains and planner cost revert to v50.
func NewV53(goalName string) *V53 {
	p := NewV51(goalName).V20
	p.scanMinDeg = 180
	return &V53{p}
}

type V53 struct{ *V20 }

// NewV54: v53 without the sofa arrival-heading constraint.
// Ablation: v52/v53 failures were identical seed-for-seed, so the
// regression was the arrive-heading-south constraint (forced
// awkward approach curves), not PID gains or scan length. The
// reference-curve figure keeps the south arrival + reverse-out
// pattern; the driving policy plans free arrival and aligns in
// place / escapes as needed.
func NewV54(goalName string) *V54 {
	p := NewV53(goalName).V20
	p.sofaArriveSouth = false
	return &V54{p}
}

type V54 struct{ *V20 }

// NewV55: v51 + curve planner clearance margin 33 cm (fallback
// 29.5) in PlanCurvePolicy. v51 loop was 13/20, leg long_table->
// door 13/18: PID tracking error cut the west wall. Wider planned
// clearance buys tracking-error room. (Planner margin lives in
// hybrid.go, so v50/v51 constructors now also plan with it; their
// logged scores were measured before this change.)
func NewV55(goalName string) *V55 { return &V55{NewV51(goalName).V20} }

type V55 struct{ *V20 }

// NewV56: v55 + turn-in-place when heading error > 0.7 rad instead
// of driving the arc. Loop trial 0 leg3 diagnosis: after escape
// reverse, lookahead tangent was 76 deg off heading; the driven
// arc cut into the west wall. Align first, then drive (frank).
func NewV56(goalName string) *V56 {
	p := NewV55(goalName).V20
	p.alignBigErr = true
	return &V56{p}
}

type V56 struct{ *V20 }

// NewV57: v56 + align-to-goal before escape. Loop leg3 curves
// looped a full circle into the west wall because planning from a
// north-west heading at long_table_side found only looping arcs
// (or none, triggering a long escape reverse). Turn in place
// toward the goal, then plan the simple arc; reverse escape only
// if still no curve (sofa pocket).
func NewV57(goalName string) *V57 {
	p := NewV56(goalName).V20
	p.alignGoalFirst = true
	return &V57{p}
}

type V57 struct{ *V20 }

// NewV58: v56 + clear reference curve when a staging waypoint is
// reached. Bug: curve mode kept tracking the curve to the old
// stage point (e.g. door approach {34,235}) after stageIdx moved
// on, looping into the west wall -- loop leg3 was 13/18 while
// single legs were 100/100. v57 align-to-goal discarded (10/20).
func NewV58(goalName string) *V58 {
	p := NewV56(goalName).V20
	p.curveStageFix = true
	return &V58{p}
}

type V58 struct{ *V20 }

// NewV59: v58 + early/wider dynamic-obstacle stop-and-wait.
// v58 person scenarios: standing 6/20, crossing 14/20 (v50 no-dyn
// standing 4/20). Detection only ran while driving; a person
// appearing during scan/align corrupted the filter first.
func NewV59(goalName string) *V59 {
	p := NewV58(goalName).V20
	p.dynEarly = true
	return &V59{p}
}

type V59 struct{ *V20 }

// NewV60: v59 + dynamic-obstacle row-difference threshold 0.05
// (was 0.10). Standing person at route midpoint often sits in
// front of a wall/table whose predicted row is already high, so
// the person adds only a small row increase.
func NewV60(goalName string) *V60 {
	p := NewV59(goalName).V20
	p.dynDiff = 0.05
	return &V60{p}
}

type V60 struct{ *V20 }

// NewV61: v60 + stop-and-wait during departure scan too. Early
// standing-person collisions (t~10 s) happened before scan ended.
func NewV61(goalName string) *V61 {
	p := NewV60(goalName).V20
	p.dynScan = true
	return &V61{p}
}

type V61 struct{ *V20 }

// NewV62: v61 + crawl (4 cm/s) when something is close dead ahead.
func NewV62(goalName string) *V62 {
	p := NewV61(goalName).V20
	p.closeSlow = true
	return &V62{p}
}

type V62 struct{ *V20 }

// HeadingErrMeanDeg reports mean |desired-actual heading| while
// PID-driving (simulator prints it; not a policy input).
// LastPIDState for first-person/IMU synchronised visualisation.
func (p *V20) LastPIDState() (errDeg, desiredDeg, estPhiDeg float64, waiting bool) {
	return p.lastHeadErrDeg, p.lastDesiredDeg, p.lastEstPhiDeg, p.dynWait
}

func (p *V20) HeadingErrMeanDeg() float64 {
	if p.headErrN == 0 {
		return -1
	}
	return p.headErrSum / float64(p.headErrN)
}

// tryStartEscape begins a straight-reverse chunk if the map says the
// space behind the estimated pose is clear. Returns false if reversing
// is not safe/possible here.
func (p *V20) tryStartEscape(estX, estY, estPhi float64) bool {
	if p.escapeCount >= 6 {
		return false
	}
	// clearance along the reverse ray (blind rear: trust the map only)
	maxDist := 0.0
	for d := 4.0; d <= 95; d += 4 {
		x := estX - d*math.Cos(estPhi)
		y := estY - d*math.Sin(estPhi)
		if Clearance(x, y) < CarRadius+1 {
			break
		}
		maxDist = d
	}
	if maxDist < 20 {
		return false
	}
	remain := math.Min(45, maxDist)
	// sofa pocket: reverse straight south out to y>=145 in one chunk
	if estY < 115 && estX > 150 && estX < 245 && math.Sin(estPhi) < -0.3 {
		need := (145 - estY) / (-math.Sin(estPhi))
		remain = math.Min(math.Max(remain, need), maxDist)
	}
	p.escaping = true
	p.escapeRemain = remain
	p.escapeCount++
	return true
}

func newPF(goalName string, placePrior bool, sigma, roughen float64) *V20 {
	return newPFN(goalName, placePrior, sigma, roughen, nParticles)
}

func newPFN(goalName string, placePrior bool, sigma, roughen float64, nPart int) *V20 {
	p := &V20{goal: EffectivePlace(PlaceByName(goalName)), fallback: NewV17(),
		steer: SteerCentre, lastPlan: -99, rngState: 0xC0FFEE,
		placePrior: placePrior, sigma: sigma, roughen: roughen}
	starts := [][2]float64{{32, 175}, {203, 63}, {262, 136}, {64, 306}}
	for len(p.parts) < nPart {
		var x, y float64
		if placePrior && len(p.parts) < nPart*4/5 {
			st := starts[len(p.parts)%len(starts)]
			x, y = st[0]+p.gauss(3), st[1]+p.gauss(3)
		} else {
			x = p.uniform(28, Bounds.X1-28)
			y = p.uniform(28, Bounds.Y1-28)
		}
		if Clearance(x, y) < CarRadius-1 {
			continue
		}
		p.parts = append(p.parts, particle{x, y, p.uniform(-math.Pi, math.Pi), 1.0 / float64(nPart)})
	}
	return p
}

func (p *V20) next() uint64 {
	p.rngState += 0x9E3779B97F4A7C15
	z := p.rngState
	z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9
	z = (z ^ (z >> 27)) * 0x94D049BB133111EB
	return z ^ (z >> 31)
}
func (p *V20) uniform(lo, hi float64) float64 {
	return lo + float64(p.next()>>11)/(1<<53)*(hi-lo)
}
func (p *V20) gauss(sd float64) float64 {
	if p.spare != nil {
		v := *p.spare
		p.spare = nil
		return sd * v
	}
	u1 := math.Max(float64(p.next()>>11)/(1<<53), 1e-12)
	u2 := float64(p.next()>>11) / (1 << 53)
	mag := math.Sqrt(-2 * math.Log(u1))
	sp := mag * math.Sin(2*math.Pi*u2)
	p.spare = &sp
	return sd * mag * math.Cos(2*math.Pi*u2)
}

// predictRow: expected obstacle base row for a column bearing from a pose.
func predictRow(x, y, phi, bearingDeg float64) float64 {
	d := RayHit(x, y, phi+bearingDeg*math.Pi/180, 900)
	if d < 0 {
		return -1
	}
	dep := math.Atan(CamHeight/math.Max(d, 1)) * 180 / math.Pi
	return math.Min(1, 0.5+dep/(FOVDeg*480.0/640.0))
}

func (p *V20) update(obs Observation) (estX, estY, estPhi, spread, headSpread float64) {
	if p.started {
		kappa := -((p.lastSteer - SteerCentre) / SteerFull) / TurnRadius
		for i := range p.parts {
			pt := &p.parts[i]
			sp := p.lastSpeed * (1 + p.gauss(0.03))
			dphi := kappa*sp*DT + p.gauss(0.004) // ~0.23 deg/step process noise
			if p.lastSpeed == 0 && math.Abs(p.lastSteer-SteerCentre) >= SteerFull-1 {
				dir := 1.0
				if p.lastSteer > SteerCentre {
					dir = -1
				}
				dphi = dir*TurnInPlaceDegS*math.Pi/180*DT + p.gauss(0.004)
			}
			if p.imuMotion {
				// IMU yaw rate is a policy input the PF was ignoring;
				// on the real car commanded steer != actual turn
				// (drift/slip), the gyro measures what happened.
				dphi = obs.IMUYawRateDegS*math.Pi/180*DT + p.gauss(0.004)
			}
			mid := pt.phi + dphi/2
			pt.x += sp*DT*math.Cos(mid) + p.gauss(0.15)
			pt.y += sp*DT*math.Sin(mid) + p.gauss(0.15)
			pt.phi = WrapAngle(pt.phi + dphi)
		}
	}
	// weight by column agreement (every 3rd column) + target agreement
	sigma := p.sigma
	maxLL := math.Inf(-1)
	lls := make([]float64, len(p.parts))
	for i, pt := range p.parts {
		if Clearance(pt.x, pt.y) < CarRadius-2 {
			lls[i] = -1e9
			continue
		}
		ll := 0.0
		colStep := 3
		if p.colStep > 0 {
			colStep = p.colStep
		}
		if p.allColumns {
			colStep = 1
		}
		for c := 0; c < len(obs.ColumnsBaseRow); c += colStep {
			pred := predictRow(pt.x, pt.y, pt.phi, obs.ColBearingsDeg[c])
			got := obs.ColumnsBaseRow[c]
			if pred < 0 && got < 0 {
				continue
			}
			if pred < 0 || got < 0 {
				ll -= 8
				continue
			}
			d := (pred - got) / sigma
			loss := 0.5 * d * d
			if p.robustLoss && loss > 18 {
				loss = 18 + math.Log1p(loss-18)
			}
			ll -= loss
		}
		// target marker
		gx, gy := p.goal.X-pt.x, p.goal.Y-pt.y
		gd := math.Hypot(gx, gy)
		bear := WrapAngle(math.Atan2(gy, gx) - pt.phi)
		predVis := math.Abs(bear) <= FOVDeg*math.Pi/360 &&
			(RayHit(pt.x, pt.y, pt.phi+bear, 900) < 0 || RayHit(pt.x, pt.y, pt.phi+bear, 900) >= gd-1)
		switch {
		case obs.TargetVisible && predVis:
			db := (bear*180/math.Pi - obs.TargetBearing) / 3.0
			predSize := 2 * math.Atan(15/math.Max(gd, 1)) * 180 / math.Pi
			ds := (predSize - obs.TargetAngSize) / math.Max(2, 0.08*obs.TargetAngSize)
			ll -= 0.5*db*db + 0.5*ds*ds
		case obs.TargetVisible != predVis:
			ll -= 6
		}
		lls[i] = ll
		if ll > maxLL {
			maxLL = ll
		}
	}
	sum := 0.0
	for i := range p.parts {
		p.parts[i].w *= math.Exp(lls[i] - maxLL)
		sum += p.parts[i].w
	}
	if sum <= 0 {
		for i := range p.parts {
			p.parts[i].w = 1.0 / float64(len(p.parts))
		}
	} else {
		for i := range p.parts {
			p.parts[i].w /= sum
		}
	}
	if p.modeEst {
		// Dominant-mode estimate: the weighted mean of a multimodal
		// particle set is a pose in the middle of the room that no
		// particle believes in (debug seed24: est=(138,178) while the
		// car sat at wall_side, headSpread >80 deg for 14 s). Find the
		// particle with the most weight within 25 cm / 25 deg, estimate
		// from that cluster only, and report its mass as confidence.
		bestMass, bestI := -1.0, 0
		for i := 0; i < len(p.parts); i += 3 {
			mass := 0.0
			for _, pt := range p.parts {
				if math.Hypot(pt.x-p.parts[i].x, pt.y-p.parts[i].y) < 25 &&
					math.Abs(WrapAngle(pt.phi-p.parts[i].phi)) < 0.44 {
					mass += pt.w
				}
			}
			if mass > bestMass {
				bestMass, bestI = mass, i
			}
		}
		p.modeMass = bestMass
		var sx, sy, sc, ss, varr float64
		for _, pt := range p.parts {
			if math.Hypot(pt.x-p.parts[bestI].x, pt.y-p.parts[bestI].y) < 25 &&
				math.Abs(WrapAngle(pt.phi-p.parts[bestI].phi)) < 0.44 {
				sx += pt.w * pt.x
				sy += pt.w * pt.y
				sc += pt.w * math.Cos(pt.phi)
				ss += pt.w * math.Sin(pt.phi)
			}
		}
		estX, estY = sx/bestMass, sy/bestMass
		estPhi = math.Atan2(ss, sc)
		r := math.Hypot(sc, ss) / bestMass
		headSpread = math.Sqrt(math.Max(0, -2*math.Log(math.Max(r, 1e-9)))) * 180 / math.Pi
		for _, pt := range p.parts {
			if math.Hypot(pt.x-p.parts[bestI].x, pt.y-p.parts[bestI].y) < 25 &&
				math.Abs(WrapAngle(pt.phi-p.parts[bestI].phi)) < 0.44 {
				varr += pt.w * ((pt.x-estX)*(pt.x-estX) + (pt.y-estY)*(pt.y-estY))
			}
		}
		spread = math.Sqrt(varr / bestMass)
		ess := 0.0
		for _, pt := range p.parts {
			ess += pt.w * pt.w
		}
		if 1/ess < float64(len(p.parts))/2 {
			p.resample()
		}
		return
	}
	// estimate
	var sx, sy, sc, ss float64
	for _, pt := range p.parts {
		sx += pt.w * pt.x
		sy += pt.w * pt.y
		sc += pt.w * math.Cos(pt.phi)
		ss += pt.w * math.Sin(pt.phi)
	}
	estX, estY = sx, sy
	estPhi = math.Atan2(ss, sc)
	r := math.Hypot(sc, ss)
	headSpread = math.Sqrt(math.Max(0, -2*math.Log(math.Max(r, 1e-9)))) * 180 / math.Pi
	// Trimmed spread: injected uniform particles (wrong-mode recovery)
	// would otherwise inflate spread to ~30 cm forever and defeat the
	// localisation gate. Only particles near the mean count.
	var varr, wsum float64
	for _, pt := range p.parts {
		d2 := (pt.x-estX)*(pt.x-estX) + (pt.y-estY)*(pt.y-estY)
		if d2 < 40*40 {
			varr += pt.w * d2
			wsum += pt.w
		}
	}
	if wsum > 0 {
		spread = math.Sqrt(varr / wsum)
	} else {
		spread = 99
	}
	// resample if ESS low
	ess := 0.0
	for _, pt := range p.parts {
		ess += pt.w * pt.w
	}
	ess = 1 / ess
	if ess < float64(len(p.parts))/2 {
		p.resample()
	}
	return
}

func (p *V20) resample() {
	n := len(p.parts)
	out := make([]particle, 0, n)
	start := p.uniform(0, 1.0/float64(n))
	cum := p.parts[0].w
	i := 0
	for k := 0; k < n; k++ {
		u := start + float64(k)/float64(n)
		for u > cum && i < n-1 {
			i++
			cum += p.parts[i].w
		}
		pt := p.parts[i]
		if (p.safety || p.inject) && p.injectEvery > 0 && k%p.injectEvery == p.injectEvery-1 {
			// uniform injection: wrong-mode recovery
			if p.placeInject {
				// legs start at named places; inject there, not
				// uniformly over the room (uniform injection keeps
				// implausible mid-room/wrong-place modes alive)
				starts := [][2]float64{{32, 175}, {203, 63}, {262, 136}, {64, 306}}
				st := starts[int(p.uniform(0, 4))%4]
				pt.x = st[0] + p.gauss(3)
				pt.y = st[1] + p.gauss(3)
			} else {
				for {
					pt.x = p.uniform(28, Bounds.X1-28)
					pt.y = p.uniform(28, Bounds.Y1-28)
					if Clearance(pt.x, pt.y) >= CarRadius {
						break
					}
				}
			}
			pt.phi = p.uniform(-math.Pi, math.Pi)
		}
		pt.x += p.gauss(p.roughen)
		pt.y += p.gauss(p.roughen)
		pt.phi = WrapAngle(pt.phi + p.gauss(0.02))
		pt.w = 1.0 / float64(n)
		out = append(out, pt)
	}
	p.parts = out
}

// --- A* on 4 cm grid with clearance margin ---
const (
	gridStep  = 4.0
	gridClear = 33.0
)

var gridW = int(Bounds.X1/gridStep) + 1
var gridH = int(Bounds.Y1/gridStep) + 1
var gridClearance []float64

func init() {
	gridClearance = make([]float64, gridW*gridH)
	for gy := 0; gy < gridH; gy++ {
		for gx := 0; gx < gridW; gx++ {
			gridClearance[gy*gridW+gx] = Clearance(float64(gx)*gridStep, float64(gy)*gridStep)
		}
	}
}

func planPath(sx, sy, gx, gy float64) [][2]float64 {
	// goal cell: nearest cell with clearance>=29 within 12 cm of goal
	bestG, bestD := -1, 1e18
	for i, c := range gridClearance {
		if c < 29 {
			continue
		}
		x, y := float64(i%gridW)*gridStep, float64(i/gridW)*gridStep
		if d := math.Hypot(x-gx, y-gy); d < bestD {
			bestD, bestG = d, i
		}
	}
	// start cell: nearest passable
	bestS, bestSD := -1, 1e18
	for i, c := range gridClearance {
		if c < CarRadius {
			continue
		}
		x, y := float64(i%gridW)*gridStep, float64(i/gridW)*gridStep
		if d := math.Hypot(x-sx, y-sy); d < bestSD {
			bestSD, bestS = d, i
		}
	}
	if bestG < 0 || bestS < 0 {
		return nil
	}
	passable := func(i int) bool {
		return gridClearance[i] >= gridClear || i == bestG || i == bestS
	}
	type node struct {
		i    int
		f, g float64
	}
	open := []node{{bestS, 0, 0}}
	came := map[int]int{}
	gscore := map[int]float64{bestS: 0}
	closed := map[int]bool{}
	heur := func(i int) float64 {
		return math.Hypot(float64(i%gridW-bestG%gridW), float64(i/gridW-bestG/gridW)) * gridStep
	}
	for len(open) > 0 {
		bi := 0
		for k := range open {
			if open[k].f < open[bi].f {
				bi = k
			}
		}
		cur := open[bi]
		open = append(open[:bi], open[bi+1:]...)
		if cur.i == bestG {
			var rev [][2]float64
			for i := bestG; ; i = came[i] {
				rev = append(rev, [2]float64{float64(i%gridW) * gridStep, float64(i/gridW) * gridStep})
				if i == bestS {
					break
				}
			}
			path := make([][2]float64, len(rev))
			for i, pt := range rev {
				path[len(rev)-1-i] = pt
			}
			return smoothPath(path)
		}
		if closed[cur.i] {
			continue
		}
		closed[cur.i] = true
		cx, cy := cur.i%gridW, cur.i/gridW
		for dy := -1; dy <= 1; dy++ {
			for dx := -1; dx <= 1; dx++ {
				if dx == 0 && dy == 0 {
					continue
				}
				nx, ny := cx+dx, cy+dy
				if nx < 0 || ny < 0 || nx >= gridW || ny >= gridH {
					continue
				}
				ni := ny*gridW + nx
				if !passable(ni) || closed[ni] {
					continue
				}
				step := gridStep * math.Hypot(float64(dx), float64(dy))
				pen := 0.0
				if gridClearance[ni] < 48 {
					pen = (48 - gridClearance[ni]) * 0.6
				}
				ng := cur.g + step + pen
				if old, ok := gscore[ni]; !ok || ng < old {
					gscore[ni] = ng
					came[ni] = cur.i
					open = append(open, node{ni, ng + heur(ni), ng})
				}
			}
		}
	}
	return nil
}

func smoothPath(path [][2]float64) [][2]float64 {
	if len(path) < 3 {
		return path
	}
	out := [][2]float64{path[0]}
	i := 0
	for i < len(path)-1 {
		j := len(path) - 1
		for j > i+1 && !lineClear(path[i], path[j], 32) {
			j--
		}
		out = append(out, path[j])
		i = j
	}
	return out
}

func lineClear(a, b [2]float64, minClear float64) bool {
	d := math.Hypot(b[0]-a[0], b[1]-a[1])
	steps := int(d / 2)
	for s := 0; s <= steps; s++ {
		t := float64(s) / math.Max(1, float64(steps))
		if Clearance(a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1])) < minClear {
			return false
		}
	}
	return true
}

// SetGoal retargets a running policy (loop route): localisation state
// carries over, only the destination and path reset. This is how the
// board would run the four-place loop -- one policy instance, new goal
// per leg.
func (p *V20) SetLoopMode() {
	p.loopMode = true
	p.setStages()
}

// Loop staging waypoints: approach each place from the side that lets
// the NEXT leg depart forward-only. sofa_side is approached from the
// north heading south, so sofa->wall continues south then east under
// the round table instead of needing a 180 deg arc in the pocket
// between sofa, round table and north wall (no 24 cm arc escapes it).
func (p *V20) setStages() {
	p.stageIdx = 0
	if p.fixStages {
		if p.goal.Name == "door" {
			p.stages = [][2]float64{{34, 235}}
		} else {
			p.stages = nil
		}
		p.path = nil
		p.lastPlan = -99
		return
	}
	switch p.goal.Name {
	case "wall_side":
		// Departing sofa_side heading north: continue north, east
		// along the north corridor, south down the east corridor.
		p.stages = [][2]float64{{205, 38}, {275, 38}, {275, 125}}
	case "long_table_side":
		p.stages = [][2]float64{{115, 306}}
	case "door":
		p.stages = [][2]float64{{34, 235}}
	default:
		p.stages = nil
	}
	p.path = nil
	p.lastPlan = -99
}

func (p *V20) SetGoal(goalName string) {
	p.loopMode = true
	p.goal = EffectivePlace(PlaceByName(goalName))
	p.setStages()
	p.path = nil
	p.pathIdx = 0
	p.lastPlan = -99
	p.escaping = false
	p.escapeCount = 0
	p.fallback = NewV17()
	p.curve = nil
	p.curveIdx = 0
	p.scannedLeg = false
	p.scanDeg = 0
	p.aligned = false
	p.pidInt = 0
	p.dynWait = false
	p.dynHits = 0
}

// curveStep implements v50/v51: scan-localise in place, plan one
// reference curve, align in place to its tangent, PID-track it, and
// (v51) stop-and-wait for unknown dynamic obstacles. handled=false
// falls through to the v45 logic (escape triggers etc.).
func (p *V20) curveStep(obs Observation, estX, estY, estPhi, spread, headSpread float64) (float64, float64, bool) {
	goalDist := math.Hypot(p.goal.X-estX, p.goal.Y-estY)
	// v59: unknown-obstacle stop-and-wait also during scan/align,
	// not only while driving the curve. A person appearing during
	// the departure scan corrupted localisation before v58 ever
	// reached the driving-phase check (standing 6/20).
	if p.dynEarly && p.dynStop && (p.scannedLeg || p.dynScan) {
		if p.dynamicObstacle(obs, estX, estY, estPhi) {
			p.dynHits++
		} else {
			p.dynHits = 0
		}
		if p.dynHits >= 2 {
			p.dynWait = true
		}
		if p.dynWait {
			if p.dynHits == 0 {
				if p.dynClearT == 0 {
					p.dynClearT = obs.T
				}
				if obs.T-p.dynClearT >= 1.0 {
					p.dynWait = false
					p.dynClearT = 0
					p.curve = nil
					p.aligned = false
				}
			} else {
				p.dynClearT = 0
			}
			if p.dynWait {
				p.pidInt = 0
				return SteerCentre, 0, true
			}
		}
	}
	// arrival
	if p.stageIdx >= len(p.stages) && goalDist < 6 && p.scannedLeg {
		return SteerCentre, 0, true
	}
	if obs.TargetVisible && obs.TargetAngSize >= 105 && p.stageIdx >= len(p.stages) && p.scannedLeg {
		return SteerCentre, 0, true
	}
	// 1) departure scan: rotate in place until confident / full turn.
	// Only before the first drive of the leg (curve not yet planned),
	// and only if not already confident (loop legs carry localisation).
	confident := p.modeMass > 0.85 && spread < 8 && headSpread < 12
	if !p.scannedLeg {
		if confident && p.scanDeg > math.Max(60, p.scanMinDeg) {
			p.scannedLeg = true
		} else if p.scanDeg >= 360 {
			p.scannedLeg = true
		} else if confident && obs.T < 2 && p.loopMode {
			p.scannedLeg = true // loop leg, localisation carried over
		} else {
			p.scanDeg += TurnInPlaceDegS * DT
			return SteerCentre + SteerFull, 0, true // rotate left in place
		}
	}
	// 2) plan the reference curve once (replan on deviation/escape).
	tx, ty := p.goal.X, p.goal.Y
	if p.stageIdx < len(p.stages) {
		tx, ty = p.stages[p.stageIdx][0], p.stages[p.stageIdx][1]
	}
	if p.curveStageFix && p.curve != nil && p.curveStage != p.stageIdx {
		p.curve = nil // stage waypoint reached: plan next segment
		p.aligned = false
	}
	if p.curve == nil {
		arrivePhi := math.NaN()
		if p.sofaArriveSouth && p.goal.Name == "sofa_side" && p.stageIdx >= len(p.stages) {
			// arrive heading south into the pocket, so departure
			// is frank's pattern: reverse straight out north,
			// then a large forward arc to the next place
			arrivePhi = -math.Pi / 2
		}
		p.curve = PlanCurvePolicy(estX, estY, estPhi, tx, ty, arrivePhi)
		p.curveStage = p.stageIdx
		p.curveIdx = 0
		p.aligned = false
		p.pidInt = 0
		if p.curve == nil && p.alignGoalFirst && !p.triedAlignGoal {
			// no curve from this heading: turn in place toward the
			// goal first (frank pattern), then plan a simple arc.
			// Escape reverse only if that still finds no curve.
			gb := math.Atan2(ty-estY, tx-estX)
			delta := WrapAngle(gb - estPhi)
			if math.Abs(delta) < 0.2 {
				p.triedAlignGoal = true
			} else if delta > 0 {
				return SteerCentre - SteerFull, 0, true
			} else {
				return SteerCentre + SteerFull, 0, true
			}
		}
		if p.curve == nil {
			// no forward curve: pocket-escape reverse (frank rule),
			// then replan from the escaped pose
			if p.pocketEscape && goalDist > 25 && p.tryStartEscape(estX, estY, estPhi) {
				p.escapeRemain -= 5 * DT
				return SteerCentre, -5, true
			}
			return 0, 0, false // fall through to v45 fallback
		}
	}
	// progress along curve (monotonic nearest point)
	bestI, bestD := p.curveIdx, 1e18
	for i := p.curveIdx; i < len(p.curve) && i < p.curveIdx+60; i++ {
		if d := math.Hypot(p.curve[i][0]-estX, p.curve[i][1]-estY); d < bestD {
			bestD, bestI = d, i
		}
	}
	p.curveIdx = bestI
	if bestD > 32 && goalDist > 20 {
		p.curve = nil // deviated: replan next step
		return SteerCentre, 0, true
	}
	// 3) align in place to curve tangent before driving
	tangent := p.curve[bestI][2]
	if !p.aligned {
		delta := WrapAngle(tangent - estPhi)
		if math.Abs(delta) < 0.06 {
			p.aligned = true
		} else if delta > 0 {
			return SteerCentre - SteerFull, 0, true // rotate right
		} else {
			return SteerCentre + SteerFull, 0, true // rotate left
		}
	}
	// 4) dynamic obstacle stop-and-wait (v51)
	if p.dynStop {
		if p.dynamicObstacle(obs, estX, estY, estPhi) {
			p.dynHits++
		} else {
			p.dynHits = 0
		}
		if p.dynWait {
			if p.dynHits == 0 {
				if p.dynClearT == 0 {
					p.dynClearT = obs.T
				}
				if obs.T-p.dynClearT >= 1.0 {
					p.dynWait = false
					p.dynClearT = 0
					p.curve = nil // replan from here, then re-align
					p.aligned = false
					return SteerCentre, 0, true // replan next step
				}
			} else {
				p.dynClearT = 0
			}
			if p.dynWait {
				p.pidInt = 0
				return SteerCentre, 0, true // hold still, wait for them to leave
			}
		} else if p.dynHits >= 2 {
			p.dynWait = true
			p.dynClearT = 0
			p.pidInt = 0
			return SteerCentre, 0, true
		}
	}
	// 5) heading PID tracking the curve
	// lookahead point ~30 cm along the curve (20 near furniture)
	look := 30.0
	if Clearance(estX, estY) < 42 {
		look = 20.0
	}
	li := bestI
	acc := 0.0
	for li < len(p.curve)-1 && acc < look {
		acc += math.Hypot(p.curve[li+1][0]-p.curve[li][0], p.curve[li+1][1]-p.curve[li][1])
		li++
	}
	tangent = p.curve[li][2]
	// cross-track error (signed, + = car right of curve)
	rx, ry := -math.Sin(tangent), math.Cos(tangent)
	cte := (estX-p.curve[bestI][0])*rx + (estY-p.curve[bestI][1])*ry
	desired := tangent - math.Atan(0.04*cte)
	// final marker servo when close and visible
	if obs.TargetVisible && goalDist < 35 && p.stageIdx >= len(p.stages) {
		desired = estPhi + obs.TargetBearing*math.Pi/180
	}
	err := WrapAngle(desired - estPhi)
	if p.alignBigErr && math.Abs(err) > 0.7 {
		// frank pattern: big heading change = turn in place first,
		// align, then drive. Driving a 70+ deg arc near furniture
		// is how loop leg long_table->door hit the west wall.
		p.lastHeadErrDeg = err * 180 / math.Pi
		p.lastDesiredDeg = desired * 180 / math.Pi
		p.lastEstPhiDeg = estPhi * 180 / math.Pi
		if err > 0 {
			return SteerCentre - SteerFull, 0, true
		}
		return SteerCentre + SteerFull, 0, true
	}
	p.pidInt = clamp(p.pidInt+err*DT, -1.5, 1.5)
	deriv := -obs.IMUYawRateDegS * math.Pi / 180 // d(err)/dt approx
	u := p.pidKp*err + p.pidKi*p.pidInt + p.pidKd*deriv
	steer := SteerCentre - clamp(u, -1, 1)*SteerFull
	speed := 10.0
	if math.Abs(err) > 0.8 {
		speed = 5
	} else if math.Abs(err) > 0.35 {
		speed = 7.5
	}
	if goalDist < 45 {
		speed = math.Min(speed, 6)
	}
	if goalDist < 20 {
		speed = math.Min(speed, 4)
	}
	if Clearance(estX, estY) < 42 {
		speed = math.Min(speed, 5)
	}
	if p.closeSlow {
		// something close dead ahead (furniture or person): crawl,
		// giving stop-and-wait detection time to fire
		for c, b := range obs.ColBearingsDeg {
			if math.Abs(b) < 12 && obs.ColumnsBaseRow[c] > 0.92 {
				speed = math.Min(speed, 4)
				break
			}
		}
	}
	p.headErrSum += math.Abs(err) * 180 / math.Pi
	p.headErrN++
	p.lastHeadErrDeg = err * 180 / math.Pi
	p.lastDesiredDeg = desired * 180 / math.Pi
	p.lastEstPhiDeg = estPhi * 180 / math.Pi
	return steer, speed, true
}

// dynamicObstacle: unknown obstacle on the path? Compare observed
// centre columns with the known-map prediction from the estimated
// pose. Several columns much closer (higher base row) than the map
// predicts = something is there that is not furniture -- a person,
// a chair moved, anything. No recognition, just stop and wait.
func (p *V20) dynamicObstacle(obs Observation, estX, estY, estPhi float64) bool {
	hits := 0
	for c := 0; c < len(obs.ColumnsBaseRow); c++ {
		b := obs.ColBearingsDeg[c]
		maxB, minRow := 18.0, 0.82
		if p.dynEarly {
			maxB, minRow = 24, 0.75
		}
		if math.Abs(b) > maxB {
			continue
		}
		got := obs.ColumnsBaseRow[c]
		if got < minRow {
			continue // nothing close in this column
		}
		pred := predictRow(estX, estY, estPhi, b)
		diff := 0.10
		if p.dynDiff > 0 {
			diff = p.dynDiff
		}
		if pred < 0 || got-pred > diff {
			hits++
		}
	}
	return hits >= 3
}

func (p *V20) Step(obs Observation) (float64, float64) {
	estX, estY, estPhi, spread, headSpread := p.update(obs)
	if os.Getenv("POLICY_DEBUG") != "" && int(obs.T*10)%10 == 0 {
		fmt.Printf("  [pol] t=%.0f goal=%s est=(%.0f,%.0f,%.0fdeg) spread=%.0f headSpread=%.0f\n",
			obs.T, p.goal.Name, estX, estY, estPhi*180/math.Pi, spread, headSpread)
	}
	p.started = true
	if p.stageIdx < len(p.stages) &&
		math.Hypot(p.stages[p.stageIdx][0]-estX, p.stages[p.stageIdx][1]-estY) < 16 {
		p.stageIdx++
		p.path = nil
		p.lastPlan = -99
	}
	localised := spread < 18 && headSpread < 30
	if p.modeEst {
		localised = p.modeMass > 0.6 && spread < 18 && headSpread < 30
	}
	// Planner gate is wider than the full-speed gate: near furniture the
	// bearing-only fallback is more dangerous than a planner working
	// from a moderately uncertain pose at crawl speed (loop leg
	// sofa->wall died this way: spread 19 after retarget, fallback
	// servoed east into the round table).
	plannerOK := spread < 32 && headSpread < 45
	if p.modeEst {
		plannerOK = p.modeMass > 0.45 && spread < 32 && headSpread < 45
	}
	pauseDur, pauseSpread, pauseHead := 3.0, 12.0, 22.0
	if p.pauseLong {
		pauseDur, pauseSpread, pauseHead = 5.0, 8.0, 15.0
	}
	if p.pauseStrict {
		pauseDur, pauseSpread, pauseHead = 8.0, 6.0, 10.0
	}
	if p.curvePID {
		pauseDur = 1.0 // brief settle, then rotate-scan to localise
	}
	pauseDone := spread < pauseSpread && headSpread < pauseHead
	if p.pauseStrict && p.modeEst && p.modeMass <= 0.75 {
		pauseDone = false
	}
	if p.pauseLocalise && obs.T < pauseDur && (obs.T < 1.0 || !pauseDone) {
		p.lastSteer, p.lastSpeed = SteerCentre, 0
		return SteerCentre, 0
	}
	if p.escaping {
		if p.escapeRemain <= 0 {
			p.escaping = false
			p.path = nil
			p.curve = nil
			p.aligned = false
			p.lastPlan = -99 // re-check for a forward path immediately
		} else {
			p.escapeRemain -= 5 * DT
			p.lastSteer, p.lastSpeed = SteerCentre, -5
			return SteerCentre, -5
		}
	}
	if p.curvePID {
		if steer, speed, handled := p.curveStep(obs, estX, estY, estPhi, spread, headSpread); handled {
			p.lastSteer, p.lastSpeed = steer, speed
			return steer, speed
		}
	}
	goalDist := math.Hypot(p.goal.X-estX, p.goal.Y-estY)
	var steer, speed float64
	switch {
	case obs.TargetVisible && obs.TargetAngSize >= 105 && p.stageIdx >= len(p.stages):
		steer, speed = SteerCentre, 0
	case localised && goalDist < 6 && p.stageIdx >= len(p.stages):
		steer, speed = SteerCentre, 0
	case !plannerOK:
		if p.pocketEscape && p.escapeWide && p.modeMass > 0.35 && int(obs.T*10)%10 == 0 &&
			math.Hypot(p.goal.X-estX, p.goal.Y-estY) > 25 &&
			planHybridClear(estX, estY, estPhi, p.goal.X, p.goal.Y, math.NaN(), 29.5) == nil &&
			p.tryStartEscape(estX, estY, estPhi) {
			p.escapeRemain -= 5 * DT
			p.lastSteer, p.lastSpeed = SteerCentre, -5
			return SteerCentre, -5
		}
		if p.safeCrawl {
			massLeft, massRight, centreRow := obstacleCues(obs)
			steer, speed = SteerCentre, 3
			if centreRow > 0.85 {
				if massLeft > massRight {
					steer = SteerCentre - SteerFull
				} else {
					steer = SteerCentre + SteerFull
				}
			}
		} else {
			steer, speed = p.fallback.Step(obs)
			speed = math.Min(speed, 6)
		}
	default:
		replanEvery := 2.0
		if p.tightTrack {
			replanEvery = 0.6
		}
		if p.path == nil || obs.T-p.lastPlan > replanEvery {
			if p.arcGuard {
				tx, ty := p.goal.X, p.goal.Y
				if p.stageIdx < len(p.stages) {
					tx, ty = p.stages[p.stageIdx][0], p.stages[p.stageIdx][1]
				}
				hybClear := 29.5
				if p.lowMargin {
					hybClear = 28.6
				}
				p.path = planHybridClear(estX, estY, estPhi, tx, ty, math.NaN(), hybClear)
				if p.path == nil && p.pocketEscape && (p.escapeWide || p.stageIdx >= len(p.stages)) &&
					math.Hypot(p.goal.X-estX, p.goal.Y-estY) > 25 &&
					p.tryStartEscape(estX, estY, estPhi) {
					p.escapeRemain -= 5 * DT
					p.lastSteer, p.lastSpeed = SteerCentre, -5
					return SteerCentre, -5
				}
			}
			if p.path == nil {
				tx, ty := p.goal.X, p.goal.Y
				if p.stageIdx < len(p.stages) {
					tx, ty = p.stages[p.stageIdx][0], p.stages[p.stageIdx][1]
				}
				p.path = planPath(estX, estY, tx, ty)
			}
			p.lastPlan = obs.T
			p.pathIdx = 0
		}
		// pure pursuit lookahead
		lx, ly := p.goal.X, p.goal.Y
		if len(p.path) > 0 {
			bestI, bestD := 0, 1e18
			for i, pt := range p.path {
				if d := math.Hypot(pt[0]-estX, pt[1]-estY); d < bestD {
					bestD, bestI = d, i
				}
			}
			remain := 38.0
			if Clearance(estX, estY) < 42 {
				remain = 20.0
			}
			if p.tightTrack {
				remain = 24.0
				if Clearance(estX, estY) < 42 {
					remain = 14.0
				}
			}
			lx, ly = p.path[len(p.path)-1][0], p.path[len(p.path)-1][1]
			px, py := estX, estY
			for i := bestI; i < len(p.path); i++ {
				seg := math.Hypot(p.path[i][0]-px, p.path[i][1]-py)
				if seg >= remain {
					t := remain / seg
					lx = px + t*(p.path[i][0]-px)
					ly = py + t*(p.path[i][1]-py)
					break
				}
				remain -= seg
				px, py = p.path[i][0], p.path[i][1]
			}
		}
		desired := math.Atan2(ly-estY, lx-estX)
		err := WrapAngle(desired - estPhi)
		steer = SteerCentre - clamp(err/(math.Pi/6), -1, 1)*SteerFull
		speed = 10
		if math.Abs(err) > 0.8 {
			speed = 5
		} else if math.Abs(err) > 0.35 {
			speed = 7.5
		}
		if goalDist < 45 {
			speed = math.Min(speed, 6)
		}
		if goalDist < 20 {
			speed = math.Min(speed, 4)
		}
		if Clearance(estX, estY) < 42 {
			speed = math.Min(speed, 5)
			if p.tightTrack {
				speed = math.Min(speed, 4)
			}
		}
		if !localised {
			speed = math.Min(speed, 5)
		}
		// final marker servo when close and visible
		if obs.TargetVisible && goalDist < 35 && p.stageIdx >= len(p.stages) {
			steer = SteerCentre - clamp(obs.TargetBearing/30, -1, 1)*SteerFull
		}
		alpha := 0.55
		if p.tightTrack {
			alpha = 0.8
		}
		p.steer += alpha * (steer - p.steer)
		steer = p.steer
	}
	if p.departGuard && !plannerOK && speed > 0 {
		massLeft, massRight, centreRow := obstacleCues(obs)
		if centreRow > 0.92 {
			if massLeft > massRight {
				steer = SteerCentre - SteerFull
			} else {
				steer = SteerCentre + SteerFull
			}
			speed = math.Min(speed, 3)
		}
	}
	if p.arcGuard && plannerOK && speed > 0 {
		arcClear := func(steer float64) float64 {
			kappa := -((steer - SteerCentre) / SteerFull) / TurnRadius
			x, y, phi := estX, estY, estPhi
			minC := 1e9
			for s := 0; s < 20; s++ {
				dphi := kappa * speed * DT
				mid := phi + dphi/2
				x += speed * DT * math.Cos(mid)
				y += speed * DT * math.Sin(mid)
				phi += dphi
				if c := Clearance(x, y); c < minC {
					minC = c
				}
			}
			return minC
		}
		guardClear := 29.5
		if p.lowMargin {
			guardClear = 28.8
		}
		if arcClear(steer) < guardClear {
			alt := SteerCentre + SteerFull
			if steer > SteerCentre {
				alt = SteerCentre - SteerFull
			}
			if arcClear(alt) > arcClear(steer)+3 {
				steer = alt
				speed = math.Min(speed, 5)
			} else if p.pocketEscape && p.escapeWide && arcClear(alt) < CarRadius+0.5 &&
				math.Hypot(p.goal.X-estX, p.goal.Y-estY) > 25 &&
				p.tryStartEscape(estX, estY, estPhi) {
				p.escapeRemain -= 5 * DT
				p.lastSteer, p.lastSpeed = SteerCentre, -5
				return SteerCentre, -5
			}
		}
	}
	if p.safety && speed > 0 {
		_, _, centreRow := obstacleCues(obs)
		massLeft, massRight, _ := obstacleCues(obs)
		// column emergency: obstacle pinned at image bottom centre
		if centreRow > 0.93 {
			if massLeft > massRight {
				steer = SteerCentre - SteerFull // steer right, away from left mass
			} else {
				steer = SteerCentre + SteerFull
			}
			speed = math.Min(speed, 3.5)
		} else if localised {
			// roll commanded arc forward from estimated pose
			kappa := -((steer - SteerCentre) / SteerFull) / TurnRadius
			x, y, phi := estX, estY, estPhi
			minC := 1e9
			for s := 0; s < 15; s++ {
				dphi := kappa * speed * DT
				mid := phi + dphi/2
				x += speed * DT * math.Cos(mid)
				y += speed * DT * math.Sin(mid)
				phi += dphi
				if c := Clearance(x, y); c < minC {
					minC = c
				}
			}
			if minC < 30+spread*0.3 {
				if massLeft > massRight {
					steer = SteerCentre - SteerFull
				} else {
					steer = SteerCentre + SteerFull
				}
				speed = math.Min(speed, 4)
			}
		}
		if !localised {
			speed = math.Min(speed, 5)
		}
	}
	if p.speedCap > 0 {
		speed = math.Min(speed, p.speedCap)
	}
	p.lastSteer, p.lastSpeed = steer, speed
	return steer, speed
}
