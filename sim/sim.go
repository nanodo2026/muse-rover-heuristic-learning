// Package sim is the office simulator + simulated monocular camera / IMU.
//
// Ground truth lives only here: it steps the physics and judges
// collision/success. The policy (package policy, the same code that will
// run on nanodo) receives only policy.Observation.
//
// Camera model: honest geometric projection, not a rendered image.
// 64 deg horizontal FOV (1/3" sensor, 3.6 mm lens, frank 2026-12-31;
// the Python round used 60 deg -- FOVDeg is a flag so both can be run),
// 640x480 grayscale downsampled to 61 image columns. For each column the
// observation carries where the obstacle base edge sits in the image
// (row fraction). No depth is computed or handed to the policy.
// Perfect segmentation assumed; real grayscale will be worse.
// IMU: yaw rate with gaussian noise and drifting bias, no absolute heading.
//
// Vehicle: radius 28 cm, full-lock arc radius 24 cm, bicycle-like
// kinematics (no turn-in-place). Forward-only except pocket-escape
// reverse (frank 2026-12-31 22:10): speed clamped to +/-10 cm/s; only
// the escape manoeuvre may command negative speed.
package sim

import (
	"fmt"
	"math"
	"sort"

	"muse-rover-heuristic/policy"
)

const (
	GoalTol     = 10.0  // cm
	MaxTime     = 150.0 // s per leg (10 cm/s car; Python round: 90 s at 17 cm/s)
	NCols       = 61
	MarkerW     = 30.0 // cm goal marker
	MaxRange    = 900.0
	BearingSD   = 0.5 // deg
	SizeRelSD   = 0.04
	RowSD       = 0.01
	IMUNoiseSD  = 0.5  // deg/s
	IMUBiasSD   = 0.5  // deg/s initial
	IMUBiasWalk = 0.02 // deg/s per sqrt(s)
)

// FOVDeg is settable for the 60 deg Python-equivalence check.
var FOVDeg = policy.FOVDeg

// Perturbation knobs for the pre-real-car robustness round
// (2026-12-31): how much does the policy drop when the world stops
// being perfect? Defaults = clean simulation. These are simulator
// ground-truth degradations; the policy is not told about them.
type Perturb struct {
	ObsNoise     float64 // multiplier on bearing/row noise SD
	RowBias      float64 // systematic base-row bias (segmentation offset)
	ColDrop      float64 // probability a column drops out (-1)
	SegFalseFree float64 // probability an obstacle column reads free/low
	SteerBiasPWM float64 // constant steering offset (drift/miscalibration)
	SpeedScale   float64 // actual/commanded speed
	IMUBiasScale float64 // multiplier on IMU bias SD
}

var Pert = Perturb{ObsNoise: 1, SpeedScale: 1, IMUBiasScale: 1}

// Dynamic obstacle (frank 2026-12-31 23:11): a person crossing or
// standing on the path. No person recognition anywhere: to the
// policy it is just unknown obstacle columns that do not match the
// known map. Person is a 15 cm radius circle; contact if centres
// come within car radius + person radius.
type personState struct {
	mode     string // standing | crossing
	cx, cy   float64
	dx, dy   float64 // walk direction (unit)
	startT   float64
	standDur float64
	speed    float64
}

var curPerson *personState

const PersonRadius = 15.0

func (ps *personState) pos(t float64) (float64, float64, bool) {
	if ps == nil {
		return 0, 0, false
	}
	if ps.mode == "standing" {
		if t < ps.startT {
			return 0, 0, false
		}
		if t < ps.startT+ps.standDur {
			return ps.cx, ps.cy, true
		}
		d := ps.speed * (t - ps.startT - ps.standDur)
		if d > 170 {
			return 0, 0, false
		}
		return ps.cx + ps.dx*d, ps.cy + ps.dy*d, true
	}
	// crossing: walks through (cx,cy) along (dx,dy)
	off := -95 + ps.speed*(t-ps.startT)
	if off < -100 || off > 140 {
		return 0, 0, false
	}
	return ps.cx + ps.dx*off, ps.cy + ps.dy*off, true
}

// rayPerson: distance along ray to person circle, or -1.
func rayPerson(px, py, ang, t float64) float64 {
	x, y, ok := curPerson.pos(t)
	if !ok {
		return -1
	}
	dx, dy := math.Cos(ang), math.Sin(ang)
	ox, oy := x-px, y-py
	proj := ox*dx + oy*dy
	if proj < 0 {
		return -1
	}
	perp2 := ox*ox + oy*oy - proj*proj
	if perp2 > PersonRadius*PersonRadius {
		return -1
	}
	return proj - math.Sqrt(PersonRadius*PersonRadius-perp2)
}

func vfovDeg() float64 {
	// 640x480 aspect; 60 deg horizontal -> 45 deg vertical, as in the
	// Python round, so the port can be checked against it.
	return FOVDeg * 480.0 / 640.0
}

// RNG: splitmix64 + Box-Muller, deterministic per seed. (Different stream
// from Python's random, so Go/Python results compare statistically only.)
type RNG struct {
	s     uint64
	spare *float64
}

func NewRNG(seed int64) *RNG { return &RNG{s: uint64(seed)*0x9E3779B97F4A7C15 + 0x1234567} }

func (r *RNG) next() uint64 {
	r.s += 0x9E3779B97F4A7C15
	z := r.s
	z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9
	z = (z ^ (z >> 27)) * 0x94D049BB133111EB
	return z ^ (z >> 31)
}

func (r *RNG) Float() float64 { return float64(r.next()>>11) / (1 << 53) }
func (r *RNG) Uniform(lo, hi float64) float64 {
	return lo + r.Float()*(hi-lo)
}
func (r *RNG) Intn(n int) int { return int(r.Float() * float64(n)) }
func (r *RNG) Gauss(mu, sd float64) float64 {
	if r.spare != nil {
		v := *r.spare
		r.spare = nil
		return mu + sd*v
	}
	u1 := math.Max(r.Float(), 1e-12)
	u2 := r.Float()
	mag := math.Sqrt(-2 * math.Log(u1))
	sp := mag * math.Sin(2*math.Pi*u2)
	r.spare = &sp
	return mu + sd*mag*math.Cos(2*math.Pi*u2)
}

type Pose struct{ X, Y, Phi float64 } // Phi rad from +x, clockwise

func observe(p Pose, yawRateDegS float64, rng *RNG, goal policy.Place, t float64) policy.Observation {
	obs := policy.Observation{
		ColumnsBaseRow: make([]float64, NCols),
		ColBearingsDeg: make([]float64, NCols),
		IMUYawRateDegS: yawRateDegS,
	}
	gx, gy := goal.X-p.X, goal.Y-p.Y
	gdist := math.Hypot(gx, gy)
	bearing := policy.WrapAngle(math.Atan2(gy, gx) - p.Phi)
	if math.Abs(bearing) <= FOVDeg*math.Pi/360 && gdist <= MaxRange {
		hit := policy.RayHit(p.X, p.Y, p.Phi+bearing, MaxRange)
		if ph := rayPerson(p.X, p.Y, p.Phi+bearing, t); ph > 0 && ph < gdist && (hit < 0 || ph < hit) {
			hit = ph
		}
		if hit < 0 || hit >= gdist-1 {
			angSize := 2 * math.Atan((MarkerW/2)/math.Max(gdist, 1))
			obs.TargetVisible = true
			obs.TargetBearing = bearing*180/math.Pi + rng.Gauss(0, BearingSD*Pert.ObsNoise)
			obs.TargetAngSize = angSize * 180 / math.Pi * (1 + rng.Gauss(0, SizeRelSD))
		}
	}
	for i := 0; i < NCols; i++ {
		offDeg := -FOVDeg/2 + float64(i)*(FOVDeg/(NCols-1))
		obs.ColBearingsDeg[i] = offDeg
		d := policy.RayHit(p.X, p.Y, p.Phi+offDeg*math.Pi/180, MaxRange)
		if ph := rayPerson(p.X, p.Y, p.Phi+offDeg*math.Pi/180, t); ph > 0 && (d < 0 || ph < d) {
			d = ph
		}
		if d < 0 || rng.Float() < Pert.ColDrop {
			obs.ColumnsBaseRow[i] = -1
		} else if rng.Float() < Pert.SegFalseFree {
			// imperfect segmentation: obstacle column reads low/free
			obs.ColumnsBaseRow[i] = math.Max(0.55, 0.5+rng.Gauss(0, RowSD))
		} else {
			depDeg := math.Atan(policy.CamHeight/math.Max(d, 1)) * 180 / math.Pi
			row := 0.5 + depDeg/vfovDeg()
			obs.ColumnsBaseRow[i] = math.Min(1, row+Pert.RowBias+rng.Gauss(0, RowSD*Pert.ObsNoise))
		}
	}
	return obs
}

// Frame is one recorded step for first-person + IMU visualisation:
// exactly what the policy saw (columns, target, IMU) plus ground
// truth pose for the plan view. Geometric projection rendering,
// not a real camera image.
type Frame struct {
	T              float64   `json:"t"`
	X              float64   `json:"x"`
	Y              float64   `json:"y"`
	PhiDeg         float64   `json:"phi_deg"`
	Columns        []float64 `json:"columns_base_row"`
	TargetVisible  bool      `json:"target_visible"`
	TargetBearing  float64   `json:"target_bearing_deg"`
	TargetAngSize  float64   `json:"target_ang_size_deg"`
	IMUYawRateDegS float64   `json:"imu_yaw_rate_deg_s"`
	Steer          float64   `json:"steer_pwm"`
	Speed          float64   `json:"speed_cm_s"`
	PIDErrDeg      float64   `json:"pid_err_deg"`
	DesiredDeg     float64   `json:"desired_heading_deg"`
	EstPhiDeg      float64   `json:"est_heading_deg"`
	Waiting        bool      `json:"waiting_dynamic"`
	PersonX        float64   `json:"person_x"`
	PersonY        float64   `json:"person_y"`
	PersonActive   bool      `json:"person_active"`
}

// RecordFrames enables per-step frame recording (loop trial export).
var RecordFrames bool

type Result struct {
	Outcome     string // success | collision | timeout
	Route       string
	Seed        int64
	Start, End  Pose
	Goal        policy.Place
	EndDistCm   float64
	TimeS       float64
	PathLenCm   float64
	MinClearCm  float64
	Traj        [][2]float64
	Headings    []float64
	WaitS       float64 // stopped while person near (dynamic-obstacle wait)
	PersonMinCm float64
	HeadErrDeg  float64 // mean |heading error| reported by policy, -1 n/a
	Frames      []Frame
}

// RunEpisode drives one leg. The policy is told only the goal place name
// (via its constructor, by the caller); observations carry no pose.
func RunEpisode(pol policy.Policy, start Pose, goal policy.Place, rng *RNG) Result {
	p := start
	imuBias := rng.Gauss(0, IMUBiasSD*Pert.IMUBiasScale)
	yawRate := 0.0
	t, path := 0.0, 0.0
	minClear := policy.Clearance(p.X, p.Y)
	outcome := "timeout"
	traj := [][2]float64{{p.X, p.Y}}
	headings := []float64{p.Phi}
	waitS, personMin := 0.0, 1e9
	var frames []Frame
	for t < MaxTime {
		if math.Hypot(p.X-goal.X, p.Y-goal.Y) <= GoalTol {
			outcome = "success"
			break
		}
		obs := observe(p, yawRate+imuBias+rng.Gauss(0, IMUNoiseSD*Pert.ObsNoise), rng, goal, t)
		obs.T = t
		steer, speed := pol.Step(obs)
		steer = math.Max(policy.SteerCentre-policy.SteerFull,
			math.Min(policy.SteerCentre+policy.SteerFull, steer))
		speed = math.Max(-policy.MaxSpeed, math.Min(policy.MaxSpeed, speed)) // forward, except pocket-escape reverse (frank 2026-12-31 22:10)
		if RecordFrames {
			fr := Frame{T: t, X: p.X, Y: p.Y, PhiDeg: p.Phi * 180 / math.Pi,
				Columns:       append([]float64(nil), obs.ColumnsBaseRow...),
				TargetVisible: obs.TargetVisible, TargetBearing: obs.TargetBearing,
				TargetAngSize: obs.TargetAngSize, IMUYawRateDegS: obs.IMUYawRateDegS,
				Steer: steer, Speed: speed, PersonX: -1, PersonY: -1}
			if ps, ok := pol.(interface {
				LastPIDState() (float64, float64, float64, bool)
			}); ok {
				fr.PIDErrDeg, fr.DesiredDeg, fr.EstPhiDeg, fr.Waiting = ps.LastPIDState()
			}
			if px, py, ok := curPerson.pos(t); ok {
				fr.PersonX, fr.PersonY, fr.PersonActive = px, py, true
			}
			frames = append(frames, fr)
		}
		// Turn-in-place encoding (frank 2026-12-31 23:19): speed 0 +
		// full-lock steer rotates in place; centre steer holds still.
		if speed == 0 && math.Abs(steer-policy.SteerCentre) >= policy.SteerFull-1 {
			dir := 1.0
			if steer > policy.SteerCentre {
				dir = -1 // steer > centre = left = phi decreases
			}
			dphi := dir * policy.TurnInPlaceDegS * math.Pi / 180 * policy.DT
			p.Phi = policy.WrapAngle(p.Phi + dphi)
			yawRate = dphi / policy.DT * 180 / math.Pi
			imuBias += rng.Gauss(0, IMUBiasWalk*math.Sqrt(policy.DT))
			t += policy.DT
			traj = append(traj, [2]float64{p.X, p.Y})
			headings = append(headings, p.Phi)
			continue
		}
		steerEff := steer + Pert.SteerBiasPWM
		speedEff := speed * Pert.SpeedScale
		kappa := -((steerEff - policy.SteerCentre) / policy.SteerFull) / policy.TurnRadius
		dphi := kappa * speedEff * policy.DT
		mid := p.Phi + dphi/2
		p.X += speedEff * policy.DT * math.Cos(mid)
		p.Y += speedEff * policy.DT * math.Sin(mid)
		p.Phi = policy.WrapAngle(p.Phi + dphi)
		yawRate = dphi / policy.DT * 180 / math.Pi
		imuBias += rng.Gauss(0, IMUBiasWalk*math.Sqrt(policy.DT))
		path += speed * policy.DT
		t += policy.DT
		traj = append(traj, [2]float64{p.X, p.Y})
		headings = append(headings, p.Phi)
		if px, py, ok := curPerson.pos(t); ok {
			pd := math.Hypot(p.X-px, p.Y-py)
			personMin = math.Min(personMin, pd)
			if speed == 0 && pd < 140 {
				waitS += policy.DT
			}
			if pd < policy.CarRadius+PersonRadius {
				outcome = "collision"
				break
			}
		}
		c := policy.Clearance(p.X, p.Y)
		minClear = math.Min(minClear, c)
		if c < policy.CarRadius {
			outcome = "collision"
			break
		}
	}
	headErr := -1.0
	if hs, ok := pol.(interface{ HeadingErrMeanDeg() float64 }); ok {
		headErr = hs.HeadingErrMeanDeg()
	}
	return Result{
		Outcome: outcome, Start: start, End: p, Goal: goal,
		EndDistCm: math.Hypot(p.X-goal.X, p.Y-goal.Y),
		TimeS:     t, PathLenCm: path, MinClearCm: minClear, Traj: traj,
		Headings: headings, WaitS: waitS, PersonMinCm: personMin,
		HeadErrDeg: headErr, Frames: frames,
	}
}

func startPose(name string) (float64, float64) {
	pl := policy.EffectivePlace(policy.PlaceByName(name))
	return pl.X, pl.Y
}

// SampleTask: random start place -> random other place.
// headingMode "uniform": heading uniform 360 deg.
// "perturb75": heading toward goal +/- 75 deg.
func SampleTask(rng *RNG, headingMode string) (Pose, policy.Place, string) {
	names := []string{"door", "long_table_side", "sofa_side", "wall_side"}
	si := rng.Intn(len(names))
	gi := rng.Intn(len(names) - 1)
	if gi >= si {
		gi++
	}
	sx, sy := startPose(names[si])
	goal := policy.EffectivePlace(policy.PlaceByName(names[gi]))
	var heading float64
	if headingMode == "perturb75" {
		heading = math.Atan2(goal.Y-sy, goal.X-sx) + rng.Uniform(-75*math.Pi/180, 75*math.Pi/180)
	} else {
		heading = rng.Uniform(-math.Pi, math.Pi)
	}
	return Pose{sx, sy, heading}, goal, names[si] + "->" + names[gi]
}

type Summary struct {
	N           int               `json:"n"`
	Seed0       int64             `json:"seed0"`
	HeadingMode string            `json:"heading_mode"`
	FOVDeg      float64           `json:"fov_deg"`
	Success     int               `json:"success"`
	Collisions  int               `json:"collisions"`
	Timeouts    int               `json:"timeouts"`
	ByRoute     map[string]string `json:"by_route"`
}

// Evaluate runs n random place-to-place legs. factory receives the goal
// place name (the commanded destination -- legitimate policy input).
func Evaluate(factory func(goalName string) policy.Policy, n int, seed0 int64, headingMode string, verboseFails int) (Summary, []Result) {
	results := make([]Result, n)
	byRoute := map[string][2]int{}
	succ, coll, tout := 0, 0, 0
	sem := make(chan struct{}, 8)
	done := make(chan struct{}, n)
	for i := 0; i < n; i++ {
		go func(i int) {
			sem <- struct{}{}
			rng := NewRNG(seed0 + int64(i))
			start, goal, route := SampleTask(rng, headingMode)
			r := RunEpisode(factory(goal.Name), start, goal, rng)
			r.Seed = seed0 + int64(i)
			r.Route = route
			results[i] = r
			<-sem
			done <- struct{}{}
		}(i)
	}
	for i := 0; i < n; i++ {
		<-done
	}
	for _, r := range results {
		route := r.Route
		a := byRoute[route]
		a[1]++
		switch r.Outcome {
		case "success":
			succ++
			a[0]++
		case "collision":
			coll++
		default:
			tout++
		}
		byRoute[route] = a
	}
	br := map[string]string{}
	var keys []string
	for k := range byRoute {
		keys = append(keys, k)
	}
	sort.Strings(keys)
	for _, k := range keys {
		br[k] = fmt.Sprintf("%d/%d", byRoute[k][0], byRoute[k][1])
	}
	sum := Summary{n, seed0, headingMode, FOVDeg, succ, coll, tout, br}
	fmt.Printf("n=%d seeds %d..%d heading=%s fov=%.0f  success %d/%d (%.0f%%)  collisions %d  timeouts %d\n",
		n, seed0, seed0+int64(n)-1, headingMode, FOVDeg, succ, n, 100*float64(succ)/float64(n), coll, tout)
	heSum, heN := 0.0, 0
	for _, r := range results {
		if r.HeadErrDeg >= 0 {
			heSum += r.HeadErrDeg
			heN++
		}
	}
	if heN > 0 {
		fmt.Printf("  mean |heading err| (policy PID outer loop): %.1f deg over %d eps\n", heSum/float64(heN), heN)
	}
	fmt.Println("  by route:", br)
	shown := 0
	for _, r := range results {
		if r.Outcome != "success" && shown < verboseFails {
			fmt.Printf("  FAIL seed=%d %s %s heading=%.0fdeg end=(%.0f,%.0f) end_dist=%.0fcm t=%.0fs path=%.0fcm min_clear=%.0fcm\n",
				r.Seed, r.Route, r.Outcome, r.Start.Phi*180/math.Pi, r.End.X, r.End.Y,
				r.EndDistCm, r.TimeS, r.PathLenCm, r.MinClearCm)
			shown++
		}
	}
	return sum, results
}

// EvaluateLoop runs frank's loop route: door -> sofa -> wall -> long table
// -> door ..., legs chained (each leg starts where the previous ended,
// heading carried over; first heading perturbed +/-75 deg toward sofa).
// A failed leg ends the loop. Returns legs completed per trial.
func EvaluateLoop(factory func(goalName string) policy.Policy, trials, legs int, seed0 int64) {
	order := []string{"sofa_side", "wall_side", "long_table_side", "door"}
	full := 0
	totalLegs, totalTried := 0, 0
	legTried := make([]int, legs)
	legSucc := make([]int, legs)
	for tr := 0; tr < trials; tr++ {
		rng := NewRNG(seed0 + int64(tr))
		sx, sy := startPose("door")
		goal0 := policy.EffectivePlace(policy.PlaceByName(order[0]))
		heading := math.Atan2(goal0.Y-sy, goal0.X-sx) + rng.Uniform(-75*math.Pi/180, 75*math.Pi/180)
		pose := Pose{sx, sy, heading}
		done := 0
		var pol policy.Policy
		for leg := 0; leg < legs; leg++ {
			goal := policy.EffectivePlace(policy.PlaceByName(order[leg%len(order)]))
			// One policy instance for the whole loop if it supports
			// retargeting (localisation carries over between legs).
			if sg, ok := pol.(interface{ SetGoal(string) }); ok {
				sg.SetGoal(goal.Name)
			} else {
				pol = factory(goal.Name)
				if lm, ok := pol.(interface{ SetLoopMode() }); ok {
					lm.SetLoopMode()
				}
			}
			r := RunEpisode(pol, pose, goal, rng)
			totalTried++
			legTried[leg]++
			pose = r.End
			if r.Outcome != "success" {
				fmt.Printf("  loop trial %d leg %d (->%s) %s end_dist=%.0fcm\n", tr, leg, goal.Name, r.Outcome, r.EndDistCm)
				break
			}
			done++
			totalLegs++
			legSucc[leg]++
		}
		if done == legs {
			full++
		}
	}
	fmt.Printf("loop: %d/%d trials completed all %d legs; legs %d/%d succeeded\n",
		full, trials, legs, totalLegs, totalTried)
	for leg := 0; leg < legs; leg++ {
		fmt.Printf("  leg %d (->%s): %d/%d\n", leg, order[leg%len(order)], legSucc[leg], legTried[leg])
	}
}

// EvaluatePerson: dynamic-obstacle scenarios (frank 2026-12-31
// 23:11). Person at the midpoint of the start->goal line: standing
// there 15-25 s then walking away perpendicular, or crossing the
// midpoint perpendicular. Success = arrive, no contact with
// furniture or person. Sequential (person state is per-episode).
func EvaluatePerson(factory func(goalName string) policy.Policy, trials int, seed0 int64, mode string) {
	succ, coll, tout := 0, 0, 0
	waitSum, minSum := 0.0, 0.0
	for i := 0; i < trials; i++ {
		rng := NewRNG(seed0 + int64(i))
		start, goal, route := SampleTask(rng, "perturb75")
		mx, my := (start.X+goal.X)/2, (start.Y+goal.Y)/2
		ang := math.Atan2(goal.Y-start.Y, goal.X-start.X) + math.Pi/2
		if rng.Float() < 0.5 {
			ang += math.Pi
		}
		curPerson = &personState{mode: mode, cx: mx, cy: my,
			dx: math.Cos(ang), dy: math.Sin(ang),
			startT: rng.Uniform(4, 12), standDur: rng.Uniform(15, 25),
			speed: rng.Uniform(25, 40)}
		r := RunEpisode(factory(goal.Name), start, goal, rng)
		curPerson = nil
		switch r.Outcome {
		case "success":
			succ++
		case "collision":
			coll++
		default:
			tout++
		}
		waitSum += r.WaitS
		if r.PersonMinCm < 1e8 {
			minSum += r.PersonMinCm
		}
		fmt.Printf("  person %s trial %d %s %s wait=%.0fs person_min=%.0fcm t=%.0fs\n",
			mode, i, route, r.Outcome, r.WaitS, r.PersonMinCm, r.TimeS)
	}
	fmt.Printf("person-%s: success %d/%d collisions %d timeouts %d avg_wait=%.1fs avg_person_min=%.0fcm\n",
		mode, succ, trials, coll, tout, waitSum/float64(trials), minSum/float64(trials))
}

// RunLoopTrial runs one chained loop trial and returns per-leg
// results with full trajectory + heading (for curve figures /
// animation: heading must be tangent to the trajectory).
func RunLoopTrial(factory func(goalName string) policy.Policy, seed int64, legs int) []Result {
	RecordFrames = true
	defer func() { RecordFrames = false }()
	order := []string{"sofa_side", "wall_side", "long_table_side", "door"}
	rng := NewRNG(seed)
	sx, sy := startPose("door")
	goal0 := policy.EffectivePlace(policy.PlaceByName(order[0]))
	heading := math.Atan2(goal0.Y-sy, goal0.X-sx) + rng.Uniform(-75*math.Pi/180, 75*math.Pi/180)
	pose := Pose{sx, sy, heading}
	var pol policy.Policy
	var out []Result
	for leg := 0; leg < legs; leg++ {
		goal := policy.EffectivePlace(policy.PlaceByName(order[leg%len(order)]))
		if sg, ok := pol.(interface{ SetGoal(string) }); ok {
			sg.SetGoal(goal.Name)
		} else {
			pol = factory(goal.Name)
			if lm, ok := pol.(interface{ SetLoopMode() }); ok {
				lm.SetLoopMode()
			}
		}
		r := RunEpisode(pol, pose, goal, rng)
		r.Route = "->" + goal.Name
		out = append(out, r)
		pose = r.End
		if r.Outcome != "success" {
			break
		}
	}
	return out
}
