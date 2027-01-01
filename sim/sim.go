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

func observe(p Pose, yawRateDegS float64, rng *RNG, goal policy.Place) policy.Observation {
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
		if hit < 0 || hit >= gdist-1 {
			angSize := 2 * math.Atan((MarkerW/2)/math.Max(gdist, 1))
			obs.TargetVisible = true
			obs.TargetBearing = bearing*180/math.Pi + rng.Gauss(0, BearingSD)
			obs.TargetAngSize = angSize * 180 / math.Pi * (1 + rng.Gauss(0, SizeRelSD))
		}
	}
	for i := 0; i < NCols; i++ {
		offDeg := -FOVDeg/2 + float64(i)*(FOVDeg/(NCols-1))
		obs.ColBearingsDeg[i] = offDeg
		d := policy.RayHit(p.X, p.Y, p.Phi+offDeg*math.Pi/180, MaxRange)
		if d < 0 {
			obs.ColumnsBaseRow[i] = -1
		} else {
			depDeg := math.Atan(policy.CamHeight/math.Max(d, 1)) * 180 / math.Pi
			row := 0.5 + depDeg/vfovDeg()
			obs.ColumnsBaseRow[i] = math.Min(1, row+rng.Gauss(0, RowSD))
		}
	}
	return obs
}

type Result struct {
	Outcome    string // success | collision | timeout
	Route      string
	Seed       int64
	Start, End Pose
	Goal       policy.Place
	EndDistCm  float64
	TimeS      float64
	PathLenCm  float64
	MinClearCm float64
	Traj       [][2]float64
}

// RunEpisode drives one leg. The policy is told only the goal place name
// (via its constructor, by the caller); observations carry no pose.
func RunEpisode(pol policy.Policy, start Pose, goal policy.Place, rng *RNG) Result {
	p := start
	imuBias := rng.Gauss(0, IMUBiasSD)
	yawRate := 0.0
	t, path := 0.0, 0.0
	minClear := policy.Clearance(p.X, p.Y)
	outcome := "timeout"
	traj := [][2]float64{{p.X, p.Y}}
	for t < MaxTime {
		if math.Hypot(p.X-goal.X, p.Y-goal.Y) <= GoalTol {
			outcome = "success"
			break
		}
		obs := observe(p, yawRate+imuBias+rng.Gauss(0, IMUNoiseSD), rng, goal)
		obs.T = t
		steer, speed := pol.Step(obs)
		steer = math.Max(policy.SteerCentre-policy.SteerFull,
			math.Min(policy.SteerCentre+policy.SteerFull, steer))
		speed = math.Max(-policy.MaxSpeed, math.Min(policy.MaxSpeed, speed)) // forward, except pocket-escape reverse (frank 2026-12-31 22:10)
		kappa := -((steer - policy.SteerCentre) / policy.SteerFull) / policy.TurnRadius
		dphi := kappa * speed * policy.DT
		mid := p.Phi + dphi/2
		p.X += speed * policy.DT * math.Cos(mid)
		p.Y += speed * policy.DT * math.Sin(mid)
		p.Phi = policy.WrapAngle(p.Phi + dphi)
		yawRate = dphi / policy.DT * 180 / math.Pi
		imuBias += rng.Gauss(0, IMUBiasWalk*math.Sqrt(policy.DT))
		path += speed * policy.DT
		t += policy.DT
		traj = append(traj, [2]float64{p.X, p.Y})
		c := policy.Clearance(p.X, p.Y)
		minClear = math.Min(minClear, c)
		if c < policy.CarRadius {
			outcome = "collision"
			break
		}
	}
	return Result{
		Outcome: outcome, Start: start, End: p, Goal: goal,
		EndDistCm: math.Hypot(p.X-goal.X, p.Y-goal.Y),
		TimeS:     t, PathLenCm: path, MinClearCm: minClear, Traj: traj,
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
