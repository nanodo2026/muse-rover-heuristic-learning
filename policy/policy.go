// Package policy is the Muse Autonomous Rover driving policy.
//
// This is the exact code intended to run on the nanodo board (Go firmware):
// the simulator imports this package unchanged, so what is iterated in
// simulation is what ships on the car. No translation step.
//
// Input constraint (frank, 2026-12-31, final): monocular grayscale vision
// + IMU only. Camera: 1/3-inch sensor, 3.6 mm lens, 64 deg horizontal FOV,
// 640x480 (downsampled to image columns before it reaches the policy).
// No depth of any kind, no neural network. Forward-only except
// pocket-escape reverse (frank, 2026-12-31 22:10 EST): the camera faces
// one way and the car drives forward, tightest manoeuvre a forward
// full-lock arc (24 cm radius); the one exception is a straight reverse
// out of a dead-end pocket / departure trap where no forward path
// exists (sofa_side: reverse ~82 cm to y>=145, then arc forward). The policy never sees ground-truth
// pose; its only inputs are the observation below and the commanded
// destination place name.
package policy

import "math"

const (
	SteerCentre = 150.0 // PWM centre; >150 left, <150 right (on-car calibration)
	SteerFull   = 40.0  // PWM counts centre -> full lock (110..190)
	MaxSpeed    = 10.0  // cm/s, frank 2026-12-31: car speed ~10 cm/s; slow helps vision react
	DT          = 0.1   // s, control period
	FOVDeg      = 64.0  // horizontal FOV, 1/3" sensor + 3.6 mm lens
	// Vertical FOV from 640x480 aspect: tan(V/2) = tan(H/2) * 480/640.
	VFOVDeg    = 50.2
	CarRadius  = 28.0 // cm
	TurnRadius = 24.0 // cm, full-lock forward arc
	CamHeight  = 50.0 // cm
	// TurnInPlaceDegS: frank 2026-12-31 23:19 -- at a place, adjust
	// heading in place (large arc / rotate), align to the curve
	// tangent, then drive forward. Encoded on the command interface
	// as speed 0 + full-lock steer (centre steer + speed 0 = hold).
	TurnInPlaceDegS = 25.0
)

// Observation is everything the policy may see, per control step.
// ColumnsBaseRow: one entry per image column across the FOV; value is the
// image row (0=top .. 1=bottom) of the obstacle base edge in that column,
// or -1 for free. This is what classical grayscale segmentation would
// deliver; the simulator projects it geometrically (perfect segmentation
// assumed -- real grayscale will be worse).
type Observation struct {
	T              float64 // s since episode start
	TargetVisible  bool
	TargetBearing  float64 // deg, + = target to the right of heading
	TargetAngSize  float64 // deg, apparent size of the 30 cm goal marker
	ColumnsBaseRow []float64
	ColBearingsDeg []float64
	IMUYawRateDegS float64 // + = turning right (clockwise from above)
}

// Policy decides steering PWM and speed (cm/s; negative only for the
// pocket-escape straight reverse, see above).
type Policy interface {
	Step(obs Observation) (steerPWM, speedCmS float64)
}

// --- known lab map (frank's lab, 317x350 cm) ---
// Display orientation (frank-confirmed, viz_sofa-bottom-left-1709.png):
// sofa bottom-left, L-shaped long table at top, wall side right-middle.
// Internal coordinates: cm, x east, y south on the internal plan; the
// display flip is a visualisation-layer concern only. Furniture and named
// places are from rover-cloud-plan/planner.js, places frank-set 2026-12-26.

type Rect struct {
	Name           string
	X0, Y0, X1, Y1 float64
}

var Bounds = Rect{"room", 0, 0, 317, 350}

var Furniture = []Rect{
	{"long_table", 138, 272, 317, 350},
	{"long_table_leg", 251, 222, 317, 272},
	{"sofa", 0, 0, 146, 104},
	{"round_table", 239, 0, 317, 83},
}

type Place struct {
	Name string
	X, Y float64
}

// Places in frank's loop order: door -> sofa -> wall -> long table -> door.
var Places = []Place{
	{"door", 20, 175},
	{"sofa_side", 211, 63},
	{"wall_side", 262, 136},
	{"long_table_side", 64, 306},
}

// EffectivePlace shifts places that sit inside the car radius from
// furniture/wall to the nearest feasible centre point. door (20,175) is
// 20 cm from the wall and sofa_side (211,63) is exactly 28 cm from the
// round table: with a 28 cm car radius, stopping/departing there is
// physically impossible forward-only (any eastward first step at
// sofa_side, or arriving within tolerance at door, is a collision by
// construction). The Python round had this protocol flaw (door/sofa
// routes ~0% for every policy); the Go round corrects it and says so.
// Tolerance (10 cm) is unchanged.
func EffectivePlace(p Place) Place {
	switch p.Name {
	case "door":
		return Place{p.Name, 32, 175}
	case "sofa_side":
		return Place{p.Name, 203, 63}
	}
	return p
}

func PlaceByName(name string) Place {
	for _, p := range Places {
		if p.Name == name {
			return p
		}
	}
	return Places[0]
}

// Clearance is distance from a point to the nearest wall/furniture (cm).
// Used by the simulator to judge collision and by map-aware policies for
// path planning against the known map. It is never fed ground truth:
// map-aware policies call it only on their own pose estimates.
func Clearance(x, y float64) float64 {
	m := math.Min(math.Min(x-Bounds.X0, Bounds.X1-x), math.Min(y-Bounds.Y0, Bounds.Y1-y))
	for _, r := range Furniture {
		dx := math.Max(math.Max(r.X0-x, 0), x-r.X1)
		dy := math.Max(math.Max(r.Y0-y, 0), y-r.Y1)
		var d float64
		if dx > 0 || dy > 0 {
			d = math.Hypot(dx, dy)
		} else {
			d = -math.Min(math.Min(x-r.X0, r.X1-x), math.Min(y-r.Y0, r.Y1-y))
		}
		m = math.Min(m, d)
	}
	return m
}

// RayHit returns distance to nearest wall/furniture along a ray from
// (x,y) at angle ang (rad, from +x, clockwise), or -1 beyond maxRange.
// Simulator uses it on ground truth; map-aware policies use it on pose
// hypotheses to predict what the camera columns should look like.
func RayHit(x, y, ang, maxRange float64) float64 {
	dx, dy := math.Cos(ang), math.Sin(ang)
	best := -1.0
	consider := func(t float64) {
		if t > 0 && (best < 0 || t < best) {
			best = t
		}
	}
	if dx < -1e-9 {
		consider((Bounds.X0 - x) / dx)
	}
	if dx > 1e-9 {
		consider((Bounds.X1 - x) / dx)
	}
	if dy < -1e-9 {
		consider((Bounds.Y0 - y) / dy)
	}
	if dy > 1e-9 {
		consider((Bounds.Y1 - y) / dy)
	}
	for _, r := range Furniture {
		tmin, tmax := 0.0, math.Inf(1)
		ok := true
		for axis := 0; axis < 2; axis++ {
			p, dirv, lo, hi := x, dx, r.X0, r.X1
			if axis == 1 {
				p, dirv, lo, hi = y, dy, r.Y0, r.Y1
			}
			if math.Abs(dirv) < 1e-9 {
				if p < lo || p > hi {
					ok = false
					break
				}
			} else {
				t1, t2 := (lo-p)/dirv, (hi-p)/dirv
				if t1 > t2 {
					t1, t2 = t2, t1
				}
				tmin = math.Max(tmin, t1)
				tmax = math.Min(tmax, t2)
				if tmin > tmax {
					ok = false
					break
				}
			}
		}
		if ok {
			consider(tmin)
		}
	}
	if best < 0 || best > maxRange {
		return -1
	}
	return best
}

func WrapAngle(a float64) float64 {
	for a > math.Pi {
		a -= 2 * math.Pi
	}
	for a <= -math.Pi {
		a += 2 * math.Pi
	}
	return a
}

func clamp(v, lo, hi float64) float64 { return math.Max(lo, math.Min(hi, v)) }
