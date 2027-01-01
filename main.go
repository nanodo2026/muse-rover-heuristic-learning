// Command muse-rover-heuristic evaluates driving policies in simulation.
//
//	go run . -policy v17 -n 100 -seed0 200 -heading perturb75
//	go run . -policy v17 -n 100 -seed0 200 -heading uniform -fov 60
//	go run . -policy v20 -loop -trials 20 -legs 8
package main

import (
	"encoding/json"
	"flag"
	"fmt"
	"math"
	"os"

	"muse-rover-heuristic/policy"
	"muse-rover-heuristic/sim"
)

func factory(name string) func(string) policy.Policy {
	switch name {
	case "v17":
		return func(string) policy.Policy { return policy.NewV17() }
	case "v20":
		return func(goal string) policy.Policy { return policy.NewV20(goal) }
	case "v21":
		return func(goal string) policy.Policy { return policy.NewV21(goal) }
	case "v22":
		return func(goal string) policy.Policy { return policy.NewV22(goal) }
	case "v23":
		return func(goal string) policy.Policy { return policy.NewV23(goal) }
	case "v24":
		return func(goal string) policy.Policy { return policy.NewV24(goal) }
	case "v25":
		return func(goal string) policy.Policy { return policy.NewV25(goal) }
	case "v26":
		return func(goal string) policy.Policy { return policy.NewV26(goal) }
	case "v27":
		return func(goal string) policy.Policy { return policy.NewV27(goal) }
	case "v28":
		return func(goal string) policy.Policy { return policy.NewV28(goal) }
	case "v29":
		return func(goal string) policy.Policy { return policy.NewV29(goal) }
	case "v30":
		return func(goal string) policy.Policy { return policy.NewV30(goal) }
	case "v31":
		return func(goal string) policy.Policy { return policy.NewV31(goal) }
	case "v32":
		return func(goal string) policy.Policy { return policy.NewV32(goal) }
	case "v33":
		return func(goal string) policy.Policy { return policy.NewV33(goal) }
	case "v34":
		return func(goal string) policy.Policy { return policy.NewV34(goal) }
	case "v35":
		return func(goal string) policy.Policy { return policy.NewV35(goal) }
	case "v36":
		return func(goal string) policy.Policy { return policy.NewV36(goal) }
	case "v37":
		return func(goal string) policy.Policy { return policy.NewV37(goal) }
	case "v38":
		return func(goal string) policy.Policy { return policy.NewV38(goal) }
	case "v39":
		return func(goal string) policy.Policy { return policy.NewV39(goal) }
	case "v40":
		return func(goal string) policy.Policy { return policy.NewV40(goal) }
	case "v41":
		return func(goal string) policy.Policy { return policy.NewV41(goal) }
	case "v42":
		return func(goal string) policy.Policy { return policy.NewV42(goal) }
	case "v43":
		return func(goal string) policy.Policy { return policy.NewV43(goal) }
	case "v44":
		return func(goal string) policy.Policy { return policy.NewV44(goal) }
	case "v45":
		return func(goal string) policy.Policy { return policy.NewV45(goal) }
	case "v46":
		return func(goal string) policy.Policy { return policy.NewV46(goal) }
	case "v47":
		return func(goal string) policy.Policy { return policy.NewV47(goal) }
	case "v48":
		return func(goal string) policy.Policy { return policy.NewV48(goal) }
	case "v49":
		return func(goal string) policy.Policy { return policy.NewV49(goal) }
	case "v50":
		return func(goal string) policy.Policy { return policy.NewV50(goal) }
	case "v51":
		return func(goal string) policy.Policy { return policy.NewV51(goal) }
	case "v52":
		return func(goal string) policy.Policy { return policy.NewV52(goal) }
	case "v53":
		return func(goal string) policy.Policy { return policy.NewV53(goal) }
	case "v54":
		return func(goal string) policy.Policy { return policy.NewV54(goal) }
	case "v55":
		return func(goal string) policy.Policy { return policy.NewV55(goal) }
	case "v56":
		return func(goal string) policy.Policy { return policy.NewV56(goal) }
	case "v57":
		return func(goal string) policy.Policy { return policy.NewV57(goal) }
	case "v58":
		return func(goal string) policy.Policy { return policy.NewV58(goal) }
	case "v59":
		return func(goal string) policy.Policy { return policy.NewV59(goal) }
	case "v60":
		return func(goal string) policy.Policy { return policy.NewV60(goal) }
	case "v61":
		return func(goal string) policy.Policy { return policy.NewV61(goal) }
	case "v62":
		return func(goal string) policy.Policy { return policy.NewV62(goal) }
	default:
		fmt.Fprintln(os.Stderr, "unknown policy", name)
		os.Exit(2)
		return nil
	}
}

func main() {
	pol := flag.String("policy", "v17", "policy version")
	n := flag.Int("n", 100, "episodes")
	seed0 := flag.Int64("seed0", 0, "first seed")
	heading := flag.String("heading", "perturb75", "perturb75|uniform")
	fov := flag.Float64("fov", policy.FOVDeg, "horizontal FOV deg (60 = Python round)")
	loop := flag.Bool("loop", false, "frank loop route door->sofa->wall->long_table")
	trials := flag.Int("trials", 20, "loop trials")
	legs := flag.Int("legs", 8, "legs per loop trial")
	jsonOut := flag.String("json", "", "write summary json")
	person := flag.String("person", "", "dynamic obstacle scenario: standing|crossing")
	curveJSON := flag.String("curvejson", "", "write loop reference curve JSON (draw first, then walk)")
	loopJSON := flag.String("loopjson", "", "write one loop trial trajectory+heading JSON")
	obsNoise := flag.Float64("obsnoise", 1, "perturbation: observation noise multiplier")
	rowBias := flag.Float64("rowbias", 0, "perturbation: base-row bias")
	colDrop := flag.Float64("coldrop", 0, "perturbation: column dropout prob")
	segFF := flag.Float64("segfalsefree", 0, "perturbation: false-free column prob")
	steerBias := flag.Float64("steerbias", 0, "perturbation: steering bias PWM")
	speedScale := flag.Float64("speedscale", 1, "perturbation: speed scale")
	imuBias := flag.Float64("imubias", 1, "perturbation: IMU bias multiplier")
	fails := flag.Int("fails", 10, "failures to print")
	flag.Parse()

	sim.FOVDeg = *fov
	sim.Pert = sim.Perturb{ObsNoise: *obsNoise, RowBias: *rowBias, ColDrop: *colDrop,
		SegFalseFree: *segFF, SteerBiasPWM: *steerBias, SpeedScale: *speedScale, IMUBiasScale: *imuBias}
	f := factory(*pol)
	if *curveJSON != "" {
		writeCurveJSON(*curveJSON)
		return
	}
	if *loopJSON != "" {
		res := sim.RunLoopTrial(f, *seed0, *legs)
		type legJSON struct {
			Route    string       `json:"route"`
			Outcome  string       `json:"outcome"`
			Traj     [][2]float64 `json:"traj"`
			Headings []float64    `json:"headings_rad"`
			MinClear float64      `json:"min_clear_cm"`
			Frames   []sim.Frame  `json:"frames"`
		}
		var legsOut []legJSON
		for _, r := range res {
			legsOut = append(legsOut, legJSON{r.Route, r.Outcome, r.Traj, r.Headings, r.MinClearCm, r.Frames})
			fmt.Println(r.Route, r.Outcome, "points", len(r.Traj))
		}
		b, _ := json.MarshalIndent(legsOut, "", " ")
		os.WriteFile(*loopJSON, b, 0644)
		fmt.Println("wrote", *loopJSON)
		return
	}
	if *person != "" {
		sim.EvaluatePerson(f, *trials, *seed0, *person)
		return
	}
	if *loop {
		sim.EvaluateLoop(f, *trials, *legs, *seed0)
		return
	}
	sum, _ := sim.Evaluate(f, *n, *seed0, *heading, *fails)
	if *jsonOut != "" {
		b, _ := json.MarshalIndent(sum, "", "  ")
		os.WriteFile(*jsonOut, b, 0644)
		fmt.Println("wrote", *jsonOut)
	}
}

// writeCurveJSON emits the nominal four-place loop reference curve:
// dense tangent-heading poses per leg, planned before walking
// (frank 2026-12-31 23:19). Sofa leg includes the straight
// pocket-escape reverse segment, then a forward arc curve.
func writeCurveJSON(path string) {
	order := []string{"sofa_side", "wall_side", "long_table_side", "door"}
	door := policy.EffectivePlace(policy.PlaceByName("door"))
	sofa := policy.EffectivePlace(policy.PlaceByName("sofa_side"))
	x, y := door.X, door.Y
	phi := math.Atan2(sofa.Y-y, sofa.X-x)
	type seg struct {
		Leg   string       `json:"leg"`
		Kind  string       `json:"kind"` // curve | reverse
		Poses [][3]float64 `json:"poses_xy_headingrad"`
	}
	var segs []seg
	for li, name := range order {
		goal := policy.EffectivePlace(policy.PlaceByName(name))
		// turn in place at the place, align toward the goal, then
		// drive the curve (sofa departure reverses out first, below)
		if !(name == "wall_side" && y < 100) {
			phi = math.Atan2(goal.Y-y, goal.X-x)
			segs = append(segs, seg{name, "turn_in_place", [][3]float64{{x, y, phi}}})
		}
		_ = li
		arrivePhi := math.NaN()
		if name == "sofa_side" {
			arrivePhi = -math.Pi / 2 // head south into pocket, reverse out north
		}
		curve := policy.PlanCurveArrive(x, y, phi, goal.X, goal.Y, arrivePhi)
		if curve == nil {
			// pocket escape: reverse straight opposite heading
			var rev [][3]float64
			rx, ry := x, y
			for d := 0.0; d <= 90; d += 5 {
				rev = append(rev, [3]float64{rx, ry, phi})
				rx -= 5 * math.Cos(phi)
				ry -= 5 * math.Sin(phi)
				if ry >= 145 && name == "wall_side" {
					break
				}
			}
			segs = append(segs, seg{name, "reverse", rev})
			x, y = rx, ry
			curve = policy.PlanCurveArrive(x, y, phi, goal.X, goal.Y, arrivePhi)
		}
		if curve == nil {
			fmt.Println("no curve to", name)
			continue
		}
		segs = append(segs, seg{name, "curve", curve})
		last := curve[len(curve)-1]
		x, y, phi = last[0], last[1], last[2]
		fmt.Printf("curve ->%s points=%d end=(%.0f,%.0f) heading=%.0fdeg\n", name, len(curve), x, y, phi*180/math.Pi)
	}
	b, _ := json.MarshalIndent(segs, "", " ")
	os.WriteFile(path, b, 0644)
	fmt.Println("wrote", path)
}
