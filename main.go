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
	fails := flag.Int("fails", 10, "failures to print")
	flag.Parse()

	sim.FOVDeg = *fov
	f := factory(*pol)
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
