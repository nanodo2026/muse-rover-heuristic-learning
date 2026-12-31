package policy

import (
	"fmt"
	"math"
	"testing"
)

// Oracle ceiling: for each start place and heading (15 deg steps),
// does hybrid A* (clearance 28.6) find a forward-only path to any
// other place? Estimates the uniform-protocol ceiling.
func TestOracleCeiling(t *testing.T) {
	for _, sp := range Places {
		s := EffectivePlace(sp)
		feas := 0
		var infeas []int
		for deg := -180; deg < 180; deg += 15 {
			ok := false
			for _, gp := range Places {
				if gp.Name == sp.Name {
					continue
				}
				g := EffectivePlace(gp)
				if planHybridClear(s.X, s.Y, float64(deg)*math.Pi/180, g.X, g.Y, math.NaN(), 28.6) != nil {
					ok = true
					break
				}
			}
			if ok {
				feas++
			} else {
				infeas = append(infeas, deg)
			}
		}
		fmt.Printf("ORACLE %s feasible headings %d/24 infeasible %v\n", sp.Name, feas, infeas)
	}
}
