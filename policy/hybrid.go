package policy

import (
	"container/heap"
	"fmt"
	"math"
	"os"
)

// Hybrid A* over (x, y, heading) with forward arc primitives at the
// car's real turn radius. Pure pursuit on a geometric path does not
// know the car cannot turn in place; departing a furniture-hugging
// place heading the wrong way, it arcs into furniture. Planning with
// the arc primitives makes the departure manoeuvre explicit: the
// planner itself chooses the big forward arc (frank: no reversing,
// large-angle arc turn) that stays clear.
const (
	hybCell    = 8.0
	hybHeadBin = 16
	hybArcLen  = 24.0
	hybClear   = 29.5
)

type hybNode struct {
	x, y, phi float64
	g, f      float64
	parent    int
	idx       int
	curv      float64 // curvature of primitive from parent
}

type hybHeap []hybNode

func (h hybHeap) Len() int            { return len(h) }
func (h hybHeap) Less(i, j int) bool  { return h[i].f < h[j].f }
func (h hybHeap) Swap(i, j int)       { h[i], h[j] = h[j], h[i] }
func (h *hybHeap) Push(v interface{}) { *h = append(*h, v.(hybNode)) }
func (h *hybHeap) Pop() interface{} {
	old := *h
	n := old[len(old)-1]
	*h = old[:len(old)-1]
	return n
}

func planHybrid(sx, sy, sphi, gx, gy, arrivePhi float64) [][2]float64 {
	return planHybridClear(sx, sy, sphi, gx, gy, arrivePhi, hybClear)
}

func planHybridClear(sx, sy, sphi, gx, gy, arrivePhi, clearMargin float64) [][2]float64 {
	poses := planHybridPoses(sx, sy, sphi, gx, gy, arrivePhi, clearMargin)
	if poses == nil {
		return nil
	}
	path := make([][2]float64, len(poses))
	for i, q := range poses {
		path[i] = [2]float64{q[0], q[1]}
	}
	return path
}

// planHybridPoses is planHybridClear returning the full drivable
// curve: dense poses (x, y, heading) every ~4 cm rolled out from the
// arc primitives, heading tangent to the curve everywhere. This is
// the curve frank asked to draw first and then walk (2026-12-31
// 23:19): no corner cutting, no heading/trajectory mismatch.
type hybParams struct{ turnPen, clearPen, arriveTol float64 }

var hybDefault = hybParams{2, 1.5, 0.65}
var hybFigure = hybParams{4, 1.0, 0.4}

func planHybridPoses(sx, sy, sphi, gx, gy, arrivePhi, clearMargin float64) [][3]float64 {
	return planHybridPosesP(sx, sy, sphi, gx, gy, arrivePhi, clearMargin, hybDefault)
}

func planHybridPosesP(sx, sy, sphi, gx, gy, arrivePhi, clearMargin float64, prm hybParams) [][3]float64 {
	key := func(x, y, phi float64) int {
		cx := int(x / hybCell)
		cy := int(y / hybCell)
		hb := int(math.Mod(phi+2*math.Pi, 2*math.Pi) / (2 * math.Pi / hybHeadBin))
		return (cy*64+cx)*hybHeadBin + hb
	}
	heur := func(x, y float64) float64 { return math.Hypot(gx-x, gy-y) }
	nodes := []hybNode{{sx, sy, sphi, 0, heur(sx, sy), -1, 0, 0}}
	open := &hybHeap{nodes[0]}
	heap.Init(open)
	bestG := map[int]float64{key(sx, sy, sphi): 0}
	goalIdx := -1
	// arc primitives: curvature full-left, half-left, straight, half-right, full-right
	curvs := []float64{1 / TurnRadius, 0.5 / TurnRadius, 0, -0.5 / TurnRadius, -1 / TurnRadius}
	// note: phi clockwise-positive, left turn decreases phi, so left
	// curvature is negative in phi terms; sign handled below.
	for open.Len() > 0 && len(nodes) < 60000 {
		cur := heap.Pop(open).(hybNode)
		if math.Hypot(cur.x-gx, cur.y-gy) <= 9 &&
			(math.IsNaN(arrivePhi) || math.Abs(WrapAngle(cur.phi-arrivePhi)) < prm.arriveTol) {
			goalIdx = cur.idx
			break
		}
		if bg, ok := bestG[key(cur.x, cur.y, cur.phi)]; ok && cur.g > bg+1 {
			continue
		}
		for _, k := range curvs {
			// k>0 means left arc: dphi = -k*len
			x, y, phi := cur.x, cur.y, cur.phi
			ok := true
			steps := 6
			for s := 0; s < steps; s++ {
				dphi := -k * (hybArcLen / float64(steps))
				mid := phi + dphi/2
				x += (hybArcLen / float64(steps)) * math.Cos(mid)
				y += (hybArcLen / float64(steps)) * math.Sin(mid)
				phi = WrapAngle(phi + dphi)
				need := clearMargin
				if math.Hypot(x-gx, y-gy) <= 14 {
					need = CarRadius + 0.5
				}
				if Clearance(x, y) < need {
					ok = false
					break
				}
			}
			if !ok {
				continue
			}
			ng := cur.g + hybArcLen
			if k != 0 {
				ng += prm.turnPen
			}
			if c := Clearance(x, y); c < 48 {
				ng += (48 - c) * prm.clearPen // prefer open water
			}
			kk := key(x, y, phi)
			if bg, seen := bestG[kk]; seen && ng >= bg {
				continue
			}
			bestG[kk] = ng
			nd := hybNode{x, y, phi, ng, ng + heur(x, y), cur.idx, len(nodes), k}
			nodes = append(nodes, nd)
			heap.Push(open, nd)
		}
	}
	if os.Getenv("POLICY_DEBUG") != "" {
		fmt.Printf("  [hybrid] nodes=%d goalIdx=%d\n", len(nodes), goalIdx)
	}
	if goalIdx < 0 {
		return nil
	}
	var chain []hybNode
	for i := goalIdx; i >= 0; i = nodes[i].parent {
		chain = append(chain, nodes[i])
	}
	for i, j := 0, len(chain)-1; i < j; i, j = i+1, j-1 {
		chain[i], chain[j] = chain[j], chain[i]
	}
	poses := [][3]float64{{chain[0].x, chain[0].y, chain[0].phi}}
	for ci := 1; ci < len(chain); ci++ {
		x, y, phi := chain[ci-1].x, chain[ci-1].y, chain[ci-1].phi
		k := chain[ci].curv
		steps := 6
		for st := 0; st < steps; st++ {
			dphi := -k * (hybArcLen / float64(steps))
			mid := phi + dphi/2
			x += (hybArcLen / float64(steps)) * math.Cos(mid)
			y += (hybArcLen / float64(steps)) * math.Sin(mid)
			phi = WrapAngle(phi + dphi)
			poses = append(poses, [3]float64{x, y, phi})
		}
	}
	return poses
}

// PlanCurve is the exported curve planner (offline figure + policy):
// dense tangent-heading poses from start pose to goal, or nil.
func PlanCurve(sx, sy, sphi, gx, gy float64) [][3]float64 {
	return planHybridPoses(sx, sy, sphi, gx, gy, math.NaN(), hybClear)
}

// PlanCurveArrive plans with a desired arrival heading (toward the
// next loop place), falling back to free arrival heading.
func PlanCurveArrive(sx, sy, sphi, gx, gy, arrivePhi float64) [][3]float64 {
	// curve-first mode: simple large arcs, not wandering loops
	if c := planHybridPosesP(sx, sy, sphi, gx, gy, arrivePhi, hybClear, hybFigure); c != nil {
		return c
	}
	return planHybridPosesP(sx, sy, sphi, gx, gy, math.NaN(), hybClear, hybFigure)
}

// PlanCurvePolicy is PlanCurveArrive for the driving policy (same
// simple-arc cost); arrivePhi may be NaN.
func PlanCurvePolicy(sx, sy, sphi, gx, gy, arrivePhi float64) [][3]float64 {
	// default planner cost (v50 tuning 100/100 perturb75); the
	// figure planner above uses stronger turn penalty for drawing.
	// Clearance margin 33 cm (v55): loop leg long_table->door cut
	// the west wall under PID tracking error; fall back to 29.5.
	if c := planHybridPoses(sx, sy, sphi, gx, gy, arrivePhi, 33); c != nil {
		return c
	}
	if c := planHybridPoses(sx, sy, sphi, gx, gy, arrivePhi, hybClear); c != nil {
		return c
	}
	if !math.IsNaN(arrivePhi) {
		return planHybridPoses(sx, sy, sphi, gx, gy, math.NaN(), hybClear)
	}
	return nil
}

// DebugPlan is for offline planner inspection in tests/debug tools.
func DebugPlan(sx, sy, sphi, gx, gy float64) [][2]float64 {
	return planHybrid(sx, sy, sphi, gx, gy, math.NaN())
}

func DebugPlan2(sx, sy, sphi, gx, gy, arrivePhi float64) [][2]float64 {
	return planHybrid(sx, sy, sphi, gx, gy, arrivePhi)
}
