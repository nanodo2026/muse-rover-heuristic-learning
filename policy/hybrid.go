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
	key := func(x, y, phi float64) int {
		cx := int(x / hybCell)
		cy := int(y / hybCell)
		hb := int(math.Mod(phi+2*math.Pi, 2*math.Pi) / (2 * math.Pi / hybHeadBin))
		return (cy*64+cx)*hybHeadBin + hb
	}
	heur := func(x, y float64) float64 { return math.Hypot(gx-x, gy-y) }
	nodes := []hybNode{{sx, sy, sphi, 0, heur(sx, sy), -1, 0}}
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
			(math.IsNaN(arrivePhi) || math.Abs(WrapAngle(cur.phi-arrivePhi)) < 0.65) {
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
				ng += 2 // mild turn penalty
			}
			if c := Clearance(x, y); c < 48 {
				ng += (48 - c) * 1.5 // prefer open water over wall-hugging
			}
			kk := key(x, y, phi)
			if bg, seen := bestG[kk]; seen && ng >= bg {
				continue
			}
			bestG[kk] = ng
			nd := hybNode{x, y, phi, ng, ng + heur(x, y), cur.idx, len(nodes)}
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
	var rev [][2]float64
	for i := goalIdx; i >= 0; i = nodes[i].parent {
		rev = append(rev, [2]float64{nodes[i].x, nodes[i].y})
	}
	path := make([][2]float64, len(rev))
	for i, pt := range rev {
		path[len(rev)-1-i] = pt
	}
	return path
}

// DebugPlan is for offline planner inspection in tests/debug tools.
func DebugPlan(sx, sy, sphi, gx, gy float64) [][2]float64 {
	return planHybrid(sx, sy, sphi, gx, gy, math.NaN())
}

func DebugPlan2(sx, sy, sphi, gx, gy, arrivePhi float64) [][2]float64 {
	return planHybrid(sx, sy, sphi, gx, gy, arrivePhi)
}
