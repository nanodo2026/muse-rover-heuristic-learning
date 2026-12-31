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

func newPF(goalName string, placePrior bool, sigma, roughen float64) *V20 {
	p := &V20{goal: EffectivePlace(PlaceByName(goalName)), fallback: NewV17(),
		steer: SteerCentre, lastPlan: -99, rngState: 0xC0FFEE,
		placePrior: placePrior, sigma: sigma, roughen: roughen}
	starts := [][2]float64{{32, 175}, {203, 63}, {262, 136}, {64, 306}}
	for len(p.parts) < nParticles {
		var x, y float64
		if placePrior && len(p.parts) < nParticles*4/5 {
			st := starts[len(p.parts)%len(starts)]
			x, y = st[0]+p.gauss(3), st[1]+p.gauss(3)
		} else {
			x = p.uniform(28, Bounds.X1-28)
			y = p.uniform(28, Bounds.Y1-28)
		}
		if Clearance(x, y) < CarRadius-1 {
			continue
		}
		p.parts = append(p.parts, particle{x, y, p.uniform(-math.Pi, math.Pi), 1.0 / nParticles})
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
		for c := 0; c < len(obs.ColumnsBaseRow); c += 3 {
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
			ll -= 0.5 * d * d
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
			for {
				pt.x = p.uniform(28, Bounds.X1-28)
				pt.y = p.uniform(28, Bounds.Y1-28)
				if Clearance(pt.x, pt.y) >= CarRadius {
					break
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
	p.fallback = NewV17()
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
	// Planner gate is wider than the full-speed gate: near furniture the
	// bearing-only fallback is more dangerous than a planner working
	// from a moderately uncertain pose at crawl speed (loop leg
	// sofa->wall died this way: spread 19 after retarget, fallback
	// servoed east into the round table).
	plannerOK := spread < 32 && headSpread < 45
	goalDist := math.Hypot(p.goal.X-estX, p.goal.Y-estY)
	var steer, speed float64
	switch {
	case obs.TargetVisible && obs.TargetAngSize >= 105 && p.stageIdx >= len(p.stages):
		steer, speed = SteerCentre, 0
	case localised && goalDist < 6 && p.stageIdx >= len(p.stages):
		steer, speed = SteerCentre, 0
	case !plannerOK:
		steer, speed = p.fallback.Step(obs)
		speed = math.Min(speed, 6)
	default:
		if p.path == nil || obs.T-p.lastPlan > 2.0 {
			if p.arcGuard {
				tx, ty := p.goal.X, p.goal.Y
				if p.stageIdx < len(p.stages) {
					tx, ty = p.stages[p.stageIdx][0], p.stages[p.stageIdx][1]
				}
				p.path = planHybrid(estX, estY, estPhi, tx, ty, math.NaN())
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
		}
		if !localised {
			speed = math.Min(speed, 5)
		}
		// final marker servo when close and visible
		if obs.TargetVisible && goalDist < 35 && p.stageIdx >= len(p.stages) {
			steer = SteerCentre - clamp(obs.TargetBearing/30, -1, 1)*SteerFull
		}
		p.steer += 0.55 * (steer - p.steer)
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
		if arcClear(steer) < 29.5 {
			alt := SteerCentre + SteerFull
			if steer > SteerCentre {
				alt = SteerCentre - SteerFull
			}
			if arcClear(alt) > arcClear(steer)+3 {
				steer = alt
				speed = math.Min(speed, 5)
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
	p.lastSteer, p.lastSpeed = steer, speed
	return steer, speed
}
