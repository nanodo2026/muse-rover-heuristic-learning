package policy

import "math"

// V17 is the equivalent Go port of Python policy_v17.py (the final Python
// policy: held-out 46% perturb75 / 33% uniform at 60 deg FOV). Visual
// servo + image-space obstacle-mass avoidance + IMU-bounded forward scan
// when the target is not visible. No map, no localisation.
type V17 struct {
	steer      float64
	seen       bool
	lastSeenT  float64
	scanDir    float64 // 0 = not scanning
	scanTurned float64
}

func NewV17() *V17 { return &V17{steer: SteerCentre, lastSeenT: -99} }

func obstacleCues(obs Observation) (massLeft, massRight, centreRow float64) {
	for i, row := range obs.ColumnsBaseRow {
		if row < 0 {
			continue
		}
		b := obs.ColBearingsDeg[i]
		w := math.Max(0, row-0.62) * (1 - math.Abs(b)/45)
		if b < 0 {
			massLeft += w
		} else if b > 0 {
			massRight += w
		}
		if math.Abs(b) <= 8 {
			centreRow = math.Max(centreRow, row)
		}
	}
	return
}

func (p *V17) Step(obs Observation) (float64, float64) {
	if obs.TargetVisible && obs.TargetAngSize >= 110 {
		return SteerCentre, 0
	}
	if obs.TargetVisible {
		p.seen = true
		p.lastSeenT = obs.T
		p.scanDir = 0
		p.scanTurned = 0
	}
	massLeft, massRight, centreRow := obstacleCues(obs)
	avoidDeg := clamp((massLeft-massRight)*18, -45, 45)
	if obs.TargetVisible && obs.TargetAngSize > 18 {
		fade := math.Max(0, 1-(obs.TargetAngSize-18)/20)
		avoidDeg *= fade
	}
	var desiredDeg float64
	switch {
	case obs.TargetVisible:
		desiredDeg = obs.TargetBearing + avoidDeg
	case !p.seen || obs.T-p.lastSeenT > 2.5:
		// departure / long loss: forward scan, IMU-bounded sweep
		if p.scanDir == 0 {
			if p.seen {
				p.scanDir = -1
			} else if massLeft > massRight {
				p.scanDir = 1
			} else {
				p.scanDir = -1
			}
			p.scanTurned = 0
		}
		p.scanTurned += obs.IMUYawRateDegS * DT * p.scanDir
		if p.scanTurned > 80 {
			p.scanDir = -p.scanDir
			p.scanTurned = 0
		}
		desiredDeg = 55 * p.scanDir
	default:
		desiredDeg = -35 + avoidDeg // brief occlusion: gentle left sweep
	}
	err := desiredDeg * math.Pi / 180
	steer := SteerCentre - clamp(err/(math.Pi/6), -1, 1)*SteerFull
	speed := 10.0 // frank: ~10 cm/s
	switch {
	case centreRow > 0.95:
		speed = 6
	case centreRow > 0.85:
		speed = 10
	case centreRow > 0.75:
		speed = 13
	}
	if obs.TargetVisible {
		switch {
		case obs.TargetAngSize > 75:
			speed = math.Min(speed, 3.5)
		case obs.TargetAngSize > 45:
			speed = math.Min(speed, 5)
		case obs.TargetAngSize > 20:
			speed = math.Min(speed, 8)
		}
	} else {
		speed = math.Min(speed, 7) // crawl while scanning
	}
	alpha := 0.45
	if obs.TargetVisible && obs.TargetAngSize > 25 {
		alpha = 0.75
	}
	p.steer += alpha * (steer - p.steer)
	return p.steer, speed
}
