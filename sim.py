"""Office simulation + simulated monocular camera / IMU observations.

INPUT CONSTRAINT (the point of this experiment):
The policy NEVER sees ground-truth pose or global coordinates. Its only
inputs are
  1. a simulated monocular RGB observation, and
  2. an IMU yaw-rate reading.
Ground truth is used only inside this file to step the physics and to
judge collision / success.

The "camera" is an honest geometric projection, NOT a rendered image:
  - 60 deg horizontal FOV (camera spec in rover-sim-floorplan), forward.
  - Target marker (30 cm wide, e.g. the globe): if unoccluded and inside
    the FOV, the observation carries its bearing and angular size.
    The policy uses bearing and apparent size (and its growth) directly.
  - Obstacles: 61 image columns across the FOV. For each column that hits
    an obstacle, the observation carries only where the obstacle's base
    edge sits in the image (row fraction 0=top .. 1=bottom). No depth of
    any kind is computed or handed to the policy: no depth camera, no
    learned depth model, not even geometric pseudo-depth. The policy
    decides directly from image bearings, apparent sizes and their
    change over time, plus the IMU. (A neural depth model would also
    violate the no-NN audit of the challenge.)
  - Perfect segmentation is assumed (every column is correctly labelled
    obstacle / free). Real RGB will be worse: texture, lighting, glass
    partitions (nearly invisible to both RGB segmentation and geometry)
    are NOT modelled. Results here are an upper bound, not a promise.
  - IMU: yaw rate with gaussian noise and a slowly drifting bias.
    No absolute heading, no magnetometer.

Scene: frank's home room as already mapped in rover-cloud-plan/planner.js
(317 x 350 cm, furniture rectangles, named places set 2026-12-26).
Task: place to place -- start at a random named place with a random
heading, drive to another named place (sofa<->wall, sofa<->long-table,
etc.), where a visual marker sits. One approximation: the door place
(20,175) is only 20 cm from the wall, inside the 28 cm car radius, so
starts there are shifted 12 cm into the room (x=32); the goal point and
10 cm tolerance are unchanged.
Vehicle: radius 28 cm, full-lock turn radius 24 cm, steering PWM centre
150 (>150 left, <150 right, on-car calibration confirmed 2026-12-31).
FORWARD ONLY (frank, 2026-12-31 17:01 EST): the camera faces one way, so
there is no reversing concept. Speed is clamped to >= 0 in run_episode;
the policy may only drive forward and steer. The kinematic model is
bicycle-like (heading change = curvature * speed), so turn-in-place is
NOT supported -- the tightest manoeuvre is a forward full-lock arc of
24 cm radius. Display note: floor-plan visualisations flip the plan
vertically (display layer only) so the sofa sits at bottom-left, the
way frank looks at his lab; internal coordinates here are unchanged.

Coordinates (ground truth only): cm, x east, y south (down on plan).
Heading phi from +x, positive clockwise. Left turn decreases phi.
"""
import math
import random

# --- scene (cm), home room from rover-cloud-plan/planner.js v4.0 ---
BOUNDS = (0.0, 0.0, 317.0, 350.0)
DESKS = [  # furniture rectangles (name, x0, y0, x1, y1)
    ("long_table", 138, 272, 317, 350),
    ("long_table_leg", 251, 222, 317, 272),
    ("sofa", 0, 0, 146, 104),
    ("round_table", 239, 0, 317, 83),
]
PLACES = {  # display cm, frank-set 2026-12-26
    "door": (20, 175),
    "long_table_side": (64, 306),
    "sofa_side": (211, 63),
    "wall_side": (262, 136),
}
START_SHIFT = {"door": (32, 175)}  # see approximation note above
GOAL_TOL = 10.0            # cm
CAR_RADIUS = 28.0
TURN_RADIUS = 24.0
MAX_CURVATURE = 1.0 / TURN_RADIUS
STEER_CENTRE = 150
STEER_FULL = 40            # PWM counts centre->full lock (110..190)
MAX_SPEED = 35.0           # cm/s
DT = 0.1
MAX_TIME = 90.0

# --- simulated camera / IMU ---
FOV_DEG = 60.0
N_COLS = 61                # one column per degree
CAM_HEIGHT = 50.0          # cm
MARKER_WIDTH = 30.0        # cm
MAX_RANGE = 900.0          # cm, beyond this nothing is reported
BEARING_NOISE_DEG = 0.5
SIZE_NOISE_REL = 0.04
ROW_NOISE = 0.01        # image-row fraction noise
VFOV_DEG = 45.0
IMU_NOISE_DEG_S = 0.5
IMU_BIAS0_DEG_S = 0.5      # initial bias std
IMU_BIAS_WALK = 0.02       # deg/s per sqrt(s)


def clearance(x, y):
    x0, y0, x1, y1 = BOUNDS
    m = min(x - x0, x1 - x, y - y0, y1 - y)
    for _, a, b, c, d in DESKS:
        dx = max(a - x, 0.0, x - c)
        dy = max(b - y, 0.0, y - d)
        dist = math.hypot(dx, dy) if (dx > 0 or dy > 0) else -min(x - a, c - x, y - b, d - y)
        m = min(m, dist)
    return m


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a <= -math.pi:
        a += 2 * math.pi
    return a


def _ray_hit(x, y, ang):
    """Distance to nearest desk/wall along a ray, or None beyond MAX_RANGE."""
    dx, dy = math.cos(ang), math.sin(ang)
    best = None
    x0, y0, x1, y1 = BOUNDS
    # walls
    for t, ok in (((x0 - x) / dx if dx < -1e-9 else None, True),
                  ((x1 - x) / dx if dx > 1e-9 else None, True),
                  ((y0 - y) / dy if dy < -1e-9 else None, True),
                  ((y1 - y) / dy if dy > 1e-9 else None, True)):
        if t is not None and t > 0 and (best is None or t < best):
            best = t
    for _, a, b, c, d in DESKS:
        tmin, tmax = 0.0, float("inf")
        for p, dirv, lo, hi in ((x, dx, a, c), (y, dy, b, d)):
            if abs(dirv) < 1e-9:
                if p < lo or p > hi:
                    tmin = None
                    break
            else:
                t1, t2 = (lo - p) / dirv, (hi - p) / dirv
                if t1 > t2:
                    t1, t2 = t2, t1
                tmin = max(tmin, t1)
                tmax = min(tmax, t2)
                if tmin > tmax:
                    tmin = None
                    break
        if tmin is not None and tmin > 0 and (best is None or tmin < best):
            best = tmin
    if best is None or best > MAX_RANGE:
        return None
    return best


def observe(x, y, phi, yaw_rate_deg_s, rng, goal):
    """Build the policy's observation from ground truth. This is the ONLY
    channel from the world to the policy."""
    # target marker
    gx, gy = goal[0] - x, goal[1] - y
    gdist = math.hypot(gx, gy)
    bearing = wrap(math.atan2(gy, gx) - phi)
    target = None
    if abs(bearing) <= math.radians(FOV_DEG / 2) and gdist <= MAX_RANGE:
        hit = _ray_hit(x, y, phi + bearing)
        if hit is None or hit >= gdist - 1.0:  # unoccluded
            ang_size = 2 * math.atan((MARKER_WIDTH / 2) / max(gdist, 1.0))
            target = {
                "bearing_deg": math.degrees(bearing) + rng.gauss(0, BEARING_NOISE_DEG),
                "ang_size_deg": math.degrees(ang_size) * (1 + rng.gauss(0, SIZE_NOISE_REL)),
            }
    # obstacle columns: image-row of the obstacle base edge per column.
    # (Internally projected from geometry; the policy only sees the row.)
    columns = []
    for i in range(N_COLS):
        off = math.radians(-FOV_DEG / 2 + i * (FOV_DEG / (N_COLS - 1)))
        d = _ray_hit(x, y, phi + off)
        if d is None:
            columns.append(None)
        else:
            dep_deg = math.degrees(math.atan(CAM_HEIGHT / max(d, 1.0)))
            row = 0.5 + dep_deg / VFOV_DEG   # horizon at row 0.5
            columns.append(min(1.0, row + rng.gauss(0, ROW_NOISE)))
    return {
        "target": target,               # None if not visible
        "columns_base_row": columns,    # 61 entries, image row 0..1, None = free
        "col_bearings_deg": [-FOV_DEG / 2 + i * (FOV_DEG / (N_COLS - 1))
                             for i in range(N_COLS)],
        "imu_yaw_rate_deg_s": yaw_rate_deg_s,
    }


def sample_task(rng, heading_mode="uniform"):
    """Random start place -> random other place.
    heading_mode="uniform": heading uniform over 360 deg (hardest).
    heading_mode="perturb75": heading = direction to goal place plus a
    uniform +-75 deg perturbation (frank's wording: random heading
    perturbation; the car is placed roughly facing into the room)."""
    names = list(PLACES)
    start_name = rng.choice(names)
    goal_name = rng.choice([n for n in names if n != start_name])
    sx, sy = START_SHIFT.get(start_name, PLACES[start_name])
    gx, gy = PLACES[goal_name]
    if heading_mode == "perturb75":
        heading = math.atan2(gy - sy, gx - sx) + rng.uniform(
            -math.radians(75), math.radians(75))
    else:
        heading = rng.uniform(-math.pi, math.pi)
    start = (float(sx), float(sy), heading)
    return start, PLACES[goal_name], start_name, goal_name


def run_episode(policy, start, goal, rng):
    x, y, phi = start
    imu_bias = rng.gauss(0, IMU_BIAS0_DEG_S)
    yaw_rate = 0.0
    t = 0.0
    path = 0.0
    min_clear = clearance(x, y)
    outcome = "timeout"
    traj = [(x, y)]
    while t < MAX_TIME:
        if math.hypot(x - goal[0], y - goal[1]) <= GOAL_TOL:
            outcome = "success"
            break
        obs = observe(x, y, phi, yaw_rate + imu_bias + rng.gauss(0, IMU_NOISE_DEG_S), rng, goal)
        obs["t"] = t
        steer, speed = policy(obs)
        steer = max(STEER_CENTRE - STEER_FULL, min(STEER_CENTRE + STEER_FULL, steer))
        speed = max(0.0, min(MAX_SPEED, speed))  # forward only, no reversing
        kappa = -((steer - STEER_CENTRE) / STEER_FULL) * MAX_CURVATURE
        dphi = kappa * speed * DT
        mid = phi + dphi / 2
        x += speed * DT * math.cos(mid)
        y += speed * DT * math.sin(mid)
        phi = wrap(phi + dphi)
        yaw_rate = math.degrees(dphi / DT)
        imu_bias += rng.gauss(0, IMU_BIAS_WALK * math.sqrt(DT))
        path += abs(speed) * DT
        t += DT
        traj.append((x, y))
        c = clearance(x, y)
        min_clear = min(min_clear, c)
        if c < CAR_RADIUS:
            outcome = "collision"
            break
    return {"outcome": outcome, "start": start, "goal": goal,
            "end": (x, y),
            "end_dist_cm": round(math.hypot(x - goal[0], y - goal[1]), 1),
            "time_s": round(t, 1), "path_len_cm": round(path, 1),
            "min_clearance_cm": round(min_clear, 1), "traj": traj}


def evaluate(policy_factory, n=100, seed0=0, verbose_failures=10, heading_mode="uniform"):
    results = []
    for i in range(n):
        rng = random.Random(seed0 + i)
        start, goal, sname, gname = sample_task(rng, heading_mode)
        r = run_episode(policy_factory(), start, goal, rng)
        r["seed"] = seed0 + i
        r["route"] = f"{sname}->{gname}"
        results.append(r)
    counts = {}
    for r in results:
        counts[r["outcome"]] = counts.get(r["outcome"], 0) + 1
    succ = [r for r in results if r["outcome"] == "success"]
    by_route = {}
    for r in results:
        a, b = by_route.setdefault(r["route"], [0, 0])
        by_route[r["route"]] = [a + (r["outcome"] == "success"), b + 1]
    summary = {"n": n, "seed0": seed0, "heading_mode": heading_mode, "counts": counts,
               "success_rate": round(len(succ) / n, 3),
               "collisions": counts.get("collision", 0),
               "timeouts": counts.get("timeout", 0),
               "mean_time_s_success": round(sum(r["time_s"] for r in succ) / len(succ), 1) if succ else None,
               "mean_path_cm_success": round(sum(r["path_len_cm"] for r in succ) / len(succ), 1) if succ else None,
               "by_route": {k: f"{v[0]}/{v[1]}" for k, v in sorted(by_route.items())}}
    print(f"n={n} seeds {seed0}..{seed0+n-1}  success {len(succ)}/{n} "
          f"({summary['success_rate']:.0%})  collisions {summary['collisions']}  "
          f"timeouts {summary['timeouts']}  mean_time_success "
          f"{summary['mean_time_s_success']}s  mean_path_success "
          f"{summary['mean_path_cm_success']}cm")
    print("  by route:", summary["by_route"])
    fails = [r for r in results if r["outcome"] != "success"]
    for r in fails[:verbose_failures]:
        sx, sy, sphi = r["start"]
        print(f"  FAIL seed={r['seed']} {r['route']} {r['outcome']} "
              f"heading={math.degrees(sphi):.0f}deg end=({r['end'][0]:.0f},{r['end'][1]:.0f}) "
              f"end_dist={r['end_dist_cm']}cm t={r['time_s']}s path={r['path_len_cm']}cm "
              f"min_clear={r['min_clearance_cm']}cm")
    if len(fails) > verbose_failures:
        print(f"  ... and {len(fails)-verbose_failures} more failures")
    return summary, results
