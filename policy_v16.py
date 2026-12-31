"""Policy v16: candidate-bearing scoring (local heading choice).

v15 arrival slowing changed nothing (45/20): failures are path
geometry, grazing furniture corners mid-route. v16 replaces the
mass-offset avoidance (when target visible and not in arrival) with
candidate headings every 4 deg across the FOV, scored by
0.02*|candidate - target bearing| + 1.5*max(0, obstacle base row at
candidate - 0.62), smoothed over neighbouring columns. Pure image
space; no distance is computed.

(v15 notes follow.)
Policy v15: v14 + arrival precision.

v14: 45 perturb75 / 20 uniform. Routes to sofa_side and door still ~0:
goal places sit next to furniture, final approach grazes at 27.x cm.
v15: much slower final approach by apparent size (size>20: 8 cm/s,
>45: 5, >75: 3.5) and faster steering response when close
(low-pass 0.45 -> 0.75) so bearing tracking is tight at the goal.

(v14 notes follow.)
Policy v14: v12 + IMU-bounded scan sweep.

Scan direction tradeoff: freer-side scan (v12) perturb75 43/uniform 18;
fixed-left scan (v13) 35/27. v14 keeps freer-side initial direction but
integrates IMU yaw rate during a scan episode; after ~80 deg of turning
without seeing the target it flips scan direction (forward arc the
other way), so a wrong initial guess cannot turn the car a full circle
into furniture. IMU bias/noise are in the loop, as on the real board.

(v12 notes follow.)
Policy v12: v11 minus centre-break.

v11 still 38/18 with door->sofa 0/12 (v9: 9/12). The centre-break
(centre_row>0.96 -> hard steer to freer side) fires repeatedly on the
sofa_side approach, where the round table legitimately fills the
frame centre. Removed; restricted departure scan kept.

(v11 notes follow.)
Policy v11: v10 scan restricted to departure / long target loss.

v10 regressed (perturb75 39->38, uniform 25->15, door->sofa 9/12->0/12):
the full-lock scan also fired on brief occlusions mid-route and threw
the car off. v11: scan arc only before the target has ever been seen
(departure) or after >2.5 s without seeing it; brief losses keep the
v9 gentle left sweep. Centre-break kept for now.

(v10 notes follow.)
Policy v10: v9 + forward-only departure/search scan.

frank 2026-12-31 17:01: no reversing concept, camera faces one way;
speed >= 0 always (also clamped in sim). v9 failures: departures from
places next to furniture and blind search driving (target not visible
-> desired -35 deg at 9 cm/s) collide within seconds. v10: when the
target is not visible, arc at full lock toward the freer side
(less obstacle mass) at crawl speed -- a forward scan, the tightest
turn this model supports (no turn-in-place). When an obstacle base is
pinned near the image bottom dead ahead, steer hard toward the freer
side instead of servoing into it.

(v9 notes follow.)
Policy v9: v8 with obstacle-mass threshold reverted to 0.62 (ablation: the 0.80 threshold hurt perturb75, 39->34; arrival commit kept).

Policy v8: v6 + arrival commit + nearer obstacle focus.

Under the +-75 deg heading-perturbation protocol v6 scored 39%
(uniform heading: 25%). Failures concentrate on routes whose goal
place sits next to furniture (to sofa_side / door: near 0%): close to
the goal, obstacle avoidance keeps pushing the car away from the
furniture the goal is next to, and it grazes. v8:
- arrival commit: as the target marker's apparent size grows past
  18 deg, fade the avoidance offset to zero by 38 deg and servo
  straight in, slowing by apparent size;
- obstacle mass only counts columns with base row > 0.80 (nearer
  obstacles), instead of 0.62 (almost everything in the room).

(v6/v2 notes follow.)
Policy v6: v2 with slower pace and steering smoothing.

Ablations after v5 (50 seeds): v2 26%, v5 2%, v5-minus-escape 12% --
the reverse escape and target memory both hurt; obstacle base at the
image bottom is normal in a 3 m room (anything closer than ~92 cm),
not imminent contact. v6 keeps v2 avoidance, drops escape/memory, and
only changes pace: base speed 28->17 cm/s, tighter speed caps near
obstacles, avoidance gain 14->18, and low-pass steering so the car
stops oscillating into furniture edges (most v2 collisions grazed at
27.x cm clearance, just inside the 28 cm radius).

(v2 original notes follow.)
Policy v2: visual servo + image-space obstacle avoidance.

Pure geometry/control, monocular + IMU only, no depth of any kind.

What v1 failures showed (18% success, 82 collisions / 100 seeds):
named places sit next to furniture (sofa_side is exactly 28 cm from the
round table), so a random start heading often points straight at
furniture; and servoing straight at the target drives through whatever
is in between. v1 ignored the obstacle columns entirely.

v2 changes (all in image space, no distance estimation):
- Obstacle "mass" per side: sum over image columns of how low the
  obstacle base sits in the image (row above a horizon threshold),
  weighted toward image centre. Desired bearing = target bearing plus
  an avoidance offset away from the heavier side.
- Speed scaled by the lowest obstacle base near image centre: obstacle
  low in the frame = close = slow.
- Speed also scaled down as the target marker's apparent size grows.
- Search (target not visible) keeps rotating left, but at the
  obstacle-limited speed instead of a fixed crawl.
"""
import math
from sim import STEER_CENTRE, STEER_FULL


def _obstacle_cues(obs):
    rows = obs["columns_base_row"]
    bearings = obs["col_bearings_deg"]
    mass_left = mass_right = 0.0
    centre_row = 0.0
    for row, b in zip(rows, bearings):
        if row is None:
            continue
        w = max(0.0, row - 0.62) * (1.0 - abs(b) / 45.0)
        if b < 0:
            mass_left += w
        elif b > 0:
            mass_right += w
        if abs(b) <= 8:
            centre_row = max(centre_row, row)
    return mass_left, mass_right, centre_row


def _row_at(obs, bearing_deg):
    rows = obs["columns_base_row"]
    bs = obs["col_bearings_deg"]
    vals = [r for r, b in zip(rows, bs)
            if r is not None and abs(b - bearing_deg) <= 6]
    return max(vals) if vals else 0.0


def _choose_heading(obs, target_bearing):
    best, best_cost = target_bearing, 1e9
    cand = -28.0
    while cand <= 28.0:
        row = _row_at(obs, cand)
        cost = 0.02 * abs(cand - target_bearing) + 1.5 * max(0.0, row - 0.62)
        if cost < best_cost:
            best, best_cost = cand, cost
        cand += 4.0
    return best


def make_policy():
    st = {"steer": float(STEER_CENTRE), "seen": False, "last_seen_t": -99.0,
          "scan_dir": None, "scan_turned": 0.0}

    def policy(obs):
        t = obs["target"]
        if t is not None and t["ang_size_deg"] >= 110.0:
            return STEER_CENTRE, 0.0
        if t is not None:
            st["seen"] = True
            st["last_seen_t"] = obs["t"]
            st["scan_dir"] = None
            st["scan_turned"] = 0.0
        mass_left, mass_right, centre_row = _obstacle_cues(obs)
        # obstacle mass on the left pushes desired bearing right (+), and v.v.
        avoid_deg = max(-45.0, min(45.0, (mass_left - mass_right) * 18.0))
        if t is not None and t["ang_size_deg"] > 18:
            fade = max(0.0, 1.0 - (t["ang_size_deg"] - 18) / 20.0)
            avoid_deg *= fade
        if t is not None:
            if t["ang_size_deg"] < 18:
                desired_deg = _choose_heading(obs, t["bearing_deg"])
            else:
                desired_deg = t["bearing_deg"] + avoid_deg
        elif (not st["seen"]) or (obs["t"] - st["last_seen_t"] > 2.5):
            # departure / long loss: forward scan, IMU-bounded sweep
            if st["scan_dir"] is None:
                st["scan_dir"] = 1.0 if mass_left > mass_right else -1.0
                st["scan_turned"] = 0.0
            st["scan_turned"] += obs["imu_yaw_rate_deg_s"] * 0.1 * st["scan_dir"]
            if st["scan_turned"] > 80.0:
                st["scan_dir"] = -st["scan_dir"]
                st["scan_turned"] = 0.0
            desired_deg = 55.0 * st["scan_dir"]
        else:
            desired_deg = -35.0 + avoid_deg  # brief occlusion: v9 sweep
        err = math.radians(desired_deg)
        steer = STEER_CENTRE - max(-1.0, min(1.0, err / (math.pi / 6))) * STEER_FULL
        speed = 17.0
        if centre_row > 0.95:
            speed = 6.0
        elif centre_row > 0.85:
            speed = 10.0
        elif centre_row > 0.75:
            speed = 13.0
        if t is not None:
            if t["ang_size_deg"] > 75:
                speed = min(speed, 3.5)
            elif t["ang_size_deg"] > 45:
                speed = min(speed, 5.0)
            elif t["ang_size_deg"] > 20:
                speed = min(speed, 8.0)
        if t is None:
            speed = min(speed, 7.0)  # crawl while scanning
        alpha = 0.75 if (t is not None and t["ang_size_deg"] > 25) else 0.45
        st["steer"] += alpha * (steer - st["steer"])  # low-pass
        return st["steer"], speed
    return policy
