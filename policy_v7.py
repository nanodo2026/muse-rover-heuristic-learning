"""Policy v7: v6 + straight-backtrack escape with cooldown.

v6: 25%. Remaining hard case: start places have ~28 cm clearance, so
facing furniture, ANY forward motion collides immediately; only
reversing helps. v5's reverse-arc escape failed because it fired
constantly and swung the blind rear into furniture. v7 escape:
trigger only when the obstacle base is pinned to the image bottom
both across the centre and across almost the whole frame width;
reverse STRAIGHT (back along the path just travelled, which is known
free) for 1.0 s, then a 1.0 s slow full-lock turn away from the
heavier side; 5 s cooldown between escapes.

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
    centre_width = 0
    total_width = 0
    for row, b in zip(rows, bearings):
        if row is None:
            continue
        w = max(0.0, row - 0.62) * (1.0 - abs(b) / 45.0)
        if b < 0:
            mass_left += w
        elif b > 0:
            mass_right += w
        if abs(b) <= 10:
            centre_row = max(centre_row, row)
            if row > 0.995:
                centre_width += 1
        if row > 0.995:
            total_width += 1
    return mass_left, mass_right, centre_row, centre_width, total_width


def make_policy():
    st = {"steer": float(STEER_CENTRE), "escape_phase": None, "escape_t0": 0.0, "cooldown_until": 0.0, "turn_steer": STEER_CENTRE}

    def policy(obs):
        t = obs["target"]
        if t is not None and t["ang_size_deg"] >= 110.0:
            return STEER_CENTRE, 0.0
        mass_left, mass_right, centre_row, centre_width, total_width = _obstacle_cues(obs)
        # --- straight-backtrack escape ---
        now = obs["t"]
        if st["escape_phase"] == "back":
            if now - st["escape_t0"] < 1.0:
                return STEER_CENTRE, -12.0
            st["escape_phase"] = "turn"
            st["escape_t0"] = now
        if st["escape_phase"] == "turn":
            if now - st["escape_t0"] < 1.0:
                return st["turn_steer"], 8.0
            st["escape_phase"] = None
            st["cooldown_until"] = now + 5.0
        arriving = t is not None and t["ang_size_deg"] > 35
        if (centre_width >= 18 and total_width >= 45 and not arriving
                and now >= st["cooldown_until"]):
            st["escape_phase"] = "back"
            st["escape_t0"] = now
            st["turn_steer"] = (STEER_CENTRE - STEER_FULL if mass_left >= mass_right
                                else STEER_CENTRE + STEER_FULL)
            return STEER_CENTRE, -12.0
        # obstacle mass on the left pushes desired bearing right (+), and v.v.
        avoid_deg = max(-45.0, min(45.0, (mass_left - mass_right) * 18.0))
        if t is not None:
            desired_deg = t["bearing_deg"] + avoid_deg
        else:
            desired_deg = -35.0 + avoid_deg  # keep sweeping left to search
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
            if t["ang_size_deg"] > 40:
                speed = min(speed, 8.0)
            elif t["ang_size_deg"] > 20:
                speed = min(speed, 14.0)
        if t is None:
            speed = min(speed, 9.0)
        st["steer"] += 0.45 * (steer - st["steer"])  # low-pass
        return st["steer"], speed
    return policy
