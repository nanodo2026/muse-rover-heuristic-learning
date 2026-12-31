"""Policy v2: visual servo + image-space obstacle avoidance.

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


def make_policy():
    def policy(obs):
        t = obs["target"]
        if t is not None and t["ang_size_deg"] >= 110.0:
            return STEER_CENTRE, 0.0
        mass_left, mass_right, centre_row = _obstacle_cues(obs)
        # obstacle mass on the left pushes desired bearing right (+), and v.v.
        avoid_deg = max(-45.0, min(45.0, (mass_left - mass_right) * 14.0))
        if t is not None:
            desired_deg = t["bearing_deg"] + avoid_deg
        else:
            desired_deg = -35.0 + avoid_deg  # keep sweeping left to search
        err = math.radians(desired_deg)
        steer = STEER_CENTRE - max(-1.0, min(1.0, err / (math.pi / 6))) * STEER_FULL
        speed = 28.0
        if centre_row > 0.95:
            speed = 8.0
        elif centre_row > 0.85:
            speed = 14.0
        elif centre_row > 0.75:
            speed = 20.0
        if t is not None:
            if t["ang_size_deg"] > 40:
                speed = min(speed, 8.0)
            elif t["ang_size_deg"] > 20:
                speed = min(speed, 14.0)
        if t is None:
            speed = min(speed, 12.0)
        return steer, speed
    return policy
