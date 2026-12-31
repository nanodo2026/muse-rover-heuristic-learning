"""Policy v5: v2 base + strict reverse escape + target memory.

What v3/v4 showed (0% and 1%): gap steering to the centre of the
widest free gap made the car chase a gap centre near the FOV edge and
orbit; it was a regression from v2 (27%), so v5 reverts to the v2
mass-offset avoidance and adds only:
- strict reverse escape (obstacle base pinned to image bottom across
  a wide central span): reverse full-lock, IMU-integrated 45 deg nose
  swing away from the heavier side, -10 cm/s, 1.6 s cap;
- target memory via IMU heading integration (head back to last seen
  bearing when occluded, instead of blind left sweep);
- stronger avoidance offset (gain 14 -> 22, cap 45 -> 60 deg).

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
    return mass_left, mass_right, centre_row, centre_width


def _wrap_deg(a):
    while a > 180:
        a -= 360
    while a <= -180:
        a += 360
    return a


def make_policy():
    st = {"heading_deg": 0.0, "last_t": None, "target_world": None,
          "escape": None}

    def policy(obs):
        t_now = obs["t"]
        dt = 0.1 if st["last_t"] is None else max(0.0, t_now - st["last_t"])
        st["last_t"] = t_now
        st["heading_deg"] += obs["imu_yaw_rate_deg_s"] * dt
        if obs["target"] is not None:
            st["target_world"] = st["heading_deg"] + obs["target"]["bearing_deg"]
        t = obs["target"]
        if t is not None and t["ang_size_deg"] >= 110.0:
            return STEER_CENTRE, 0.0
        mass_left, mass_right, centre_row, centre_width = _obstacle_cues(obs)
        # obstacle mass on the left pushes desired bearing right (+), and v.v.
        avoid_deg = max(-60.0, min(60.0, (mass_left - mass_right) * 22.0))
        # reverse escape (blind, so strict trigger + short)
        if st["escape"] is not None:
            esc = st["escape"]
            if abs(_wrap_deg(st["heading_deg"] - esc[1])) >= 45.0 or t_now > esc[2]:
                st["escape"] = None
            else:
                return esc[0], -10.0
        arriving = t is not None and t["ang_size_deg"] > 35
        if centre_row > 0.995 and centre_width >= 16 and not arriving:
            steer_esc = (STEER_CENTRE + STEER_FULL if mass_left >= mass_right
                         else STEER_CENTRE - STEER_FULL)
            st["escape"] = (steer_esc, st["heading_deg"], t_now + 1.6)
            return steer_esc, -10.0
        if t is not None:
            desired_deg = t["bearing_deg"] + avoid_deg
        elif st["target_world"] is not None:
            desired_deg = _wrap_deg(st["target_world"] - st["heading_deg"]) + avoid_deg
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
