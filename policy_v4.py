"""Policy v4: v3 with corrected image-row thresholds.

What v3 showed (0% success, 68 collisions, 32 timeouts -- a regression):
FREE_ROW=0.78 marks every obstacle closer than ~2.2 m as blocking, so
in a 3.2 m room almost no column counted as free and gap steering
thrashed. The reverse escape also fired far too often, and reversing
is blind (no rear camera), so escapes backed into furniture.
v4: FREE_ROW 0.93, escape only when the obstacle base is pinned to
the bottom of the image across a wide span, escape turn 45 deg at
-10 cm/s with a 1.6 s cap, stronger target bias in gap choice.

(v3 original notes follow.)
Policy v3: gap steering + reverse escape + target memory (IMU heading).

Pure geometry/control, monocular + IMU only, no depth of any kind.

What v2 failures showed (27% success, 73 collisions / 100 seeds):
places sit next to furniture, so with a random start heading the car
often faces furniture at ~28 cm clearance. Every forward arc from there
collides -- slowing down and bending the desired bearing cannot fix
that geometry; the car must reverse out first. The mass-offset avoidance
was also too weak once an obstacle filled the frame.

v3 changes:
- Reverse escape: if an obstacle base is at the very bottom of the
  image across a wide central span (about to touch), reverse with full
  lock to swing the nose away from the heavier side, using integrated
  IMU yaw to stop after ~70 deg of heading change.
- Gap steering: desired bearing is the centre of the widest free
  angular gap in the image (columns with no/low obstacle), biased
  toward the target bearing when visible. If the columns around the
  target bearing are free, servo straight at the target.
- Target memory: heading is integrated from the IMU yaw rate; the last
  seen target bearing is remembered in that heading frame, so when the
  target is occluded the car heads back toward where it was, instead
  of blindly sweeping. If never seen, it drives toward the largest gap
  (exploration) rather than rotating in place.
- Speed limited by centre obstacle row and target apparent size, as v2.
"""
import math
from sim import STEER_CENTRE, STEER_FULL

FREE_ROW = 0.93     # column counts as free if obstacle base above this row
ESCAPE_ROW = 0.995   # obstacle base this low in centre = about to touch


def _wrap_deg(a):
    while a > 180:
        a -= 360
    while a <= -180:
        a += 360
    return a


def make_policy():
    st = {"heading_deg": 0.0, "last_t": None, "target_bearing_world": None,
          "escape_until_heading": None, "escape_steer": STEER_CENTRE,
          "escape_deadline": 0.0}

    def policy(obs):
        t = obs["t"]
        dt = 0.1 if st["last_t"] is None else max(0.0, t - st["last_t"])
        st["last_t"] = t
        st["heading_deg"] += obs["imu_yaw_rate_deg_s"] * dt
        heading = st["heading_deg"]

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
                if row > ESCAPE_ROW:
                    centre_width += 1

        tgt = obs["target"]
        if tgt is not None:
            st["target_bearing_world"] = heading + tgt["bearing_deg"]
            if tgt["ang_size_deg"] >= 110.0:
                return STEER_CENTRE, 0.0

        # --- reverse escape state ---
        if st["escape_until_heading"] is not None:
            turned = abs(_wrap_deg(heading - st["escape_start_heading"]))
            if turned >= 45.0 or t > st["escape_deadline"]:
                st["escape_until_heading"] = None
            else:
                return st["escape_steer"], -10.0
        arriving = tgt is not None and tgt["ang_size_deg"] > 35
        if centre_row > ESCAPE_ROW and centre_width >= 16 and not arriving:
            # swing nose away from heavier side while reversing:
            # reverse + steer left rotates nose right, and vice versa
            st["escape_steer"] = (STEER_CENTRE + STEER_FULL if mass_left >= mass_right
                                  else STEER_CENTRE - STEER_FULL)
            st["escape_start_heading"] = heading
            st["escape_until_heading"] = heading
            st["escape_deadline"] = t + 1.6
            return st["escape_steer"], -10.0

        # --- desired bearing ---
        if tgt is not None:
            desired = tgt["bearing_deg"]
        elif st["target_bearing_world"] is not None:
            desired = _wrap_deg(st["target_bearing_world"] - heading)
        else:
            desired = None  # explore

        # is the way toward desired free in the image?
        def way_free(bearing_deg):
            for row, b in zip(rows, bearings):
                if abs(b - bearing_deg) <= 7 and row is not None and row > FREE_ROW:
                    return False
            return True

        if desired is None or abs(desired) > 30 or not way_free(desired):
            # gap steering: widest free gap, biased toward desired
            gaps = []
            run_start = None
            for i, (row, b) in enumerate(zip(rows, bearings)):
                free = row is None or row <= FREE_ROW
                if free and run_start is None:
                    run_start = i
                if (not free or i == len(rows) - 1) and run_start is not None:
                    end = i if not free else i + 1
                    gaps.append((bearings[run_start], bearings[end - 1]))
                    run_start = None
            if gaps:
                ref = desired if desired is not None else 0.0
                ref = max(-30.0, min(30.0, ref))
                def gap_score(g):
                    centre = (g[0] + g[1]) / 2
                    return (g[1] - g[0]) - 1.4 * abs(centre - ref)
                best = max(gaps, key=gap_score)
                desired = (best[0] + best[1]) / 2
            elif desired is None:
                desired = -30.0

        err = math.radians(max(-60.0, min(60.0, desired)))
        steer = STEER_CENTRE - max(-1.0, min(1.0, err / (math.pi / 6))) * STEER_FULL
        speed = 26.0
        if centre_row > 0.99:
            speed = 6.0
        elif centre_row > 0.95:
            speed = 10.0
        elif centre_row > 0.88:
            speed = 16.0
        elif centre_row > 0.80:
            speed = 22.0
        if tgt is not None:
            if tgt["ang_size_deg"] > 40:
                speed = min(speed, 8.0)
            elif tgt["ang_size_deg"] > 20:
                speed = min(speed, 14.0)
        return steer, speed
    return policy
