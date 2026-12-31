"""Policy v1 (monocular + IMU): visual servo straight at the target.

Pure geometry/control. No neural network, no training, no learned weights.
No depth of any kind: no depth camera, no learned depth model, no
geometric pseudo-depth. Decisions use image bearings, apparent size and
its change, obstacle position/extent in the image, and the IMU only.
The policy never sees ground-truth pose or global coordinates.

v1 idea: the simplest thing that could work.
- Target visible: steer proportionally to its bearing, constant speed.
  Stop when the marker's apparent size fills the view (arrived).
- Target not visible: rotate (full lock, slow crawl) to search.
Obstacle columns are ignored entirely in v1.
"""
import math
from sim import STEER_CENTRE, STEER_FULL


def make_policy():
    def policy(obs):
        t = obs["target"]
        if t is None:
            return STEER_CENTRE + STEER_FULL, 10.0  # search: full-lock left
        if t["ang_size_deg"] >= 110.0:
            return STEER_CENTRE, 0.0               # marker fills view: arrived
        # bearing > 0: target to the right of image centre -> steer right
        err = math.radians(t["bearing_deg"])
        steer = STEER_CENTRE - max(-1.0, min(1.0, err / (math.pi / 6))) * STEER_FULL
        return steer, 28.0
    return policy
