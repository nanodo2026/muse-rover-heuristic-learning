"""Evaluate the current policy.py on random starts (office, monocular+IMU).

Usage: python3 evaluate.py [--n 100] [--seed0 0] [--json out.json]
"""
import argparse
import json

from sim import evaluate
from policy import make_policy

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--seed0", type=int, default=0)
    ap.add_argument("--json", default=None)
    ap.add_argument("--heading", default="uniform", choices=["uniform", "perturb75"])
    a = ap.parse_args()
    summary, _ = evaluate(make_policy, n=a.n, seed0=a.seed0, heading_mode=a.heading)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(summary, f, indent=2)
        print("wrote", a.json)
