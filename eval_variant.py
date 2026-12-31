"""Evaluate a policy_vN.py file on both heading protocols, save JSON."""
import importlib.util
import json
import sys

from sim import evaluate


def load(path):
    spec = importlib.util.spec_from_file_location("variant", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.make_policy


if __name__ == "__main__":
    path = sys.argv[1]
    seed0 = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    n = int(sys.argv[3]) if len(sys.argv) > 3 else 100
    name = path.replace(".py", "")
    for mode in ("perturb75", "uniform"):
        print(f"== {path} {mode} seeds {seed0}..{seed0+n-1}")
        summary, _ = evaluate(load(path), n=n, seed0=seed0,
                              heading_mode=mode, verbose_failures=6)
        out = f"results/{name}_{mode}_seeds{seed0}-{seed0+n-1}.json"
        with open(out, "w") as f:
            json.dump(summary, f, indent=2)
        print("wrote", out)
