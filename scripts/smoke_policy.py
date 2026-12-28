"""Offline public B601-policy check on synthetic inputs; no hardware commands."""
import argparse
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sources/taucatch"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--graph", action="store_true", help="CUDA Graph, without torch.compile or reduced precision")
    parser.add_argument("--accelerated", action="store_true", help="also use upstream batch_views/half/tf32/fold options; no compile")
    parser.add_argument("--iters", type=int, default=30)
    args = parser.parse_args()
    if args.iters < 1:
        parser.error("--iters must be positive")
    if args.accelerated and not args.graph:
        parser.error("--accelerated requires --graph")
    import numpy as np
    import torch
    from taucatch.vla_catch.evaluate import Policy
    from taucatch.vla_catch.events import trace_frame
    from taucatch.vla_catch.policy import set_numerics

    set_numerics()
    weights = ROOT / "weights/spikevla-b601-release"
    config = json.loads((weights / "config.json").read_text())
    fast_options = {key: args.accelerated for key in ("batch_views", "half", "tf32", "fold")}
    policy = Policy(str(weights), fast=args.graph, **fast_options)
    # Use the release's state mean. This is not a calibrated OpenArm observation.
    state = np.asarray(config["stats"]["state_mean"][:8], np.float32)[None]
    age = np.full((224, 224), np.inf, dtype=np.float32)
    age[90:98, 100:108] = 0.004
    pair = np.stack([trace_frame(age), trace_frame(age)])
    frames = pair[None]
    started = time.perf_counter()
    output = policy(frames, state, ids=[0])
    torch.cuda.synchronize()
    initialization_ms = (time.perf_counter() - started) * 1000
    assert output.shape == (1, 12, 7) and np.isfinite(output).all()
    for _ in range(3):
        policy(frames, state, ids=[0])
    torch.cuda.synchronize()
    elapsed = []
    for _ in range(args.iters):
        started = time.perf_counter()
        output = policy(frames, state, ids=[0])
        torch.cuda.synchronize()
        elapsed.append((time.perf_counter() - started) * 1000)
    assert np.isfinite(output).all()
    result = {"scope": "synthetic input offline inference check; not full sensor-to-motion latency or catch evaluation",
              "weights_for": "B601, not OpenArm", "passed": True,
              "gpu": torch.cuda.get_device_name(), "torch": torch.__version__,
              "mode": "cuda_graph_accelerated" if args.accelerated else "cuda_graph_fp32" if args.graph else "eager_fp32",
              "compile": False, **fast_options,
              "batch": 1, "output_shape": list(output.shape),
              "first_call_including_warmup_ms": initialization_ms,
              "iterations": args.iters,
              "wall_latency_ms": {"mean": float(np.mean(elapsed)), "p50": float(np.percentile(elapsed, 50)),
                                  "p95": float(np.percentile(elapsed, 95)), "p99": float(np.percentile(elapsed, 99)),
                                  "max": max(elapsed)}, "samples_ms": elapsed,
              "reference_query_budget_ms": 4.0,
              "meets_reference_budget_p95": bool(np.percentile(elapsed, 95) <= 4.0)}
    suffix = "graph_accelerated" if args.accelerated else "graph" if args.graph else "eager"
    destination = ROOT / f"reports/policy_smoke_{suffix}.json"
    destination.parent.mkdir(exist_ok=True)
    destination.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "samples_ms"}, indent=2))


if __name__ == "__main__":
    main()
