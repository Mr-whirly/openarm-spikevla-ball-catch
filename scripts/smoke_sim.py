"""Check OpenArm v2 model, seven-axis state and two synthetic event views only."""
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sources/taucatch"))
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("PYOPENGL_PLATFORM", "egl")


def main():
    import numpy as np
    from taucatch.vla_catch.collect import make_sim
    from taucatch.vla_catch.events import CAMERAS, EventStream, trace_frame

    sim = make_sim("openarm")
    assert len(sim.q_ref) == 7
    assert sim.state8().shape == (8,)
    stream = EventStream(sim)
    stream.reset(20261117)
    for _ in range(16):
        sim.step_physics()
    events = stream.slice()
    assert len(events) == 2
    for pix, positive, negative in events:
        assert len(pix) == len(positive) == len(negative)
        assert np.all(pix < 224 * 224)
    frame = trace_frame(np.full((224, 224), np.inf, dtype=np.float32))
    assert frame.shape == (224, 224, 3) and frame.dtype == np.uint8
    result = {"scope": "offline model/render smoke; no catch-rate or real-time claim",
              "arm": "OpenArm v2 right arm in bimanual scene", "joints": len(sim.q_ref),
              "state8_shape": list(sim.state8().shape), "cameras": list(CAMERAS),
              "events_per_view": [len(e[0]) for e in events], "render_backend": os.environ["MUJOCO_GL"],
              "passed": True}
    (ROOT / "reports").mkdir(exist_ok=True)
    (ROOT / "reports/sim_smoke.json").write_text(json.dumps(result, indent=2) + "\n")
    stream.r.close()
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
