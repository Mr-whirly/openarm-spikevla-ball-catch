#!/usr/bin/env bash
set -euo pipefail
catch_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$catch_root"
python3 scripts/fetch_sources.py
if [[ ! -x .tools/uv ]]; then
    python3 scripts/bootstrap_uv.py
fi
if [[ ! -x .venv/bin/python ]]; then
    .tools/uv venv .venv --python 3.10
fi
if [[ -f requirements/lock-cu128-py310.txt ]]; then
    .tools/uv pip sync --python .venv/bin/python --torch-backend=cu128 requirements/lock-cu128-py310.txt
else
    .tools/uv pip install --python .venv/bin/python --torch-backend=cu128 -r requirements/policy.in
fi
.venv/bin/python scripts/doctor.py --out reports/environment.json
