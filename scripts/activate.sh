#!/usr/bin/env bash
# Source this file from bash. It does not connect to hardware.
_catch_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$_catch_root/.venv/bin/activate"
export PYTHONPATH="$_catch_root/sources/taucatch${PYTHONPATH:+:$PYTHONPATH}"
export HF_HOME="$_catch_root/.cache/huggingface"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export PYOPENGL_PLATFORM="${PYOPENGL_PLATFORM:-egl}"
unset _catch_root
