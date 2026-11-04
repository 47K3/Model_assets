#!/usr/bin/env bash
set -euo pipefail
asset_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
nero_lab_root="$(dirname -- "$(dirname -- "$asset_dir")")"
preview_python="${NERO_MODEL_ASSETS_PYTHON:-$nero_lab_root/.venv-model-assets/bin/python}"
if [[ ! -x "$preview_python" && -z "${NERO_MODEL_ASSETS_PYTHON:-}" ]]; then
  preview_python="$(command -v python3 || true)"
fi
if [[ ! -x "$preview_python" ]]; then
  echo "Set NERO_MODEL_ASSETS_PYTHON to a Python environment with MuJoCo installed." >&2
  exit 1
fi
unset PYTHONHOME PYTHONPATH
export PYTHONNOUSERSITE=1
export MUJOCO_GL=glfw
exec "$preview_python" "$asset_dir/mujoco/preview.py" "$@"
