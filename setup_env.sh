#!/usr/bin/env bash
# Create this project's own virtual env in .venv and install PreciseControl into it.
#   bash setup_env.sh
set -euo pipefail
cd "$(dirname "$0")"
if command -v uv >/dev/null 2>&1; then
  uv venv --python 3.12 .venv
  uv pip install --python .venv/bin/python -e .
else
  PYBIN=$(command -v python3.12 || command -v python3)
  "$PYBIN" -m venv .venv
  .venv/bin/python -m pip install --upgrade pip
  .venv/bin/python -m pip install -e .
fi
.venv/bin/python -c "import mujoco, pygame, scservo_sdk, numpy; print('mujoco', mujoco.__version__, '| pygame', pygame.version.ver)"
echo
echo "Done. Use:  .venv/bin/python -m precisecontrol --dashboard"
echo "  or:       source .venv/bin/activate && python -m precisecontrol --dashboard"
