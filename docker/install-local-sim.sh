#!/bin/bash
# Install embr-local-sim into its own virtualenv. Does not touch /opt/embr-venv.
set -euo pipefail

PYTHON_BIN="${1:?python 3.12 binary}"
SRC="${2:?path to embr_autonomy/simulation/mujoco}"

"${PYTHON_BIN}" -m venv /opt/embr-local-sim
/opt/embr-local-sim/bin/pip install --upgrade pip
/opt/embr-local-sim/bin/pip install --no-cache-dir "${SRC}[test]" "opencv-python-headless>=4.8,<5"
printf '%s\n' '#!/bin/sh' 'exec env -u PYTHONPATH /opt/embr-local-sim/bin/embr-local-sim "$@"' > /usr/local/bin/embr-local-sim
chmod 755 /usr/local/bin/embr-local-sim
