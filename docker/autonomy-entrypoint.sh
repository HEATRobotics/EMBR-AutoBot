#!/bin/bash
set -e

EMBR_REPO="${EMBR_REPO:-/home/${USER:-embr}/EMBR-AutoBot}"
EMBR_AUTONOMY_WS="${EMBR_AUTONOMY_WS:-${EMBR_REPO}/embr_autonomy/ros2_ws}"
ROS_HOME="${ROS_HOME:-/tmp/ros}"
export ROS_HOME
mkdir -p "${ROS_HOME}"

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [ -f "${EMBR_AUTONOMY_WS}/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "${EMBR_AUTONOMY_WS}/install/setup.bash"
fi

_link_local_sim() {
    local src="${EMBR_REPO}/embr_autonomy/simulation/mujoco"
    if [ -f "${src}/pyproject.toml" ] && [ -x /opt/embr-local-sim/bin/pip ]; then
        /opt/embr-local-sim/bin/pip install --no-deps --disable-pip-version-check -q -e "${src}"
    fi
}

_link_local_sim
echo "ROS 2 ${ROS_DISTRO:-jazzy} autonomy environment is ready."
echo "Local sim: embr-local-sim launch --lepton"

exec "$@"
