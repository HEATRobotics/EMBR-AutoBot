FROM ros:jazzy-ros-base-noble

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=jazzy

SHELL ["/bin/bash", "-c"]

ARG USERNAME=embr
ARG USER_UID=1000
ARG USER_GID=1000

ENV HOME=/home/${USERNAME} \
    EMBR_REPO=/home/${USERNAME}/EMBR-AutoBot \
    EMBR_AUTONOMY_WS=/home/${USERNAME}/EMBR-AutoBot/embr_autonomy/ros2_ws \
    ROS_HOME=/tmp/ros \
    MUJOCO_GL=osmesa \
    PYOPENGL_PLATFORM=osmesa \
    MPLBACKEND=Agg \
    EMBR_SIM_HOST=0.0.0.0

# Noble replaces libgl1-mesa-glx with libgl1-mesa-dri.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        ffmpeg \
        git \
        libegl1 \
        libgl1 \
        libgl1-mesa-dri \
        libglfw3 \
        libglib2.0-0 \
        libosmesa6-dev \
        python3-colcon-common-extensions \
        python3-rosdep \
        python3-venv \
        ros-jazzy-ament-cmake \
        ros-jazzy-ament-cmake-python \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-bringup \
    && rm -rf /var/lib/apt/lists/*

COPY docker/requirements-rl.txt /tmp/requirements-rl.txt
RUN HOME=/root python3 -m venv /opt/embr-venv \
    && HOME=/root /opt/embr-venv/bin/pip install --no-cache-dir -r /tmp/requirements-rl.txt \
    && rm /tmp/requirements-rl.txt

RUN printf '#!/bin/sh\nexec env -u PYTHONPATH /opt/embr-venv/bin/python "$@"\n' > /usr/local/bin/rlpy \
    && chmod +x /usr/local/bin/rlpy \
    && HOME=/root rlpy -c "import torch, mujoco, lerobot" \
    && source /opt/ros/${ROS_DISTRO}/setup.bash \
    && python3 -c "from sensor_msgs.msg import Imu; Imu()"

COPY embr_autonomy/simulation/mujoco /tmp/embr-local-sim-src
COPY docker/install-local-sim.sh /tmp/install-local-sim.sh
RUN chmod +x /tmp/install-local-sim.sh \
    && HOME=/root /tmp/install-local-sim.sh /usr/bin/python3 /tmp/embr-local-sim-src \
    && rm -rf /tmp/embr-local-sim-src

COPY docker/autonomy-entrypoint.sh /autonomy-entrypoint.sh
RUN chmod +x /autonomy-entrypoint.sh

RUN existing_user="$(getent passwd "${USER_UID}" | cut -d: -f1 || true)" \
    && existing_home="$(getent passwd "${USER_UID}" | cut -d: -f6 || true)" \
    && if [ -d "/home/${USERNAME}" ] && [ "${existing_home}" != "/home/${USERNAME}" ]; then \
        rm -rf "/home/${USERNAME}"; \
    fi \
    && if [ -n "${existing_user}" ]; then \
        if [ "${existing_user}" != "${USERNAME}" ]; then \
            usermod --login "${USERNAME}" --home "/home/${USERNAME}" --move-home "${existing_user}"; \
        fi; \
    else \
        useradd --uid "${USER_UID}" --create-home --shell /bin/bash "${USERNAME}"; \
    fi \
    && existing_group="$(getent group "${USER_GID}" | cut -d: -f1 || true)" \
    && if [ -n "${existing_group}" ]; then \
        if [ "${existing_group}" != "${USERNAME}" ]; then \
            groupmod --new-name "${USERNAME}" "${existing_group}"; \
        fi; \
    else \
        groupadd --gid "${USER_GID}" "${USERNAME}"; \
    fi \
    && usermod --gid "${USERNAME}" "${USERNAME}" \
    && mkdir -p /tmp/ros \
    && chmod 1777 /tmp/ros

WORKDIR ${EMBR_REPO}

RUN printf '\n# Load ROS 2 and the EMBR autonomy workspace in interactive shells.\nsource /opt/ros/${ROS_DISTRO}/setup.bash\nif [ -f "${EMBR_AUTONOMY_WS}/install/setup.bash" ]; then\n    source "${EMBR_AUTONOMY_WS}/install/setup.bash"\nfi\n' >> /home/${USERNAME}/.bashrc \
    && chown ${USER_UID}:${USER_GID} /home/${USERNAME}/.bashrc \
    && chown -R ${USER_UID}:${USER_GID} /opt/embr-local-sim

USER ${USERNAME}
ENTRYPOINT ["/autonomy-entrypoint.sh"]
CMD ["bash"]
