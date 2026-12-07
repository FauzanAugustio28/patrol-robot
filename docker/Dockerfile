FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive

# Install only dependencies required by src/ plus lightweight net/joystick tools.
RUN apt-get update && apt-get install -y --no-install-recommends \
    iputils-ping \
    joystick \
    libopencv-dev \
    ros-humble-cv-bridge \
    ros-humble-geometry-msgs \
    ros-humble-launch-ros \
    ros-humble-nav-msgs \
    ros-humble-rclcpp-components \
    ros-humble-sensor-msgs \
    ros-humble-std-srvs \
    ros-humble-tf2-ros \
    v4l-utils \
    && rm -rf /var/lib/apt/lists/*

RUN printf '%s\n' \
    '#!/usr/bin/env bash' \
    'set -e' \
    'source /opt/ros/humble/setup.bash' \
    'if [ -f /patrol_ws/install/setup.bash ]; then source /patrol_ws/install/setup.bash; fi' \
    'exec "$@"' \
    > /usr/local/bin/patrol_entrypoint.sh \
    && chmod +x /usr/local/bin/patrol_entrypoint.sh \
    && printf '\nsource /opt/ros/humble/setup.bash\nif [ -f /patrol_ws/install/setup.bash ]; then source /patrol_ws/install/setup.bash; fi\n' >> /root/.bashrc

WORKDIR /patrol_ws
ENTRYPOINT ["/usr/local/bin/patrol_entrypoint.sh"]
CMD ["bash"]
