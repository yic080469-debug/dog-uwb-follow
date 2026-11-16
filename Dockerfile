FROM ros:humble-ros-base
ARG UBUNTU_MIRROR=http://ports.ubuntu.com/ubuntu-ports
ARG ROS_MIRROR=http://packages.ros.org/ros2/ubuntu
RUN sed -i "s|http://ports.ubuntu.com/ubuntu-ports|${UBUNTU_MIRROR}|g" /etc/apt/sources.list \
    && find /etc/apt/sources.list.d -type f -name '*.list' -exec \
       sed -i "s|http://packages.ros.org/ros2/ubuntu|${ROS_MIRROR}|g" {} + \
    && apt-get update && apt-get install -y --no-install-recommends \
       ros-humble-nav2-collision-monitor ros-humble-nav2-lifecycle-manager \
       ros-humble-sensor-msgs-py ros-humble-tf2-ros \
    && rm -rf /var/lib/apt/lists/*
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 PYTHONPATH=/app
WORKDIR /app
COPY uwb_follow ./uwb_follow
COPY m20_follow ./m20_follow
COPY tests ./tests
COPY config.json execution.json auto_follow.json default_ports.json \
     collision_monitor.yaml follow.launch.py dds_udp.xml ./
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/app/dds_udp.xml
LABEL org.opencontainers.image.version="8771-turn-forward10-20261116-source-snapshot"
CMD ["ros2", "launch", "/app/follow.launch.py"]

