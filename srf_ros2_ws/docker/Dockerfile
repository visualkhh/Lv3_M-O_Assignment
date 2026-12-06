FROM ros:lyrical

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=lyrical \
    PYTHONUNBUFFERED=1

RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-colcon-common-extensions \
      ros-lyrical-nav2-msgs \
      ros-lyrical-controller-manager-msgs \
      ros-lyrical-control-msgs \
      ros-lyrical-moveit-msgs \
      python3-pil \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace
CMD ["bash"]
