# TEST TOOL ONLY. A ROS Melodic computer (Ubuntu 18.04) in a Docker image, to build and test
# daga_jackal the way the real Jackal's computer will. Nothing here is part of the navigation stack.
#
#   docker build -t daga-melodic-test test/melodic
#   docker run --rm --network none -v "$(rospack find daga_jackal)":/src_ro:ro daga-melodic-test \
#          bash /src_ro/test/melodic/test_in_container.sh
#
# The container gets a read-only view of the package and works on a copy: nothing is written
# to the workspace, and with "--network none" it cannot reach any ROS master.
FROM ros:melodic-ros-base
ENV DEBIAN_FRONTEND=noninteractive
# The image's own ROS source (snapshots.ros.org/melodic/final) answered 403 for part of its files
# on 2026-12-19. packages.ros.org, the server a normally installed robot points at, still has them.
RUN rm -f /etc/apt/sources.list.d/*.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - \
 && echo "deb http://packages.ros.org/ros/ubuntu bionic main" > /etc/apt/sources.list.d/ros1-latest.list \
 && rm -rf /var/lib/apt/lists/*
# exactly the apt list of README section 5.1 (what is typed on the Jackal): keep the two the same
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-rospkg-modules python3-catkin-pkg-modules python3-yaml python3-numpy python3-netifaces \
      python3-pil python3-matplotlib \
      ros-melodic-move-base ros-melodic-dwa-local-planner ros-melodic-clear-costmap-recovery \
      ros-melodic-mavros ros-melodic-mavros-extras ros-melodic-geographic-msgs ros-melodic-twist-mux \
 && rm -rf /var/lib/apt/lists/*
