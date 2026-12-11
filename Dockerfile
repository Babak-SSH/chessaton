# Chessaton ROS 2 Jazzy + Gazebo Harmonic image
# Build from the repository root:
#   USER_ID=$(id -u) GROUP_ID=$(id -g) \
#     docker compose -f docker-compose.test.yml -p chessaton-jazzy-test build

FROM osrf/ros:jazzy-desktop-full

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ARG USER_ID=1000
ARG GROUP_ID=1000
ARG USERNAME=ros

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy
ENV USERNAME=${USERNAME}
ENV WORKSPACE=/home/${USERNAME}/ws_chessaton

# Install build tools and rosdep, then create a host-UID-compatible user.
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-setuptools \
      python3-vcstool \
      vim \
      wget \
    && rm -rf /var/lib/apt/lists/* \
    && (userdel -r ubuntu 2>/dev/null || true) \
    && (groupdel ubuntu 2>/dev/null || true) \
    && groupadd --gid "${GROUP_ID}" "${USERNAME}" \
    && useradd --uid "${USER_ID}" --gid "${GROUP_ID}" \
         --create-home --shell /bin/bash "${USERNAME}" \
    && usermod -aG dialout,sudo "${USERNAME}" \
    && echo '%sudo ALL=(ALL) NOPASSWD:ALL' >> /etc/sudoers

# Install the ROS packages.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-moveit \
      ros-jazzy-moveit-ros-perception \
      ros-jazzy-moveit-visual-tools \
      ros-jazzy-moveit-task-constructor-core \
      ros-jazzy-joint-state-publisher-gui \
      ros-jazzy-controller-manager \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-joint-trajectory-controller \
      ros-jazzy-joint-state-broadcaster \
      ros-jazzy-ros-gz \
      ros-jazzy-gz-ros2-control \
      ros-jazzy-tf2-kdl \
    && rm -rf /var/lib/apt/lists/*

# rosdep init is a one-time system setup; rosdep update runs as the non-root user.
RUN rosdep init 2>/dev/null || true

USER ${USERNAME}
WORKDIR ${WORKSPACE}

RUN rosdep update \
    && mkdir -p "${WORKSPACE}/src" \
    && printf '\nsource /opt/ros/${ROS_DISTRO}/setup.bash\n' >> "/home/${USERNAME}/.bashrc" \
    && printf 'source /usr/share/colcon_cd/function/colcon_cd.sh\n' >> "/home/${USERNAME}/.bashrc"

# Copy Chessaton packages into the image.
COPY --chown=${USERNAME}:${USERNAME} chessaton_description ./src/chessaton_description
COPY --chown=${USERNAME}:${USERNAME} chessaton_moveit_config ./src/chessaton_moveit_config
COPY --chown=${USERNAME}:${USERNAME} chessaton_interfaces ./src/chessaton_interfaces
COPY --chown=${USERNAME}:${USERNAME} chessaton_control ./src/chessaton_control
COPY --chown=${USERNAME}:${USERNAME} chessaton_chess_manager ./src/chessaton_chess_manager
# COPY --chown=${USERNAME}:${USERNAME} chessaton_chessaton_arm_ikfast_plugin ./src/chessaton_chessaton_arm_ikfast_plugin

# Resolve external dependencies declared in the package manifests.
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && rosdep install --from-paths src --ignore-src --rosdistro "${ROS_DISTRO}" -r -y

# Build all packages.
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && colcon build --symlink-install --parallel-workers 1

# Make the built workspace available in interactive shells.
RUN printf 'source "${WORKSPACE}/install/local_setup.bash"\n' >> "/home/${USERNAME}/.bashrc"

CMD ["bash"]
