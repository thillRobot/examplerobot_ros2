# examplerobot dev image: Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2 + Claude Code
# (the previous ROS 1 Noetic image is kept as Dockerfile.noetic)
FROM osrf/ros:jazzy-desktop-full

ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive
ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=graphics,utility,compute
ENV ROS_DISTRO=jazzy

SHELL ["/bin/bash", "-c"]

# --- ROS 2 / Gazebo Harmonic / MoveIt 2 packages + dev tools ---
RUN apt-get update && apt-get install -y --no-install-recommends \
        sudo curl ca-certificates git vim less ripgrep build-essential \
        python3-pip python3-venv \
        python3-colcon-common-extensions python3-rosdep python3-vcstool \
        ros-jazzy-ros-gz \
        ros-jazzy-gz-ros2-control \
        ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
        ros-jazzy-xacro \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-joint-state-publisher-gui \
        ros-jazzy-rviz2 \
        ros-jazzy-moveit \
        ros-jazzy-moveit-servo \
        ros-jazzy-cv-bridge \
        ros-jazzy-rqt-image-view \
    && rm -rf /var/lib/apt/lists/*

# --- Non-root user (Claude Code and Gazebo are happier not running as root) ---
# Ubuntu 24.04 images ship a default 'ubuntu' user at UID 1000; remove it so ours can take that UID.
RUN (userdel -r ubuntu 2>/dev/null || true) && \
    groupadd --gid ${USER_GID} ${USERNAME} && \
    useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} && \
    echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} && \
    chmod 0440 /etc/sudoers.d/${USERNAME}

USER ${USERNAME}
ENV HOME=/home/${USERNAME}
ENV ROS_WS=/home/${USERNAME}/ws
WORKDIR ${ROS_WS}

RUN mkdir -p ${ROS_WS}/src ${HOME}/.claude && \
    rosdep update --rosdistro ${ROS_DISTRO} || true

# --- Claude Code (native installer -> ~/.local/bin/claude) ---
RUN curl -fsSL https://claude.ai/install.sh | bash
ENV PATH="${HOME}/.local/bin:${PATH}"

# Source ROS in every interactive shell (including shells Claude Code opens)
RUN { echo 'source /opt/ros/jazzy/setup.bash'; \
      echo '[ -f "$ROS_WS/install/setup.bash" ] && source "$ROS_WS/install/setup.bash"'; \
    } >> ${HOME}/.bashrc

COPY --chmod=755 ./examplerobot_entrypoint.sh /examplerobot_entrypoint.sh

ENTRYPOINT ["/examplerobot_entrypoint.sh"]
CMD ["bash"]
