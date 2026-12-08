#!/bin/bash
# ROS 2 Jazzy entrypoint for the examplerobot dev container
set -e

source /opt/ros/jazzy/setup.bash

# Make sure Claude Code can write its credentials (~/.claude may be a Docker volume owned by root)
mkdir -p "$HOME/.claude" 2>/dev/null || sudo mkdir -p "$HOME/.claude"
if [ ! -w "$HOME/.claude" ] || [ -n "$(find "$HOME/.claude" ! -user "$(id -u)" -print -quit 2>/dev/null)" ]; then
    sudo chown -R "$(id -u):$(id -g)" "$HOME/.claude"
fi

ROS_WS="${ROS_WS:-$HOME/ws}"

if [ -z "$(ls -A "$ROS_WS/src" 2>/dev/null)" ]; then
    echo "WARNING: $ROS_WS/src is empty. Set ROS_WS_PATH on the host before 'docker compose up'." >&2
fi

# Build only when asked (BUILD_ON_START=1)
if [ "${BUILD_ON_START:-0}" = "1" ]; then
    cd "$ROS_WS"
    colcon build --symlink-install
fi

if [ -f "$ROS_WS/install/setup.bash" ]; then
    source "$ROS_WS/install/setup.bash"
fi

exec "$@"
