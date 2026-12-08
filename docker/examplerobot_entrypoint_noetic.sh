#!/bin/bash

set -e

source /opt/ros/noetic/setup.bash

export EXBOT_WS="/home/examplerobot_ws"

if [ ! -d "$EXBOT_WS/src" ] || [ -z "$(ls -A $EXBOT_WS/src 2>/dev/null)" ]; then
    echo "ERROR: $EXBOT_WS/src is empty. Set CATKIN_WS_PATH on the host before 'docker compose up'." >&2
    exit 1
fi

cd $EXBOT_WS
catkin build
source $EXBOT_WS/devel/setup.bash

source /usr/share/gazebo/setup.sh
export GAZEBO_RESOURCE_PATH="$GAZEBO_RESOURCE_PATH:$EXBOT_WS/src/examplerobot_ros/examplerobot_gazebo/worlds"

exec "$@"
