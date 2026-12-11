#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash

if [ -f /opt/hunav_ws/install/setup.bash ]; then
  export LD_LIBRARY_PATH="/usr/local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  source /opt/hunav_ws/install/setup.bash
fi

if [ -f /ws/install/setup.bash ]; then
  source /ws/install/setup.bash
fi

exec "$@"
