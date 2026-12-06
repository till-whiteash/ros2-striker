#!/bin/bash
# Start the whole striker (simulator + ball detector + behaviour tree).
# Extra arguments go to the launch file, e.g.  ./run.sh detector:=yolo
source /opt/ros/humble/setup.bash
[ -f ~/striker_deps/install/setup.bash ] && source ~/striker_deps/install/setup.bash
source ~/striker_ws/install/setup.bash
exec ros2 launch striker_bringup striker.launch.py "$@"
