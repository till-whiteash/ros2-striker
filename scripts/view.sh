#!/bin/bash
# Open a window showing one camera topic. Default: the top-down field view.
#   ./view.sh                     top-down view of the field
#   ./view.sh /camera/image_raw   what the robot's camera sees
#   ./view.sh /vision/debug       the camera image with the detected ball circled
source /opt/ros/humble/setup.bash
exec ros2 run rqt_image_view rqt_image_view "${1:-/field_view}"
