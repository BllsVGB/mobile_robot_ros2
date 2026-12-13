#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
source /opt/ros/jazzy/setup.bash
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER MESA_LOADER_DRIVER_OVERRIDE
export QT_QPA_PLATFORM=xcb EGL_PLATFORM=x11 QT_XCB_GL_INTEGRATION=xcb_glx
if ! /usr/bin/python3 -c 'import rclpy, yaml, numpy, cv2, cv_bridge' ; then
    echo "Missing Python dependencies; install python3-yaml python3-numpy python3-opencv ros-jazzy-cv-bridge" >&2
    exit 1
fi
# Separate build and install trees prevent old launch/driver files being reused.
colcon --log-base log_robot_v11 build --build-base build_robot_v11 --install-base install_robot_v11 --packages-select ros_project_scene
source install_robot_v11/local_setup.bash
# Put the just-built package first, even if a different overlay was sourced earlier.
export PYTHONPATH="$PWD/ros_project_scene${PYTHONPATH:+:$PYTHONPATH}"
exec ros2 launch ros_project_scene bringup.launch.py autonomous:=true driver_python:="/usr/bin/python3"
