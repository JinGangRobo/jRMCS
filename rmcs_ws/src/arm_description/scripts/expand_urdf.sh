#!/usr/bin/env bash
set -eo pipefail

# Keep the ROS Python environment local to xacro when running MuJoCo.
if ! command -v xacro >/dev/null; then
    # shellcheck source=/dev/null
    source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
fi

if [[ $# == 0 ]]; then
    cd -- "$(dirname -- "$0")/.."
    set -- urdf/JGarm.urdf
fi
exec xacro "$@"
