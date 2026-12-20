#!/bin/bash
set -e
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
terrain_overlay="${MAVPLANNER_TERRAIN_OVERLAY:-$HOME/.local/share/mavplanner-terrain-ws/install/setup.bash}"
if [[ -f "$terrain_overlay" ]]; then
    source "$terrain_overlay"
fi
source "$repo_root/install/setup.bash"
exec ros2 launch mavplanner mavplanner.launch.py
