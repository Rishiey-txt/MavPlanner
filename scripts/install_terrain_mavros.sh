#!/usr/bin/env bash
set -euo pipefail

# Keep the terrain-capable MAVROS separate from Ubuntu's ROS installation.
terrain_root="${XDG_DATA_HOME:-$HOME/.local/share}"
terrain_source="$terrain_root/mavplanner-mavros-src"
terrain_workspace="$terrain_root/mavplanner-terrain-ws"
terrain_commit=f9b857b484c71f6e3483de70d81f1c6e76c486ef

if [[ ! -d "$terrain_source/.git" ]]; then
    mkdir -p "$terrain_source"
    git -C "$terrain_source" init
    git -C "$terrain_source" remote add origin https://github.com/mavlink/mavros.git
    git -C "$terrain_source" fetch --depth 1 origin "$terrain_commit"
    git -C "$terrain_source" checkout --detach FETCH_HEAD
fi
if [[ "$(git -C "$terrain_source" rev-parse HEAD)" != "$terrain_commit" ]]; then
    printf 'Expected MAVROS source commit %s in %s\n' "$terrain_commit" "$terrain_source" >&2
    exit 1
fi

# Humble's MAVLink headers predate this unrelated autopilot mode enum.
python3 - "$terrain_source/mavros/src/lib/uas_stringify.cpp" <<'PY'
from pathlib import Path
import sys
path = Path(sys.argv[1])
text = path.read_text()
adjusted = text.replace('  } else if (MAV_AUTOPILOT::FLIX == ap) {\n'
                        '    return str_mode_cmap(flix_cmode_map, custom_mode);\n', '')
if adjusted != text:
    path.write_text(adjusted)
PY

set +u
source /opt/ros/humble/setup.bash
set -u
MAKEFLAGS='-j2 -l2' colcon --log-base "$terrain_workspace/log" build \
    --base-paths "$terrain_source" \
    --build-base "$terrain_workspace/build" \
    --install-base "$terrain_workspace/install" \
    --packages-up-to mavros_extras --symlink-install --parallel-workers 1 \
    --cmake-args -DBUILD_TESTING=OFF

set +u
source "$terrain_workspace/install/setup.bash"
set -u
ros2 pkg executables mavros_extras | grep -q 'mavros_extras terrain_server'
printf 'Terrain-capable MAVROS installed at %s\n' "$terrain_workspace/install"
