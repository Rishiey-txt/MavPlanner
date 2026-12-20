# MavPlanner terrain-enabled operation

This guide explains how to run MavPlanner with terrain missions while keeping the ArduPilot pre-arm checks enabled.

MavPlanner uses MAVROS for vehicle communication. The terrain server receives terrain requests through MAVROS, downloads SRTM elevation tiles when needed, and sends terrain data back through MAVROS to the flight controller.

## Requirements

- Ubuntu with ROS 2 Humble
- ArduPilot Copter SITL or a physical ArduPilot flight controller
- MAVROS and MAVROS messages
- Internet access during the first flight in a new terrain area, unless the SRTM tile is already cached
- A mission using a supported terrain altitude frame, such as the supplied Sairam missions

Keep `TERRAIN_ENABLE` set to `1` on the flight controller. Do not disable the pre-arm terrain check.

## Install the terrain-capable MAVROS overlay

From the MavPlanner workspace:

```bash
cd /home/rishi/MavPlanner
./scripts/install_terrain_mavros.sh
```

The script builds the terrain-capable MAVROS overlay at:

```text
/home/rishi/.local/share/mavplanner-terrain-ws/install
```

Verify the terrain server is available:

```bash
source /opt/ros/humble/setup.bash
source /home/rishi/.local/share/mavplanner-terrain-ws/install/setup.bash
ros2 pkg executables mavros_extras
```

The output must include:

```text
mavros_extras terrain_server
```

## Start the desktop application

Use the project launcher:

```bash
cd /home/rishi/MavPlanner
./mavplanner/launch_desktop.sh
```

The launcher sources the normal ROS installation, the terrain MAVROS overlay, and the MavPlanner overlay.

In the application:

1. Select **Connect**.
2. Choose **Start Simulator** for ArduPilot SITL, or **Physical Drone** for a serial flight controller.
3. Set the simulator location or physical serial device and baud rate.
4. Wait for connected status, current GPS, Home, and a confirmed 3D GPS fix.
5. Import the KML or `.waypoints` mission.
6. Upload the mission and wait for **Mission uploaded and verified**.
7. For a terrain mission, wait until the terrain status reports no pending terrain blocks.
8. Start AUTO only after the normal FC pre-arm checks have cleared.

The application starts the terrain server automatically for managed SITL and physical connections. It uses online SRTM downloads and stores them in:

```text
~/.cache/mavros/terrain/SRTM3/
```

## Start MAVROS and the terrain server from a terminal

The terminal launch starts both MAVROS and the terrain server:

```bash
source /opt/ros/humble/setup.bash
source /home/rishi/.local/share/mavplanner-terrain-ws/install/setup.bash
source /home/rishi/MavPlanner/install/setup.bash

ros2 launch mavplanner mavros_terrain.launch.py \
  mavros_namespace:=mavros \
  fcu_url:=/dev/ttyACM0:57600
```

For SITL using the standard TCP endpoint:

```bash
ros2 launch mavplanner mavros_terrain.launch.py \
  mavros_namespace:=mavplanner_sitl/mavros \
  fcu_url:=tcp://127.0.0.1:5770
```

In another terminal, start the application attached to that MAVROS namespace:

```bash
source /opt/ros/humble/setup.bash
source /home/rishi/.local/share/mavplanner-terrain-ws/install/setup.bash
source /home/rishi/MavPlanner/install/setup.bash

ros2 launch mavplanner mavplanner.launch.py \
  mavros_namespace:=mavros
```

Replace `mavros` with `mavplanner_sitl/mavros` when using the SITL namespace.

## Check that terrain data is flowing

For the namespace `mavros`, inspect terrain requests:

```bash
ros2 topic echo /mavros/terrain/request
```

Inspect terrain blocks sent back toward the FC:

```bash
ros2 topic echo /mavros/terrain/data
```

Inspect the FC terrain report:

```bash
ros2 topic echo /mavros/terrain/report
```

Healthy terrain coverage eventually reports:

```text
pending: 0
```

The `loaded` value shows how many terrain grid points the FC has loaded. The first request for a new area can take time while the SRTM tile downloads.

You can also query one terrain point through MAVROS:

```bash
ros2 service call /mavros/terrain/check mavros_msgs/srv/TerrainCheck \
  "{latitude: 12.9634087, longitude: 80.0561929}"
```

The response should contain `success: true` and a terrain height.

## What the pre-arm warning means

`PreArm: waiting for terrain data` means the FC has received a mission or setting that requires terrain altitude, but it has not received all required terrain blocks yet. GPS position alone is not enough to calculate height above ground.

The correct sequence is:

```text
connect MAVROS
→ start terrain_server
→ upload terrain mission
→ wait for SRTM download and terrain blocks
→ wait for pending: 0
→ wait for normal pre-arm checks
→ arm
```

Do not bypass this warning with `ARMING_SKIPCHK`.

## Troubleshooting

### `mavros_extras terrain_server` is missing

The terrain overlay is not sourced or has not been built:

```bash
./scripts/install_terrain_mavros.sh
source /home/rishi/.local/share/mavplanner-terrain-ws/install/setup.bash
ros2 pkg executables mavros_extras
```

### Terrain requests appear but no terrain data is published

Check the terrain server terminal for download errors. Confirm internet access and check the cache directory:

```bash
find ~/.cache/mavros/terrain/SRTM3 -type f
```

The server must be connected to the same MAVROS namespace as the FC. Check the topic connections:

```bash
ros2 topic info /mavros/terrain/request --verbose
ros2 topic info /mavros/terrain/data --verbose
```

### `pending` is greater than zero

Wait for the download and transfer to finish. Large missions can request several terrain regions. Do not arm or enter AUTO until `pending` reaches zero and the normal FC pre-arm messages are clear.

### The warning returns in a later flight

The FC may be flying into a new area or using a new mission boundary. Keep the GCS online so the terrain server can download missing tiles. Previously downloaded tiles remain in the local cache and on the FC when supported by its terrain storage.

### The mission uses terrain altitude but terrain following is not desired

Change the mission altitude frame to the intended absolute or Home-relative frame during planning. Do not silently reinterpret a terrain mission as a different altitude mode.

## Safety note

Terrain data availability only satisfies the data requirement. It does not prove that an altitude is safe. SRTM elevation can contain errors, and a mission only a few metres above terrain needs a separately reviewed clearance plan and appropriate terrain/rangefinder hardware.

