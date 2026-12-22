# MavPlanner

MavPlanner is a native Ubuntu/PyQt5 ground station for ArduCopter survey planning and live flight monitoring. It uses ROS 2 and MAVROS for all vehicle communication. It supports KML boundaries, lawnmower grid generation, QGC `.waypoints` missions, live GPS/track display, mission upload/readback verification, GUIDED/LOITER/AUTO/RTL/LAND flight controls, and online SRTM terrain delivery for terrain-frame missions.

## Requirements

- Ubuntu with ROS 2 Humble
- MAVROS and `mavros_msgs`
- `mavros_extras` with the `terrain_server` executable for terrain missions
- Python packages provided by the ROS package dependencies, including PyQt5 and Shapely
- ArduPilot SITL if using the built-in simulator

All MavPlanner vehicle links, commands, missions, telemetry, and terrain requests go through MAVROS. The application does not open a direct MAVLink connection. For the built-in SITL option, ArduPilot's MAVProxy is started only as the SITL console/map and forwards its UDP output to MAVROS.

## Build

```bash
git clone https://github.com/Rishiey-txt/MavPlanner.git
cd MavPlanner
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths . --ignore-src -r -y --rosdistro humble --skip-keys ament_python
colcon build --symlink-install --packages-up-to mavplanner
source install/setup.bash
```

`ament_python` is supplied by the ROS build environment; the skip option avoids an unresolved rosdep key on Humble.

Run the tests:

```bash
colcon test --packages-select mavplanner --return-code-on-test-failure
colcon test-result --test-result-base build/mavplanner --verbose
```

## Terrain support

Install the terrain-capable MAVROS overlay:

```bash
./scripts/install_terrain_mavros.sh
```

The overlay is installed outside the repository at `$HOME/.local/share/mavplanner-terrain-ws/install` by default. See [TERRAIN_GUIDE.md](TERRAIN_GUIDE.md) for GUI and terminal operation, terrain verification, and troubleshooting.

## Run the application

Use the **Basemap** selector to switch between **Street** (OpenStreetMap) and
**Satellite** (Esri World Imagery). Satellite offers higher detail where Esri
has coverage. Attribution appears below the map.
The basemap does not supply terrain elevation to the flight controller.

For a generated survey, **Mission speed (m/s)** is included in the uploaded
mission as a DO_CHANGE_SPEED command and verified on readback. It controls the
survey's horizontal target speed; the measured speed may differ during turns,
climbs, and acceleration. **Set FC default** separately writes the persistent
WP_SPD parameter and is not needed to apply the generated mission speed.
Imported `.waypoints` missions retain their own speed commands, if any.
The Fly tab labels altitude above Home and above terrain separately. Above
terrain requires a fresh FC terrain report. Its battery-needed estimate covers
the remaining mission and RTL and appears after usable capacity/current or
observed discharge data is available. In Physical Drone connection, choose
**Auto** for a single detected USB serial device, select a listed device, or
enter a manual device path.

```bash
./mavplanner/launch_desktop.sh
```

In **Fly**, choose a flight mode and use the single action beside it. For a survey, upload a mission whose first command is TAKEOFF, select **AUTO**, press **Prepare mission** while disarmed, wait for the ready/verified message, then **Arm** and press **Start mission**. The mission's TAKEOFF command starts the climb from the ground; a separate GUIDED takeoff is unnecessary. Preparation enables and verifies ArduPilot's low-throttle AUTO takeoff option when required. If preparation was missed, Start mission attempts to enable and verify the same option before switching to AUTO. In **GUIDED**, set the mode and arm first; **Takeoff…** then asks for a height above home. **LOITER**, **RTL**, and **LAND** use the same mode selector.

The **Connect** dialog can attach to an existing MAVROS instance, start a physical MAVROS connection, or start ArduPilot SITL with MAVROS and the terrain server. Set `MAVPLANNER_ARDUPILOT_DIR` when the ArduPilot checkout is not `$HOME/ardupilot`:

```bash
MAVPLANNER_ARDUPILOT_DIR=/path/to/ardupilot ./mavplanner/launch_desktop.sh
```

When **ArduPilot SITL** is selected, the connection dialog asks for the simulated home latitude, longitude, altitude, and heading. MavPlanner then opens MAVProxy's console and map (no Gazebo), and forwards MAVProxy output to MAVROS on UDP port `14551`. Set `MAVPLANNER_SITL_MAVROS_PORT` if that port is already in use.

To use a different terrain overlay location:

```bash
MAVPLANNER_TERRAIN_OVERLAY=/path/to/terrain-ws/install/setup.bash ./mavplanner/launch_desktop.sh
```

For terminal-controlled MAVROS plus terrain delivery, use:

```bash
source /opt/ros/humble/setup.bash
source "$HOME/.local/share/mavplanner-terrain-ws/install/setup.bash"
source install/setup.bash
ros2 launch mavplanner mavros_terrain.launch.py \
  mavros_namespace:=mavros fcu_url:=/dev/ttyACM0:57600
```

Then attach MavPlanner to that namespace in a second terminal.

## Multi-drone (Swarm tab)

The **Swarm** tab adds more drones next to the main vehicle. Each added drone has its own MAVROS
connection, so it needs its own namespace (for example `slave1`, `slave2`).

1. **Add drone** opens the same connection dialog as **Connect** (Attach to MAVROS, Physical Drone,
   or Start Simulator), plus a name and a role:
   - **Slave**: flies to triggered locations. **Locations to reach** is the number of triggered
     locations this slave may be sent to before it returns.
   - **Master (survey)**: telemetry only; its GPS position can be used as a trigger source.
   Added SITL drones get their own SITL instance, port and namespace automatically.
2. **Trigger location** adds the master's current GPS position (or a manual latitude, longitude)
   to the **Triggered locations** list and to the map. This button is the stand-in for the
   detection step.
3. Each triggered location is assigned to the first connected slave that still has locations left:
   - The first location: the slave takes off in **AUTO** (takeoff, then loiter at the point), at the
     **Slave altitude** set on the tab.
   - A location triggered while the slave is hovering cuts the hover short and the slave flies there in
     **GUIDED** at the same altitude. A location triggered while it is still flying there is
     queued and visited after a full hover.
   - Each point is hovered for **Hover at each location** seconds (default 10).
   - When a hover ends with nothing queued, or the slave's location count is used up, it goes
     **RTL**. RTL is set to return at the current altitude, so it does not climb. After it lands and
     disarms, the slave is ready for another sortie. Locations that arrive when no slave is
     available stay **Waiting for a slave** and are assigned when one is free.
   - Triggering is not blocked by slave GPS: if the slave's position topic is not publishing,
     arrival is estimated from timing instead.

The dispatch logic lives in `mavplanner/swarm.py` (no ROS or Qt imports) and is covered by
`test/test_swarm.py`. The slave flight path uses no GPS, geofence or collision checks.

## Included examples

- `boundaries/` contains example KML boundaries and waypoint files.
- `generated/` contains sample mission files, including terrain-frame missions. Map preview PNGs created while planning stay local and are ignored by Git.

## Safety and readiness

Keep the ArduPilot pre-arm checks enabled. For a terrain mission, wait for the terrain report to reach `pending: 0` and for all normal pre-arm checks to clear before arming or starting AUTO. Terrain data availability does not by itself prove that a chosen altitude is safe; review terrain accuracy and obstacle clearance separately before physical flight.

## Current verification

The project has been verified with ArduPilot SITL through MAVROS. The Sairam terrain mission uploaded and passed FC readback, SRTM terrain data was downloaded and delivered through MAVROS, the FC reached zero pending terrain blocks, and arm/disarm succeeded. Physical flight-controller verification still requires the target hardware.

## License

Apache-2.0. See [LICENSE](LICENSE).
