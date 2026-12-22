"""MAVROS-only ROS transport for one selected aircraft."""
import threading
import time
from math import isfinite

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, BatteryState
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import ParameterValue, ParameterType
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import Float64
from mavros_msgs.msg import State, ExtendedState, WaypointList, WaypointReached, StatusText, HomePosition, TerrainReport, GPSRAW, GlobalPositionTarget
from mavros_msgs.srv import WaypointPush, WaypointPull, SetMode, CommandBool, CommandTOL, ParamSetV2, StreamRate, MessageInterval
from mavros_msgs.msg import Waypoint

from .mission import Item, Point, compare


def from_waypoint(wp):
    return Item(wp.command, wp.frame, Point(wp.x_lat, wp.y_long), wp.z_alt,
                (wp.param1, wp.param2, wp.param3, wp.param4), wp.autocontinue)


def to_waypoint(item):
    wp = Waypoint()
    wp.command, wp.frame = item.command, item.frame
    wp.x_lat, wp.y_long, wp.z_alt = float(item.point.lat), float(item.point.lon), float(item.height)
    wp.param1, wp.param2, wp.param3, wp.param4 = map(float, item.params)
    wp.autocontinue = item.advance
    return wp


class Vehicle(Node):
    def __init__(self, namespace, on_update, *, node_name='mavplanner_client'):
        super().__init__(node_name)
        self.prefix = '/' + namespace.strip('/') if namespace.strip('/') else '/mavros'
        self.on_update = on_update
        self.data = {'connected': False, 'armed': False, 'mode': '', 'position': None,
                     'heading': None, 'battery': None, 'landed': None, 'sequence': 0,
                     'mission': [], 'mission_version': 0, 'message': '', 'last_fix': 0, 'home': None,
                     'fix_type': None, 'satellites': None, 'speed': None, 'altitude': None,
                     'terrain_pending': None, 'terrain_height': None,
                     'last_terrain_report': 0, 'last_warning_time': 0,
                     'last_state': 0,
                     'battery_voltage': None, 'battery_current': None, 'battery_capacity': None}
        self.lock = threading.RLock()
        self._service_clients = {}
        self._pending_requests = []
        self._request_epoch = 0
        self._closed = False
        latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(State, self.topic('state'), self.state, 10)
        self.create_subscription(ExtendedState, self.topic('extended_state'), self.extended, 10)
        self.create_subscription(NavSatFix, self.topic('global_position/global'), self.gps, qos_profile_sensor_data)
        self.create_subscription(Float64, self.topic('global_position/compass_hdg'), self.heading, qos_profile_sensor_data)
        self.create_subscription(BatteryState, self.topic('battery'), self.battery, qos_profile_sensor_data)
        self.create_subscription(HomePosition, self.topic('home_position/home'), self.home, latched)
        self.create_subscription(GPSRAW, self.topic('gpsstatus/gps1/raw'), self.gps_raw, qos_profile_sensor_data)
        self.create_subscription(Float64, self.topic('global_position/rel_alt'), self.relative_alt, qos_profile_sensor_data)
        self.create_subscription(TerrainReport, self.topic('terrain/report'), self.terrain, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, self.topic('global_position/raw/gps_vel'), self.velocity, qos_profile_sensor_data)
        self.create_subscription(WaypointList, self.topic('mission/waypoints'), self.waypoints, latched)
        self.create_subscription(WaypointReached, self.topic('mission/reached'), self.reached, 10)
        self.create_subscription(StatusText, self.topic('statustext/recv'), self.status, qos_profile_sensor_data)
        self.setpoint_publisher = self.create_publisher(GlobalPositionTarget, self.topic('setpoint_raw/global'), 10)
        self._request_timer = self.create_timer(0.05, self._poll_requests)

    def topic(self, suffix):
        return self.prefix + '/' + suffix

    def update(self, **values):
        with self.lock:
            if self._closed:
                return
            self.data.update(values)
            snapshot = dict(self.data)
        self.on_update(snapshot)

    def state(self, msg):
        self.update(connected=msg.connected, armed=msg.armed, mode=msg.mode,
                    last_state=time.monotonic())

    def extended(self, msg):
        self.update(landed=msg.landed_state)

    def gps(self, msg):
        if (msg.status.status >= 0 and isfinite(msg.latitude) and isfinite(msg.longitude) and
                -90 <= msg.latitude <= 90 and -180 <= msg.longitude <= 180):
            self.update(position=Point(msg.latitude, msg.longitude), last_fix=time.monotonic())

    def gps_raw(self, msg):
        self.update(fix_type=msg.fix_type,
                    satellites=None if msg.satellites_visible == 255 else msg.satellites_visible)

    def relative_alt(self, msg):
        if isfinite(msg.data):
            self.update(altitude=msg.data)

    def velocity(self, msg):
        velocity = msg.twist.linear
        if isfinite(velocity.x) and isfinite(velocity.y):
            self.update(speed=(velocity.x ** 2 + velocity.y ** 2) ** 0.5)

    def terrain(self, msg):
        self.update(terrain_pending=msg.pending,
                    terrain_height=msg.current_height if isfinite(msg.current_height) else None,
                    last_terrain_report=time.monotonic())

    def heading(self, msg):
        if isfinite(msg.data):
            self.update(heading=msg.data)

    def battery(self, msg):
        self.update(battery=msg.percentage,
                    battery_voltage=msg.voltage if isfinite(msg.voltage) and msg.voltage >= 0 else None,
                    battery_current=msg.current if isfinite(msg.current) else None,
                    battery_capacity=msg.capacity if isfinite(msg.capacity) and msg.capacity > 0 else None)

    def home(self, msg):
        if (isfinite(msg.geo.latitude) and isfinite(msg.geo.longitude) and
                -90 <= msg.geo.latitude <= 90 and -180 <= msg.geo.longitude <= 180):
            self.update(home=Point(msg.geo.latitude, msg.geo.longitude))

    def waypoints(self, msg):
        with self.lock:
            if self._closed:
                return
            self.data.update(mission=[from_waypoint(w) for w in msg.waypoints],
                             sequence=msg.current_seq,
                             mission_version=self.data['mission_version'] + 1)
            snapshot = dict(self.data)
        self.on_update(snapshot)

    def reached(self, msg):
        self.update(reached=msg.wp_seq)

    def status(self, msg):
        if msg.severity <= StatusText.WARNING:
            self.update(message=msg.text, last_warning_time=time.monotonic())

    def _client_for(self, service_type, name):
        key = (service_type, name)
        client = self._service_clients.get(key)
        if client is None:
            client = self.create_client(service_type, self.topic(name))
            self._service_clients[key] = client
        return client

    def mission_version(self):
        with self.lock:
            return self.data['mission_version']

    def mission_snapshot(self):
        with self.lock:
            return list(self.data.get('mission', [])), self.data['mission_version']

    def request(self, service_type, name, request, callback, timeout=20):
        started = time.monotonic()
        entry = {
            'service_type': service_type,
            'name': name,
            'request': request,
            'callback': callback,
            'timeout': timeout,
            'started': started,
            'ready_deadline': started + 5.0,
            'future': None,
        }
        with self.lock:
            if self._closed:
                callback(None, f'{name} cancelled (disconnected)')
                return
            self._pending_requests.append(entry)

    def _poll_requests(self):
        with self.lock:
            if self._closed or not self._pending_requests:
                return
            pending = list(self._pending_requests)
        now = time.monotonic()
        remaining = []
        completed = []
        for entry in pending:
            name = entry['name']
            future = entry['future']
            if future is None:
                try:
                    client = self._client_for(entry['service_type'], name)
                    if client.service_is_ready():
                        entry['future'] = client.call_async(entry['request'])
                        remaining.append(entry)
                    elif now >= entry['ready_deadline']:
                        completed.append((entry['callback'], None, f'{name} is unavailable in {self.prefix}'))
                    else:
                        remaining.append(entry)
                except Exception as exc:
                    completed.append((entry['callback'], None, str(exc)))
            elif future.done():
                try:
                    completed.append((entry['callback'], future.result(), None))
                except Exception as exc:
                    completed.append((entry['callback'], None, str(exc)))
            elif now - entry['started'] > entry['timeout']:
                completed.append((entry['callback'], None, f'{name} timed out'))
            else:
                remaining.append(entry)
        with self.lock:
            # Keep any new requests added while polling.
            newly_added = [e for e in self._pending_requests if e not in pending]
            if self._closed:
                for entry in remaining + newly_added:
                    completed.append((entry['callback'], None, f"{entry['name']} cancelled (disconnected)"))
                self._pending_requests.clear()
            else:
                self._pending_requests = remaining + newly_added
        for cb, result, error in completed:
            cb(result, error)

    def cancel_requests(self, names=None):
        """Cancel queued/in-flight service requests matching ``names`` (or all if ``None``)."""
        cancelled = []
        with self.lock:
            self._request_epoch += 1
            if names is None:
                cancelled = list(self._pending_requests)
                self._pending_requests.clear()
            else:
                keep = []
                for entry in self._pending_requests:
                    if entry['name'] in names:
                        cancelled.append(entry)
                    else:
                        keep.append(entry)
                self._pending_requests = keep
        for entry in cancelled:
            entry['callback'](None, f"{entry['name']} cancelled")

    def begin_close(self):
        with self.lock:
            self._closed = True
            pending = list(self._pending_requests)
            self._pending_requests.clear()
        for entry in pending:
            entry['callback'](None, f"{entry['name']} cancelled (disconnected)")

    def cleanup(self):
        self.begin_close()
        try:
            self._request_timer.cancel()
            self.destroy_timer(self._request_timer)
        except Exception:
            pass
        with self.lock:
            clients = list(self._service_clients.values())
            self._service_clients.clear()
        for client in clients:
            try:
                self.destroy_client(client)
            except Exception:
                pass

    def start_telemetry(self, callback):
        epoch = self._request_epoch
        req = StreamRate.Request()
        req.stream_id = StreamRate.Request.STREAM_ALL
        req.message_rate = 4
        req.on_off = True
        def stream_ready(result, error):
            if error:
                callback(None, error)
                return
            with self.lock:
                if self._closed or epoch != self._request_epoch:
                    callback(None, 'start_telemetry cancelled')
                    return
            interval = MessageInterval.Request()
            interval.message_id = 245
            interval.message_rate = 2.0
            self.request(MessageInterval, 'set_message_interval', interval, callback)

        self.request(StreamRate, 'set_stream_rate', req, stream_ready)

    def mode(self, name, callback):
        req = SetMode.Request()
        req.custom_mode = name
        self.request(SetMode, 'set_mode', req, callback)

    def arm(self, armed, callback):
        req = CommandBool.Request()
        req.value = armed
        self.request(CommandBool, 'cmd/arming', req, callback)

    def takeoff(self, altitude, callback):
        req = CommandTOL.Request()
        req.min_pitch = 0.0
        req.yaw = float('nan')
        req.latitude = 0.0
        req.longitude = 0.0
        req.altitude = float(altitude)
        self.request(CommandTOL, 'cmd/takeoff', req, callback)

    def goto(self, latitude, longitude, altitude, terrain=False):
        """GUIDED position setpoint. Altitude is above Home (frame 6) or above terrain (frame 11)."""
        msg = GlobalPositionTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.coordinate_frame = 11 if terrain else 6
        msg.type_mask = 3576   # position only: ignore velocity, acceleration, yaw and yaw rate
        msg.latitude = float(latitude)
        msg.longitude = float(longitude)
        msg.altitude = float(altitude)
        self.setpoint_publisher.publish(msg)

    def pull(self, callback):
        self.request(WaypointPull, 'mission/pull', WaypointPull.Request(), callback)

    def get_param(self, name, callback):
        req = GetParameters.Request()
        req.names = [name]
        self.request(GetParameters, 'param/get_parameters', req, callback)

    def set_param(self, name, value, integer, callback):
        req = ParamSetV2.Request()
        req.param_id = name
        req.value = ParameterValue()
        req.value.type = ParameterType.PARAMETER_INTEGER if integer else ParameterType.PARAMETER_DOUBLE
        if integer:
            req.value.integer_value = int(value)
        else:
            req.value.double_value = float(value)
        self.request(ParamSetV2, 'param/set', req, callback)

    def push(self, items, callback):
        req = WaypointPush.Request()
        req.start_index = 0
        req.waypoints = [to_waypoint(item) for item in items]
        self.request(WaypointPush, 'mission/push', req, callback, 60)


class RosWorker:
    def __init__(self, namespace, on_update, *, node_name='mavplanner_client'):
        if not rclpy.ok():
            rclpy.init()
        self.node = Vehicle(namespace, on_update, node_name=node_name)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def close(self):
        self.node.begin_close()
        self.executor.shutdown(timeout_sec=2)
        self.thread.join(timeout=2)
        self.node.cleanup()
        self.node.destroy_node()
