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
from mavros_msgs.msg import State, ExtendedState, WaypointList, WaypointReached, StatusText, HomePosition, TerrainReport, GPSRAW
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

    def topic(self, suffix):
        return self.prefix + '/' + suffix

    def update(self, **values):
        with self.lock:
            self.data.update(values)
            snapshot = dict(self.data)
        self.on_update(snapshot)

    def state(self, msg):
        self.update(connected=msg.connected, armed=msg.armed, mode=msg.mode,
                    last_state=time.monotonic())

    def extended(self, msg):
        self.update(landed=msg.landed_state)

    def gps(self, msg):
        if msg.status.status >= 0:
            self.update(position=Point(msg.latitude, msg.longitude), last_fix=time.monotonic())

    def gps_raw(self, msg):
        self.update(fix_type=msg.fix_type,
                    satellites=None if msg.satellites_visible == 255 else msg.satellites_visible)

    def relative_alt(self, msg):
        self.update(altitude=msg.data)

    def velocity(self, msg):
        velocity = msg.twist.linear
        self.update(speed=(velocity.x ** 2 + velocity.y ** 2) ** 0.5)

    def terrain(self, msg):
        self.update(terrain_pending=msg.pending,
                    terrain_height=msg.current_height if isfinite(msg.current_height) else None,
                    last_terrain_report=time.monotonic())

    def heading(self, msg):
        self.update(heading=msg.data)

    def battery(self, msg):
        self.update(battery=msg.percentage,
                    battery_voltage=msg.voltage if isfinite(msg.voltage) and msg.voltage >= 0 else None,
                    battery_current=msg.current if isfinite(msg.current) else None,
                    battery_capacity=msg.capacity if isfinite(msg.capacity) and msg.capacity > 0 else None)

    def home(self, msg):
        self.update(home=Point(msg.geo.latitude, msg.geo.longitude))

    def waypoints(self, msg):
        self.update(mission=[from_waypoint(w) for w in msg.waypoints], sequence=msg.current_seq,
                    mission_version=self.data['mission_version'] + 1)

    def reached(self, msg):
        self.update(reached=msg.wp_seq)

    def status(self, msg):
        if msg.severity <= StatusText.WARNING:
            self.update(message=msg.text, last_warning_time=time.monotonic())

    def request(self, service_type, name, request, callback, timeout=20):
        client = self.create_client(service_type, self.topic(name))
        if not client.wait_for_service(timeout_sec=1):
            callback(None, f'{name} is unavailable in {self.prefix}')
            return
        future = client.call_async(request)
        started = time.monotonic()

        def finish():
            if future.done():
                try:
                    callback(future.result(), None)
                except Exception as exc:
                    callback(None, str(exc))
                timer.cancel()
            elif time.monotonic() - started > timeout:
                callback(None, f'{name} timed out')
                timer.cancel()

        timer = self.create_timer(0.1, finish)

    def start_telemetry(self, callback):
        req = StreamRate.Request()
        req.stream_id = StreamRate.Request.STREAM_ALL
        req.message_rate = 4
        req.on_off = True
        def stream_ready(result, error):
            if error:
                callback(None, error)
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
        self.executor.shutdown(timeout_sec=2)
        self.thread.join(timeout=2)
        self.node.destroy_node()
