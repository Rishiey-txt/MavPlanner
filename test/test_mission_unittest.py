import tempfile
import time
import unittest
from pathlib import Path

from mavplanner.mission import Boundary, Item, Point, CHANGE_SPEED, build_mission, compare, controller_rows, generate_grid, parse_kml, read_waypoints, write_waypoints
from mavplanner.eta import estimate
from mavplanner.ros import RosWorker, Vehicle, to_waypoint
from mavplanner.app import Window
from mavros_msgs.msg import GPSRAW, State
import rclpy


class MissionTests(unittest.TestCase):
    def test_generated_mission_carries_speed_through_upload_and_readback(self):
        mission = build_mission([Point(13.0002, 80.0002)], 3, 3, 1.0)
        self.assertEqual([item.command for item in mission], [22, CHANGE_SPEED, 16, 20])
        self.assertEqual(mission[1].params[:2], (0.0, 1.0))
        rows = controller_rows(mission, Point(13, 80))
        self.assertIsNone(compare(mission, rows))
        changed_speed = list(rows)
        changed_speed[2] = Item(CHANGE_SPEED, 0, Point(0, 0), 0, (0.0, 8.0, 0.0, 0.0))
        self.assertIn('command options', compare(mission, changed_speed))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'speed.waypoints'
            write_waypoints(path, mission)
            self.assertIsNone(compare(mission, read_waypoints(path)))

    def test_grid_and_hole(self):
        boundary = Boundary(
            (Point(13, 80), Point(13, 80.002), Point(13.002, 80.002), Point(13.002, 80)),
            ((Point(13.0008, 80.0008), Point(13.0008, 80.0012),
              Point(13.0012, 80.0012), Point(13.0012, 80.0008)),),
        )
        points = generate_grid(boundary, 25, 2, 0)
        self.assertGreater(len(points), 4)
        self.assertTrue(all(13 <= p.lat <= 13.002 and 80 <= p.lon <= 80.002 for p in points))
        north_home = Point(points[-1].lat + 0.001, points[-1].lon)
        reversed_points = generate_grid(boundary, 25, 2, 0, home=north_home)
        self.assertEqual(reversed_points, list(reversed(points)))

    def test_waypoint_roundtrip_and_mismatch(self):
        mission = build_mission([Point(13.0002, 80.0002)], 3, 3)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'mission.waypoints'
            write_waypoints(path, mission)
            loaded = read_waypoints(path)
        self.assertIsNone(compare(mission, loaded))
        self.assertIsNotNone(compare(mission, loaded[:-1]))

    def test_ros_waypoint_accepts_integer_home_coordinates(self):
        mission = build_mission([Point(13.0002, 80.0002)], 3, 3)
        waypoint = to_waypoint(mission[0])
        self.assertEqual((waypoint.x_lat, waypoint.y_long), (0.0, 0.0))

    def test_controller_home_row(self):
        mission = build_mission([Point(13.0002, 80.0002)], 3, 3)
        rows = controller_rows(mission, Point(13, 80))
        self.assertEqual(len(rows), len(mission) + 1)
        self.assertIsNone(compare(mission, rows))

    def test_eta_hover_and_landing(self):
        start, end, home = Point(13, 80), Point(13.001, 80), Point(13, 80)
        survey, total, hover = estimate(start, [end], home, 5, 3, 2, 15, 5, 5, .5, 0)
        self.assertGreater(total, survey)
        self.assertFalse(hover)
        _, _, hover = estimate(start, [end], home, 5, 3, 2, 15, 5, 5, .5, 3)
        self.assertTrue(hover)

    def test_bad_kml(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'bad.kml'
            path.write_text('<kml><Polygon/></kml>')
            with self.assertRaises(ValueError):
                parse_kml(path)

    def test_gps_quality_uses_fc_raw_values(self):
        class Sink:
            def update(self, **values):
                self.values = values
        sink = Sink()
        raw = GPSRAW()
        raw.fix_type = 5
        raw.satellites_visible = 18
        Vehicle.gps_raw(sink, raw)
        self.assertEqual(sink.values, {'fix_type': 5, 'satellites': 18})
        raw.satellites_visible = 255
        Vehicle.gps_raw(sink, raw)
        self.assertIsNone(sink.values['satellites'])

    def test_stale_fc_state_is_not_connected(self):
        class Snapshot:
            snapshot = {'connected': True, 'last_state': time.monotonic() - 10}
        self.assertFalse(Window.connected_now(Snapshot()))
        Snapshot.snapshot['last_state'] = time.monotonic()
        self.assertTrue(Window.connected_now(Snapshot()))

    def test_fc_rtl_frame_normalization(self):
        route = build_mission([Point(13.0002, 80.0002)], 3, 3)
        route[-1] = Item(20, 3, Point(0, 0), 0)
        actual = route[:-1] + [Item(20, 0, Point(0, 0), 0)]
        self.assertIsNone(compare(route, actual))

    def test_ros_worker_reconnect_receives_new_state(self):
        first = RosWorker('mavplanner_test_old', lambda data: None)
        first.close()
        updates = []
        second = RosWorker('mavplanner_test_new', updates.append)
        publisher_node = rclpy.create_node('mavplanner_reconnect_fixture')
        publisher = publisher_node.create_publisher(State, '/mavplanner_test_new/state', 10)
        try:
            state = State()
            state.connected = True
            for _ in range(30):
                publisher.publish(state)
                if any(item['connected'] for item in updates):
                    break
                time.sleep(.05)
            self.assertTrue(any(item['connected'] for item in updates))
        finally:
            publisher_node.destroy_node()
            second.close()
