from pathlib import Path

import pytest

from mavplanner.mission import Boundary, Point, build_mission, compare, generate_grid, parse_kml, read_waypoints, write_waypoints


def test_grid_stays_inside_boundary():
    boundary = Boundary((Point(13, 80), Point(13, 80.002), Point(13.002, 80.002), Point(13.002, 80)))
    points = generate_grid(boundary, 25, 2, 0)
    assert len(points) > 4
    assert all(13 <= p.lat <= 13.002 and 80 <= p.lon <= 80.002 for p in points)


def test_waypoints_and_readback(tmp_path):
    points = [Point(13.0002, 80.0002), Point(13.0003, 80.0003)]
    mission = build_mission(points, 3, 3)
    path = tmp_path / 'mission.waypoints'
    write_waypoints(path, mission)
    loaded = read_waypoints(path)
    assert compare(mission, loaded) is None
    assert compare(mission, loaded[:-1])


def test_invalid_kml(tmp_path):
    path = tmp_path / 'bad.kml'
    path.write_text('<kml><Polygon/></kml>')
    with pytest.raises(ValueError):
        parse_kml(path)
