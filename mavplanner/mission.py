"""Survey geometry, mission formats, and readback comparison."""

from dataclasses import dataclass
from itertools import pairwise
from math import asin, cos, hypot, isfinite, radians, sin, sqrt
from pathlib import Path
import heapq
import xml.etree.ElementTree as ET

from shapely import affinity
from shapely.geometry import LineString, Polygon

EARTH = 6_371_008.8
WAYPOINT, RTL, TAKEOFF, CHANGE_SPEED = 16, 20, 22, 178
GLOBAL, ABOVE_HOME, ABOVE_TERRAIN = 0, 3, 10
FRAME_ALIASES = {5: GLOBAL, 6: ABOVE_HOME, 11: ABOVE_TERRAIN}


@dataclass(frozen=True)
class Point:
    lat: float
    lon: float

    def __post_init__(self):
        if not (-90 <= self.lat <= 90 and -180 <= self.lon <= 180):
            raise ValueError("Latitude or longitude is outside its valid range.")


@dataclass(frozen=True)
class Item:
    command: int
    frame: int
    point: Point
    height: float
    params: tuple = (0.0, 0.0, 0.0, 0.0)
    advance: bool = True


@dataclass(frozen=True)
class Boundary:
    outer: tuple
    holes: tuple = ()


def distance(a, b):
    h = sin(radians(b.lat - a.lat) / 2) ** 2
    h += cos(radians(a.lat)) * cos(radians(b.lat)) * sin(radians(b.lon - a.lon) / 2) ** 2
    return EARTH * 2 * asin(sqrt(min(1, max(0, h))))


def parse_kml(path):
    data = Path(path).read_bytes()
    if len(data) > 5_000_000 or b"\x00" in data or b"<!" in data.upper():
        raise ValueError("Use a UTF-8 KML file under 5 MB without document declarations.")
    root = ET.fromstring(data.decode("utf-8-sig"))
    polygons = root.findall(".//{*}Polygon")
    if len(polygons) != 1:
        raise ValueError("The KML must contain exactly one polygon.")

    def ring(element):
        coordinates = element.find(".//{*}coordinates")
        if coordinates is None or not coordinates.text:
            raise ValueError("A boundary ring is missing coordinates.")
        points = []
        for coordinate in coordinates.text.split():
            lon, lat, *_ = coordinate.split(",")
            points.append(Point(float(lat), float(lon)))
        if points and points[0] == points[-1]:
            points.pop()
        return tuple(points)

    polygon = polygons[0]
    outer = polygon.find("{*}outerBoundaryIs")
    if outer is None:
        raise ValueError("The KML polygon has no outer boundary.")
    boundary = Boundary(ring(outer), tuple(map(ring, polygon.findall("{*}innerBoundaryIs"))))
    survey_polygon(boundary)
    return boundary


def survey_polygon(boundary):
    if len(set(boundary.outer)) < 3 or any(len(set(hole)) < 3 for hole in boundary.holes):
        raise ValueError("Each boundary ring needs at least three distinct points.")
    origin = boundary.outer[0]
    east_scale = EARTH * cos(radians(origin.lat))
    if abs(origin.lat) > 85:
        raise ValueError("Survey grids are supported between 85° south and 85° north.")

    def to_local(point):
        longitude = (point.lon - origin.lon + 180) % 360 - 180
        x, y = radians(longitude) * east_scale, radians(point.lat - origin.lat) * EARTH
        if hypot(x, y) > 50_000:
            raise ValueError("Survey boundaries must fit within 50 km of their first point.")
        return x, y

    def to_geo(x, y):
        longitude = (origin.lon + x / east_scale * 180 / 3.141592653589793 + 180) % 360 - 180
        return Point(origin.lat + y / EARTH * 180 / 3.141592653589793, longitude)

    polygon = Polygon(list(map(to_local, boundary.outer)), [list(map(to_local, h)) for h in boundary.holes])
    if not polygon.is_valid or polygon.area <= 0:
        raise ValueError("Boundary rings must enclose an area without crossing or overlapping.")
    return polygon, to_geo


def connect_inside(area, start, end, vertices):
    if start == end:
        return []
    if area.covers(LineString([start, end])):
        return [end]

    nodes = [start, end, *vertices]
    queue, costs, parent = [(0.0, 0)], {0: 0.0}, {}
    while queue:
        cost, current = heapq.heappop(queue)
        if current == 1:
            route = [end]
            while parent[current] != 0:
                current = parent[current]
                route.append(nodes[current])
            return route[::-1]
        if cost != costs[current]:
            continue
        for index, point in enumerate(nodes):
            length = hypot(point[0] - nodes[current][0], point[1] - nodes[current][1])
            candidate = cost + length
            if length and candidate < costs.get(index, float("inf")):
                if area.covers(LineString([nodes[current], point])):
                    costs[index], parent[index] = candidate, current
                    heapq.heappush(queue, (candidate, index))
    raise ValueError("Two survey passes cannot be connected inside the boundary.")


def generate_grid(boundary, spacing, margin, angle, home=None):
    if home is not None:
        routes = [generate_grid(boundary, spacing, margin, heading)
                  for heading in (angle, angle + 180)]
        candidates = [candidate for route in routes
                      for candidate in (route, list(reversed(route)))]
        return min(candidates, key=lambda route: (distance(home, route[0]),
                                                  sum(distance(a, b) for a, b in pairwise(route))))
    if not all(map(isfinite, (spacing, margin, angle))) or spacing <= 0 or margin < 0:
        raise ValueError("Use a positive pass spacing and a nonnegative margin.")
    polygon, to_geo = survey_polygon(boundary)
    inset = polygon.buffer(-margin, join_style=2) if margin else polygon
    if inset.is_empty or inset.geom_type != "Polygon":
        raise ValueError("The margin leaves no single connected survey area.")
    area = affinity.rotate(inset, -angle, origin=(0, 0))
    # Clipping and rotation can move endpoints a few ULPs off the polygon edge.
    # Use a micron tolerance for segment coverage.
    covered = area.buffer(0.000001)
    x0, y0, x1, y1 = area.bounds
    count = max(1, int((y1 - y0) / spacing))
    if count > 500:
        raise ValueError("Too many survey passes. Increase spacing.")
    first = (y0 + y1 - (count - 1) * spacing) / 2
    rings = [area.exterior, *area.interiors]
    vertices = list(dict.fromkeys(point for ring in rings for point in list(ring.coords)[:-1]))
    if len(vertices) > 800:
        raise ValueError("Simplify the survey boundary to 800 vertices or fewer.")
    route = []
    for index in range(count):
        y = first + spacing * index
        clipped = area.intersection(LineString([(x0 - 1, y), (x1 + 1, y)]))
        lines = [clipped] if clipped.geom_type == "LineString" else list(getattr(clipped, "geoms", ()))
        passes = [
            sorted([tuple(line.coords[0]), tuple(line.coords[-1])])
            for line in lines if line.geom_type == "LineString" and line.length > 1e-5
        ]
        for segment in sorted(passes, reverse=bool(index % 2)):
            start, end = segment[::(-1 if index % 2 else 1)]
            route.extend(connect_inside(covered, route[-1], start, vertices) if route else [start])
            route.append(end)
            if len(route) > 700:
                raise ValueError("The route exceeds 700 points. Increase spacing or simplify the boundary.")
    if not route:
        raise ValueError("No sweep passes intersect the boundary. Try another sweep angle.")
    c, s = cos(radians(angle)), sin(radians(angle))
    return [to_geo(c * x - s * y, s * x + c * y) for x, y in route]


def build_mission(points, takeoff, survey, speed=5.0):
    if not points or len(points) > 700:
        raise ValueError("Add between 1 and 700 survey points.")
    if not all(isfinite(height) and height > 0 for height in (takeoff, survey)):
        raise ValueError("Takeoff and survey heights must both be positive.")
    if not isfinite(speed) or not 0.1 <= speed <= 20:
        raise ValueError("Mission speed must be between 0.1 and 20 m/s.")
    zero = Point(0, 0)
    return [
        Item(TAKEOFF, ABOVE_HOME, zero, takeoff),
        Item(CHANGE_SPEED, GLOBAL, zero, 0, (0.0, speed, 0.0, 0.0)),
        *(Item(WAYPOINT, ABOVE_TERRAIN, point, survey) for point in points),
        Item(RTL, GLOBAL, zero, 0),
    ]


def controller_rows(items, home):
    return [Item(WAYPOINT, GLOBAL, home, 0), *items]


def split_home(items):
    # ArduPilot exposes Home at sequence 0. Mission-only files can start with TAKEOFF.
    has_home = bool(items and items[0].command == WAYPOINT and items[0].frame in (GLOBAL, 5))
    return (items[0].point, items[1:]) if has_home else (None, items)


def compare(expected, actual):
    _, expected = split_home(expected)
    _, actual = split_home(actual)
    if len(expected) != len(actual):
        return f"Controller has {len(actual)} mission items. Expected {len(expected)}."
    for index, (sent, read) in enumerate(zip(expected, actual), 1):
        differing = []
        if sent.command != read.command:
            differing.append("command")
        # ArduPilot normalizes RTL to frame 0; RTL has no position/altitude target.
        if sent.command != RTL and FRAME_ALIASES.get(sent.frame, sent.frame) != FRAME_ALIASES.get(read.frame, read.frame):
            differing.append("altitude frame")
        if not isfinite(read.height) or abs(sent.height - read.height) > 0.02:
            differing.append("altitude")
        if distance(sent.point, read.point) > 0.20:
            differing.append("coordinates")
        if sent.advance != read.advance or any(
            not isfinite(b) or abs(a - b) > 1e-4 for a, b in zip(sent.params, read.params)
        ):
            differing.append("command options")
        if differing:
            return f"Mission item {index} differs in {', '.join(differing)}."
    return None


def read_waypoints(path):
    text = Path(path).read_text(encoding="utf-8-sig")
    lines = [line for line in text.splitlines() if line.strip()]
    if not lines or lines[0].strip() != "QGC WPL 110":
        raise ValueError("Expected a QGC WPL 110 waypoint file.")
    if len(lines) > 704:
        raise ValueError("The waypoint file exceeds the mission size limit.")
    result = []
    for index, line in enumerate(lines[1:]):
        seq, current, frame, cmd, p1, p2, p3, p4, lat, lon, height, advance = line.split()
        if int(seq) != index or current not in ("0", "1") or advance not in ("0", "1"):
            raise ValueError(f"Invalid sequence or flags at waypoint row {index}.")
        values = tuple(map(float, (p1, p2, p3, p4, height)))
        if not all(map(isfinite, values)) or not (0 <= int(frame) <= 255 and 0 <= int(cmd) <= 65535):
            raise ValueError(f"Invalid values at waypoint row {index}.")
        result.append(Item(int(cmd), int(frame), Point(float(lat), float(lon)), values[4], values[:4], advance == "1"))
    if not split_home(result)[1]:
        raise ValueError("The waypoint file has no mission items.")
    return result


def write_waypoints(path, items):
    lines = ["QGC WPL 110"]
    for index, item in enumerate(items):
        fields = [index, int(index == 0), item.frame, item.command, *item.params,
                  f"{item.point.lat:.8f}", f"{item.point.lon:.8f}", item.height, int(item.advance)]
        lines.append("\t".join(map(str, fields)))
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def survey_duration(points, speed, start=None):
    if not points or speed is None or speed <= 0:
        return None
    remaining = ([start] if start else []) + list(points)
    return sum(distance(a, b) for a, b in pairwise(remaining)) / speed
