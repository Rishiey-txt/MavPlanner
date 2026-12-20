"""A native Qt map canvas with independent vehicle and mission overlays."""
from math import atan, cos, floor, log, pi, radians, sinh, sin, tan, degrees
import time

from PyQt5.QtCore import QPointF, Qt, QRectF, QUrl, QStandardPaths
from PyQt5.QtGui import QColor, QPainter, QPen, QBrush, QFont, QPixmap
from PyQt5.QtWidgets import QWidget
from PyQt5.QtNetwork import QNetworkAccessManager, QNetworkRequest, QNetworkDiskCache
from pathlib import Path

from .mission import Point


class MapCanvas(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(500, 430)
        self.setMouseTracking(True)
        self.center = Point(13.05, 80.25)
        self.scale = 0.8
        self.points = []
        self.mission_points = []
        self.boundary = []
        self.holes = []
        self.track = []
        self.position = None
        self.home = None
        self.heading = 0
        self.last_fix = 0
        self.sequence = 0
        self.follow = True
        # Panning is the safe default. Waypoint creation requires an explicit tool.
        self.tool = 'pan'
        self.on_edit = lambda: None
        self.drag = None
        self.history = []
        self.history_limit = 50
        self.network = QNetworkAccessManager(self)
        self.cache = QNetworkDiskCache(self)
        cache_dir = Path(QStandardPaths.writableLocation(QStandardPaths.CacheLocation)) / 'tiles'
        cache_dir.mkdir(parents=True, exist_ok=True)
        self.cache.setCacheDirectory(str(cache_dir))
        self.cache.setMaximumCacheSize(150_000_000)
        self.network.setCache(self.cache)
        self.tiles = {}
        self.pending = set()

    def xy(self, point):
        factor = 111_320 * cos(radians(self.center.lat))
        return QPointF(self.width()/2 + (point.lon-self.center.lon)*factor*self.scale,
                       self.height()/2 - (point.lat-self.center.lat)*111_320*self.scale)

    def geo(self, xy):
        return Point(self.center.lat + (self.height()/2-xy.y())/(111_320*self.scale),
                     self.center.lon + (xy.x()-self.width()/2)/(111_320*cos(radians(self.center.lat))*self.scale))

    def record_state(self):
        state = (list(self.points), list(self.boundary), [list(hole) for hole in self.holes])
        if self.history and self.history[-1] == state:
            return
        self.history.append(state)
        self.history = self.history[-self.history_limit:]

    def undo(self):
        if not self.history:
            return False
        self.points, self.boundary, self.holes = self.history.pop()
        self.drag = None
        self.on_edit()
        self.update()
        return True

    def mousePressEvent(self, event):
        pos = event.localPos()
        if event.button() != Qt.LeftButton:
            return
        if self.tool == 'pan':
            self.drag = ('pan', pos, self.center)
            self.update()
            return
        if self.tool == 'waypoints':
            for i, point in enumerate(self.points):
                if (self.xy(point)-pos).manhattanLength() < 14:
                    self.record_state()
                    self.drag = ('point', i)
                    return
            self.record_state()
            self.points.append(self.geo(pos))
            self.drag = ('point', len(self.points)-1)
            self.on_edit()
        elif self.tool == 'boundary':
            self.record_state()
            self.boundary.append(self.geo(pos))
            self.on_edit()
        self.update()

    def mouseMoveEvent(self, event):
        if not self.drag:
            return
        if self.drag[0] == 'point':
            self.points[self.drag[1]] = self.geo(event.localPos())
            self.on_edit()
        elif self.drag[0] == 'pan':
            start, original = self.drag[1:]
            dx = (event.x()-start.x())/(111_320*cos(radians(original.lat))*self.scale)
            dy = (event.y()-start.y())/(111_320*self.scale)
            self.center = Point(original.lat+dy, original.lon-dx)
            self.follow = False
        self.update()

    def mouseReleaseEvent(self, event):
        self.drag = None

    def zoom_in(self):
        self.scale = min(50, self.scale * 1.3)
        self.update()

    def zoom_out(self):
        self.scale = max(0.02, self.scale / 1.3)
        self.update()

    def wheelEvent(self, event):
        if event.angleDelta().y() > 0:
            self.zoom_in()
        else:
            self.zoom_out()

    def set_vehicle(self, snapshot):
        position = snapshot.get('position')
        if position and position != self.position:
            self.track.append(position)
            self.track = self.track[-3000:]
            self.position = position
            if self.follow:
                self.center = position
        self.home = snapshot.get('home') or self.home
        self.heading = snapshot.get('heading') or 0
        self.last_fix = snapshot.get('last_fix') or 0
        self.sequence = snapshot.get('sequence') or 0
        self.update()

    def tile_finished(self, reply, key):
        self.pending.discard(key)
        if reply.error() == reply.NoError:
            pixmap = QPixmap()
            if pixmap.loadFromData(reply.readAll()):
                self.tiles[key] = pixmap
                if len(self.tiles) > 180:
                    self.tiles.pop(next(iter(self.tiles)))
                self.update()
        reply.deleteLater()

    def draw_tiles(self, painter):
        zoom = max(1, min(19, round(log(111_320 * 360 * self.scale / 256, 2))))
        count = 2 ** zoom
        lat = max(-85, min(85, self.center.lat))
        cx = (self.center.lon + 180) / 360 * count
        cy = (1 - log(tan(radians(lat)) + 1/cos(radians(lat))) / pi) / 2 * count
        pixels_per_tile = max(1, 360 / count * 111_320 * cos(radians(lat)) * self.scale)
        radius_x = min(8, int(self.width()/pixels_per_tile/2)+2)
        radius_y = min(8, int(self.height()/pixels_per_tile/2)+2)
        for x in range(floor(cx)-radius_x, floor(cx)+radius_x+1):
            for y in range(floor(cy)-radius_y, floor(cy)+radius_y+1):
                if not 0 <= y < count:
                    continue
                key = (zoom, x % count, y)
                west = x / count * 360 - 180
                east = (x+1) / count * 360 - 180
                north = degrees(atan(sinh(pi * (1 - 2*y/count))))
                south = degrees(atan(sinh(pi * (1 - 2*(y+1)/count))))
                top_left = self.xy(Point(north, west))
                bottom_right = self.xy(Point(south, east))
                rect = QRectF(top_left, bottom_right).normalized()
                if key in self.tiles:
                    painter.drawPixmap(rect, self.tiles[key], QRectF(0, 0, 256, 256))
                elif key not in self.pending and len(self.pending) < 6:
                    request = QNetworkRequest(QUrl(f'https://tile.openstreetmap.org/{zoom}/{x % count}/{y}.png'))
                    request.setRawHeader(b'User-Agent', b'MavPlanner/0.1 (Ubuntu survey planner)')
                    request.setAttribute(QNetworkRequest.FollowRedirectsAttribute, True)
                    reply = self.network.get(request)
                    self.pending.add(key)
                    reply.finished.connect(lambda reply=reply, key=key: self.tile_finished(reply, key))

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor('#e5ebeb'))
        self.draw_tiles(painter)
        painter.setPen(QPen(QColor('#cbd5d5'), 1))
        grid = max(40, int(100*self.scale))
        for x in range(self.width()//grid+1):
            painter.drawLine(x*grid, 0, x*grid, self.height())
        for y in range(self.height()//grid+1):
            painter.drawLine(0, y*grid, self.width(), y*grid)
        painter.setPen(QColor('#587070'))
        painter.setFont(QFont('Sans', 10))
        if not self.tiles:
            painter.drawText(18, 28, 'Loading map imagery · mission and aircraft remain visible')
        painter.drawText(18, self.height()-14, '© OpenStreetMap contributors')

        def polyline(points, color, width=2, closed=False):
            painter.setPen(QPen(QColor(color), width))
            series = list(points)
            if closed and len(series)>2:
                series.append(series[0])
            for a, b in zip(series, series[1:]):
                painter.drawLine(self.xy(a), self.xy(b))

        polyline(self.boundary, '#cf8550', 2, True)
        for hole in self.holes:
            polyline(hole, '#cf8550', 2, True)
        polyline(self.points, '#21788a', 2)
        polyline(self.mission_points, '#1850a0', 2)
        polyline(self.track, '#2d9b7e', 3)
        shown = self.mission_points if self.mission_points else self.points
        for index, point in enumerate(shown):
            p = self.xy(point)
            active = index + (2 if self.mission_points else 1) == self.sequence
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor('#f5a447' if active else '#17677a'))
            painter.drawEllipse(p, 11, 11)
            painter.setPen(QColor('white'))
            painter.drawText(QRectF(p.x()-11,p.y()-10,22,20), Qt.AlignCenter, str(index+1))
        if self.home:
            p = self.xy(self.home)
            painter.setPen(QPen(QColor('#263b4d'), 2))
            painter.setBrush(QColor('white'))
            painter.drawEllipse(p, 9, 9)
            painter.drawText(QPointF(p.x()+13,p.y()-13), 'Home')
        if self.position:
            p = self.xy(self.position)
            painter.save()
            painter.translate(p)
            painter.rotate(self.heading)
            stale = time.monotonic()-self.last_fix > 3
            painter.setBrush(QColor('#8c949b' if stale else '#dc4e3e'))
            painter.setPen(QPen(QColor('white'), 2))
            from PyQt5.QtGui import QPolygonF
            painter.drawPolygon(QPolygonF([QPointF(0,-17),QPointF(11,12),QPointF(0,7),QPointF(-11,12)]))
            painter.restore()
