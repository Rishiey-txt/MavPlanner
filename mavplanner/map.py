"""A native Qt map canvas with independent vehicle and mission overlays."""
from math import atan, cos, floor, log, pi, radians, sinh, sin, tan, degrees
import logging
import time

from PyQt5.QtCore import QPointF, Qt, QRectF, QTimer, QUrl, QStandardPaths, pyqtSlot
from PyQt5.QtGui import QColor, QPainter, QPen, QBrush, QFont, QPixmap, QPolygonF
from PyQt5.QtWidgets import QWidget
from PyQt5.QtNetwork import QNetworkAccessManager, QNetworkReply, QNetworkRequest, QNetworkDiskCache
from pathlib import Path

from .mission import Point


LOG = logging.getLogger(__name__)
TILE_URLS = {
    'Street': 'https://tile.openstreetmap.org/{z}/{x}/{y}.png',
    'Satellite': ('https://services.arcgisonline.com/ArcGIS/rest/services/'
                  'World_Imagery/MapServer/tile/{z}/{y}/{x}'),
}
MAX_TILE_ZOOM = {'Street': 19, 'Satellite': 19}


class MapCanvas(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(500, 430)
        self.setMouseTracking(True)
        self.setAttribute(Qt.WA_OpaquePaintEvent, True)
        self._last_stale = True
        self.center = Point(13.05, 80.25)
        self.scale = 0.8
        self.points = []
        self.view_mode = 'plan'
        self.mission_points = []
        self.mission_point_sequences = []
        self.boundary = []
        self.holes = []
        self.track = []
        self.position = None
        self.fleet = []      # (name, Point, heading, colour) for added drones
        self.targets = []    # (number, Point, status) for triggered locations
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
        self.basemap = 'Street'
        self.pending = set()
        self.tile_requests = {}
        self.network.finished.connect(self.tile_finished)
        self.failed_tiles = set()
        self.tile_errors = {}
        self.blocked_providers = set()
        self.tile_retries = {}
        for basemap in TILE_URLS:
            timer = QTimer(self)
            timer.setSingleShot(True)
            timer.timeout.connect(lambda name=basemap: self.retry_tiles(name))
            self.tile_retries[basemap] = timer

    def set_basemap(self, basemap):
        if basemap not in TILE_URLS:
            raise ValueError(f'Unknown basemap: {basemap}')
        self.basemap = basemap
        self.scale = min(self.scale, self.maximum_scale())
        self.update()

    def set_view_mode(self, mode):
        self.view_mode = mode
        self.update()

    def maximum_scale(self):
        return 256 * 2 ** MAX_TILE_ZOOM[self.basemap] / (111_320 * 360)

    def xy(self, point):
        factor = 111_320 * cos(radians(self.center.lat))
        return QPointF(self.width()/2 + (point.lon-self.center.lon)*factor*self.scale,
                       self.height()/2 - (point.lat-self.center.lat)*111_320*self.scale)

    def geo(self, xy):
        lat = self.center.lat + (self.height()/2-xy.y())/(111_320*self.scale)
        lon = self.center.lon + (xy.x()-self.width()/2)/(111_320*cos(radians(self.center.lat))*self.scale)
        return Point(max(-85.0, min(85.0, lat)), (lon + 180.0) % 360.0 - 180.0)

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
            lat = max(-85.0, min(85.0, original.lat + dy))
            lon = (original.lon - dx + 180.0) % 360.0 - 180.0
            self.center = Point(lat, lon)
            self.follow = False
        self.update()

    def mouseReleaseEvent(self, event):
        self.drag = None

    def zoom_in(self):
        self.scale = min(self.maximum_scale(), self.scale * 1.3)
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
        changed = False
        position = snapshot.get('position')
        if position and position != self.position:
            self.track.append(position)
            self.track = self.track[-3000:]
            self.position = position
            changed = True
            if self.follow:
                self.center = position
        home = snapshot.get('home') or self.home
        if home != self.home:
            self.home = home
            changed = True
        heading = snapshot.get('heading')
        if heading is None:
            heading = 0
        if abs(heading - self.heading) >= 0.5:
            self.heading = heading
            changed = True
        self.last_fix = snapshot.get('last_fix') or 0
        stale = time.monotonic() - self.last_fix > 6
        if stale != self._last_stale:
            self._last_stale = stale
            changed = True
        sequence = snapshot.get('sequence') or 0
        if sequence != self.sequence:
            self.sequence = sequence
            changed = True
        if changed:
            self.update()

    def set_mission(self, points, sequences):
        if points != self.mission_points or sequences != self.mission_point_sequences:
            self.mission_points = points
            self.mission_point_sequences = sequences
            self.update()

    def set_overlays(self, targets, fleet):
        if targets != self.targets or fleet != self.fleet:
            self.targets = targets
            self.fleet = fleet
            self.update()

    def reset_vehicle(self):
        self.position = None
        self.home = None
        self.heading = 0
        self.last_fix = 0
        self.sequence = 0
        self._last_stale = True
        self.track.clear()
        self.mission_points = []
        self.mission_point_sequences = []
        self.update()

    def refresh_staleness(self):
        stale = time.monotonic() - self.last_fix > 6
        if stale != self._last_stale:
            self._last_stale = stale
            if self.position:
                self.update()

    def retry_tiles(self, basemap):
        self.failed_tiles = {key for key in self.failed_tiles if key[0] != basemap}
        self.blocked_providers.discard(basemap)
        self.tile_errors.pop(basemap, None)
        self.update()

    @pyqtSlot(QNetworkReply)
    def tile_finished(self, reply):
        entry = self.tile_requests.pop(reply, None)
        if entry is None:
            reply.deleteLater()
            return
        key, deadline = entry
        basemap = key[0]
        retry_timer = self.tile_retries[basemap]
        timed_out = not deadline.isActive()
        deadline.stop()
        self.pending.discard(key)
        status = reply.attribute(QNetworkRequest.HttpStatusCodeAttribute)
        blocked = reply.hasRawHeader(b'x-blocked') or status in (403, 429)
        pixmap = QPixmap()
        if timed_out:
            error = 'request timed out'
        elif blocked:
            error = 'tile provider denied or limited access'
        elif reply.error() != reply.NoError:
            error = f'HTTP {status}' if status else reply.errorString()
        elif not pixmap.loadFromData(reply.readAll()):
            error = 'server returned an invalid tile image'
        else:
            error = ''
        if error:
            if error != self.tile_errors.get(basemap):
                LOG.warning('Map tile %s: %s', key, error)
            self.tile_errors[basemap] = error
            self.failed_tiles.add(key)
            if blocked:
                self.blocked_providers.add(basemap)
            wait = 60_000 if blocked else 15_000
            retry_after = bytes(reply.rawHeader(b'Retry-After'))
            if retry_after.isdigit() and len(retry_after) <= 6:
                wait = max(wait, 1000 * int(retry_after))
            if not retry_timer.isActive() or (blocked and retry_timer.remainingTime() < wait):
                retry_timer.start(wait)
        else:
            self.tiles[key] = pixmap
            if len(self.tiles) > 180:
                self.tiles.pop(next(iter(self.tiles)))
        reply.deleteLater()
        self.update()

    def draw_tiles(self, painter):
        max_zoom = MAX_TILE_ZOOM[self.basemap]
        zoom = max(1, min(max_zoom, round(log(111_320 * 360 * self.scale / 256, 2))))
        count = 2 ** zoom
        lat = max(-85, min(85, self.center.lat))
        cx = (self.center.lon + 180) / 360 * count
        cy = (1 - log(tan(radians(lat)) + 1/cos(radians(lat))) / pi) / 2 * count
        pixels_per_tile = max(1, 360 / count * 111_320 * cos(radians(lat)) * self.scale)
        radius_x = min(8, int(self.width()/pixels_per_tile/2)+2)
        radius_y = min(8, int(self.height()/pixels_per_tile/2)+2)
        candidates = [(x, y) for x in range(floor(cx)-radius_x, floor(cx)+radius_x+1)
                      for y in range(floor(cy)-radius_y, floor(cy)+radius_y+1)]
        candidates.sort(key=lambda tile: (tile[0]+0.5-cx)**2 + (tile[1]+0.5-cy)**2)
        visible = QRectF(self.rect())
        drawn = False
        pending_count = sum(key[0] == self.basemap for key in self.pending)
        for x, y in candidates:
            if not 0 <= y < count:
                continue
            key = (self.basemap, zoom, x % count, y)
            west = (x % count) / count * 360 - 180
            east = (x % count + 1) / count * 360 - 180
            north = degrees(atan(sinh(pi * (1 - 2*y/count))))
            south = degrees(atan(sinh(pi * (1 - 2*(y+1)/count))))
            top_left = self.xy(Point(north, west))
            bottom_right = self.xy(Point(south, east))
            rect = QRectF(top_left, bottom_right).normalized()
            rect.translate((x // count) * 360 * 111_320 *
                           cos(radians(self.center.lat)) * self.scale, 0)
            if not rect.intersects(visible):
                continue
            if key in self.tiles:
                painter.drawPixmap(rect, self.tiles[key], QRectF(0, 0, 256, 256))
                drawn = True
            elif (self.basemap not in self.blocked_providers and key not in self.failed_tiles and
                  key not in self.pending and pending_count < 6):
                self.request_tile(key)
                pending_count += 1
        return drawn

    def request_tile(self, key):
        basemap, zoom, x, y = key
        request = QNetworkRequest(QUrl(TILE_URLS[basemap].format(z=zoom, x=x, y=y)))
        request.setRawHeader(b'User-Agent', b'MavPlanner/0.1 (+https://github.com/Rishiey-txt/MavPlanner)')
        request.setAttribute(QNetworkRequest.FollowRedirectsAttribute, True)
        reply = self.network.get(request)
        self.pending.add(key)
        deadline = QTimer(reply)
        deadline.setSingleShot(True)
        deadline.timeout.connect(reply.abort)
        self.tile_requests[reply] = (key, deadline)
        deadline.start(8_000)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor('#e5ebeb'))
        drawn = self.draw_tiles(painter)
        if not drawn:
            painter.setPen(QPen(QColor('#cbd5d5'), 1))
            grid = max(40, int(100*self.scale))
            for x in range(self.width()//grid+1):
                painter.drawLine(x*grid, 0, x*grid, self.height())
            for y in range(self.height()//grid+1):
                painter.drawLine(0, y*grid, self.width(), y*grid)
        painter.setPen(QColor('#587070'))
        painter.setFont(QFont('Sans', 10))
        tile_error = self.tile_errors.get(self.basemap)
        if not drawn and tile_error:
            painter.drawText(QRectF(18, 14, self.width()-36, 58), Qt.TextWordWrap,
                             f'Map unavailable: {tile_error}. Retrying automatically.')
        elif not drawn:
            painter.drawText(18, 28, 'Loading map imagery · mission and aircraft remain visible')
        if self.basemap == 'Street':
            painter.drawText(18, self.height()-14, '© OpenStreetMap contributors')

        def polyline(points, color, width=2, closed=False):
            if len(points) < 2:
                return
            painter.setPen(QPen(QColor(color), width))
            series = [self.xy(pt) for pt in points]
            if closed and len(series) > 2:
                series.append(series[0])
            painter.drawPolyline(QPolygonF(series))

        polyline(self.boundary, '#cf8550', 2, True)
        for hole in self.holes:
            polyline(hole, '#cf8550', 2, True)
        if self.view_mode == 'plan':
            polyline(self.points, '#21788a', 2)
            shown = self.points
        else:
            polyline(self.mission_points, '#1850a0', 2)
            polyline(self.track, '#2d9b7e', 3)
            shown = self.mission_points
        for index, point in enumerate(shown):
            p = self.xy(point)
            active = (self.view_mode == 'fly' and index < len(self.mission_point_sequences)
                      and self.mission_point_sequences[index] == self.sequence)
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
            stale = time.monotonic()-self.last_fix > 6
            painter.setBrush(QColor('#8c949b' if stale else '#dc4e3e'))
            painter.setPen(QPen(QColor('white'), 2))
            painter.drawPolygon(QPolygonF([QPointF(0,-17),QPointF(11,12),QPointF(0,7),QPointF(-11,12)]))
            painter.restore()
        for number, point, status in self.targets:
            p = self.xy(point)
            painter.setPen(QPen(QColor('white'), 2))
            painter.setBrush(QColor('#2d9b7e' if status == 'Reached' else '#f5a447' if status == 'Hovering' else '#c0392b'))
            painter.drawEllipse(p, 12, 12)
            painter.setPen(QColor('white'))
            painter.drawText(QRectF(p.x()-12, p.y()-11, 24, 22), Qt.AlignCenter, str(number))
        for name, point, heading, colour in self.fleet:
            p = self.xy(point)
            painter.save()
            painter.translate(p)
            painter.rotate(heading or 0)
            painter.setBrush(QColor(colour))
            painter.setPen(QPen(QColor('white'), 2))
            painter.drawPolygon(QPolygonF([QPointF(0,-15),QPointF(10,11),QPointF(0,6),QPointF(-10,11)]))
            painter.restore()
            painter.setPen(QColor('#203848'))
            painter.drawText(QPointF(p.x()+14, p.y()+4), name)
