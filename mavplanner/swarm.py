"""Slave-drone dispatch for a multi-drone survey.

Pure logic with no ROS or Qt imports, so it can be unit tested. A ``Slave`` drives one aircraft
through its node (mode, arm, push, goto, get_param, set_param) and never waits on or checks the
slave's GPS topic: if position telemetry is missing it falls back to timing.

Flow for one slave:
  first location   AUTO mission (takeoff, then fly to the point and loiter there)
  next locations   GUIDED setpoints at the same altitude
  hover            ``Settings.hover`` seconds at each point; a trigger that arrives during the
                   hover cuts it short and sends the slave to the new point
  finish           RTL at the current altitude once a hover ends with nothing queued, or the
                   slave's location quota is used up
"""
import time
from dataclasses import dataclass
from datetime import datetime

from .mission import ABOVE_HOME, ABOVE_TERRAIN, GLOBAL, TAKEOFF, WAYPOINT, Item, Point, distance

LOITER_UNLIM = 17
ARRIVAL_RADIUS = 3.0       # m, used only when slave position telemetry is fresh
FIRST_LEG_TIMEOUT = 45.0   # s, takeoff plus first leg when no position telemetry is available
CRUISE_SPEED = 2.0         # m/s, used to time a leg when no position telemetry is available
LEG_MARGIN = 8.0           # s

IDLE, LAUNCHING, EN_ROUTE, HOVERING, RETURNING = 'Idle', 'Launching', 'En route', 'Hovering', 'Returning'


@dataclass
class Settings:
    hover: float = 10.0
    altitude: float = 3.0
    speed: float = 5.0
    terrain: bool = False


@dataclass
class Trigger:
    id: int
    point: Point
    source: str
    stamp: str
    slave: object = None
    status: str = 'Waiting for a slave'


def _ignore(*_):
    pass


class Slave:
    def __init__(self, name, node, quota, settings, say=print, clock=time.monotonic,
                 altitude=None, speed=None):
        self.name = name
        self.node = node
        self.quota = quota
        self.settings = settings
        self.altitude = altitude
        self.speed = speed
        self.say = say
        self.clock = clock
        self.snapshot = {}
        self._launch_id = 0
        self.reset()

    @property
    def target_altitude(self):
        return self.settings.altitude if self.altitude is None else self.altitude

    @property
    def target_speed(self):
        return self.settings.speed if self.speed is None else self.speed

    def reset(self):
        # Release any unfinished triggers on manual reset so they aren't stranded.
        if getattr(self, 'current', None) is not None and self.current.status != 'Reached':
            self.current.slave = None
            self.current.status = 'Waiting for a slave'
        for pending in getattr(self, 'queue', ()):
            pending.slave = None
            pending.status = 'Waiting for a slave'
        self._launch_id = getattr(self, '_launch_id', 0) + 1
        getattr(self.node, 'cancel_requests', _ignore)(
            {'mission/push', 'cmd/arming', 'set_mode', 'param/set', 'param/get_parameters'})
        self.state = IDLE
        self.queue = []
        self.assigned = 0
        self.reached = 0
        self.current = None
        self.previous = None
        self.phase = None
        self.phase_at = 0.0
        self.guided = False
        self.interrupt = False
        self.hover_until = 0.0
        self.deadline = 0.0
        self.seen_armed = False
        self.params_done = False
        self.uploaded = False
        self.rtl_resent = False
        self.return_sent_at = 0.0
        self.return_mode = 'RTL'
        self._terrain_logged = False
        self._arm_rejected = False
        self._arm_attempts = 0
        self._last_arm_at = 0.0

    # ---- dispatch ----
    def accepts(self):
        if self.assigned >= self.quota:
            return False
        if self.state == IDLE:
            return bool(self.snapshot.get('connected'))   # link state only, never GPS
        return self.state in (LAUNCHING, EN_ROUTE, HOVERING)

    def add(self, trigger):
        trigger.slave = self
        trigger.status = 'Queued'
        self.queue.append(trigger)
        self.assigned += 1
        if self.state == HOVERING:
            self.interrupt = True
        if self.state == IDLE:
            self._launch()

    # ---- launch: AUTO takeoff and first leg ----
    def _launch(self):
        now = self.clock()
        self._launch_id += 1
        self.state = LAUNCHING
        self.current = self.queue.pop(0)
        self.current.status = 'Launching'
        self.seen_armed = False
        self.params_done = False
        self.uploaded = False
        self._terrain_logged = False
        self._arm_rejected = False
        self._arm_attempts = 0
        self._last_arm_at = 0.0
        self.say(f'{self.name}: launching to location {self.current.id}')
        self._prepare()
        self._phase('params', now)

    def _prepare(self):
        s = self.settings
        # RTL at the current altitude (no climb). Both old (cm) and new (m) parameter names are
        # written; the one this firmware does not have simply fails and is ignored.
        if s.terrain:
            self.node.set_param('RTL_ALT_TYPE', 1, True, _ignore)
            self.node.set_param('RTL_ALT_M', self.target_altitude, False, _ignore)
            self.node.set_param('RTL_ALT', self.target_altitude * 100, False, _ignore)
        else:
            self.node.set_param('RTL_ALT_TYPE', 0, True, _ignore)
            self.node.set_param('RTL_ALT_M', 0.0, False, _ignore)
            self.node.set_param('RTL_ALT', 0.0, False, _ignore)
        self.node.set_param('RTL_CLIMB_MIN_M', 0.0, False, _ignore)
        self.node.set_param('RTL_CLIMB_MIN', 0.0, False, _ignore)
        self.apply_speed()

        launch_id = self._launch_id

        def option_read(result, error):
            if launch_id != self._launch_id or self.state != LAUNCHING:
                return
            try:
                value = int(result.values[0].integer_value)
                if not value & 2:                      # bit 1: takeoff without raising throttle
                    self.node.set_param(
                        'AUTO_OPTIONS', value | 2, True,
                        lambda *_: setattr(self, 'params_done', True)
                        if launch_id == self._launch_id else None)
                    return
            except Exception:
                pass
            self.params_done = True

        self.node.get_param('AUTO_OPTIONS', option_read)

    def items(self):
        s = self.settings
        target = self.current.point
        home = self.snapshot.get('home') or target
        frame = ABOVE_TERRAIN if s.terrain else ABOVE_HOME
        alt = self.target_altitude
        return [Item(WAYPOINT, GLOBAL, home, 0.0),                         # home placeholder
                Item(TAKEOFF, ABOVE_HOME, Point(0.0, 0.0), alt),
                Item(LOITER_UNLIM, frame, target, alt)]

    def apply_speed(self):
        speed = float(self.target_speed)
        self.node.set_param('WP_SPD', speed, False, _ignore)
        self.node.set_param('WPNAV_SPEED', speed * 100.0, False, _ignore)

    def _phase(self, name, now):
        self.phase = name
        self.phase_at = now

    def _launch_step(self, now):
        dt = now - self.phase_at
        if self.phase == 'params' and (self.params_done or dt > 3):
            launch_id = self._launch_id

            def uploaded(result=None, error=None):
                if launch_id != self._launch_id or self.state != LAUNCHING:
                    return
                if error:
                    self.say(f'{self.name}: mission upload error: {error}')
                self.uploaded = True
            self.node.push(self.items(), uploaded)
            self._phase('upload', now)
        elif self.phase == 'upload' and (self.uploaded or dt > 8):
            if (self.settings.terrain and 'terrain_pending' in self.snapshot and
                    self.snapshot.get('terrain_pending') != 0):
                self._terrain_logged = False
                self._phase('terrain', now)
                return
            self.node.mode('LOITER', lambda _r=None, e=None:
                           self.say(f'{self.name}: LOITER error: {e}') if e else None)
            self._phase('loiter', now)
        elif self.phase == 'terrain':
            pending = self.snapshot.get('terrain_pending')
            if pending == 0:
                self.node.mode('LOITER', lambda _r=None, e=None:
                               self.say(f'{self.name}: LOITER error: {e}') if e else None)
                self._phase('loiter', now)
            elif dt > 25:
                self.say(f'{self.name}: terrain data not ready; cannot takeoff above terrain')
                self.reset()
            elif not self._terrain_logged and dt >= 1.5:
                self._terrain_logged = True
                detail = 'waiting for FC terrain report' if pending is None else f'{pending} blocks pending'
                self.say(f'{self.name}: waiting for terrain data ({detail})')
        elif self.phase == 'loiter' and dt >= 1.0:
            self._start_arm(now)
        elif self.phase == 'arm':
            if 'armed' in self.snapshot:
                if self.snapshot.get('armed'):
                    self.node.mode('AUTO', lambda _r=None, e=None:
                                   self.say(f'{self.name}: AUTO error: {e}') if e else None)
                    self._phase('auto', now)
                    self._begin_leg(self.current, guided=False)
                elif dt >= 15:
                    reason = self.snapshot.get('message') or 'check pre-arm status'
                    self.say(f'{self.name}: arming failed ({reason})')
                    self.reset()
                elif (self._arm_rejected or now - self._last_arm_at >= 2.5) and self._arm_attempts < 6:
                    self._send_arm(now)
            elif dt >= 1.5:
                self.node.mode('AUTO', lambda _r=None, e=None:
                               self.say(f'{self.name}: AUTO error: {e}') if e else None)
                self._phase('auto', now)
                self._begin_leg(self.current, guided=False)

    def _start_arm(self, now):
        self._arm_attempts = 0
        self._arm_rejected = False
        self._send_arm(now)
        self._phase('arm', now)

    def _send_arm(self, now):
        launch_id = self._launch_id
        self._arm_attempts += 1
        self._arm_rejected = False
        self._last_arm_at = now

        def arm_result(result=None, error=None):
            if launch_id != self._launch_id or self.state != LAUNCHING:
                return
            if error:
                self._arm_rejected = True
                self.say(f'{self.name}: arm error: {error}')
            elif result is not None and not getattr(result, 'success', True):
                self._arm_rejected = True

        self.node.arm(True, arm_result)

    # ---- legs ----
    def _begin_leg(self, trigger, guided):
        now = self.clock()
        self.state = EN_ROUTE
        self.guided = guided
        self.current = trigger
        trigger.status = 'En route'
        if guided:
            self.node.mode('GUIDED', _ignore)
        previous = self.previous
        cruise_speed = max(0.1, float(self.target_speed))
        self.deadline = now + (FIRST_LEG_TIMEOUT if previous is None else
                               distance(previous, trigger.point) / cruise_speed + LEG_MARGIN)
        self.say(f'{self.name}: heading to location {trigger.id}')
        if guided:
            self._stream()

    def _stream(self):
        point = self.current.point
        self.node.goto(point.lat, point.lon, self.target_altitude, self.settings.terrain)

    def _fresh_position(self, now):
        position = self.snapshot.get('position')
        if position is not None and now - self.snapshot.get('last_fix', 0) <= 6:
            return position
        return None

    def _leg_step(self, now):
        if self.guided:
            self._stream()
        position = self._fresh_position(now)
        if position is not None:
            height = self.snapshot.get('altitude')
            high_enough = self.guided or height is None or height >= 0.5 * self.target_altitude
            arrived = distance(position, self.current.point) <= ARRIVAL_RADIUS and high_enough
        else:
            arrived = now >= self.deadline      # no usable position telemetry: rely on timing
        if arrived:
            self.state = HOVERING
            self.interrupt = False
            self.hover_until = now + self.settings.hover
            self.current.status = 'Hovering'
            self.say(f'{self.name}: hovering at location {self.current.id} for {self.settings.hover:.0f} s')

    # ---- hover ----
    def _hover_step(self, now):
        if self.guided:
            self._stream()
        if self.queue and (self.interrupt or now >= self.hover_until):
            if self.interrupt and now < self.hover_until:
                self.say(f'{self.name}: new location received, leaving hover early')
            self._finish_current()
            self._begin_leg(self.queue.pop(0), guided=True)
        elif now >= self.hover_until:
            self._finish_current()
            self._return(now)

    def _finish_current(self):
        self.current.status = 'Reached'
        self.reached += 1
        self.previous = self.current.point

    def on_manual_mode(self, mode):
        """Hand control to a manual mode command and release unfinished triggers."""
        self._launch_id += 1
        getattr(self.node, 'cancel_requests', _ignore)(
            {'mission/push', 'cmd/arming', 'set_mode', 'param/set', 'param/get_parameters'})
        if self.current is not None and self.current.status != 'Reached':
            self.current.slave = None
            self.current.status = 'Waiting for a slave'
        for pending in self.queue:
            pending.slave = None
            pending.status = 'Waiting for a slave'
        self.queue = []
        self.current = None
        self.phase = None
        self.guided = False
        self.interrupt = False
        self.params_done = False
        self.uploaded = False
        self.hover_until = 0.0
        self.deadline = 0.0
        if mode in ('RTL', 'LAND') and (self.seen_armed or self.snapshot.get('armed')):
            self.state = RETURNING
            self.return_mode = mode
            self.return_sent_at = self.clock()
            self.rtl_resent = False
        elif self.state != IDLE:
            self.state = IDLE

    # ---- return ----
    def _return(self, now):
        self.state = RETURNING
        self.return_mode = 'RTL'
        self.node.mode('RTL', _ignore)
        self.return_sent_at = now
        self.rtl_resent = False
        self.say(f'{self.name}: RTL after {self.reached} location(s)')

    def _return_step(self, now):
        if not self.rtl_resent and now - self.return_sent_at > 2.0:
            self.rtl_resent = True
            self.node.mode(self.return_mode, _ignore)
        if self.seen_armed and not self.snapshot.get('armed'):
            self.say(f'{self.name}: landed, ready for another sortie')
            self.reset()

    def tick(self):
        now = self.clock()
        if self.snapshot.get('armed'):
            self.seen_armed = True
        if self.state in (EN_ROUTE, HOVERING) and self.snapshot.get('mode') in ('RTL', 'LAND'):
            self.on_manual_mode(self.snapshot['mode'])
            return
        if self.state == LAUNCHING:
            self._launch_step(now)
        elif self.state == EN_ROUTE:
            self._leg_step(now)
        elif self.state == HOVERING:
            self._hover_step(now)
        elif self.state == RETURNING:
            self._return_step(now)


class Swarm:
    """Triggered-location list plus assignment of each location to a slave."""

    def __init__(self, settings, say=print):
        self.settings = settings
        self.say = say
        self.slaves = []
        self.triggers = []
        self.next_id = 1

    def trigger(self, point, source):
        trigger = Trigger(self.next_id, point, source, datetime.now().strftime('%H:%M:%S'))
        self.next_id += 1
        self.triggers.append(trigger)
        self.say(f'Location {trigger.id} triggered ({point.lat:.6f}, {point.lon:.6f}) from {source}')
        self.dispatch()
        return trigger

    def dispatch(self):
        for trigger in self.triggers:
            if trigger.slave is not None or trigger.status != 'Waiting for a slave':
                continue
            for slave in self.slaves:
                if slave.accepts():
                    slave.add(trigger)
                    self.say(f'Location {trigger.id} assigned to {slave.name}')
                    break

    def tick(self):
        for slave in self.slaves:
            slave.tick()
        self.dispatch()
