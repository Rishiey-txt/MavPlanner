import unittest

from mavplanner.mission import Point
from mavplanner.swarm import (EN_ROUTE, HOVERING, IDLE, LAUNCHING, RETURNING, Settings, Slave, Swarm)


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class Values:
    def __init__(self, value):
        self.values = [type('V', (), {'integer_value': value})()]


class FakeNode:
    """Records commands; every service call completes immediately."""
    def __init__(self):
        self.calls = []

    def set_param(self, name, value, integer, cb):
        self.calls.append(('param', name, value))
        cb(None, 'unknown parameter' if name.endswith('_M') else None)

    def get_param(self, name, cb):
        self.calls.append(('get', name))
        cb(Values(0), None)

    def push(self, items, cb):
        self.calls.append(('push', [i.command for i in items]))
        cb(None, None)

    def mode(self, name, cb):
        self.calls.append(('mode', name))
        cb(None, None)

    def arm(self, value, cb):
        self.calls.append(('arm', value))
        cb(None, None)

    def goto(self, lat, lon, altitude, terrain=False):
        self.calls.append(('goto', round(lat, 6), round(lon, 6), altitude, terrain))

    def names(self, kind):
        return [c[1] for c in self.calls if c[0] == kind]


def make(quotas=(2,), hover=10.0):
    clock = Clock()
    settings = Settings(hover=hover, altitude=3.0)
    swarm = Swarm(settings, say=lambda *_: None)
    nodes = []
    for i, quota in enumerate(quotas, 1):
        node = FakeNode()
        slave = Slave(f'S{i}', node, quota, settings, say=lambda *_: None, clock=clock)
        slave.snapshot = {'connected': True}     # no position telemetry at all
        swarm.slaves.append(slave)
        nodes.append(node)
    return clock, swarm, nodes


def run(clock, swarm, seconds, step=0.5):
    end = clock.t + seconds
    while clock.t < end:
        clock.t += step
        swarm.tick()


def until(clock, swarm, slave, state, limit=200):
    """Tick until the slave reaches a state, so tests do not depend on exact timings."""
    end = clock.t + limit
    while slave.state != state and clock.t < end:
        run(clock, swarm, 0.5)
    assert slave.state == state, (slave.state, state)


class SwarmTests(unittest.TestCase):
    def test_first_trigger_launches_in_auto_and_hovers_without_any_gps(self):
        clock, swarm, (node,) = make()
        trigger = swarm.trigger(Point(12.9592, 80.0539), 'Master')
        slave = swarm.slaves[0]
        self.assertEqual(slave.state, LAUNCHING)
        run(clock, swarm, 15)
        self.assertEqual(node.names('mode')[:2], ['LOITER', 'AUTO'])
        self.assertIn(('arm', True), node.calls)
        self.assertEqual(node.names('push')[0], [16, 22, 17])
        self.assertEqual(slave.state, EN_ROUTE)
        until(clock, swarm, slave, HOVERING)      # first-leg timeout, then hover
        self.assertEqual(trigger.status, 'Hovering')
        self.assertTrue(any(c == ('param', 'AUTO_OPTIONS', 2) for c in node.calls))

    def test_trigger_during_hover_cuts_hover_and_goes_in_guided(self):
        clock, swarm, (node,) = make()
        swarm.trigger(Point(12.9592, 80.0539), 'Master')
        slave = swarm.slaves[0]
        until(clock, swarm, slave, HOVERING)
        second = swarm.trigger(Point(12.9600, 80.0545), 'Master')
        self.assertIs(second.slave, slave)
        run(clock, swarm, 1)
        self.assertEqual(slave.state, EN_ROUTE)
        self.assertEqual(node.names('mode')[-1], 'GUIDED')
        self.assertIn(('goto', 12.96, 80.0545, 3.0, False), node.calls)
        self.assertEqual(slave.queue, [])

    def test_hover_lasts_the_set_time_then_rtl(self):
        clock, swarm, (node,) = make(hover=10.0)
        trigger = swarm.trigger(Point(12.9592, 80.0539), 'Master')
        slave = swarm.slaves[0]
        until(clock, swarm, slave, HOVERING)
        run(clock, swarm, 9)
        self.assertEqual(slave.state, HOVERING)
        run(clock, swarm, 3)
        self.assertEqual(slave.state, RETURNING)
        self.assertEqual(node.names('mode')[-1], 'RTL')
        self.assertEqual(trigger.status, 'Reached')

    def test_quota_sends_extra_locations_to_the_next_slave(self):
        clock, swarm, (n1, n2) = make(quotas=(1, 1))
        first = swarm.trigger(Point(12.9592, 80.0539), 'Master')
        until(clock, swarm, swarm.slaves[0], HOVERING)
        second = swarm.trigger(Point(12.9600, 80.0545), 'Master')
        self.assertIs(first.slave, swarm.slaves[0])
        self.assertIs(second.slave, swarm.slaves[1])
        self.assertEqual(swarm.slaves[1].state, LAUNCHING)
        run(clock, swarm, 15)
        self.assertEqual(n2.names('mode')[:2], ['LOITER', 'AUTO'])

    def test_trigger_waits_when_no_slave_is_connected_then_is_assigned(self):
        clock, swarm, (node,) = make()
        slave = swarm.slaves[0]
        slave.snapshot = {'connected': False}
        trigger = swarm.trigger(Point(12.9592, 80.0539), 'Master')
        self.assertEqual(trigger.status, 'Waiting for a slave')
        self.assertEqual(slave.state, IDLE)
        slave.snapshot = {'connected': True}
        swarm.tick()
        self.assertIs(trigger.slave, slave)

    def test_queued_during_transit_still_gets_a_full_hover_first(self):
        clock, swarm, (node,) = make(quotas=(3,))
        swarm.trigger(Point(12.9592, 80.0539), 'Master')
        run(clock, swarm, 20)
        second = swarm.trigger(Point(12.9600, 80.0545), 'Master')   # slave still en route
        slave = swarm.slaves[0]
        self.assertEqual(slave.state, EN_ROUTE)
        until(clock, swarm, slave, HOVERING)
        self.assertEqual(second.status, 'Queued')
        run(clock, swarm, 11)
        self.assertEqual(slave.state, EN_ROUTE)
        self.assertEqual(second.status, 'En route')

    def test_landing_resets_the_slave_for_another_sortie(self):
        clock, swarm, (node,) = make()
        swarm.trigger(Point(12.9592, 80.0539), 'Master')
        slave = swarm.slaves[0]
        until(clock, swarm, slave, RETURNING)
        slave.snapshot = {'connected': True, 'armed': True}
        run(clock, swarm, 1)
        slave.snapshot = {'connected': True, 'armed': False}
        clock.t += 0.5
        slave.tick()
        self.assertEqual(slave.state, IDLE)
        self.assertEqual(slave.assigned, 0)

    def test_manual_reset_releases_unfinished_triggers(self):
        clock, swarm, (node,) = make(quotas=(2,))
        first = swarm.trigger(Point(12.9592, 80.0539), 'Master')
        second = swarm.trigger(Point(12.9600, 80.0545), 'Master')
        slave = swarm.slaves[0]
        slave.reset()
        self.assertIsNone(first.slave)
        self.assertEqual(first.status, 'Waiting for a slave')
        self.assertIsNone(second.slave)
        self.assertEqual(second.status, 'Waiting for a slave')
        self.assertEqual(slave.state, IDLE)

    def test_slave_items_use_home_when_available(self):
        clock, swarm, (node,) = make()
        slave = swarm.slaves[0]
        home = Point(12.9500, 80.0500)
        slave.snapshot = {'connected': True, 'home': home}
        target = Point(12.9592, 80.0539)
        swarm.trigger(target, 'Master')
        items = slave.items()
        self.assertEqual(items[0].point, home)
        self.assertEqual(items[2].point, target)

    def test_manual_land_releases_triggers_and_resets_after_disarm(self):
        clock, swarm, (node,) = make(quotas=(2,))
        first = swarm.trigger(Point(12.9592, 80.0539), 'Master')
        second = swarm.trigger(Point(12.9600, 80.0545), 'Master')
        slave = swarm.slaves[0]
        until(clock, swarm, slave, EN_ROUTE)
        slave.snapshot = {'connected': True, 'armed': True}
        swarm.tick()
        slave.on_manual_mode('LAND')
        self.assertEqual(slave.state, RETURNING)
        self.assertIsNone(first.slave)
        self.assertEqual(first.status, 'Waiting for a slave')
        self.assertIsNone(second.slave)
        self.assertEqual(second.status, 'Waiting for a slave')
        run(clock, swarm, 3)
        self.assertNotIn('RTL', node.names('mode'))
        self.assertEqual(node.names('mode')[-1], 'LAND')
        slave.snapshot = {'connected': True, 'armed': False}
        clock.t += 0.5
        slave.tick()
        self.assertEqual(slave.state, IDLE)

    def test_manual_loiter_stops_guided_streaming(self):
        clock, swarm, (node,) = make(quotas=(2,))
        swarm.trigger(Point(12.9592, 80.0539), 'Master')
        slave = swarm.slaves[0]
        until(clock, swarm, slave, HOVERING)
        swarm.trigger(Point(12.9600, 80.0545), 'Master')
        run(clock, swarm, 1)
        self.assertEqual(slave.state, EN_ROUTE)
        slave.on_manual_mode('LOITER')
        self.assertEqual(slave.state, IDLE)
        calls_before = len(node.calls)
        run(clock, swarm, 3)
        self.assertEqual(len(node.calls), calls_before)

    def test_slave_applies_configured_speed_and_altitude(self):
        clock, swarm, (node,) = make()
        swarm.settings.altitude = 12.5
        swarm.settings.speed = 7.5
        swarm.trigger(Point(12.9592, 80.0539), 'Master')
        slave = swarm.slaves[0]
        run(clock, swarm, 15)
        self.assertIn(('param', 'WP_SPD', 7.5), node.calls)
        self.assertIn(('param', 'WPNAV_SPEED', 750.0), node.calls)
        items = slave.items()
        self.assertEqual(items[1].height, 12.5)
        self.assertEqual(items[2].height, 12.5)

    def test_different_slaves_can_have_different_altitude_and_speed(self):
        clock, swarm, (n1, n2) = make(quotas=(1, 1))
        s1, s2 = swarm.slaves
        s1.altitude, s1.speed = 6.0, 3.0
        s2.altitude, s2.speed = 15.0, 9.0
        swarm.trigger(Point(12.9592, 80.0539), 'Master')
        until(clock, swarm, s1, HOVERING)
        swarm.trigger(Point(12.9600, 80.0545), 'Master')
        run(clock, swarm, 15)
        self.assertEqual(s1.items()[1].height, 6.0)
        self.assertEqual(s2.items()[1].height, 15.0)
        self.assertIn(('param', 'WP_SPD', 3.0), n1.calls)
        self.assertIn(('param', 'WP_SPD', 9.0), n2.calls)

    def test_rtl_mid_mission_stops_streams_and_second_launch_starts_clean(self):
        clock, swarm, (node,) = make(quotas=(3,))
        first = swarm.trigger(Point(12.9592, 80.0539), 'Master')
        slave = swarm.slaves[0]
        until(clock, swarm, slave, HOVERING)
        second = swarm.trigger(Point(12.9600, 80.0545), 'Master')
        run(clock, swarm, 1)
        self.assertEqual(slave.state, EN_ROUTE)
        self.assertTrue(slave.guided)
        # External RTL during guided leg stops goto streaming immediately.
        slave.snapshot = {'connected': True, 'armed': True, 'mode': 'RTL'}
        swarm.tick()
        self.assertEqual(slave.state, RETURNING)
        self.assertFalse(slave.guided)
        calls_during_rtl = len(node.calls)
        run(clock, swarm, 1)
        self.assertEqual([c for c in node.calls[calls_during_rtl:] if c[0] == 'goto'], [])
        # Mark released triggers cancelled before disarm, then launch a 2nd mission.
        for t in (first, second):
            if t.slave is None and t.status == 'Waiting for a slave':
                t.status = 'Cancelled'
        slave.snapshot = {'connected': True, 'armed': False, 'mode': 'RTL'}
        clock.t += 0.5
        swarm.tick()
        self.assertEqual(slave.state, IDLE)
        third = swarm.trigger(Point(12.9610, 80.0550), 'Master')
        self.assertIs(third.slave, slave)
        self.assertEqual(slave.state, LAUNCHING)
        self.assertFalse(slave.guided)

    def test_terrain_slave_waits_for_terrain_and_armed_before_auto(self):
        clock, swarm, (node,) = make(quotas=(1,))
        swarm.settings.terrain = True
        slave = swarm.slaves[0]
        slave.snapshot = {'connected': True, 'armed': False, 'terrain_pending': 4}
        swarm.trigger(Point(12.9592, 80.0539), 'Master')
        run(clock, swarm, 4)
        self.assertEqual(slave.state, LAUNCHING)
        self.assertEqual(slave.phase, 'terrain')
        self.assertEqual(node.names('arm'), [])
        slave.snapshot = {'connected': True, 'armed': False, 'terrain_pending': 0}
        run(clock, swarm, 2)
        self.assertIn(('arm', True), node.calls)
        self.assertEqual(slave.state, LAUNCHING)
        self.assertEqual(slave.phase, 'arm')
        slave.snapshot = {'connected': True, 'armed': True, 'terrain_pending': 0}
        clock.t += 0.5
        swarm.tick()
        self.assertEqual(slave.state, EN_ROUTE)
        self.assertEqual(node.names('mode')[-1], 'AUTO')


if __name__ == '__main__':
    unittest.main()
