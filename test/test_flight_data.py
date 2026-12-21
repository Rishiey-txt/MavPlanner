from types import SimpleNamespace

from mavplanner.flight_data import auto_serial_device, battery_needed, detected_serial_ports, terrain_altitude
def test_battery_estimate_requires_reliable_data():
    assert battery_needed(120, .6, None, None, []) is None
    assert battery_needed(120, .6, -18, 5, []) == 12
    assert round(battery_needed(120, .6, None, None, [(0, .8), (60, .7)])) == 20
    assert battery_needed(120, .6, None, None, [(0, .8), (10, .79)]) is None


def test_terrain_altitude_requires_fresh_report():
    assert terrain_altitude(3.2, 100, 102) == 3.2
    assert terrain_altitude(3.2, 100, 110) is None


def test_serial_auto_is_unambiguous_and_filters_internal_ports():
    ports = [SimpleNamespace(device='/dev/ttyS0', vid=None, description='n/a'),
             SimpleNamespace(device='/dev/ttyACM0', vid=1234, description='Flight Controller')]
    found = detected_serial_ports(ports)
    assert found == [('/dev/ttyACM0', '/dev/ttyACM0 — Flight Controller')]
    assert auto_serial_device(found) == '/dev/ttyACM0'
    assert auto_serial_device([]) is None
    assert auto_serial_device(found + [('/dev/ttyUSB0', 'USB radio')]) is None
