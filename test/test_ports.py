import os
import unittest
from unittest.mock import patch

from mavplanner.connection import SITL, launch_connection, sitl_port


class PortTests(unittest.TestCase):
    def test_added_drones_never_share_a_port_with_sim_vehicle_defaults(self):
        # sim_vehicle.py opens 14550 + 10*n and 14551 + 10*n for SITL instance n
        defaults = {base + 10 * n for n in range(0, 40) for base in (14550, 14551)}
        ports = [sitl_port(i) for i in range(2, 12)]
        self.assertEqual(len(set(ports)), len(ports))
        self.assertFalse(defaults & set(ports))

    def test_sitl_instances_get_distinct_sysid_tgt_system_and_udp_urls(self):
        calls = []

        def fake_popen(cmd, **kwargs):
            calls.append(cmd)
            return type('Proc', (), {'pid': 99999, 'poll': lambda self: 0})()

        base = {
            'selected': SITL,
            'namespace': 'ignored',
            'latitude': 13.05,
            'longitude': 80.25,
            'altitude': 0.0,
            'heading': 0.0,
        }
        owned1, owned2 = [], []
        with patch('mavplanner.connection.Path.is_file', return_value=True), \
                patch('mavplanner.connection.subprocess.Popen', side_effect=fake_popen):
            ns1, dir1 = launch_connection({**base, 'system': 1}, owned1, instance=1)
            ns2, dir2 = launch_connection({**base, 'system': 2}, owned2, instance=2)
        try:
            self.assertNotEqual(ns1, ns2)
            sitl1, mavros1, terrain1 = calls[0], calls[1], calls[2]
            sitl2, mavros2, terrain2 = calls[3], calls[4], calls[5]
            self.assertEqual(sitl1[sitl1.index('--sysid') + 1], '1')
            self.assertEqual(sitl2[sitl2.index('--sysid') + 1], '2')
            self.assertIn('tgt_system:=1', mavros1)
            self.assertIn('tgt_system:=2', mavros2)
            self.assertIn(f'fcu_url:=udp://:{sitl_port(1)}@', mavros1)
            self.assertIn(f'fcu_url:=udp://:{sitl_port(2)}@', mavros2)
            self.assertNotEqual(terrain1[terrain1.index('-r') + 1],
                                terrain2[terrain2.index('-r') + 1])
        finally:
            if dir1:
                dir1.cleanup()
            if dir2:
                dir2.cleanup()

    def test_added_sitl_rejects_port_collision_with_master_env(self):
        with patch.dict(os.environ, {'MAVPLANNER_SITL_MAVROS_PORT': str(sitl_port(2))}):
            with self.assertRaises(ValueError):
                launch_connection({
                    'selected': SITL, 'namespace': '', 'system': 2,
                    'latitude': 13.05, 'longitude': 80.25, 'altitude': 0.0, 'heading': 0.0,
                }, [], instance=2)


if __name__ == '__main__':
    unittest.main()
