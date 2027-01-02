"""This file must be run via tools/network_lab. Never select host devices."""

import os
import time
import unittest
from pathlib import Path

from setup.nm import NM, Manager, addresses

LAB = (
    os.environ.get('DBUS_SYSTEM_BUS_ADDRESS') == 'unix:path=/run/lab-bus'
    and not Path('/run/dbus/system_bus_socket').exists()
)
MANUAL = {'kind': 'ethernet', 'mode': 'manual', 'ip': '192.168.99.22', 'prefix': 24, 'gateway': '', 'dns': []}


class Lab(Manager):
    def select(self, client, kind):
        if (
            not LAB
            or kind != 'ethernet'
            or not {d.get_iface() for d in client.get_devices()} <= {'test0', 'peer0', 'lo'}
        ):
            raise RuntimeError('Isolated lab only')
        return client.get_device_by_iface('test0')

    def backup(self, client, kind):
        return LAB


@unittest.skipUnless(LAB, 'Needs disposable network namespace')
class Checkpoint(unittest.TestCase):
    def setUp(self):
        self.m = Lab()
        self.wait_ip('192.168.99.2')

    def wait_ip(self, ip):
        for _ in range(100):
            c = self.m.client()
            dev = self.m.select(c, 'ethernet')
            if dev.get_state() == NM.DeviceState.ACTIVATED and ip in [str(a.ip) for a in addresses(dev)]:
                return
            time.sleep(0.08)
        self.fail('Address did not become active')

    def change(self, seconds=60):
        trial = self.m.prepare(MANUAL)
        trial['checkpoint'] = self.m.checkpoint(trial, seconds)
        self.m.activate(trial, MANUAL)
        self.wait_ip(MANUAL['ip'])
        self.assertTrue(self.m.inspect(trial)['ready'])
        return trial

    def test_a_revert(self):
        trial = self.change()
        self.m.rollback(trial)
        self.wait_ip('192.168.99.2')
        self.assertFalse(
            any(NM.Object.get_path(c) == trial['profile'] for c in self.m.client().get_connections())
        )

    def test_b_crash(self):
        trial = self.change(6)
        self.m.bus.close()
        del self.m
        self.m = Lab()
        self.wait_ip('192.168.99.2')
        self.assertFalse(
            any(NM.Object.get_path(c) == trial['profile'] for c in self.m.client().get_connections())
        )

    def test_c_confirm(self):
        trial = self.change()
        self.m.confirm(trial)
        self.wait_ip(MANUAL['ip'])
        c = self.m.client()
        profile = self.m.select(c, 'ethernet').get_active_connection().get_connection()
        self.assertFalse(profile.get_unsaved())
        self.assertTrue(profile.get_setting_connection().get_autoconnect())
        self.assertEqual(len(c.get_checkpoints()), 0)
        self.assertTrue(any(p.get_id() == 'good' for p in c.get_connections()))


if __name__ == '__main__':
    unittest.main(verbosity=2, failfast=True)
