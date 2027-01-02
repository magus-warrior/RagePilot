import unittest
from ipaddress import IPv4Network
from unittest.mock import MagicMock

from setup.links import NM, role
from setup.nm import profile
from setup.settings import Invalid, checked
from setup.trials import Trials

MANUAL = dict(
    kind='ethernet', mode='manual', ip='192.168.99.42', prefix=24, gateway='192.168.99.1', dns=['1.1.1.1']
)
WIFI = dict(
    kind='wifi',
    ssid='Road ’ & 日本語',
    security='wpa-psk',
    password='non-secret-fixture',
    hidden=True,
    remember=True,
    priority=8,
)


class Validation(unittest.TestCase):
    def test_wired(self):
        self.assertEqual(checked(MANUAL), MANUAL)
        self.assertEqual(checked({'kind': 'ethernet', 'mode': 'auto'})['mode'], 'auto')
        for changes in [
            dict(ip='10.77.5.1'),
            dict(ip='10.77.4.1', prefix=16, gateway=''),
            dict(ip='192.168.99.0'),
            dict(ip='192.168.99.255'),
            dict(ip='224.0.0.1'),
            dict(prefix=0),
            dict(prefix=True),
            dict(prefix='24'),
            dict(iface='enu1'),
            dict(dns=['1.1.1.1'] * 2),
            dict(dns=['10.77.5.1']),
            dict(dns=['0.0.0.0']),
            dict(gateway='192.168.100.1'),
            dict(gateway=MANUAL['ip']),
            dict(gateway=None),
            dict(ip=123),
            dict(kind='usb'),
            dict(command='invalid'),
        ]:
            with self.subTest(fields=list(changes)), self.assertRaises(Invalid):
                checked({**MANUAL, **changes})
        with self.assertRaises(Invalid):
            checked(MANUAL, [IPv4Network('192.168.0.0/16')])

    def test_wireless(self):
        self.assertEqual(checked(WIFI), WIFI)
        data = profile(checked(WIFI), 'wlan-test')
        self.assertFalse(data['connection']['autoconnect'])
        self.assertEqual(bytes(data['802-11-wireless']['ssid']), WIFI['ssid'].encode())
        for changes in [
            dict(ssid=''),
            dict(ssid='人' * 11),
            dict(ssid='a\n'),
            dict(password='short'),
            dict(password='xx\0illegal'),
            dict(security='open'),
            dict(hidden='false'),
            dict(remember=1),
            dict(priority=False),
            dict(priority=1000),
            dict(device='enu1'),
        ]:
            with self.assertRaises(Invalid):
                checked({**WIFI, **changes})

    def test_renamed_usb_and_reserved_route(self):
        d = MagicMock()
        d.get_iface.return_value = 'end1'
        d.get_driver.return_value = 'cdc_ncm'
        self.assertEqual(role(d), 'usb')
        d.get_driver.return_value = 'rk_gmac-dwmac'
        d.get_device_type.return_value = NM.DeviceType.ETHERNET
        d.get_path.return_value = 'platform-fe1c0000.ethernet'
        d.get_managed.return_value = True
        cfg = d.get_ip4_config.return_value
        route = MagicMock()
        route.get_prefix.return_value = 30
        route.get_dest.return_value = '10.77.5.0'
        cfg.get_routes.return_value = [route]
        self.assertIsNone(role(d))
        cfg.get_routes.return_value = []
        self.assertEqual(role(d), 'ethernet')
        d.get_path.return_value = 'platform-usb'
        self.assertIsNone(role(d))


class Transactions(unittest.TestCase):
    def setUp(self):
        self.m = MagicMock()
        self.m.prepare.return_value = {'kind': 'ethernet', 'manual': MANUAL['ip']}
        self.m.inspect.return_value = {'ready': True, 'addresses': [MANUAL['ip']]}
        self.now = 12
        self.t = Trials(self.m, lambda: self.now)
        self.owner = '0' * 64

    def test_failed_activation_reverts(self):
        self.m.activate.side_effect = Invalid('Test failure')
        with self.assertRaises(Invalid):
            self.t.start(self.owner, MANUAL)
        self.m.rollback.assert_called_once()
        self.assertIsNone(self.t.pending)

    def test_too_late(self):
        status = self.t.start(self.owner, MANUAL)
        self.assertEqual(status['seconds'], 60)
        self.assertEqual(self.m.checkpoint.call_args.args[1], 60)
        self.now += 58
        with self.assertRaises(Invalid):
            self.t.dispatch(
                dict(op='confirm', owner=self.owner, address=MANUAL['ip'], body={'id': status['id']})
            )
        self.m.rollback.assert_called_once()
        self.m.confirm.assert_not_called()

    def test_failed_verification(self):
        self.t.start(self.owner, MANUAL)
        self.m.inspect.side_effect = Invalid('Device unavailable.')
        with self.assertRaises(Invalid):
            self.t.dispatch(dict(op='pending', owner=self.owner, address=MANUAL['ip'], body={}))
        self.m.rollback.assert_called_once()
