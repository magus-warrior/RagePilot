"""NetworkManager profile serialization test. No radio required, temporary bus only."""

import secrets
import unittest

from setup.nm import DBUS_OPTIONS, NM, PATH, PROFILE, SERVICE, dbus, profile
from setup.settings import checked

from .network_lab import LAB, Lab


@unittest.skipUnless(LAB, 'Needs isolated namespace')
class Wifi(unittest.TestCase):
    def test_profile(self):
        m = Lab()
        password = secrets.token_hex(14)
        body = checked(
            dict(
                kind='wifi',
                ssid='Pi lab “π” & test',
                security='wpa-psk',
                hidden=True,
                password=password,
                priority=7,
                remember=True,
            )
        )
        config = profile(body, 'wlan-test')
        service = m.interface(PATH + '/Settings', SERVICE + '.Settings')
        path, _ = service.AddConnection2(
            config,
            dbus.UInt32(2),
            dbus.Dictionary({}, signature='sv'),
            signature='a{sa{sv}}ua{sv}',
            **DBUS_OPTIONS,
        )
        entry = m.interface(path, PROFILE)
        settings = entry.GetSettings(**DBUS_OPTIONS)
        section = '802-11-wireless-security'
        self.assertNotIn('psk', settings[section])
        self.assertEqual(bytes(settings['802-11-wireless']['ssid']).decode(), body['ssid'])
        settings['connection']['autoconnect'] = dbus.Boolean(True)
        flags = NM.SettingsUpdate2Flags.TO_DISK | NM.SettingsUpdate2Flags.NO_REAPPLY
        entry.Update2(
            settings,
            dbus.UInt32(int(flags)),
            dbus.Dictionary({}, signature='sv'),
            signature='a{sa{sv}}ua{sv}',
            **DBUS_OPTIONS,
        )
        del settings
        service.ReloadConnections(**DBUS_OPTIONS)
        stored = entry.GetSecrets(section, signature='s', **DBUS_OPTIONS)
        self.assertTrue(stored.get(section, {}).get('psk') == password, 'Test credential was lost on save')
        entry.Delete(**DBUS_OPTIONS)


if __name__ == '__main__':
    unittest.main(verbosity=2)
