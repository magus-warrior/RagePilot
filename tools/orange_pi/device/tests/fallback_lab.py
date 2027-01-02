"""Direct Ethernet recovery experiment. Runs only in the throwaway network lab."""

import json
import subprocess
import time
import unittest
from pathlib import Path

from setup.direct import keyfiles

from .network_lab import LAB, Lab


def output(*args):
    return subprocess.check_output(args, text=True, timeout=10).strip()


def state():
    data = json.loads(output('ip', '-j', '-4', 'address', 'show', 'dev', 'test0'))
    return [a['local'] for dev in data for a in dev['addr_info']]


@unittest.skipUnless(LAB, 'Disposable network namespace required')
class Direct(unittest.TestCase):
    def test_direct(self):
        m = Lab()
        c = m.client()
        m.select(c, 'ethernet')
        self.assertEqual(
            set(output('nmcli', '-g', 'DEVICE', 'device').splitlines()), {'test0', 'peer0', 'lo'}
        )
        start = time.monotonic()
        output('nmcli', 'device', 'set', 'peer0', 'managed', 'no')
        output('ip', 'addr', 'add', '192.168.77.1/24', 'dev', 'peer0')
        output('nmcli', 'con', 'mod', 'good', 'connection.autoconnect', 'no')
        # Substitute only the private veth identity. Use the real DHCP timeouts.
        for name, content in keyfiles():
            path = Path('/etc/NetworkManager/system-connections') / name
            content = content.replace('interface-name=end1', 'interface-name=test0')
            content = content.replace('driver=rk_gmac-dwmac;', 'driver=veth;')
            content = content.replace('path=platform-fe1c0000.ethernet;', '')
            path.write_text(content)
            path.chmod(0o600)
        output('nmcli', 'con', 'reload')
        output('nmcli', 'con', 'down', 'good')
        output('nmcli', 'dev', 'set', 'test0', 'autoconnect', 'yes')
        seen = set()
        for _ in range(140):
            selected = output('nmcli', '-g', 'GENERAL.CONNECTION', 'dev', 'show', 'test0')
            if selected not in seen:
                print('Profile', selected, 'at %.1fs' % (time.monotonic() - start), flush=True)
                seen.add(selected)
            if any(addr.startswith('169.254.') for addr in state()):
                break
            time.sleep(0.3)
        self.assertIn('Apex Vision DHCP', seen)
        self.assertIn('Apex Vision Direct', seen)
        self.assertGreaterEqual(time.monotonic() - start, 17)
        self.assertTrue(any(addr.startswith('169.254.') for addr in state()))
        self.assertFalse(output('ip', 'route', 'show', 'default'))
        self.assertFalse(output('nmcli', '-g', 'IP4.DNS', 'dev', 'show', 'test0'))
        print(
            'Link-local active without default route or DNS at %.1fs' % (time.monotonic() - start), flush=True
        )
        with subprocess.Popen(
            [
                'dnsmasq',
                '--no-daemon',
                '--conf-file=/dev/null',
                '--port=0',
                '--bind-interfaces',
                '--interface=peer0',
                '--except-interface=lo',
                '--no-hosts',
                '--no-resolv',
                '--user=root',
                '--group=root',
                '--dhcp-range=192.168.77.10,192.168.77.20,255.255.255.0,2m',
                '--leasefile-ro',
                '--pid-file=',
                '--no-ping',
                '--log-facility=-',
            ]
        ) as server:
            try:
                for _ in range(130):
                    if server.poll() is not None:
                        self.fail('Test DHCP server stopped')
                    if any(addr.startswith('192.168.77.') for addr in state()):
                        break
                    time.sleep(0.25)
                self.assertTrue(any(addr.startswith('192.168.77.') for addr in state()))
                print('DHCP reacquired at %.1fs' % (time.monotonic() - start), flush=True)
            finally:
                server.terminate()


if __name__ == '__main__':
    unittest.main(verbosity=2)
