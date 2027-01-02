"""Exercise the real 60 s device timer inside the isolated network lab."""

import json
import os
import socket
import time
import unittest

from setup.helper import handle
from setup.nm import addresses
from setup.trials import Trials

from .network_lab import LAB, MANUAL, Lab

OWNER = '1' * 64


def request(trials, op, body, addr='192.168.99.2', owner=OWNER):
    a, b = socket.socketpair()
    with a, b:
        data = json.dumps({'op': op, 'owner': owner, 'address': addr, 'body': body}).encode() + b'\n'
        a.sendall(data)
        handle(b, os.getuid(), trials)
        return json.loads(a.recv(8192))


@unittest.skipUnless(LAB, 'Needs isolated namespace')
class Trial(unittest.TestCase):
    def test_real_60_second_timer(self):
        started = time.monotonic()
        pid = os.fork()
        if not pid:
            try:
                t = Trials(Lab())
                result = request(t, 'start', MANUAL)
                if not 55 <= result['seconds'] <= 60:
                    os._exit(2)
                os._exit(0)
            except BaseException:
                os._exit(3)
        _, status = os.waitpid(pid, 0)
        self.assertEqual(status, 0)
        lab = Lab()
        switched = None
        while time.monotonic() - started < 72:
            c = lab.client()
            d = lab.select(c, 'ethernet')
            current = {str(a.ip) for a in addresses(d)}
            elapsed = time.monotonic() - started
            if MANUAL['ip'] in current and switched is None:
                switched = elapsed
                print('Trial address active after helper exit at %.2fs' % elapsed, flush=True)
            if switched and '192.168.99.2' in current and not c.get_checkpoints():
                print('Previous profile restored at %.2fs' % elapsed, flush=True)
                self.assertTrue(58 <= elapsed <= 68)
                self.assertFalse(any(p.get_id().startswith('Apex Vision') for p in c.get_connections()))
                return
            time.sleep(0.4)
        self.fail('Trial did not switch and restore')

    def test_session_and_confirm(self):
        t = Trials(Lab())
        r = request(t, 'start', MANUAL)
        self.assertIn('id', r)
        body = {'id': r['id']}
        self.assertIn('error', request(t, 'start', MANUAL))
        self.assertIn('error', request(t, 'pending', {}, owner='a' * 64))
        for _ in range(45):
            state = request(t, 'pending', {})
            if state.get('pending', {}).get('ready'):
                break
            time.sleep(0.15)
        self.assertTrue(state['pending']['ready'])
        self.assertFalse(state['pending']['reachable'])
        self.assertIn('error', request(t, 'confirm', body))
        self.assertIn('error', request(t, 'confirm', {'id': 'fake'}, MANUAL['ip']))
        self.assertTrue(request(t, 'pending', {}, MANUAL['ip'])['pending']['reachable'])
        self.assertEqual(request(t, 'confirm', body, MANUAL['ip']), {'kept': True})
        self.assertIn('error', request(t, 'confirm', body, MANUAL['ip']))
        self.assertIsNone(request(t, 'pending', {})['pending'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
