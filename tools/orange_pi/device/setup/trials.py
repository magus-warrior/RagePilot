"""A single authenticated, finite NetworkManager checkpoint at a time."""

import math
import re
import secrets
import time

from .settings import Invalid


class Trials:
    def __init__(self, manager, clock=time.monotonic):
        self.manager = manager
        self.clock = clock
        self.pending = None
        self.next_scan = 0
        self.next_start = 0

    def remaining(self):
        return max(0, self.pending['deadline'] - self.clock()) if self.pending else 0

    def cancel(self):
        trial = self.pending
        if trial:
            self.pending = None
            self.manager.rollback(trial)

    def expire(self):
        # NetworkManager owns the actual timer, even if this helper or browser dies.
        if self.pending and not self.remaining():
            self.pending = None

    def start(self, owner, config):
        if self.pending or self.clock() < self.next_start:
            raise Invalid('A change is pending or was just requested.')
        self.next_start = self.clock() + 3
        trial = self.manager.prepare(config)
        trial.update(owner=owner, id=secrets.token_hex(16), deadline=self.clock() + 60)
        trial['checkpoint'] = self.manager.checkpoint(trial, 60)
        self.pending = trial
        try:
            self.manager.activate(trial, config)
        except Exception:
            self.cancel()
            raise
        return self.summary()

    def summary(self):
        trial = self.pending
        return {
            'id': trial['id'],
            'kind': trial['kind'],
            'seconds': math.ceil(self.remaining()),
            'manual': trial['manual'],
            'ready': False,
            'state': 'testing',
            'addresses': [],
        }

    def dispatch(self, message):
        self.expire()
        if (
            type(message) is not dict
            or set(message) != {'op', 'owner', 'address', 'body'}
            or type(message['owner']) is not str
            or not re.fullmatch('[0-9a-f]{64}', message['owner'])
            or type(message['address']) is not str
            or type(message['body']) is not dict
        ):
            raise Invalid('Malformed setup request.')
        op, owner, address, body = (message[k] for k in ('op', 'owner', 'address', 'body'))
        if op == 'start':
            return self.start(owner, body)
        if op in ('networks', 'scan') and not body:
            if op == 'scan':
                if self.clock() < self.next_scan or self.pending:
                    raise Invalid('Wait before scanning again.')
                self.next_scan = self.clock() + 10
            return self.manager.networks(op == 'scan')
        if op == 'saved' and not self.pending:
            return self.manager.saved_action(body)
        if op == 'pending' and not body and not self.pending:
            return {'pending': None}
        if not self.pending or self.pending['owner'] != owner:
            raise Invalid('This session has no active change.')
        if op == 'pending' and not body:
            try:
                info = self.manager.inspect(self.pending)
            except Exception:
                self.cancel()
                raise
            return {
                'pending': {
                    **self.summary(),
                    **info,
                    'reachable': info['ready'] and address in info['addresses'],
                }
            }
        if body != {'id': self.pending['id']}:
            raise Invalid('The change ID does not match.')
        if op == 'revert':
            self.cancel()
            return {'reverted': True}
        if op == 'confirm':
            info = self.manager.inspect(self.pending)
            if not info['ready'] or address not in info['addresses']:
                raise Invalid('Reconnect to this device over the new network before confirming.')
            if self.remaining() < 4:
                self.cancel()
                raise Invalid('Too little time left to save. The previous settings were restored.')
            self.manager.confirm(self.pending)
            self.pending = None
            return {'kept': True}
        raise Invalid('Unknown setup action.')
