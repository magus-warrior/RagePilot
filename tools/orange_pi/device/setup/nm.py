"""Narrow NetworkManager adapter. Only the trusted helper imports this module."""

import socket
import uuid
from ipaddress import IPv4Network

import dbus

from .links import NM, addresses, devices, get_device, is_protected
from .nmclient import GLib
from .settings import LAN4, RESERVED, Invalid, checked, priority

SERVICE = 'org.freedesktop.NetworkManager'
PATH = '/org/freedesktop/NetworkManager'
PROFILE = SERVICE + '.Settings.Connection'
DBUS_OPTIONS = dict(timeout=3)
MANAGED = 'Apex Vision Wi-Fi '


def ipv4_routes(client, excluded):
    for dev in client.get_devices():
        if dev.get_iface() == excluded:
            continue
        cfg = dev.get_ip4_config()
        if cfg:
            for route in cfg.get_routes():
                if route.get_prefix():
                    yield IPv4Network((route.get_dest(), route.get_prefix()), strict=False)
            for addr in addresses(dev):
                if addr.version == 4:
                    yield addr.network


def profile(settings, interface):
    """Return dbus-typed settings. Trials never autoconnect and are volatile."""
    wifi = settings['kind'] == 'wifi'
    key = '802-11-wireless' if wifi else '802-3-ethernet'
    uid = str(uuid.uuid4())
    connection = {
        'id': dbus.String((MANAGED if wifi else 'Apex Vision Ethernet ') + uid[:8]),
        'type': dbus.String(key),
        'uuid': dbus.String(uid),
        'interface-name': dbus.String(interface),
        'autoconnect': dbus.Boolean(False),
        'autoconnect-priority': dbus.Int32(settings.get('priority', 10)),
    }
    mode = settings.get('mode', 'auto')
    ip4 = {
        'method': dbus.String(mode),
        'may-fail': dbus.Boolean(False),
        'dad-timeout': dbus.Int32(1500),
        'route-metric': dbus.Int64(650 if wifi else 100),
        'dhcp-timeout': dbus.Int32(25),
    }
    ip6 = {
        'method': dbus.String('auto'),
        'may-fail': dbus.Boolean(True),
        'route-metric': dbus.Int64(650 if wifi else 100),
    }
    out = {'connection': connection, key: {}, 'ipv4': ip4, 'ipv6': ip6}
    if wifi:
        out[key] = {
            'ssid': dbus.ByteArray(settings['ssid'].encode()),
            'mode': dbus.String('infrastructure'),
            'hidden': dbus.Boolean(settings['hidden']),
        }
        out['802-11-wireless-security'] = {
            'key-mgmt': dbus.String(settings['security']),
            'psk': dbus.String(settings['password']),
            'proto': dbus.Array(['rsn'], signature='s'),
        }
    if mode == 'manual':
        ip4['address-data'] = dbus.Array(
            [
                dbus.Dictionary(
                    {'address': dbus.String(settings['ip']), 'prefix': dbus.UInt32(settings['prefix'])},
                    signature='sv',
                )
            ],
            signature='a{sv}',
        )
        if settings['gateway']:
            ip4['gateway'] = dbus.String(settings['gateway'])
        else:
            ip4['never-default'] = dbus.Boolean(True)
        ip4['dns'] = dbus.Array(
            [dbus.UInt32(int.from_bytes(socket.inet_aton(x), 'little')) for x in settings['dns']],
            signature='u',
        )
    return dbus.Dictionary(
        {k: dbus.Dictionary(v, signature='sv') for k, v in out.items()}, signature='sa{sv}'
    )


def saved(client, device):
    for c in client.get_connections():
        con = c.get_setting_connection()
        if (
            not con
            or con.get_connection_type() != '802-11-wireless'
            or con.get_id() != MANAGED + con.get_uuid()[:8]
            or c.get_unsaved()
            or con.get_interface_name() != device.get_iface()
        ):
            continue
        yield c


def saved_profile(client, dev, uid):
    for entry in saved(client, dev):
        if entry.get_uuid() == uid:
            return entry
    raise Invalid('Saved Wi-Fi network unavailable.')


class Manager:
    def __init__(self):
        self.bus = dbus.SystemBus(private=True)
        self.service = self.interface(PATH, SERVICE)

    def interface(self, path, interface):
        return dbus.Interface(self.bus.get_object(SERVICE, path, introspect=False), interface)

    def client(self):
        # The single-threaded helper needs a fresh snapshot after synchronous
        # writes. Drain outstanding destruction callbacks before constructing it.
        context = GLib.MainContext.default()
        for _ in range(256):
            if not context.pending():
                break
            context.iteration(False)
        return NM.Client.new(None)

    def select(self, client, kind):
        try:
            return get_device(client, kind)
        except ValueError:
            raise Invalid('A single supported management adapter is required.') from None

    def backup(self, client, kind):
        other = 'wifi' if kind == 'ethernet' else 'ethernet'
        candidates = devices(client).get(other, [])
        return any(
            d.get_state() == NM.DeviceState.ACTIVATED
            and any(a.version == 4 and any(a.ip in n for n in LAN4) for a in addresses(d))
            for d in candidates
        )

    def prepare(self, body):
        settings = checked(body)
        client = self.client()
        dev = self.select(client, settings['kind'])
        iface = dev.get_iface()
        checked(settings, ipv4_routes(client, iface))
        if not self.backup(client, settings['kind']):
            raise Invalid('Keep a second management connection active during this change.')
        if settings.get('mode') == 'manual' and any(str(a.ip) == settings['ip'] for a in addresses(dev)):
            raise Invalid('This address is already in use on this device.')
        if 'saved' in settings:
            saved_profile(client, dev, settings['saved'])
        active = dev.get_active_connection()
        old = active.get_connection() if active else None
        return {
            'iface': iface,
            'device': NM.Object.get_path(dev),
            'previous': NM.Object.get_path(old) if old else None,
            'kind': settings['kind'],
            'manual': settings.get('ip'),
            'remember': settings.get('remember', True),
            'saved': 'saved' in settings,
        }

    def checkpoint(self, trial, seconds):
        return self.service.CheckpointCreate(
            dbus.Array([dbus.ObjectPath(trial['device'])], signature='o'),
            dbus.UInt32(seconds),
            dbus.UInt32(0),
            signature='aouu',
            **DBUS_OPTIONS,
        )

    def activate(self, trial, body):
        client = self.client()
        dev = self.select(client, trial['kind'])
        if dev.get_iface() != trial['iface'] or NM.Object.get_path(dev) != trial['device']:
            raise Invalid('Adapter changed during setup.')
        if trial['saved']:
            entry = saved_profile(client, dev, body['saved'])
            path = NM.Object.get_path(entry)
            active = self.service.ActivateConnection(
                path, trial['device'], '/', signature='ooo', **DBUS_OPTIONS
            )
        else:
            config = profile(body, trial['iface'])
            path, active, _ = self.service.AddAndActivateConnection2(
                config,
                trial['device'],
                '/',
                dbus.Dictionary({'persist': dbus.String('volatile')}, signature='sv'),
                signature='a{sa{sv}}ooa{sv}',
                **DBUS_OPTIONS,
            )
        trial.update(profile=str(path), active=str(active))

    def inspect(self, trial):
        client = self.client()
        dev = self.select(client, trial['kind'])
        if (
            NM.Object.get_path(dev) != trial['device']
            or dev.get_iface() != trial['iface']
            or is_protected(dev)
        ):
            raise Invalid('The management interface changed.')
        if not any(NM.Object.get_path(cp) == trial['checkpoint'] for cp in client.get_checkpoints()):
            raise Invalid('The settings trial expired.')
        if not self.backup(client, trial['kind']):
            raise Invalid('Backup management link lost.')
        active = dev.get_active_connection()
        state = dev.get_state()
        if state == NM.DeviceState.FAILED or not active or NM.Object.get_path(active) != trial['active']:
            raise Invalid('Activation failed. Check the Wi-Fi password, adapter and IP settings.')
        ready = state == NM.DeviceState.ACTIVATED
        ips = []
        if ready:
            other = list(ipv4_routes(client, trial['iface']))
            for addr in addresses(dev):
                if addr.version != 4:
                    continue
                if (
                    addr.network.overlaps(RESERVED)
                    or any(addr.network.overlaps(n) for n in other)
                    or not any(addr.network.subnet_of(block) for block in LAN4)
                ):
                    raise Invalid('The new address conflicts with an existing route or is not private.')
                ips.append(str(addr.ip))
            if trial['manual'] and trial['manual'] not in ips:
                raise Invalid('The requested address was not assigned.')
        return {'state': state.value_nick, 'addresses': ips, 'ready': bool(ready and ips)}

    def rollback(self, trial):
        result = self.service.CheckpointRollback(trial['checkpoint'], signature='o', **DBUS_OPTIONS)
        if int(result.get(trial['device'], -1)) != 0:
            raise Invalid('NetworkManager could not restore the connection. Check the backup link.')

    def confirm(self, trial):
        self.service.CheckpointDestroy(trial['checkpoint'], signature='o', **DBUS_OPTIONS)
        if trial['remember'] and not trial['saved']:
            try:
                entry = self.interface(trial['profile'], PROFILE)
                settings = entry.GetSettings(**DBUS_OPTIONS)
                settings['connection']['autoconnect'] = dbus.Boolean(True)
                flags = NM.SettingsUpdate2Flags.TO_DISK | NM.SettingsUpdate2Flags.NO_REAPPLY
                entry.Update2(
                    settings,
                    dbus.UInt32(int(flags)),
                    dbus.Dictionary({}, signature='sv'),
                    signature='a{sa{sv}}ua{sv}',
                    **DBUS_OPTIONS,
                )
            except Exception:
                # The volatile trial has no saved file. Restore the old profile if saving fails.
                if trial['previous']:
                    self.service.ActivateConnection(
                        trial['previous'], trial['device'], '/', signature='ooo', **DBUS_OPTIONS
                    )
                else:
                    self.service.DeactivateConnection(trial['active'], signature='o', **DBUS_OPTIONS)
                raise

    def networks(self, scan=False):
        client = self.client()
        dev = self.select(client, 'wifi')
        if scan:
            radio = self.interface(NM.Object.get_path(dev), SERVICE + '.Device.Wireless')
            radio.RequestScan(dbus.Dictionary({}, signature='sv'), signature='a{sv}', **DBUS_OPTIONS)
        flags = getattr(NM, '80211ApSecurityFlags')
        found = {}
        for ap in dev.get_access_points():
            raw = ap.get_ssid()
            if not raw:
                continue
            try:
                name = bytes(raw.get_data()).decode('utf-8')
            except UnicodeError:
                continue
            if not name or any(ord(c) < 32 for c in name):
                continue
            security = ap.get_rsn_flags()
            method = (
                'sae'
                if security & flags.KEY_MGMT_SAE
                else 'wpa-psk'
                if security & flags.KEY_MGMT_PSK
                else None
            )
            key = (name, method)
            if key not in found or found[key]['signal'] < ap.get_strength():
                found[key] = dict(ssid=name, security=method, signal=int(ap.get_strength()))
        stored = []
        for entry in saved(client, dev):
            ssid = entry.get_setting_wireless().get_ssid()
            stored.append(
                dict(
                    id=entry.get_uuid(),
                    ssid=bytes(ssid.get_data()).decode('utf8', 'replace'),
                    priority=entry.get_setting_connection().get_autoconnect_priority(),
                )
            )
        return {'networks': sorted(found.values(), key=lambda n: -n['signal'])[:50], 'saved': stored[:32]}

    def saved_action(self, body):
        client = self.client()
        dev = self.select(client, 'wifi')
        entry = saved_profile(client, dev, body.get('id'))
        remote = self.interface(NM.Object.get_path(entry), PROFILE)
        if set(body) == {'id', 'forget'} and body['forget'] is True:
            active = dev.get_active_connection()
            if active and active.get_uuid() == entry.get_uuid():
                raise Invalid('Connect to a different network before forgetting the active one.')
            remote.Delete(**DBUS_OPTIONS)
        elif set(body) == {'id', 'priority'}:
            value = priority(body['priority'])
            settings = remote.GetSettings(**DBUS_OPTIONS)
            settings['connection']['autoconnect-priority'] = dbus.Int32(value)
            flags = NM.SettingsUpdate2Flags.TO_DISK | NM.SettingsUpdate2Flags.NO_REAPPLY
            remote.Update2(
                settings,
                dbus.UInt32(int(flags)),
                dbus.Dictionary({}, signature='sv'),
                signature='a{sa{sv}}ua{sv}',
                **DBUS_OPTIONS,
            )
        else:
            raise Invalid('Unknown saved network action.')
        return {'ok': True}
