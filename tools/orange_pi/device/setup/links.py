"""Read-only NetworkManager inventory shared by the page and the privileged adapter."""

import re
import socket
import subprocess
from ipaddress import ip_interface, ip_network
from pathlib import Path

import gi

gi.require_version('NM', '1.0')
from gi.repository import NM

from .nmclient import client as network_client

RESERVED = ip_network('10.77.5.0/30')
LAN = tuple(
    map(
        ip_network,
        ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16', '169.254.0.0/16', 'fc00::/7', 'fe80::/10'),
    )
)
WIRED_PATH = 'platform-fe1c0000.ethernet'


def local_address(addr):
    return any(addr in block for block in LAN) and addr not in RESERVED


def addresses(device):
    for config in (device.get_ip4_config(), device.get_ip6_config()):
        if config:
            for a in config.get_addresses():
                yield ip_interface(f'{a.get_address()}/{a.get_prefix()}')


def is_protected(device):
    if device.get_driver() in ('cdc_ncm', 'cdc_ether', 'rndis_host'):
        return True
    if any(a.version == 4 and a.network.overlaps(RESERVED) for a in addresses(device)):
        return True
    config = device.get_ip4_config()
    return bool(
        config
        and any(
            r.get_prefix() and ip_network((r.get_dest(), r.get_prefix()), strict=False).overlaps(RESERVED)
            for r in config.get_routes()
        )
    )


def role(device):
    """Deny unknown Ethernet hardware, including renamed USB interfaces."""
    if device.get_driver() == 'cdc_ncm':
        return 'usb'
    if is_protected(device) or not device.get_managed():
        return None
    if (
        device.get_device_type() == NM.DeviceType.ETHERNET
        and device.get_path() == WIRED_PATH
        and device.get_driver() == 'rk_gmac-dwmac'
    ):
        return 'ethernet'
    if device.get_device_type() == NM.DeviceType.WIFI and device.get_driver():
        return 'wifi'
    return None


def devices(client):
    by_role = {}
    for d in client.get_devices():
        name = role(d)
        if name:
            by_role.setdefault(name, []).append(d)
    return by_role


def get_device(client, name):
    options = devices(client).get(name, [])
    if len(options) != 1 or name not in ('wifi', 'ethernet'):
        raise ValueError('A single supported management adapter is required.')
    return options[0]


def listeners():
    """Return specific RFC1918, ULA or link-local addresses on verified interfaces."""
    client = network_client()
    result = {}
    for name, items in devices(client).items():
        if name not in ('ethernet', 'wifi') or len(items) != 1:
            continue
        dev = items[0]
        if name == 'wifi' and dev.get_mode() != getattr(NM, '80211Mode').INFRA:
            continue
        for ip in addresses(dev):
            if not local_address(ip.ip):
                continue
            if not any(ip.version == block.version and ip.network.subnet_of(block) for block in LAN):
                continue
            if ip.version == 4 and ip.network.overlaps(RESERVED):
                continue
            result[(dev.get_iface(), ip)] = name
    return result


def tcp_state():
    lines = subprocess.check_output(
        ['/usr/bin/ss', '-Htin', 'state', 'established', '( sport = :48751 )'], timeout=2, text=True
    )
    if not re.search(r'10\.77\.5\.2:48751\s+10\.77\.5\.1:\d+', lines):
        return 'No TCP connection'
    age = re.search(r'lastrcv:(\d+)', lines)
    return 'Recent TCP traffic' if age and int(age[1]) < 1000 else 'TCP connected'


def inventory():
    client = network_client()
    data = {
        'hostname': socket.gethostname(),
        'radio_enabled': bool(client.wireless_get_enabled()),
        'links': {},
        'tcp': tcp_state(),
    }
    for name, items in devices(client).items():
        if len(items) != 1:
            data['links'][name] = {'ambiguous': True}
            continue
        device = items[0]
        active = device.get_active_connection()
        profile = active.get_connection() if active else None
        ipv4 = profile.get_setting_ip4_config() if profile else None
        entry = {
            'state': device.get_state().value_nick,
            'ips': [str(a) for a in addresses(device)],
            'method': ipv4.get_method() if ipv4 else None,
        }
        if name == 'wifi':
            entry['associated'] = device.get_active_access_point() is not None
        else:
            entry['carrier'] = bool(device.get_carrier())
        data['links'][name] = entry
    temps = [int(p.read_text()) / 1000 for p in Path('/sys/class/thermal').glob('thermal_zone*/temp')]
    data['temperature'] = round(max(temps), 1) if temps else None
    return data
