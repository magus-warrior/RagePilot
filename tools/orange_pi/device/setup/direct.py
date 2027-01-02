"""Generate two per-unit NetworkManager keyfiles offline. Never activates anything."""

import subprocess

from .links import WIRED_PATH


def keyfiles():
    base = [
        '/usr/bin/nmcli',
        '--offline',
        'connection',
        'add',
        'type',
        'ethernet',
        'ifname',
        'end1',
        'match.driver',
        'rk_gmac-dwmac',
        'match.path',
        WIRED_PATH,
        'ipv4.method',
        'auto',
        'ipv4.dad-timeout',
        '1500',
        'ipv6.method',
        'auto',
        'ipv6.may-fail',
        'yes',
        'connection.mdns',
        'yes',
    ]
    for file, name, args in [
        (
            'apex-dhcp',
            'Apex Vision DHCP',
            [
                'connection.autoconnect-priority',
                '-950',
                'connection.autoconnect-retries',
                '1',
                'ipv4.dhcp-timeout',
                '18',
                'ipv4.may-fail',
                'no',
            ],
        ),
        (
            'apex-direct',
            'Apex Vision Direct',
            [
                'connection.autoconnect-priority',
                '-960',
                'ipv4.link-local',
                'enabled',
                'ipv4.dhcp-timeout',
                '2147483647',
                'ipv4.may-fail',
                'yes',
            ],
        ),
    ]:
        yield (
            file + '.nmconnection',
            subprocess.check_output(base + ['con-name', name] + args, text=True, timeout=4),
        )
