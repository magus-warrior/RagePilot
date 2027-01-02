"""Typed requests for the prototype network helper. No interface or command input."""

import re
from ipaddress import IPv4Address, IPv4Interface, IPv4Network

RESERVED = IPv4Network('10.77.5.0/30')
LAN4 = tuple(map(IPv4Network, ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16')))


class Invalid(ValueError):
    """Messages here contain no submitted values or OS exceptions."""


def address(text):
    try:
        if type(text) is not str:
            raise ValueError
        ip = IPv4Address(text)
        if (
            ip in RESERVED
            or ip.is_loopback
            or ip.is_multicast
            or ip.is_link_local
            or ip.is_reserved
            or ip.is_unspecified
            or ip.packed[0] == 0
        ):
            raise ValueError
        return ip
    except ValueError:
        raise Invalid('Enter a valid unicast IPv4 address outside the comma USB subnet.') from None


def priority(value):
    if type(value) is not int or not -100 <= value <= 100:
        raise Invalid('Network priority must be a whole number between -100 and 100.')
    return value


def checked(body, routes=()):
    if type(body) is not dict:
        raise Invalid('Expected network settings.')
    role = body.get('kind')
    if role == 'ethernet':
        if body == {'kind': 'ethernet', 'mode': 'auto'}:
            return dict(body)
        if set(body) != set('kind mode ip prefix gateway dns'.split()) or body['mode'] != 'manual':
            raise Invalid('Use automatic addressing or enter the manual IPv4 settings.')
        ip = address(body['ip'])
        prefix = body['prefix']
        if type(prefix) is not int or not 8 <= prefix <= 30:
            raise Invalid('Enter a network prefix from 8 to 30.')
        net = IPv4Interface((ip, prefix)).network
        if not any(net.subnet_of(block) for block in LAN4) or ip in (
            net.network_address,
            net.broadcast_address,
        ):
            raise Invalid('Use a private LAN address, excluding the network and broadcast addresses.')
        if net.overlaps(RESERVED) or any(net.overlaps(other) for other in routes):
            raise Invalid('This subnet overlaps the USB link or another route.')
        if body['gateway'] != '':
            gw = address(body['gateway'])
            if gw not in net or gw in (ip, net.network_address, net.broadcast_address):
                raise Invalid('The gateway must be another usable address on the same subnet.')
        dns = body['dns']
        if type(dns) is not list or len(dns) > 3:
            raise Invalid('Supply at most three DNS servers.')
        ips = [address(v) for v in dns]
        if (
            len(set(ips)) != len(ips)
            or ip in ips
            or any(v in (net.network_address, net.broadcast_address) for v in ips)
        ):
            raise Invalid('Check for duplicate or unusable DNS addresses.')
    elif role == 'wifi':
        if 'saved' in body:
            if (
                set(body) != {'kind', 'saved'}
                or type(body['saved']) is not str
                or not re.fullmatch('[a-f0-9-]{36}', body['saved'])
            ):
                raise Invalid('Choose a saved network.')
            return dict(body)
        if set(body) != set('kind ssid security password hidden remember priority'.split()):
            raise Invalid('Check Wi-Fi settings.')
        if type(body['hidden']) is not bool or type(body['remember']) is not bool:
            raise Invalid('Check Wi-Fi options.')
        priority(body['priority'])
        ssid = body['ssid']
        if (
            type(ssid) is not str
            or not 1 <= len(ssid.encode('utf8')) <= 32
            or any(ord(ch) < 32 or ord(ch) == 127 for ch in ssid)
        ):
            raise Invalid('The network name must be 1–32 UTF-8 bytes without control characters.')
        passwd = body['password']
        if body['security'] not in ('wpa-psk', 'sae'):
            raise Invalid('Choose WPA2 Personal or WPA3 Personal.')
        if (
            type(passwd) is not str
            or not 8 <= len(passwd.encode('utf8')) <= 63
            or any(not ch.isprintable() for ch in passwd)
        ):
            raise Invalid('Enter an 8–63 byte passphrase.')
    else:
        raise Invalid('Only management Ethernet or Wi-Fi can be configured.')
    return dict(body)
