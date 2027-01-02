"""Proposed display-only result wire format. No network listener or vehicle control."""

import json
import math
import re
import struct

from .spec import AGE_NS, FAST_REVISION, REVISION, RK_REVISION, letterbox
from .transport import HEVC

MAX_RESULT = 24576
PREFIX = struct.Struct('!I')


def build(frame, size, tracks, completed_ns, revision=REVISION):
    w, h = size
    src = frame.source
    resized, pad = letterbox(w, h)
    return {
        'version': 1,
        'session': src.session,
        'camera': 'road',
        'stream': 'road' if src.flags & HEVC else 'qRoad',
        'frame_id': src.frame,
        'encode_id': src.seq,
        'timestamp_eof_ns': str(src.eof_ns),
        'image': [w, h],
        'crop': [0, 0, w, h],
        'resized': list(resized),
        'pad': list(pad),
        'model': revision,
        'processing_us': (completed_ns - src.received_ns) // 1000,
        'tracks': [
            {
                'id': t.ident,
                'class': t.cls,
                'score': t.score,
                'xyxy': [float(v) / d for v, d in zip(t.box, (w, h, w, h), strict=True)],
                'observation_age_us': 0,
                'uncertainty': None,
            }
            for t in tracks.values()
        ],
    }


def uint(v, bits, positive=False):
    return type(v) is int and int(positive) <= v < 1 << bits


def unit(x):
    return type(x) in (float, int) and 0 <= x <= 1 and math.isfinite(x)


def check(r):
    keys = {
        'version',
        'session',
        'camera',
        'stream',
        'frame_id',
        'encode_id',
        'timestamp_eof_ns',
        'image',
        'crop',
        'resized',
        'pad',
        'model',
        'processing_us',
        'tracks',
    }
    if (
        type(r) is not dict
        or set(r) != keys
        or not uint(r['version'], 8)
        or r['version'] != 1
        or not isinstance(r['session'], str)
        or not re.fullmatch('[a-f0-9]{32}', r['session'])
        or r['camera'] != 'road'
        or r['stream'] not in ('road', 'qRoad')
        or r['model'] not in (REVISION, FAST_REVISION, RK_REVISION)
        or not uint(r['frame_id'], 32)
        or not uint(r['encode_id'], 32)
        or not uint(r['processing_us'], 32)
    ):
        raise ValueError('Invalid identity')
    stamp = r['timestamp_eof_ns']
    if type(stamp) is not str or not re.fullmatch('[1-9][0-9]{0,19}', stamp) or not uint(int(stamp), 64):
        raise ValueError('Invalid timestamp')
    for key, num in [('image', 2), ('resized', 2), ('crop', 4), ('pad', 4)]:
        if type(r[key]) is not list or len(r[key]) != num or not all(uint(v, 16) for v in r[key]):
            raise ValueError('Invalid dimensions')
    w, h = r['image']
    if not 0 < w <= 1928 or not 0 < h <= 1208 or r['crop'] != [0, 0, w, h]:
        raise ValueError('Unsupported crop')
    if (tuple(r['resized']), tuple(r['pad'])) != letterbox(w, h) or not min(r['resized']):
        raise ValueError('Invalid inverse mapping')
    if type(r['tracks']) is not list or len(r['tracks']) > 64:
        raise ValueError('Too many tracks')
    seen = set()
    for t in r['tracks']:
        if (
            type(t) is not dict
            or set(t) != {'id', 'class', 'score', 'xyxy', 'observation_age_us', 'uncertainty'}
            or not uint(t['id'], 32, True)
            or t['id'] in seen
            or not uint(t['class'], 8)
            or t['class'] >= 80
            or not unit(t['score'])
            or not uint(t['observation_age_us'], 32)
            or t['observation_age_us'] != 0
            or t['uncertainty'] is not None
        ):
            raise ValueError('Invalid track')
        seen.add(t['id'])
        b = t['xyxy']
        if type(b) is not list or len(b) != 4 or not all(unit(x) for x in b) or b[0] >= b[2] or b[1] >= b[3]:
            raise ValueError('Invalid box')


def encode(value):
    check(value)
    data = json.dumps(value, separators=(',', ':'), allow_nan=False).encode()
    if len(data) > MAX_RESULT:
        raise ValueError('Result too large')
    return PREFIX.pack(len(data)) + data


def unique(items):
    out = dict(items)
    if len(out) != len(items):
        raise ValueError('Duplicate fields')
    return out


def decode(packet):
    if not 4 < len(packet) <= MAX_RESULT + 4 or PREFIX.unpack_from(packet)[0] != len(packet) - 4:
        raise ValueError('Invalid framing')
    try:
        result = json.loads(packet[4:].decode('utf-8'), object_pairs_hook=unique)
        check(result)
    except (RecursionError, OverflowError, TypeError) as exc:
        raise ValueError('Invalid message') from exc
    return result


class Display:
    """Reference comma-side matching. now_ns must use the comma boot clock."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.current = None
        self.last = 0
        self.session = None

    def bind(self, session):
        self.clear()
        self.session = session

    def accept(self, packet, source, size, now_ns):
        r = decode(packet)
        if (
            not self.session
            or r['session'] != self.session
            or source.session != self.session
            or r['stream'] != ('road' if source.flags & HEVC else 'qRoad')
            or r['frame_id'] != source.frame
            or r['encode_id'] != source.seq
            or r['image'] != list(size)
            or int(r['timestamp_eof_ns']) != source.eof_ns
            or source.eof_ns <= self.last
            or not 0 <= now_ns - source.eof_ns <= AGE_NS
            or r['processing_us'] * 1000 > now_ns - source.eof_ns
        ):
            return False
        self.current, self.last = r, source.eof_ns
        return True

    def visible(self, source, now_ns):
        r = self.current
        if not r or not 0 <= now_ns - self.last <= AGE_NS:
            self.current = None
            return []
        if (
            source.session != self.session
            or source.eof_ns != self.last
            or source.frame != r['frame_id']
            or source.seq != r['encode_id']
            or r['stream'] != ('road' if source.flags & HEVC else 'qRoad')
        ):
            return []
        return r['tracks']
