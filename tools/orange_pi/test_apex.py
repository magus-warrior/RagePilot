import json
import struct
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

from device.vision.results import Display, build, decode, encode
from device.vision.spec import AGE_NS, RK_REVISION
from device.vision.transport import Source
from apex_sender import Snapshot
from cereal import log
from openpilot.selfdrive.frogpilot.fleetmanager import road_view
from openpilot.system.manager import headless


class ApexTest(unittest.TestCase):
  def setUp(self):
    self.source = Source('1'*32, 25, 2, 1000000000, 1, 100)
    self.result = build(NS(source=self.source), (526, 330), {}, 100100, RK_REVISION)

  def test_identity_and_expiry(self):
    display = Display()
    display.bind(self.source.session)
    def accept(result, age=200000):
      return display.accept(encode(result), self.source, (526, 330), self.source.eof_ns + age)
    for field, value in [('frame_id', 3), ('encode_id', 4), ('timestamp_eof_ns','1'), ('session','0'*32),
                         ('stream','road'), ('processing_us',999)]:
      self.assertFalse(accept(dict(self.result, **{field: value})))
    self.assertFalse(accept(self.result, AGE_NS+1))
    self.assertTrue(accept(self.result))
    self.assertFalse(accept(self.result))
    with self.assertRaises(ValueError):
      decode(encode(self.result)[:-1])
    with self.assertRaises(ValueError):
      encode(dict(self.result, tracks=[{}]))

  def test_preview(self):
    event = log.Event.new_message()
    event.valid = True
    p = event.init('qRoadEncodeData')
    p.idx.flags, p.idx.frameId, p.idx.encodeId, p.idx.timestampEof = 8, 26, 3, 1050000000
    p.header, p.data = b'h', b'v'
    raw_event = event.to_bytes()
    def packet(check=None):
      msgs = iter([raw_event, None])
      return next(road_view.packets(NS(receive=lambda: next(msgs)), lambda: True, apex=check))
    raw = struct.pack('!IIB', 2, 26, 1)+b'hv'
    with tempfile.TemporaryDirectory() as tmp:
      sink = Snapshot(Path(tmp))
      with patch.object(road_view, 'APEX_STATE', sink.path), patch.object(road_view.time,'clock_gettime_ns',return_value=1100000000) as clock:
        sink('usb', self.result)
        self.assertEqual(packet(), raw)
        self.assertEqual(packet(lambda: False), raw)
        active = packet(lambda: True)
        size, frame, flag = struct.unpack('!IIB', active[:9])
        self.assertEqual((frame,flag), (26,4))
        self.assertEqual(json.loads(active[9:9+size])['result'], self.result)
        self.assertEqual(active[9+size:], raw)
        clock.return_value += AGE_NS
        self.assertEqual(packet(lambda: True), raw)
        sink.clear()
        self.assertEqual(packet(lambda: True), raw)

  def test_clock(self):
    from flask import Flask
    app = Flask(__name__)
    headless.configure(app, lambda: True)
    client = app.test_client()
    url = '/road/clock'
    headers = {'X-Apex-Vision':'1'}
    self.assertEqual(client.head(url).status_code, 403)
    self.assertEqual(client.head(url, headers=headers, environ_overrides={'ragepilot.wifi':True}).status_code, 403)
    self.assertEqual(client.head(url, headers=headers, base_url='http://other').status_code, 403)
    self.assertTrue(client.head(url, headers=headers).headers['X-Apex-Time'].isdigit())


if __name__ == '__main__':
  unittest.main()
