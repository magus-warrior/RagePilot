import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

from ..device.vision.results import build
from ..device.vision.spec import AGE_NS, RK_REVISION
from ..device.vision.transport import Source
from . import state
from .state import Store, load, save
from .test_review import BASE, DT, FRAME, PERSON
from .worker import SERVICES, Observer, Worker, snapshot


def packet(index, session=FRAME.session):
  src = Source(session, index, index, BASE + index * DT, 0, 0)
  person = NS(ident=PERSON[0], cls=PERSON[1], score=PERSON[2],
              box=[x * d for x, d in zip(PERSON[3:], (526, 330, 526, 330), strict=True)])
  return build(NS(source=src), (526, 330), {23: person}, 20_000_000, RK_REVISION)


class Feed(dict):
  def select(self, i):
    stamp = BASE + i * DT
    pub = stamp + 25_000_000
    self.valid = dict.fromkeys(SERVICES, True)
    self.logMonoTime = dict.fromkeys(SERVICES, pub)
    self.logMonoTime['radarState'] += 5_000_000
    self.updated = dict.fromkeys(SERVICES, True)
    self['modelV2'] = NS(frameId=i, timestampEof=stamp, position=NS(x=[0, 5, 15], y=[0, 0, 0]))
    self['liveCalibration'] = NS(calStatus='calibrated', rpyCalib=[0., 0., 0.], height=[1.2])
    self['radarState'] = NS(mdMonoTime=pub, _has=lambda name: name == 'leadOne',
                            leadOne=NS(status=False, radar=False), radarErrors=[])
    self['carState'] = NS(canValid=True, gearShifter='drive', gasPressed=False, brakePressed=False, vEgo=3.)
    self['carControl'] = NS(enabled=True, longActive=True)
    return self

  def update(self, timeout):
    assert timeout == 0


class TestWorker(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    root = Path(folder.name)
    self.now = BASE
    self.store = Store(root / 'config', root / 'ram', lambda: self.now)
    self.feed = Feed()
    self.worker = Worker(self.store, lambda: self.feed)
    self.latest = self.store.runtime / 'latest'

  def drive(self, i, link='usb', session=FRAME.session):
    self.now = BASE + (i + 1) * DT
    save(self.latest, dict(link=link, result=packet(i, session)))
    self.feed.select(i)
    self.worker.tick()
    return self.store.status()

  def test_one_setting_and_expiry(self):
    self.assertEqual(self.store.status()['reason'], 'off')
    self.drive(0)
    self.assertIsNone(self.worker.subscriber)
    self.assertFalse(self.store.report.exists())
    for bad in ('live', True, 1, None, [], {}):
      with self.assertRaises(ValueError):
        self.store.select(bad)
    _, generation = self.store.select('shadow')
    self.assertEqual(self.store.status()['reason'], 'waiting_worker')
    self.assertEqual(self.store.select('shadow')[1], generation)
    self.assertEqual(self.drive(1)['count'], 1)
    self.worker.tick()
    self.assertEqual(self.store.status()['count'], 1)
    self.assertEqual(self.drive(2)['count'], 2)
    self.assertEqual(self.drive(3)['reason'], 'estimate')
    self.assertFalse(self.store.status()['controls'])
    self.now += AGE_NS
    self.assertEqual(self.store.status()['reason'], 'stale')
    self.assertNotIn('estimate_mps2', self.store.status())
    self.now += 1_000_000_000
    self.assertEqual(self.store.status()['reason'], 'waiting_worker')
    self.store.select('off')
    old = self.store.trace.read_bytes()
    self.store.append(generation, {'reason': 'estimate'})
    self.assertEqual(self.store.trace.read_bytes(), old)
    self.assertEqual(self.drive(4)['reason'], 'off')
    self.assertIsNone(self.worker.subscriber)
    self.assertNotEqual(self.store.select('shadow')[1], generation)
    self.assertEqual(self.store.status()['reason'], 'waiting_worker')
    self.assertEqual(self.drive(5)['count'], 1)

  def test_reconnect_and_drop(self):
    self.store.select('shadow')
    self.drive(0)
    self.drive(1)
    self.assertEqual(self.drive(2, 'wifi')['count'], 1)
    self.assertEqual(self.drive(3, 'wifi', 'b' * 32)['count'], 1)
    self.latest.unlink()
    self.worker.tick()
    self.assertEqual(self.store.status()['reason'], 'waiting_camera')
    self.assertEqual(self.drive(4, 'wifi', 'b' * 32)['count'], 1)

  def test_exact_model_then_exact_lead_required(self):
    self.store.select('shadow')
    for i in range(3):
      self.drive(i)
    self.assertEqual(self.store.status()['reason'], 'estimate')
    self.now += DT
    save(self.latest, dict(link='usb', result=packet(3)))
    self.feed.updated = dict.fromkeys(SERVICES, False)
    self.worker.tick()
    self.assertEqual(self.store.status()['reason'], 'waiting_model')
    self.feed.select(3)
    self.feed['radarState'].mdMonoTime -= 1
    self.worker.tick()
    self.assertEqual(self.store.status()['reason'], 'unknown_lead')
    self.feed.select(3)
    self.feed.logMonoTime['radarState'] += 1
    self.worker.tick()
    self.assertEqual(self.store.status()['reason'], 'estimate')
    self.feed['radarState'].leadOne.status = True
    self.feed.logMonoTime['radarState'] += 1
    self.worker.tick()
    self.assertEqual(self.store.status()['reason'], 'lead')
    self.assertEqual(self.drive(4)['count'], 1)

  def test_conflicting_model_identity_and_radar_clock(self):
    for name in ('frameId', 'timestampEof'):
      observer = Observer()
      self.feed.select(3)
      model = self.feed['modelV2']
      setattr(model, name, getattr(model, name) - 1)
      for _ in range(2):
        result = observer.step(self.feed, BASE + 4 * DT, 'usb', packet(3))
        self.assertEqual(result['reason'], 'waiting_model')
        self.feed.select(3)
      newer = observer.step(self.feed.select(4), BASE + 5 * DT, 'usb', packet(4))
      self.assertEqual(newer['count'], 1)
      self.feed['radarState'].mdMonoTime -= 1
      self.assertEqual(observer.step(self.feed, BASE + 5 * DT, 'usb', packet(4))['reason'], 'unknown_lead')

  def test_newer_lead_veto_and_older_join(self):
    observer = Observer()
    for i in range(3):
      observer.inputs.capture(self.feed.select(i), BASE + (i+1) * DT)
    self.feed['radarState'].leadOne.status = True
    self.feed['radarState'].leadOne.radar = True
    self.feed.logMonoTime['radarState'] += 1
    result = observer.step(self.feed, BASE + 3 * DT, 'usb', packet(1))
    self.assertEqual((result['reason'], result['lead']), ('lead', 'radar'))

  def test_invalid_missing_and_delayed_lead(self):
    for mode in ('not_present', 'error', 'late', 'old', 'invalid'):
      feed = self.feed.select(1)
      if mode == 'not_present':
        feed['radarState']._has = lambda name: False
      if mode == 'error':
        feed['radarState'].radarErrors = ['fault']
      if mode == 'late':
        feed.logMonoTime['radarState'] += DT
      if mode == 'old':
        feed.logMonoTime['radarState'] -= 200_000_000
      if mode == 'invalid':
        feed.valid['radarState'] = False
      result = Observer().step(feed, BASE + 2 * DT, 'usb', packet(1))
      self.assertEqual(result['reason'], 'unknown_lead')

  def test_current_pedal_and_invalid_vehicle(self):
    self.store.select('shadow')
    for i in range(3):
      self.drive(i)
    self.feed['carState'].brakePressed = True
    self.worker.tick()
    self.assertEqual(self.store.status()['reason'], 'pedal')
    self.feed['carState'].brakePressed = False
    self.worker.tick()
    self.assertNotIn('estimate_mps2', self.store.status())
    self.assertEqual(self.drive(3)['count'], 1)
    self.feed.valid['carControl'] = False
    self.worker.tick()
    self.assertEqual(self.store.status()['reason'], 'vehicle')

  def test_bad_wire_data_and_corrupt_choice(self):
    self.store.select('shadow')
    for key, value in [('model', 'other'), ('camera', 'wide'), ('stream', 'road'), ('image', [12, 34])]:
      save(self.latest, dict(link='usb', result={**packet(0), key:value}))
      with self.assertRaises(ValueError):
        snapshot(self.latest, self.now)
    self.worker.tick()
    self.assertEqual(self.store.status()['reason'], 'invalid')
    self.store.config.write_bytes(b'{')
    self.assertEqual(self.store.status()['reason'], 'off')
    self.assertFalse(self.store.trace.exists())

  def test_trace_rollover_and_permissions(self):
    _, generation = self.store.select('shadow')
    with patch.object(state, 'LOG_BYTES', 40):
      for i in range(13):
        self.store.append(generation, dict(frame=i))
    for p in (self.store.trace, self.store.previous):
      self.assertLessEqual(p.stat().st_size, 40)
      self.assertEqual(p.stat().st_mode & 0o077, 0)
      for row in p.read_text().splitlines():
        self.assertEqual(list(json.loads(row)), ['frame'])
    self.assertEqual(load(self.store.config)['mode'], 'shadow')
