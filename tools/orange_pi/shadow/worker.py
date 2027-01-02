"""Passive comma subscriber. No command output, Params, network listener or inference."""
import time
from collections import OrderedDict
from dataclasses import dataclass

from ..device.vision.results import MAX_RESULT, check
from ..device.vision.spec import AGE_NS, RK_REVISION
from .review import Review, Sample, finite, vehicle_gate
from .state import Store, load

SERVICES = ['modelV2', 'carState', 'carControl', 'radarState', 'liveCalibration']
CAR_NS = 150_000_000


def snapshot(path, now):
  value = load(path, limit=MAX_RESULT + 1024)
  result, link = value['result'], value['link']
  check(result)
  if (set(value) != {'link', 'result'} or link not in ('wifi', 'usb') or result['model'] != RK_REVISION
      or result['stream'] != 'qRoad' or result['image'] != [526, 330]):
    raise ValueError('Unexpected Pi source')
  if not 0 <= now - int(result['timestamp_eof_ns']) < AGE_NS:
    return None
  return link, result


def recent(sm, name, now, limit=CAR_NS):
  return sm.valid[name] and 0 < sm.logMonoTime[name] <= now < sm.logMonoTime[name] + limit


def remember(table, key, value):
  table[key] = value
  while len(table) > 8:
    table.popitem(last=False)


@dataclass(frozen=True)
class Prediction:
  publication: int
  path: tuple


class Inputs:
  """Associate qRoad with the exact model frame, and radar with its model publication."""
  def __init__(self):
    self.models, self.leads = OrderedDict(), OrderedDict()
    self.latest_lead = None
    self.model_clock = self.radar_clock = self.radar_reference = 0
    self.model_key = None

  def capture(self, sm, now):
    if sm.updated['modelV2']:
      model = sm['modelV2']
      publication = sm.logMonoTime['modelV2']
      key = model.frameId, model.timestampEof
      # A publication cannot describe two frames. Discard conflicting data
      # until a newer valid publication arrives.
      ordered = publication > self.model_clock or (publication == self.model_clock and key == self.model_key)
      if ordered and recent(sm, 'modelV2', now, AGE_NS) and 0 < model.timestampEof <= publication:
        self.model_clock, self.model_key = publication, key
        xy = tuple(zip(model.position.x, model.position.y, strict=True))
        remember(self.models, key, Prediction(publication, xy))
      else:
        self.models.clear()
        self.leads.clear()
        self.model_key = None
    if sm.updated['radarState']:
      radar = sm['radarState']
      publication = sm.logMonoTime['radarState']
      # A missing Cap'n Proto struct reads like an empty slot. Require actual presence.
      if (recent(sm, 'radarState', now) and publication >= self.radar_clock and radar.mdMonoTime >= self.radar_reference
          and radar._has('leadOne') and not len(radar.radarErrors)
          and 0 < radar.mdMonoTime <= publication < radar.mdMonoTime + CAR_NS):
        lead = radar.leadOne
        current = ('radar' if lead.radar else 'model') if lead.status else 'none'
        if publication == self.radar_clock and (radar.mdMonoTime != self.radar_reference or current != self.latest_lead):
          self.leads.clear()
          self.latest_lead = None
        else:
          self.radar_clock, self.radar_reference = publication, radar.mdMonoTime
          self.latest_lead = current
          remember(self.leads, radar.mdMonoTime, (publication, current))
      else:
        self.latest_lead = None
        self.leads.clear()

  def join(self, sm, now, packet):
    stamp = int(packet['timestamp_eof_ns'])
    model = self.models.get((packet['frame_id'], stamp))
    if model is None or not 0 <= now - model.publication < AGE_NS:
      return None
    publication, lead = self.leads.get(model.publication, (0, None))
    # Never treat an unknown, old or superseded empty lead as permission.
    if not (recent(sm, 'radarState', now) and self.latest_lead is not None and 0 <= now - publication < CAR_NS):
      lead = None
    elif self.latest_lead != 'none':
      lead = self.latest_lead

    pose = None
    if recent(sm, 'liveCalibration', now, 1_000_000_000):
      cal = sm['liveCalibration']
      if str(cal.calStatus) == 'calibrated' and len(cal.rpyCalib) == 3 and len(cal.height):
        pose = (*cal.rpyCalib, cal.height[0])
    drive = gas = brake = speed = longitudinal = None
    if recent(sm, 'carState', now):
      cs = sm['carState']
      if cs.canValid and finite(cs.vEgo):
        speed, drive, gas, brake = cs.vEgo, str(cs.gearShifter) == 'drive', cs.gasPressed, cs.brakePressed
    if recent(sm, 'carControl', now):
      cc = sm['carControl']
      longitudinal = cc.enabled and cc.longActive
    objects = tuple((o['id'], o['class'], o['score'], *o['xyxy']) for o in packet['tracks'])
    return Sample(packet['session'], packet['frame_id'], stamp, pose, model.path, objects, lead,
                  speed, drive, gas, brake, longitudinal)


class Observer:
  def __init__(self):
    self.inputs = Inputs()
    self.review = Review()
    self.key = self.previous = None
    self.pending = None

  def reset(self, reason):
    self.inputs = Inputs()
    self.review.clear()
    self.previous = self.key = self.pending = None
    return dict(reason=reason, controls=False)

  def step(self, sm, now, link, packet):
    self.inputs.capture(sm, now)
    stamp = int(packet['timestamp_eof_ns'])
    key = (link, packet['session'], packet['frame_id'], stamp)
    if not 0 <= now - stamp < AGE_NS:
      return self.reset('stale')
    if (self.key and key[:2] != self.key[:2]) or (self.pending and self.pending != key):
      self.review.clear()
    sample = self.inputs.join(sm, now, packet)
    if sample is None or (sample.lead is None and self.key != key):
      # The Pi result can arrive before modeld or radard. It cannot be counted
      # until both joins exist. Superseding a pending frame breaks confirmation.
      self.pending = key
      return dict(reason='waiting_model' if sample is None else 'unknown_lead',
                  frame_ns=stamp, link=link, frame=packet['frame_id'], controls=False)
    self.pending = None
    if key == self.key:
      # Don't count duplicate polls. A pedal, lead or other gate change can
      # still invalidate this reading before another camera frame arrives.
      gate = vehicle_gate(sample)
      if gate or sample.pose is None:
        self.review.clear()
        self.previous = dict(reason=gate or 'calibration', frame_ns=stamp, link=link,
                             frame=sample.frame, lead=sample.lead, controls=False)
      return self.previous
    self.key = key
    self.previous = dict(self.review.observe(sample, now), link=link, speed_mps=sample.speed,
                         gas=sample.gas, brake=sample.brake, longitudinal=sample.longitudinal)
    return self.previous


def subscribe():
  from cereal import messaging
  return messaging.SubMaster(SERVICES, frequency=50)


class Worker:
  def __init__(self, store, connect=subscribe):
    self.store, self.connect = store, connect
    self.subscriber = self.observer = self.generation = None
    self.reported = self.traced = None
    self.published = self.logged = 0

  def tick(self):
    mode, generation = self.store.setting()
    if mode == 'off' or generation != self.generation:
      self.__init__(self.store, self.connect)
      if mode == 'off':
        return .25
      self.generation, self.observer = generation, Observer()
    now = self.store.clock()
    try:
      data = snapshot(self.store.runtime / 'latest', now)
      if data is None:
        result = self.observer.reset('stale')
      else:
        if self.subscriber is None:
          self.subscriber = self.connect()
        self.subscriber.update(0)
        now = self.store.clock()
        result = self.observer.step(self.subscriber, now, *data)
    except FileNotFoundError:
      result = self.observer.reset('waiting_camera')
    except (ValueError, OSError, KeyError, TypeError, RecursionError, OverflowError):
      result = self.observer.reset('invalid')
    # A slow reporter cannot keep a previously eligible estimate alive.
    signature = result['reason'], result.get('frame_ns')
    if signature != self.reported or now - self.published >= 250_000_000:
      self.store.publish(generation, result)
      self.reported, self.published = signature, now
    if result.get('frame_ns') and result.get('camera') and signature != self.traced and (
        now - self.logged >= 200_000_000 or not self.traced or self.traced[0] != signature[0]):
      self.store.append(generation, dict(result, reviewed_ns=now))
      self.traced, self.logged = signature, now
    if result['reason'] in ('waiting_camera', 'stale', 'invalid'):
      self.subscriber = None
      return .1
    return .02


def main():
  worker = Worker(Store())
  while True:
    time.sleep(worker.tick())


if __name__ == '__main__':
  main()
