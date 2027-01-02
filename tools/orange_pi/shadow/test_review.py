import math
import unittest
from dataclasses import replace

from ..device.vision.spec import AGE_NS
from .review import GAP_NS, Review, Sample, geometry, path_prefix

BASE, DT = 10_000_000_000, 50_000_000
PERSON = (23, 0, .75, .475, .38, .525, .76)
CAR = (30, 2, .85, .38, .46, .62, .76)
FRAME = Sample('a'*32, 0, BASE, (0., 0., 0., 1.2), ((0, 0), (5, 0), (15, 0)), (PERSON,),
               'none', 3., True, False, False, True)


def confidence(score):
  return (PERSON[:2] + (score,) + PERSON[3:],)


class TestReview(unittest.TestCase):
  def setUp(self):
    self.review = Review()

  def read(self, index, *, delay=DT, **kwargs):
    s = replace(FRAME, frame=index, stamp=BASE + index * DT, **kwargs)
    result = self.review.observe(s, s.stamp + delay)
    self.assertIs(result['controls'], False)
    self.assertEqual('estimate_mps2' in result, result['reason'] == 'estimate')
    return result

  def enter(self):
    self.assertEqual([self.read(i)['count'] for i in range(3)], [1, 2, 3])

  def test_entry_and_clear_at_thresholds(self):
    self.assertEqual(self.read(0, objects=confidence(.549))['count'], 0)
    self.assertEqual(self.read(1, objects=confidence(.55))['count'], 1)
    self.assertEqual(self.read(2, objects=confidence(.54))['count'], 0)
    for i in range(3, 6):
      self.assertEqual(self.read(i, objects=confidence(.55))['count'], i-2)
    for i, score in enumerate((.54, .45, .51), 6):
      self.assertEqual(self.read(i, objects=confidence(score))['reason'], 'estimate')
    self.assertEqual(self.read(9, objects=confidence(.449))['count'], 0)
    self.assertEqual(self.read(10, objects=confidence(.5))['count'], 0)
    self.assertEqual(self.read(11)['count'], 1)

  def test_clear_at_driver_or_primary_lead(self):
    for overrides, reason in [
      ({'gas': True}, 'pedal'), ({'brake': True}, 'pedal'), ({'longitudinal': False}, 'inactive'),
      ({'speed': 0}, 'speed'), ({'speed': 5.01}, 'speed'), ({'drive': False}, 'vehicle'),
      ({'lead': 'model'}, 'lead'), ({'lead': 'radar'}, 'lead'), ({'lead': None}, 'unknown_lead'),
      ({'speed': math.nan}, 'vehicle'), ({'brake': None}, 'vehicle'), ({'gas': None}, 'vehicle'),
      ({'longitudinal': None}, 'vehicle'), ({'pose': None}, 'calibration'), ({'path': ()}, 'path'),
      ({'pose': (math.nan, 0, 0, 1)}, 'calibration'), ({'objects': ()}, 'searching')
    ]:
      with self.subTest(overrides=overrides):
        self.review = Review()
        self.enter()
        self.assertEqual(self.read(3, **overrides)['reason'], reason)
        self.assertEqual(self.read(4)['count'], 1)

  def test_duplicate_stale_and_future(self):
    self.enter()
    self.assertEqual(self.read(2)['reason'], 'order')
    self.assertEqual(self.read(1)['reason'], 'order')
    self.assertEqual(self.read(3, delay=AGE_NS)['reason'], 'stale')
    self.assertEqual(self.read(4, delay=-1)['reason'], 'stale')
    self.assertEqual(self.read(5, delay=AGE_NS - 1)['count'], 1)
    self.assertEqual(self.read(5 + GAP_NS // DT + 1)['count'], 1)

  def test_switch_session_id_class_or_jump(self):
    self.enter()
    self.assertEqual(self.read(3, session='b'*32)['count'], 1)
    self.assertEqual(self.read(4)['count'], 1)
    self.assertEqual(self.read(5, objects=((31, *PERSON[1:]),))['count'], 1)
    self.assertEqual(self.read(6, objects=((31, *CAR[1:]),))['count'], 1)
    self.assertEqual(self.read(7, objects=((31, *CAR[1:-1], .7),))['count'], 1)

  def test_stationary_proxy_and_multiple_ids(self):
    for i in range(2):
      self.read(i, objects=(CAR,))
    r = self.read(2, objects=(CAR, PERSON))
    self.assertEqual((r['kind'], r['track']), ('car', 30))
    self.assertAlmostEqual(r['estimate_mps2'], 9 / (2 * (r['range_m'] - 1)), places=3)
    self.assertEqual(self.read(3)['count'], 2)
    self.assertEqual(self.read(4, speed=5)['reason'], 'estimate')
    self.assertEqual(self.read(5, speed=.5)['reason'], 'estimate')

  def test_no_extrapolation_or_interpolation_across_invalid_points(self):
    for bad in ((8, 0), (7, 1), (9, math.inf), (math.nan, 0)):
      path = ((0, 0), (5, 0), (8, 0), bad, (20, 0))
      self.assertEqual(len(path_prefix(path)), 3)
      self.assertEqual(geometry(replace(FRAME, path=path))[0], 'short')
    self.assertEqual(geometry(replace(FRAME, path=((0, 0), (5, 0), (10.2, 0))))[0], 'short')

  def test_bends_and_roadside_objects_in_both_directions(self):
    for sign in (1, -1):
      chord = ((0, 0), (9.8, 0), (10.12, sign * 2), (10.4, 0), (20, 0))
      self.assertEqual(geometry(replace(FRAME, path=chord))[0], 'outside')
      obj = list(PERSON)
      obj[3] += sign * .25
      obj[5] += sign * .25
      self.assertEqual(geometry(replace(FRAME, objects=(obj,)))[0], 'outside')
      path = ((0, 0), (8, sign * 1.8), (14, sign * 1.8))
      self.assertEqual(geometry(replace(FRAME, objects=(obj,), path=path))[0], 'overlap')

  def test_no_clipped_object_or_passenger(self):
    self.assertEqual(self.read(1, objects=((*PERSON[:-1], .995),))['count'], 0)
    occupant = (23, 0, .96, .475, .48, .525, .68)
    self.assertEqual(geometry(replace(FRAME, objects=(CAR, occupant)))[1], geometry(replace(FRAME, objects=(CAR,)))[1])
