import unittest
from types import SimpleNamespace as NS

from openpilot.selfdrive.frogpilot.surroundings import Surroundings


class Messages(dict):
  pass


def track(key, x, y=0., speed=0.):
  return NS(trackId=key, dRel=x, yRel=y, vRel=speed)


class TestSurroundings(unittest.TestCase):
  def setUp(self):
    self.scene = Surroundings()
    self.data = dict(speed=20., road={'path': []})
    self.sm = Messages(liveTracks=[track(1, 15., 3.)])
    self.sm.alive = dict(liveTracks=True, radarState=True)
    self.sm.valid = self.sm.alive.copy()

  def frame(self, ms, age=0.):
    self.sm.logMonoTime = dict.fromkeys(self.sm, ms * 10**6)
    self.sm.logMonoTime['radarState'] = ms * 10**6
    return self.scene.update(self.sm, ms / 1000 + age, self.data)

  def test_confirmation(self):
    self.assertEqual(self.frame(1000), [])
    self.assertEqual(self.frame(1000), [])
    self.assertEqual(self.frame(1200), [dict(id=1, gap=15., right=-3.)])
    self.sm['liveTracks'][0].trackId = 4
    self.assertEqual(self.frame(1400), [])
    self.sm['liveTracks'][0].dRel = 60.
    self.assertEqual(self.frame(1600), [])

  def test_stale(self):
    self.frame(1000)
    self.assertTrue(self.frame(1200))
    self.assertFalse(self.frame(1200, .4))
    self.assertFalse(self.frame(1600))
    self.sm.valid['radarState'] = False
    self.assertFalse(self.frame(1800))

  def test_filter(self):
    self.data.update(gap=10., lead_track=7, lead_right=0.)
    self.sm['liveTracks'] = [track(7, 20), track(2, 11), track(3, 10, 3), track(4, 11, 3),
                             track(5, 25, speed=-20), track(6, float('nan'))]
    self.frame(1000)
    self.assertEqual(self.frame(1200), [dict(id=3, gap=10, right=-3)])

  def test_limit(self):
    self.sm['liveTracks'] = [track(i, 8*i) for i in range(9, 0, -1)]
    self.frame(1000)
    self.assertEqual([c['id'] for c in self.frame(1200)], list(range(1, 7)))


if __name__ == '__main__':
  unittest.main()
