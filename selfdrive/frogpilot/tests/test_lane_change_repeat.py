import unittest
from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeDirection as Direction, LaneChangeState as State


class TestLaneChangeRepeat(unittest.TestCase):
  def setUp(self):
    self.helper = DesireHelper()
    self.car = NS(leftBlinker=True, rightBlinker=False, leftBlindspot=False, rightBlindspot=False, vEgo=25., standstill=False)
    self.plan = NS(laneWidthLeft=3.5, laneWidthRight=3.5)
    self.options = NS(minimum_lane_change_speed=9., lane_detection=True, lane_detection_width=3., one_lane_change=False,
                      nudgeless=False, lane_change_delay=.5, use_turn_desires=False)

  def tick(self, torque=0, count=1, active=True, prob=0.):
    self.car.steeringTorque = torque
    self.car.steeringPressed = bool(torque)
    for _ in range(count):
      self.helper.update(self.car, active, prob, self.plan, self.options)
    return self.helper.lane_change_state

  def finish(self, held=0):
    self.assertEqual(self.tick(1), State.laneChangeStarting)
    self.assertEqual(self.tick(held, 10), State.laneChangeFinishing)
    return self.tick(held, 20)

  def test_left(self):
    self.assertEqual(self.finish(), State.preLaneChange)
    self.assertEqual(self.helper.lane_change_direction, Direction.left)
    self.assertEqual(self.tick(1), State.laneChangeStarting)

  def test_right(self):
    self.car.leftBlinker, self.car.rightBlinker = False, True
    self.assertEqual(self.tick(), State.preLaneChange)
    self.assertEqual(self.helper.lane_change_direction, Direction.right)
    self.assertEqual(self.tick(1), State.preLaneChange)
    self.tick()
    self.assertEqual(self.tick(-1), State.laneChangeStarting)
    self.assertEqual(self.tick(count=30), State.preLaneChange)
    self.assertEqual(self.helper.lane_change_direction, Direction.right)
    self.assertEqual(self.tick(-1), State.laneChangeStarting)

  def test_held(self):
    self.assertEqual(self.finish(1), State.preLaneChange)
    self.assertEqual(self.tick(1, 50), State.preLaneChange)
    self.tick()
    self.assertEqual(self.tick(1), State.preLaneChange)
    self.tick(count=3)
    self.assertEqual(self.tick(1), State.laneChangeStarting)

  def test_blocked(self):
    self.finish()
    self.car.leftBlindspot = True
    self.assertEqual(self.tick(1), State.preLaneChange)
    self.car.leftBlindspot = False
    self.assertEqual(self.tick(1, 20), State.preLaneChange)
    self.tick(count=4)
    self.plan.laneWidthLeft = 1.
    self.assertEqual(self.tick(1), State.preLaneChange)
    self.plan.laneWidthLeft = 3.5
    self.tick(count=4)
    self.assertEqual(self.tick(1), State.laneChangeStarting)

  def test_first_blindspot(self):
    self.car.leftBlindspot = True
    self.assertEqual(self.tick(1), State.preLaneChange)
    self.car.leftBlindspot = False
    self.assertEqual(self.tick(1), State.preLaneChange)
    self.tick()
    self.assertEqual(self.tick(1), State.laneChangeStarting)

  def test_one_only(self):
    self.options.one_lane_change = True
    self.assertEqual(self.finish(), State.off)
    self.assertEqual(self.tick(1), State.off)
    self.car.leftBlinker = False
    self.tick()
    self.car.leftBlinker = True
    self.assertEqual(self.tick(1), State.laneChangeStarting)

  def test_nudgeless(self):
    self.options.nudgeless = True
    self.assertEqual(self.tick(), State.preLaneChange)
    self.assertEqual(self.tick(count=12), State.laneChangeStarting)
    self.assertEqual(self.tick(count=100), State.preLaneChange)
    self.assertEqual(self.tick(1), State.laneChangeStarting)

  def test_cancel(self):
    for change in (dict(leftBlinker=False), dict(rightBlinker=True), dict(leftBlinker=False, rightBlinker=True), dict(vEgo=4.)):
      with self.subTest(change=change):
        self.setUp()
        self.finish()
        vars(self.car).update(change)
        self.assertEqual(self.tick(1), State.off)

  def test_inactive(self):
    self.finish()
    self.assertEqual(self.tick(1, active=False), State.off)
    self.assertEqual(self.tick(), State.off)

  def test_timeout(self):
    self.tick(1)
    self.assertEqual(self.tick(count=205, prob=1.), State.off)


if __name__ == '__main__':
  unittest.main()
