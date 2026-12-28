from cereal import log
from openpilot.common.conversions import Conversions as CV
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = log.Desire

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.

DESIRES = {
  LaneChangeDirection.none: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.none,
    LaneChangeState.laneChangeFinishing: log.Desire.none,
  },
  LaneChangeDirection.left: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeLeft,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeLeft,
  },
  LaneChangeDirection.right: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeRight,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeRight,
  },
}

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.keep_pulse_timer = 0.0
    self.prev_one_blinker = False
    self.desire = log.Desire.none

    # FrogPilot variables
    self.lane_change_completed = False
    self.repeat_pending = False
    self.steering_released = 0.
    self.prev_pressed = False

    self.lane_change_wait_timer = 0

  def update(self, carstate, lateral_active, lane_change_prob, frogpilotPlan, frogpilot_toggles):
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < frogpilot_toggles.minimum_lane_change_speed

    if not (frogpilot_toggles.lane_detection and one_blinker) or below_lane_change_speed:
      lane_available = True
    else:
      desired_lane = frogpilotPlan.laneWidthLeft if carstate.leftBlinker else frogpilotPlan.laneWidthRight
      lane_available = desired_lane >= frogpilot_toggles.lane_detection_width

    direction = LaneChangeDirection.left if carstate.leftBlinker else LaneChangeDirection.right
    blindspot = carstate.leftBlindspot if carstate.leftBlinker else carstate.rightBlindspot
    nudge = carstate.steeringPressed and (carstate.steeringTorque > 0 if carstate.leftBlinker else carstate.steeringTorque < 0)
    fresh_nudge = nudge and not self.prev_pressed
    self.prev_pressed = carstate.steeringPressed
    if not one_blinker or not lateral_active:
      self.repeat_pending = False

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
    else:
      # Set the side on the signal edge so a simultaneous nudge isn't lost.
      new_signal = one_blinker and not self.prev_one_blinker
      if self.lane_change_state == LaneChangeState.off and new_signal and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_direction = direction
        self.lane_change_ll_prob = 1.0
        self.lane_change_wait_timer = 0.0
        self.repeat_pending = False

      if self.lane_change_state == LaneChangeState.preLaneChange:
        if not one_blinker or below_lane_change_speed or self.lane_change_completed or direction != self.lane_change_direction:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.repeat_pending = False
        else:
          if not new_signal:
            self.lane_change_wait_timer += DT_MDL
          # Never let the previous nudge carry across a blind spot or a lane.
          # Count neutral time during finishing, but never queue a nudge.
          if self.repeat_pending:
            manual = fresh_nudge and self.steering_released >= .15 and lane_available
            self.steering_released = 0. if carstate.steeringPressed else self.steering_released + DT_MDL
          else:
            manual = fresh_nudge
          automatic = (not self.repeat_pending and not new_signal and frogpilot_toggles.nudgeless and
                       lane_available and self.lane_change_wait_timer >= frogpilot_toggles.lane_change_delay)
          if not blindspot and (manual or automatic):
            self.lane_change_state = LaneChangeState.laneChangeStarting
            self.lane_change_completed = frogpilot_toggles.one_lane_change
            self.lane_change_wait_timer = 0.0
            self.steering_released = 0.
            self.repeat_pending = False

      # LaneChangeState.laneChangeStarting
      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        # fade out over .5s
        self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)

        # 98% certainty
        if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
          self.lane_change_state = LaneChangeState.laneChangeFinishing

      # LaneChangeState.laneChangeFinishing
      elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
        self.steering_released = 0. if carstate.steeringPressed else self.steering_released + DT_MDL
        # fade in laneline over 1s
        self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)

        if self.lane_change_ll_prob > 0.99:
          if (one_blinker and not below_lane_change_speed and direction == self.lane_change_direction and
              not self.lane_change_completed and not frogpilot_toggles.one_lane_change):
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_wait_timer = 0.
            self.repeat_pending = True
          else:
            self.lane_change_direction = LaneChangeDirection.none
            self.lane_change_state = LaneChangeState.off

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    self.lane_change_completed &= one_blinker
    self.prev_one_blinker = one_blinker

    if one_blinker and below_lane_change_speed and not carstate.standstill and frogpilot_toggles.use_turn_desires:
      self.turn_direction = TurnDirection.turnLeft if carstate.leftBlinker else TurnDirection.turnRight
      self.desire = TURN_DESIRES[self.turn_direction]
    else:
      self.turn_direction = TurnDirection.none
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]

    # Send keep pulse once per second during LaneChangeStart.preLaneChange
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none
