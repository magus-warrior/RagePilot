"""Small, bounded Camry longitudinal helpers; no IO or additional processes."""
import math

import numpy as np

from openpilot.common.realtime import DT_CTRL

TRAFFIC_GAP_SPEED_RANGE = (2.0, 4.0)
TRAFFIC_MOVING_BUFFER = 4.0
TRAFFIC_LEAD_MAX_DECEL = 0.95


def traffic_gap_reduction(lead, predicted_lead_speed, ego_speed, standstill_buffer):
  """The StarPilot rolling Traffic Mode reduction for a confirmed, moving lead."""
  if (not lead.status or not lead.radar or not all(finite(value) for value in
      (lead.modelProb, lead.yRel, lead.dRel, lead.vLead, lead.aLeadK)) or
      lead.modelProb < .95 or abs(lead.yRel) > 1.25 or lead.dRel <= 0.0):
    return 0.0

  speed = np.maximum(ego_speed, predicted_lead_speed)
  crawl = np.interp(speed, TRAFFIC_GAP_SPEED_RANGE, [1.0, 0.0])
  moving = np.interp(lead.vLead, [.10, .35], [0.0, 1.0])
  # Restore distance progressively as the lead starts braking.
  not_braking = np.interp(lead.aLeadK, [-.30, -.05], [0.0, 1.0])
  return max(0.0, standstill_buffer - TRAFFIC_MOVING_BUFFER) * crawl * moving * not_braking


def traffic_lead_braking_target(lead, ego_speed, follow_time, standstill_buffer, profile_min_accel, blend):
  """Begin easing off behind a braking radar lead before the gap closes further."""
  if (not lead.status or not lead.radar or lead.radarTrackId < 0 or
      not all(finite(value) for value in (lead.modelProb, lead.yRel, lead.dRel, lead.vLead, lead.aLeadK,
                                          ego_speed, follow_time, profile_min_accel, blend)) or
      lead.modelProb < .95 or abs(lead.yRel) > 1.0 or lead.dRel <= 0.0):
    return 0.0

  moving = np.interp(min(ego_speed, lead.vLead), [1.2, 2.5], [0.0, 1.0])
  closing = np.interp(ego_speed - lead.vLead, [-.10, .55], [0.0, 1.0])
  margin = lead.dRel - (standstill_buffer + ego_speed * follow_time)
  near = np.interp(margin, [2.0, 5.0], [1.0, 0.0])
  braking = min(TRAFFIC_LEAD_MAX_DECEL, 1.2 * max(0.0, -lead.aLeadK - .15))
  return max(profile_min_accel, -float(blend * moving * closing * near * braking))


def opening_lead_relief(leads, speed, follow_time, standstill_buffer):
  """Blend out braking history only if all reported leads are opening a sufficient gap."""
  if not all(finite(v) for v in (speed, follow_time)) or speed < 4.0 or follow_time <= 0.0:
    return 0.0
  weights = []
  for lead in leads:
    if not lead.status:
      continue
    if (not lead.radar or lead.radarTrackId < 0 or
        not all(finite(v) for v in (lead.dRel, lead.yRel, lead.vLead, lead.aLeadK, lead.modelProb)) or
        lead.modelProb < .95 or abs(lead.yRel) > 1.0):
      return 0.0
    spare_distance = lead.dRel - (standstill_buffer + follow_time * speed)
    room = np.interp(spare_distance, [0., 1.5], [0., 1.])
    opening = np.interp(lead.vLead - speed, [.5, 2.], [0., 1.])
    recovering = np.interp(lead.aLeadK, [-.3, .1], [0., 1.])
    weights.append(room * opening * recovering)
  return float(min(weights, default=0.0))


def finite(value):
  return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def smooth_stop_request(stock_request, previous_request, planner_request, speed, measured_accel, *, allowed):
  """Ease only a gentle final approach, never below the planner's braking demand.

  The stock stopping ramp is maintained separately by the caller. Relief is
  limited to 0.3 m/s² relative to that ramp and removed at standstill, on a
  stronger plan, or on any invalid/override input. This is not a braking cap.
  """
  if (not allowed or not all(finite(v) for v in
                            (stock_request, previous_request, planner_request, speed, measured_accel)) or
      not 0.05 < speed < 0.5 or not -1.2 < measured_accel < -0.15 or
      not -0.8 < planner_request <= 0.0):
    return stock_request
  # Only the low-speed part of the approach receives relief. Keep at least
  # 0.5 m/s² requested braking and never weaken a stronger planner request.
  relief = 0.3 * (0.5 - speed) / 0.45
  target = min(stock_request + relief, planner_request, -0.5)
  return max(stock_request, min(target, previous_request + 0.5 * DT_CTRL))


class StopReleaseLatch:
  """Remember a stopped state while waiting for the first positive request.

  The old edge-only release missed launches that entered PID at zero accel.
  A stop/brake/inactive/invalid state cannot authorize positive actuation.
  """
  def __init__(self):
    self.pending = False
    self.elapsed = 0.0

  def update(self, *, enabled, active, stopping, brake_pressed, speed, accel):
    if not enabled or not active or brake_pressed or not finite(speed) or not finite(accel) or not 0 <= speed < 2.0:
      self.pending = False
      self.elapsed = 0.0
      return False
    if stopping:
      self.pending = True
      self.elapsed = 0.0
      return False
    if not self.pending:
      return False
    self.elapsed += DT_CTRL
    if self.elapsed > 2.0:
      self.pending = False
      return False
    if accel > 0.0:
      self.pending = False
      return True
    return False


def smooth_brake_release(request, previous, planner_request, speed, *, allowed):
  """Ease mild brake release only; stronger braking always passes immediately.

  Never weaken the controller request. Extra braking is limited to 0.15 m/s²,
  only while the plan still requests deceleration above 2 m/s. Bypass stopping,
  overrides and launch in the caller, and abandon history on every bypass.
  """
  if (not allowed or not all(finite(v) for v in (request, previous, planner_request, speed)) or
      speed < 2.0 or not -2.0 < previous < request < 0.0 or not -2.0 < planner_request < 0.0):
    return request
  return max(request - 0.15, min(request, previous + 0.8 * DT_CTRL))


class TrafficLeadDeparture:
  """Release a traffic stop after a consistent radar lead has begun pulling away."""
  CONFIRM_NS = 300_000_000
  MAX_SAMPLE_GAP_NS = 200_000_000
  MAX_RELEASE_NS = 3_000_000_000
  MAX_CREEP_SPEED = 1.2
  MAX_CREEP_ACCEL = 0.5

  def __init__(self):
    self.reset()

  def reset(self):
    self.track_id = -1
    self.track_ids = set()
    self.first_sample = self.last_sample = 0
    self.confirmed = False
    self.waiting_pair = self.alternate = self.last_motion = None
    self.switched_at = None
    self.switch_motion = {}
    self.launch_sample = None

  def confirmed_launch(self, allowed, leads, planned_accel):
    """Build on an existing positive release while the same car pulls away."""
    previous, self.launch_sample = self.launch_sample, None
    if not (allowed and self.confirmed and self.switched_at is None and
            0. < planned_accel < 1.25 and self.last_sample-self.first_sample <= 1_600_000_000):
      return None
    # Use the weaker evidence from duplicate radar returns. A different car,
    # a slow roll or a falling range must not inherit the departure ramp.
    active = [lead for lead in leads if lead.status]
    if not active or not all(lead.radar and lead.radarTrackId in self.track_ids and
                             abs(lead.yRel) <= .75 and 4.5 <= lead.dRel <= 8. and
                             .8 <= lead.vLead <= 4. and .4 <= lead.aLeadK <= 3. and
                             abs(lead.vRel-lead.vLead) <= .15 and abs(lead.dRel-self.last_motion[0]) <= .35 and
                             abs(lead.vLead-self.last_motion[2]) <= .4 for lead in active):
      return None
    gap, speed = min(lead.dRel for lead in active), min(lead.vLead for lead in active)
    ids = {lead.radarTrackId for lead in active}
    target = self.MAX_CREEP_ACCEL
    if previous is not None:
      stamp, tracks, distance, velocity, last, previous_plan = previous
      elapsed = (self.last_sample-stamp)*1e-9
      if (0. < elapsed <= .1 and not ids.isdisjoint(tracks) and
          0. <= gap-distance <= .4 and 0. <= speed-velocity <= .4):
        # Keep the ordinary request within two normal Toyota rate-limit
        # steps. Taper back to the planner before the time limit.
        remaining = 1.6 - (self.last_sample-self.first_sample)*1e-9
        rise = 1.5*elapsed if gap > distance and speed > velocity else 0.
        # Follow a rising positive plan when the lead is accelerating
        # away. Keep the same distance, absolute and time bounds.
        pulling = (rise > 0. and gap >= 5. and speed >= 1. and planned_accel > previous_plan and planned_accel >= .35
                   and min(lead.aLeadK for lead in active) >= .9)
        if pulling:
          rise = min(.10, 2.*elapsed)
        speed_limit = .5 + .8*(speed-.8)
        target = min(1.25, last+rise, .5+(gap-4.5), speed_limit,
                     max(self.MAX_CREEP_ACCEL, planned_accel)+min(.20, remaining))
    self.launch_sample = self.last_sample, ids, gap, speed, target, planned_accel
    return target if target > self.MAX_CREEP_ACCEL else None

  @staticmethod
  def _waiting_pair(leads, stamp, previous):
    # Two returns from one stopped car can alternate as the vision match.
    # Learn the pair before departure, never from a lone replacement ID.
    if len(leads) != 2 or not all(lead.status and lead.radar and lead.radarTrackId >= 0 and
                                  4. <= lead.dRel <= 10. and abs(lead.yRel) <= 1. and
                                  0. <= lead.vLead < .25 and 0. <= lead.aLeadK <= .5 and
                                  0. <= lead.modelProb <= 1. for lead in leads):
      return None
    a, b = leads
    ids = frozenset((a.radarTrackId, b.radarTrackId))
    if (len(ids) != 2 or max(a.modelProb, b.modelProb) < .95 or abs(a.dRel - b.dRel) > .15 or
        abs(a.yRel - b.yRel) > .15 or abs(a.vLead - b.vLead) > .10 or abs(a.aLeadK - b.aLeadK) > .15):
      return None
    paired = previous is not None and previous[0] == ids and 0 < stamp - previous[1] <= 100_000_000
    return ids, stamp, paired, {lead.radarTrackId: (lead.dRel, lead.yRel, lead.vLead, lead.aLeadK) for lead in leads}

  @staticmethod
  def _continues(lead, motion):
    gap, lateral, speed, accel = motion
    return (0. <= lead.dRel - gap <= .15 and abs(lead.yRel - lateral) <= .15 and
            0. <= lead.vLead - speed <= .15 and 0. < lead.aLeadK <= 1.5 and abs(lead.aLeadK - accel) <= .20)

  @staticmethod
  def departing_lead(leads, speed):
    lane_leads = []
    for lead in leads:
      if not lead.status:
        continue
      if not all(finite(v) for v in (lead.dRel, lead.yRel, lead.vLead, lead.aLeadK, lead.modelProb)):
        return None, set()
      if lead.dRel > 0.0 and abs(lead.yRel) <= 1.5:
        lane_leads.append(lead)

    candidates = [lead for lead in lane_leads if lead.radar and lead.radarTrackId >= 0 and lead.modelProb >= 0.95 and
                  abs(lead.yRel) <= 1.0 and 4.0 <= lead.dRel <= 10.0 and
                  lead.vLead - speed >= 0.25 and lead.aLeadK >= -0.15]
    candidate = min(candidates, key=lambda lead: lead.dRel, default=None)
    if candidate is None or any(
      lead.dRel < candidate.dRel - 0.75 or
      (lead.dRel <= candidate.dRel + 3.0 and (lead.dRel < 4.0 or lead.vLead - speed < 0.25 or lead.aLeadK < -0.15))
      for lead in lane_leads if lead is not candidate
    ):
      return None, set()
    # Toyota can report the same vehicle in two radar slots. The low-speed
    # radar override gives one slot zero vision confidence. It can establish
    # a duplicate ID with a confirmed lead, but cannot authorize a release.
    track_ids = {lead.radarTrackId for lead in lane_leads
                 if lead.radar and lead.radarTrackId >= 0 and lead.vLead - speed >= .25 and lead.aLeadK >= -.15 and
                 abs(lead.dRel - candidate.dRel) <= .35 and abs(lead.yRel - candidate.yRel) <= .25 and
                 abs(lead.vLead - candidate.vLead) <= .4 and abs(lead.aLeadK - candidate.aLeadK) <= .4}
    return candidate, track_ids

  def update(self, *, allowed, standstill, speed, leads, radar_time, model_departing=False, holding_stop=False):
    lead, track_ids = None, set()
    if allowed and radar_time > 0 and finite(speed) and 0.0 <= speed < self.MAX_CREEP_SPEED and (standstill or self.confirmed):
      lead, track_ids = self.departing_lead(leads, speed)
    waiting = self.waiting_pair
    if lead is None:
      self.reset()
      if allowed and standstill and finite(speed) and 0. <= speed < .05 and radar_time > 0:
        self.waiting_pair = self._waiting_pair(leads, radar_time, waiting)
      return None

    changed = self.track_ids.isdisjoint(track_ids)
    single = (waiting is not None or self.alternate is not None) and all(
      not other.status or (other.radar and other.radarTrackId == lead.radarTrackId) for other in leads)
    if self.switched_at is not None and radar_time - self.switched_at < self.CONFIRM_NS:
      # Until the replacement has its own normal confirmation, a renewed
      # stop, falling lead speed or a stale sample cancels the handoff.
      # Compare each return with its own previous range and speed. The
      # closer of two accelerating returns need not be the faster one.
      if not (model_departing and 0 < radar_time - self.last_sample <= 100_000_000 and
              any(track in self.switch_motion for track in track_ids)):
        self.reset()
        return None
      for other in leads:
        if not other.status or other.radarTrackId not in track_ids:
          continue
        prev_gap, prev_speed = self.switch_motion.get(other.radarTrackId, (self.last_motion[0], self.last_motion[2]))
        if other.aLeadK <= 0. or other.dRel < prev_gap or other.vLead < prev_speed:
          self.reset()
          return None
        self.switch_motion[other.radarTrackId] = other.dRel, other.vLead
    if self.alternate is not None:
      track, seen = self.alternate
      # Only bridge a confirmed release with uninterrupted evidence of
      # one opening range. A new lead must earn its own confirmation.
      if not (standstill and 0 < radar_time - seen <= 550_000_000 and
              0 < radar_time - self.last_sample <= 100_000_000 and self._continues(lead, self.last_motion) and single):
        self.alternate = None
      elif changed and self.confirmed and model_departing and lead.radarTrackId == track:
        changed = False
        self.switched_at = radar_time
        self.switch_motion[track] = lead.dRel, lead.vLead
        self.track_ids.clear()
        self.alternate = None
    if changed or radar_time < self.last_sample or radar_time - self.last_sample > self.MAX_SAMPLE_GAP_NS:
      self.reset()
      if not standstill:
        return None
      self.first_sample = radar_time
      if (waiting and waiting[2] and 0 < radar_time - waiting[1] <= 100_000_000 and
          single and track_ids <= waiting[0] and self._continues(lead, waiting[3][lead.radarTrackId])):
        self.alternate = next(iter(waiting[0] - track_ids)), waiting[1]
    self.last_motion = lead.dRel, lead.yRel, lead.vLead, lead.aLeadK
    self.track_id = lead.radarTrackId
    self.track_ids.update(track_ids)
    self.last_sample = radar_time
    elapsed = radar_time - self.first_sample
    # A lead rolling to a stop can meet the departure speed test for
    # 300 ms. Keep observing it, but do not initiate a creep override
    # against a stop while that same slow lead is losing speed.
    if holding_stop and standstill and not self.confirmed and lead.vLead < self.MAX_CREEP_SPEED and lead.aLeadK < 0.:
      return None
    self.confirmed = self.CONFIRM_NS <= elapsed < self.CONFIRM_NS + self.MAX_RELEASE_NS
    if not self.confirmed:
      return None
    taper = min(1.0, (self.MAX_CREEP_SPEED - speed) / (self.MAX_CREEP_SPEED - 0.25))
    return self.MAX_CREEP_ACCEL * taper
