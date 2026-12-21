#pragma once
#include <algorithm>
#include <cmath>
#include <QString>
#include <QJsonObject>
#include <QObject>

// The hint is navigation information. There is no automatic branch selection.
inline QString junctionHint(const QJsonObject &health, double age) {
  if (!(age >= 0. && age <= 1.5 && health.value("onroad").toBool())) return {};
  const auto cue = health.value("junction").toObject();
  const auto kind = cue.value("kind").toString();
  const auto source = cue.value("source").toString();
  // The offline map can report a split without knowing our lane or
  // route. Explain the junction veto without suggesting either side.
  if (source == "offline" && kind == "fork" && health.value("junction_inputs_valid").toBool() &&
      cue.value("side").isNull()) {
    const double distance = cue.value("distance_m").toDouble(-1.);
    if (distance >= 0. && distance <= 250.) return QObject::tr("Split ahead · Steer manually");
  }
  if (source != "route") return {};
  if (kind == "merge") return QObject::tr("Merge ahead · Check traffic");
  if (kind != "fork" && kind != "exit") return {};
  const auto side = cue.value("side").toString();
  if (side == "right") return QObject::tr("Route right · Steer manually");
  if (side == "left") return QObject::tr("Route left · Steer manually");
  return QObject::tr("Split ahead · Choose your lane");
}

inline int laneConfidencePercent(const QJsonObject &status) {
  const int pct = status.value("lane_confidence_pct").toInt(90);
  return pct >= 60 && pct <= 90 ? pct : 90;
}

// The controller owns the choice window and validates steering samples.
// A route hint takes priority, even if the controller heartbeat is older.
inline QString wideLaneHint(const QJsonObject &status, double age, float left, float right, float width) {
  const float floor = laneConfidencePercent(status) / 100.f;
  // An already-open gesture can outlast a brief width dip. The
  // controller discards all side-steering evidence during this check.
  const bool holding = status.value("wide_lane_prompt_only").toBool();
  const float minimum = holding ? 3.85f : 4.f;
  if (!(age >= 0. && age <= .4 && width >= minimum && width <= 4.2f &&
        status.value("wide_lane_ready").toBool() && !status.value("wide_lane_opening").toBool() &&
        status.value("path_recovery_enabled").toBool() &&
        left >= floor && left <= 1.f && right >= floor && right <= 1.f)) return {};
  const auto cue = status.value("wide_lane_cue").toString();
  if (cue == "choose") return QObject::tr("Wide lane · Tug left or right");
  if (holding && (cue == "left" || cue == "right")) return QObject::tr("Tug detected · Checking width");
  if (cue == "left") return QObject::tr("Wide lane · Left selected");
  if (cue == "right") return QObject::tr("Wide lane · Right selected");
  return {};
}

// A recent controller sample describes requested correction, never wheel motion.
inline QString centeringHint(const QJsonObject &status, double age) {
  if (!(age >= 0. && age <= 1.25) || !status.contains("path_recovery_enabled"))
    return QObject::tr("Centering unavailable");
  if (!status.value("path_recovery_enabled").toBool()) return QObject::tr("Centering off");
  const auto condition = status.value("centering_condition").toString();
  const auto state = status.value("path_recovery_state").toString();
  if (condition == "driver") return QObject::tr("Centering paused · Driver steering");
  if (condition == "maneuver") return QObject::tr("Centering paused · Maneuver");
  if (condition == "inactive") return QObject::tr("Centering inactive");
  if (condition == "slow") return QObject::tr("Centering paused · Low speed");
  if (condition == "brake") return QObject::tr("Centering paused · Braking");
  if (condition == "limited") return QObject::tr("Centering paused · Steering limit");
  if (condition == "left_line" || condition == "right_line") {
    if (state == "confirming") return QObject::tr("Checking line clearance");
    if (state == "clearance_ok") return QObject::tr("No extra line correction");
    if (state == "recovering" && status.value("path_recovery_active").toBool())
      return condition == "left_line" ? QObject::tr("Correcting away from left line") : QObject::tr("Correcting away from right line");
    return QObject::tr("Line correction paused");
  }
  if (condition == "weak_lines") return QObject::tr("Centering paused · Weak lines");
  if (condition == "changing_width" || condition == "width_jump") return QObject::tr("Centering paused · Lane width");
  if (condition == "path_crossing") return QObject::tr("Centering paused · Path crossing");
  if (condition != "consistent") return QObject::tr("Centering paused · Uncertain lane");
  if (status.value("path_recovery_active").toBool() && status.value("path_recovery_curvature_delta").toDouble() != 0.)
    return QObject::tr("Centering · Correcting");
  if (state == "confirming") return QObject::tr("Centering · Checking offset");
  if (state == "gated") return QObject::tr("Centering paused · Outside limits");
  return QObject::tr("Centering · No correction");
}

// Display feedback only. A steering input cannot select or confirm a branch.
class SplitTug {
public:
  void setCue(const QJsonObject &health, double age) {
    const auto cue = health.value("junction").toObject();
    const auto kind = cue.value("kind").toString();
    const auto next = (kind == "fork" || kind == "exit") ? junctionHint(health, age) : QString();
    if (next != hint) {
      reset();
      hint = next;
    }
  }

  void reset() { *this = SplitTug{}; }

  void sample(double stamp, bool valid, bool pressed, double torque) {
    if (hint.isEmpty()) return;
    if (!valid || !std::isfinite(stamp) || !std::isfinite(torque) || stamp <= 0. ||
        stamp < previous || (previous > 0. && stamp - previous > .15)) {
      reset();
      return;
    }
    if (stamp == previous) return;
    previous = stamp;
    // Display-only Camry input. Require neutral, a short same-direction
    // pulse on at least two UI samples, then a return to neutral.
    const double magnitude = std::abs(torque);
    if (!pressed && magnitude <= 25.) {
      if (direction && sustained && stamp - start >= .09 && stamp - start <= .45) {
        seen = direction;
        until = stamp + 1.5;
      }
      armed = true;
      direction = 0;
      sustained = false;
      return;
    }
    if (!armed) return;
    const int sign = (torque > 0.) - (torque < 0.);
    const bool pulse = pressed || magnitude >= 60.;
    if (!direction && !pulse) return;
    if (!direction) {
      direction = sign;
      start = stamp;
      seen = 0;
    } else if (pulse && stamp - start >= .03) {
      sustained = true;
    }
    if (!sign || sign != direction || stamp - start > .45) {
      direction = 0;
      armed = sustained = false;
    }
  }

  QString acknowledgement() const {
    if (hint.isEmpty() || !seen || previous >= until) return {};
    return seen > 0 ? QObject::tr("Left tug detected · Steer manually")
                    : QObject::tr("Right tug detected · Steer manually");
  }

private:
  QString hint;
  double start = 0., previous = 0., until = 0.;
  int direction = 0, seen = 0;
  bool armed = false, sustained = false;
};
