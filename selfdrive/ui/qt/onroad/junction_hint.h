#pragma once
#include <QString>
#include <QJsonObject>
#include <QObject>

// The hint is navigation information. There is no automatic branch selection.
inline QString junctionHint(const QJsonObject &health, double age) {
  if (!(age >= 0. && age <= 1.5 && health.value("onroad").toBool())) return {};
  const auto cue = health.value("junction").toObject();
  const auto kind = cue.value("kind").toString();
  const auto source = cue.value("source").toString();
  if (source == "offline" && kind == "fork") return QObject::tr("Possible split · Choose your lane");
  if (source != "route") return {};
  if (kind == "merge") return QObject::tr("Merge ahead · Check traffic");
  if (kind != "fork" && kind != "exit") return {};
  const auto side = cue.value("side").toString();
  if (side == "right") return QObject::tr("Route right · Steer manually");
  if (side == "left") return QObject::tr("Route left · Steer manually");
  return QObject::tr("Split ahead · Choose your lane");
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
