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
