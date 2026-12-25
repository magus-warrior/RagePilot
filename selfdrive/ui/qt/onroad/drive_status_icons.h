#pragma once

#include <optional>

#include <QJsonObject>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QPixmapCache>

#include "selfdrive/ui/qt/onroad/junction_hint.h"
#include "selfdrive/ui/qt/onroad/road_style.h"

namespace drive_status {
inline float confidenceFloor(const QJsonObject &status) {
  return laneConfidencePercent(status) / 100.f;
}

enum class Lane { Unknown, Off, Standby, Checking, Correcting, Paused, Weak, Limited, LeftGap, RightGap };
enum class Speed { Unknown, Off, Cruise, Lead };

inline Lane laneState(const QJsonObject &s, double age, bool valid, bool lateral) {
  if (!valid || !(age >= 0. && age <= 1.25) || !s.value("path_recovery_enabled").isBool()) return Lane::Unknown;
  if (!lateral || !s.value("path_recovery_enabled").toBool()) return Lane::Off;
  const auto condition = s.value("centering_condition").toString();
  const auto state = s.value("path_recovery_state").toString();
  if (condition.isEmpty() || condition == "stale") return Lane::Unknown;
  if (condition == "inactive" || condition == "disabled") return Lane::Off;
  if (condition == "limited") return Lane::Limited;
  if (condition == "left_line" || condition == "right_line") {
    if (state == "confirming") return Lane::Checking;
    if (state == "clearance_ok") return Lane::Standby;
    if (state != "recovering" || !s.value("path_recovery_active").toBool()) return Lane::Paused;
    const double trim = s.value("path_recovery_curvature_delta").toDouble();
    if (condition == "left_line" && trim > 0.) return Lane::LeftGap;
    if (condition == "right_line" && trim < 0.) return Lane::RightGap;
    return Lane::Unknown;
  }
  if (condition == "weak_lines") return Lane::Weak;
  if (condition != "consistent" || state == "gated" || state == "paused") return Lane::Paused;
  if (state == "confirming") return Lane::Checking;
  if ((state == "recovering" || state == "releasing") && s.value("path_recovery_active").toBool() &&
      s.value("path_recovery_curvature_delta").toDouble() != 0.) return Lane::Correcting;
  if (state == "centered_or_recovering" || state == "waiting_for_path_bias") return Lane::Standby;
  return Lane::Unknown;
}

inline Speed speedState(bool valid, bool longitudinal, bool radarFresh, bool lead) {
  if (!valid) return Speed::Unknown;
  if (!longitudinal) return Speed::Off;
  return radarFresh && lead ? Speed::Lead : Speed::Cruise;
}

// Paint is an observation of the two current lane boundaries. Keep it
// independent of the correction icon and the controller's return checks.
inline road::Guide lanePaint(float left, float right, float floor, bool split) {
  using road::Guide;
  if (split) return Guide::Split;
  if (!(left >= 0.f && left <= 1.f && right >= 0.f && right <= 1.f)) return Guide::Normal;
  if (left >= floor && right < floor) return Guide::LeftLine;
  if (right >= floor && left < floor) return Guide::RightLine;
  return Guide::Normal;
}

inline road::Guide laneGuide(const QJsonObject &status, double age, Lane lane, bool split, float left, float right) {
  using road::Guide;
  if (split) return Guide::Split;
  if (!(age >= 0. && age <= 1.25 && status.value("path_recovery_active").toBool())) return Guide::Normal;
  if (lane == Lane::LeftGap) return Guide::LeftLine;
  if (lane == Lane::RightGap) return Guide::RightLine;
  // Return toward a strong line uses the opposite sign from clearance.
  // Use the measured side directly. Never infer it from the turn.
  const auto line = status.value("line_return").toObject();
  if (lane == Lane::Correcting && status.value("centering_reference").toString() == "line_return" &&
      line.value("active").toBool()) {
    const int side = line.value("side").toInt();
    if (side == 1 && left >= .85f && right <= .45f) return Guide::LeftLine;
    if (side == -1 && right >= .85f && left <= .45f) return Guide::RightLine;
  }
  return Guide::Normal;
}

// Use the same square coordinates on a full camera or a split map. Cache the
// small finite set of pairs so UI updates never rebuild unchanged vector art.
inline int iconSize(int width) { return width >= 1400 ? 188 : 160; }

inline std::optional<QPoint> iconPosition(QSize camera, int alertHeight, bool fullMap, bool driverIcon, bool distanceButton) {
  if (fullMap || alertHeight > 256 || camera.width() < 720) return std::nullopt;
  // Leave 12 px above the road-name strip, or the taller lower-left widgets.
  int bottom = 60;
  if (driverIcon) bottom = 252;  // 192 px driver icon with the road-name offset.
  if (distanceButton) bottom = 318;  // 288 px touch area plus the camera margin.
  const int top = camera.height() - iconSize(camera.width()) - qMax(bottom, alertHeight) - 12;
  if (top < 480) return std::nullopt;  // Clear the set speed and posted sign.
  return QPoint(30, top);
}

inline QColor laneInk(Lane lane) {
  if (lane == Lane::Correcting || lane == Lane::LeftGap || lane == Lane::RightGap) return QColor("#51f1a5");
  if (lane == Lane::Paused || lane == Lane::Weak || lane == Lane::Limited) return QColor("#ffc35e");
  if (lane == Lane::Checking) return QColor("#63d6ff");
  return QColor(lane == Lane::Standby ? "#e6f1ff" : "#9aacc3");
}

// Follow the measured lane at a fixed screen height. Do not extrapolate
// beyond the projection or invent a missing boundary.
inline void laneAccent(QPainter &p, const QPolygonF &line, int side, int height, Lane lane) {
  if (lane == Lane::Off || lane == Lane::Unknown || lane == Lane::Standby ||
      (lane == Lane::LeftGap && side > 0) || (lane == Lane::RightGap && side < 0)) return;
  const int count = line.size()/2;
  const auto point = [&](int i) { return (line[count+i]+line[count-i-1])*.5; };
  const double y = height*.73;
  for (int i=1; i<count; ++i) {
    const auto a=point(i-1), b=point(i);
    if (!(a.y()>=y && b.y()<y && a.y()-b.y()>1)) continue;
    const QPointF anchor = a + (b-a)*((a.y()-y)/(a.y()-b.y()));
    if (!std::isfinite(anchor.x())) return;
    p.save();
    p.translate(anchor);
    p.setRenderHint(QPainter::Antialiasing);
    p.scale(-side,1);
    for (bool outline : {true,false}) {
      p.setPen(QPen(outline ? QColor(4,9,23,220) : laneInk(lane), outline ? 10 : 5,
                    Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      if (lane==Lane::Correcting || lane==Lane::LeftGap || lane==Lane::RightGap) {
        p.drawPolyline(QPolygon({{14,-12},{27,0},{14,12}}));
      } else if (lane==Lane::Checking) {
        for (int x : {12,23,34}) p.drawPoint(x,0);
      } else if (lane==Lane::Weak) {
        for (int y : {-13,0,13}) p.drawLine(15,y,23,y);
      } else if (lane==Lane::Limited) {
        p.drawLine(19,-12,19,3);
        p.drawPoint(19,13);
      } else {
        for (int x : {13,24}) p.drawLine(x,-10,x,10);
      }
    }
    p.restore();
    return;
  }
}

inline QString modelCode(QString name) {
  name = name.toLower();
  if (name.contains("macrostiff")) return "MS";
  if (name.contains("watermelon")) return "WM11";
  if (name.contains("pop model")) return "POP2";
  if (name.contains("regret driven")) return "RDF"+name.section(" v",1,1).section(" ",0,0).left(1);
  if (name.contains("north dakota")) return "ND";
  if (name.contains("south carolina")) return "SC";
  return name.isEmpty() ? QStringLiteral("—") : name.left(4).toUpper();
}

inline void tile(QPainter &p, QColor color) {
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(6,13,27,160));
  p.drawRoundedRect(QRectF(4,7,92,86),16,16);
  p.setBrush(Qt::NoBrush);
  p.setPen(QPen(color, 6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  p.drawLine(23,92,77,92);
}

inline void slash(QPainter &p) {
  const auto pen = p.pen();
  p.setPen(QPen(QColor("#081524"), 12, Qt::SolidLine, Qt::RoundCap));
  p.drawLine(24, 76, 76, 24);
  p.setPen(pen);
  p.drawLine(24, 76, 76, 24);
}

inline void unknown(QPainter &p) {
  QPainterPath mark;
  mark.moveTo(40, 41);
  mark.cubicTo(40, 26, 62, 26, 62, 40);
  mark.cubicTo(62, 50, 50, 49, 50, 58);
  p.drawPath(mark);
  p.drawPoint(50, 69);
}

inline void car(QPainter &p, int y) {
  p.save();
  p.translate(50, y);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor("#eef7ff"));
  QPainterPath body;
  body.moveTo(-22, 0);
  body.lineTo(-16, -14);
  body.quadTo(-15, -18, -10, -18);
  body.lineTo(10, -18);
  body.quadTo(15, -18, 16, -14);
  body.lineTo(22, 0);
  body.lineTo(22, 13);
  body.lineTo(-22, 13);
  body.closeSubpath();
  p.drawPath(body);
  for (int sign : {-1, 1}) p.drawRoundedRect(QRectF(17*sign-4, 9, 8, 10), 2, 2);
  p.setBrush(QColor("#081524"));
  p.drawPolygon(QPolygonF({QPointF(-15, -3), QPointF(-11, -13), QPointF(11, -13), QPointF(15, -3)}));
  for (int sign : {-1, 1}) p.drawEllipse(QPointF(14*sign, 5), 3, 3);
  p.restore();
}

inline void drawLane(QPainter &p, Lane lane) {
  if (lane == Lane::LeftGap || lane == Lane::RightGap) {
    // The solid rail is the observed boundary. The arrow points away from it.
    const int side = lane == Lane::LeftGap ? -1 : 1;
    tile(p, QColor("#51f1a5"));
    p.drawLine(50 + side*21, 20, 50 + side*35, 80);
    p.drawLine(50 + side*8, 50, 50 - side*21, 50);
    p.drawPolyline(QPolygon({QPoint(50-side*8, 36), QPoint(50-side*22, 50), QPoint(50-side*8, 64)}));
    return;
  }
  const bool paused = lane == Lane::Paused || lane == Lane::Weak || lane == Lane::Limited;
  const QColor ink = laneInk(lane);
  tile(p, ink);
  for (int side : {-1, 1}) {
    QLineF rail(50 + side*21, 20, 50 + side*35, 80);
    if (lane == Lane::Weak) {
      for (double t : {0., .4, .8}) p.drawLine(rail.pointAt(t), rail.pointAt(t+.2));
    } else {
      p.drawLine(rail);
    }
  }
  if (lane == Lane::Unknown) {
    unknown(p);
  } else if (lane == Lane::Limited) {
    p.drawEllipse(QPoint(50, 50), 18, 18);
    p.drawLine(33, 46, 50, 51);
    p.drawLine(50, 51, 67, 46);
    p.drawLine(50, 51, 50, 67);
  } else if (paused) {
    for (int x : {38, 53}) p.fillRect(QRect(x, 32, 9, 36), ink);
  } else if (lane == Lane::Checking) {
    p.setPen(Qt::NoPen);
    p.setBrush(ink);
    for (int x : {36, 50, 64}) p.drawEllipse(QPoint(x, 50), 5, 5);
  } else if (lane == Lane::Correcting) {
    for (int side : {-1, 1}) {
      p.drawPolyline(QPolygon({QPoint(50+side*17, 38), QPoint(50+side*6, 50), QPoint(50+side*17, 62)}));
    }
  } else if (lane == Lane::Off) {
    slash(p);
  } else {
    car(p, 54);
  }
}

inline void drawSpeed(QPainter &p, Speed speed) {
  const bool off = speed == Speed::Off || speed == Speed::Unknown;
  const QColor ink(off ? "#9aacc3" : "#70caff");
  tile(p, ink);
  if (speed == Speed::Lead) {
    car(p, 39);
    for (int y : {66, 77}) p.drawLine(50-(y-47), y, 50+(y-47), y);
  } else {
    p.drawArc(QRectF(19, 21, 62, 62), -30*16, 240*16);
    if (speed == Speed::Unknown) {
      unknown(p);
      return;
    }
    p.drawLine(50, 58, 65, 39);
    p.setBrush(ink);
    p.drawEllipse(QPoint(50, 58), 4, 4);
    p.drawLine(30, 76, 70, 76);
    if (off) slash(p);
  }
}

inline QString speedName(Speed speed) {
  if (speed == Speed::Lead) return QObject::tr("Speed control active, lead detected");
  if (speed == Speed::Cruise) return QObject::tr("Speed control active");
  if (speed == Speed::Off) return QObject::tr("Speed control off");
  return QObject::tr("Speed control unavailable");
}

inline QPixmap icons(Lane lane, Speed speed, int size, const QString &hint = {}, bool acknowledged = false,
                     const QString &model = {}, int mode = 0, bool recording = false) {
  const QString key = QString("ragepilot-status-%1-%2-%3").arg(int(lane)).arg(int(speed)).arg(size) + (acknowledged ? "-ack-" : "-cue-") + hint + "|" + model + QString::number(mode) + (recording ? "R" : "N");
  QPixmap pair;
  if (QPixmapCache::find(key, &pair)) return pair;
  const int glyph = size >= 180 ? 80 : 68;
  const int rightWidth = 480;
  const int meta = model.isEmpty() ? 0 : 124;
  pair = QPixmap(hint.isEmpty() ? 2*glyph+meta : glyph+rightWidth, hint.isEmpty() ? glyph : size);
  pair.fill(Qt::transparent);
  QPainter p(&pair);
  p.setRenderHint(QPainter::Antialiasing);
  p.save();
  p.translate(0,pair.height()-glyph);
  p.scale(glyph/100., glyph/100.);
  drawLane(p, lane);
  p.restore();
  p.translate(glyph, 0);
  if (hint.isEmpty()) {
    p.save();
    p.scale(glyph/100., glyph/100.);
    drawSpeed(p, speed);
    p.restore();
    if (meta) {
      p.translate(glyph,0);
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(6,13,27,170));
      p.drawRoundedRect(QRectF(4,6,116,glyph-12),12,12);
      QFont f=p.font();
      f.setBold(true);
      f.setPixelSize(26);
      p.setFont(f);
      p.setPen(Qt::white);
      p.drawText(QRect(4,0,90,glyph-3),Qt::AlignCenter,model);
      p.setPen(QPen(QColor("#e3ebff"),2));
      p.setBrush(recording ? QColor("#ff647c") : QColor(Qt::transparent));
      p.drawEllipse(QPoint(103,glyph/2),6,6);
      p.setPen(QPen(QColor(mode==2 ? "#ffc35e" : mode==1 ? "#c896ff" : "#70caff"),4,Qt::SolidLine,Qt::RoundCap));
      for (int n=0;n<=mode;++n) p.drawLine(22+n*28,glyph-9,40+n*28,glyph-9);
    }
  } else {
    // Navigation temporarily replaces only the speed icon. Keep the manual
    // steering instruction visible, even on a split map.
    p.setBrush(QColor(7, 21, 36, 246));
    const QColor accent(acknowledged ? "#51f1a5" : "#70caff");
    p.setPen(QPen(accent, 5));
    p.drawRoundedRect(QRect(5, 5, rightWidth - 10, size - 10), 32, 32);
    const int inset = acknowledged ? 88 : 16;
    if (acknowledged) {
      const int mid = size / 2;
      p.setPen(QPen(accent, 10, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.drawPolyline(QPolygon({QPoint(25, mid), QPoint(43, mid + 18), QPoint(77, mid - 22)}));
    }
    p.setPen(Qt::white);
    QFont font = p.font();
    font.setPixelSize(39);
    font.setBold(true);
    const QString lines = QString(hint).replace(" · ", "\n");
    while (font.pixelSize() > 30 && QFontMetrics(font).size(0, lines).width() > rightWidth - inset - 24)
      font.setPixelSize(font.pixelSize() - 1);
    p.setFont(font);
    p.drawText(QRect(inset, 10, rightWidth - inset - 16, size - 20), Qt::AlignCenter | Qt::TextWordWrap, lines);
  }
  p.end();
  QPixmapCache::insert(key, pair);
  return pair;
}
}  // namespace drive_status
