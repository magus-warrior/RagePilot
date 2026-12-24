#pragma once

#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QRandomGenerator>

#include "selfdrive/ui/qt/onroad/road_style.h"

// Draw only when the parked banner changes. A fixed seed keeps the skyline
// and the stars in place between visits. Release the pixmap on drive start.
inline QPixmap sunsetBanner(road::Style style) {
  QPixmap image(1110, 364);
  QPainter p(&image);
  p.setRenderHint(QPainter::Antialiasing);
  const bool fire = style == road::Style::Rage;
  const QColor hot(fire ? "#ff6331" : "#ff2892");
  const QColor cool(fire ? "#ffaf48" : "#34f6ff");
  const QPointF vanishing(712, 220);
  QLinearGradient sky(0, 0, 0, 220);
  sky.setColorAt(0., QColor("#100931"));
  sky.setColorAt(.42, QColor("#391168"));
  sky.setColorAt(.83, hot);
  sky.setColorAt(1., QColor("#ffb069"));
  p.fillRect(image.rect(), sky);
  QRandomGenerator random(73);
  for (int i = 0; i < 180; ++i) {
    const int x = random.bounded(1110), y = random.bounded(165);
    p.setPen(QColor(221, 222, 255, random.bounded(80, 216)));
    p.drawPoint(x, y);
    if (i%13 == 0) {
      p.drawLine(x-2, y, x+2, y);
      p.drawLine(x, y-3, x, y+3);
    }
  }
  QRadialGradient bloom(712, 139, 277);
  bloom.setColorAt(0., QColor(255, 159, 87, 238));
  bloom.setColorAt(.5, QColor(255, 69, 119, 91));
  bloom.setColorAt(1., Qt::transparent);
  p.fillRect(image.rect(), bloom);
  QLinearGradient disk(0, 24, 0, 213);
  disk.setColorAt(0., QColor("#fffba1"));
  disk.setColorAt(.44, QColor("#ff9b3e"));
  disk.setColorAt(1., QColor("#ff176b"));
  QPainterPath sun;
  sun.addEllipse(QPointF(712, 131), 107, 107);
  p.save();
  p.setClipPath(sun);
  p.fillRect(600, 20, 224, 81, disk);
  for (int i = 0; i < 9; ++i) p.fillRect(600, 103 + 15*i, 224, 13-i, disk);
  p.restore();

  // Distant mountains and a closer stepped city silhouette.
  QPolygonF peaks;
  for (int i = 0; i <= 38; ++i) {
    const int x = i*30, h = random.bounded(20, 122);
    peaks << QPointF(x, 221-h*std::min(1., std::abs(x-712)/205.));
  }
  peaks << QPointF(1140, 225) << QPointF(0, 225);
  p.setPen(QPen(QColor("#ff70cb"), 1.5));
  p.setBrush(QColor("#4e196b"));
  p.drawPolygon(peaks);
  for (int x = 0; x < 1110;) {
    const int width = random.bounded(10, 40);
    const int height = random.bounded(30, 142)*std::min(1., std::abs(x-712)/245.);
    const int y = 220-height;
    p.fillRect(x, y, width, height, QColor("#170d38"));
    p.fillRect(x, y, width, 2, hot);
    if (height > 90) p.fillRect(x+width/2, y-20, 1, 20, cool);
    for (int row = y+7; row < 214; row += 8) {
      for (int col = x+4; col < x+width-3; col += 6) {
        if (random.bounded(5) == 0) p.fillRect(col, row, 3, 3, random.bounded(2) ? hot : cool);
      }
    }
    x += width;
  }
  QLinearGradient ground(0, 220, 0, 364);
  ground.setColorAt(0., QColor("#561275"));
  ground.setColorAt(.35, QColor("#211140"));
  ground.setColorAt(1., QColor("#080a25"));
  p.fillRect(0, 220, 1110, 144, ground);
  p.setPen(QPen(QColor(217, 74, 255, 150), 1.5));
  for (int i = -21; i <= 13; ++i) p.drawLine(vanishing, QPointF(712+84*i, 364));
  for (int i = 0; i < 10; ++i) p.drawLine(0, 220+i*i*2, 1110, 220+i*i*2);
  const QPolygonF path({{718, 220}, {993, 364}, {431, 364}, {706, 220}});
  road::draw(p, path, 364, style, .25);
  for (int i : {-1, 1}) {
    p.setPen(QPen(cool, 3));
    p.drawLine(QPointF(712+i*7, 220), QPointF(712+i*291, 364));
    p.setPen(QPen(hot, 4));
    p.drawLine(QPointF(712+i*9, 220), QPointF(712+i*319, 364));
  }
  return image;
}
