#pragma once
#include <QPainter>
#include <cmath>

// Camera-space overlay only. The apex and lower edge stay fixed. A slow
// highlight traverses the side rails; the central warning never pulses.
inline void drawRageMarker(QPainter &p, double x, double y, double size,
                            QColor fill, double seconds, bool adjacent) {
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.translate(x,y);
  p.scale(size,size);
  const QColor shell("#090e1c");
  const bool animate = !adjacent && fill.alpha()<100;
  const double phase = animate ? .5-.5*std::cos(seconds*1.26) : .5;
  const QPolygonF outline({{0,-.10},{1.54,1.08},{.67,1.08},{.48,.96},
                            {-.48,.96},{-.67,1.08},{-1.54,1.08}});
  p.setPen(QPen(QColor("#f9e982"),.04,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
  p.setBrush(shell);
  p.drawPolygon(outline);
  QPolygonF core({{0,.06},{1.11,.91},{.66,.91},{.48,.80},{-.48,.80},{-.66,.91},{-1.11,.91}});
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(218,202,37));
  p.drawPolygon(core);
  p.setBrush(fill);
  p.drawPolygon(core);
  if (!adjacent && fill.alpha()<100) {
    for (int side : {-1,1}) {
      p.save();
      p.scale(side,1.);
      QLinearGradient rail(.05,0,1.35,1);
      rail.setColorAt(0,QColor("#ff548b"));
      rail.setColorAt(.24,QColor("#ffb858"));
      rail.setColorAt(.44,QColor("#daff74"));
      rail.setColorAt(.66,QColor("#45ffe8"));
      rail.setColorAt(.83,QColor("#60a7ff"));
      rail.setColorAt(1,QColor("#b581ff"));
      p.setPen(QPen(rail,.065,Qt::SolidLine,Qt::FlatCap));
      p.drawLine(QPointF(.09,.035),QPointF(1.34,.995));
      const double u=.16+phase*.70;
      p.setPen(QPen(QColor(255,255,255,210),.048,Qt::SolidLine,Qt::RoundCap));
      p.drawLine(QPointF(u,.768*u-.034),QPointF(u+.22,.768*(u+.22)-.034));
      p.restore();
    }
  }
  // Split optical aperture with a high-contrast, fixed center.
  p.setPen(Qt::NoPen);
  p.setBrush(shell);
  p.drawPolygon(QPolygonF({{-.46,.61},{0,.36},{.46,.61},{0,.77}}));
  p.setBrush(QColor("#f4fffa"));
  p.drawPolygon(QPolygonF({{-.14,.59},{0,.46},{.14,.59},{0,.70}}));
  p.restore();
}
