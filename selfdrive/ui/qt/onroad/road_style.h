#pragma once

#include <algorithm>
#include <cmath>

#include <QPainter>
#include <QPainterPath>
#include <QVarLengthArray>

namespace road {
enum class Style { Classic, Rainbow, Rage };
enum class Guide { Normal, LeftLine, RightLine, Split };

inline QColor laneColor(int index, float probability, Guide guide) {
  const bool inner = index == 1 || index == 2;
  const bool single = (index == 1 && guide == Guide::LeftLine) || (index == 2 && guide == Guide::RightLine);
  QColor color = single ? QColor(35, 149, 255) : inner && guide == Guide::Split ? QColor(255, 218, 38) : QColor(29, 255, 128);
  const float strength = std::isfinite(probability) ? std::clamp(probability, 0.f, 1.f) : 0.f;
  color.setAlphaF(strength * (inner ? .96 : .55));
  return color;
}

// Advance once per camera draw, independently of vertex count. No timer or
// frame sequence is needed. Do not animate across a pause in the stream.
struct Motion {
  double last = 0., phase = 0.;
  double advance(double now, double speed) {
    const double dt = now-last;
    last = now;
    if (dt > 0. && dt <= .2 && std::isfinite(speed) && speed > .1) {
      phase = std::fmod(phase + dt * std::min(speed/18., 1.5), 1.);
    }
    return phase;
  }
};

// update_line_data orders the right edge far to near and the left near to far.
// All artwork follows these same projected edges, including on a bend.
class Surface {
public:
  Surface(const QPolygonF &path, int height) : path(path), count(path.size()/2) {
    bottom = std::min(double(height), at(0, .5).y());
    top = std::max(0., at(count-1, .5).y());
  }

  void paint(QPainter &p, Style style, double phase) const {
    if (bottom <= top + 1.) return;
    p.save();
    p.setPen(Qt::NoPen);
    if (style == Style::Rainbow) {
      rainbow(p, phase);
    } else {
      fire(p, phase);
    }
    p.restore();
  }

private:
  QPointF at(int i, double u) const {
    const QPointF &left = path[count+i], &right = path[count-i-1];
    return left + u*(right-left);
  }

  QPointF point(double u, double distance) const {
    const double y = bottom - (bottom-top)*distance;
    for (int i = 1; i < count; ++i) {
      const double end = at(i, .5).y();
      if (end <= y) {
        const double start = at(i-1, .5).y();
        const double fraction = (start-y) / std::max(.001, start-end);
        return at(i-1, u) + fraction*(at(i, u)-at(i-1, u));
      }
    }
    return at(count-1, u);
  }

  void rainbow(QPainter &p, double phase) const {
    static const QColor spectrum[] = {
      QColor(255, 29, 108), QColor(255, 104, 19), QColor(255, 226, 35), QColor(39, 246, 121),
      QColor(0, 223, 255), QColor(68, 99, 255), QColor(191, 57, 255)
    };
    constexpr int bands = std::size(spectrum);
    QVarLengthArray<QPointF, 66> strip(2*count);
    for (int band = 0; band < bands; ++band) {
      for (int i = 0; i < count; ++i) {
        strip[i] = at(i, double(band)/bands);
        strip[2*count-i-1] = at(i, double(band+1)/bands);
      }
      QColor color = spectrum[band];
      QLinearGradient ink(0, bottom, 0, top);
      color.setAlpha(178);
      ink.setColorAt(0., color);
      color.setAlpha(142);
      ink.setColorAt(.62, color);
      color.setAlpha(28);
      ink.setColorAt(1., color);
      p.setBrush(ink);
      p.drawPolygon(strip.constData(), strip.size());
    }
    // Project the moving transverse seams in one batch.
    QLineF seams[10];
    for (int i = 0; i < 10; ++i) {
      const double d = (i + phase) / 10.;
      seams[i] = QLineF(point(0., .94*(1.-d*d)), point(1., .94*(1.-d*d)));
    }
    p.setPen(QPen(QColor(248, 249, 255, 88), 1.8));
    p.drawLines(seams, 10);
  }

  void fire(QPainter &p, double phase) const {
    QLinearGradient heat(0, bottom, 0, top);
    heat.setColorAt(0., QColor(255, 94, 0, 144));
    heat.setColorAt(.45, QColor(255, 33, 28, 150));
    heat.setColorAt(.80, QColor(214, 12, 91, 112));
    heat.setColorAt(1., QColor(97, 14, 154, 26));
    p.setBrush(heat);
    p.drawPolygon(path);

    QPainterPath mask;
    mask.addPolygon(path);
    p.setClipPath(mask, Qt::IntersectClip);
    QPainterPath flames, cores;
    constexpr double tau = 6.283185307179586;
    for (int i = 0; i < 9; ++i) {
      const double u = (i+.5)/9.;
      const double wave = std::sin(tau*phase + 2.4*i);
      const double length = .34 + .44*std::abs(2.*u-1.) + .1*wave + .08*std::sin(4.3*i);
      const double drift = .042*std::cos(tau*phase + 3.5*i);
      auto plume = [&](QPainterPath &shape, double half, double rise) {
        shape.moveTo(point(u-half, 0.));
        shape.cubicTo(point(u-half, .36*rise), point(u+drift, .47*rise), point(u-drift, rise));
        shape.cubicTo(point(u+half+drift, .58*rise), point(u+.5*half, .39*rise), point(u+half, 0.));
        shape.closeSubpath();
      };
      plume(flames, .055, length);
      plume(cores, .032, .58*length);
    }
    QLinearGradient ember(0, bottom, 0, top);
    ember.setColorAt(0., QColor(255, 205, 35, 180));
    ember.setColorAt(.48, QColor(255, 100, 9, 174));
    ember.setColorAt(.9, QColor(255, 48, 26, 55));
    p.fillPath(flames, ember);
    p.fillPath(cores, QColor(255, 237, 130, 120));
  }

  const QPolygonF &path;
  const int count;
  double bottom, top;
};

inline void draw(QPainter &p, const QPolygonF &path, int height, Style style, double phase) {
  if (style != Style::Classic && path.size() >= 4 && path.size()%2 == 0) {
    Surface(path, height).paint(p, style, phase);
  }
}
}  // namespace road
