#include "selfdrive/ui/qt/onroad/road_scene.h"

#include "selfdrive/ui/ui.h"
#include <algorithm>
#include <cmath>
#include <QPainterPath>

namespace lcd {
namespace {
// Perspective camera behind the rear axle. Each face, lamp and shadow of the
// sedan is projected in the same world coordinates as the road and traffic.
struct Projection {
  double cx, horizon, focal;
  double scale(double x) const { return focal / (9. + x); }
  QPointF operator()(double x, double y, double z = 0) const {
    return {cx + y * scale(x), horizon + (3.45 - z) * scale(x)};
  }
};

QLinearGradient fade(double top, double bottom, QColor a, QColor b) {
  QLinearGradient gradient(0, top, 0, bottom);
  gradient.setColorAt(0, a);
  gradient.setColorAt(1, b);
  return gradient;
}

void halo(QPainter &p, QPointF center, double rx, double ry, QColor color) {
  p.save();
  p.translate(center);
  p.scale(rx, ry);
  QRadialGradient glow(0, 0, 1);
  glow.setColorAt(0, color);
  color.setAlpha(0);
  glow.setColorAt(1, color);
  p.setBrush(glow);
  p.drawEllipse(QPointF(), 1, 1);
  p.restore();
}

void sedan(QPainter &p, const Projection &project, const RoadScene &s, double x, double y, bool ego) {
  const double unit = project.scale(x);
  const auto at = [&](double forward, double right, double height) {
    return project(x + forward, y + right, height);
  };
  const QPointF rear = at(0, 0, 0);
  const auto face = [&](const QBrush &paint, std::initializer_list<QPointF> points) {
    p.setBrush(paint);
    p.drawPolygon(points.begin(), int(points.size()));
  };
  const auto body = [&](const QBrush &paint, double front, double fw, double fh,
                        double back, double bw, double bh) {
    face(paint, {at(front,-fw,fh), at(front,fw,fh), at(back,bw,bh), at(back,-bw,bh)});
  };
  const QColor white(ego ? "#f4fbff" : "#acc6de");
  const QColor steel(ego ? "#819ebd" : "#49627f");
  const QColor glass("#0c1d34");
  const QColor rubber("#030817");
  const auto paint = fade(at(1.55,0,1.5).y(), rear.y(), white, steel);
  halo(p, rear, 1.92*unit, .32*unit, QColor(0, 5, 19, 245));
  body(QColor(2,9,21,180), 4.65, .99, 0, -.1, 1.01, 0);
  for (int side : {-1, 1}) {
    auto a = [&](double u, double v, double z) { return at(u, side*v, z); };
    const int i = side > 0;
    if (ego && s.blind[i]) {
      halo(p, a(.25,1.38,.65), .64*unit, 1.2*unit, QColor(255,57,65,150));
      for (int n = 0; n < 3; ++n) {
        const double u = n*1.07 - .5;
        auto arc = [&](double f, double r) { return a(f, 1.31+.08*std::pow(f-1.,2)+r, 0); };
        face(QColor("#ff6c63"), {arc(u,0),arc(u,.085),arc(u+.84,.085),arc(u+.84,0)});
      }
    }
    face(rubber, {a(.08,.69,0),a(.08,.91,0),a(.08,.91,.5),a(.08,.69,.5)});
    face(steel, {a(.05,.89,.28),a(4.42,.89,.28),a(4.28,.90,.81),a(.42,.96,1.01)});
    face(glass, {a(.48,.9,1),a(1.56,.68,1.47),a(3.05,.64,1.46),a(3.96,.89,.91)});
    face(white, {a(2.29,.74,1),a(2.35,1.05,1.02),a(2.49,1.08,1.09),a(2.53,.76,1.12)});
    face(glass, {a(2.29,.74,1),a(2.35,1.05,1.02),a(2.37,1.03,1.065),a(2.33,.79,1.04)});
  }
  body(paint, 4.58,.81,.76, 3.76,.88,.96);
  body(glass, 3.91,.82,.92, 2.89,.64,1.46);
  body(paint, 3.1,.67,1.46, 1.46,.7,1.51);
  body(glass, 2.76,.56,1.51, 1.72,.6,1.53);
  face(QColor("#344e70"), {at(2.66,-.54,1.52),at(2.66,.43,1.52),at(1.79,-.14,1.53),at(1.79,-.54,1.53)});
  body(paint, 1.5,.71,1.51, .31,.93,.94);
  auto window = fade(at(1.46,0,1.48).y(), at(.48,0,1.01).y(), QColor("#476986"), glass);
  body(window, 1.44,.65,1.48, .55,.798,1.015);
  face(QColor(185,221,255,78), {at(1.43,-.64,1.46),at(1.43,-.41,1.46),at(.6,-.69,1.04),at(.6,-.77,1.04)});
  if (ego) {
    // Reflections on the rear glass and pearl shoulder creases.
    face(QColor(142,182,211,48), {at(1.43,-.25,1.46),at(1.43,.58,1.46),at(1.28,.64,1.4),at(.63,-.48,1.053)});
    for (int i = 1; i < 6; ++i) {
      const double u = i/6.;
      body(QColor(192,221,242,36), .55+.89*u,.79-.15*u,1.02+.46*u,
           .55+.89*u,.79-.15*u,1.015+.46*u);
    }
    face(steel, {at(1.8,0,1.52),at(1.56,-.04,1.52),at(1.5,0,1.595),at(1.56,.04,1.52)});
    for (int side : {-1,1}) {
      face(QColor(96,128,168,122), {at(1.43,.66*side,1.48),at(.55,.81*side,1.015),
                                   at(.13,.9*side,.95),at(.48,.9*side,1.04)});
    }
  }
  body(paint, .6,.89,1.025, 0,.90,.91);

  // Rounded trunk, continuous shoulder line and dark lower valance.
  QPainterPath trunk;
  trunk.moveTo(at(0,-.9,.92));
  trunk.quadTo(at(0,0,.985),at(0,.9,.92));
  trunk.cubicTo(at(0,.95,.88),at(0,.96,.39),at(0,.81,.22));
  trunk.quadTo(at(0,0,.15),at(0,-.81,.22));
  trunk.cubicTo(at(0,-.96,.39),at(0,-.95,.88),at(0,-.9,.92));
  auto finish = fade(at(0,0,.94).y(), at(0,0,.18).y(), white, steel);
  finish.setColorAt(.18, steel);
  finish.setColorAt(.65, ego ? QColor("#d5e4f4") : QColor("#6a89ac"));
  p.fillPath(trunk, finish);
  if (ego) {
    body(QColor("#627c98"), 0,.86,.91, 0,.87,.881);
    body(white, 0,.85,.921, 0,.86,.905);
    body(QColor("#edf5ff"), 0,.71,.395, 0,.76,.376);
  }
  body(glass, 0,.89,.86, 0,.69,.65);
  body(glass, 0,.79,.35, 0,.68,.19);
  body(rubber, 0,.27,.60, 0,.23,.40);
  body(ego ? QColor("#20374e") : QColor("#b2c8db"), 0,.242,.575, 0,.212,.432);
  if (ego) {
    face(QColor("#86eadf"),{at(0,-.12,.472),at(0,0,.552),at(0,.12,.472),at(0,.08,.472),at(0,0,.522),at(0,-.08,.472)});
    face(QColor("#9ac9ff"),{at(0,-.045,.472),at(0,0,.503),at(0,.045,.472)});
  }
  face(white, {at(0,-.09,.765),at(0,0,.85),at(0,.09,.765),at(0,0,.80)});
  for (int side : {-1,1}) {
    auto a = [&](double v, double z) { return at(0, side*v, z); };
    const bool signal = ego && s.signal[side>0] && std::fmod(s.time, .8) < .42;
    const QColor lamp(signal ? "#ffb627" : "#ff3353");
    if (ego) halo(p, a(.63,.763), unit*.73, unit*(s.brake ? .30 : .17),
                  QColor(lamp.red(),lamp.green(),lamp.blue(),s.brake || signal ? 245 : 140));
    face(lamp,{a(.903,.85),a(.26,.77),a(.36,.697),a(.74,.68),a(.88,.75)});
    face(QColor("#fff3e4"),{a(.85,.827),a(.34,.758),a(.37,.739),a(.81,.79)});
    if (ego) {
      face(QColor("#ca2c49"),{a(.86,.446),a(.67,.422),a(.68,.395),a(.855,.414)});
      face(steel,{a(.75,.327),a(.48,.307),a(.53,.249),a(.71,.259)});
      face(rubber,{a(.707,.305),a(.55,.296),a(.56,.269),a(.69,.271)});
    }
  }
  if (ego && s.brake) {
    body(QColor("#ff2038"), .61,.28,1.075, .61,.28,1.03);
    halo(p, rear, 1.4*unit, .24*unit, QColor(255,30,57,170));
  }
}

QPolygonF strip(const Projection &cam, const QPolygonF &points, double halfWidth, bool extend) {
  QPolygonF result;
  if (points.size() < 2) return result;
  const bool near = extend && points.first().x() < 2;
  result.reserve(2 * (points.size() + int(near)));
  // Match the camera surface's winding so both views can use the same road styles.
  for (auto it = points.crbegin(); it != points.crend(); ++it)
    result << cam(it->x()+3.7, it->y()+halfWidth);
  if (near) {
    result << cam(-3.5, points.first().y()+halfWidth) << cam(-3.5, points.first().y()-halfWidth);
  }
  for (const auto &v : points) result << cam(v.x()+3.7, v.y()-halfWidth);
  return result;
}

void surface(QPainter &p, const Projection &cam, const RoadScene &s, int h) {
  const auto &left = s.edges[0], &right = s.edges[1];
  if (left.strength >= .55 && right.strength >= .55) {
    QPolygonF asphalt;
    for (int i = 0; i < std::min(left.points.size(),right.points.size()); ++i) {
      const auto a = left.points[i], b = right.points[i];
      const double width = b.y()-a.y();
      if (std::abs(a.x()-b.x()) > .5 || width < 2.5 || width > 26) break;
      asphalt.prepend(cam(a.x()+3.7, a.y()));
      asphalt.append(cam(b.x()+3.7, b.y()));
    }
    if (asphalt.size() >= 6) {
      p.setBrush(fade(cam.horizon, h*.67, QColor(92,124,159,110), QColor(31,59,91,0)));
      p.drawPolygon(asphalt);
    }
  }
  for (const auto &edge : s.edges) {
    if (edge.strength < .15) continue;
    p.setBrush(QColor(156, 198, 243, int(166*edge.strength)));
    p.drawPolygon(strip(cam, edge.points, .07, true));
  }
  const auto ribbon = strip(cam, s.path, s.halfWidth, false);
  if (s.style == road::Style::Classic) {
    const QColor blue = s.lateral ? QColor(46,179,255,192) : QColor(148,176,209,105);
    auto ink = fade(cam.horizon, h*.76, QColor(75,149,255,8), QColor(102,225,255,12));
    ink.setColorAt(.44, blue);
    p.setBrush(ink);
    p.drawPolygon(ribbon);
  } else {
    road::draw(p, ribbon, h, s.style, s.distance/6.);
  }
  for (int i = 0; i < 4; ++i) {
    const auto &lane = s.lanes[i];
    if (lane.strength < .15) continue;
    const bool inner = i == 1 || i == 2;
    QColor color = road::laneColor(i, lane.strength, s.guide);
    if (!inner || s.guide == road::Guide::Normal) {
      const auto alpha = color.alpha();
      color = inner && s.lateral ? QColor("#7ceee8") : QColor("#ddeaff");
      color.setAlpha(alpha);
    }
    if (inner) {
      p.setBrush(QColor(color.red(), color.green(), color.blue(), color.alpha()/7));
      p.drawPolygon(strip(cam, lane.points, .14, true));
    }
    p.setBrush(color);
    p.drawPolygon(strip(cam, lane.points, inner ? .046 : .036, true));
  }
}

void traffic(QPainter &p, const Projection &cam, const RoadScene &s, bool inset) {
  for (const auto &v : s.traffic) {
    const double x = v.gap+4.5, u = cam.scale(x);
    if (v.lead) halo(p, cam(x,v.right), 2.15*u, .38*u, QColor(87,216,255,190));
    sedan(p, cam, s, x, v.right, false);
    if (!v.lead) continue;
    const auto point = cam(x, v.right, 1.7);
    const double r = std::clamp(.52*u, inset ? 8. : 13., inset ? 15. : 27.);
    p.save();
    p.translate(point.x(), point.y()-r*.25);
    p.setBrush(QColor("#8af5ff"));
    p.drawPolygon(QPolygonF({{-r,-r*.75},{0,-r*.55},{r,-r*.75},{0,0}}));
    if (s.leadMetrics && !inset) {
      QFont face("Inter");
      face.setWeight(QFont::DemiBold);
      face.setPixelSize(29);
      p.setFont(face);
      const bool nearSpeed = point.y()-2*r < 365 && std::abs(point.x()-cam.cx) < 230;
      const QRectF badge(nearSpeed ? 55 : -65, nearSpeed ? -r : -r-48, 130, 44);
      p.setBrush(QColor(9,24,44,220));
      p.drawRoundedRect(badge,14,14);
      p.setPen(QColor("#cffaff"));
      p.drawText(badge, Qt::AlignCenter, QString::number(qRound(v.gap*(s.metric ? 1 : 3.28084))) + (s.metric ? " m" : " ft"));
    }
    p.restore();
  }
}
QPolygonF samples(const cereal::XYZTData::Reader &line) {
  const auto xs = line.getX(), ys = line.getY();
  QPolygonF result;
  if (xs.size() != ys.size() || xs.size() != 33) return result;
  result.reserve(xs.size());
  for (unsigned i = 0; i < xs.size(); ++i) {
    const double x = xs[i], y = ys[i];
    if (!std::isfinite(x) || !std::isfinite(y)) return {};
    if (x > 130 || std::abs(y) > 45) break;
    if (x < 0 || (!result.isEmpty() && x <= result.last().x())) continue;
    result << QPointF(x,y);
  }
  return result;
}
}  // namespace

bool fresh(const UIState &s, const char *service, uint64_t now) {
  const auto &sm = *s.sm;
  const uint64_t stamp = sm[service].getLogMonoTime();
  return sm.alive(service) && sm.valid(service) && sm.rcv_frame(service) > s.scene.started_frame &&
         stamp && stamp <= now && now-stamp <= 250000000ULL;
}

std::optional<RoadScene> readScene(const UIState &s, road::Guide guide, uint64_t now) {
  const auto &scene = s.scene;
  if (!scene.started || !fresh(s,"modelV2",now) || !fresh(s,"carState",now)) return std::nullopt;
  const auto &sm = *s.sm;
  const auto car = sm["carState"].getCarState();
  if (!car.getCanValid() || !std::isfinite(car.getVEgo())) return std::nullopt;

  // All three sets of points come from one model publication.
  const auto model = sm["modelV2"].getModelV2();
  RoadScene result;
  result.path = samples(model.getPosition());
  if (result.path.size() < 2) return std::nullopt;
  const auto lanes = model.getLaneLines(), edges = model.getRoadEdges();
  const auto probs = model.getLaneLineProbs(), stds = model.getRoadEdgeStds();
  for (unsigned i = 0; i < result.lanes.size() && i < lanes.size() && i < probs.size(); ++i) {
    if (probs[i] >= .15f && probs[i] <= 1) result.lanes[i] = {samples(lanes[i]), probs[i]};
  }
  for (unsigned i = 0; i < result.edges.size() && i < edges.size() && i < stds.size(); ++i) {
    if (stds[i] >= 0 && stds[i] <= .85f) result.edges[i] = {samples(edges[i]), 1-stds[i]};
  }
  if (!scene.hide_lead_marker && fresh(s,"radarState",now)) {
    const auto radar = sm["radarState"].getRadarState();
    auto add = [&](const cereal::RadarState::LeadData::Reader &lead, bool primary) {
      const double x = lead.getDRel(), y = -lead.getYRel();
      if (!lead.getStatus() || !(x > 0 && x <= 110 && std::abs(y) <= 10)) return;
      for (auto v : result.traffic) {
        if (std::abs(x-v.gap) < 2 && std::abs(y-v.right) < 1.5) return;
      }
      result.traffic.push_back({x, y, primary});
    };
    add(radar.getLeadOne(), true);
    if (result.traffic.isEmpty()) add(radar.getLeadTwo(), true);
    add(radar.getLeadLeft(), false);
    add(radar.getLeadRight(), false);
    std::sort(result.traffic.begin(), result.traffic.end(), [](Vehicle a, Vehicle b) { return a.gap > b.gap; });
  }
  result.guide = guide;
  result.style = scene.frogpilot_toggles.value("rage_road").toBool() ? road::Style::Rage :
                 scene.rainbow_path ? road::Style::Rainbow : road::Style::Classic;
  if (scene.model_ui && scene.path_width > 0 && scene.path_width <= 2) result.halfWidth = scene.path_width;
  result.time = now*1e-9;
  result.metric = scene.is_metric;
  result.leadMetrics = scene.lead_metrics;
  result.lateral = fresh(s,"carControl",now) && sm["carControl"].getCarControl().getLatActive();
  result.brake = car.getBrakePressed();
  result.signal = {car.getLeftBlinker(), car.getRightBlinker()};
  result.blind = {car.getLeftBlindspot(), car.getRightBlindspot()};
  return result;
}

void drawScene(QPainter &p, const Layout &layout, const RoadScene &s) {
  if (layout.scene.isEmpty()) return;
  p.save();
  p.translate(layout.scene.topLeft());
  const bool inset = layout.view == View::Inset;
  const int w = layout.scene.width(), h = layout.scene.height();
  const int horizon = qRound(h*(inset ? .16 : layout.view == View::Model ? .34 : .23));
  const Projection cam{w/2., double(horizon), (h*(inset ? .87 : .81)-horizon)*9/3.45};
  const QRect rect(0,0,w,h);
  QPainterPath glass;
  if (inset) {
    glass.addRoundedRect(rect.adjusted(1,1,-1,-1), 28, 28);
    p.setClipPath(glass, Qt::IntersectClip);
  } else {
    p.setClipRect(rect, Qt::IntersectClip);
  }
  p.setPen(Qt::NoPen);
  auto sky = fade(0, horizon, QColor("#070e1d"), QColor("#42668e"));
  sky.setColorAt(.64, QColor("#102441"));
  p.fillRect(0,0,w,horizon,sky);
  p.fillRect(0,horizon,w,h-horizon,fade(horizon,h,QColor("#253d5e"),QColor("#060c1a")));
  halo(p, {cam.cx,cam.horizon}, .64*w, .135*h, QColor(105,195,255,115));

  // Motion cues on the ground plane, separate from the measured road markings.
  p.setPen(QPen(QColor(165,212,255,22), 1.5));
  for (int j = -10; j <= 10; ++j) p.drawLine(cam(-4,j*3), cam(95,j*3));
  for (double x = 60-s.distance; x > -4; x -= 6) p.drawLine(cam(x,-35),cam(x,35));
  p.setPen(Qt::NoPen);
  surface(p,cam,s,h);
  traffic(p,cam,s,inset);
  sedan(p,cam,s,0,0,true);
  if (inset) {
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(172,221,255,205), 5));
    p.drawPath(glass);
  } else if (layout.view == View::Split) {
    p.fillRect(0,0,5,h,QColor("#0a1222"));
    p.fillRect(5,0,2,h,QColor(132,206,250,100));
  }
  p.restore();
}
}  // namespace lcd
