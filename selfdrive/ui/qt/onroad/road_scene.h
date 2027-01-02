#pragma once

#include <array>
#include <optional>
#include <cstdint>
#include <QPolygonF>
#include "selfdrive/ui/qt/onroad/road_style.h"
#include "selfdrive/ui/qt/onroad/view_selector.h"

class UIState;

namespace lcd {
// Horizontal coordinates in metres, forward and right, from modelV2.
// No screen coordinates, invented lanes, or sample objects in the live scene.
struct Boundary {
  QPolygonF points;
  float strength = 0;
};

struct Vehicle {
  double gap, right;
  bool lead;
};

struct RoadScene {
  QPolygonF path;
  std::array<Boundary, 4> lanes;
  std::array<Boundary, 2> edges;
  QVector<Vehicle> traffic;
  road::Style style = road::Style::Classic;
  road::Guide guide = road::Guide::Normal;
  double halfWidth = .89;
  bool lateral = false, metric = false, brake = false, leadMetrics = false;
  std::array<bool, 2> blind{}, signal{};
  double distance = 0, time = 0;
};

struct Travel {
  double last = 0, distance = 0;
  double advance(double seconds, double speed) {
    const double dt = seconds - last;
    if (last > 0 && dt > 0 && dt < .25 && speed > 0 && speed < 100)
      distance = std::fmod(distance + dt * speed, 6.);
    last = seconds;
    return distance;
  }
};

bool fresh(const UIState &s, const char *service, uint64_t now);
std::optional<RoadScene> readScene(const UIState &s, road::Guide guide, uint64_t now);
void drawScene(QPainter &p, const Layout &layout, const RoadScene &scene);
}  // namespace lcd
