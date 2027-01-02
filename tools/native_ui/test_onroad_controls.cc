#include <QApplication>
#include <QDialog>
#include <QDir>
#include <QFontDatabase>
#include <QFile>
#include <ctime>
#include <QPainter>
#include <QLineEdit>
#include <QListWidget>
#include <QTimer>
#include <QtTest/QTest>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "selfdrive/ui/qt/maps/map_settings.h"
#include "selfdrive/frogpilot/ui/qt/offroad/lane_confidence.h"
#include "selfdrive/frogpilot/ui/qt/offroad/mode_selector.h"
#include "selfdrive/ui/qt/onroad/alerts.h"
#include "selfdrive/ui/qt/onroad/drive_status_icons.h"
#include "selfdrive/ui/qt/onroad/annotated_camera.h"
#include "selfdrive/ui/qt/sidebar.h"
#include "selfdrive/ui/qt/onroad/speed_limit_button.h"
#include "selfdrive/ui/qt/onroad/curve_status.h"
#include "selfdrive/ui/qt/widgets/cameraview.h"

static void check(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}

static void checkSteeringMode() {
  Params params;
  const std::string key = "RagePilotSteeringMode";
  params.remove(key);
  SteeringModeControl control;
  control.resize(1200, control.sizeHint().height());
  control.show();
  QApplication::processEvents();
  const auto buttons = control.findChildren<QPushButton*>();
  check(buttons.size() == 3 && buttons[2]->isChecked() && buttons[2]->text() == "Apex" &&
        params.get(key).empty(), "Apex is the default without writing a preference");
  control.grab().save("steering-mode.png");
  const std::string modes[] = {"solo", "carrot", "apex"};
  for (int i = 0; i < 3; ++i) {
    QTest::mouseClick(buttons[i], Qt::LeftButton);
    check(params.get(key) == modes[i], "Save steering mode");
    SteeringModeControl reopened;
    const auto saved = reopened.findChildren<QPushButton*>();
    for (int j = 0; j < 3; ++j) {
      check(saved[j]->isChecked() == (j == i), "Exactly one steering mode selected");
    }
  }
  control.hide();
  params.put(key, "bad");
  control.show();
  check(buttons[0]->isChecked() && buttons[0]->text() == "Solo", "Invalid steering mode falls back to model only");
  params.remove(key);
}

static long residentKiB() {
  QFile status("/proc/self/status");
  if (status.open(QIODevice::ReadOnly)) {
    for (const auto &line : status.readAll().split('\n')) {
      if (line.startsWith("VmRSS:")) return line.simplified().split(' ')[1].toLong();
    }
  }
  return 0;
}

static void checkRoadStyles() {
  Params params;
  params.put("RainbowPath", "1");
  RoadStyleControl control;
  control.resize(1900, control.sizeHint().height());
  control.show();
  QApplication::processEvents();
  auto buttons = control.findChildren<QPushButton *>();
  check(buttons.size() == 3 && buttons[1]->isChecked(), "Preserve old Rainbow Road preference");
  for (int i = 0; i < 3; ++i) {
    buttons[i]->click();
    QTest::qWait(200);
    check(params.get("RainbowPath") == std::to_string(i), "Persist the road style");
    RoadStyleControl reopened;
    check(reopened.findChildren<QPushButton *>()[i]->isChecked(), "Reload saved road style");
  }
  control.grab().save("road-style.png");
  params.remove("RainbowPath");

  using road::Guide;
  const float floor = drive_status::confidenceFloor(QJsonObject{{"lane_confidence_pct", 60}});
  check(drive_status::lanePaint(.60f, .59f, floor, false) == Guide::LeftLine, "One reliable left line");
  check(drive_status::lanePaint(.45f, .85f, floor, false) == Guide::RightLine, "One reliable right line");
  check(drive_status::lanePaint(.65f, .60f, floor, false) == Guide::Normal &&
        drive_status::lanePaint(.59f, .20f, floor, false) == Guide::Normal, "Both or neither keep normal colors");
  check(drive_status::lanePaint(.90f, NAN, floor, false) == Guide::Normal, "No cue on invalid probability");
  check(drive_status::lanePaint(.90f, .2f, floor, true) == Guide::Split, "Split remains yellow");
  QJsonObject status{{"path_recovery_active", true}, {"centering_reference", "line_return"},
                    {"line_return", QJsonObject{{"active", true}, {"side", 1}}}};
  check(drive_status::laneGuide(status, .1, drive_status::Lane::Correcting, false, .95, .25) == Guide::LeftLine,
        "Line return highlights the trusted boundary");
  check(drive_status::laneGuide(status, 2., drive_status::Lane::Correcting, false, .95, .25) == Guide::Normal,
        "Stale line guidance expires");
  check(drive_status::laneGuide(status, .1, drive_status::Lane::Standby, true, .95, .95) == Guide::Split,
        "Split cue uses both yellow boundaries");
  check(road::laneColor(1, 1., Guide::Normal).green() == 255 &&
        road::laneColor(1, 1., Guide::LeftLine).blue() == 255 &&
        road::laneColor(2, 1., Guide::Split).red() == 255, "Color meanings");
  road::Motion motion;
  motion.advance(10., 20.);
  check(motion.advance(10.05, 0.) == 0., "Stationary animation pauses");
  const auto phase = motion.advance(10.1, 20.);
  check(phase > 0. && motion.advance(20., 20.) == phase, "No animation jump across a paused stream");

  QPolygonF projected;
  for (int i = 0; i < 33; ++i) {
    const double f = i / 32.;
    const double width = 450. - 420.*f;
    const double x = 1080. + 90.*f*f;
    const double y = 1080. - 570.*f;
    projected.prepend(QPointF(x+width, y));
    projected.append(QPointF(x-width, y));
  }
  QImage frame(2160, 1080, QImage::Format_ARGB32_Premultiplied);
  frame.fill(QColor("#242234"));
  const long rss = residentKiB();
  for (auto style : {road::Style::Rainbow, road::Style::Rage}) {
    for (int i = 0; i < 5; ++i) {
      QPainter painter(&frame);
      painter.setRenderHint(QPainter::Antialiasing);
      road::draw(painter, projected, frame.height(), style, .1*i);
    }
    const auto begin = std::clock();
    for (int i = 0; i < 60; ++i) {
      QPainter painter(&frame);
      painter.setRenderHint(QPainter::Antialiasing);
      road::draw(painter, projected, frame.height(), style, i/60.);
    }
    const double ms = 1000. * (std::clock()-begin)/CLOCKS_PER_SEC/60.;
    std::cout << (style == road::Style::Rainbow ? "Rainbow" : "Rage")
              << " painter CPU " << ms << " ms/frame, RSS change " << residentKiB()-rss << " KiB" << std::endl;
    check(frame.pixelColor(25, 25) == QColor("#242234"), "Road paint stays on its projected path");
    check(frame.pixelColor(1080, 1000) != QColor("#242234"), "Road style renders");
    frame.fill(QColor("#242234"));
    {
      QPainter painter(&frame);
      painter.setRenderHint(QPainter::Antialiasing);
      road::draw(painter, projected, frame.height(), style, .4);
    }
    frame.save(style == road::Style::Rainbow ? "rainbow-road.png" : "rage-road.png");
    frame.fill(QColor("#242234"));
  }
}

static void checkLaneConfidence() {
  Params params;
  const std::string key = "RagePilotLaneConfidence";
  params.put(key, "bad");
  LaneConfidenceControl control;
  control.resize(1200, control.sizeHint().height());
  control.show();
  QApplication::processEvents();
  auto *slider = control.findChild<QSlider*>();
  auto *reset = control.findChild<QPushButton*>("resetLaneConfidence");
  check(slider && reset && slider->value() == 90 && slider->minimum() == 60 && slider->maximum() == 90,
        "Lane confidence range and fallback");
  slider->setValue(60);
  check(params.get(key) == "60", "Save lane confidence");
  LaneConfidenceControl again;
  check(again.findChild<QSlider*>()->value() == 60, "Reopen at saved confidence");
  control.grab().save("lane-confidence.png");
  slider->setSliderDown(true);
  slider->setSliderPosition(81);
  check(params.get(key) == "60", "No settings writes during drag");
  slider->setSliderDown(false);
  check(params.get(key) == "81", "Save intermediate percent on release");
  reset->click();
  check(slider->value() == 90 && params.get(key) == "90", "Quick reset to 90 percent");
  check(drive_status::confidenceFloor({{"lane_confidence_pct", 70}}) == .70f &&
        drive_status::confidenceFloor({{"lane_confidence_pct", 60}}) == .60f &&
        drive_status::confidenceFloor({{"lane_confidence_pct", 69}}) == .69f &&
        drive_status::confidenceFloor({{"lane_confidence_pct", 59}}) == .90f &&
        drive_status::confidenceFloor({{"lane_confidence_pct", 91}}) == .90f &&
        drive_status::confidenceFloor({}) == .90f, "HUD respects the controller threshold");
  control.hide();
  params.remove(key);
}

static void checkDriveIcons() {
  using namespace drive_status;
  QJsonObject status{{"path_recovery_enabled", true}, {"path_recovery_active", true},
                     {"path_recovery_curvature_delta", .00004}, {"path_recovery_state", "recovering"},
                     {"centering_condition", "consistent"}};
  check(laneState(status, .1, true, true) == Lane::Correcting, "Show applied correction requests");
  check(laneState(status, .1, true, false) == Lane::Off, "No correction icon with lateral assist off");
  check(laneState(status, .1, false, true) == Lane::Unknown, "Missing controls cannot show correction");
  for (double age : {-1., 1.26}) check(laneState(status, age, true, true) == Lane::Unknown, "Stale steering state");
  for (int side : {-1, 1}) {
    auto gap = status;
    gap["centering_condition"] = side > 0 ? "left_line" : "right_line";
    gap["path_recovery_curvature_delta"] = side * .00004;
    const auto icon = laneState(gap, .1, true, true);
    check(icon == (side > 0 ? Lane::LeftGap : Lane::RightGap), "One line correction direction");
    check(!icons(icon, Speed::Off, 160).isNull(), "One line arrow renders");
    gap["path_recovery_curvature_delta"] = -side * .00004;
    check(laneState(gap, .1, true, true) == Lane::Unknown, "Contradictory direction is not a correction");
  }
  status["path_recovery_curvature_delta"] = 0.;
  check(laneState(status, .1, true, true) != Lane::Correcting, "Zero correction must not show green");
  status["path_recovery_active"] = false;
  status["path_recovery_state"] = "centered_or_recovering";
  check(laneState(status, .1, true, true) == Lane::Standby, "Neutral lane icon");
  status["path_recovery_state"] = "confirming";
  check(laneState(status, .1, true, true) == Lane::Checking, "Confirmation icon");
  status["centering_condition"] = "weak_lines";
  check(laneState(status, .1, true, true) == Lane::Weak, "Dashed lanes for weak lines");
  status["centering_condition"] = "limited";
  check(laneState(status, .1, true, true) == Lane::Limited, "Steering limit icon");
  status["centering_condition"] = "brake";
  check(laneState(status, .1, true, true) == Lane::Paused, "Paused icon");
  check(speedState(true, true, true, true) == Speed::Lead && speedState(true, true, false, true) == Speed::Cruise &&
        speedState(true, false, true, true) == Speed::Off && speedState(false, true, true, true) == Speed::Unknown,
        "Speed icon follows longitudinal engagement and fresh radar");
  check(!iconPosition({1800, 1020}, 380, false, false, false) &&
        !iconPosition({1800, 1020}, 0, true, false, false), "Give alerts and full map priority");
  check(!iconPosition({719, 1020}, 0, false, false, false) &&
        !iconPosition({1800, 890}, 256, false, false, false), "No side clipping or overlap with posted sign");
  for (int width : {720, 750, 940, 1050, 1399, 1400, 1800, 2100}) {
    const QSize camera(width, 1020);
    const int size = iconSize(width);
    const auto pos = iconPosition(camera, 0, false, false, false);
    check(pos && pos->x() == 30 && pos->y() + size == 948, "Align low and leave room for the road name");
    const auto cue = icons(Lane::Standby, Speed::Lead, size, "Route right · Steer manually");
    check(QRect(QPoint(), camera).contains(QRect(*pos, cue.size())), "Route cue fits on split camera");
    for (int alert : {231, 256}) {
      auto above = iconPosition(camera, alert, false, false, false);
      check(above && above->x() == pos->x() && above->y() + size + 12 <= camera.height() - alert,
            "Raise both icons clear of a small alert");
    }
    const auto driver = iconPosition(camera, 0, false, true, false);
    const auto distance = iconPosition(camera, 0, false, true, true);
    check(driver && driver->y() + size < camera.height() - 252 &&
          distance && distance->y() + size < camera.height() - 318, "Clear driver icon and following-distance button");
  }
  QImage samples(832, 820, QImage::Format_RGB32);
  samples.fill(QColor("#283e51"));
  QPainter painter(&samples);
  int i = 0;
  for (Lane lane : {Lane::Correcting, Lane::Standby, Lane::Weak, Lane::Checking, Lane::Limited, Lane::Paused, Lane::Off, Lane::Unknown}) {
    const Speed speed = i < 2 ? Speed::Lead : i < 6 ? Speed::Cruise : i == 6 ? Speed::Off : Speed::Unknown;
    const QPixmap pair = icons(lane, speed, 188);
    check(pair.cacheKey() == icons(lane, speed, 188).cacheKey(), "Reuse rendered icons");
    painter.drawPixmap(12 + (i%2)*416, 8 + (i/2)*205, pair);
    ++i;
  }
  painter.end();
  check(samples.save("drive-icons.png"), "Render the driving icon states");
}

class HudPreview : public AnnotatedCameraWidget {
public:
  HudPreview() : AnnotatedCameraWidget(VISION_STREAM_ROAD) {}
  void checkLayouts(UIState &s, const lcd::RoadScene &roadScene) {
    using lcd::View;
    using lcd::layoutFor;
    const auto camera = QImage(qEnvironmentVariable("TOADPILOT_PREVIEW_FRAME"));
    resize(2100, 1020);
    updateState(0,s);
    check(!viewSelector->isHidden() && viewSelector->choice() == View::Inset, "Default to picture in picture");
    const auto dock = viewSelector->geometry();
    const auto inset = layoutFor(size(), View::Inset, true);
    const auto split = layoutFor(size(), View::Split, true);
    check(rect().contains(inset.scene) && !inset.scene.intersects(dock) && inset.scene.left() > width()/2, "Keep inset clear of the center and dock");
    check(split.scene == QRect(1050,0,1050,1020) && split.cameraShift == -525, "Equal side-by-side panes");
    check(layoutFor({980,1020}, View::Model, true).view == View::Camera, "Return to camera in narrow panes");
    check(layoutFor(size(), View::Split, false).cameraShift == 0, "Unmatched frames must restore the whole camera");
    check(driveLayout(false).scene.isEmpty(), "No 3D when the model is missing");
    updateState(231,s);
    check(viewSelector->isHidden() && driveLayout(true).view == View::Camera, "Reserve all the available space for alerts");
    s.scene.map_open = true;
    updateState(0,s);
    check(viewSelector->isHidden() && driveLayout(true).scene.isEmpty(), "Map takes priority");
    s.scene.map_open = false;
    s.scene.camera_view = 1;
    updateState(0,s);
    check(viewSelector->isHidden() && driveLayout(true).scene.isEmpty(), "Driver stream stays independent");
    s.scene.camera_view = 0;
    s.scene.use_stock_colors = true;
    s.scene.turn_signal_right = false;
    updateState(0,s);

    const auto buttons = viewSelector->findChildren<QAbstractButton *>();
    check(buttons.size() == 4, "Four touch choices");
    const QString preview = QCoreApplication::applicationDirPath() + "/../.native-preview/";
    check(QDir().mkpath(preview), "Native view preview directory");
    const auto before = Params().get("RagePilotSteeringMode");
    for (auto mode : lcd::views) {
      QTest::mouseClick(buttons[int(mode)], Qt::LeftButton);
      lcd::ViewSelector parked(nullptr);
      check(parked.choice() == mode && driveLayout(true).view == mode, "Parked and driving screens must agree after a tap");
      display = layoutFor(size(), View::Camera, true);
      updateFrameMat();
      auto center = s.car_space_transform.map(QPointF(0,0));
      float translation = frame_mat.v[3];
      display = driveLayout(true);
      updateFrameMat();
      check(std::abs((frame_mat.v[3]-translation)*width()/2-display.cameraShift) < .01 &&
            s.car_space_transform.map(QPointF(0,0)) == center + QPointF(display.cameraShift,0),
            "The same translation must reach the GL camera and the calibrated overlays");

      QImage frame(size(), QImage::Format_RGB32);
      const QColor background("#617791");
      frame.fill(background);
      QPainter p(&frame);
      p.setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform | QPainter::TextAntialiasing);
      p.setPen(Qt::NoPen);
      if (!camera.isNull()) {
        const auto crop = size().scaled(camera.size(), Qt::KeepAspectRatio);
        QRect source(QPoint(), crop);
        source.moveCenter(camera.rect().center());
        p.drawImage(rect().translated(display.cameraShift,0), camera, source);
      }
      // Simulated camera-space markings for the illustrative highway photograph.
      auto stripe = [](double side, double half) {
        auto at = [](double v, double y) { return QPointF(1040+v*(y-526)*.79,y); };
        return QPolygonF({at(side+half,575),at(side+half,1020),at(side-half,1020),at(side-half,575)});
      };
      s.scene.track_vertices = stripe(0,.88);
      s.scene.track_edge_vertices = stripe(0,.93);
      for (int i = 0; i < 4; ++i) {
        s.scene.lane_line_vertices[i] = stripe((i-1.5)*3.65,.037);
        s.scene.lane_line_probs[i] = roadScene.lanes[i].strength;
      }
      p.save();
      p.translate(display.cameraShift,0);
      drawLaneLines(p,&s,19.);
      p.restore();
      const auto reference = frame.pixel(120,452);
      lcd::drawScene(p, display, roadScene);
      check((mode == View::Model) == (reference != frame.pixel(120,452)), "Only the full model covers the left camera");
      if (mode != View::Camera) {
        const QRect area = display.scene;
        // Both rear lights must be visible and fully inside the lower pane.
        for (int side : {-1,1}) {
          int lit = 0;
          for (int y = area.top()+area.height()*57/100; y < area.bottom(); ++y) {
            for (int dx = 6; dx < area.width()/4; ++dx) {
              const QColor pixel = frame.pixelColor(area.center().x()+side*dx, y);
              if (pixel.red() > 210 && pixel.green() < 130 && pixel.blue() < 165) ++lit;
            }
          }
          check(lit > 12, "Each 3D view includes both rear lamps");
        }
      }
      drawHud(p);
      auto *sign = findChild<QPushButton *>("speedLimitControllerButton");
      if (!sign->isHidden()) sign->render(&p,sign->pos(),QRegion(),QWidget::DrawChildren);
      viewSelector->render(&p,viewSelector->pos(),QRegion(),QWidget::DrawChildren);
      p.drawPixmap(30,868,drive_status::icons(drive_status::Lane::Standby,drive_status::Speed::Lead,188,{},false,"PM2"));
      p.end();
      QImage lcdFrame(2160,1080,QImage::Format_RGB32);
      lcdFrame.fill(bg_colors[STATUS_ENGAGED].rgb());
      QPainter screen(&lcdFrame);
      screen.drawImage(30,30,frame);
      screen.end();
      check(lcdFrame.save(preview+QString(lcd::name(mode)).toLower()+".jpg",nullptr,93), "Save native drive view");
    }
    check(before == Params().get("RagePilotSteeringMode"), "Display taps leave steering untouched");
    lcd::Travel travel;
    check(travel.advance(1,20) == 0 && std::abs(travel.advance(1.1,20)-2) < .001 &&
          std::abs(travel.advance(3,20)-2) < .001, "Skip motion across pauses");
  }

  QImage renderHud(const UIState &s, int alertHeight = 0, const QImage &road = {}) {
    updateState(alertHeight, s);
    QImage frame(size(), QImage::Format_RGB32);
    frame.fill(QColor("#2c465a"));
    QPainter p(&frame);
    p.setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing | QPainter::SmoothPixmapTransform);
    if (!road.isNull()) {
      const QSize crop = size().scaled(road.size(), Qt::KeepAspectRatio);
      QRect source(QPoint(), crop);
      source.moveCenter(road.rect().center());
      p.drawImage(rect(), road, source);
    }
    drawHud(p);
    auto *sign = findChild<QPushButton *>("speedLimitControllerButton");
    if (!sign->isHidden()) sign->render(&p, sign->pos(), QRegion(), QWidget::DrawChildren);
    return frame;
  }
};

static void checkOnroadAppearance() {
  const auto savedCwd = QDir::currentPath();
  check(QDir::setCurrent(QCoreApplication::applicationDirPath() + "/../selfdrive/ui"), "Driving UI assets must be available");
  for (const auto &style : {"Regular", "SemiBold", "Bold"})
    QFontDatabase::addApplicationFont(QString("../assets/fonts/Inter-%1.ttf").arg(style));
  Params().putBool("SpeedLimitController", true);
  auto *s = uiState();
  MessageBuilder carMsg, controlsMsg, planMsg, deviceMsg, locationMsg;
  auto carEvent = carMsg.initEvent(), controlsEvent = controlsMsg.initEvent(), planEvent = planMsg.initEvent(), deviceEvent = deviceMsg.initEvent();
  carEvent.initCarState().setVEgo(42. / MS_TO_MPH);
  auto controls = controlsEvent.initControlsState();
  controls.setVCruise(50. / KM_TO_MILE);
  controls.setVCruiseCluster(50. / KM_TO_MILE);
  planEvent.initFrogpilotPlan();
  auto dev = deviceEvent.initDeviceState();
  dev.setNetworkType(cereal::DeviceState::NetworkType::WIFI);
  dev.setNetworkStrength(cereal::DeviceState::NetworkStrength::GOOD);
  dev.setLastAthenaPingTime(nanos_since_boot());
  auto locationEvent = locationMsg.initEvent();
  locationEvent.initLiveLocationKalman().setGpsOK(true);
  s->sm->update_msgs(nanos_since_boot(), {{"carState", carEvent}, {"controlsState", controlsEvent},
                                          {"frogpilotPlan", planEvent}, {"deviceState", deviceEvent}, {"liveLocationKalman", locationEvent}});
  s->status = STATUS_ENGAGED;
  auto &scene = s->scene;
  scene.started = true;
  scene.pandaType = cereal::PandaState::PandaType::TRES;
  scene.enabled = scene.show_speed_limits = scene.speed_limit_controller = scene.longitudinal_control = true;
  scene.speed_limit_source = "Dashboard";
  scene.speed_limit = 40. / MS_TO_MPH;
  scene.speed_limit_offset = 10. / MS_TO_MPH;
  scene.show_speed_limit_offset = true;
  const QColor amber("#ffcb67"), red("#ff626a");
  HudPreview hud;
  hud.resize(1800, 1020);
  const QPoint left(900 - 222, 125), right(900 + 222, 125);
  scene.turn_signal_left = true;
  auto frame = hud.renderHud(*s);
  check(frame.pixelColor(left) == amber && frame.pixelColor(right) != amber, "Left signal must show only on the left");
  scene.turn_signal_right = scene.blind_spot_left = true;
  frame = hud.renderHud(*s);
  check(frame.pixelColor(left) == red && frame.pixelColor(right) == amber, "Hazards must preserve each side's blind-spot warning");
  frame = hud.renderHud(*s, 200);
  check(frame.pixelColor(left) != red && frame.pixelColor(right) != amber, "Alerts must take priority over the arrows");
  hud.resize(940, 1020);
  frame = hud.renderHud(*s);
  check(frame.pixelColor(470 + 122, 272) == amber, "Arrow must fit beside speed units on a narrow camera view");
  scene.turn_signal_left = scene.blind_spot_left = false;
  scene.frogpilot_toggles["signal_icons"] = "none";
  check(hud.renderHud(*s).pixelColor(470 + 122, 272) != amber, "Turning signals off must hide the native arrows");

  scene.frogpilot_toggles["signal_icons"] = "arrows";
  hud.resize(1800, 1020);
  frame = hud.renderHud(*s, 0, QImage(qEnvironmentVariable("TOADPILOT_PREVIEW_FRAME")));
  Sidebar sidebar;
  sidebar.resize(300, 1080);
  sidebar.offroadTransition(false);
  sidebar.show();
  sidebar.updateState(*s);
  const auto rail = sidebar.grab().toImage();
  check(rail.pixelColor(8, 16) == QColor("#0a1b2b") && rail.pixelColor(150, 911) == QColor("#86eedc"),
        "Driving sidebar must render its navy background and bookmark");
  QImage screen(2160, 1080, QImage::Format_RGB32);
  screen.fill(bg_colors[STATUS_ENGAGED].rgb());
  QPainter p(&screen);
  p.drawImage(0, 0, rail);
  p.drawImage(330, 30, frame);
  const int size = drive_status::iconSize(frame.width());
  const auto position = drive_status::iconPosition(frame.size(), 0, false, false, false);
  check(position.has_value(), "Full driving display must fit both icons");
  p.drawPixmap(QPoint(330, 30) + *position, drive_status::icons(drive_status::Lane::Correcting, drive_status::Speed::Lead, size));
  p.end();
  // Alert text can stay the same across a size or severity change. Layout
  // must follow the current message even before the first paint event.
  OnroadAlerts alerts;
  alerts.resize(frame.size());
  using Size = cereal::ControlsState::AlertSize;
  using Status = cereal::ControlsState::AlertStatus;
  const auto heightFor = [&](Size size, Status status) {
    controls.setAlertText1("Test alert");
    controls.setAlertSize(size);
    controls.setAlertStatus(status);
    s->sm->update_msgs(nanos_since_boot(), {{"controlsState", controlsEvent}});
    alerts.updateState(*s);
    return alerts.alertHeight();
  };
  scene.hide_alerts = scene.road_name_ui = false;
  check(heightFor(Size::SMALL, Status::NORMAL) == 231, "Small alert before paint");
  scene.road_name_ui = true;
  check(heightFor(Size::SMALL, Status::NORMAL) == 256, "Small alert with road name");
  check(heightFor(Size::MID, Status::NORMAL) == 405, "Updated alert size before paint");
  scene.hide_alerts = true;
  check(heightFor(Size::MID, Status::NORMAL) == 0, "Hidden normal alert takes no space");
  check(heightFor(Size::MID, Status::USER_PROMPT) == 405, "Prompt still reserves space");
  check(heightFor(Size::FULL, Status::CRITICAL) == frame.height(), "Critical alert fills display");
  alerts.clear();
  check(alerts.alertHeight() == 0, "Return icons to lower position immediately after alert clears");
  scene.hide_alerts = scene.road_name_ui = false;
  heightFor(Size::NONE, Status::NORMAL);
  // Use the native readers and the same time base as the onroad renderer.
  MessageBuilder modelMsg, radarMsg, commandMsg;
  auto modelEvent = modelMsg.initEvent(), radarEvent = radarMsg.initEvent(), commandEvent = commandMsg.initEvent();
  auto model = modelEvent.initModelV2();
  auto fill = [](cereal::XYZTData::Builder line, float lateral) {
    auto x = line.initX(33), y = line.initY(33);
    line.initZ(33);
    for (int i = 0; i < 33; ++i) {
      x.set(i, i*3.);
      y.set(i, lateral + .0007*i*i);
    }
  };
  fill(model.initPosition(),0);
  auto lanes = model.initLaneLines(6), edges = model.initRoadEdges(2);
  auto probs = model.initLaneLineProbs(4), stds = model.initRoadEdgeStds(2);
  for (int i = 0; i < 4; ++i) {
    fill(lanes[i], (i-1.5)*3.65);
    probs.set(i, i == 1 || i == 2 ? .98 : .80);
  }
  for (int i = 0; i < 2; ++i) {
    fill(edges[i], i ? 6.6 : -6.6);
    stds.set(i,.1);
  }
  QPolygonF unused(QVector<QPointF>{{1,2},{3,4}});
  update_line_data(s, lanes[4], .03, 0, &unused, 32, false);
  check(unused.isEmpty(), "Empty adjacent paths must clear the old geometry");

  auto radar = radarEvent.initRadarState();
  auto lead = radar.initLeadOne(), leftLead = radar.initLeadLeft(), duplicate = radar.initLeadRight();
  lead.setStatus(true); lead.setDRel(31);
  leftLead.setStatus(true); leftLead.setDRel(12); leftLead.setYRel(3.6);
  duplicate.setStatus(true); duplicate.setDRel(31);
  commandEvent.initCarControl().setLatActive(true);
  carEvent.getCarState().setCanValid(true);
  const uint64_t now = nanos_since_boot();
  for (auto builder : {modelEvent,carEvent,radarEvent,commandEvent,controlsEvent}) builder.setLogMonoTime(now);
  s->sm->update_msgs(now,{{"modelV2",modelEvent},{"radarState",radarEvent},{"carControl",commandEvent},
                          {"carState",carEvent},{"controlsState",controlsEvent},{"frogpilotPlan",planEvent}});
  scene.speed_limit = 50. / MS_TO_MPH;
  scene.started_frame = 0;
  scene.lead_metrics = true;
  auto read = [&](uint64_t stamp) { return lcd::readScene(*s,road::Guide::Normal,stamp); };
  auto sample = read(now);
  check(sample && sample->path.size() == 33 && sample->lateral && sample->lanes[1].points.first().y() < 0,
        "Use live car state and measured road geometry");
  check(sample->traffic.size() == 2 && sample->traffic[0].lead && sample->traffic[1].right < 0, "Keep radar side and remove duplicate leads");
  check(!read(now+250000001) && !read(now-1), "Reject stale and future samples");
  radarEvent.setLogMonoTime(now-300000000);
  check(read(now) && read(now)->traffic.isEmpty(), "Stale radar drops traffic independently");
  carEvent.getCarState().setCanValid(false);
  check(!read(now), "Invalid CAN falls back to the camera");
  carEvent.getCarState().setCanValid(true);
  probs.set(0,.04f);
  check(read(now)->lanes[0].points.isEmpty(), "No invented low-confidence lane");
  model.getPosition().getY().set(4, NAN);
  check(!read(now), "Non-finite model points drop the scene");
  model.getPosition().getY().set(4, 0.f);
  hud.checkLayouts(*s,*sample);

  check(QDir::setCurrent(savedCwd) && QDir().mkpath("../.native-preview") && screen.save("../.native-preview/onroad-hud.jpg", nullptr, 88),
        "Save driving HUD preview");
}

class TestCameraWidget : public CameraWidget {
public:
  TestCameraWidget() : CameraWidget("test", VISION_STREAM_ROAD, false) {}

  void checkFrameSelection() {
    const auto [empty, empty_overlay] = selectFrame(0);
    check(empty == frames.crend() && !empty_overlay, "An empty stream has no video or overlay");
    check(enqueueFrame(0, nullptr), "First frame wakes the GUI");
    for (unsigned id = 1; id <= 12; ++id) {
      check(!enqueueFrame(id, nullptr), "A stalled GUI needs just one pending wakeup");
    }
    check(frames.size() == FRAME_BUFFER_SIZE && selectFrame(12).first->first == 12, "Burst keeps latest frame");
    vipcFrameReceived();
    check(enqueueFrame(13, nullptr), "Next frame wakes GUI after delivery");
    vipcFrameReceived();
    frames = {{0, nullptr}};
    check(selectFrame(0).second, "Frame zero must match");
    frames.emplace_back(1, nullptr);
    const auto [video_before_model, overlay_before_model] = selectFrame(1);
    check(video_before_model->first == 1 && overlay_before_model, "An exact match shows the overlay");
    frames.emplace_back(2, nullptr);
    const auto [video_with_late_model, overlay_with_late_model] = selectFrame(0);
    check(video_with_late_model->first == 2 && overlay_with_late_model, "A late model must not rewind the video");
    frames.emplace_back(3, nullptr);
    const auto [video_with_stale_model, overlay_with_stale_model] = selectFrame(0);
    check(video_with_stale_model->first == 3 && !overlay_with_stale_model, "A stale model hides its overlay");
    frames.emplace_back(5, nullptr);
    const auto [video_with_missing_model, overlay_with_missing_model] = selectFrame(4);
    check(video_with_missing_model->first == 5 && !overlay_with_missing_model, "A dropped camera frame cannot match the model");
    check(!selectFrame(6).second, "A future model frame must not show an overlay");
    check(selectFrame(std::nullopt).first->first == 5 && !selectFrame(std::nullopt).second, "Video advances without overlays");
  }
};

static void checkDestinationSearch() {
  MapSettings panel;
  panel.resize(2160, 1080);
  panel.show();
  auto *search = panel.findChild<QPushButton *>("navigationSearch");
  check(search, "Navigation exposes address search");
  Params params;
  bool typed = false, matched = false, confirmed = false;
  QElapsedTimer elapsed;
  QTimer drive;
  QObject::connect(&drive, &QTimer::timeout, [&] {
    QWidget *dialog = QApplication::activeModalWidget();
    if (!dialog) {
      for (auto *top : QApplication::topLevelWidgets()) {
        if (top->isVisible() && qobject_cast<QDialog *>(top)) dialog = top;
      }
    }
    if (!dialog) return;
    if (auto *entry = dialog->findChild<QLineEdit *>("destinationInput")) {
      if (!typed) {
        entry->setText("100");
        elapsed.start();
        typed = true;
      } else if (entry->text() == "100" && elapsed.elapsed() > 500) {
        QTest::keyClicks(entry, " Main");
      } else if (elapsed.elapsed() > 1700) {
        auto *matches = dialog->findChild<QListWidget *>("addressSuggestions");
        if (matches->count() == 1 && matches->item(0)->data(Qt::AccessibleTextRole).toString() == "100 Main Street, Example City") {
          auto *item = matches->item(0);
          const auto labels = matches->itemWidget(item)->findChildren<QLabel *>();
          check(labels.size() == 2 && labels[0]->font().pixelSize() >= 60 && labels[1]->font().pixelSize() >= 44
                && matches->visualItemRect(item).height() >= 150, "Address lines and tap area must be readable on the comma");

          matched = true;
          QTest::mouseClick(matches->viewport(), Qt::LeftButton, {}, matches->visualItemRect(matches->item(0)).center());
        }
      }
    } else if (auto *start = dialog->findChild<QPushButton *>("confirm_btn")) {
      check(params.get("NavDestination").empty(), "Typing and selecting must not start navigation");
      confirmed = start->text() == "Start route";
      start->click();
    }
  });
  drive.start(50);
  search->click();
  const auto place = QJsonDocument::fromJson(QByteArray::fromStdString(params.get("NavDestination"))).object();
  check(typed && matched && confirmed && place.value("place_name").toString() == "100 Main Street, Example City",
        "Latest autocomplete result must reach the route engine after confirmation");
}

int main(int argc, char **argv) {
  // The caller must isolate both persistent and shared Params before starting.
  check(qEnvironmentVariable("OPENPILOT_PREFIX").startsWith("onroad-test-"), "Isolated Params required");
  QApplication app(argc, argv);
  checkSteeringMode();
  checkRoadStyles();
  checkLaneConfidence();
  checkDriveIcons();
  checkDestinationSearch();
  QJsonObject wide{{"path_recovery_enabled", true}, {"lane_confidence_pct", 60}, {"wide_lane_ready", true}, {"wide_lane_cue", "choose"}};
  check(wideLaneHint(wide, .1, .60, .60, 4.1f).contains("Tug"), "Prompt only during a wide lane choice");
  for (int side : {-1, 1}) {
    wide["wide_lane_cue"] = side > 0 ? "left" : "right";
    const auto label = wideLaneHint(wide, .2, .96, .93, 4.1f);
    check(label.contains(side > 0 ? "Left selected" : "Right selected"), "Show controller selection");
    check(!drive_status::icons(drive_status::Lane::Standby, drive_status::Speed::Lead, 160, label, true).isNull(), "Wide lane tile");
    check(wideLaneHint(wide, .2, .599, .98, 4.1f).isEmpty() && wideLaneHint(wide, .1, .99, .599, 4.1f).isEmpty(), "Both lines required");
    check(wideLaneHint(wide, 1.3, .96, .96, 4.1f).isEmpty() && wideLaneHint(wide, -.1, .96, .96, 4.1f).isEmpty(), "Expire old cue");
  }
  wide["wide_lane_opening"] = true;
  check(wideLaneHint(wide, .2, .96, .97, 4.1f).isEmpty(), "A widening cannot confirm a branch");
  wide["wide_lane_cue"] = "choose";
  check(wideLaneHint(wide, .2, .96, .97, 4.1f).isEmpty(), "No side prompt while paint separates");
  wide["wide_lane_opening"] = false;
  for (float width : {3.55f, 3.99f, 4.3f}) {
    check(wideLaneHint(wide, .2, .96, .97, width).isEmpty(), "Require a wide current lane");
  }
  wide["wide_lane_ready"] = false;
  check(wideLaneHint(wide, .2, .96, .97, 4.1f).isEmpty(), "No unconfirmed choice");
  wide["wide_lane_ready"] = true;
  check(wideLaneHint(wide, .45, .96, .97, 4.1f).isEmpty(), "Expire abandoned prompts");
  wide["lane_confidence_pct"] = 90;
  check(wideLaneHint(wide, .2, .88, .98, 4.1f).isEmpty(), "Honor higher lane confidence");
  wide.remove("wide_lane_cue");
  check(wideLaneHint(wide, .2, .99, .99, 4.1f).isEmpty(), "No old-controller prompt");
  auto held = QJsonObject{{"path_recovery_enabled", true}, {"wide_lane_ready", true}, {"wide_lane_cue", "choose"},
                          {"wide_lane_prompt_only", true}};
  check(wideLaneHint(held, .1, .97, .95, 3.92f).contains("Tug"), "Show a confirmed prompt through width jitter");
  check(wideLaneHint(held, .1, .97, .95, 3.84f).isEmpty(), "End the prompt on a narrowing lane");
  check(wideLaneHint(held, .5, .97, .95, 3.92f).isEmpty(), "A stale prompt cannot persist");
  held["wide_lane_cue"] = "left";
  check(wideLaneHint(held, .1, .97, .95, 3.92f).contains("Checking width"), "Avoid claiming a side during recheck");
  QJsonObject nav{{"kind", "fork"}, {"source", "route"}, {"side", "right"}};
  QJsonObject health{{"onroad", true}, {"junction", nav}};
  check(junctionHint(health, .1).contains("right"), "Show the active route");
  check(junctionHint(health, 2.).isEmpty() && junctionHint(health, -.1).isEmpty(), "Discard stale guidance");
  for (int side : {-1, 1}) {
    SplitTug tug;
    tug.setCue(health, .1);
    tug.sample(10., true, false, 0.);
    tug.sample(10.05, true, true, side * 90.);
    tug.sample(10.10, true, true, side * 90.);
    check(tug.acknowledgement().isEmpty(), "No choice while pressed");
    tug.sample(10.20, true, false, 0.);
    check(tug.acknowledgement().contains(side > 0 ? "Left tug" : "Right tug") &&
          tug.acknowledgement().contains("manually"), "Acknowledge actual direction, never route acceptance");
    for (int i = 1; i <= 16; ++i) tug.sample(10.20 + i*.1, true, false, 0.);
    check(tug.acknowledgement().isEmpty(), "Expire input feedback");
  }
  for (int side : {-1, 1}) {
    SplitTug light;
    light.setCue(health, .1);
    light.sample(20., true, false, 5.);
    light.sample(20.05, true, false, side * 66.);
    light.sample(20.10, true, false, side * 71.);
    light.sample(20.15, true, false, side * 10.);
    const auto ack = light.acknowledgement();
    check(ack.contains(side > 0 ? "Left tug" : "Right tug"), "Show light nudge after release");
    const auto tile = drive_status::icons(drive_status::Lane::Paused, drive_status::Speed::Lead, 160, ack, true);
    check(tile.toImage().pixelColor(tile.width() - 480 + 43, 98).green() > 200, "Draw green acknowledgement check");
    light.setCue(health, 1.6);
    check(light.acknowledgement().isEmpty(), "Clear acknowledgement with stale cue");
  }
  for (int test = 0; test < 8; ++test) {
    SplitTug tug;
    auto cue = nav;
    if (test == 0) cue["kind"] = "merge";
    auto current = health;
    current["junction"] = cue;
    tug.setCue(current, .1);
    tug.sample(10., true, test == 1, test == 1 ? 90. : 0.);
    tug.sample(10.05, true, true, 90.);
    tug.sample(10.10, test != 2, true, test == 3 ? -90. : 90.);
    if (test == 4) tug.setCue(current, 1.6);
    if (test == 5) {
      for (int i = 2; i <= 6; ++i) tug.sample(10.+i*.1, true, true, 90.);
    }
    tug.sample(test == 5 ? 10.65 : test == 6 ? 10.12 : test == 7 ? 10.35 : 10.20, true, false, 0.);
    check(tug.acknowledgement().isEmpty(), "Reject stale, ambiguous, short or held inputs");
  }
  nav["source"] = "offline";
  health["junction"] = nav;
  check(junctionHint(health, .5).isEmpty(), "Never infer a preferred side from an offline fork");
  health["junction_inputs_valid"] = true;
  nav["distance_m"] = 114;
  health["junction"] = nav;
  check(junctionHint(health, .5).isEmpty(), "Ignore an offline direction");
  nav["side"] = QJsonValue::Null;
  health["junction"] = nav;
  const auto neutral = junctionHint(health, .5);
  check(neutral == "Split ahead · Steer manually", "A valid map fork explains the pause without choosing a branch");
  check(junctionHint(health, 1.51).isEmpty() && junctionHint(health, -.1).isEmpty(), "Expire stale offline splits");
  for (int side : {-1, 1}) {
    SplitTug tug;
    tug.setCue(health, .1);
    tug.sample(10., true, false, 0.);
    tug.sample(10.05, true, true, side * 90.);
    tug.sample(10.10, true, true, side * 90.);
    tug.sample(10.20, true, false, 0.);
    check(tug.acknowledgement().contains("Steer manually"), "A fork tug only acknowledges the input");
    tug.setCue(health, 1.6);
    check(tug.acknowledgement().isEmpty(), "End the acknowledgement with the split");
  }
  for (int distance : {-1, 251}) {
    auto invalid = nav;
    invalid["distance_m"] = distance;
    health["junction"] = invalid;
    check(junctionHint(health, .1).isEmpty(), "Ignore invalid map distances");
  }
  health["junction"] = nav;
  health["junction_inputs_valid"] = false;
  check(junctionHint(health, .1).isEmpty(), "Missing location suppresses map cues");
  health["junction_inputs_valid"] = true;
  health["onroad"] = false;
  check(junctionHint(health, .1).isEmpty(), "Offroad suppresses junction guidance");
  QJsonObject steering{{"path_recovery_enabled", true}, {"centering_condition", "consistent"}, {"path_recovery_state", "confirming"}};
  check(centeringHint(steering, .1).contains("Checking"), "Show confirmation without claiming a correction");
  steering["path_recovery_active"] = true;
  check(!centeringHint(steering, .1).contains("Correcting"), "No trim is not a correction");
  steering["path_recovery_curvature_delta"] = -.0001;
  check(centeringHint(steering, .1).contains("Correcting"), "Show a requested correction");
  check(centeringHint(steering, 2.).contains("unavailable") && centeringHint(steering, -.1).contains("unavailable"), "Reject stale status");
  for (const char *reason : {"weak_lines", "driver", "maneuver", "limited", "slow", "brake", "changing_width", "path_crossing"}) {
    steering["centering_condition"] = reason;
    check(centeringHint(steering, .1).contains("paused"), "Paused states take priority over correction");
  }
  steering["path_recovery_enabled"] = false;
  check(centeringHint(steering, .1).contains("off"), "Show disabled centering");
  TestCameraWidget().checkFrameSelection();
  Params params;
  Params memory("/dev/shm/params");
  params.putBool("SpeedLimitController", true);
  params.putBool("VisionTurnControl", true);
  memory.putBool("FrogPilotTogglesUpdated", false);

  SpeedLimitButton button;
  button.updateState(true, true, false);
  button.resize(166, 186);
  button.show();
  app.processEvents();
  check(button.isChecked() && button.isEnabled(), "Initial ON state");
  QPixmap preview(440, 230);
  preview.fill(QColor(40, 40, 40));
  QPainter painter(&preview);
  const QImage active_sign = button.grab().toImage();
  painter.drawImage(10, 10, active_sign);
  QTest::mouseClick(&button, Qt::LeftButton);
  check(!params.getBool("SpeedLimitController"), "OFF must persist");
  check(memory.getBool("FrogPilotTogglesUpdated"), "OFF must refresh the planner");
  button.updateState(true, true, false);
  check(!button.isChecked(), "Waiting for the planner must not flash back ON");
  button.updateState(true, false, false);
  check(!button.isChecked(), "Effective OFF state");
  const QImage idle_sign = button.grab().toImage();
  check(active_sign != idle_sign, "The active sign must have a visible outline");
  painter.drawImage(230, 10, idle_sign);
  painter.end();
  preview.save("onroad-speed-limit-button.png");

  memory.putBool("FrogPilotTogglesUpdated", false);
  QTest::mouseClick(&button, Qt::LeftButton);
  check(params.getBool("SpeedLimitController"), "ON must persist");
  check(memory.getBool("FrogPilotTogglesUpdated"), "ON must refresh the planner");
  check(params.getBool("VisionTurnControl"), "Curve controller preference must be preserved");
  button.updateState(true, true, false);
  button.updateState(false, true, false);
  QTest::mouseClick(&button, Qt::LeftButton);
  check(params.getBool("SpeedLimitController"), "Unsupported button must ignore taps");
  button.updateState(true, false, false);
  check(!button.isChecked(), "External setting changes must refresh the button");

  // Captured case: dashboard 80.467 km/h, internal cruise and both targets 78.
  check(!curveSpeedLimited(78, true, 78 / 3.6f, true, 78 / 3.6f), "No phantom cluster reduction");
  check(curveSpeedLimited(78, false, 78 / 3.6f, true, 15), "Vision reduction must show");
  check(curveSpeedLimited(78, true, 15, false, 78 / 3.6f), "Map reduction must show");
  check(!curveSpeedLimited(78, false, 15, false, 15), "Disabled controllers must not show");
  check(!curveSpeedLimited(78, true, 0, true, NAN), "Missing targets must not show");
  check(!curveSpeedLimited(255, true, 15, true, 15), "Unset cruise must not show");
  check(!curveSpeedLimited(78, true, 78 / 3.6f - .1f, false, 0), "Rounding noise must not show");
  checkOnroadAppearance();
  std::cout << "Native four-view layouts, 3D inputs and fallback, driving HUD, turn and blind-spot arrows, sidebar bookmark, sign glow and taps, camera and autocomplete passed\n";
}
