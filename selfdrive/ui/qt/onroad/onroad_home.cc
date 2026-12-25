#include "selfdrive/ui/qt/onroad/onroad_home.h"

#include "selfdrive/ui/qt/onroad/drive_status_icons.h"
#include "common/timing.h"

#include <QApplication>
#include <QPainter>
#include <QStackedLayout>
#include <QDateTime>
#include <QJsonDocument>

#ifdef ENABLE_MAPS
#include "selfdrive/ui/qt/maps/map_helpers.h"
#include "selfdrive/ui/qt/maps/map_panel.h"
#endif

#include "selfdrive/ui/qt/util.h"

OnroadWindow::OnroadWindow(QWidget *parent) : QWidget(parent) {
  QVBoxLayout *main_layout  = new QVBoxLayout(this);
  main_layout->setMargin(UI_BORDER_SIZE);
  QStackedLayout *stacked_layout = new QStackedLayout;
  stacked_layout->setStackingMode(QStackedLayout::StackAll);
  main_layout->addLayout(stacked_layout);

  nvg = new AnnotatedCameraWidget(VISION_STREAM_ROAD, this);
  toadStatus = new QLabel(nvg);
  toadStatus->setTextFormat(Qt::PlainText);
  toadStatus->setAttribute(Qt::WA_TransparentForMouseEvents);
  toadStatus->setStyleSheet("background: transparent; border: none; padding: 0;");
  toadStatus->hide();

  QWidget * split_wrapper = new QWidget;
  split = new QHBoxLayout(split_wrapper);
  split->setContentsMargins(0, 0, 0, 0);
  split->setSpacing(0);
  split->addWidget(nvg);

  if (getenv("DUAL_CAMERA_VIEW")) {
    CameraWidget *arCam = new CameraWidget("camerad", VISION_STREAM_ROAD, true, this);
    split->insertWidget(0, arCam);
  }

  if (getenv("MAP_RENDER_VIEW")) {
    CameraWidget *map_render = new CameraWidget("navd", VISION_STREAM_MAP, false, this);
    split->insertWidget(0, map_render);
  }

  stacked_layout->addWidget(split_wrapper);

  alerts = new OnroadAlerts(this);
  alerts->setAttribute(Qt::WA_TransparentForMouseEvents, true);
  stacked_layout->addWidget(alerts);

  // setup stacking order
  alerts->raise();

  setAttribute(Qt::WA_OpaquePaintEvent);
  QObject::connect(uiState(), &UIState::uiUpdate, this, &OnroadWindow::updateState);
  QObject::connect(uiState(), &UIState::offroadTransition, this, &OnroadWindow::offroadTransition);
  QObject::connect(uiState(), &UIState::primeChanged, this, &OnroadWindow::primeChanged);
}

void OnroadWindow::updateState(const UIState &s) {
  if (!s.scene.started) {
    return;
  }

  if (s.scene.map_on_left || s.scene.full_map) {
    split->setDirection(QBoxLayout::LeftToRight);
  } else {
    split->setDirection(QBoxLayout::RightToLeft);
  }

  alerts->updateState(s);
  const int alertHeight = alerts->alertHeight();
  nvg->updateState(alertHeight, s);

  const auto &sm = *s.sm;
  const int size = drive_status::iconSize(nvg->width());
  const bool driverIcon = sm.rcv_frame("driverStateV2") > s.scene.started_frame;
  const auto position = drive_status::iconPosition(nvg->size(), alertHeight, s.scene.full_map, driverIcon,
                                                   s.scene.onroad_distance_button);
  const bool show = position.has_value();
  const auto mono = nanos_since_boot();
  const auto fresh = [&](const char *service) {
    const auto stamp = sm[service].getLogMonoTime();
    return sm.alive(service) && sm.valid(service) && mono >= stamp && mono - stamp <= 250000000ULL;
  };
  const bool valid = fresh("carControl");
  const auto cc = sm["carControl"].getCarControl();
  const bool locationOk = fresh("liveLocationKalman") && sm["liveLocationKalman"].getLiveLocationKalman().getInputsOK();
  // Read steering at the UI frame rate. The status tile redraws at 4 Hz,
  // which by itself can miss a brief press and release between draws.
  const auto car = sm["carState"].getCarState();
  const bool guideValid = show && valid && locationOk && cc.getLatActive() && fresh("carState") &&
                          car.getCanValid() && fresh("modelV2") && !car.getSteeringPressed() &&
                          !car.getBrakePressed() && !car.getLeftBlinker() && !car.getRightBlinker() && car.getVEgo() >= 5.;
  if (!guideValid) splitHighlight = false;
  const auto probs = sm["modelV2"].getModelV2().getLaneLineProbs();
  if (show) {
    splitTug.sample(sm["carState"].getLogMonoTime() * 1e-9,
                    valid && locationOk && cc.getLatActive() && fresh("carState") && car.getCanValid() &&
                    !car.getBrakePressed() && car.getVEgo() >= 5. && car.getVEgo() <= 45.,
                    car.getSteeringPressed(), car.getSteeringTorque());
  } else {
    splitTug.reset();
  }
  if (show && (sm.frame % (UI_FREQ / 4) == 0 || toadStatus->isHidden() || size != toadStatus->property("layoutSize").toInt())) {
    const auto health = QJsonDocument::fromJson(QByteArray::fromStdString(params_memory.get("ToadPilotHealth"))).object();
    const auto steering = QJsonDocument::fromJson(QByteArray::fromStdString(params_memory.get("ToadPilotSteeringStatus"))).object();
    const double now = QDateTime::currentMSecsSinceEpoch() / 1000.;
    const double age = now - health.value("published_at_unix").toDouble();
    const double steeringAge = now - steering.value("published_at_unix").toDouble();
    auto lane = drive_status::laneState(steering, steeringAge, valid && locationOk, cc.getLatActive());
    // A one-second controller heartbeat can outlive the lane estimate or driver override.
    const bool leftGap = lane == drive_status::Lane::LeftGap;
    const bool rightGap = lane == drive_status::Lane::RightGap;
    laneConfidence = drive_status::confidenceFloor(steering);
    const bool returning = steering.value("centering_reference").toString() == "line_return";
    if (lane == drive_status::Lane::Correcting || leftGap || rightGap) {
      const float floor = drive_status::confidenceFloor(steering);
      if (!fresh("carState") || !car.getCanValid() || !fresh("modelV2")) {
        lane = drive_status::Lane::Unknown;
      } else if (car.getSteeringPressed() || car.getBrakePressed() || car.getLeftBlinker() || car.getRightBlinker() || car.getVEgo() < 5.) {
        lane = drive_status::Lane::Paused;
      } else if (probs.size() < 3 || (returning ?
                 drive_status::laneGuide(steering, steeringAge, lane, false, probs[1], probs[2]) == road::Guide::Normal :
                 !(probs[1] >= (rightGap ? 0.f : floor) && probs[2] >= (leftGap ? 0.f : floor)))) {
        lane = drive_status::Lane::Weak;
      } else if ((leftGap && (probs[2] > .5f || car.getRightBlindspot())) ||
                 (rightGap && (probs[1] > .5f || car.getLeftBlindspot()))) {
        lane = drive_status::Lane::Paused;
      }
    }
    const bool radarFresh = fresh("radarState");
    const auto radar = sm["radarState"].getRadarState();
    const auto speed = drive_status::speedState(valid, cc.getLongActive(), radarFresh,
                                               radar.getLeadOne().getStatus() || radar.getLeadTwo().getStatus());
    splitTug.setCue(health, age);
    const auto ack = splitTug.acknowledgement();
    auto hint = ack.isEmpty() ? junctionHint(health, age) : ack;
    bool splitCue = !hint.isEmpty() && health.value("junction").toObject().value("kind").toString() != "merge";
    bool acknowledged = !ack.isEmpty();
    if (hint.isEmpty() && valid && locationOk && cc.getLatActive() && fresh("carState") && fresh("modelV2") &&
        car.getCanValid() && !car.getBrakePressed() && !car.getLeftBlinker() && !car.getRightBlinker() &&
        !car.getLeftBlindspot() && !car.getRightBlindspot() && car.getVEgo() >= 5. && car.getVEgo() <= 35. &&
        age >= 0. && age < 1.5 && health.value("onroad").toBool() && health.value("junction_inputs_valid").toBool() &&
        health.value("junction").isNull()) {
      const auto lines = sm["modelV2"].getModelV2().getLaneLines();
      if (probs.size() >= 3 && lines.size() >= 3 && lines[1].getY().size() && lines[2].getY().size() &&
          lines[1].getX().size() && lines[2].getX().size() &&
          std::abs(lines[1].getX()[0]) <= .01f && std::abs(lines[2].getX()[0]) <= .01f) {
        hint = wideLaneHint(steering, steeringAge, probs[1], probs[2], lines[2].getY()[0] - lines[1].getY()[0]);
      }
      acknowledged = !hint.isEmpty() && steering.value("wide_lane_cue").toString() != "choose";
      splitCue = !hint.isEmpty();
    }
    splitHighlight = guideValid && splitCue;
    nvg->laneStatus = lane;
    toadStatus->setProperty("layoutSize", size);
    const auto icons = drive_status::icons(lane, speed, size, hint, acknowledged,
      drive_status::modelCode(s.scene.model_name), s.scene.traffic_mode_active ? 2 : s.scene.experimental_mode ? 1 : 0,
      age >= 0 && age < 5 && health.value("recording").toBool());
    if (toadStatus->property("statusKey").toLongLong() != icons.cacheKey()) {
      toadStatus->setPixmap(icons);
      toadStatus->setFixedSize(icons.size());
      toadStatus->setProperty("statusKey", icons.cacheKey());
    }
    const QString mode = s.scene.traffic_mode_active ? tr("Traffic") : s.scene.experimental_mode ? tr("Experimental") : tr("Cruise");
    const QString record = age >= 0 && age < 5 && health.value("recording").toBool() ? tr("Recording") : tr("Diagnostics waiting");
    QString laneName = centeringHint(steering, steeringAge);
    if (lane == drive_status::Lane::Off) laneName = tr("Centering inactive");
    if (lane == drive_status::Lane::Unknown) laneName = tr("Centering unavailable");
    if (lane == drive_status::Lane::Weak) laneName = tr("Centering paused · Weak lines");
    if (lane == drive_status::Lane::Paused) laneName = tr("Centering paused");
    toadStatus->setAccessibleName(QString("%1 · %2 · %3 · %4 · %5").arg(
      laneName,
      hint.isEmpty() ? drive_status::speedName(speed) : hint, s.scene.model_name, mode, record));
  }
  nvg->laneGuide = guideValid && probs.size() >= 3
      ? drive_status::lanePaint(probs[1], probs[2], laneConfidence, splitHighlight)
      : road::Guide::Normal;
  if (!show || !valid || !locationOk || !cc.getLatActive() || !fresh("modelV2") ||
      !fresh("carState") || !car.getCanValid() || car.getSteeringPressed() || car.getBrakePressed() ||
      car.getLeftBlinker() || car.getRightBlinker() || car.getVEgo()<5.)
    nvg->laneStatus = drive_status::Lane::Unknown;
  if (position) toadStatus->move(*position + QPoint(0,size-toadStatus->height()));
  toadStatus->setVisible(show);

  bool shouldUpdate = false;

  QColor bgColor = bg_colors[s.status];
  if (bg != bgColor) {
    // repaint border
    bg = bgColor;
    shouldUpdate = true;
  }

  // FrogPilot variables
  const UIScene &scene = s.scene;

  acceleration = scene.acceleration;
  accelerationJerk = scene.acceleration_jerk;
  accelerationJerkDifference = scene.acceleration_jerk_difference;
  blindSpotLeft = scene.blind_spot_left;
  blindSpotRight = scene.blind_spot_right;
  fps = scene.fps;
  friction = scene.friction;
  latAccel = scene.lat_accel;
  liveValid = scene.live_valid;
  showBlindspot = scene.show_blind_spot;
  showFPS = scene.show_fps;
  showJerk = scene.jerk_metrics;
  showSignal = scene.signal_metrics;
  showSteering = scene.steering_metrics;
  showTuning = scene.lateral_tuning_metrics;
  speedJerk = scene.speed_jerk;
  speedJerkDifference = scene.speed_jerk_difference;
  steer = scene.steer;
  steeringAngleDeg = scene.steering_angle_deg;
  turnSignalLeft = scene.turn_signal_left;
  turnSignalRight = scene.turn_signal_right;

  if (showBlindspot || showFPS || showJerk || showSignal || showSteering || showTuning) {
    shouldUpdate = true;
  }

  if (shouldUpdate) {
    update();
  }
}

void OnroadWindow::mousePressEvent(QMouseEvent* e) {
  // FrogPilot variables
  UIState *s = uiState();
  UIScene &scene = s->scene;
  QPoint pos = e->pos();

  if (scene.speed_limit_changed && nvg->newSpeedLimitRect.contains(nvg->mapFrom(this, pos))) {
    params_memory.putBool("SpeedLimitAccepted", true);
    return;
  }

#ifdef ENABLE_MAPS
  if (map != nullptr) {
    // Switch between map and sidebar when using navigate on openpilot
    bool sidebarVisible = geometry().x() > 0;
    bool show_map = scene.navigate_on_openpilot ? sidebarVisible : !sidebarVisible;
    map->setVisible(show_map && !map->isVisible());
    if (scene.big_map) {
      map->setFixedWidth(width());
    } else {
      map->setFixedWidth(topWidget(this)->width() / 2 - UI_BORDER_SIZE);
    }
  }
#endif
  // propagation event to parent(HomeWindow)
  QWidget::mousePressEvent(e);
}

void OnroadWindow::createMapWidget() {
#ifdef ENABLE_MAPS
  auto m = new MapPanel(get_mapbox_settings());
  map = m;
  QObject::connect(m, &MapPanel::mapPanelRequested, this, &OnroadWindow::mapPanelRequested);
  QObject::connect(nvg->map_settings_btn, &MapSettingsButton::clicked, m, &MapPanel::toggleMapSettings);
  nvg->map_settings_btn->setEnabled(true);

  m->setFixedWidth(topWidget(this)->width() / 2 - UI_BORDER_SIZE);
  split->insertWidget(0, m);
  // hidden by default, made visible when navRoute is published
  m->setVisible(false);
#endif
}

void OnroadWindow::offroadTransition(bool offroad) {
  splitTug.reset();
#ifdef ENABLE_MAPS
  if (!offroad) {
    if (map == nullptr && (uiState()->hasPrime() || !configured_mapbox_token().isEmpty())) {
      createMapWidget();
    }
  }
#endif
  alerts->clear();
}

void OnroadWindow::primeChanged(bool prime) {
#ifdef ENABLE_MAPS
  const bool available = prime || !configured_mapbox_token().isEmpty();
  if (map && !available) {
    nvg->map_settings_btn->setEnabled(false);
    nvg->map_settings_btn->setVisible(false);
    map->deleteLater();
    map = nullptr;
  } else if (!map && available) {
    createMapWidget();
  }
#endif
}

void OnroadWindow::paintEvent(QPaintEvent *event) {
  QPainter p(this);

  // FrogPilot variables
  UIState *s = uiState();
  SubMaster &sm = *(s->sm);

  QRect rect = this->rect();
  QColor bgColor(bg.red(), bg.green(), bg.blue(), 255);
  p.fillRect(rect, bgColor);

  if (showSteering) {
    static float smoothedSteer = 0.0;

    smoothedSteer = 0.1 * std::abs(steer) + 0.9 * smoothedSteer;
    if (std::abs(smoothedSteer - steer) < 0.01) {
      smoothedSteer = steer;
    }

    QLinearGradient gradient(rect.topLeft(), rect.bottomLeft());
    gradient.setColorAt(0.0, bg_colors[STATUS_TRAFFIC_MODE_ACTIVE]);
    gradient.setColorAt(0.15, bg_colors[STATUS_EXPERIMENTAL_MODE_ACTIVE]);
    gradient.setColorAt(0.5, bg_colors[STATUS_CONDITIONAL_OVERRIDDEN]);
    gradient.setColorAt(0.85, bg_colors[STATUS_ENGAGED]);
    gradient.setColorAt(1.0, bg_colors[STATUS_ENGAGED]);
    QBrush brush(gradient);

    if (steeringAngleDeg != 0) {
      int visibleHeight = rect.height() * smoothedSteer;
      QRect rectToFill, rectToHide;

      if (steeringAngleDeg < 0) {
        rectToFill = QRect(rect.x(), rect.y() + rect.height() - visibleHeight, UI_BORDER_SIZE, visibleHeight);
        rectToHide = QRect(rect.x(), rect.y(), UI_BORDER_SIZE, rect.height() - visibleHeight);
      } else {
        rectToFill = QRect(rect.x() + rect.width() - UI_BORDER_SIZE, rect.y() + rect.height() - visibleHeight, UI_BORDER_SIZE, visibleHeight);
        rectToHide = QRect(rect.x() + rect.width() - UI_BORDER_SIZE, rect.y(), UI_BORDER_SIZE, rect.height() - visibleHeight);
      }
      p.fillRect(rectToFill, brush);
      p.fillRect(rectToHide, bgColor);
    }
  }

  if (showBlindspot || showSignal) {
    static bool leftFlickerActive = false;
    static bool rightFlickerActive = false;

    std::function<QColor(bool, bool, bool&)> getBorderColor = [&](bool blindSpot, bool turnSignal, bool &flickerActive) -> QColor {
      if (showSignal && turnSignal) {
        if (blindSpot) {
          if (sm.frame % (UI_FREQ / 5) == 0) {
            flickerActive = !flickerActive;
          }
          return flickerActive ? bg_colors[STATUS_TRAFFIC_MODE_ACTIVE] : bg_colors[STATUS_CONDITIONAL_OVERRIDDEN];
        } else if (sm.frame % (UI_FREQ / 2) == 0) {
          flickerActive = !flickerActive;
        }
        return flickerActive ? bg_colors[STATUS_CONDITIONAL_OVERRIDDEN] : bg;
      } else if (showBlindspot && blindSpot) {
        return bg_colors[STATUS_TRAFFIC_MODE_ACTIVE];
      } else {
        return bg;
      }
    };

    QColor borderColorLeft = getBorderColor(blindSpotLeft, turnSignalLeft, leftFlickerActive);
    QColor borderColorRight = getBorderColor(blindSpotRight, turnSignalRight, rightFlickerActive);

    p.fillRect(rect.x(), rect.y(), rect.width() / 2, rect.height(), borderColorLeft);
    p.fillRect(rect.x() + rect.width() / 2, rect.y(), rect.width() / 2, rect.height(), borderColorRight);
  }

  QString logicsDisplayString;
  if (showJerk) {
    if (bg == bg_colors[STATUS_ENGAGED] || bg == bg_colors[STATUS_TRAFFIC_MODE_ACTIVE]) {
      maxAcceleration = std::max(maxAcceleration, acceleration);
    }
    maxAccelTimer = maxAcceleration == acceleration && maxAcceleration != 0 ? UI_FREQ * 5 : maxAccelTimer - 1;

    logicsDisplayString += QString("Acceleration: %1 %2 - ").arg(acceleration, 0, 'f', 2).arg(nvg->accelerationUnit);
    logicsDisplayString += QString("Max: %1 %2 | ").arg(maxAcceleration, 0, 'f', 2).arg(nvg->accelerationUnit);
    logicsDisplayString += QString("Acceleration Jerk: %1 | ").arg(accelerationJerk, 0, 'f', 2);
    logicsDisplayString += QString("Speed Jerk: %1").arg(speedJerk, 0, 'f', 2);
  }
  if (showTuning) {
    if (!logicsDisplayString.isEmpty()) {
      logicsDisplayString += " | ";
    }
    logicsDisplayString += QString("Friction: %1 | ").arg(liveValid ? QString::number(friction, 'f', 2) : "Calculating...");
    logicsDisplayString += QString("Lateral Acceleration: %1").arg(liveValid ? QString::number(latAccel, 'f', 2) : "Calculating...");
  }
  if (!logicsDisplayString.isEmpty()) {
    p.save();

    p.setFont(InterFont(28, QFont::DemiBold));
    p.setRenderHint(QPainter::TextAntialiasing);

    QFontMetrics fontMetrics(p.font());

    int x = (rect.width() - fontMetrics.horizontalAdvance(logicsDisplayString)) / 2 - UI_BORDER_SIZE;
    int y = rect.top() + (fontMetrics.height() / 1.5);

    QStringList parts = logicsDisplayString.split("|");
    for (QString part : parts) {
      if (part.contains("Max:") && maxAccelTimer > 0) {
        QString baseText = QString("Acceleration: %1 %2 - ").arg(acceleration, 0, 'f', 2).arg(nvg->accelerationUnit);
        p.setPen(whiteColor());
        p.drawText(x, y, baseText);
        x += fontMetrics.horizontalAdvance(baseText);

        QString maxText = QString("Max: %1 %2 | ").arg(maxAcceleration, 0, 'f', 2).arg(nvg->accelerationUnit);
        p.setPen(redColor());
        p.drawText(x, y, maxText);
        x += fontMetrics.horizontalAdvance(maxText);
      } else if (part.contains("Acceleration Jerk") && accelerationJerkDifference != 0) {
        QString baseText = QString("Acceleration Jerk: %1").arg(accelerationJerk, 0, 'f', 2);
        p.setPen(whiteColor());
        p.drawText(x, y, baseText);
        x += fontMetrics.horizontalAdvance(baseText);

        QString diffText = QString(" (%1) | ").arg(accelerationJerkDifference, 0, 'f', 2);
        p.setPen(redColor());
        p.drawText(x, y, diffText);
        x += fontMetrics.horizontalAdvance(diffText);
      } else if (part.contains("Speed Jerk") && speedJerkDifference != 0) {
        QString baseText = QString("Speed Jerk: %1").arg(speedJerk, 0, 'f', 2);
        p.setPen(whiteColor());
        p.drawText(x, y, baseText);
        x += fontMetrics.horizontalAdvance(baseText);

        QString diffText = QString(" (%1)").arg(speedJerkDifference, 0, 'f', 2);
        if (showTuning) {
          diffText += " | ";
        }
        p.setPen(redColor());
        p.drawText(x, y, diffText);
        x += fontMetrics.horizontalAdvance(diffText);
      } else if (part.contains("Speed Jerk") && !showTuning) {
        p.setPen(whiteColor());
        p.drawText(x, y, part);
        x += fontMetrics.horizontalAdvance(part);
      } else if (part.contains("Lateral Acceleration")) {
        p.setPen(whiteColor());
        p.drawText(x, y, part);
        x += fontMetrics.horizontalAdvance(part);
      } else {
        part += " | ";
        p.setPen(whiteColor());
        p.drawText(x, y, part);
        x += fontMetrics.horizontalAdvance(part);
      }
    }

    p.restore();
  }

  if (showFPS) {
    qint64 currentMillis = QDateTime::currentMSecsSinceEpoch();
    static std::queue<std::pair<qint64, float>> fpsQueue;

    static float avgFPS = 0.0;
    static float maxFPS = 0.0;
    static float minFPS = 99.9;

    minFPS = std::min(minFPS, fps);
    maxFPS = std::max(maxFPS, fps);

    fpsQueue.push({currentMillis, fps});

    while (!fpsQueue.empty() && currentMillis - fpsQueue.front().first > 60000) {
      fpsQueue.pop();
    }

    if (!fpsQueue.empty()) {
      float totalFPS = 0.0;
      for (auto tempQueue = fpsQueue; !tempQueue.empty(); tempQueue.pop()) {
        totalFPS += tempQueue.front().second;
      }
      avgFPS = totalFPS / fpsQueue.size();
    }

    QString fpsDisplayString = QString("FPS: %1 | Min: %3 | Max: %4 | Avg: %5")
        .arg(qRound(fps))
        .arg(qRound(minFPS))
        .arg(qRound(maxFPS))
        .arg(qRound(avgFPS));

    p.setFont(InterFont(28, QFont::DemiBold));
    p.setRenderHint(QPainter::TextAntialiasing);
    p.setPen(whiteColor());

    int textWidth = p.fontMetrics().horizontalAdvance(fpsDisplayString);
    int xPos = (rect.width() - textWidth) / 2;
    int yPos = rect.bottom() - 5;

    p.drawText(xPos, yPos, fpsDisplayString);
  }
}
