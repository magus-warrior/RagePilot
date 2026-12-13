#include "selfdrive/ui/qt/onroad/alerts.h"

#include <QPainter>

#include "selfdrive/ui/qt/util.h"

void OnroadAlerts::updateState(const UIState &s) {
  Alert a = getAlert(*(s.sm), s.scene.started_frame, s.scene.force_onroad, s.scene.random_events);
  if (!alert.equal(a) || hide_alerts != s.scene.hide_alerts || road_name_ui != s.scene.road_name_ui) {
    alert = a;
    update();
  }

  // FrogPilot variables
  const UIScene &scene = s.scene;

  hide_alerts = scene.hide_alerts;
  road_name_ui = scene.road_name_ui;
}

void OnroadAlerts::clear() {
  alert = {};
  update();
}

OnroadAlerts::Alert OnroadAlerts::getAlert(const SubMaster &sm, uint64_t started_frame, bool force_onroad, bool random_events) {
  const cereal::ControlsState::Reader &cs = sm["controlsState"].getControlsState();
  const uint64_t controls_frame = sm.rcv_frame("controlsState");

  Alert a = {};

  const QString crash_log_path = "/data/error_logs/error.txt";
  if (QFile::exists(crash_log_path) && (cs.getAlertText2() != "Please post the 'Error Log' in the FrogPilot Discord!")) {
    if (random_events) {
      a = {tr("openpilot crashed 💩"),
           tr("Please post the 'Error Log' in the FrogPilot Discord!"),
           "openpilotCrashedRandomEvent",
           cereal::ControlsState::AlertSize::MID,
           cereal::ControlsState::AlertStatus::NORMAL};
    } else {
      a = {tr("openpilot crashed"),
           tr("Please post the 'Error Log' in the FrogPilot Discord!"),
           "openpilotCrashed",
           cereal::ControlsState::AlertSize::MID,
           cereal::ControlsState::AlertStatus::NORMAL};
    }
    return a;
  }

  if (controls_frame >= started_frame) {  // Don't get old alert.
    a = {cs.getAlertText1().cStr(), cs.getAlertText2().cStr(),
         cs.getAlertType().cStr(), cs.getAlertSize(), cs.getAlertStatus()};
  }

  if (!sm.updated("controlsState") && (sm.frame - started_frame) > 5 * UI_FREQ && !force_onroad) {
    const int CONTROLS_TIMEOUT = 5;
    const int controls_missing = (nanos_since_boot() - sm.rcv_time("controlsState")) / 1e9;

    // Handle controls timeout
    if (controls_frame < started_frame) {
      // car is started, but controlsState hasn't been seen at all
      a = {tr("openpilot Unavailable"), tr("Waiting for controls to start"),
           "controlsWaiting", cereal::ControlsState::AlertSize::MID,
           cereal::ControlsState::AlertStatus::NORMAL};
    } else if (controls_missing > CONTROLS_TIMEOUT && !Hardware::PC()) {
      // car is started, but controls is lagging or died
      if (cs.getEnabled() && (controls_missing - CONTROLS_TIMEOUT) < 10) {
        a = {tr("TAKE CONTROL IMMEDIATELY"), tr("Controls Unresponsive"),
             "controlsUnresponsive", cereal::ControlsState::AlertSize::FULL,
             cereal::ControlsState::AlertStatus::CRITICAL};
      } else {
        a = {tr("Controls Unresponsive"), tr("Reboot Device"),
             "controlsUnresponsivePermanent", cereal::ControlsState::AlertSize::MID,
             cereal::ControlsState::AlertStatus::NORMAL};
      }
    }
  }
  return a;
}

QRect OnroadAlerts::alertRect() const {
  using Size = cereal::ControlsState::AlertSize;
  if (alert.size == Size::NONE || (hide_alerts && alert.status == cereal::ControlsState::AlertStatus::NORMAL)) return {};
  if (alert.size == Size::FULL) return rect();

  const int h = alert.size == Size::SMALL ? 271 : 420;
  const int margin = 40;
  const int offset = road_name_ui ? 25 : 0;
  return QRect(margin, height() - h + margin - offset, width() - 2 * margin, h - 2 * margin);
}

// Layout runs before paint. Reserve the current alert's space on its first frame.
int OnroadAlerts::alertHeight() const {
  const QRect r = alertRect();
  return r.isEmpty() ? 0 : height() - r.top();
}

void OnroadAlerts::paintEvent(QPaintEvent *event) {
  const QRect r = alertRect();
  if (r.isEmpty()) return;
  const int radius = alert.size == cereal::ControlsState::AlertSize::FULL ? 0 : 30;

  QPainter p(this);

  // draw background + gradient
  p.setPen(Qt::NoPen);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);
  p.setBrush(QBrush(alert_colors[alert.status]));
  p.drawRoundedRect(r, radius, radius);

  QLinearGradient g(0, r.y(), 0, r.bottom());
  g.setColorAt(0, QColor::fromRgbF(0, 0, 0, 0.05));
  g.setColorAt(1, QColor::fromRgbF(0, 0, 0, 0.35));

  p.setCompositionMode(QPainter::CompositionMode_DestinationOver);
  p.setBrush(QBrush(g));
  p.drawRoundedRect(r, radius, radius);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);

  // text
  const QPoint c = r.center();
  p.setPen(QColor(0xff, 0xff, 0xff));
  p.setRenderHint(QPainter::TextAntialiasing);
  if (alert.size == cereal::ControlsState::AlertSize::SMALL) {
    p.setFont(InterFont(74, QFont::DemiBold));
    p.drawText(r, Qt::AlignCenter, alert.text1);
  } else if (alert.size == cereal::ControlsState::AlertSize::MID) {
    p.setFont(InterFont(88, QFont::Bold));
    p.drawText(QRect(0, c.y() - 125, width(), 150), Qt::AlignHCenter | Qt::AlignTop, alert.text1);
    p.setFont(InterFont(66));
    p.drawText(QRect(0, c.y() + 21, width(), 90), Qt::AlignHCenter, alert.text2);
  } else if (alert.size == cereal::ControlsState::AlertSize::FULL) {
    bool l = alert.text1.length() > 15;
    p.setFont(InterFont(l ? 132 : 177, QFont::Bold));
    p.drawText(QRect(0, r.y() + (l ? 240 : 270), width(), 600), Qt::AlignHCenter | Qt::TextWordWrap, alert.text1);
    p.setFont(InterFont(88));
    p.drawText(QRect(0, r.height() - (l ? 361 : 420), width(), 300), Qt::AlignHCenter | Qt::TextWordWrap, alert.text2);
  }
}
