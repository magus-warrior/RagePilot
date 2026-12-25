#pragma once

#include <QTimer>
#include "common/timing.h"
#include "selfdrive/ui/ui.h"
#include "selfdrive/ui/qt/widgets/input.h"

// Inform the user from the UI's current subscriptions. Fleet Manager checks
// independently after confirmation, including when the scene says offroad.
inline bool confirmGatedReboot(QWidget *parent, const QString &question) {
  ConfirmationDialog dialog(question, QObject::tr("Reboot"), QObject::tr("Cancel"), false, parent, true);
  auto *prompt = dialog.findChild<QLabel *>();
  QTimer watcher(&dialog);
  auto refresh = [&] {
    auto &sm = *uiState()->sm;
    const uint64_t now = nanos_since_boot();
    QString hint;
    const auto fresh = [&](const char *service) {
      const uint64_t received = sm.rcv_time(service);
      const uint64_t timestamp = sm[service].getLogMonoTime();
      return sm.alive(service) && sm.valid(service) && received <= now && now - received < 500000000ULL &&
             timestamp <= now && now - timestamp < 500000000ULL;
    };
    if (!fresh("carState")) {
      if (prompt) prompt->setText(question + "\n" + QObject::tr("Waiting for vehicle data."));
      return;
    }
    const auto car = sm["carState"].getCarState();
    if (!car.getCanValid() || !car.hasCruiseState()) {
      hint = QObject::tr("Waiting for vehicle data.");
    } else if (car.getCruiseState().getAvailable() || car.getCruiseState().getEnabled()) {
      hint = QObject::tr("Turn off cruise to continue.");
    } else if (!fresh("carControl") || !fresh("controlsState")) {
      hint = QObject::tr("Waiting for control data.");
    } else {
      const auto command = sm["carControl"].getCarControl();
      if (sm["controlsState"].getControlsState().getEnabled() || command.getEnabled() ||
          command.getLatActive() || command.getLongActive()) {
        hint = QObject::tr("Waiting for driving controls to disengage.");
      }
    }
    if (prompt) prompt->setText(hint.isEmpty() ? question : question + "\n" + hint);
  };
  QObject::connect(&watcher, &QTimer::timeout, &dialog, refresh);
  refresh();
  watcher.start(100);
  return dialog.exec() == QDialog::Accepted;
}
