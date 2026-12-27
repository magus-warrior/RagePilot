#include <cassert>
#include <cmath>
#include <string>
#include <tuple>
#include <vector>

#include <QDebug>
#include "selfdrive/ui/qt/offroad/rage_overview.h"
#include "selfdrive/ui/qt/offroad/reboot_dialog.h"
#include "selfdrive/ui/qt/offroad/toadpilot_api.h"

#include "common/watchdog.h"
#include "common/util.h"
#include "selfdrive/ui/qt/network/networking.h"
#include "selfdrive/ui/qt/offroad/settings.h"
#include "selfdrive/ui/qt/qt_window.h"
#include "selfdrive/ui/qt/widgets/prime.h"
#include "selfdrive/ui/qt/widgets/scrollview.h"
#include "selfdrive/ui/qt/widgets/ssh_keys.h"

#include "selfdrive/frogpilot/ui/qt/offroad/frogpilot_settings.h"

TogglesPanel::TogglesPanel(SettingsWindow *parent) : ListWidget(parent) {
  // param, title, desc, icon
  std::vector<std::tuple<QString, QString, QString, QString>> toggle_defs{
    {
      "OpenpilotEnabledToggle",
      tr("Enable openpilot"),
      tr("Use the openpilot system for adaptive cruise control and lane keep driver assistance. Your attention is required at all times to use this feature. Changing this setting takes effect when the car is powered off."),
      "../assets/offroad/icon_openpilot.png",
    },
    {
      "ExperimentalLongitudinalEnabled",
      tr("openpilot Longitudinal Control (Alpha)"),
      QString("<b>%1</b><br><br>%2")
      .arg(tr("WARNING: openpilot longitudinal control is in alpha for this car and will disable Automatic Emergency Braking (AEB)."))
      .arg(tr("On this car, openpilot defaults to the car's built-in ACC instead of openpilot's longitudinal control. "
              "Enable this to switch to openpilot longitudinal control. Enabling Experimental mode is recommended when enabling openpilot longitudinal control alpha.")),
      "../assets/offroad/icon_speed_limit.png",
    },
    {
      "ExperimentalMode",
      tr("Experimental Mode"),
      "",
      "../assets/img_experimental_white.svg",
    },
    {
      "DisengageOnAccelerator",
      tr("Disengage on Accelerator Pedal"),
      tr("When enabled, pressing the accelerator pedal will disengage openpilot."),
      "../assets/offroad/icon_disengage_on_accelerator.svg",
    },
    {
      "IsLdwEnabled",
      tr("Enable Lane Departure Warnings"),
      tr("Receive alerts to steer back into the lane when your vehicle drifts over a detected lane line without a turn signal activated while driving over 31 mph (50 km/h)."),
      "../assets/offroad/icon_warning.png",
    },
    {
      "RecordFront",
      tr("Record and Upload Driver Camera"),
      tr("Upload data from the driver facing camera and help improve the driver monitoring algorithm."),
      "../assets/offroad/icon_monitoring.png",
    },
    {
      "IsMetric",
      tr("Use Metric System"),
      tr("Display speed in km/h instead of mph."),
      "../assets/offroad/icon_metric.png",
    },
#ifdef ENABLE_MAPS
    {
      "NavSettingTime24h",
      tr("Show ETA in 24h Format"),
      tr("Use 24h format instead of am/pm"),
      "../assets/offroad/icon_metric.png",
    },
    {
      "NavSettingLeftSide",
      tr("Show Map on Left Side of UI"),
      tr("Show map on left side when in split screen view."),
      "../assets/offroad/icon_road.png",
    },
#endif
  };


  std::vector<QString> longi_button_texts{tr("Aggressive"), tr("Standard"), tr("Relaxed")};
  long_personality_setting = new ButtonParamControl("LongitudinalPersonality", tr("Driving Personality"),
                                          tr("Standard is recommended. In aggressive mode, openpilot will follow lead cars closer and be more aggressive with the gas and brake. "
                                             "In relaxed mode openpilot will stay further away from lead cars. On supported cars, you can cycle through these personalities with "
                                             "your steering wheel distance button."),
                                          "../assets/offroad/icon_speed_limit.png",
                                          longi_button_texts);

  // set up uiState update for personality setting
  QObject::connect(uiState(), &UIState::uiUpdate, this, &TogglesPanel::updateState);

  for (auto &[param, title, desc, icon] : toggle_defs) {
    auto toggle = new ParamControl(param, title, desc, icon, this);

    bool locked = params.getBool((param + "Lock").toStdString());
    toggle->setEnabled(!locked);

    addItem(toggle);
    toggles[param.toStdString()] = toggle;

    // insert longitudinal personality after NDOG toggle
    if (param == "DisengageOnAccelerator") {
      addItem(long_personality_setting);
    }
  }

  // Toggles with confirmation dialogs
  toggles["ExperimentalMode"]->setActiveIcon("../assets/img_experimental.svg");
  toggles["ExperimentalMode"]->setConfirmation(true, true);
  toggles["ExperimentalLongitudinalEnabled"]->setConfirmation(true, false);

  connect(toggles["ExperimentalLongitudinalEnabled"], &ToggleControl::toggleFlipped, [=]() {
    updateToggles();
  });

  // FrogPilot signals
  connect(toggles["IsMetric"], &ToggleControl::toggleFlipped, [=](bool metric) {
    updateMetric(metric);
  });
}

void TogglesPanel::updateState(const UIState &s) {
  const SubMaster &sm = *(s.sm);

  if (sm.updated("controlsState")) {
    auto personality = sm["controlsState"].getControlsState().getPersonality();
    if (personality != s.scene.personality && s.scene.started && isVisible()) {
      long_personality_setting->setCheckedButton(static_cast<int>(personality));
    }
    uiState()->scene.personality = personality;
  }
}

void TogglesPanel::expandToggleDescription(const QString &param) {
  toggles[param.toStdString()]->showDescription();
}

void TogglesPanel::showEvent(QShowEvent *event) {
  updateToggles();
}

void TogglesPanel::updateToggles() {
  UIState *s = uiState();
  UIScene &scene = s->scene;

  auto disengage_on_accelerator_toggle = toggles["DisengageOnAccelerator"];
  disengage_on_accelerator_toggle->setVisible(!scene.always_on_lateral);
  auto driver_camera_toggle = toggles["RecordFront"];
  driver_camera_toggle->setVisible(!(scene.no_logging && scene.no_uploads));
  auto nav_settings_left_toggle = toggles["NavSettingLeftSide"];
  nav_settings_left_toggle->setVisible(!scene.full_map);

  auto experimental_mode_toggle = toggles["ExperimentalMode"];
  auto op_long_toggle = toggles["ExperimentalLongitudinalEnabled"];
  const QString e2e_description = QString("%1<br>"
                                          "<h4>%2</h4><br>"
                                          "%3<br>"
                                          "<h4>%4</h4><br>"
                                          "%5<br>")
                                  .arg(tr("openpilot defaults to driving in <b>chill mode</b>. Experimental mode enables <b>alpha-level features</b> that aren't ready for chill mode. Experimental features are listed below:"))
                                  .arg(tr("End-to-End Longitudinal Control"))
                                  .arg(tr("Let the driving model control the gas and brakes. openpilot will drive as it thinks a human would, including stopping for red lights and stop signs. "
                                          "Since the driving model decides the speed to drive, the set speed will only act as an upper bound. This is an alpha quality feature; "
                                          "mistakes should be expected."))
                                  .arg(tr("New Driving Visualization"))
                                  .arg(tr("The driving visualization will transition to the road-facing wide-angle camera at low speeds to better show some turns. The Experimental mode logo will also be shown in the top right corner."));

  auto cp_bytes = params.get("CarParamsPersistent");
  if (!cp_bytes.empty()) {
    AlignedBuffer aligned_buf;
    capnp::FlatArrayMessageReader cmsg(aligned_buf.align(cp_bytes.data(), cp_bytes.size()));
    cereal::CarParams::Reader CP = cmsg.getRoot<cereal::CarParams>();

    if (!CP.getExperimentalLongitudinalAvailable()) {
      params.remove("ExperimentalLongitudinalEnabled");
    }
    op_long_toggle->setVisible(CP.getExperimentalLongitudinalAvailable());
    if (hasLongitudinalControl(CP)) {
      // normal description and toggle
      experimental_mode_toggle->setEnabled(true);
      experimental_mode_toggle->setDescription(e2e_description);
      long_personality_setting->setEnabled(true);
    } else {
      // no long for now
      experimental_mode_toggle->setEnabled(false);
      long_personality_setting->setEnabled(false);
      params.remove("ExperimentalMode");

      const QString unavailable = tr("Experimental mode is currently unavailable on this car since the car's stock ACC is used for longitudinal control.");

      QString long_desc = unavailable + " " + \
                          tr("openpilot longitudinal control may come in a future update.");
      if (CP.getExperimentalLongitudinalAvailable()) {
        long_desc = tr("Enable the openpilot longitudinal control (alpha) toggle to allow Experimental mode.");
      }
      experimental_mode_toggle->setDescription("<b>" + long_desc + "</b><br><br>" + e2e_description);
    }

    experimental_mode_toggle->refresh();
  } else {
    experimental_mode_toggle->setDescription(e2e_description);
    op_long_toggle->setVisible(false);
  }
}

DevicePanel::DevicePanel(SettingsWindow *parent) : ListWidget(parent) {
  setSpacing(50);
  addItem(new LabelControl(tr("Dongle ID"), getDongleId().value_or(tr("N/A"))));
  addItem(new LabelControl(tr("Serial"), params.get("HardwareSerial").c_str()));

  pair_device = new ButtonControl(tr("Pair Device"), tr("PAIR"),
                                  tr("Pair your device with comma connect (connect.comma.ai) and claim your comma prime offer."));
  connect(pair_device, &ButtonControl::clicked, [=]() {
    PairingPopup popup(this);
    popup.exec();
  });
  addItem(pair_device);

  // offroad-only buttons

  auto dcamBtn = new ButtonControl(tr("Driver Camera"), tr("PREVIEW"),
                                   tr("Preview the driver facing camera to ensure that driver monitoring has good visibility. (vehicle must be off)"));
  connect(dcamBtn, &ButtonControl::clicked, [=]() { emit showDriverView(); });
  addItem(dcamBtn);

  auto resetCalibBtn = new ButtonControl(tr("Reset Calibration"), tr("RESET"), "");
  connect(resetCalibBtn, &ButtonControl::showDescriptionEvent, this, &DevicePanel::updateCalibDescription);
  connect(resetCalibBtn, &ButtonControl::clicked, [&]() {
    if (ConfirmationDialog::confirm(tr("Are you sure you want to reset calibration?"), tr("Reset"), this)) {
      params.remove("CalibrationParams");
      params.remove("LiveTorqueParameters");
      params_cache.remove("CalibrationParams");
      params_cache.remove("LiveTorqueParameters");
    }
  });
  addItem(resetCalibBtn);

  auto retrainingBtn = new ButtonControl(tr("Review Training Guide"), tr("REVIEW"), tr("Review the rules, features, and limitations of openpilot"));
  connect(retrainingBtn, &ButtonControl::clicked, [=]() {
    if (ConfirmationDialog::confirm(tr("Are you sure you want to review the training guide?"), tr("Review"), this)) {
      emit reviewTrainingGuide();
    }
  });
  addItem(retrainingBtn);

  if (Hardware::TICI()) {
    auto regulatoryBtn = new ButtonControl(tr("Regulatory"), tr("VIEW"), "");
    connect(regulatoryBtn, &ButtonControl::clicked, [=]() {
      const std::string txt = util::read_file("../assets/offroad/fcc.html");
      ConfirmationDialog::rich(QString::fromStdString(txt), this);
    });
    addItem(regulatoryBtn);
  }

  auto translateBtn = new ButtonControl(tr("Change Language"), tr("CHANGE"), "");
  connect(translateBtn, &ButtonControl::clicked, [=]() {
    QMap<QString, QString> langs = getSupportedLanguages();
    QString selection = MultiOptionDialog::getSelection(tr("Select a language"), langs.keys(), langs.key(uiState()->language), this);
    if (!selection.isEmpty()) {
      // put language setting, exit Qt UI, and trigger fast restart
      params.put("LanguageSetting", langs[selection].toStdString());
      qApp->exit(18);
      watchdog_kick(0);
    }
  });
  addItem(translateBtn);

  QObject::connect(uiState(), &UIState::primeTypeChanged, [this] (PrimeType type) {
    pair_device->setVisible(type == PrimeType::UNPAIRED);
  });
  QObject::connect(uiState(), &UIState::offroadTransition, [=](bool offroad) {
    for (auto btn : findChildren<ButtonControl *>()) {
      if (btn != pair_device) {
        btn->setEnabled(offroad);
      }
    }
  });

  // power buttons
  QHBoxLayout *power_layout = new QHBoxLayout();
  power_layout->setSpacing(30);

  QPushButton *reboot_btn = new QPushButton(tr("Reboot"));
  reboot_btn->setObjectName("reboot_btn");
  power_layout->addWidget(reboot_btn);
  QObject::connect(reboot_btn, &QPushButton::clicked, this, &DevicePanel::reboot);

  QPushButton *poweroff_btn = new QPushButton(tr("Power Off"));
  poweroff_btn->setObjectName("poweroff_btn");
  power_layout->addWidget(poweroff_btn);
  QObject::connect(poweroff_btn, &QPushButton::clicked, this, &DevicePanel::poweroff);

  if (!Hardware::PC()) {
    connect(uiState(), &UIState::offroadTransition, poweroff_btn, &QPushButton::setVisible);
  }

  setStyleSheet(R"(
    #reboot_btn { height: 120px; border-radius: 15px; background-color: #393939; }
    #reboot_btn:pressed { background-color: #4a4a4a; }
    #poweroff_btn { height: 120px; border-radius: 15px; background-color: #E22C2C; }
    #poweroff_btn:pressed { background-color: #FF2424; }
  )");
  addItem(power_layout);
}

void DevicePanel::updateCalibDescription() {
  QString desc =
      tr("openpilot requires the device to be mounted within 4° left or right and "
         "within 5° up or 9° down. openpilot is continuously calibrating, resetting is rarely required.");
  std::string calib_bytes = params.get("CalibrationParams");
  if (!calib_bytes.empty()) {
    try {
      AlignedBuffer aligned_buf;
      capnp::FlatArrayMessageReader cmsg(aligned_buf.align(calib_bytes.data(), calib_bytes.size()));
      auto calib = cmsg.getRoot<cereal::Event>().getLiveCalibration();
      if (calib.getCalStatus() != cereal::LiveCalibrationData::Status::UNCALIBRATED) {
        double pitch = calib.getRpyCalib()[1] * (180 / M_PI);
        double yaw = calib.getRpyCalib()[2] * (180 / M_PI);
        desc += tr(" Your device is pointed %1° %2 and %3° %4.")
                    .arg(QString::number(std::abs(pitch), 'g', 1), pitch > 0 ? tr("down") : tr("up"),
                         QString::number(std::abs(yaw), 'g', 1), yaw > 0 ? tr("left") : tr("right"));
      }
    } catch (kj::Exception) {
      qInfo() << "invalid CalibrationParams";
    }
  }
  qobject_cast<ButtonControl *>(sender())->setDescription(desc);
}

void DevicePanel::reboot() {
  if (!confirmGatedReboot(this, tr("Reboot device?"))) return;
  auto *api = new ToadPilotApi(this);
  api->request("/reboot_device", {}, true, [this, api](const QJsonObject &, const QString &error) {
    api->deleteLater();
    if (!error.isEmpty()) {
      ConfirmationDialog::alert(error, this);
      return;
    }
    ConfirmationDialog waiting(tr("Checking vehicle state…"), "", tr("Cancel"), false, this, true);
    auto *label = waiting.findChild<QLabel *>();
    ToadPilotApi status;
    QTimer poll;
    bool busy = false;
    QObject::connect(&poll, &QTimer::timeout, &waiting, [&] {
      if (busy) return;
      busy = true;
      status.request("/ragepilot/model-reboot", {}, false, [&](const QJsonObject &state, const QString &err) {
        busy = false;
        if (label) label->setText(err.isEmpty() ? state.value("message").toString() : err);
        if (err.isEmpty() && !state.value("pending").toBool()) waiting.accept();
      });
    });
    poll.start(300);
    if (!waiting.exec()) {
      auto *cancel = new ToadPilotApi(this);
      cancel->request("/ragepilot/model-reboot", {{"cancelDevice", true}}, true,
                      [cancel](const QJsonObject &, const QString &) { cancel->deleteLater(); });
    }
  });
}

void DevicePanel::poweroff() {
  if (!uiState()->engaged()) {
    if (ConfirmationDialog::confirm(tr("Are you sure you want to power off?"), tr("Power Off"), this)) {
      // Check engaged again in case it changed while the dialog was open
      if (!uiState()->engaged()) {
        params.putBool("DoShutdown", true);
      }
    }
  } else {
    ConfirmationDialog::alert(tr("Disengage to Power Off"), this);
  }
}

void DevicePanel::showEvent(QShowEvent *event) {
  pair_device->setVisible(uiState()->primeType() == PrimeType::UNPAIRED);
  ListWidget::showEvent(event);
}

void SettingsWindow::hideEvent(QHideEvent *event) {
  closeMapBoxInstructions();
  closeMapSelection();
  closePanel();
  closeParentToggle();

  mapboxInstructionsOpen = false;
  mapSelectionOpen = false;
  panelOpen = false;
  parentToggleOpen = false;
  subParentToggleOpen = false;
}

void SettingsWindow::showEvent(QShowEvent *event) {
  setCurrentPanel(5);
}

void SettingsWindow::setCurrentPanel(int index, const QString &param) {
  panel_widget->setCurrentIndex(index);
  nav_btns->button(index)->setChecked(true);
  if (index == 4 && param == "DrivingResponse") {
    emit openDrivingResponse();
  } else if (index == 2 && !param.isEmpty()) {
    emit expandToggleDescription(param);
  }
}

SettingsWindow::SettingsWindow(QWidget *parent) : QFrame(parent) {

  auto *navigation = new QHBoxLayout;
  navigation->setContentsMargins(0, 0, 0, 0);
  navigation->setSpacing(14);
  panel_widget = new QStackedWidget;
  panel_widget->setObjectName("settingsBody");

  auto *close_btn = new QPushButton(tr("← Back"));
  close_btn->setObjectName("settingsBack");
  close_btn->setMinimumSize(194, 86);
  navigation->addWidget(close_btn);
  navigation->addSpacing(22);
  QObject::connect(close_btn, &QPushButton::clicked, [this]() {
    if (mapboxInstructionsOpen) {
      closeMapBoxInstructions();
      mapboxInstructionsOpen = false;
    } else if (mapSelectionOpen) {
      closeMapSelection();
      mapSelectionOpen = false;
    } else if (subParentToggleOpen) {
      closeSubParentToggle();
      subParentToggleOpen = false;
    } else if (parentToggleOpen) {
      closeParentToggle();
      parentToggleOpen = false;
    } else if (panelOpen) {
      closePanel();
      panelOpen = false;
    } else {
      closeSettings();
    }
  });

  // setup panels
  DevicePanel *device = new DevicePanel(this);
  QObject::connect(device, &DevicePanel::reviewTrainingGuide, this, &SettingsWindow::reviewTrainingGuide);
  QObject::connect(device, &DevicePanel::showDriverView, this, &SettingsWindow::showDriverView);

  TogglesPanel *toggles = new TogglesPanel(this);
  QObject::connect(this, &SettingsWindow::expandToggleDescription, toggles, &TogglesPanel::expandToggleDescription);

  // FrogPilot panels
  QObject::connect(toggles, &TogglesPanel::updateMetric, this, &SettingsWindow::updateMetric);

  FrogPilotSettingsWindow *frogpilotSettingsWindow = new FrogPilotSettingsWindow(this);
  QObject::connect(frogpilotSettingsWindow, &FrogPilotSettingsWindow::closeMapBoxInstructions, [this]() {mapboxInstructionsOpen=false;});
  QObject::connect(frogpilotSettingsWindow, &FrogPilotSettingsWindow::openMapBoxInstructions, [this]() {mapboxInstructionsOpen=true;});
  QObject::connect(frogpilotSettingsWindow, &FrogPilotSettingsWindow::openMapSelection, [this]() {mapSelectionOpen=true;});
  QObject::connect(frogpilotSettingsWindow, &FrogPilotSettingsWindow::openPanel, [this]() {panelOpen=true;});
  QObject::connect(frogpilotSettingsWindow, &FrogPilotSettingsWindow::openParentToggle, [this]() {parentToggleOpen=true;});
  QObject::connect(frogpilotSettingsWindow, &FrogPilotSettingsWindow::openSubParentToggle, [this]() {subParentToggleOpen=true;});

  QList<QPair<QString, QWidget *>> panels = {
    {tr("Device"), device},
    {tr("Network"), new Networking(this)},
    {tr("Preferences"), toggles},
    {tr("Software"), new SoftwarePanel(this)},
    {tr("Controls"), frogpilotSettingsWindow},
  };

  nav_btns = new QButtonGroup(this);
  for (auto &[name, panel] : panels) {
    QPushButton *btn = new QPushButton(name);
    btn->setCheckable(true);
    btn->setChecked(nav_btns->buttons().size() == 0);
    btn->setObjectName("settingsTab");
    btn->setMinimumHeight(86);
    nav_btns->addButton(btn, panel_widget->count());
    navigation->addWidget(btn, 1);

    const int lr_margin = name != tr("Network") ? 50 : 0;  // Network panel handles its own margins
    panel->setContentsMargins(lr_margin, 25, lr_margin, 25);

    ScrollView *panel_frame = new ScrollView(panel, this);
    panel_widget->addWidget(panel_frame);

    QObject::connect(btn, &QPushButton::clicked, [=, w = panel_frame]() {
      if (w->widget() == frogpilotSettingsWindow) {
        bool tuningLevelConfirmed = params.getBool("TuningLevelConfirmed");

        if (!tuningLevelConfirmed) {
          int frogpilotHours = paramsTracking.getInt("FrogPilotMinutes") / 60;
          int openpilotHours = params.getInt("openpilotMinutes") / 60;

          if (frogpilotHours < 1 && openpilotHours < 100) {
            if (ConfirmationDialog::alert(tr("Welcome to RAGE PILOT! Since you're new here, the \"Minimal\" toggle preset has been applied, but you can change this at any time via the 'Tuning Level' button!"), this, true)) {
              params.putBool("TuningLevelConfirmed", true);
              params.putInt("TuningLevel", 0);
            }
          } else if (frogpilotHours < 50 && openpilotHours < 100) {
            if (ConfirmationDialog::alert(tr("Since you're fairly new to RAGE PILOT, the \"Minimal\" toggle preset has been applied, but you can change this at any time via the 'Tuning Level' button!"), this, true)) {
              params.putBool("TuningLevelConfirmed", true);
              params.putInt("TuningLevel", 0);
            }
          } else if (frogpilotHours < 100) {
            if (openpilotHours >= 100) {
              if (ConfirmationDialog::alert(tr("Since you're experienced with openpilot, the \"Standard\" toggle preset has been applied, but you can change this at any time via the 'Tuning Level' button!"), this, true)) {
                params.putBool("TuningLevelConfirmed", true);
                params.putInt("TuningLevel", 1);
              }
            } else {
              if (ConfirmationDialog::alert(tr("Since you're experienced with RAGE PILOT, the \"Standard\" toggle preset has been applied, but you can change this at any time via the 'Tuning Level' button!"), this, true)) {
                params.putBool("TuningLevelConfirmed", true);
                params.putInt("TuningLevel", 1);
              }
            }
          } else if (frogpilotHours >= 100) {
            if (ConfirmationDialog::alert(tr("Since you're very experienced with RAGE PILOT, the \"Advanced\" toggle preset has been applied, but you can change this at any time via the 'Tuning Level' button!"), this, true)) {
              params.putBool("TuningLevelConfirmed", true);
              params.putInt("TuningLevel", 2);
            }
          }
        }
      }

      if (mapboxInstructionsOpen) {
        closeMapBoxInstructions();
        mapboxInstructionsOpen = false;
      }
      if (mapSelectionOpen) {
        closeMapSelection();
        mapSelectionOpen = false;
      }
      if (panelOpen) {
        closePanel();
        panelOpen = false;
      }
      if (parentToggleOpen) {
        closeParentToggle();
        parentToggleOpen = false;
      }
      btn->setChecked(true);
      panel_widget->setCurrentWidget(w);
    });
  }
  // Append the overview to keep external deep links (0–4) stable.
  auto *overview = new RageOverview([this,device](RageOverview::Action action) {
    if (action == RageOverview::Restart) {
      nav_btns->button(0)->click();
      device->findChild<QPushButton *>("reboot_btn")->click();
      return;
    }
    nav_btns->button(4)->click();
    emit openQuickControl(static_cast<int>(action));
  });
  overview->setObjectName("rageOverview");
  auto *overviewTab = new QPushButton(tr("Overview"));
  overviewTab->setObjectName("settingsTab");
  overviewTab->setCheckable(true);
  overviewTab->setMinimumHeight(86);
  nav_btns->addButton(overviewTab, panel_widget->addWidget(overview));
  navigation->insertWidget(2, overviewTab, 1);
  connect(overviewTab, &QPushButton::clicked, this, [this] {
    if (mapboxInstructionsOpen) emit closeMapBoxInstructions();
    if (mapSelectionOpen) emit closeMapSelection();
    if (subParentToggleOpen) emit closeSubParentToggle();
    if (parentToggleOpen) emit closeParentToggle();
    if (panelOpen) emit closePanel();
    mapboxInstructionsOpen = mapSelectionOpen = subParentToggleOpen = parentToggleOpen = panelOpen = false;
    setCurrentPanel(5);
  });
  auto refresh = [this,overview] {
    if (panel_widget->currentWidget()!=overview || !isVisible()) return;
    auto read = [this](const char *key) { return QString::fromStdString(params.get(key)); };
    const QString model = read("Model");
    const int index = read("AvailableModels").split(',').indexOf(model);
    QString name = read("AvailableModelNames").split(',').value(index).section(" (",0,0);
    if (name.isEmpty()) name = model.isEmpty() ? tr("Unavailable") : model;
    bool metric = params.getBool("IsMetric");
    auto tracked = [this](const char *key) { return QString::fromStdString(paramsTracking.get(key)); };
    bool hasKm, hasMin;
    double km = tracked("FrogPilotKilometers").toDouble(&hasKm);
    int minutes = int(tracked("FrogPilotMinutes").toDouble(&hasMin));
    QString trips = tracked("FrogPilotDrives");
    overview->summary(name, trips.isEmpty() ? "—" : trips,
      hasKm ? locale().toString(qRound(km * (metric ? 1. : .621371))) + (metric ? " km" : " mi") : "—",
      hasMin ? tr("%1 h %2 m").arg(minutes/60).arg(minutes%60) : "—");
    RageOverview::Sample value;
    auto &sm = *uiState()->sm;
    const uint64_t now = nanos_since_boot();
    auto recent = [now](uint64_t t) { return t<=now && now-t<=1500000000ULL; };
    if (sm.valid("deviceState") && sm.alive("deviceState") && recent(sm.rcv_time("deviceState")) &&
        recent(sm["deviceState"].getLogMonoTime())) {
      const auto state = sm["deviceState"].getDeviceState();
      double sum=0;
      int count=0;
      for (auto load : state.getCpuUsagePercent()) {
        if (load>=0 && load<=100) { sum+=load; ++count; }
      }
      value = {count ? sum/count : -1., double(state.getMemoryUsagePercent()),
               double(state.getMaxTempC()), double(state.getFreeSpacePercent()), true};
    }
    overview->sample(now/1000000000ULL, value);
  };
  auto *hal = new ToadPilotApi(overview);
  overview->answer = [hal](QString id, bool yes) {
    if (!uiState()->scene.started)
      hal->request("/hal/question", {{"id",id},{"answer",yes}}, true, [](const QJsonObject &,const QString &) {});
  };
  auto *sampling = new QTimer(overview);
  connect(sampling, &QTimer::timeout, overview, [overview,hal] {
    if (!overview->isVisible() || uiState()->scene.started) {
      overview->question({}, {}, 0);
      return;
    }
    hal->request("/hal/question", {}, false, [overview](const QJsonObject &q,const QString &error) {
      const bool valid = error.isEmpty() && q.value("active").toBool() && overview->isVisible() && !uiState()->scene.started;
      overview->question(q.value("id").toString(), q.value("page").toString(), valid ? q.value("remaining").toInt()-800 : 0);
    },800);
  });
  connect(sampling, &QTimer::timeout, overview, refresh);
  connect(panel_widget, &QStackedWidget::currentChanged, overview, refresh);
  sampling->start(1000);
  auto *spectrum = new QFrame(this);
  spectrum->setObjectName("settingsSpectrum");
  spectrum->setFixedHeight(4);
  auto *main_layout = new QVBoxLayout(this);
  main_layout->setContentsMargins(32, 24, 32, 20);
  main_layout->setSpacing(18);
  main_layout->addLayout(navigation);
  main_layout->addWidget(spectrum);
  main_layout->addWidget(panel_widget, 1);

  setStyleSheet(R"(
    * { color: white; font-size: 50px; }
    SettingsWindow { background-color: #0c0721; }
    QStackedWidget#settingsBody, ScrollView { background-color: #19122e; border-radius: 22px; }
    QFrame#settingsSpectrum {
      background: qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #ff528f,stop:.20 #ffaf5e,
        stop:.40 #ebf981,stop:.60 #66f3d6,stop:.80 #68a7ff,stop:1 #c377ff);
    }
    QPushButton#settingsTab, QPushButton#settingsBack { color: #d8ceee; background: #211b36;
      border: 2px solid #4b405f; border-radius: 16px; padding: 0 16px; font-size: 32px; font-weight: 600; }
    QPushButton#settingsBack { color: #86f6e7; background: #122329; border-color: #385b61; }
    QPushButton#settingsTab:checked { color: #110c23; background: qlineargradient(x1:0,y1:0,x2:1,y2:1,
      stop:0 #72fff1, stop:.5 #6edeff, stop:1 #ce91ff); border-color: #aeffff; }
    QPushButton#settingsTab:pressed, QPushButton#settingsBack:pressed { background: #665187; color: white; }
  )");
}
