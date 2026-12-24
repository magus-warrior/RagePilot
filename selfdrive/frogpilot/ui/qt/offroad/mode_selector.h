#pragma once

#include <array>
#include <QButtonGroup>
#include <QFrame>
#include <QGridLayout>
#include <QLabel>
#include <QPainter>
#include <QPushButton>
#include <QVariantAnimation>
#include <QVBoxLayout>

#include "common/params.h"

// Only the two changing buttons repaint during the short selection fade.
class ModeButton : public QPushButton {
public:
  ModeButton(const QString &name, QWidget *parent) : QPushButton(name, parent) {
    setMinimumHeight(96);
    setCheckable(true);
    fade.setDuration(180);
    fade.setEasingCurve(QEasingCurve::OutCubic);
    connect(&fade, &QVariantAnimation::valueChanged, this, [this](const QVariant &value) {
      amount = value.toReal();
      update();
    });
    connect(this, &QPushButton::toggled, this, [this](bool checked) {
      fade.stop();
      if (!isVisible()) {
        amount = checked;
      } else {
        fade.setStartValue(amount);
        fade.setEndValue(checked ? 1. : 0.);
        fade.start();
      }
    });
  }

protected:
  void paintEvent(QPaintEvent *) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const auto area = QRectF(rect()).adjusted(2, 2, -2, -2);
    p.setBrush(QColor("#25183e"));
    p.setPen(QPen(QColor("#805493"), 2));
    p.drawRoundedRect(area, 16, 16);
    QLinearGradient fill(area.topLeft(), area.bottomRight());
    fill.setColorAt(0., QColor("#66ffef"));
    fill.setColorAt(.52, QColor("#60dfff"));
    fill.setColorAt(1., QColor("#d59aff"));
    p.setOpacity(isDown() ? .8 : amount);
    p.setBrush(fill);
    p.setPen(QPen(QColor("#e5faff"), 2));
    p.drawRoundedRect(area, 16, 16);
    p.setOpacity(1.);
    QFont face = font();
    face.setBold(true);
    face.setPixelSize(38);
    while (face.pixelSize() > 24 && QFontMetrics(face).horizontalAdvance(text()) > width()-22)
      face.setPixelSize(face.pixelSize()-1);
    p.setFont(face);
    p.setPen(amount > .55 || isDown() ? QColor("#0c0a26") : QColor("#fcf5ff"));
    p.drawText(rect(), Qt::AlignCenter, text());
  }

private:
  QVariantAnimation fade;
  qreal amount = 0.;
};

class ModeSelector : public QFrame {
public:
  struct Choice {
    const char *value;
    QString name, label, description;
  };

  ModeSelector(const char *key, const QString &heading, const QString &note, std::array<Choice, 3> options,
               int initial, QWidget *parent) : QFrame(parent), key(key), options(options), initial(initial) {
    setStyleSheet(R"(
      QFrame#steeringMode, QFrame#roadStyle {
        background: qlineargradient(x1:0,y1:0,x2:1,y2:1,stop:0 #100e30,stop:.68 #261344,stop:1 #441449);
        border: 2px solid #a04dba; border-radius: 24px; }
      QLabel { background: transparent; color: #e6d9ff; font-size: 28px; }
      QLabel#modeTitle { color: #fcf7ff; font-size: 44px; font-weight: 600; }
      QLabel#modeNote { color: #76ebff; font-size: 27px; }
    )");
    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(32, 20, 32, 20);
    layout->setSpacing(14);
    auto *header = new QHBoxLayout();
    auto *title = new QLabel(heading, this);
    title->setObjectName("modeTitle");
    header->addWidget(title, 1);
    auto *info = new QLabel(note, this);
    info->setObjectName("modeNote");
    header->addWidget(info);
    layout->addLayout(header);
    auto *grid = new QGridLayout();
    grid->setHorizontalSpacing(16);
    grid->setVerticalSpacing(6);
    for (int i = 0; i < int(options.size()); ++i) {
      const auto &option = options[i];
      auto *button = new ModeButton(option.name, this);
      button->setAccessibleName(option.name + " / " + option.label);
      modes.addButton(button, i);
      grid->setColumnStretch(i, 1);
      grid->addWidget(button, 0, i);
      grid->addWidget(new QLabel(option.label, this), 1, i, Qt::AlignCenter);
    }
    layout->addLayout(grid);
    detail = new QLabel(this);
    detail->setWordWrap(true);
    layout->addWidget(detail);
    connect(&modes, QOverload<int>::of(&QButtonGroup::buttonClicked), this, [this](int id) {
      const auto value = this->options[id].value;
      const bool saved = params.put(this->key, value) == 0 && params.get(this->key) == value;
      reload();
      if (!saved) detail->setText(tr("Could not save selection."));
    });
    reload();
  }

protected:
  void showEvent(QShowEvent *event) override {
    QFrame::showEvent(event);
    reload();
  }

private:
  void reload() {
    auto value = params.get(key);
    if (std::string(key) == "RagePilotSteeringMode" && value == "pulse") value = "carrot";
    int id = value.empty() ? initial : 0;
    for (int i = 0; i < int(options.size()); ++i) {
      if (value == options[i].value) id = i;
    }
    modes.button(id)->setChecked(true);
    detail->setText(options[id].description);
  }
  const char *key;
  std::array<Choice, 3> options;
  int initial;
  Params params;
  QButtonGroup modes;
  QLabel *detail;
};

class SteeringModeControl : public ModeSelector {
public:
  explicit SteeringModeControl(QWidget *parent = nullptr)
      : ModeSelector("RagePilotSteeringMode", tr("Steering mode"), tr("Applies with cruise MAIN off"), {{
          {"solo", tr("Solo"), tr("Model only"), tr("Follow the driving model without extra lane adjustments.")},
          {"carrot", tr("CarrotPilot"), tr("Model + torque"), tr("Follow the model with CarrotPilot smoothing and torque steering.")},
          {"apex", tr("Apex"), tr("Experimental"), tr("Steer from the midpoint, heading and bend of two clear lane lines.")}
        }}, 2, parent) {
    setObjectName("steeringMode");
  }
};

class RoadStyleControl : public ModeSelector {
public:
  explicit RoadStyleControl(QWidget *parent = nullptr)
      : ModeSelector("RainbowPath", tr("Road style"), tr("Abrasax Technologies"), {{
          {"0", tr("Classic"), tr("Theme colors"), tr("Use the current theme and acceleration display settings.")},
          {"1", tr("Rainbow Road"), tr("Spectrum"), tr("Seven color bands follow the road with a moving grid.")},
          {"2", tr("Rage Road"), tr("Flames"), tr("Orange and gold flames flow with your speed.")}
        }}, 0, parent) {
    setObjectName("roadStyle");
  }
};
