#pragma once

#include <QFrame>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QSignalBlocker>
#include <QVBoxLayout>

#include "common/params.h"

class LaneConfidenceControl : public QFrame {
public:
  explicit LaneConfidenceControl(QWidget *parent = nullptr) : QFrame(parent) {
    setObjectName("laneConfidence");
    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 12, 0, 8);
    layout->setSpacing(4);
    auto *header = new QHBoxLayout();
    auto *title = new QLabel(tr("Lane confidence"), this);
    title->setStyleSheet("font-size: 48px; font-weight: 600; color: white;");
    header->addWidget(title, 1);
    reading = new QLabel(this);
    reading->setStyleSheet("font-size: 52px; font-weight: bold; color: #70caff;");
    header->addWidget(reading);
    header->addSpacing(32);
    auto *reset = new QPushButton(tr("Reset to 90%"), this);
    reset->setObjectName("resetLaneConfidence");
    reset->setFixedSize(284, 90);
    reset->setStyleSheet("QPushButton {background: #393939; color: white; font-size: 32px; font-weight: bold; border-radius: 22px;} QPushButton:pressed {background: #2468aa;}");
    header->addWidget(reset);
    layout->addLayout(header);
    slider = new QSlider(Qt::Horizontal, this);
    slider->setAccessibleName(tr("Minimum lane line confidence in percent"));
    slider->setRange(60, 90);
    slider->setPageStep(5);
    slider->setTracking(false);
    slider->setFixedHeight(94);
    slider->setStyleSheet(
      "QSlider::groove:horizontal {height: 14px; border-radius: 7px; background: #444b55;}"
      "QSlider::sub-page:horizontal {background: #3294e9; border-radius: 7px;}"
      "QSlider::handle:horizontal {background: white; border: 5px solid #3294e9; width: 52px; margin: -24px 0; border-radius: 31px;}");
    layout->addWidget(slider);
    detail = new QLabel(tr("60% accepts more lines. 90% requires clearer markings."), this);
    detail->setWordWrap(true);
    detail->setStyleSheet("font-size: 31px; color: #bfc9d7;");
    layout->addWidget(detail);
    connect(slider, &QSlider::sliderMoved, this, [this](int value) { display(value); });
    connect(slider, &QSlider::valueChanged, this, [this](int value) {
      const bool ok = params.putInt(key, value) == 0 && params.get(key) == std::to_string(value);
      reload();
      detail->setText(ok ? tr("60% accepts more lines. 90% requires clearer markings.") : tr("Could not save lane confidence."));
    });
    connect(reset, &QPushButton::clicked, this, [this] { slider->setValue(90); });
    reload();
  }

protected:
  void showEvent(QShowEvent *event) override {
    QFrame::showEvent(event);
    reload();
  }

private:
  void display(int value) { reading->setText(QString::number(value) + "%"); }
  void reload() {
    const auto raw = params.get(key);
    const auto value = QString::fromStdString(raw).toInt();
    QSignalBlocker block(slider);
    slider->setValue(value >= slider->minimum() && value <= slider->maximum() && raw == std::to_string(value) ? value : 90);
    display(slider->value());
  }
  static constexpr const char *key = "RagePilotLaneConfidence";
  Params params;
  QSlider *slider;
  QLabel *reading;
  QLabel *detail;
};
