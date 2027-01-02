#pragma once

#include <array>
#include <QAbstractButton>
#include <QHBoxLayout>
#include <QPainter>
#include <QSettings>
#include <QWidget>

namespace lcd {
enum class View { Camera, Model, Inset, Split };
constexpr std::array<View, 4> views = {View::Camera, View::Model, View::Inset, View::Split};

inline const char *name(View view) {
  switch (view) {
    case View::Camera: return "Camera";
    case View::Model: return "3D";
    case View::Inset: return "PiP";
    case View::Split: return "Split";
  }
  return "Camera";
}

struct Layout {
  View view;
  QRect scene;
  int cameraShift = 0;  // Translate the video and calibrated overlays by the same amount.
};

inline Layout layoutFor(QSize size, View choice, bool available) {
  const int w = size.width(), h = size.height();
  if (!available || w < 1400 || h < 720) return {View::Camera, {}};
  if (choice == View::Split) {
    const int middle = w / 2;
    return {choice, {middle, 0, w-middle, h}, middle/2 - w/2};
  }
  if (choice == View::Inset) {
    const int width = qMin(w / 3, h * 3 / 5), height = width * 7 / 10;
    return {choice, {w - width - 28, (h - height) / 2 + 24, width, height}};
  }
  return {choice, choice == View::Model ? QRect(QPoint(), size) : QRect()};
}

class ViewButton final : public QAbstractButton {
public:
  ViewButton(View mode, QWidget *parent) : QAbstractButton(parent), mode(mode) {
    setText(name(mode));
    setAccessibleName(mode == View::Inset ? "Camera with 3D inset" : mode == View::Split ? "Camera and 3D side by side" : text());
    setCheckable(true);
    setAutoExclusive(true);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  }
  QSize sizeHint() const override { return {mode == View::Camera ? 205 : 149, 82}; }
  const View mode;

private:
  void paintEvent(QPaintEvent *) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QColor ink = isChecked() ? QColor("#061421") : QColor("#dfeafb");
    if (isChecked() || isDown()) {
      QLinearGradient g(0,0,width(),height());
      g.setColorAt(0, QColor("#8bf5ec"));
      g.setColorAt(1, QColor("#7abaff"));
      p.setPen(Qt::NoPen);
      p.setBrush(isDown() ? QBrush(QColor("#5588ae")) : QBrush(g));
      p.drawRoundedRect(rect().adjusted(1,1,-1,-1), 18, 18);
    }
    QFont face("Inter");
    face.setPixelSize(29);
    face.setWeight(QFont::DemiBold);
    p.setFont(face);
    p.setPen(ink);
    const int len = p.fontMetrics().horizontalAdvance(text());
    p.translate((width() - len - 51) / 2, height()/2);
    p.drawText(QRect(48, -28, len + 6, 56), Qt::AlignCenter, text());
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(ink, 3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    if (mode == View::Model) {
      p.drawPolygon(QPolygon({{2,-8},{18,-17},{34,-8},{34,9},{18,18},{2,9}}));
      p.drawPolyline(QPolygon({{2,-8},{18,1},{34,-8}}));
      p.drawLine(18,1,18,17);
    } else {
      p.drawRoundedRect(QRect(1,-13,35,26), 5, 5);
      if (mode == View::Camera) p.drawEllipse(QPoint(18,0), 7, 7);
      if (mode == View::Split) p.drawLine(18,-12,18,12);
      if (mode == View::Inset) p.fillRect(18,0,14,9,ink);
    }
  }
};

// Shared display preference only. It never changes the selected camera stream,
// model, driving mode or controller settings.
class ViewSelector final : public QWidget {
public:
  explicit ViewSelector(QWidget *parent) : QWidget(parent) {
    setAttribute(Qt::WA_NoMousePropagation);
    setObjectName("driveViewSelector");
    auto *row = new QHBoxLayout(this);
    row->setContentsMargins(8,8,8,8);
    row->setSpacing(4);
    for (auto mode : views) {
      auto *button = new ViewButton(mode, this);
      buttons[int(mode)] = button;
      row->addWidget(button, mode == View::Camera ? 14 : 10);
      connect(button, &QAbstractButton::clicked, this, [this, mode] {
        settings.setValue("roadView", name(mode));
        selected = mode;
        parentWidget()->update();
      });
    }
    reload();
  }

  View choice() const { return selected; }
  void reload() {
    const auto saved = settings.value("roadView", "PiP").toString();
    selected = View::Camera;
    for (auto mode : views) if (saved == name(mode)) selected = mode;
    buttons[int(selected)]->setChecked(true);
  }

private:
  void showEvent(QShowEvent *) override { reload(); }
  void paintEvent(QPaintEvent *) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QPen(QColor("#36506e"), 2));
    p.setBrush(QColor(8, 17, 33, 246));
    p.drawRoundedRect(rect().adjusted(1,1,-1,-1), 24, 24);
  }
  QSettings settings{QSettings::IniFormat, QSettings::UserScope, "Abrasax", "Display"};
  std::array<ViewButton *, 4> buttons;
  View selected;
};
}  // namespace lcd
