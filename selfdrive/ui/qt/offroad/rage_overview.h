#pragma once
#include <cmath>
#include <functional>
#include <QButtonGroup>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QWidget>
#include <QLabel>
#include <QTimer>

// Read-only snapshot. The host owns telemetry and routes each shortcut to
// the existing settings controls. No subscribers or parameter writes here.
class RageOverview : public QWidget {
public:
  struct Sample {
    double cpu = -1, memory = -1, temp = -1, free = -1;
    bool live = false;
  };
  enum Action { Model, Response, Steering, Display, Restart };
  using Navigate = std::function<void(Action)>;

  explicit RageOverview(Navigate navigate) {
    setMinimumSize(1450, 760);
    expiry.setSingleShot(true);
    connect(&expiry, &QTimer::timeout, this, [this] { question({}, {}, 0); });
    for (bool yes : {false,true}) {
      auto *b = new QPushButton(yes ? "✓" : "×",this);
      answers << b;
      b->setAccessibleName(yes ? tr("Confirm") : tr("Cancel"));
      b->setStyleSheet(QString("QPushButton {background:transparent; color:%1; font-size:50px;"
                               "border:0; border-bottom:4px solid %1;} QPushButton:pressed {background:#33405a;}")
                       .arg(yes ? "#8debd8" : "#ff9aab"));
      b->hide();
      connect(b,&QPushButton::clicked,this,[this,yes] {
        if (expiry.isActive() && answer && !requestId.isEmpty()) answer(requestId,yes);
        question({}, {}, 0);
      });
    }
    auto *group = new QButtonGroup(this);
    for (const auto &name : {tr("CPU"), tr("Memory"), tr("Temp")}) {
      int id = metrics.size();
      auto *b = new QPushButton(name, this);
      metrics << b;
      group->addButton(b);
      b->setCheckable(true);
      b->setChecked(!id);
      b->setStyleSheet("QPushButton {background:#202841; color:#bac7e0; font-size:28px; border:0; border-radius:15px;}"
                       "QPushButton:checked {background:#8debd8; color:#082a2e; font-weight:600;}");
      connect(b, &QPushButton::clicked, this, [this,id] { metric = id; update(); });
    }
    for (const auto &name : {tr("Driving model"), tr("Gas / brake"), tr("Steering"), tr("Appearance"), tr("Reboot device")}) {
      auto action = static_cast<Action>(actions.size());
      auto *b = new QPushButton(name, this);
      actions << b;
      b->setStyleSheet("QPushButton {text-align:left; padding-left:34px; font-size:36px; font-weight:600;"
                       "border:2px solid #35415d; border-radius:22px; background:#1b243b; color:#f2f6ff;}"
                       "QPushButton:pressed {background:#30496a; border-color:#8debd8;}");
      auto *arrow = new QLabel(action == Restart ? QStringLiteral("↻") : QStringLiteral("›"), b);
      arrow->setAttribute(Qt::WA_TransparentForMouseEvents);
      arrow->setStyleSheet("background:transparent; color:#8debd8; font-size:50px; border:0;");
      arrow->setAlignment(Qt::AlignCenter);
      connect(b, &QPushButton::clicked, this, [navigate, action] { navigate(action); });
    }
  }

  std::function<void(QString,bool)> answer;
  void question(QString id, QString page, int ms) {
    if (id == requestId && !id.isEmpty()) return;
    expiry.stop();
    requestId = ms>0 ? id : QString();
    prompt = requestId.isEmpty() ? QString() : tr("Phone · Open %1?").arg(page);
    if (!requestId.isEmpty()) expiry.start(qMin(ms,8000));
    for (auto *b : answers) b->setVisible(!requestId.isEmpty());
    update();
  }

  void summary(QString model, QString trips, QString distance, QString duration) {
    selected = model;
    totals = QStringList{trips, distance, duration};
    update();
  }

  void sample(qint64 second, Sample value) {
    if (!samples.isEmpty() && (second < last || second-last >= 120)) samples.clear();
    if (!samples.isEmpty() && second == last) samples.removeLast();
    else if (!samples.isEmpty()) for (qint64 t = last+1; t < second; ++t) samples.append(Sample{});
    last = second;
    samples.append(value);
    while (samples.size() > 120) samples.removeFirst();
    update();
  }

protected:
  void resizeEvent(QResizeEvent *) override {
    for (int i=0;i<2;i++) answers[i]->setGeometry(width()-226+100*i,24,90,94);
    int x = split()+30;
    int h = (height()-222)/5;
    for (int i=0; i<actions.size(); ++i) {
      actions[i]->setGeometry(x, 192+i*h, width()-x-32, h-16);
      actions[i]->findChild<QLabel *>()->setGeometry(actions[i]->width()-84, 0, 70, h-16);
    }
    for (int i=0; i<metrics.size(); ++i) metrics[i]->setGeometry(split()-480+i*150, 405, 140, 68);
  }

  void paintEvent(QPaintEvent *) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor("#0d1222"));
    const int left = split();
    const auto current = samples.isEmpty() ? Sample{} : samples.last();
    auto text = [&](QRect box, QString value, int size, const char *color, bool bold=false, bool right=false) {
      auto f = font();
      f.setPixelSize(size);
      f.setWeight(bold ? QFont::DemiBold : QFont::Normal);
      p.setFont(f);
      p.setPen(QColor(color));
      p.drawText(box, Qt::AlignVCenter | (right ? Qt::AlignRight : Qt::AlignLeft),
                 p.fontMetrics().elidedText(value, Qt::ElideRight, box.width()));
    };
    auto card = [&](QRect box) {
      p.setPen(Qt::NoPen);
      p.setBrush(QColor("#161e33"));
      p.drawRoundedRect(box, 24, 24);
    };
    for (int i=0; i<3; ++i) {
      int x = 38 + i*27;
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(i==0 ? "#7188ff" : i==1 ? "#50bedf" : "#8debd8"));
      p.drawPolygon(QPolygon({{x,109},{x+18,47},{x+38,47},{x+20,109}}));
    }
    text({160,30,365,94}, "RAGE PILOT", 49, "#f2f6ff", true);
    text({536,25,left-552,44}, tr("SELECTED MODEL"), 24, "#9cabc9", true);
    text({536,67,left-552-(prompt.isEmpty()?0:215),62}, selected, 41, "#8debd8", true);
    if (!prompt.isEmpty()) text({left-215,30,width()-left-20,92},prompt,29,"#ffcf79",true,true);
    else text({left+30,30,width()-left-62,92}, current.live ? tr("Live device data") : tr("Waiting for device data"),
         30, current.live ? "#8debd8" : "#b8c1db", false, true);
    p.setPen(QColor("#303b55"));
    p.drawLine(32,148,width()-32,148);
    text({left+30,145,width()-left-70,46},tr("QUICK CONTROLS"),24,"#aab9d6",true);
    const QStringList names{tr("Drives"),tr("Distance"),tr("Drive time"),tr("Storage free")};
    int stride = (left-16)/4;
    for (int i=0; i<4; ++i) {
      int x=32+i*stride;
      card({x,192,stride-16,168});
      text({x+24,210,stride-58,48},names[i],29,"#adbbd6");
      QString value = i<3 ? totals.value(i,"—") : format(current.free, "%");
      text({x+24,255,stride-60,84},value,42,"#f4f8ff",true);
    }
    card({32,384,left-32,height()-430});
    text({64,407,left-565,64},tr("Device history"),38,"#f3f6ff",true);
    const auto read = [&](const Sample &s) { return metric==0 ? s.cpu : metric==1 ? s.memory : s.temp; };
    const QString unit = metric==2 ? " °C" : "%";
    text({64,476,left-130,64},format(read(current),unit),47,"#8debd8",true);
    int top=558,bottom=height()-116, start=156,end=left-44;
    for (int i=0;i<=2;++i) {
      int y=top+(bottom-top)*i/2;
      text({50,y-20,88,40},QString::number(100-50*i),24,"#95a7c8",false,true);
      p.setPen(QPen(QColor("#34425d"),1,Qt::DashLine));
      p.drawLine(start,y,end,y);
    }
    text({start,bottom+10,300,52},tr("2 min ago"),25,"#aab9d6");
    text({end-220,bottom+10,220,52},tr("Now"),25,"#aab9d6",false,true);
    QPainterPath line;
    bool gap=true;
    for (int i=0;i<samples.size();++i) {
      double v=read(samples[i]);
      if (!std::isfinite(v) || v<0) { gap=true; continue; }
      double x=end-(samples.size()-1-i)*(end-start)/119.;
      double y=bottom-qMin(100.,v)*(bottom-top)/100.;
      if (gap) line.moveTo(x,y); else line.lineTo(x,y);
      gap=false;
      if (i==samples.size()-1) {
        p.setPen(Qt::NoPen); p.setBrush(QColor("#8debd8")); p.drawEllipse(QPointF(x,y),8,8);
      }
    }
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor("#8debd8"),5,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
    p.drawPath(line);
    if (line.isEmpty()) text({start,top,end-start,bottom-top},tr("Waiting for samples…"),28,"#aab9d6");
  }

private:
  int split() const { return width()*69/100; }
  QString format(double v, QString unit) const {
    return std::isfinite(v) && v>=0 ? QString::number(qRound(v))+unit : QStringLiteral("—");
  }
  QList<QPushButton *> metrics, actions, answers;
  QTimer expiry;
  QString prompt, requestId;
  QVector<Sample> samples;
  QString selected;
  QStringList totals;
  int metric = 0;
  qint64 last = 0;
};
