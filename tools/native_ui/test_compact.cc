#include <QApplication>
#include <cassert>
#include "selfdrive/ui/qt/onroad/drive_status_icons.h"
int main(int argc,char **argv) {
  QApplication app(argc,argv);
  using namespace drive_status;
  QImage image(1040,540,QImage::Format_RGB32);
  image.fill(QColor("#162032"));
  QPainter p(&image);
  p.setRenderHint(QPainter::Antialiasing);
  for (int side : {-1,1}) {
    QPolygonF lane({{520.+side*68,150.},{520.+side*290,540.},{520.+side*300,540.},{520.+side*72,150.}});
    p.setBrush(road::laneColor(side==1?2:1,.83,road::Guide::Normal));
    p.drawPolygon(lane);
    laneAccent(p,lane,side,540,Lane::Correcting);
  }
  int y=0;
  for (auto state : {Lane::Correcting,Lane::Paused,Lane::Weak,Lane::Checking,Lane::Off,Lane::Unknown}) {
    auto pair=icons(state,Speed::Lead,188,{},false,modelCode("MacroStiff"),1,true);
    assert(pair.width()==284 && pair.height()==80);
    p.drawPixmap(8,y,pair);
    y+=87;
  }
  assert(icons(Lane::Standby,Speed::Lead,160,"Split ahead · Steer manually").height()==160);
  const auto cue=icons(Lane::Paused,Speed::Lead,160,"Left tug",true);
  assert(cue.toImage().pixelColor(cue.width()-480+43,98).green()>200);
  assert(!iconPosition({1800,1020},380,false,false,false));
  assert(!iconPosition({1800,1020},0,true,false,false));
  p.end();
  assert(image.save("hud.png"));
}
