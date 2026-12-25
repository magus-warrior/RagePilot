#include <QImage>
#include <cassert>
#include "selfdrive/ui/qt/onroad/rage_marker.h"

QImage frame(int alpha, double seconds, bool adjacent=false) {
  QImage image(640,320,QImage::Format_ARGB32_Premultiplied);
  image.fill(QColor("#161e33"));
  QPainter p(&image);
  drawRageMarker(p,320,54,190,QColor(255,40,40,alpha),seconds,adjacent);
  return image;
}

int main() {
  assert(frame(0,0)!=frame(0,2));
  assert(frame(160,0)==frame(160,2));
  assert(frame(255,0,true)==frame(255,2,true));
  for (int i=0;i<100;++i) {
    assert(frame(0,i/20.).save(QString("marker-%1.png").arg(i,3,10,QChar('0'))));
  }
}
