#include <QApplication>
#include <cassert>
#include "selfdrive/ui/qt/offroad/rage_overview.h"
int main(int argc,char **argv) {
  QApplication app(argc,argv);
  int action=-1;
  RageOverview page([&](RageOverview::Action a){ action=a; });
  page.resize(2096,930);
  page.summary("MacroStiff","182","3,148 mi","94 h 12 m");
  page.show();
  app.processEvents();
  for (int i=0;i<120;++i) page.sample(i, {41+13*sin(.23*i)+8*cos(.68*i),65.,54.,72.,true});
  for (auto *button : page.findChildren<QPushButton *>()) {
    assert(page.rect().contains(button->geometry()));
    if (button->text()=="Steering") button->click();
  }
  assert(action==RageOverview::Steering);
  assert(page.grab().save("overview.png"));
  bool accepted=false;
  page.answer=[&](QString id,bool yes){accepted=id=="test" && yes;};
  page.question("test","Driving settings",8000);
  assert(page.grab().save("overview-prompt.png"));
  for (auto *button : page.findChildren<QPushButton *>()) if (button->text()=="✓") button->click();
  assert(accepted);
  page.sample(260,{});
  assert(page.grab().save("overview-stale.png"));
}
