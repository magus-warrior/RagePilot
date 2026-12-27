// Read-only parked preview. No manager, controls or Param writes.
#include <raylib.h>
#include <stdio.h>
#include <string.h>
#include <sys/statvfs.h>
#include <unistd.h>

static Font regular, bold;
static const Color mint = {96,239,191,255}, muted = {154,171,183,255};
static const Color panel = {23,34,44,255}, ink = {10,18,26,255};

static void label(const char *s, int x, int y, int size, Color c, bool heavy) {
  DrawTextEx(heavy ? bold : regular, s, (Vector2){x,y}, size, 0, c);
}

static void read_line(const char *path, char *buf, int len) {
  FILE *fp = fopen(path, "r");
  if (!fp || !fgets(buf,len,fp)) snprintf(buf,len,"Unknown");
  if (fp) fclose(fp);
  buf[strcspn(buf,"\r\n")] = 0;
}

static void card(int y, const char *name, const char *value) {
  DrawRectangleRounded((Rectangle){1380,y,708,235},0.19f,12,panel);
  label(name,1430,y+39,36,muted,false);
  int size=64;
  while (size>24 && MeasureTextEx(bold,value,size,0).x>605) size--;
  label(value,1430,y+107,size,WHITE,true);
}

int main(void) {
  char car[96], model[96], version[40], wifi[32], offroad[16], storage[64]="Unavailable";
  read_line("/data/params/d/CarModelName",car,sizeof car);
  read_line("/data/params/d/Model",model,sizeof model);
  read_line("/VERSION",version,sizeof version);
  read_line("/sys/class/net/wlan0/operstate",wifi,sizeof wifi);
  read_line("/data/params/d/IsOffroad",offroad,sizeof offroad);
  struct statvfs fs;
  if (!statvfs("/data",&fs))
    snprintf(storage,sizeof storage,"%.1f GiB free",(double)fs.f_bavail*fs.f_frsize/(1ULL<<30));
  InitWindow(2160,1080,"Abrasax");
  if (!IsWindowReady()) return 1;
  regular=LoadFontEx("/data/openpilot/selfdrive/assets/fonts/Inter-Medium.ttf",54,NULL,0);
  bold=LoadFontEx("/data/openpilot/selfdrive/assets/fonts/Inter-Bold.ttf",100,NULL,0);
  BeginDrawing();
  ClearBackground(ink);
  for (int i=0;i<3;i++) DrawLineEx((Vector2){80+24*i,115},(Vector2){106+24*i,59},13,mint);
  label("ABRASAX",195,57,56,WHITE,true);
  label("RAGE PILOT   /   SYSTEM",1590,69,35,muted,true);
  DrawRectangleRounded((Rectangle){72,188,1272,759},0.06f,12,panel);
  label("VEHICLE",132,250,35,mint,true);
  label(car,128,330,74,WHITE,true);
  for(int i=0;i<16;i++){
    float t=i/15.f;
    float y=560+278*t*t;
    Color shade=ColorAlpha(mint,0.12f+0.38f*t);
    DrawLineEx((Vector2){681-475*t,y},(Vector2){744+475*t,y},2,shade);
  }
  for(int i=-4;i<=4;i++){
    DrawLineEx((Vector2){712+i*8,560},(Vector2){712+i*127,838},i==2||i==-2?8:2,
               i==2||i==-2?mint:ColorAlpha(mint,0.26f));
  }
  card(188,"Selected model",model);
  card(450,"Wi-Fi link",!strcmp(wifi,"up")?"Connected":!strcmp(wifi,"down")?"Disconnected":"Unknown");
  card(712,"Storage",storage);
  label(TextFormat("AGNOS %s",version),76,987,36,muted,false);
  label(!strcmp(offroad,"1")?"Offroad   /   Preview":"Preview",1730,987,36,mint,true);
  EndDrawing();
  TakeScreenshot("abrasax.png");
  UnloadFont(regular);
  UnloadFont(bold);
  CloseWindow();
  return 0;
}
