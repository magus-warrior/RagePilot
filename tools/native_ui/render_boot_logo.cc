// The legacy compositor expects a clockwise-rotated PNG. AGNOS 20.8 loads
// the landscape artwork directly. Run this tool from the repository root.
#include <QGuiApplication>
#include <QImage>
#include <QPainter>
#include <QPainterPath>
#include <QRawFont>
#include <QSvgRenderer>

static QPainterPath word(const QString &text, const QString &font_file) {
  QRawFont font("selfdrive/assets/fonts/" + font_file, 180, QFont::PreferNoHinting);
  if (!font.isValid()) return {};
  const auto glyphs = font.glyphIndexesForString(text);
  const auto advances = font.advancesForGlyphIndexes(glyphs, QRawFont::KernedAdvances);
  QPainterPath path;
  path.setFillRule(Qt::WindingFill);  // Inter glyph contours overlap at the crossbars.
  qreal x = 0;
  for (int i = 0; i < glyphs.size(); ++i) {
    path.addPath(font.pathForGlyph(glyphs[i]).translated(x, 0));
    x += advances[i].x() + 6;
  }
  return path;
}

int main(int argc, char **argv) {
  QGuiApplication app(argc, argv);
  if (argc != 4) {
    qWarning("Usage: render_boot_logo abrasax-logo-dark.png portrait.png landscape.png");
    return 2;
  }

  QSvgRenderer prism(QStringLiteral("selfdrive/frogpilot/fleetmanager/static/abrasax.svg"));
  const QImage signature(argv[1]);
  const auto rage = word("RAGE", "Inter-ExtraBold.ttf");
  const auto pilot = word("PILOT", "Inter-Regular.ttf");
  if (!prism.isValid() || signature.isNull() || rage.isEmpty() || pilot.isEmpty()) return 3;

  QImage landscape(2160, 1080, QImage::Format_RGB32);
  QPainter painter(&landscape);
  painter.setRenderHint(QPainter::Antialiasing);
  QRadialGradient navy(1080, 485, 1100);
  navy.setColorAt(0, QColor("#14243b"));
  navy.setColorAt(1, QColor("#070b14"));
  painter.fillRect(landscape.rect(), navy);

  // Keep the two weights and colours of the cockpit header on one baseline.
  const auto pilot_positioned = pilot.translated(rage.boundingRect().right() + 29 - pilot.boundingRect().left(), 0);
  const auto bounds = rage.boundingRect().united(pilot_positioned.boundingRect());
  constexpr qreal icon_width = 392;
  constexpr qreal gap = 60;
  const qreal left = (landscape.width() - icon_width - gap - bounds.width()) / 2;
  constexpr qreal center_y = 382;
  const qreal icon_height = icon_width * prism.viewBoxF().height() / prism.viewBoxF().width();
  prism.render(&painter, QRectF(left, center_y - icon_height / 2, icon_width, icon_height));
  painter.save();
  painter.translate(left + icon_width + gap - bounds.left(), center_y - bounds.center().y());
  painter.fillPath(rage, QColor("#f0f7ff"));
  painter.fillPath(pilot_positioned, QColor("#d1dced"));
  painter.restore();

  QLinearGradient divider(490, 0, 1670, 0);
  divider.setColorAt(0, QColor(152, 181, 211, 0));
  divider.setColorAt(0.36, QColor(110, 199, 242, 94));
  divider.setColorAt(0.64, QColor(174, 162, 250, 94));
  divider.setColorAt(1, QColor(152, 181, 211, 0));
  painter.fillRect(490, 537, 1180, 2, divider);

  const auto logo = signature.scaledToWidth(816, Qt::SmoothTransformation);
  painter.drawImage((landscape.width() - logo.width()) / 2, 579, logo);
  painter.end();
  if (!landscape.transformed(QTransform().rotate(90)).save(argv[2], "PNG")) return 4;
  return landscape.save(argv[3], "PNG") ? 0 : 4;
}
