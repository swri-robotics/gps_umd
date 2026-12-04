// *****************************************************************************
//
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// *****************************************************************************

#include <rqt_gps_skyview/skyplot_widget.hpp>

#include <QtCore/QEvent>
#include <QtCore/QPointF>  // IWYU pragma: keep
#include <QtCore/QRectF>
#include <QtCore/QSize>
#include <QtCore/Qt>
#include <QtCore/QtGlobal>
#include <QtGui/QBrush>
#include <QtGui/QFont>
#include <QtGui/QFontMetricsF>
#include <QtGui/QMouseEvent>
#include <QtGui/QPainterPath>
#include <QtGui/QPen>
#include <QtWidgets/QSizePolicy>
#include <QtWidgets/QToolTip>

#include <algorithm>
#include <chrono>  // IWYU pragma: keep
#include <cmath>
#include <initializer_list>
#include <map>
#include <string>
#include <tuple>
#include <utility>

#include <rqt_gps_skyview/skyview_data.hpp>
#include <rqt_gps_skyview/skyview_theme.hpp>

namespace rqt_gps_skyview
{

namespace
{

QPointF mouse_local_pos(const QMouseEvent * event)
{
#if defined(QT_VERSION) && QT_VERSION >= 0x060000
  return event->position();
#else
  return QPointF(event->pos());
#endif
}

QPoint mouse_global_pos(const QMouseEvent * event)
{
#if defined(QT_VERSION) && QT_VERSION >= 0x060000
  return event->globalPosition().toPoint();
#else
  return event->globalPos();
#endif
}

}  // namespace

SkyplotWidget::SkyplotWidget(QWidget * parent)
: QWidget(parent),
  status_message_(QStringLiteral("Select a GPSFix or GPSStatus topic"))
{
  setMouseTracking(true);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

QSize SkyplotWidget::minimumSizeHint() const
{
  const double em = std::max(12.0, QFontMetricsF(font()).height());
  const int side = static_cast<int>(std::lround(std::max(220.0, em * 15.0)));
  return QSize(side, side);
}

QSize SkyplotWidget::sizeHint() const
{
  const double em = std::max(12.0, QFontMetricsF(font()).height());
  const int side = static_cast<int>(std::lround(std::max(360.0, em * 26.0)));
  return QSize(side, side);
}

void SkyplotWidget::refreshAppearance()
{
  updateGeometry();
  update();
}

bool SkyplotWidget::event(QEvent * event)
{
  const QEvent::Type ev_type = event->type();
  bool is_dpi_or_screen = (ev_type == QEvent::ScreenChangeInternal);
#if defined(QT_VERSION) && QT_VERSION >= 0x060600
  if (ev_type == QEvent::DevicePixelRatioChange) {
    is_dpi_or_screen = true;
  }
#endif
  if (is_dpi_or_screen) {
    refreshAppearance();
  }
  return QWidget::event(event);
}

void SkyplotWidget::changeEvent(QEvent * event)
{
  QWidget::changeEvent(event);
  switch (event->type()) {
    case QEvent::PaletteChange:
    case QEvent::ApplicationPaletteChange:
    case QEvent::StyleChange:
    case QEvent::FontChange:
    case QEvent::ApplicationFontChange:
      refreshAppearance();
      break;
    default:
      break;
  }
}

void SkyplotWidget::setSnapshot(
  const std::optional<SkyviewSnapshot> & snapshot,
  const std::optional<TrailHistory::TrailMap> & trails)
{
  snapshot_ = snapshot;
  if (trails.has_value()) {
    trails_ = *trails;
  }
  update();
}

void SkyplotWidget::setStatusMessage(const QString & message)
{
  status_message_ = message;
  update();
}

void SkyplotWidget::setShowTrails(bool enabled)
{
  show_trails_ = enabled;
  update();
}

void SkyplotWidget::setColorMode(ColorMode mode)
{
  if (color_mode_ != mode) {
    color_mode_ = mode;
    update();
  }
}

void SkyplotWidget::setSelectedPrn(std::optional<int32_t> prn)
{
  if (selected_prn_ != prn) {
    selected_prn_ = prn;
    update();
  }
}

void SkyplotWidget::setThemePalette(const std::optional<QPalette> & palette)
{
  theme_palette_ = palette;
  update();
}

QPalette SkyplotWidget::effectivePalette() const
{
  return theme_palette_.has_value() ? *theme_palette_ : palette();
}

bool SkyplotWidget::isDarkTheme() const
{
  return is_dark_palette(effectivePalette());
}

SkyplotWidget::PlotGeometry SkyplotWidget::plotGeometry() const
{
  const QFontMetricsF cardinal_metrics(scaled_font(font(), 1.0, true));
  const QFontMetricsF degree_metrics(scaled_font(font(), 0.82));
  const double label_pad = std::max(
    cardinal_metrics.height(),
    degree_metrics.horizontalAdvance(QStringLiteral("330\u00b0")) * 0.5 + 4.0);
  const double margin = std::max(28.0, label_pad + 14.0);
  const double usable_w = std::max(40.0, static_cast<double>(width()) - 2.0 * margin);
  const double usable_h = std::max(40.0, static_cast<double>(height()) - 2.0 * margin);

  PlotGeometry geom;
  geom.radius = std::min(usable_w, usable_h) / 2.0;
  geom.cx = static_cast<double>(width()) / 2.0;
  geom.cy = static_cast<double>(height()) / 2.0;
  geom.label_offset = std::max(14.0, margin * 0.5);
  return geom;
}

std::optional<SatelliteInfo> SkyplotWidget::hitTest(double x, double y) const
{
  for (auto it = marker_positions_.rbegin(); it != marker_positions_.rend(); ++it) {
    const double dx = x - it->x;
    const double dy = y - it->y;
    const double hit_r = it->radius + 4.0;
    if ((dx * dx + dy * dy) <= (hit_r * hit_r)) {
      return it->sat;
    }
  }
  return std::nullopt;
}

void SkyplotWidget::mouseMoveEvent(QMouseEvent * event)
{
  const QPointF pos = mouse_local_pos(event);
  const std::optional<SatelliteInfo> hit = hitTest(pos.x(), pos.y());
  const std::optional<int32_t> hit_prn =
    hit.has_value() ? std::optional<int32_t>(hit->prn) : std::nullopt;

  if (hit_prn != hovered_prn_) {
    hovered_prn_ = hit_prn;
    setCursor(hit.has_value() ? Qt::PointingHandCursor : Qt::ArrowCursor);
    update();
  }

  if (hit.has_value()) {
    QToolTip::showText(mouse_global_pos(event), format_satellite_tooltip(*hit), this);
  } else {
    QToolTip::hideText();
  }
}

void SkyplotWidget::leaveEvent(QEvent * event)
{
  if (hovered_prn_.has_value()) {
    hovered_prn_.reset();
    setCursor(Qt::ArrowCursor);
    update();
  }
  QWidget::leaveEvent(event);
}

void SkyplotWidget::mousePressEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton) {
    const QPointF pos = mouse_local_pos(event);
    const std::optional<SatelliteInfo> hit = hitTest(pos.x(), pos.y());
    const std::optional<int32_t> new_prn =
      hit.has_value() ? std::optional<int32_t>(hit->prn) : std::nullopt;
    if (new_prn != selected_prn_) {
      selected_prn_ = new_prn;
      emit satelliteSelected(new_prn.has_value(), new_prn.value_or(0));
      update();
    }
  }
  QWidget::mousePressEvent(event);
}

SkyplotWidget::SurfaceColors SkyplotWidget::surfaceColors(const QPalette & palette) const
{
  const bool dark = is_dark_palette(palette);
  const QColor window = palette.color(QPalette::Active, QPalette::Window);
  const QColor text = palette.color(QPalette::Active, QPalette::WindowText);
  const QColor base = palette.color(QPalette::Active, QPalette::Base);
  const QColor accent = palette.color(QPalette::Active, QPalette::Highlight);
  const QColor card = dark ? mix_color(window, text, 0.045) : base;

  SurfaceColors colors;
  colors.card = card;
  colors.text = text;
  colors.muted_text = mix_color(text, window, 0.40);
  colors.accent = accent;
  colors.border = mix_color(window, text, dark ? 0.22 : 0.18);
  colors.border_strong = mix_color(window, text, dark ? 0.38 : 0.34);
  colors.grid = mix_color(card, text, dark ? 0.16 : 0.14);
  colors.grid_strong = mix_color(card, text, dark ? 0.28 : 0.26);
  return colors;
}

void SkyplotWidget::paintEvent(QPaintEvent * event)
{
  Q_UNUSED(event);
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.setRenderHint(QPainter::TextAntialiasing, true);

  const QPalette palette = effectivePalette();
  const SurfaceColors colors = surfaceColors(palette);
  const bool dark = is_dark_palette(palette);
  const PlotGeometry geom = plotGeometry();

  drawBackgroundAndGrid(painter, geom, colors);

  marker_positions_.clear();
  if (!snapshot_.has_value()) {
    drawOverlayText(painter, geom, status_message_, colors);
  } else {
    std::vector<SatelliteInfo> plottable;
    plottable.reserve(snapshot_->satellites.size());
    for (const auto & sat : snapshot_->satellites) {
      if (sat.has_position()) {
        plottable.push_back(sat);
      }
    }

    if (show_trails_ && !trails_.empty()) {
      drawTrails(painter, geom, colors, dark);
    }

    if (!plottable.empty()) {
      drawSatellites(painter, plottable, geom, colors, dark);
    } else if (snapshot_->satellites_visible > 0 || snapshot_->satellites_used > 0) {
      drawOverlayText(
        painter, geom,
        QStringLiteral("No satellite elevation/azimuth geometry reported"),
        colors);
    } else {
      drawOverlayText(painter, geom, QStringLiteral("No visible satellites"), colors);
    }
  }

  drawLegend(painter, colors, dark);
}

void SkyplotWidget::drawBackgroundAndGrid(
  QPainter & painter,
  const PlotGeometry & geom,
  const SurfaceColors & colors) const
{
  painter.setPen(QPen(colors.border_strong, 1.6, Qt::SolidLine));
  painter.setBrush(QBrush(colors.card));
  painter.drawEllipse(QPointF(geom.cx, geom.cy), geom.radius, geom.radius);

  for (int az = 0; az < 360; az += 30) {
    const bool is_cardinal = (az % 90 == 0);
    const QPen pen(
      is_cardinal ? colors.grid_strong : colors.grid,
      is_cardinal ? 1.1 : 0.8,
      is_cardinal ? Qt::SolidLine : Qt::DotLine);
    painter.setPen(pen);
    const auto [ex, ey] = polar_to_xy(0.0, static_cast<double>(az), geom.cx, geom.cy, geom.radius);
    painter.drawLine(QPointF(geom.cx, geom.cy), QPointF(ex, ey));
  }

  painter.setBrush(Qt::NoBrush);
  for (double el : {30.0, 60.0}) {
    const double r = geom.radius * (90.0 - el) / 90.0;
    painter.setPen(QPen(colors.grid, 1.0, Qt::DashLine));
    painter.drawEllipse(QPointF(geom.cx, geom.cy), r, r);
  }

  painter.setPen(Qt::NoPen);
  painter.setBrush(QBrush(colors.grid_strong));
  painter.drawEllipse(QPointF(geom.cx, geom.cy), 2.5, 2.5);

  const QFont el_font = scaled_font(font(), 0.82);
  const QFontMetricsF el_metrics(el_font);
  const double el_w = el_metrics.horizontalAdvance(QStringLiteral("60\u00b0")) + 6.0;
  const double el_h = el_metrics.height() + 2.0;
  painter.setFont(el_font);
  painter.setPen(colors.muted_text);
  for (int el : {30, 60}) {
    const auto [lx, ly] = polar_to_xy(
      static_cast<double>(el), 45.0, geom.cx, geom.cy, geom.radius);
    const QRectF rect(lx - el_w / 2.0, ly - el_h / 2.0, el_w, el_h);
    painter.drawText(rect, Qt::AlignCenter, QStringLiteral("%1\u00b0").arg(el));
  }

  const QFont cardinal_font = scaled_font(font(), 1.0, true);
  const QFontMetricsF cardinal_metrics(cardinal_font);
  const double card_w = cardinal_metrics.horizontalAdvance(QStringLiteral("W")) + 10.0;
  const double card_h = cardinal_metrics.height() + 4.0;

  const QFont degree_font = scaled_font(font(), 0.82);
  const QFontMetricsF degree_metrics(degree_font);
  const double deg_w = degree_metrics.horizontalAdvance(QStringLiteral("330\u00b0")) + 6.0;
  const double deg_h = degree_metrics.height() + 2.0;

  const double min_radius_for_degrees = std::max(90.0, deg_w * 2.4);
  for (int az = 0; az < 360; az += 30) {
    const double theta = static_cast<double>(az) * (M_PI / 180.0);
    const double lx = geom.cx + (geom.radius + geom.label_offset) * std::sin(theta);
    const double ly = geom.cy - (geom.radius + geom.label_offset) * std::cos(theta);
    QString cardinal;
    if (az == 0) {
      cardinal = QStringLiteral("N");
    } else if (az == 90) {
      cardinal = QStringLiteral("E");
    } else if (az == 180) {
      cardinal = QStringLiteral("S");
    } else if (az == 270) {
      cardinal = QStringLiteral("W");
    }

    if (!cardinal.isEmpty()) {
      painter.setFont(cardinal_font);
      painter.setPen(colors.text);
      painter.drawText(
        QRectF(lx - card_w / 2.0, ly - card_h / 2.0, card_w, card_h),
        Qt::AlignCenter,
        cardinal);
    } else if (geom.radius >= min_radius_for_degrees) {
      painter.setFont(degree_font);
      painter.setPen(colors.muted_text);
      painter.drawText(
        QRectF(lx - deg_w / 2.0, ly - deg_h / 2.0, deg_w, deg_h),
        Qt::AlignCenter,
        QStringLiteral("%1\u00b0").arg(az));
    }
  }
}

void SkyplotWidget::drawTrails(
  QPainter & painter,
  const PlotGeometry & geom,
  const SurfaceColors & colors,
  bool dark) const
{
  std::map<int32_t, const SatelliteInfo *> sat_by_prn;
  if (snapshot_.has_value()) {
    for (const auto & sat : snapshot_->satellites) {
      sat_by_prn[sat.prn] = &sat;
    }
  }

  for (const auto & entry : trails_) {
    const int32_t prn = entry.first;
    const auto & points = entry.second;
    if (points.size() < 2) {
      continue;
    }

    RgbColor rgb{
      colors.muted_text.red(),
      colors.muted_text.green(),
      colors.muted_text.blue()};
    const auto sat_it = sat_by_prn.find(prn);
    if (sat_it != sat_by_prn.end()) {
      rgb = satellite_rgb(*sat_it->second, color_mode_);
    }

    const bool is_selected = selected_prn_.has_value() && (*selected_prn_ == prn);
    const int alpha = is_selected ? 200 : (dark ? 125 : 130);
    const double pen_width = is_selected ? 2.4 : 1.5;
    const QPen pen(
      QColor(rgb.r, rgb.g, rgb.b, alpha),
      pen_width,
      Qt::SolidLine,
      Qt::RoundCap,
      Qt::RoundJoin);
    painter.setPen(pen);
    painter.setBrush(Qt::NoBrush);

    QPainterPath path;
    const auto [first_x, first_y] = polar_to_xy(
      static_cast<double>(points[0].first),
      static_cast<double>(points[0].second),
      geom.cx, geom.cy, geom.radius);
    path.moveTo(first_x, first_y);
    for (std::size_t i = 1; i < points.size(); ++i) {
      const auto [px, py] = polar_to_xy(
        static_cast<double>(points[i].first),
        static_cast<double>(points[i].second),
        geom.cx, geom.cy, geom.radius);
      path.lineTo(px, py);
    }
    painter.drawPath(path);
  }
}

void SkyplotWidget::drawSatellites(
  QPainter & painter,
  const std::vector<SatelliteInfo> & satellites,
  const PlotGeometry & geom,
  const SurfaceColors & colors,
  bool dark)
{
  const double base_em = std::max(10.0, QFontMetricsF(font()).height());
  const QFont marker_font = scaled_font(font(), 0.82, true);
  const QFontMetricsF metrics(marker_font);
  const double min_marker_r = std::max(
    10.5, metrics.horizontalAdvance(QStringLiteral("336")) * 0.5 + 3.0);
  const double max_marker_r = std::max(
    min_marker_r, std::min(base_em * 1.15, geom.radius * 0.14));
  const double marker_r = std::clamp(geom.radius * 0.085, min_marker_r, max_marker_r);
  painter.setFont(marker_font);

  std::vector<SatelliteInfo> ordered = satellites;
  auto draw_priority = [this](const SatelliteInfo & sat) {
      return std::make_tuple(
        hovered_prn_.has_value() && (*hovered_prn_ == sat.prn) ? 1 : 0,
        selected_prn_.has_value() && (*selected_prn_ == sat.prn) ? 1 : 0,
        sat.used ? 1 : 0,
        sat.prn);
    };
  std::sort(
    ordered.begin(), ordered.end(),
    [&draw_priority](const SatelliteInfo & a, const SatelliteInfo & b) {
      return draw_priority(a) < draw_priority(b);
    });

  marker_positions_.reserve(ordered.size());
  for (const auto & sat : ordered) {
    const auto [sx, sy] = polar_to_xy(
      static_cast<double>(*sat.elevation),
      static_cast<double>(*sat.azimuth),
      geom.cx, geom.cy, geom.radius);
    marker_positions_.push_back(MarkerPosition{sat, sx, sy, marker_r});

    const RgbColor rgb = satellite_rgb(sat, color_mode_);
    const QColor base_color(rgb.r, rgb.g, rgb.b);
    const bool is_active =
      (selected_prn_.has_value() && (*selected_prn_ == sat.prn)) ||
      (hovered_prn_.has_value() && (*hovered_prn_ == sat.prn));

    if (is_active) {
      painter.setPen(QPen(colors.accent, 2.6, Qt::SolidLine));
      painter.setBrush(Qt::NoBrush);
      painter.drawEllipse(QPointF(sx, sy), marker_r + 3.8, marker_r + 3.8);
    }

    QColor text_color;
    if (sat.used) {
      painter.setPen(QPen(colors.text, 1.6, Qt::SolidLine));
      painter.setBrush(QBrush(base_color));
      painter.drawEllipse(QPointF(sx, sy), marker_r, marker_r);
      text_color = contrasting_text_color(rgb);
    } else {
      const QColor fill(rgb.r, rgb.g, rgb.b, dark ? 55 : 45);
      painter.setPen(QPen(base_color, 2.2, Qt::SolidLine));
      painter.setBrush(QBrush(fill));
      painter.drawEllipse(QPointF(sx, sy), marker_r, marker_r);
      text_color = colors.text;
    }

    painter.setPen(text_color);
    const QRectF text_rect(
      sx - marker_r - 2.0,
      sy - marker_r,
      (marker_r + 2.0) * 2.0,
      marker_r * 2.0);
    painter.drawText(text_rect, Qt::AlignCenter, QString::number(sat.prn));
  }
}

void SkyplotWidget::drawOverlayText(
  QPainter & painter,
  const PlotGeometry & geom,
  const QString & text,
  const SurfaceColors & colors) const
{
  const QFont overlay_font = scaled_font(font(), 1.0);
  const QFontMetricsF metrics(overlay_font);
  painter.setFont(overlay_font);
  painter.setPen(colors.muted_text);
  const double box_h = std::max(48.0, metrics.height() * 3.0);
  const QRectF rect(
    geom.cx - geom.radius * 0.85,
    geom.cy - box_h / 2.0,
    geom.radius * 1.7,
    box_h);
  painter.drawText(rect, Qt::AlignCenter | Qt::TextWordWrap, text);
}

void SkyplotWidget::drawLegend(
  QPainter & painter,
  const SurfaceColors & colors,
  bool dark) const
{
  const QFont legend_font = scaled_font(font(), 0.82);
  const QFontMetricsF metrics(legend_font);
  const double row_h = std::max(14.0, metrics.height() + 2.0);
  if (static_cast<double>(width()) < row_h * 16.0 ||
    static_cast<double>(height()) < row_h * 14.0)
  {
    return;
  }

  painter.setFont(legend_font);
  const QColor text_color = colors.muted_text;
  QColor pill_bg(colors.card);
  pill_bg.setAlpha(dark ? 215 : 225);
  const QColor pill_border = colors.border;

  const double x0 = 8.0;
  const double y0 = 8.0;
  const double dot_r = std::max(4.0, metrics.ascent() * 0.44);
  const RgbColor sample_rgb = kSnrColorStrong;
  const double top_text_w = std::max(
    metrics.horizontalAdvance(QStringLiteral("Used")),
    metrics.horizontalAdvance(QStringLiteral("Visible")));
  const double top_pill_w = dot_r * 2.0 + 8.0 + top_text_w + 10.0;
  const double top_pill_h = row_h * 2.0 + 6.0;

  painter.setPen(QPen(pill_border, 1.0, Qt::SolidLine));
  painter.setBrush(QBrush(pill_bg));
  painter.drawRoundedRect(QRectF(x0 - 4.0, y0 - 2.0, top_pill_w, top_pill_h), 4.0, 4.0);

  const double cy0 = y0 + row_h * 0.5 + 1.0;
  painter.setPen(QPen(colors.text, 1.2, Qt::SolidLine));
  painter.setBrush(QBrush(QColor(sample_rgb.r, sample_rgb.g, sample_rgb.b)));
  painter.drawEllipse(QPointF(x0 + dot_r, cy0), dot_r, dot_r);
  painter.setPen(text_color);
  painter.drawText(
    QRectF(x0 + dot_r * 2.0 + 5.0, y0 + 1.0, top_text_w + 4.0, row_h),
    Qt::AlignLeft | Qt::AlignVCenter,
    QStringLiteral("Used"));

  const double cy1 = cy0 + row_h;
  painter.setPen(QPen(QColor(sample_rgb.r, sample_rgb.g, sample_rgb.b), 1.8, Qt::SolidLine));
  painter.setBrush(QBrush(QColor(sample_rgb.r, sample_rgb.g, sample_rgb.b, 45)));
  painter.drawEllipse(QPointF(x0 + dot_r, cy1), dot_r, dot_r);
  painter.setPen(text_color);
  painter.drawText(
    QRectF(x0 + dot_r * 2.0 + 5.0, y0 + row_h + 1.0, top_text_w + 4.0, row_h),
    Qt::AlignLeft | Qt::AlignVCenter,
    QStringLiteral("Visible"));

  std::vector<std::pair<QString, RgbColor>> items;
  if (color_mode_ == ColorMode::Snr) {
    items = {
      {QStringLiteral(">=40 dB"), kSnrColorStrong},
      {QStringLiteral("30-39"), kSnrColorGood},
      {QStringLiteral("20-29"), kSnrColorFair},
      {QStringLiteral("<20 dB"), kSnrColorWeak},
      {QStringLiteral("No SNR"), kSnrColorNone},
    };
  } else {
    for (const char * name : {"GPS", "GLONASS", "Galileo", "BeiDou", "SBAS", "QZSS"}) {
      items.emplace_back(QString::fromLatin1(name), constellation_rgb(name));
    }
  }

  const double swatch = std::max(8.0, metrics.ascent() * 0.85);
  double max_label_w = 0.0;
  for (const auto & item : items) {
    max_label_w = std::max(max_label_w, metrics.horizontalAdvance(item.first));
  }
  const double pill_w = swatch + 8.0 + max_label_w + 10.0;
  const double pill_h = static_cast<double>(items.size()) * row_h + 6.0;
  const double start_y = static_cast<double>(height()) - pill_h - 6.0;

  painter.setPen(QPen(pill_border, 1.0, Qt::SolidLine));
  painter.setBrush(QBrush(pill_bg));
  painter.drawRoundedRect(QRectF(x0 - 4.0, start_y - 2.0, pill_w, pill_h), 4.0, 4.0);

  for (std::size_t idx = 0; idx < items.size(); ++idx) {
    const double ry = start_y + 1.0 + static_cast<double>(idx) * row_h;
    const RgbColor & rgb = items[idx].second;
    painter.setPen(Qt::NoPen);
    painter.setBrush(QBrush(QColor(rgb.r, rgb.g, rgb.b)));
    painter.drawRoundedRect(
      QRectF(x0, ry + (row_h - swatch) / 2.0, swatch, swatch),
      2.0, 2.0);
    painter.setPen(text_color);
    painter.drawText(
      QRectF(x0 + swatch + 5.0, ry, max_label_w + 4.0, row_h),
      Qt::AlignLeft | Qt::AlignVCenter,
      items[idx].first);
  }
}

}  // namespace rqt_gps_skyview
