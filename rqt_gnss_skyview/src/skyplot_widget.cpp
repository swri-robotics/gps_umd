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

#include <rqt_gnss_skyview/skyplot_widget.hpp>

#include <QtCore/QEvent>
#include <QtCore/QPoint>
#include <QtCore/QPointF>  // IWYU pragma: keep
#include <QtCore/QRect>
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
#include <array>
#include <chrono>  // IWYU pragma: keep
#include <cmath>
#include <map>
#include <string_view>
#include <tuple>
#include <utility>

#include <rqt_gnss_skyview/skyview_data.hpp>
#include <rqt_gnss_skyview/skyview_theme.hpp>

namespace rqt_gnss_skyview
{

namespace
{

constexpr double kDegToRad = M_PI / 180.0;

constexpr double kMinEm = 12.0;
constexpr double kMinHintSide = 220.0;
constexpr double kMinHintEmScale = 15.0;
constexpr double kPrefHintSide = 360.0;
constexpr double kPrefHintEmScale = 26.0;

constexpr double kDegreeFontScale = 0.82;
constexpr double kMarkerFontScale = 0.82;
constexpr double kUnusedMarkerFontScale = 0.74;
constexpr double kLegendFontScale = 0.82;

constexpr double kDegreeLabelPad = 4.0;
constexpr double kMinMargin = 28.0;
constexpr double kMarginLabelPad = 14.0;
constexpr double kMinUsableSize = 40.0;
constexpr double kMinLabelOffset = 14.0;
constexpr double kLabelOffsetMarginFactor = 0.5;
constexpr double kHitTestPad = 4.0;

constexpr double kCardDarkMix = 0.045;
constexpr double kMutedTextMix = 0.40;
constexpr double kBorderDarkMix = 0.22;
constexpr double kBorderLightMix = 0.18;
constexpr double kBorderStrongDarkMix = 0.38;
constexpr double kBorderStrongLightMix = 0.34;
constexpr double kGridDarkMix = 0.16;
constexpr double kGridLightMix = 0.14;
constexpr double kGridStrongDarkMix = 0.28;
constexpr double kGridStrongLightMix = 0.26;

constexpr double kMaxElevationDeg = 90.0;
constexpr std::array<int, 2> kElevationRingAnglesDeg = {30, 60};
constexpr int kFullCircleDeg = 360;
constexpr int kAzimuthStepDeg = 30;
constexpr int kCardinalStepDeg = 90;
constexpr int kCardinalEastDeg = 90;
constexpr int kCardinalSouthDeg = 180;
constexpr int kCardinalWestDeg = 270;
constexpr double kElevLabelAzimuthDeg = 45.0;
constexpr double kOuterRingWidth = 1.6;
constexpr double kCardinalLineWidth = 1.1;
constexpr double kSpokeLineWidth = 0.8;
constexpr double kElevRingWidth = 1.0;
constexpr double kZenithDotRadius = 2.5;
constexpr double kElevLabelWidthPad = 6.0;
constexpr double kElevLabelHeightPad = 2.0;
constexpr double kCardinalLabelWidthPad = 10.0;
constexpr double kCardinalLabelHeightPad = 4.0;
constexpr double kDegreeLabelWidthPad = 6.0;
constexpr double kDegreeLabelHeightPad = 2.0;
constexpr double kMinDegreeLabelRadius = 90.0;
constexpr double kMinDegreeRadiusWidthFactor = 2.4;

constexpr std::size_t kTrailMinPoints = 2;
constexpr int kTrailSelectedAlpha = 200;
constexpr int kTrailDarkAlpha = 125;
constexpr int kTrailLightAlpha = 130;
constexpr double kTrailSelectedWidth = 2.4;
constexpr double kTrailDefaultWidth = 1.5;

constexpr double kMinBaseEm = 10.0;
constexpr double kMinMarkerRadius = 10.5;
constexpr double kMarkerLabelPad = 3.0;
constexpr double kMaxMarkerEmScale = 1.15;
constexpr double kMaxMarkerRadiusRatio = 0.14;
constexpr double kMarkerRadiusRatio = 0.085;
constexpr double kUnusedMarkerScale = 0.85;
constexpr double kUnusedCornerRadiusRatio = 0.30;
constexpr double kSelectionRingPad = 3.8;
constexpr double kSelectionRingWidth = 2.6;
constexpr double kUsedBorderWidth = 1.6;
constexpr double kUnusedBorderWidth = 2.2;
constexpr double kMarkerTextExtraHalfWidth = 2.0;
constexpr int kUnusedFillDarkAlpha = 55;
constexpr int kUnusedFillLightAlpha = 45;

constexpr double kMinOverlayBoxHeight = 48.0;
constexpr double kOverlayBoxLines = 3.0;
constexpr double kOverlayWidthRadiusFactor = 1.7;
constexpr double kOverlayHalfWidthFactor = 0.85;

constexpr double kMinLegendRowHeight = 14.0;
constexpr double kLegendRowPad = 2.0;
constexpr double kLegendMinWidthRows = 16.0;
constexpr double kLegendMinHeightRows = 14.0;
constexpr double kLegendOriginX = 8.0;
constexpr double kLegendOriginY = 8.0;
constexpr double kLegendMinDotRadius = 4.0;
constexpr double kLegendDotAscentScale = 0.44;
constexpr double kLegendTopPillRows = 2.0;
constexpr double kLegendPillInnerGap = 8.0;
constexpr double kLegendPillRightPad = 10.0;
constexpr double kLegendPillHeightPad = 6.0;
constexpr double kLegendPillOffsetX = 4.0;
constexpr double kLegendPillOffsetY = 2.0;
constexpr double kLegendIconTextGap = 5.0;
constexpr double kLegendTextWidthPad = 4.0;
constexpr double kLegendRowTopOffset = 1.0;
constexpr double kLegendBottomMargin = 6.0;
constexpr double kLegendBorderWidth = 1.0;
constexpr double kLegendUsedDotBorderWidth = 1.2;
constexpr double kLegendVisibleDotBorderWidth = 1.8;
constexpr int kLegendDarkBgAlpha = 215;
constexpr int kLegendLightBgAlpha = 225;
constexpr double kLegendCornerRadius = 4.0;
constexpr double kLegendSwatchCornerRadius = 2.0;
constexpr double kLegendMinSwatch = 8.0;
constexpr double kLegendSwatchAscentScale = 0.85;

// Qt 6 deprecated QMouseEvent::pos() in favor of floating-point position();
// wrap both for Qt 5 (Humble/Jazzy) and Qt 6.
QPointF mouse_local_pos(const QMouseEvent * event)
{
#if defined(QT_VERSION) && QT_VERSION >= 0x060000
  return event->position();
#else
  return QPointF(event->pos());
#endif
}

}  // namespace

SkyplotWidget::SkyplotWidget(QWidget * parent)
: QWidget(parent),
  status_message_(QStringLiteral("Select a GNSSFix, GPSFix, GNSSStatus or GPSStatus topic"))
{
  setMouseTracking(true);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

QSize SkyplotWidget::minimumSizeHint() const
{
  const double em = std::max(kMinEm, QFontMetricsF(font()).height());
  const int side = static_cast<int>(std::lround(std::max(kMinHintSide, em * kMinHintEmScale)));
  return QSize(side, side);
}

QSize SkyplotWidget::sizeHint() const
{
  const double em = std::max(kMinEm, QFontMetricsF(font()).height());
  const int side = static_cast<int>(std::lround(std::max(kPrefHintSide, em * kPrefHintEmScale)));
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
  if (ev_type == QEvent::ToolTip) {
    const auto * help = static_cast<const QHelpEvent *>(event);
    showTooltip(help->pos(), help->globalPos());
    return true;
  }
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
  const QFontMetricsF degree_metrics(scaled_font(font(), kDegreeFontScale));
  const double label_pad = std::max(
    cardinal_metrics.height(),
    degree_metrics.horizontalAdvance(QStringLiteral("330\u00b0")) * 0.5 + kDegreeLabelPad);
  const double margin = std::max(kMinMargin, label_pad + kMarginLabelPad);
  const double usable_w = std::max(kMinUsableSize, static_cast<double>(width()) - 2.0 * margin);
  const double usable_h = std::max(kMinUsableSize, static_cast<double>(height()) - 2.0 * margin);

  PlotGeometry geom;
  geom.radius = std::min(usable_w, usable_h) / 2.0;
  geom.cx = static_cast<double>(width()) / 2.0;
  geom.cy = static_cast<double>(height()) / 2.0;
  geom.label_offset = std::max(kMinLabelOffset, margin * kLabelOffsetMarginFactor);
  return geom;
}

// Walk markers in reverse paint order so clicking overlapping satellites hits
// whichever marker was drawn on top (hovered > selected > used > higher PRN).
const SkyplotWidget::MarkerPosition * SkyplotWidget::markerAt(double x, double y) const
{
  for (auto it = marker_positions_.rbegin(); it != marker_positions_.rend(); ++it) {
    const double dx = x - it->x;
    const double dy = y - it->y;
    const double hit_r = it->radius + kHitTestPad;
    if ((dx * dx + dy * dy) <= (hit_r * hit_r)) {
      return &*it;
    }
  }
  return nullptr;
}

std::optional<SatelliteInfo> SkyplotWidget::hitTest(double x, double y) const
{
  const MarkerPosition * marker = markerAt(x, y);
  return marker != nullptr ? std::optional<SatelliteInfo>(marker->sat) : std::nullopt;
}

// Tooltips are shown here, for the QEvent::ToolTip Qt sends once the pointer
// rests, rather than from mouseMoveEvent: re-showing the tip on every mouse
// move moved its window each time and made hovering stutter. Passing the
// marker's bounds makes Qt hide the tip once the pointer leaves the marker.
void SkyplotWidget::showTooltip(const QPoint & pos, const QPoint & global_pos)
{
  const MarkerPosition * marker = markerAt(pos.x(), pos.y());
  if (marker == nullptr) {
    QToolTip::hideText();
    return;
  }
  const double hit_r = marker->radius + kHitTestPad;
  const QRectF bounds(marker->x - hit_r, marker->y - hit_r, 2.0 * hit_r, 2.0 * hit_r);

  // A marker is a whole satellite; list each of its signals when the topic
  // reports them separately.
  std::vector<SatelliteInfo> satellite_signals;
  if (snapshot_.has_value() && snapshot_->per_signal) {
    for (const auto & entry : snapshot_->satellites) {
      if (entry.prn == marker->sat.prn) {
        satellite_signals.push_back(entry);
      }
    }
  }
  QToolTip::showText(
    global_pos, format_satellite_tooltip(marker->sat, satellite_signals), this,
    bounds.toAlignedRect());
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
  const QColor card = dark ? mix_color(window, text, kCardDarkMix) : base;

  SurfaceColors colors;
  colors.card = card;
  colors.text = text;
  colors.muted_text = mix_color(text, window, kMutedTextMix);
  colors.accent = accent;
  colors.border = mix_color(window, text, dark ? kBorderDarkMix : kBorderLightMix);
  colors.border_strong = mix_color(
    window, text, dark ? kBorderStrongDarkMix : kBorderStrongLightMix);
  colors.grid = mix_color(card, text, dark ? kGridDarkMix : kGridLightMix);
  colors.grid_strong = mix_color(card, text, dark ? kGridStrongDarkMix : kGridStrongLightMix);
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
    // One marker per satellite, however many of its signals the topic lists.
    const std::vector<SatelliteInfo> satellites = merge_signals(snapshot_->satellites);
    std::vector<SatelliteInfo> plottable;
    plottable.reserve(satellites.size());
    for (const auto & sat : satellites) {
      if (sat.has_position()) {
        plottable.push_back(sat);
      }
    }

    if (show_trails_ && !trails_.empty()) {
      drawTrails(painter, satellites, geom, colors, dark);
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
  painter.setPen(QPen(colors.border_strong, kOuterRingWidth, Qt::SolidLine));
  painter.setBrush(QBrush(colors.card));
  painter.drawEllipse(QPointF(geom.cx, geom.cy), geom.radius, geom.radius);

  for (int az = 0; az < kFullCircleDeg; az += kAzimuthStepDeg) {
    const bool is_cardinal = (az % kCardinalStepDeg == 0);
    const QPen pen(
      is_cardinal ? colors.grid_strong : colors.grid,
      is_cardinal ? kCardinalLineWidth : kSpokeLineWidth,
      is_cardinal ? Qt::SolidLine : Qt::DotLine);
    painter.setPen(pen);
    const auto [ex, ey] = polar_to_xy(0.0, static_cast<double>(az), geom.cx, geom.cy, geom.radius);
    painter.drawLine(QPointF(geom.cx, geom.cy), QPointF(ex, ey));
  }

  painter.setBrush(Qt::NoBrush);
  for (int el : kElevationRingAnglesDeg) {
    const double r = geom.radius * (kMaxElevationDeg - static_cast<double>(el)) / kMaxElevationDeg;
    painter.setPen(QPen(colors.grid, kElevRingWidth, Qt::DashLine));
    painter.drawEllipse(QPointF(geom.cx, geom.cy), r, r);
  }

  painter.setPen(Qt::NoPen);
  painter.setBrush(QBrush(colors.grid_strong));
  painter.drawEllipse(QPointF(geom.cx, geom.cy), kZenithDotRadius, kZenithDotRadius);

  const QFont el_font = scaled_font(font(), kDegreeFontScale);
  const QFontMetricsF el_metrics(el_font);
  const double el_w = el_metrics.horizontalAdvance(QStringLiteral("60\u00b0")) + kElevLabelWidthPad;
  const double el_h = el_metrics.height() + kElevLabelHeightPad;
  painter.setFont(el_font);
  painter.setPen(colors.muted_text);
  for (int el : kElevationRingAnglesDeg) {
    const auto [lx, ly] = polar_to_xy(
      static_cast<double>(el), kElevLabelAzimuthDeg, geom.cx, geom.cy, geom.radius);
    const QRectF rect(lx - el_w / 2.0, ly - el_h / 2.0, el_w, el_h);
    painter.drawText(rect, Qt::AlignCenter, QStringLiteral("%1\u00b0").arg(el));
  }

  const QFont cardinal_font = scaled_font(font(), 1.0, true);
  const QFontMetricsF cardinal_metrics(cardinal_font);
  const double card_w =
    cardinal_metrics.horizontalAdvance(QStringLiteral("W")) + kCardinalLabelWidthPad;
  const double card_h = cardinal_metrics.height() + kCardinalLabelHeightPad;

  const QFont degree_font = scaled_font(font(), kDegreeFontScale);
  const QFontMetricsF degree_metrics(degree_font);
  const double deg_w =
    degree_metrics.horizontalAdvance(QStringLiteral("330\u00b0")) + kDegreeLabelWidthPad;
  const double deg_h = degree_metrics.height() + kDegreeLabelHeightPad;

  const double min_radius_for_degrees = std::max(
    kMinDegreeLabelRadius, deg_w * kMinDegreeRadiusWidthFactor);
  for (int az = 0; az < kFullCircleDeg; az += kAzimuthStepDeg) {
    const double theta = static_cast<double>(az) * kDegToRad;
    const double lx = geom.cx + (geom.radius + geom.label_offset) * std::sin(theta);
    const double ly = geom.cy - (geom.radius + geom.label_offset) * std::cos(theta);
    QString cardinal;
    if (az == 0) {
      cardinal = QStringLiteral("N");
    } else if (az == kCardinalEastDeg) {
      cardinal = QStringLiteral("E");
    } else if (az == kCardinalSouthDeg) {
      cardinal = QStringLiteral("S");
    } else if (az == kCardinalWestDeg) {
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
  const std::vector<SatelliteInfo> & satellites,
  const PlotGeometry & geom,
  const SurfaceColors & colors,
  bool dark) const
{
  std::map<int32_t, const SatelliteInfo *> sat_by_prn;
  for (const auto & sat : satellites) {
    sat_by_prn[sat.prn] = &sat;
  }

  for (const auto & entry : trails_) {
    const int32_t prn = entry.first;
    const auto & points = entry.second;
    if (points.size() < kTrailMinPoints) {
      continue;
    }

    QColor trail_color = colors.muted_text;
    const auto sat_it = sat_by_prn.find(prn);
    if (sat_it != sat_by_prn.end()) {
      const RgbColor rgb = satellite_rgb(*sat_it->second, color_mode_);
      trail_color = QColor(rgb.r, rgb.g, rgb.b);
    }

    const bool is_selected = selected_prn_.has_value() && (*selected_prn_ == prn);
    const int alpha = is_selected ?
      kTrailSelectedAlpha : (dark ? kTrailDarkAlpha : kTrailLightAlpha);
    trail_color.setAlpha(alpha);
    const double pen_width = is_selected ? kTrailSelectedWidth : kTrailDefaultWidth;
    const QPen pen(
      trail_color,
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
  const double base_em = std::max(kMinBaseEm, QFontMetricsF(font()).height());
  const QFont used_font = scaled_font(font(), kMarkerFontScale, true);
  const QFont unused_font = scaled_font(font(), kUnusedMarkerFontScale, false);
  const QFontMetricsF metrics(used_font);
  const double min_marker_r = std::max(
    kMinMarkerRadius,
    metrics.horizontalAdvance(QStringLiteral("336")) * 0.5 + kMarkerLabelPad);
  const double max_marker_r = std::max(
    min_marker_r, std::min(base_em * kMaxMarkerEmScale, geom.radius * kMaxMarkerRadiusRatio));
  const double marker_r = std::clamp(
    geom.radius * kMarkerRadiusRatio, min_marker_r, max_marker_r);
  const double unused_r = marker_r * kUnusedMarkerScale;
  const double unused_corner_r = unused_r * kUnusedCornerRadiusRatio;

  // Draw low-priority markers first so hovered, selected, and fix-used
  // satellites always render cleanly on top when markers overlap.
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
    const double sat_r = sat.used ? marker_r : unused_r;
    marker_positions_.push_back(MarkerPosition{sat, sx, sy, sat_r});

    const RgbColor rgb = satellite_rgb(sat, color_mode_);
    const QColor base_color(rgb.r, rgb.g, rgb.b);
    const bool is_active =
      (selected_prn_.has_value() && (*selected_prn_ == sat.prn)) ||
      (hovered_prn_.has_value() && (*hovered_prn_ == sat.prn));

    if (is_active) {
      painter.setPen(QPen(colors.accent, kSelectionRingWidth, Qt::SolidLine));
      painter.setBrush(Qt::NoBrush);
      const double ring_r = sat_r + kSelectionRingPad;
      if (sat.used) {
        painter.drawEllipse(QPointF(sx, sy), ring_r, ring_r);
      } else {
        const double ring_corner_r = unused_corner_r + kSelectionRingPad * kUnusedCornerRadiusRatio;
        painter.drawRoundedRect(
          QRectF(sx - ring_r, sy - ring_r, ring_r * 2.0, ring_r * 2.0),
          ring_corner_r, ring_corner_r);
      }
    }

    QColor text_color;
    if (sat.used) {
      painter.setFont(used_font);
      painter.setPen(QPen(colors.text, kUsedBorderWidth, Qt::SolidLine));
      painter.setBrush(QBrush(base_color));
      painter.drawEllipse(QPointF(sx, sy), marker_r, marker_r);
      text_color = contrasting_text_color(rgb);
    } else {
      painter.setFont(unused_font);
      const QColor fill(
        rgb.r, rgb.g, rgb.b, dark ? kUnusedFillDarkAlpha : kUnusedFillLightAlpha);
      painter.setPen(QPen(base_color, kUnusedBorderWidth, Qt::SolidLine));
      painter.setBrush(QBrush(fill));
      painter.drawRoundedRect(
        QRectF(sx - unused_r, sy - unused_r, unused_r * 2.0, unused_r * 2.0),
        unused_corner_r, unused_corner_r);
      text_color = colors.text;
    }

    painter.setPen(text_color);
    const double text_half_w = sat_r + kMarkerTextExtraHalfWidth;
    const QRectF text_rect(
      sx - text_half_w,
      sy - sat_r,
      text_half_w * 2.0,
      sat_r * 2.0);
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
  const double box_h = std::max(kMinOverlayBoxHeight, metrics.height() * kOverlayBoxLines);
  const QRectF rect(
    geom.cx - geom.radius * kOverlayHalfWidthFactor,
    geom.cy - box_h / 2.0,
    geom.radius * kOverlayWidthRadiusFactor,
    box_h);
  painter.drawText(rect, Qt::AlignCenter | Qt::TextWordWrap, text);
}

void SkyplotWidget::drawLegend(
  QPainter & painter,
  const SurfaceColors & colors,
  bool dark) const
{
  // Hide corner legends when the widget is too small to avoid obscuring the plot.
  const QFont legend_font = scaled_font(font(), kLegendFontScale);
  const QFontMetricsF metrics(legend_font);
  const double row_h = std::max(kMinLegendRowHeight, metrics.height() + kLegendRowPad);
  if (static_cast<double>(width()) < row_h * kLegendMinWidthRows ||
    static_cast<double>(height()) < row_h * kLegendMinHeightRows)
  {
    return;
  }

  painter.setFont(legend_font);
  const QColor text_color = colors.muted_text;
  QColor pill_bg(colors.card);
  pill_bg.setAlpha(dark ? kLegendDarkBgAlpha : kLegendLightBgAlpha);
  const QColor pill_border = colors.border;

  const double x0 = kLegendOriginX;
  const double y0 = kLegendOriginY;
  const double dot_r = std::max(kLegendMinDotRadius, metrics.ascent() * kLegendDotAscentScale);
  const double dot_diameter = dot_r * 2.0;
  const RgbColor sample_rgb = kSnrColorStrong;
  const double top_text_w = std::max(
    metrics.horizontalAdvance(QStringLiteral("Used")),
    metrics.horizontalAdvance(QStringLiteral("Visible")));
  const double top_pill_w =
    dot_diameter + kLegendPillInnerGap + top_text_w + kLegendPillRightPad;
  const double top_pill_h = row_h * kLegendTopPillRows + kLegendPillHeightPad;

  painter.setPen(QPen(pill_border, kLegendBorderWidth, Qt::SolidLine));
  painter.setBrush(QBrush(pill_bg));
  painter.drawRoundedRect(
    QRectF(x0 - kLegendPillOffsetX, y0 - kLegendPillOffsetY, top_pill_w, top_pill_h),
    kLegendCornerRadius, kLegendCornerRadius);

  const double cy0 = y0 + row_h * 0.5 + kLegendRowTopOffset;
  painter.setPen(QPen(colors.text, kLegendUsedDotBorderWidth, Qt::SolidLine));
  painter.setBrush(QBrush(QColor(sample_rgb.r, sample_rgb.g, sample_rgb.b)));
  painter.drawEllipse(QPointF(x0 + dot_r, cy0), dot_r, dot_r);
  painter.setPen(text_color);
  painter.drawText(
    QRectF(
      x0 + dot_diameter + kLegendIconTextGap,
      y0 + kLegendRowTopOffset,
      top_text_w + kLegendTextWidthPad,
      row_h),
    Qt::AlignLeft | Qt::AlignVCenter,
    QStringLiteral("Used"));

  const double cy1 = cy0 + row_h;
  const double vis_r = dot_r * kUnusedMarkerScale;
  const double vis_corner_r = vis_r * kUnusedCornerRadiusRatio;
  const QColor legend_sample_color(sample_rgb.r, sample_rgb.g, sample_rgb.b);
  painter.setPen(QPen(legend_sample_color, kLegendVisibleDotBorderWidth, Qt::SolidLine));
  painter.setBrush(
    QBrush(QColor(sample_rgb.r, sample_rgb.g, sample_rgb.b, kUnusedFillLightAlpha)));
  painter.drawRoundedRect(
    QRectF(x0 + dot_r - vis_r, cy1 - vis_r, vis_r * 2.0, vis_r * 2.0),
    vis_corner_r, vis_corner_r);
  painter.setPen(text_color);
  painter.drawText(
    QRectF(
      x0 + dot_diameter + kLegendIconTextGap,
      y0 + row_h + kLegendRowTopOffset,
      top_text_w + kLegendTextWidthPad,
      row_h),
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
    constexpr std::array<std::string_view, 6> kLegendConstellations = {
      "GPS", "GLONASS", "Galileo", "BeiDou", "SBAS", "QZSS"
    };
    for (const std::string_view name : kLegendConstellations) {
      items.emplace_back(
        QString::fromUtf8(name.data(), static_cast<int>(name.size())),
        constellation_rgb(name));
    }
  }

  const double swatch = std::max(kLegendMinSwatch, metrics.ascent() * kLegendSwatchAscentScale);
  double max_label_w = 0.0;
  for (const auto & item : items) {
    max_label_w = std::max(max_label_w, metrics.horizontalAdvance(item.first));
  }
  const double pill_w = swatch + kLegendPillInnerGap + max_label_w + kLegendPillRightPad;
  const double pill_h = static_cast<double>(items.size()) * row_h + kLegendPillHeightPad;
  const double start_y = static_cast<double>(height()) - pill_h - kLegendBottomMargin;

  painter.setPen(QPen(pill_border, kLegendBorderWidth, Qt::SolidLine));
  painter.setBrush(QBrush(pill_bg));
  painter.drawRoundedRect(
    QRectF(x0 - kLegendPillOffsetX, start_y - kLegendPillOffsetY, pill_w, pill_h),
    kLegendCornerRadius, kLegendCornerRadius);

  for (std::size_t idx = 0; idx < items.size(); ++idx) {
    const double ry = start_y + kLegendRowTopOffset + static_cast<double>(idx) * row_h;
    const RgbColor & rgb = items[idx].second;
    painter.setPen(Qt::NoPen);
    painter.setBrush(QBrush(QColor(rgb.r, rgb.g, rgb.b)));
    painter.drawRoundedRect(
      QRectF(x0, ry + (row_h - swatch) / 2.0, swatch, swatch),
      kLegendSwatchCornerRadius, kLegendSwatchCornerRadius);
    painter.setPen(text_color);
    painter.drawText(
      QRectF(x0 + swatch + kLegendIconTextGap, ry, max_label_w + kLegendTextWidthPad, row_h),
      Qt::AlignLeft | Qt::AlignVCenter,
      items[idx].first);
  }
}

}  // namespace rqt_gnss_skyview
