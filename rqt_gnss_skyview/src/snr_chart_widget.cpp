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

#include <rqt_gnss_skyview/snr_chart_widget.hpp>

#include <QtCore/QEvent>
#include <QtCore/QPoint>
#include <QtCore/QPointF>  // IWYU pragma: keep
#include <QtCore/QRect>
#include <QtCore/QSize>
#include <QtCore/QString>
#include <QtCore/Qt>
#include <QtCore/QtGlobal>
#include <QtGui/QBrush>
#include <QtGui/QColor>
#include <QtGui/QFont>
#include <QtGui/QFontMetricsF>
#include <QtGui/QMouseEvent>
#include <QtGui/QPainter>
#include <QtGui/QPen>
#include <QtWidgets/QSizePolicy>
#include <QtWidgets/QToolTip>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include <rqt_gnss_skyview/skyview_data.hpp>
#include <rqt_gnss_skyview/skyview_theme.hpp>

namespace rqt_gnss_skyview
{

namespace
{

constexpr double kMinEm = 12.0;
constexpr double kMinHintWidth = 180.0;
constexpr double kMinHintWidthEm = 13.0;
constexpr double kMinHintHeight = 130.0;
constexpr double kMinHintHeightEm = 9.0;
constexpr double kPrefHintWidth = 320.0;
constexpr double kPrefHintWidthEm = 22.0;
constexpr double kPrefHintHeight = 180.0;
constexpr double kPrefHintHeightEm = 13.0;

constexpr double kCardDarkMix = 0.045;
constexpr double kBorderDarkMix = 0.22;
constexpr double kBorderLightMix = 0.18;
constexpr double kGridDarkMix = 0.16;
constexpr double kGridLightMix = 0.14;
constexpr double kLabelMix = 0.40;

constexpr double kTitleFontScale = 0.90;
constexpr double kTickFontScale = 0.80;

constexpr int kDefaultMaxSnr = 50;
constexpr int kSnrCeilStep = 10;
constexpr int kSnrFineGridThreshold = 60;
constexpr int kSnrFineGridStep = 10;
constexpr int kSnrCoarseGridStep = 20;

constexpr double kMinLeftMargin = 32.0;
constexpr double kLeftMarginPad = 12.0;
constexpr double kRightMargin = 10.0;
constexpr double kMinTopMargin = 20.0;
constexpr double kTopMarginPad = 6.0;
constexpr double kMinBottomMargin = 22.0;
constexpr double kBottomMarginPad = 8.0;
constexpr double kMinChartSize = 20.0;
constexpr double kChartBorderWidth = 1.0;
constexpr double kChartCornerRadius = 4.0;
constexpr double kTitleTopOffset = 1.0;
constexpr double kTitleVerticalPad = 2.0;
constexpr double kTickLabelHeightPad = 2.0;
constexpr double kInnerTopPad = 2.0;
constexpr double kMaxInnerTopRatio = 0.25;
constexpr double kMinPlotHeight = 12.0;
constexpr double kGridLineWidth = 0.8;
constexpr double kGridLineInset = 1.0;
constexpr double kTickLabelLeftOffset = 2.0;
constexpr double kTickLabelRightPad = 6.0;
constexpr double kBarLabelWidthPad = 4.0;
constexpr double kLabelOverlapEpsilon = 0.01;
// Orders entries without a signal identifier after every real one (0-255).
constexpr int kUnknownSigidOrder = 256;

constexpr double kSlotBarFillRatio = 0.72;
constexpr double kMinBarWidth = 4.0;
constexpr double kMaxBarWidth = 28.0;
constexpr double kMinBarHeight = 1.5;
constexpr double kBarCornerRadius = 2.0;
constexpr int kActiveSlotAlpha = 45;
constexpr double kActiveSlotInset = 1.0;
constexpr double kActiveBarBorderWidth = 1.8;
constexpr double kUnusedBarBorderWidth = 1.6;
constexpr double kZeroBarLineWidth = 2.0;
constexpr double kSnrLabelTopInset = 1.0;
constexpr double kPrnLabelOverflowX = 4.0;
constexpr double kPrnLabelTopGap = 2.0;
constexpr double kPrnLabelBottomPad = 3.0;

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

SnrChartWidget::SnrChartWidget(QWidget * parent)
: QWidget(parent)
{
  setMouseTracking(true);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

QSize SnrChartWidget::minimumSizeHint() const
{
  const double em = std::max(kMinEm, QFontMetricsF(font()).height());
  return QSize(
    static_cast<int>(std::lround(std::max(kMinHintWidth, em * kMinHintWidthEm))),
    static_cast<int>(std::lround(std::max(kMinHintHeight, em * kMinHintHeightEm))));
}

QSize SnrChartWidget::sizeHint() const
{
  const double em = std::max(kMinEm, QFontMetricsF(font()).height());
  return QSize(
    static_cast<int>(std::lround(std::max(kPrefHintWidth, em * kPrefHintWidthEm))),
    static_cast<int>(std::lround(std::max(kPrefHintHeight, em * kPrefHintHeightEm))));
}

void SnrChartWidget::refreshAppearance()
{
  updateGeometry();
  update();
}

bool SnrChartWidget::event(QEvent * event)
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

void SnrChartWidget::changeEvent(QEvent * event)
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

void SnrChartWidget::setSnapshot(const std::optional<SkyviewSnapshot> & snapshot)
{
  snapshot_ = snapshot;
  update();
}

void SnrChartWidget::setColorMode(ColorMode mode)
{
  if (color_mode_ != mode) {
    color_mode_ = mode;
    update();
  }
}

void SnrChartWidget::setSelectedPrn(std::optional<int32_t> prn)
{
  if (selected_prn_ != prn) {
    selected_prn_ = prn;
    update();
  }
}

void SnrChartWidget::setThemePalette(const std::optional<QPalette> & palette)
{
  theme_palette_ = palette;
  update();
}

QPalette SnrChartWidget::effectivePalette() const
{
  return theme_palette_.has_value() ? *theme_palette_ : palette();
}

bool SnrChartWidget::isDarkTheme() const
{
  return is_dark_palette(effectivePalette());
}

const SnrChartWidget::BarHitbox * SnrChartWidget::barAt(double x, double y) const
{
  const QPointF point(x, y);
  for (const auto & hitbox : bar_hitboxes_) {
    if (hitbox.rect.contains(point)) {
      return &hitbox;
    }
  }
  return nullptr;
}

std::optional<SatelliteInfo> SnrChartWidget::hitTest(double x, double y) const
{
  const BarHitbox * hitbox = barAt(x, y);
  return hitbox != nullptr ? std::optional<SatelliteInfo>(hitbox->sat) : std::nullopt;
}

// Tooltips are shown here, for the QEvent::ToolTip Qt sends once the pointer
// rests, rather than from mouseMoveEvent: re-showing the tip on every mouse
// move moved its window each time and made hovering stutter. Passing the
// bar's rect makes Qt hide the tip once the pointer leaves that bar.
void SnrChartWidget::showTooltip(const QPoint & pos, const QPoint & global_pos)
{
  const BarHitbox * hitbox = barAt(pos.x(), pos.y());
  if (hitbox == nullptr) {
    QToolTip::hideText();
    return;
  }
  QToolTip::showText(
    global_pos, format_satellite_tooltip(hitbox->sat), this, hitbox->rect.toAlignedRect());
}

void SnrChartWidget::mouseMoveEvent(QMouseEvent * event)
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

void SnrChartWidget::leaveEvent(QEvent * event)
{
  if (hovered_prn_.has_value()) {
    hovered_prn_.reset();
    setCursor(Qt::ArrowCursor);
    update();
  }
  QWidget::leaveEvent(event);
}

void SnrChartWidget::mousePressEvent(QMouseEvent * event)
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

void SnrChartWidget::paintEvent(QPaintEvent * event)
{
  Q_UNUSED(event);
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.setRenderHint(QPainter::TextAntialiasing, true);

  const QPalette palette = effectivePalette();
  const bool dark = is_dark_palette(palette);
  const QColor window = palette.color(QPalette::Active, QPalette::Window);
  const QColor title_color = palette.color(QPalette::Active, QPalette::WindowText);
  const QColor base = palette.color(QPalette::Active, QPalette::Base);
  const QColor bg_color = dark ? mix_color(window, title_color, kCardDarkMix) : base;
  const QColor border_color = mix_color(
    window, title_color, dark ? kBorderDarkMix : kBorderLightMix);
  const QColor grid_color = mix_color(
    bg_color, title_color, dark ? kGridDarkMix : kGridLightMix);
  const QColor label_color = mix_color(title_color, window, kLabelMix);
  const QColor highlight_color = palette.color(QPalette::Active, QPalette::Highlight);

  const QFont title_font = scaled_font(font(), kTitleFontScale, true);
  const QFontMetricsF title_metrics(title_font);
  const QFont tick_font = scaled_font(font(), kTickFontScale);
  const QFontMetricsF tick_metrics(tick_font);

  // One bar per entry: per signal for a topic that reports each signal, so a
  // satellite's bars sit together, its primary signal first.
  std::vector<SatelliteInfo> sats;
  if (snapshot_.has_value()) {
    sats = snapshot_->satellites;
    const auto signal_order = [](const SatelliteInfo & sat) {
        return sat.sigid.has_value() ? static_cast<int>(*sat.sigid) : kUnknownSigidOrder;
      };
    std::stable_sort(
      sats.begin(), sats.end(),
      [&signal_order](const SatelliteInfo & a, const SatelliteInfo & b) {
        if (a.prn != b.prn) {
          return a.prn < b.prn;
        }
        return signal_order(a) < signal_order(b);
      });
  }

  // Round ceiling up to the next 10 dB-Hz step when any satellite exceeds 50 dB.
  int max_snr = kDefaultMaxSnr;
  for (const auto & sat : sats) {
    if (sat.snr.has_value() && *sat.snr > max_snr) {
      max_snr = ((*sat.snr + kSnrCeilStep - 1) / kSnrCeilStep) * kSnrCeilStep;
    }
  }

  const double left = std::max(
    kMinLeftMargin,
    tick_metrics.horizontalAdvance(QString::number(max_snr)) + kLeftMarginPad);
  const double right = kRightMargin;
  const double top = std::max(kMinTopMargin, title_metrics.height() + kTopMarginPad);
  const double bottom = std::max(kMinBottomMargin, tick_metrics.height() + kBottomMarginPad);
  const double chart_w = std::max(kMinChartSize, static_cast<double>(width()) - left - right);
  const double chart_h = std::max(kMinChartSize, static_cast<double>(height()) - top - bottom);
  const QRectF chart_rect(left, top, chart_w, chart_h);

  painter.setPen(QPen(border_color, kChartBorderWidth, Qt::SolidLine));
  painter.setBrush(QBrush(bg_color));
  painter.drawRoundedRect(chart_rect, kChartCornerRadius, kChartCornerRadius);

  painter.setFont(title_font);
  painter.setPen(title_color);
  painter.drawText(
    QRectF(left, kTitleTopOffset, chart_w, top - kTitleVerticalPad),
    Qt::AlignCenter,
    QStringLiteral("Signal-to-Noise Ratio (dB-Hz)"));

  painter.setFont(tick_font);
  const double tick_h = tick_metrics.height() + kTickLabelHeightPad;
  const double snr_label_h = tick_metrics.height() + kTickLabelHeightPad;
  const double inner_top = std::min(chart_h * kMaxInnerTopRatio, snr_label_h + kInnerTopPad);
  const double plot_h = std::max(kMinPlotHeight, chart_h - inner_top);
  const int step = max_snr <= kSnrFineGridThreshold ? kSnrFineGridStep : kSnrCoarseGridStep;
  for (int val = 0; val <= max_snr; val += step) {
    const double y = top + inner_top +
      plot_h * (1.0 - static_cast<double>(val) / static_cast<double>(max_snr));
    if (val > 0) {
      painter.setPen(QPen(grid_color, kGridLineWidth, Qt::DashLine));
      painter.drawLine(
        QPointF(left + kGridLineInset, y),
        QPointF(left + chart_w - kGridLineInset, y));
    }
    painter.setPen(label_color);
    painter.drawText(
      QRectF(kTickLabelLeftOffset, y - tick_h / 2.0, left - kTickLabelRightPad, tick_h),
      Qt::AlignRight | Qt::AlignVCenter,
      QString::number(val));
  }

  bar_hitboxes_.clear();
  if (sats.empty()) {
    painter.setPen(label_color);
    painter.drawText(chart_rect, Qt::AlignCenter, QStringLiteral("No satellite SNR data"));
    return;
  }

  const double slot_w = chart_w / static_cast<double>(sats.size());
  const double bar_w = std::clamp(slot_w * kSlotBarFillRatio, kMinBarWidth, kMaxBarWidth);
  const double snr_label_min_w =
    tick_metrics.horizontalAdvance(QStringLiteral("99")) + kBarLabelWidthPad;
  const double prn_label_min_w =
    tick_metrics.horizontalAdvance(QStringLiteral("336")) + kBarLabelWidthPad;

  bar_hitboxes_.reserve(sats.size());
  for (std::size_t idx = 0; idx < sats.size(); ++idx) {
    const SatelliteInfo & sat = sats[idx];
    const double slot_x = left + static_cast<double>(idx) * slot_w;
    const double bx = slot_x + (slot_w - bar_w) / 2.0;
    const int snr_val = (sat.snr.has_value() && *sat.snr > 0) ? *sat.snr : 0;
    const double bar_h = plot_h * (static_cast<double>(snr_val) / static_cast<double>(max_snr));
    const double by = top + chart_h - bar_h;

    bar_hitboxes_.push_back(BarHitbox{sat, QRectF(slot_x, top, slot_w, chart_h + bottom)});

    const RgbColor rgb = satellite_rgb(sat, color_mode_);
    const QColor base_color(rgb.r, rgb.g, rgb.b);
    const bool is_active =
      (selected_prn_.has_value() && (*selected_prn_ == sat.prn)) ||
      (hovered_prn_.has_value() && (*hovered_prn_ == sat.prn));

    if (is_active) {
      painter.setPen(Qt::NoPen);
      const QColor active_slot_color(
        highlight_color.red(), highlight_color.green(), highlight_color.blue(),
        kActiveSlotAlpha);
      painter.setBrush(QBrush(active_slot_color));
      painter.drawRect(
        QRectF(
          slot_x + kActiveSlotInset,
          top + kActiveSlotInset,
          slot_w - 2.0 * kActiveSlotInset,
          chart_h - 2.0 * kActiveSlotInset));
    }

    if (bar_h >= kMinBarHeight) {
      const QRectF bar_rect(bx, by, bar_w, bar_h);
      if (sat.used) {
        painter.setPen(
          is_active ? QPen(highlight_color, kActiveBarBorderWidth) : QPen(Qt::NoPen));
        painter.setBrush(QBrush(base_color));
        painter.drawRoundedRect(bar_rect, kBarCornerRadius, kBarCornerRadius);
      } else {
        painter.setPen(QPen(is_active ? highlight_color : base_color, kUnusedBarBorderWidth));
        painter.setBrush(QBrush(base_color, Qt::Dense4Pattern));
        painter.drawRoundedRect(bar_rect, kBarCornerRadius, kBarCornerRadius);
      }
    } else {
      painter.setPen(QPen(base_color, kZeroBarLineWidth, Qt::SolidLine));
      painter.drawLine(
        QPointF(bx, top + chart_h - kMinBarHeight),
        QPointF(bx + bar_w, top + chart_h - kMinBarHeight));
    }

    if (snr_val > 0 && slot_w >= snr_label_min_w) {
      painter.setPen(label_color);
      painter.drawText(
        QRectF(slot_x, std::max(top + kSnrLabelTopInset, by - snr_label_h), slot_w, snr_label_h),
        Qt::AlignCenter,
        QString::number(snr_val));
    }
  }

  // One PRN label under each satellite's run of bars. Skip labels that would
  // crowd the one before when slots are narrower than a 3-digit PRN, while
  // always showing the active (selected or hovered) satellite's PRN.
  double last_label_right = -std::numeric_limits<double>::infinity();
  for (std::size_t first = 0; first < sats.size(); ) {
    std::size_t end = first + 1;
    while (end < sats.size() && sats[end].prn == sats[first].prn) {
      ++end;
    }
    const int32_t prn = sats[first].prn;
    const bool is_active =
      (selected_prn_.has_value() && (*selected_prn_ == prn)) ||
      (hovered_prn_.has_value() && (*hovered_prn_ == prn));
    const double run_x = left + static_cast<double>(first) * slot_w;
    const double run_w = static_cast<double>(end - first) * slot_w;
    const double center = run_x + run_w / 2.0;
    const double label_left = center - prn_label_min_w / 2.0;
    if (is_active || label_left + kLabelOverlapEpsilon >= last_label_right) {
      painter.setPen(is_active ? highlight_color : label_color);
      const double label_w = std::max(run_w, prn_label_min_w) + 2.0 * kPrnLabelOverflowX;
      painter.drawText(
        QRectF(
          center - label_w / 2.0,
          top + chart_h + kPrnLabelTopGap,
          label_w,
          bottom - kPrnLabelBottomPad),
        Qt::AlignCenter,
        QString::number(prn));
      last_label_right = std::max(last_label_right, center + prn_label_min_w / 2.0);
    }
    first = end;
  }
}

}  // namespace rqt_gnss_skyview
