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

#include <rqt_gps_skyview/snr_chart_widget.hpp>

#include <QtCore/QEvent>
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

SnrChartWidget::SnrChartWidget(QWidget * parent)
: QWidget(parent)
{
  setMouseTracking(true);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

QSize SnrChartWidget::minimumSizeHint() const
{
  const double em = std::max(12.0, QFontMetricsF(font()).height());
  return QSize(
    static_cast<int>(std::lround(std::max(180.0, em * 13.0))),
    static_cast<int>(std::lround(std::max(130.0, em * 9.0))));
}

QSize SnrChartWidget::sizeHint() const
{
  const double em = std::max(12.0, QFontMetricsF(font()).height());
  return QSize(
    static_cast<int>(std::lround(std::max(320.0, em * 22.0))),
    static_cast<int>(std::lround(std::max(180.0, em * 13.0))));
}

void SnrChartWidget::refreshAppearance()
{
  updateGeometry();
  update();
}

bool SnrChartWidget::event(QEvent * event)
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

std::optional<SatelliteInfo> SnrChartWidget::hitTest(double x, double y) const
{
  const QPointF point(x, y);
  for (const auto & hitbox : bar_hitboxes_) {
    if (hitbox.rect.contains(point)) {
      return hitbox.sat;
    }
  }
  return std::nullopt;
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

  if (hit.has_value()) {
    QToolTip::showText(mouse_global_pos(event), format_satellite_tooltip(*hit), this);
  } else {
    QToolTip::hideText();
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
  const QColor bg_color = dark ? mix_color(window, title_color, 0.045) : base;
  const QColor border_color = mix_color(window, title_color, dark ? 0.22 : 0.18);
  const QColor grid_color = mix_color(bg_color, title_color, dark ? 0.16 : 0.14);
  const QColor label_color = mix_color(title_color, window, 0.40);
  const QColor highlight_color = palette.color(QPalette::Active, QPalette::Highlight);

  const QFont title_font = scaled_font(font(), 0.90, true);
  const QFontMetricsF title_metrics(title_font);
  const QFont tick_font = scaled_font(font(), 0.80);
  const QFontMetricsF tick_metrics(tick_font);

  std::vector<SatelliteInfo> sats;
  if (snapshot_.has_value()) {
    sats = snapshot_->satellites;
    std::sort(
      sats.begin(), sats.end(),
      [](const SatelliteInfo & a, const SatelliteInfo & b) {
        return a.prn < b.prn;
      });
  }

  int max_snr = 50;
  for (const auto & sat : sats) {
    if (sat.snr.has_value() && *sat.snr > max_snr) {
      max_snr = ((*sat.snr + 9) / 10) * 10;
    }
  }

  const double left = std::max(
    32.0, tick_metrics.horizontalAdvance(QString::number(max_snr)) + 12.0);
  const double right = 10.0;
  const double top = std::max(20.0, title_metrics.height() + 6.0);
  const double bottom = std::max(22.0, tick_metrics.height() + 8.0);
  const double chart_w = std::max(20.0, static_cast<double>(width()) - left - right);
  const double chart_h = std::max(20.0, static_cast<double>(height()) - top - bottom);
  const QRectF chart_rect(left, top, chart_w, chart_h);

  painter.setPen(QPen(border_color, 1.0, Qt::SolidLine));
  painter.setBrush(QBrush(bg_color));
  painter.drawRoundedRect(chart_rect, 4.0, 4.0);

  painter.setFont(title_font);
  painter.setPen(title_color);
  painter.drawText(
    QRectF(left, 1.0, chart_w, top - 2.0),
    Qt::AlignCenter,
    QStringLiteral("Signal-to-Noise Ratio (dB-Hz)"));

  painter.setFont(tick_font);
  const double tick_h = tick_metrics.height() + 2.0;
  const double snr_label_h = tick_metrics.height() + 2.0;
  const double inner_top = std::min(chart_h * 0.25, snr_label_h + 2.0);
  const double plot_h = std::max(12.0, chart_h - inner_top);
  const int step = max_snr <= 60 ? 10 : 20;
  for (int val = 0; val <= max_snr; val += step) {
    const double y = top + inner_top +
      plot_h * (1.0 - static_cast<double>(val) / static_cast<double>(max_snr));
    if (val > 0) {
      painter.setPen(QPen(grid_color, 0.8, Qt::DashLine));
      painter.drawLine(QPointF(left + 1.0, y), QPointF(left + chart_w - 1.0, y));
    }
    painter.setPen(label_color);
    painter.drawText(
      QRectF(2.0, y - tick_h / 2.0, left - 6.0, tick_h),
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
  const double bar_w = std::clamp(slot_w * 0.72, 4.0, 28.0);
  const double snr_label_min_w = tick_metrics.horizontalAdvance(QStringLiteral("99")) + 4.0;
  const double prn_label_min_w = tick_metrics.horizontalAdvance(QStringLiteral("336")) + 4.0;
  const int label_stride = std::max(
    1, static_cast<int>(std::floor((prn_label_min_w + slot_w - 0.01) / std::max(1.0, slot_w))));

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
      painter.setBrush(
        QBrush(QColor(highlight_color.red(), highlight_color.green(), highlight_color.blue(), 45)));
      painter.drawRect(QRectF(slot_x + 1.0, top + 1.0, slot_w - 2.0, chart_h - 2.0));
    }

    if (bar_h >= 1.5) {
      const QRectF bar_rect(bx, by, bar_w, bar_h);
      if (sat.used) {
        painter.setPen(is_active ? QPen(highlight_color, 1.8) : QPen(Qt::NoPen));
        painter.setBrush(QBrush(base_color));
        painter.drawRoundedRect(bar_rect, 2.0, 2.0);
      } else {
        painter.setPen(QPen(is_active ? highlight_color : base_color, 1.6));
        painter.setBrush(QBrush(base_color, Qt::Dense4Pattern));
        painter.drawRoundedRect(bar_rect, 2.0, 2.0);
      }
    } else {
      painter.setPen(QPen(base_color, 2.0, Qt::SolidLine));
      painter.drawLine(
        QPointF(bx, top + chart_h - 1.5),
        QPointF(bx + bar_w, top + chart_h - 1.5));
    }

    if (snr_val > 0 && slot_w >= snr_label_min_w) {
      painter.setPen(label_color);
      painter.drawText(
        QRectF(slot_x, std::max(top + 1.0, by - snr_label_h), slot_w, snr_label_h),
        Qt::AlignCenter,
        QString::number(snr_val));
    }

    if ((static_cast<int>(idx) % label_stride == 0) || is_active) {
      painter.setPen(is_active ? highlight_color : label_color);
      painter.drawText(
        QRectF(slot_x - 4.0, top + chart_h + 2.0, slot_w + 8.0, bottom - 3.0),
        Qt::AlignCenter,
        QString::number(sat.prn));
    }
  }
}

}  // namespace rqt_gps_skyview
