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

/// @file snr_chart_widget.hpp
/// @brief Interactive vertical C/N0 (SNR) bar chart widget for visible GNSS satellites.

#ifndef RQT_GNSS_SKYVIEW__SNR_CHART_WIDGET_HPP_
#define RQT_GNSS_SKYVIEW__SNR_CHART_WIDGET_HPP_

#include <QtCore/QEvent>  // IWYU pragma: keep
#include <QtCore/QObject>
#include <QtCore/QPoint>
#include <QtCore/QRectF>
#include <QtCore/QSize>  // IWYU pragma: keep
#include <QtGui/QMouseEvent>  // IWYU pragma: keep
#include <QtGui/QPaintEvent>  // IWYU pragma: keep
#include <QtGui/QPalette>
#include <QtWidgets/QWidget>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <rqt_gnss_skyview/skyview_data.hpp>

namespace rqt_gnss_skyview
{

/// Vertical bar chart displaying per-satellite SNR (dB-Hz) sorted by PRN.
///
/// For a topic that reports each signal (GNSSFix, GNSSStatus) there is a bar per
/// signal: a satellite's bars sit side by side under one PRN label.
///
/// Auto-scales its vertical ceiling above 50 dB-Hz in 10 dB steps, renders solid bars
/// for satellites used in the fix and hatched bars for visible-only satellites, and
/// synchronizes hover/selection with the skyplot and satellite table.
class SnrChartWidget : public QWidget
{
  Q_OBJECT

public:
  explicit SnrChartWidget(QWidget * parent = nullptr);

  /// @return Font-scaled minimum widget size.
  QSize minimumSizeHint() const override;

  /// @return Font-scaled preferred widget size.
  QSize sizeHint() const override;

  /// Recompute size hints and repaint after a theme, font, or DPI change.
  void refreshAppearance();

  /// Update the displayed satellite snapshot (or clear when std::nullopt).
  void setSnapshot(const std::optional<SkyviewSnapshot> & snapshot);

  /// Set bar coloring mode (SNR quality bands or GNSS constellation).
  void setColorMode(ColorMode mode);

  /// Highlight the bar for @p prn, or clear the selection when std::nullopt.
  void setSelectedPrn(std::optional<int32_t> prn);

  /// Override the widget's rendering palette, or pass std::nullopt to follow palette().
  void setThemePalette(const std::optional<QPalette> & palette);

  /// @return Currently highlighted satellite PRN, if any.
  std::optional<int32_t> selectedPrn() const noexcept {return selected_prn_;}

  /// @return True when the effective rendering palette is dark.
  bool isDarkTheme() const;

  /// @return Number of satellite bars rendered in the last paint pass.
  std::size_t barCount() const noexcept {return bar_hitboxes_.size();}

signals:
  /// Emitted when the user clicks a satellite bar (has_selection=true) or empty space.
  void satelliteSelected(bool has_selection, int prn);

protected:
  bool event(QEvent * event) override;
  void changeEvent(QEvent * event) override;
  void mouseMoveEvent(QMouseEvent * event) override;
  void leaveEvent(QEvent * event) override;
  void mousePressEvent(QMouseEvent * event) override;
  void paintEvent(QPaintEvent * event) override;

private:
  struct BarHitbox
  {
    SatelliteInfo sat;
    QRectF rect;
  };

  QPalette effectivePalette() const;
  /// The bar under (x, y) from the last paint, or nullptr.
  const BarHitbox * barAt(double x, double y) const;
  std::optional<SatelliteInfo> hitTest(double x, double y) const;
  /// Show (or hide) the tooltip for the bar at pos; called for QEvent::ToolTip.
  void showTooltip(const QPoint & pos, const QPoint & global_pos);

  std::optional<SkyviewSnapshot> snapshot_;
  ColorMode color_mode_{ColorMode::Snr};
  std::optional<int32_t> selected_prn_;
  std::optional<int32_t> hovered_prn_;
  std::vector<BarHitbox> bar_hitboxes_;
  std::optional<QPalette> theme_palette_;
};

}  // namespace rqt_gnss_skyview

#endif  // RQT_GNSS_SKYVIEW__SNR_CHART_WIDGET_HPP_
