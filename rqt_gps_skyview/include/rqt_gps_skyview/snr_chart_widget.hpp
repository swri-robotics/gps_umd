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

#ifndef RQT_GPS_SKYVIEW__SNR_CHART_WIDGET_HPP_
#define RQT_GPS_SKYVIEW__SNR_CHART_WIDGET_HPP_

#include <QtCore/QEvent>  // IWYU pragma: keep
#include <QtCore/QObject>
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

#include <rqt_gps_skyview/skyview_data.hpp>

namespace rqt_gps_skyview
{

class SnrChartWidget : public QWidget
{
  Q_OBJECT

public:
  explicit SnrChartWidget(QWidget * parent = nullptr);

  QSize minimumSizeHint() const override;
  QSize sizeHint() const override;

  void refreshAppearance();

  void setSnapshot(const std::optional<SkyviewSnapshot> & snapshot);
  void setColorMode(ColorMode mode);
  void setSelectedPrn(std::optional<int32_t> prn);
  void setThemePalette(const std::optional<QPalette> & palette);

  std::optional<int32_t> selectedPrn() const noexcept {return selected_prn_;}
  bool isDarkTheme() const;
  std::size_t barCount() const noexcept {return bar_hitboxes_.size();}

signals:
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
  std::optional<SatelliteInfo> hitTest(double x, double y) const;

  std::optional<SkyviewSnapshot> snapshot_;
  ColorMode color_mode_{ColorMode::Snr};
  std::optional<int32_t> selected_prn_;
  std::optional<int32_t> hovered_prn_;
  std::vector<BarHitbox> bar_hitboxes_;
  std::optional<QPalette> theme_palette_;
};

}  // namespace rqt_gps_skyview

#endif  // RQT_GPS_SKYVIEW__SNR_CHART_WIDGET_HPP_
