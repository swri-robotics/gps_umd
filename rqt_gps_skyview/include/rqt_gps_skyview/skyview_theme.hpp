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

#ifndef RQT_GPS_SKYVIEW__SKYVIEW_THEME_HPP_
#define RQT_GPS_SKYVIEW__SKYVIEW_THEME_HPP_

#include <QtCore/QString>
#include <QtGui/QColor>
#include <QtGui/QFont>
#include <QtGui/QPalette>

#include <string>

#include <rqt_gps_skyview/skyview_data.hpp>

namespace rqt_gps_skyview
{

enum class ThemeMode
{
  System,
  Light,
  Dark
};

QString theme_mode_to_string(ThemeMode mode);
ThemeMode theme_mode_from_string(const QString & value);

QColor mix_color(const QColor & a, const QColor & b, double amount);
bool is_dark_palette(const QPalette & palette);
QColor contrasting_text_color(const RgbColor & rgb);
QFont scaled_font(const QFont & base_font, double scale, bool bold = false);

void capture_desktop_palette();
bool system_prefers_dark();

QPalette mapviz_palette(bool dark);
QString mapviz_stylesheet(const QPalette & palette, const QFont & font);
QString status_badge_qss(
  const std::string & level,
  const QPalette & palette,
  const QFont & font);
QColor table_snr_color(const RgbColor & rgb, const QPalette & palette);
QString format_satellite_tooltip(const SatelliteInfo & sat);

}  // namespace rqt_gps_skyview

#endif  // RQT_GPS_SKYVIEW__SKYVIEW_THEME_HPP_
