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

/// @file skyview_theme.hpp
/// @brief Built-in light/dark palettes, font-scaled QSS generation, and
///        shared color/tooltip helpers for rqt_gnss_skyview widgets.

#ifndef RQT_GNSS_SKYVIEW__SKYVIEW_THEME_HPP_
#define RQT_GNSS_SKYVIEW__SKYVIEW_THEME_HPP_

#include <QtCore/QString>
#include <QtGui/QColor>
#include <QtGui/QFont>
#include <QtGui/QPalette>

#include <string>
#include <vector>

#include <rqt_gnss_skyview/skyview_data.hpp>

namespace rqt_gnss_skyview
{

/// User-selectable color theme mode.
enum class ThemeMode
{
  System,  ///< Follow OS color scheme (standalone) or host rqt palette (embedded).
  Light,   ///< Force built-in light palette.
  Dark     ///< Force built-in dark palette.
};

/// Serialize a ThemeMode to its settings key string ("system", "light", or "dark").
QString theme_mode_to_string(ThemeMode mode);

/// Parse a theme mode string (case-insensitive), defaulting to ThemeMode::System.
ThemeMode theme_mode_from_string(const QString & value);

/// Linearly blend color @p a toward @p b by factor @p amount in [0, 1].
QColor mix_color(const QColor & a, const QColor & b, double amount);

/// @return True when @p palette has a darker Window background than WindowText.
bool is_dark_palette(const QPalette & palette);

/// @return High-contrast dark or white text color for legibility on @p rgb.
QColor contrasting_text_color(const RgbColor & rgb);

/// Return a copy of @p base_font scaled by @p scale (with minimum readability floor).
QFont scaled_font(const QFont & base_font, double scale, bool bold = false);

/// Snapshot the original desktop QPalette once before standalone theming alters it.
void capture_desktop_palette();

/// @return True when the OS desktop prefers a dark color scheme.
bool system_prefers_dark();

/// Build a QPalette for the built-in light or dark theme colors.
QPalette skyview_palette(bool dark);

/// Build font-scaled QSS derived from @p palette and @p font metrics.
QString skyview_stylesheet(const QPalette & palette, const QFont & font);

/// Build QSS styling for the fix-status badge under severity @p level.
QString status_badge_qss(
  const std::string & level,
  const QPalette & palette,
  const QFont & font);

/// Adjust a satellite RGB color for high readability in the satellite table.
QColor table_snr_color(const RgbColor & rgb, const QPalette & palette);

/// Build a multi-line tooltip summarizing PRN, constellation, fix usage, geometry, and SNR
/// (with its signal, when known).
///
/// @param satellite_signals The satellite's signals, for a topic that reports each one
///        (GNSSFix, GNSSStatus). When given, they are listed with their SNRs, ordered by
///        signal identifier, in place of the single SNR line.
QString format_satellite_tooltip(
  const SatelliteInfo & sat, const std::vector<SatelliteInfo> & satellite_signals = {});

}  // namespace rqt_gnss_skyview

#endif  // RQT_GNSS_SKYVIEW__SKYVIEW_THEME_HPP_
