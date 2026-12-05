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

#include <rqt_gps_skyview/skyview_theme.hpp>

#include <QtCore/Qt>
#include <QtCore/QtGlobal>
#include <QtGui/QFontMetrics>
#include <QtGui/QGuiApplication>
#include <QtGui/QStyleHints>

#include <algorithm>
#include <cmath>
#include <optional>

#include <rqt_gps_skyview/skyview_data.hpp>

namespace rqt_gps_skyview
{

namespace
{

// ITU-R BT.601 perceived luminance weights and dark-text cutoff (0-255 scale).
constexpr double kLumaRed = 0.299;
constexpr double kLumaGreen = 0.587;
constexpr double kLumaBlue = 0.114;
constexpr double kDarkTextLuminanceThreshold = 165.0;

constexpr double kMinFontPointSize = 6.5;
constexpr int kMinFontPixelSize = 9;

constexpr double kPlaceholderTextMix = 0.45;
constexpr double kDisabledTextMix = 0.58;
constexpr double kDisabledHighlightMix = 0.25;

constexpr double kCardDarkMix = 0.045;
constexpr double kBorderDarkMix = 0.22;
constexpr double kBorderLightMix = 0.18;
constexpr double kBorderStrongDarkMix = 0.38;
constexpr double kBorderStrongLightMix = 0.34;
constexpr double kButtonHoverMix = 0.07;
constexpr double kButtonPressedMix = 0.16;
constexpr double kButtonCheckedDarkMix = 0.32;
constexpr double kButtonCheckedLightMix = 0.20;
constexpr double kHeaderDarkMix = 0.12;
constexpr double kHeaderLightMix = 0.08;
constexpr double kHeaderHoverDarkMix = 0.17;
constexpr double kHeaderHoverLightMix = 0.13;
constexpr double kScrollMix = 0.28;
constexpr double kScrollHoverMix = 0.45;

constexpr int kMinEmPx = 10;
constexpr int kQssReserveBytes = 2400;
constexpr int kMinPadVPx = 3;
constexpr double kQssPadVScale = 0.22;
constexpr int kMinPadHPx = 8;
constexpr double kQssPadHScale = 0.56;
constexpr int kMinRadiusPx = 3;
constexpr double kQssRadiusScale = 0.24;
constexpr int kMinScrollWidthPx = 10;
constexpr double kQssScrollWidthScale = 0.72;
constexpr int kMinScrollHandlePx = 24;
constexpr double kQssScrollMinScale = 1.6;
constexpr int kMinSplitterWidthPx = 4;
constexpr double kQssSplitterWidthScale = 0.30;
constexpr int kMinScrollRadiusPx = 3;
constexpr int kScrollRadiusDivisor = 3;
constexpr int kMinTooltipPadVPx = 2;
constexpr int kTooltipPadVDeltaPx = 1;
constexpr int kMinTooltipPadHPx = 5;
constexpr int kTooltipPadHDeltaPx = 2;
constexpr int kMinComboPadHPx = 6;
constexpr int kComboPadHDeltaPx = 2;

constexpr double kBadgeDarkBgMix = 0.12;
constexpr double kBadgeDarkBorderMix = 0.45;
constexpr int kMinBadgePadVPx = 2;
constexpr double kBadgePadVScale = 0.14;
constexpr int kMinBadgePadHPx = 6;
constexpr double kBadgePadHScale = 0.48;
constexpr int kMinBadgeRadiusPx = 3;
constexpr double kBadgeRadiusScale = 0.24;

constexpr double kTableSnrDarkMix = 0.22;
constexpr double kTableSnrLightMix = 0.24;

// Snapshot the unmodified desktop palette before standalone mode installs its
// own QPalette on QApplication, so System mode can still infer OS dark/light.
std::optional<QPalette> & desktop_palette_storage()
{
  static std::optional<QPalette> storage;
  return storage;
}

}  // namespace

QString theme_mode_to_string(ThemeMode mode)
{
  switch (mode) {
    case ThemeMode::Light:
      return QStringLiteral("light");
    case ThemeMode::Dark:
      return QStringLiteral("dark");
    case ThemeMode::System:
    default:
      return QStringLiteral("system");
  }
}

ThemeMode theme_mode_from_string(const QString & value)
{
  const QString lowered = value.trimmed().toLower();
  if (lowered == QLatin1String("light")) {
    return ThemeMode::Light;
  }
  if (lowered == QLatin1String("dark")) {
    return ThemeMode::Dark;
  }
  return ThemeMode::System;
}

QColor mix_color(const QColor & a, const QColor & b, double amount)
{
  const double keep = 1.0 - amount;
  return QColor(
    static_cast<int>(std::lround(a.red() * keep + b.red() * amount)),
    static_cast<int>(std::lround(a.green() * keep + b.green() * amount)),
    static_cast<int>(std::lround(a.blue() * keep + b.blue() * amount)));
}

bool is_dark_palette(const QPalette & palette)
{
  return palette.color(QPalette::Window).lightness() <
         palette.color(QPalette::WindowText).lightness();
}

QColor contrasting_text_color(const RgbColor & rgb)
{
  const double luminance = kLumaRed * rgb.r + kLumaGreen * rgb.g + kLumaBlue * rgb.b;
  return luminance > kDarkTextLuminanceThreshold ?
         QColor(0x1D, 0x21, 0x29) : QColor(0xFF, 0xFF, 0xFF);
}

QFont scaled_font(const QFont & base_font, double scale, bool bold)
{
  QFont font(base_font);
  font.setBold(bold);
  const double pt = font.pointSizeF();
  if (pt > 0.0) {
    font.setPointSizeF(std::max(kMinFontPointSize, pt * scale));
  } else if (font.pixelSize() > 0) {
    font.setPixelSize(
      std::max(kMinFontPixelSize, static_cast<int>(std::lround(font.pixelSize() * scale))));
  }
  return font;
}

void capture_desktop_palette()
{
  auto & storage = desktop_palette_storage();
  if (!storage.has_value()) {
    storage = QGuiApplication::palette();
  }
}

bool system_prefers_dark()
{
#if defined(QT_VERSION) && QT_VERSION >= 0x060500
  const QStyleHints * hints = QGuiApplication::styleHints();
  if (hints != nullptr) {
    const Qt::ColorScheme scheme = hints->colorScheme();
    if (scheme != Qt::ColorScheme::Unknown) {
      return scheme == Qt::ColorScheme::Dark;
    }
  }
#endif
  const auto & storage = desktop_palette_storage();
  const QPalette base = storage.has_value() ? *storage : QGuiApplication::palette();
  return is_dark_palette(base);
}

// Build a complete QPalette (active + disabled groups) matching Mapviz's light
// and dark themes so native Qt controls harmonize with custom-painted widgets.
QPalette mapviz_palette(bool dark)
{
  QColor window;
  QColor text;
  QColor base;
  QColor alt_base;
  QColor button;
  QColor highlight;
  QColor link;
  QColor light;
  QColor midlight;
  QColor mid;
  QColor dark_shade;
  QColor shadow;
  QColor tooltip;
  QColor tooltip_text;

  if (dark) {
    window = QColor(0x1F, 0x22, 0x28);
    text = QColor(0xE3, 0xE6, 0xEB);
    base = QColor(0x30, 0x34, 0x3D);
    alt_base = QColor(0x37, 0x3C, 0x46);
    button = QColor(0x33, 0x38, 0x42);
    highlight = QColor(0x3D, 0x7E, 0xEA);
    link = QColor(0x6E, 0xA8, 0xFE);
    light = QColor(0x4A, 0x50, 0x5C);
    midlight = QColor(0x39, 0x3E, 0x48);
    mid = QColor(0x33, 0x37, 0x40);
    dark_shade = QColor(0x14, 0x16, 0x1A);
    shadow = QColor(0x0B, 0x0C, 0x0E);
    tooltip = QColor(0x0F, 0x11, 0x14);
    tooltip_text = QColor(0xE3, 0xE6, 0xEB);
  } else {
    window = QColor(0xF1, 0xF3, 0xF6);
    text = QColor(0x1D, 0x21, 0x29);
    base = QColor(0xFF, 0xFF, 0xFF);
    alt_base = QColor(0xE9, 0xEC, 0xF1);
    button = QColor(0xFB, 0xFC, 0xFD);
    highlight = QColor(0x2F, 0x6F, 0xDE);
    link = QColor(0x1F, 0x5F, 0xCF);
    light = QColor(0xFF, 0xFF, 0xFF);
    midlight = QColor(0xE6, 0xE9, 0xEE);
    mid = QColor(0xC4, 0xC9, 0xD2);
    dark_shade = QColor(0x98, 0x9F, 0xAB);
    shadow = QColor(0x5F, 0x66, 0x73);
    tooltip = QColor(0x1D, 0x21, 0x29);
    tooltip_text = QColor(0xF4, 0xF5, 0xF7);
  }

  const QColor white(0xFF, 0xFF, 0xFF);
  QPalette palette;
  palette.setColor(QPalette::Window, window);
  palette.setColor(QPalette::WindowText, text);
  palette.setColor(QPalette::Base, base);
  palette.setColor(QPalette::AlternateBase, alt_base);
  palette.setColor(QPalette::Text, text);
  palette.setColor(QPalette::Button, button);
  palette.setColor(QPalette::ButtonText, text);
  palette.setColor(QPalette::BrightText, white);
  palette.setColor(QPalette::Highlight, highlight);
  palette.setColor(QPalette::HighlightedText, white);
  palette.setColor(QPalette::Link, link);
  palette.setColor(QPalette::LinkVisited, link);
  palette.setColor(QPalette::Light, light);
  palette.setColor(QPalette::Midlight, midlight);
  palette.setColor(QPalette::Mid, mid);
  palette.setColor(QPalette::Dark, dark_shade);
  palette.setColor(QPalette::Shadow, shadow);
  palette.setColor(QPalette::ToolTipBase, tooltip);
  palette.setColor(QPalette::ToolTipText, tooltip_text);
  palette.setColor(QPalette::PlaceholderText, mix_color(text, window, kPlaceholderTextMix));

  const QColor disabled_text = mix_color(text, window, kDisabledTextMix);
  palette.setColor(QPalette::Disabled, QPalette::WindowText, disabled_text);
  palette.setColor(QPalette::Disabled, QPalette::Text, disabled_text);
  palette.setColor(QPalette::Disabled, QPalette::ButtonText, disabled_text);
  palette.setColor(QPalette::Disabled, QPalette::Base, window);
  palette.setColor(QPalette::Disabled, QPalette::Button, window);
  palette.setColor(
    QPalette::Disabled, QPalette::Highlight, mix_color(window, text, kDisabledHighlightMix));
  palette.setColor(QPalette::Disabled, QPalette::HighlightedText, disabled_text);
  return palette;
}

QString mapviz_stylesheet(const QPalette & palette, const QFont & font)
{
  const bool dark = is_dark_palette(palette);
  const QColor window = palette.color(QPalette::Active, QPalette::Window);
  const QColor text = palette.color(QPalette::Active, QPalette::WindowText);
  const QColor base = palette.color(QPalette::Active, QPalette::Base);
  const QColor alt_base = palette.color(QPalette::Active, QPalette::AlternateBase);
  const QColor button = palette.color(QPalette::Active, QPalette::Button);
  const QColor accent = palette.color(QPalette::Active, QPalette::Highlight);
  const QColor accent_text = palette.color(QPalette::Active, QPalette::HighlightedText);
  const QColor tooltip = palette.color(QPalette::Active, QPalette::ToolTipBase);
  const QColor tooltip_text = palette.color(QPalette::Active, QPalette::ToolTipText);

  const QColor card = dark ? mix_color(window, text, kCardDarkMix) : base;
  const QColor border = mix_color(window, text, dark ? kBorderDarkMix : kBorderLightMix);
  const QColor border_strong = mix_color(
    window, text, dark ? kBorderStrongDarkMix : kBorderStrongLightMix);
  const QColor button_hover = mix_color(button, text, kButtonHoverMix);
  const QColor button_pressed = mix_color(button, text, kButtonPressedMix);
  const QColor button_checked = mix_color(
    button, accent, dark ? kButtonCheckedDarkMix : kButtonCheckedLightMix);
  const QColor header = mix_color(window, text, dark ? kHeaderDarkMix : kHeaderLightMix);
  const QColor header_hover = mix_color(
    window, text, dark ? kHeaderHoverDarkMix : kHeaderHoverLightMix);
  const QColor scroll = mix_color(window, text, kScrollMix);
  const QColor scroll_hover = mix_color(window, text, kScrollHoverMix);

  const int em = std::max(kMinEmPx, QFontMetrics(font).height());
  const int pad_v = std::max(kMinPadVPx, static_cast<int>(std::lround(em * kQssPadVScale)));
  const int pad_h = std::max(kMinPadHPx, static_cast<int>(std::lround(em * kQssPadHScale)));
  const int radius = std::max(kMinRadiusPx, static_cast<int>(std::lround(em * kQssRadiusScale)));
  const int scroll_w = std::max(
    kMinScrollWidthPx, static_cast<int>(std::lround(em * kQssScrollWidthScale)));
  const int scroll_min = std::max(
    kMinScrollHandlePx, static_cast<int>(std::lround(em * kQssScrollMinScale)));
  const int splitter_w = std::max(
    kMinSplitterWidthPx, static_cast<int>(std::lround(em * kQssSplitterWidthScale)));
  const int scroll_radius = std::max(kMinScrollRadiusPx, scroll_w / kScrollRadiusDivisor);

  QString qss;
  qss.reserve(kQssReserveBytes);
  qss += QStringLiteral(
    "QWidget#GpsSkyviewWidget { background: %1; color: %2; }\n"
    "QFrame#SkyviewSummaryBar { background: %3; border: 1px solid %4; border-radius: %5px; }\n"
    "QFrame#SkyviewSummaryBar QLabel { background: transparent; }\n"
    "QFrame#SkyviewSummaryBar QLabel[summaryChip=\"true\"] { "
    "background: %1; border: 1px solid %4; border-radius: %5px; padding: %8px %9px; }\n"
    "QToolTip { background: %6; color: %7; border: 1px solid %4; padding: %8px %9px; }\n")
    .arg(window.name(), text.name(), card.name(), border.name())
    .arg(radius)
    .arg(tooltip.name(), tooltip_text.name())
    .arg(std::max(kMinTooltipPadVPx, pad_v - kTooltipPadVDeltaPx))
    .arg(std::max(kMinTooltipPadHPx, pad_h - kTooltipPadHDeltaPx));

  qss += QStringLiteral(
    "QPushButton { background: %1; color: %2; border: 1px solid %3; "
    "border-radius: %4px; padding: %5px %6px; }\n"
    "QPushButton:hover { background: %7; border-color: %8; }\n"
    "QPushButton:pressed { background: %9; }\n")
    .arg(button.name(), text.name(), border.name())
    .arg(radius)
    .arg(pad_v)
    .arg(pad_h)
    .arg(button_hover.name(), border_strong.name(), button_pressed.name());

  qss += QStringLiteral(
    "QPushButton:checked { background: %1; border-color: %2; }\n"
    "QPushButton:focus, QPushButton:default { border-color: %2; }\n"
    "QPushButton:disabled { background: %3; border-color: %4; }\n")
    .arg(button_checked.name(), accent.name(), window.name(), border.name());

  qss += QStringLiteral(
    "QComboBox { background: %1; color: %2; border: 1px solid %3; "
    "border-radius: %4px; padding: %5px %6px; }\n"
    "QComboBox:hover { border-color: %7; }\n"
    "QComboBox:focus { border-color: %8; }\n"
    "QComboBox QAbstractItemView { background: %1; color: %2; border: 1px solid %7; "
    "selection-background-color: %8; selection-color: %9; }\n")
    .arg(base.name(), text.name(), border.name())
    .arg(radius)
    .arg(pad_v)
    .arg(std::max(kMinComboPadHPx, pad_h - kComboPadHDeltaPx))
    .arg(border_strong.name(), accent.name(), accent_text.name());

  qss += QStringLiteral(
    "QSplitter::handle { background: %1; width: %2px; height: %2px; }\n"
    "QSplitter::handle:hover { background: %3; }\n"
    "QTableWidget { background: %4; alternate-background-color: %5; color: %6; "
    "gridline-color: %7; border: 1px solid %7; border-radius: %8px; "
    "selection-background-color: %3; selection-color: %9; }\n")
    .arg(window.name())
    .arg(splitter_w)
    .arg(accent.name(), base.name(), alt_base.name(), text.name(), border.name())
    .arg(radius)
    .arg(accent_text.name());

  qss += QStringLiteral(
    "QHeaderView::section { background: %1; color: %2; border: none; "
    "border-bottom: 1px solid %3; border-right: 1px solid %3; "
    "padding: %4px 3px; font-weight: bold; }\n"
    "QHeaderView::section:hover { background: %5; }\n")
    .arg(header.name(), text.name(), border.name())
    .arg(pad_v)
    .arg(header_hover.name());

  qss += QStringLiteral(
    "QScrollBar:vertical { background: transparent; width: %1px; margin: 0px; }\n"
    "QScrollBar:horizontal { background: transparent; height: %1px; margin: 0px; }\n"
    "QScrollBar::handle { background: %2; border-radius: %3px; }\n"
    "QScrollBar::handle:vertical { min-height: %4px; margin: 2px; }\n"
    "QScrollBar::handle:horizontal { min-width: %4px; margin: 2px; }\n"
    "QScrollBar::handle:hover, QScrollBar::handle:pressed { background: %5; }\n"
    "QScrollBar::add-line, QScrollBar::sub-line { width: 0px; height: 0px; }\n"
    "QScrollBar::add-page, QScrollBar::sub-page { background: none; }\n")
    .arg(scroll_w)
    .arg(scroll.name())
    .arg(scroll_radius)
    .arg(scroll_min)
    .arg(scroll_hover.name());

  return qss;
}

QString status_badge_qss(
  const std::string & level,
  const QPalette & palette,
  const QFont & font)
{
  const bool dark = is_dark_palette(palette);
  QColor bg;
  QColor fg;
  QColor border;

  if (dark) {
    const QColor window(0x1F, 0x22, 0x28);
    if (level == "none") {
      fg = QColor(0xFF, 0x6B, 0x6B);
    } else if (level == "warn") {
      fg = QColor(0xE3, 0xB3, 0x41);
    } else if (level == "good") {
      fg = QColor(0x56, 0xD3, 0x64);
    } else if (level == "augmented") {
      fg = QColor(0x6E, 0xA8, 0xFE);
    } else if (level == "rtk") {
      fg = QColor(0x4E, 0xD8, 0xB8);
    } else {
      fg = QColor(0xB4, 0xBC, 0xCA);
    }
    bg = mix_color(window, fg, kBadgeDarkBgMix);
    border = mix_color(window, fg, kBadgeDarkBorderMix);
  } else {
    if (level == "none") {
      bg = QColor(0xC6, 0x28, 0x28);
    } else if (level == "warn") {
      bg = QColor(0x85, 0x59, 0x00);
    } else if (level == "good") {
      bg = QColor(0x1A, 0x7F, 0x37);
    } else if (level == "augmented") {
      bg = QColor(0x2F, 0x6F, 0xDE);
    } else if (level == "rtk") {
      bg = QColor(0x11, 0x7A, 0x65);
    } else {
      bg = QColor(0x5F, 0x66, 0x73);
    }
    fg = QColor(0xFF, 0xFF, 0xFF);
    border = bg;
  }

  const int h = QFontMetrics(font).height();
  const int pad_v = std::max(kMinBadgePadVPx, static_cast<int>(std::lround(h * kBadgePadVScale)));
  const int pad_h = std::max(kMinBadgePadHPx, static_cast<int>(std::lround(h * kBadgePadHScale)));
  const int radius = std::max(
    kMinBadgeRadiusPx, static_cast<int>(std::lround(h * kBadgeRadiusScale)));

  return QStringLiteral(
    "QLabel { background-color: %1; color: %2; border: 1px solid %3; "
    "font-weight: bold; padding: %4px %5px; border-radius: %6px; }")
         .arg(bg.name(), fg.name(), border.name())
         .arg(pad_v)
         .arg(pad_h)
         .arg(radius);
}

QColor table_snr_color(const RgbColor & rgb, const QPalette & palette)
{
  const QColor color(rgb.r, rgb.g, rgb.b);
  if (is_dark_palette(palette)) {
    return mix_color(color, QColor(0xFF, 0xFF, 0xFF), kTableSnrDarkMix);
  }
  return mix_color(color, QColor(0x1D, 0x21, 0x29), kTableSnrLightMix);
}

QString format_satellite_tooltip(const SatelliteInfo & sat)
{
  const QString el_str = sat.elevation.has_value() ?
    QStringLiteral("%1\u00b0").arg(*sat.elevation) :
    QStringLiteral("N/A");
  const QString az_str = sat.azimuth.has_value() ?
    QStringLiteral("%1\u00b0").arg(*sat.azimuth) :
    QStringLiteral("N/A");
  const QString snr_str = (sat.snr.has_value() && *sat.snr > 0) ?
    QStringLiteral("%1 dB-Hz").arg(*sat.snr) :
    QStringLiteral("N/A");
  const QString used_str = sat.used ?
    QStringLiteral("Yes (in fix)") :
    QStringLiteral("No (visible)");

  return QStringLiteral(
    "PRN %1 (%2)\n"
    "Used: %3\n"
    "Elevation: %4  |  Azimuth: %5\n"
    "SNR: %6")
         .arg(sat.prn)
         .arg(QString::fromStdString(sat.constellation), used_str, el_str, az_str, snr_str);
}

}  // namespace rqt_gps_skyview
