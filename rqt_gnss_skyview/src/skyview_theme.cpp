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

#include <rqt_gnss_skyview/skyview_theme.hpp>

#include <QtCore/QByteArray>
#include <QtCore/QFile>
#include <QtCore/QIODevice>
#include <QtCore/Qt>
#include <QtCore/QtGlobal>
#include <QtGui/QFontMetrics>
#include <QtGui/QGuiApplication>
#include <QtGui/QStyleHints>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

#include <rqt_gnss_skyview/skyview_data.hpp>
#include <rqt_gnss_skyview/upstream_headers.hpp>  // IWYU pragma: keep
#if RQT_GNSS_SKYVIEW_HAS_QT_CORE_QT_RESOURCE
#include <QtCore/QtResource>
#endif

// Q_INIT_RESOURCE must be invoked at global scope (outside any namespace,
// including an anonymous namespace).
static void ensure_skyview_resources_initialized()
{
  static const bool initialized = []() {
      Q_INIT_RESOURCE(skyview);
      return true;
    }();
  static_cast<void>(initialized);
}

namespace rqt_gnss_skyview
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

QString load_qss_resource(const QString & resource_path)
{
  ensure_skyview_resources_initialized();
  QFile file(resource_path);
  if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
    return QString();
  }
  return QString::fromUtf8(file.readAll());
}

const QString & skyview_qss_template()
{
  static const QString tmpl = load_qss_resource(QStringLiteral(":/rqt_gnss_skyview/skyview.qss"));
  return tmpl;
}

const QString & status_badge_qss_template()
{
  static const QString tmpl = load_qss_resource(
    QStringLiteral(":/rqt_gnss_skyview/status_badge.qss"));
  return tmpl;
}

template<std::size_t N>
QString render_qss_template(
  QString qss,
  const std::array<std::pair<QLatin1String, QString>, N> & tokens)
{
  for (const auto & [token, value] : tokens) {
    qss.replace(token, value);
  }
  return qss;
}

// Orders signals without an identifier after every real one (0-255).
constexpr int kUnknownSigidOrder = 256;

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

// Build a complete QPalette (active + disabled groups) for the built-in light
// and dark themes so native Qt controls harmonize with custom-painted widgets.
QPalette skyview_palette(bool dark)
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

QString skyview_stylesheet(const QPalette & palette, const QFont & font)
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

  const int tooltip_pad_v = std::max(kMinTooltipPadVPx, pad_v - kTooltipPadVDeltaPx);
  const int tooltip_pad_h = std::max(kMinTooltipPadHPx, pad_h - kTooltipPadHDeltaPx);
  const int combo_pad_h = std::max(kMinComboPadHPx, pad_h - kComboPadHDeltaPx);

  const std::array<std::pair<QLatin1String, QString>, 29> tokens = {{
    {QLatin1String("{{window}}"), window.name()},
    {QLatin1String("{{text}}"), text.name()},
    {QLatin1String("{{card}}"), card.name()},
    {QLatin1String("{{base}}"), base.name()},
    {QLatin1String("{{alt_base}}"), alt_base.name()},
    {QLatin1String("{{border}}"), border.name()},
    {QLatin1String("{{border_strong}}"), border_strong.name()},
    {QLatin1String("{{accent}}"), accent.name()},
    {QLatin1String("{{accent_text}}"), accent_text.name()},
    {QLatin1String("{{tooltip}}"), tooltip.name()},
    {QLatin1String("{{tooltip_text}}"), tooltip_text.name()},
    {QLatin1String("{{button}}"), button.name()},
    {QLatin1String("{{button_hover}}"), button_hover.name()},
    {QLatin1String("{{button_pressed}}"), button_pressed.name()},
    {QLatin1String("{{button_checked}}"), button_checked.name()},
    {QLatin1String("{{header}}"), header.name()},
    {QLatin1String("{{header_hover}}"), header_hover.name()},
    {QLatin1String("{{scroll}}"), scroll.name()},
    {QLatin1String("{{scroll_hover}}"), scroll_hover.name()},
    {QLatin1String("{{radius}}"), QString::number(radius)},
    {QLatin1String("{{pad_v}}"), QString::number(pad_v)},
    {QLatin1String("{{pad_h}}"), QString::number(pad_h)},
    {QLatin1String("{{tooltip_pad_v}}"), QString::number(tooltip_pad_v)},
    {QLatin1String("{{tooltip_pad_h}}"), QString::number(tooltip_pad_h)},
    {QLatin1String("{{combo_pad_h}}"), QString::number(combo_pad_h)},
    {QLatin1String("{{splitter_w}}"), QString::number(splitter_w)},
    {QLatin1String("{{scroll_w}}"), QString::number(scroll_w)},
    {QLatin1String("{{scroll_radius}}"), QString::number(scroll_radius)},
    {QLatin1String("{{scroll_min}}"), QString::number(scroll_min)},
  }};

  return render_qss_template(skyview_qss_template(), tokens);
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

  const std::array<std::pair<QLatin1String, QString>, 6> tokens = {{
    {QLatin1String("{{bg}}"), bg.name()},
    {QLatin1String("{{fg}}"), fg.name()},
    {QLatin1String("{{border}}"), border.name()},
    {QLatin1String("{{pad_v}}"), QString::number(pad_v)},
    {QLatin1String("{{pad_h}}"), QString::number(pad_h)},
    {QLatin1String("{{radius}}"), QString::number(radius)},
  }};

  return render_qss_template(status_badge_qss_template(), tokens);
}

QColor table_snr_color(const RgbColor & rgb, const QPalette & palette)
{
  const QColor color(rgb.r, rgb.g, rgb.b);
  if (is_dark_palette(palette)) {
    return mix_color(color, QColor(0xFF, 0xFF, 0xFF), kTableSnrDarkMix);
  }
  return mix_color(color, QColor(0x1D, 0x21, 0x29), kTableSnrLightMix);
}

QString format_satellite_tooltip(
  const SatelliteInfo & sat, const std::vector<SatelliteInfo> & satellite_signals)
{
  const QString el_str = sat.elevation.has_value() ?
    QStringLiteral("%1\u00b0").arg(*sat.elevation) :
    QStringLiteral("N/A");
  const QString az_str = sat.azimuth.has_value() ?
    QStringLiteral("%1\u00b0").arg(*sat.azimuth) :
    QStringLiteral("N/A");
  QString snr_str = (sat.snr.has_value() && *sat.snr > 0) ?
    QStringLiteral("%1 dB-Hz").arg(*sat.snr) :
    QStringLiteral("N/A");
  // Which signal the SNR is of, for a topic that says (GNSSFix).
  if (!sat.signal.empty()) {
    snr_str += QStringLiteral(" (%1)").arg(QString::fromStdString(sat.signal));
  }
  const QString used_str = sat.used ?
    QStringLiteral("Yes (in fix)") :
    QStringLiteral("No (visible)");

  QString signal_str = QStringLiteral("SNR: %1").arg(snr_str);
  if (!satellite_signals.empty()) {
    // Primary signal first, as the SNR chart orders them; unidentified last.
    const auto order = [](const SatelliteInfo & signal) {
        return signal.sigid.has_value() ? static_cast<int>(*signal.sigid) : kUnknownSigidOrder;
      };
    std::vector<SatelliteInfo> ordered = satellite_signals;
    std::stable_sort(
      ordered.begin(), ordered.end(),
      [&order](const SatelliteInfo & a, const SatelliteInfo & b) {
        return order(a) < order(b);
      });
    signal_str = QStringLiteral("Signals:");
    for (const SatelliteInfo & signal : ordered) {
      const QString name = signal.signal.empty() ?
        QStringLiteral("Unidentified") : QString::fromStdString(signal.signal);
      const QString snr = (signal.snr.has_value() && *signal.snr > 0) ?
        QStringLiteral("%1 dB-Hz").arg(*signal.snr) :
        QStringLiteral("N/A");
      signal_str += QStringLiteral("\n  %1: %2").arg(name, snr);
    }
  }

  return QStringLiteral(
    "PRN %1 (%2)\n"
    "Used: %3\n"
    "Elevation: %4  |  Azimuth: %5\n"
    "%6")
         .arg(sat.prn)
         .arg(QString::fromStdString(sat.constellation), used_str, el_str, az_str, signal_str);
}

}  // namespace rqt_gnss_skyview
