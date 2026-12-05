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

#include <gtest/gtest.h>

#include <QtCore/QByteArray>
#include <QtCore/QEvent>
#include <QtCore/QList>
#include <QtCore/QPoint>
#include <QtCore/QSize>
#include <QtCore/QString>
#include <QtCore/QtGlobal>
#include <QtGui/QColor>
#include <QtGui/QFont>
#include <QtGui/QHelpEvent>
#include <QtGui/QPalette>
#include <QtGui/QPixmap>
#include <QtGui/QTextDocumentFragment>
#include <QtWidgets/QApplication>
#include <QtWidgets/QHeaderView>
#include <QtWidgets/QLabel>
#include <QtWidgets/QTableWidget>  // IWYU pragma: keep
#include <QtWidgets/QTableWidgetItem>  // IWYU pragma: keep
#include <QtWidgets/QToolTip>
#include <QtWidgets/QWidget>

#include <array>
#include <cstdlib>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#include <rqt_gps_skyview/skyplot_widget.hpp>
#include <rqt_gps_skyview/skyview_data.hpp>
#include <rqt_gps_skyview/skyview_theme.hpp>
#include <rqt_gps_skyview/skyview_widget.hpp>
#include <rqt_gps_skyview/snr_chart_widget.hpp>

using rqt_gps_skyview::ColorMode;
using rqt_gps_skyview::SkyplotWidget;
using rqt_gps_skyview::SkyviewSavedState;
using rqt_gps_skyview::SkyviewSnapshot;
using rqt_gps_skyview::SkyviewWidget;
using rqt_gps_skyview::SnrChartWidget;
using rqt_gps_skyview::ThemeMode;
using rqt_gps_skyview::TrailHistory;
using rqt_gps_skyview::format_satellite_tooltip;
using rqt_gps_skyview::skyview_palette;
using rqt_gps_skyview::snapshot_from_gps_fix;
using rqt_gps_skyview::snapshot_from_gps_status;

namespace
{

gps_msgs::msg::GPSFix sample_gps_fix()
{
  gps_msgs::msg::GPSFix msg;
  msg.header.frame_id = "gps";
  msg.latitude = 29.4241;
  msg.longitude = -98.4936;
  msg.altitude = 200.0;
  msg.hdop = 0.85;
  msg.vdop = 1.25;
  msg.pdop = 1.51;
  msg.status.status = gps_msgs::msg::GPSStatus::STATUS_SBAS_FIX;
  msg.status.satellites_used = 4;
  msg.status.satellite_used_prn = {3, 14, 71, 133};
  msg.status.satellites_visible = 6;
  msg.status.satellite_visible_prn = {3, 14, 29, 71, 133, 312};
  msg.status.satellite_visible_z = {78, 52, 18, 41, 35, 22};
  msg.status.satellite_visible_azimuth = {15, 110, 215, 290, 180, 55};
  msg.status.satellite_visible_snr = {46, 38, 17, 32, 41, 0};
  return msg;
}

// A rich-text label's text as the user reads it.
QString plain_text(const QLabel * label)
{
  return QTextDocumentFragment::fromHtml(label->text()).toPlainText();
}

// Send QEvent::ToolTip, as Qt does when the pointer rests, at each point of a
// grid over the widget until the tooltip text contains `needle`. Returns that
// text, or an empty string if no point produced it.
QString find_tooltip(QWidget & widget, const QString & needle, int step)
{
  for (int y = 0; y < widget.height(); y += step) {
    for (int x = 0; x < widget.width(); x += step) {
      const QPoint pos(x, y);
      QHelpEvent event(QEvent::ToolTip, pos, widget.mapToGlobal(pos));
      QApplication::sendEvent(&widget, &event);
      if (QToolTip::isVisible() && QToolTip::text().contains(needle)) {
        return QToolTip::text();
      }
    }
  }
  return {};
}

class SkyviewWidgetsTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    orig_palette_ = QApplication::palette();
    orig_font_ = QApplication::font();
    orig_sheet_ = qApp->styleSheet();
  }

  void TearDown() override
  {
    QApplication::setPalette(orig_palette_);
    QApplication::setFont(orig_font_);
    qApp->setStyleSheet(orig_sheet_);
  }

  QPalette orig_palette_;
  QFont orig_font_;
  QString orig_sheet_;
};

}  // namespace

TEST_F(SkyviewWidgetsTest, SkyplotRendersAcrossModesAndThemes)
{
  SkyplotWidget widget;
  widget.resize(420, 420);

  // Empty state render.
  EXPECT_FALSE(widget.grab().isNull());

  const SkyviewSnapshot snap = snapshot_from_gps_fix(sample_gps_fix());
  TrailHistory::TrailMap trails;
  trails[3] = {{70, 10}, {74, 12}, {78, 15}};
  trails[14] = {{45, 100}, {52, 110}};

  widget.setShowTrails(true);
  widget.setSnapshot(snap, trails);
  widget.setSelectedPrn(14);

  EXPECT_FALSE(widget.grab().isNull());
  EXPECT_EQ(widget.markerCount(), 6u);

  // Constellation mode and dark palette render.
  widget.setColorMode(ColorMode::Constellation);
  QPalette dark_palette;
  dark_palette.setColor(QPalette::Window, QColor(24, 28, 34));
  widget.setPalette(dark_palette);
  EXPECT_FALSE(widget.grab().isNull());

  // Empty geometry overlay render.
  gps_msgs::msg::GPSStatus empty_status;
  empty_status.satellites_used = 8;
  widget.setSnapshot(snapshot_from_gps_status(empty_status), TrailHistory::TrailMap{});
  EXPECT_FALSE(widget.grab().isNull());

  // Tooltip formatting sanity check.
  const QString tip = format_satellite_tooltip(snap.satellites[0]);
  EXPECT_TRUE(tip.contains(QStringLiteral("PRN 3")));
  EXPECT_TRUE(tip.contains(QStringLiteral("GPS")));
  EXPECT_TRUE(tip.contains(QStringLiteral("46 dB-Hz")));
}

TEST_F(SkyviewWidgetsTest, SnrChartRendersAndScales)
{
  SnrChartWidget chart;
  chart.resize(360, 200);
  EXPECT_FALSE(chart.grab().isNull());

  auto msg = sample_gps_fix();
  msg.status.satellite_visible_snr[0] = 62;  // Exceeds default 50 dB ceiling.
  const SkyviewSnapshot snap = snapshot_from_gps_fix(msg);
  chart.setSnapshot(snap);
  chart.setSelectedPrn(3);
  EXPECT_FALSE(chart.grab().isNull());
  EXPECT_EQ(chart.barCount(), 6u);
}

TEST_F(SkyviewWidgetsTest, TooltipsComeFromToolTipEvents)
{
  // Tooltips are shown for QEvent::ToolTip (pointer at rest), not on every
  // mouse move; resting on a bar or marker names that satellite.
  SnrChartWidget chart;
  chart.resize(360, 200);
  chart.setSnapshot(snapshot_from_gps_fix(sample_gps_fix()));
  chart.show();
  EXPECT_FALSE(chart.grab().isNull());  // Paints, laying out the bars.
  EXPECT_TRUE(find_tooltip(chart, QStringLiteral("PRN "), 4).contains(QStringLiteral("dB-Hz")));

  // A satellite the chart does not have, so a tip left over from the chart
  // cannot satisfy this check.
  auto msg = sample_gps_fix();
  msg.status.satellites_visible = 1;
  msg.status.satellite_visible_prn = {5};
  msg.status.satellite_visible_z = {45};
  msg.status.satellite_visible_azimuth = {90};
  msg.status.satellite_visible_snr = {40};
  SkyplotWidget plot;
  plot.resize(420, 420);
  plot.setSnapshot(snapshot_from_gps_fix(msg), TrailHistory::TrailMap{});
  plot.show();
  EXPECT_FALSE(plot.grab().isNull());  // Paints, placing the marker.
  EXPECT_FALSE(find_tooltip(plot, QStringLiteral("PRN 5"), 3).isEmpty());

  QToolTip::hideText();
}

TEST_F(SkyviewWidgetsTest, SkyviewWidgetInteractionAndSettings)
{
  SkyviewWidget widget(nullptr);
  widget.resize(860, 520);

  const SkyviewSnapshot snap = snapshot_from_gps_fix(sample_gps_fix());
  widget.applySnapshot(snap);
  EXPECT_EQ(widget.satelliteTable()->rowCount(), 6);
  EXPECT_EQ(widget.statusBadge()->text(), QStringLiteral("3D SBAS Fix"));
  const QString sat_count = plain_text(widget.satCountLabel());
  EXPECT_TRUE(sat_count.contains(QStringLiteral("Sats")));
  EXPECT_TRUE(sat_count.contains(QStringLiteral("4 used / 6 visible")));
  const QString position_text = plain_text(widget.positionLabel());
  EXPECT_TRUE(position_text.contains(QStringLiteral("Lat")));
  EXPECT_TRUE(position_text.contains(QStringLiteral("29.424100")));
  EXPECT_TRUE(position_text.contains(QStringLiteral("Alt")));
  EXPECT_TRUE(position_text.contains(QStringLiteral("200.0 m")));
  const QString dop_text = plain_text(widget.dopLabel());
  EXPECT_TRUE(dop_text.contains(QStringLiteral("HDOP")));
  EXPECT_TRUE(dop_text.contains(QStringLiteral("0.85")));
  // Field names and values are styled apart: values are bold monospace, names are not.
  EXPECT_TRUE(widget.dopLabel()->text().contains(QStringLiteral("<b>0.85</b>")));
  EXPECT_TRUE(widget.dopLabel()->text().contains(QStringLiteral("font-family:monospace")));
  EXPECT_FALSE(widget.dopLabel()->text().contains(QStringLiteral("<b>HDOP")));

  // Table sorts ascending by PRN by default.
  std::vector<int> table_prns;
  for (int row = 0; row < widget.satelliteTable()->rowCount(); ++row) {
    table_prns.push_back(widget.satelliteTable()->item(row, 0)->text().toInt());
  }
  const std::vector<int> expected_prns = {3, 14, 29, 71, 133, 312};
  EXPECT_EQ(table_prns, expected_prns);

  // Selection sync from skyplot to table and SNR chart.
  widget.selectSatellite(71);
  EXPECT_EQ(widget.skyplotWidget()->selectedPrn(), 71);
  EXPECT_EQ(widget.snrChartWidget()->selectedPrn(), 71);
  const QList<QTableWidgetItem *> selected_items = widget.satelliteTable()->selectedItems();
  ASSERT_FALSE(selected_items.isEmpty());
  EXPECT_EQ(selected_items.first()->text(), QStringLiteral("71"));

  // Selecting a non-PRN cell still resolves the row's PRN, not the cell's sort value.
  widget.satelliteTable()->clearSelection();
  widget.satelliteTable()->setCurrentCell(1, 3);  // Row 1 (PRN 14), Elevation column
  EXPECT_EQ(widget.selectedPrn(), 14);
  EXPECT_EQ(widget.skyplotWidget()->selectedPrn(), 14);
  EXPECT_EQ(widget.snrChartWidget()->selectedPrn(), 14);

  // Render full composite widget.
  EXPECT_FALSE(widget.grab().isNull());

  // Settings save/restore round-trip.
  widget.setColorMode(ColorMode::Constellation);
  widget.setShowTrails(true);
  widget.setTopic("/extended_fix");
  const SkyviewSavedState saved = widget.captureState();

  SkyviewWidget restored(nullptr);
  restored.restoreState(saved);
  EXPECT_EQ(restored.colorMode(), ColorMode::Constellation);
  EXPECT_TRUE(restored.showTrails());
  ASSERT_TRUE(restored.pendingTopic().has_value());
  EXPECT_EQ(*restored.pendingTopic(), "/extended_fix");

  // Explicit CLI initial_topic takes precedence over saved topic.
  SkyviewWidget cli_widget(nullptr, "/cli_fix");
  cli_widget.restoreState(saved);
  ASSERT_TRUE(cli_widget.pendingTopic().has_value());
  EXPECT_EQ(*cli_widget.pendingTopic(), "/cli_fix");
  cli_widget.shutdownPlugin();

  // Clear resets UI cleanly.
  widget.clearDisplay();
  EXPECT_EQ(widget.satelliteTable()->rowCount(), 0);
  EXPECT_EQ(widget.statusBadge()->text(), QStringLiteral("No Data"));

  widget.shutdownPlugin();
  restored.shutdownPlugin();
}

TEST_F(SkyviewWidgetsTest, TableUpdatesRowsInPlace)
{
  SkyviewWidget widget(nullptr);
  widget.resize(860, 520);
  QTableWidget * table = widget.satelliteTable();

  auto row_of = [table](int prn) {
      for (int row = 0; row < table->rowCount(); ++row) {
        if (table->item(row, 0)->text().toInt() == prn) {
          return row;
        }
      }
      return -1;
    };

  widget.applySnapshot(snapshot_from_gps_fix(sample_gps_fix()));
  ASSERT_EQ(table->rowCount(), 6);
  const QTableWidgetItem * prn14_item = table->item(row_of(14), 0);
  widget.selectSatellite(71);

  // PRN 14's SNR changes, PRN 29 is gone, PRN 5 is new, and PRN 3 appears a
  // second time, as receivers that report each signal separately list it.
  auto msg = sample_gps_fix();
  msg.status.satellites_visible = 7;
  msg.status.satellite_visible_prn = {3, 14, 71, 133, 312, 5, 3};
  msg.status.satellite_visible_z = {78, 52, 41, 35, 22, 12, 78};
  msg.status.satellite_visible_azimuth = {15, 110, 290, 180, 55, 300, 15};
  msg.status.satellite_visible_snr = {46, 40, 32, 41, 0, 25, 39};
  widget.applySnapshot(snapshot_from_gps_fix(msg));

  ASSERT_EQ(table->rowCount(), 7);
  std::vector<int> table_prns;
  for (int row = 0; row < table->rowCount(); ++row) {
    table_prns.push_back(table->item(row, 0)->text().toInt());
  }
  const std::vector<int> expected_prns = {3, 3, 5, 14, 71, 133, 312};
  EXPECT_EQ(table_prns, expected_prns);

  // The surviving row was updated in place rather than rebuilt.
  ASSERT_GE(row_of(14), 0);
  EXPECT_EQ(table->item(row_of(14), 0), prn14_item);
  EXPECT_EQ(table->item(row_of(14), 5)->text(), QStringLiteral("40"));
  EXPECT_EQ(row_of(29), -1);

  // The selection survives the update.
  EXPECT_EQ(widget.selectedPrn(), 71);
  const QList<QTableWidgetItem *> selected_items = table->selectedItems();
  ASSERT_FALSE(selected_items.isEmpty());
  EXPECT_EQ(selected_items.first()->text(), QStringLiteral("71"));

  // Every row shares the measured height.
  const int height = table->rowHeight(0);
  EXPECT_GT(height, 0);
  for (int row = 1; row < table->rowCount(); ++row) {
    EXPECT_EQ(table->rowHeight(row), height);
  }

  widget.shutdownPlugin();
}

TEST_F(SkyviewWidgetsTest, ThemeDarkModeAndDpiSwitches)
{
  const QPalette light = skyview_palette(false);
  const QPalette dark = skyview_palette(true);
  EXPECT_EQ(light.color(QPalette::Window), QColor(0xF1, 0xF3, 0xF6));
  EXPECT_EQ(dark.color(QPalette::Window), QColor(0x1F, 0x22, 0x28));

  // Embedded widget follows host palette changes and scopes explicit Light/Dark.
  QApplication::setPalette(light);
  SkyviewWidget widget(nullptr, {}, false);
  widget.resize(960, 560);
  widget.applySnapshot(snapshot_from_gps_fix(sample_gps_fix()));
  EXPECT_FALSE(widget.skyplotWidget()->isDarkTheme());

  QApplication::setPalette(dark);
  QEvent palette_ev(QEvent::PaletteChange);
  QApplication::sendEvent(&widget, &palette_ev);
  QApplication::processEvents();
  EXPECT_TRUE(widget.skyplotWidget()->isDarkTheme());
  EXPECT_TRUE(widget.snrChartWidget()->isDarkTheme());

  widget.setThemeMode(ThemeMode::Light);
  EXPECT_FALSE(widget.skyplotWidget()->isDarkTheme());
  EXPECT_EQ(QApplication::palette().color(QPalette::Window), dark.color(QPalette::Window));

  // Settings persist theme_mode.
  widget.setThemeMode(ThemeMode::Dark);
  const SkyviewSavedState saved = widget.captureState();
  SkyviewWidget restored(nullptr, {}, false);
  restored.restoreState(saved);
  EXPECT_EQ(restored.themeMode(), ThemeMode::Dark);
  EXPECT_TRUE(restored.skyplotWidget()->isDarkTheme());
  restored.shutdownPlugin();

  // Font and DPI switch events rescale layout metrics cleanly.
  QFont small_font(orig_font_);
  small_font.setPointSizeF(9.0);
  QFont large_font(orig_font_);
  large_font.setPointSizeF(16.0);

  widget.setFont(small_font);
  widget.refreshAppearance();
  const int small_sky_hint = widget.skyplotWidget()->sizeHint().width();
  const int small_min_sec = widget.satelliteTable()->horizontalHeader()->minimumSectionSize();

  widget.setFont(large_font);
  QEvent font_ev(QEvent::ApplicationFontChange);
  QApplication::sendEvent(&widget, &font_ev);
#if defined(QT_VERSION) && QT_VERSION >= 0x060600
  QEvent dpr_ev(QEvent::DevicePixelRatioChange);
  QApplication::sendEvent(&widget, &dpr_ev);
  QApplication::sendEvent(widget.skyplotWidget(), &dpr_ev);
  QApplication::sendEvent(widget.snrChartWidget(), &dpr_ev);
#endif
  QApplication::processEvents();

  EXPECT_GT(widget.skyplotWidget()->sizeHint().width(), small_sky_hint);
  EXPECT_GT(widget.satelliteTable()->horizontalHeader()->minimumSectionSize(), small_min_sec);
  EXPECT_FALSE(widget.grab().isNull());
  widget.shutdownPlugin();

  // Standalone mode applies the theme palette application-wide.
  SkyviewWidget standalone_widget(nullptr, {}, true);
  standalone_widget.setThemeMode(ThemeMode::Dark);
  EXPECT_EQ(QApplication::palette().color(QPalette::Window), dark.color(QPalette::Window));
  standalone_widget.setThemeMode(ThemeMode::Light);
  EXPECT_EQ(QApplication::palette().color(QPalette::Window), light.color(QPalette::Window));
  standalone_widget.shutdownPlugin();
}

TEST_F(SkyviewWidgetsTest, DisplaysAndClearsGpsTime)
{
  SkyviewWidget widget(nullptr);
  widget.resize(960, 560);

  EXPECT_TRUE(widget.timeLabel()->isHidden());

  auto msg = sample_gps_fix();
  msg.time = 1796354853.25;
  widget.applySnapshot(snapshot_from_gps_fix(msg));
  EXPECT_FALSE(widget.timeLabel()->isHidden());
  EXPECT_TRUE(widget.timeLabel()->text().contains(QStringLiteral("GPS Time")));
  EXPECT_TRUE(widget.timeLabel()->text().contains(QStringLiteral("2026-12-04 03:27:33 UTC")));
  EXPECT_TRUE(widget.timeLabel()->toolTip().contains(QStringLiteral("1796354853.250")));

  msg.time = 0.0;
  widget.applySnapshot(snapshot_from_gps_fix(msg));
  EXPECT_TRUE(widget.timeLabel()->isHidden());

  msg.time = 1796354853.0;
  widget.applySnapshot(snapshot_from_gps_fix(msg));
  EXPECT_FALSE(widget.timeLabel()->isHidden());

  widget.clearDisplay();
  EXPECT_TRUE(widget.timeLabel()->isHidden());
  widget.shutdownPlugin();
}

TEST_F(SkyviewWidgetsTest, QssTemplatesResolveAllTokens)
{
  const QFont font = QApplication::font();
  constexpr std::array<bool, 2> modes = {false, true};
  constexpr std::array<std::string_view, 6> levels = {
    "none", "warn", "good", "augmented", "rtk", "idle"
  };
  for (const bool dark : modes) {
    const QPalette pal = skyview_palette(dark);
    const QString qss = rqt_gps_skyview::skyview_stylesheet(pal, font);
    EXPECT_FALSE(qss.isEmpty());
    EXPECT_TRUE(qss.contains(QStringLiteral("QFrame#SkyviewSummaryBar")));
    EXPECT_TRUE(qss.contains(QStringLiteral("QTableWidget")));
    EXPECT_FALSE(qss.contains(QStringLiteral("{{")));
    EXPECT_FALSE(qss.contains(QStringLiteral("}}")));

    for (const std::string_view level : levels) {
      const QString badge = rqt_gps_skyview::status_badge_qss(std::string(level), pal, font);
      EXPECT_FALSE(badge.isEmpty());
      EXPECT_TRUE(badge.contains(QStringLiteral("QLabel")));
      EXPECT_FALSE(badge.contains(QStringLiteral("{{")));
      EXPECT_FALSE(badge.contains(QStringLiteral("}}")));
    }
  }
}

int main(int argc, char ** argv)
{
  if (std::getenv("QT_QPA_PLATFORM") == nullptr) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
  }
  ::testing::InitGoogleTest(&argc, argv);
  QApplication app(argc, argv);
  return RUN_ALL_TESTS();
}
