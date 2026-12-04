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

#ifndef RQT_GPS_SKYVIEW__SKYVIEW_WIDGET_HPP_
#define RQT_GPS_SKYVIEW__SKYVIEW_WIDGET_HPP_

#include <QtCore/QByteArray>
#include <QtCore/QEvent>  // IWYU pragma: keep
#include <QtCore/QObject>
#include <QtCore/QPointer>
#include <QtCore/QString>
#include <QtCore/QTimer>
#include <QtGui/QPalette>
#include <QtGui/QScreen>
#include <QtGui/QShowEvent>  // IWYU pragma: keep
#include <QtGui/QWindow>
#include <QtWidgets/QWidget>

#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>  // IWYU pragma: keep
#include <utility>
#include <vector>

#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#include <rclcpp/rclcpp.hpp>

#if __has_include(<qt_gui_cpp/settings.hpp>)
#include <qt_gui_cpp/settings.hpp>
#else
#include "qt_gui_cpp/settings.h"
#endif

#include <rqt_gps_skyview/skyview_data.hpp>
#include <rqt_gps_skyview/skyview_theme.hpp>

class QComboBox;
class QLabel;
class QPushButton;
class QSettings;
class QSplitter;
class QTableWidget;

namespace rqt_gps_skyview
{

class SkyplotWidget;
class SnrChartWidget;

struct SkyviewSavedState
{
  QString topic;
  QString color_mode;
  QString theme_mode;
  bool show_trails{false};
  QByteArray main_splitter;
  QByteArray right_splitter;
};

std::vector<std::pair<std::string, std::string>> discover_supported_topics(
  const rclcpp::Node::SharedPtr & node);

rclcpp::QoS build_compatible_qos(
  const rclcpp::Node::SharedPtr & node,
  const std::string & topic_name);

class SkyviewWidget : public QWidget
{
  Q_OBJECT

public:
  explicit SkyviewWidget(
    const rclcpp::Node::SharedPtr & node,
    const std::string & initial_topic = {},
    bool standalone = false,
    QWidget * parent = nullptr);

  ~SkyviewWidget() override;

  void setThemeMode(ThemeMode mode);
  void setThemeMode(const QString & mode);
  ThemeMode themeMode() const noexcept {return theme_mode_;}

  void setColorMode(ColorMode mode);
  ColorMode colorMode() const;

  void setShowTrails(bool enabled);
  bool showTrails() const;

  void refreshAppearance();
  void refreshTopics(bool auto_select = false);
  void setTopic(
    const std::string & topic_name,
    const std::optional<std::string> & msg_type_str = std::nullopt);
  void applySnapshot(const SkyviewSnapshot & snapshot);
  void clearDisplay();

  void pollDiscovery();
  void pollUiUpdate();

  SkyviewSavedState captureState() const;
  void restoreState(const SkyviewSavedState & state);

  void saveSettings(
    qt_gui_cpp::Settings & plugin_settings,
    qt_gui_cpp::Settings & instance_settings) const;
  void restoreSettings(
    const qt_gui_cpp::Settings & plugin_settings,
    const qt_gui_cpp::Settings & instance_settings);

  void saveSettings(QSettings & settings) const;
  void restoreSettings(const QSettings & settings);

  void shutdownPlugin();

  // Read-only accessors for inspection and tests.
  const std::optional<SkyviewSnapshot> & displayedSnapshot() const noexcept
  {
    return displayed_snapshot_;
  }
  const std::optional<std::string> & currentTopic() const noexcept {return current_topic_;}
  const std::optional<std::string> & pendingTopic() const noexcept {return pending_topic_;}
  std::optional<int32_t> selectedPrn() const noexcept {return selected_prn_;}
  SkyplotWidget * skyplotWidget() const noexcept {return skyplot_;}
  SnrChartWidget * snrChartWidget() const noexcept {return snr_chart_;}
  QTableWidget * satelliteTable() const noexcept {return sat_table_;}
  QLabel * statusBadge() const noexcept {return status_badge_;}
  QLabel * satCountLabel() const noexcept {return sat_count_label_;}
  QLabel * positionLabel() const noexcept {return position_label_;}
  QLabel * dopLabel() const noexcept {return dop_label_;}
  QLabel * rateLabel() const noexcept {return rate_label_;}
  void selectSatellite(std::optional<int32_t> prn);

protected:
  void showEvent(QShowEvent * event) override;
  bool event(QEvent * event) override;
  void changeEvent(QEvent * event) override;

private:
  void buildUi();
  void connectAppSignals();
  void disconnectAppSignals();
  void connectWindowScreenSignals();
  void attachScreen(QScreen * screen);
  void disconnectScreenSignals();
  void scheduleAppearanceRefresh();

  QPalette activePalette() const;
  void applyBadgeStyle(
    const std::string & level,
    const std::optional<QPalette> & palette = std::nullopt);
  void recolorTableValues(const QPalette & palette);

  static std::string extractTopicName(const std::string & text);
  void destroySubscription();
  void onGpsFixMsg(const gps_msgs::msg::GPSFix::ConstSharedPtr & msg);
  void onGpsStatusMsg(const gps_msgs::msg::GPSStatus::ConstSharedPtr & msg);
  void ingestSnapshot(SkyviewSnapshot snapshot);

  void updateSummary(const SkyviewSnapshot & snapshot);
  void updateRateAndAge(const std::vector<double> & arrivals);
  void updateTable(const SkyviewSnapshot & snapshot);
  void syncTableSelection(std::optional<int32_t> prn);

  void onTopicActivated(int index);
  void onTopicEdited();
  void onColorModeChanged(int index);
  void onThemeModeChanged(int index);
  void onTrailsToggled(bool checked);
  void onPauseToggled(bool checked);
  void onSatelliteSelectedSignal(bool has_selection, int prn);
  void onTableSelectionChanged();

  rclcpp::Node::SharedPtr node_;
  bool standalone_{false};
  ThemeMode theme_mode_{ThemeMode::System};
  std::string current_badge_level_{"idle"};
  bool applying_theme_{true};
  bool appearance_refresh_pending_{false};
  bool app_signals_connected_{false};
  bool shutdown_done_{false};

  QPointer<QWindow> connected_window_handle_;
  QPointer<QScreen> connected_screen_;

  rclcpp::Subscription<gps_msgs::msg::GPSFix>::SharedPtr fix_sub_;
  rclcpp::Subscription<gps_msgs::msg::GPSStatus>::SharedPtr status_sub_;
  std::string initial_topic_;
  std::optional<std::string> current_topic_;
  std::optional<std::string> current_msg_type_;
  std::optional<std::string> pending_topic_;
  std::map<std::string, std::string> discovered_topics_;

  mutable std::mutex mutex_;
  std::optional<SkyviewSnapshot> latest_snapshot_;
  bool snapshot_dirty_{false};
  std::deque<double> arrival_times_;

  std::optional<SkyviewSnapshot> displayed_snapshot_;
  TrailHistory trails_;
  bool paused_{false};
  std::optional<int32_t> selected_prn_;
  bool updating_table_selection_{false};
  bool updating_topic_combo_{false};

  QComboBox * topic_combo_{nullptr};
  QPushButton * refresh_button_{nullptr};
  QComboBox * color_combo_{nullptr};
  QComboBox * theme_combo_{nullptr};
  QPushButton * trails_button_{nullptr};
  QPushButton * pause_button_{nullptr};
  QPushButton * clear_button_{nullptr};

  QLabel * status_badge_{nullptr};
  QLabel * sat_count_label_{nullptr};
  QLabel * position_label_{nullptr};
  QLabel * dop_label_{nullptr};
  QLabel * rate_label_{nullptr};

  QSplitter * main_splitter_{nullptr};
  QSplitter * right_splitter_{nullptr};
  SkyplotWidget * skyplot_{nullptr};
  SnrChartWidget * snr_chart_{nullptr};
  QTableWidget * sat_table_{nullptr};

  QTimer * ui_timer_{nullptr};
  QTimer * discovery_timer_{nullptr};
};

}  // namespace rqt_gps_skyview

#endif  // RQT_GPS_SKYVIEW__SKYVIEW_WIDGET_HPP_
