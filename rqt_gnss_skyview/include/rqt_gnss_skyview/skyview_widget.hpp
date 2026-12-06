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

/// @file skyview_widget.hpp
/// @brief Composite rqt widget coordinating ROS 2 topic discovery/subscription,
///        the polar skyplot, SNR chart, satellite table, and light/dark theming.

#ifndef RQT_GNSS_SKYVIEW__SKYVIEW_WIDGET_HPP_
#define RQT_GNSS_SKYVIEW__SKYVIEW_WIDGET_HPP_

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

#include <gps_msgs/msg/gnss_fix.hpp>
#include <gps_msgs/msg/gnss_status.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <rqt_gnss_skyview/upstream_headers.hpp>  // IWYU pragma: keep
#if RQT_GNSS_SKYVIEW_HAS_QT_GUI_CPP_SETTINGS_HPP
#include <qt_gui_cpp/settings.hpp>
#else
#include "qt_gui_cpp/settings.h"
#endif

#include <rqt_gnss_skyview/skyview_data.hpp>
#include <rqt_gnss_skyview/skyview_theme.hpp>

class QComboBox;
class QLabel;
class QPushButton;
class QSettings;
class QSplitter;
class QTableWidget;

namespace rqt_gnss_skyview
{

class SkyplotWidget;
class SnrChartWidget;

/// Serializable UI configuration persisted across rqt or standalone sessions.
struct SkyviewSavedState
{
  QString topic;              ///< Active or pending ROS 2 topic name.
  QString color_mode;         ///< "snr" or "constellation".
  QString theme_mode;         ///< "system", "light", or "dark".
  bool show_trails{false};    ///< Whether historical sky tracks are enabled.
  QByteArray main_splitter;   ///< Saved QSplitter state for left/right panels.
  QByteArray right_splitter;  ///< Saved QSplitter state for SNR chart / table.
};

/// Scan the ROS 2 graph for GNSSFix, GPSFix, GNSSStatus and GPSStatus topics.
///
/// @param node Active rclcpp Node (returns an empty vector if null).
/// @return Sorted (topic_name, msg_type) pairs: GNSSFix topics, then GPSFix,
///         GNSSStatus and GPSStatus.
std::vector<std::pair<std::string, std::string>> discover_supported_topics(
  const rclcpp::Node::SharedPtr & node);

/// Build a subscriber QoS compatible with existing publishers on @p topic_name.
///
/// Uses BEST_EFFORT reliability (compatible with both RELIABLE and BEST_EFFORT DDS
/// publishers) and selects TRANSIENT_LOCAL durability when all current publishers
/// advertise it so latched messages are delivered immediately.
rclcpp::QoS build_compatible_qos(
  const rclcpp::Node::SharedPtr & node,
  const std::string & topic_name);

/// Composite widget hosting the GPS skyplot, SNR chart, sortable satellite table,
/// fix summary bar, and ROS 2 topic subscription lifecycle.
///
/// Incoming ROS 2 messages may arrive on an executor thread; callbacks copy the
/// parsed SkyviewSnapshot under an internal mutex and the Qt GUI thread drains
/// updates on a periodic timer.
class SkyviewWidget : public QWidget
{
  Q_OBJECT

public:
  /// Construct the composite skyview widget.
  ///
  /// @param node rclcpp Node used for graph discovery and subscriptions (may be null in tests).
  /// @param initial_topic Optional CLI topic; takes precedence over restored settings.
  /// @param standalone When true, applies theme styling to the entire QApplication.
  /// @param parent Optional Qt parent widget.
  explicit SkyviewWidget(
    const rclcpp::Node::SharedPtr & node,
    const std::string & initial_topic = {},
    bool standalone = false,
    QWidget * parent = nullptr);

  ~SkyviewWidget() override;

  /// Switch between System, Light, and Dark themes.
  void setThemeMode(ThemeMode mode);

  /// Switch theme by settings string ("system", "light", or "dark").
  void setThemeMode(const QString & mode);

  /// @return Active theme mode.
  ThemeMode themeMode() const noexcept {return theme_mode_;}

  /// Set the satellite coloring mode across skyplot, SNR chart, and table.
  void setColorMode(ColorMode mode);

  /// @return Active satellite coloring mode.
  ColorMode colorMode() const;

  /// Toggle historical sky-track rendering on the skyplot.
  void setShowTrails(bool enabled);

  /// @return True when sky-track rendering is enabled.
  bool showTrails() const;

  /// Re-apply the active palette, QSS, and font/DPI-scaled layout metrics.
  void refreshAppearance();

  /// Refresh the topic dropdown from the ROS 2 graph.
  ///
  /// @param auto_select If true and no topic is active/pending, subscribe to the first match.
  void refreshTopics(bool auto_select = false);

  /// Subscribe to @p topic_name, or queue it as pending until a publisher appears.
  ///
  /// @param topic_name Topic name (with or without the dropdown's " [Type]" suffix).
  /// @param msg_type_str Optional known ROS 2 message type string to skip graph lookup.
  void setTopic(
    const std::string & topic_name,
    const std::optional<std::string> & msg_type_str = std::nullopt);

  /// Apply a SkyviewSnapshot directly on the GUI thread (also used by unit tests).
  void applySnapshot(const SkyviewSnapshot & snapshot);

  /// Clear displayed satellites, trails, summary fields, and buffered arrival history.
  void clearDisplay();

  /// Poll the ROS 2 graph for pending or auto-selected topics (invoked by discovery timer).
  void pollDiscovery();

  /// Drain any pending snapshot from ROS callbacks and refresh rate/age (invoked by UI timer).
  void pollUiUpdate();

  /// Capture current widget configuration into a backend-independent state struct.
  SkyviewSavedState captureState() const;

  /// Apply a previously captured configuration (preserving any CLI initial_topic).
  void restoreState(const SkyviewSavedState & state);

  /// Save configuration into rqt's qt_gui_cpp::Settings store.
  void saveSettings(
    qt_gui_cpp::Settings & plugin_settings,
    qt_gui_cpp::Settings & instance_settings) const;

  /// Restore configuration from rqt's qt_gui_cpp::Settings store.
  void restoreSettings(
    const qt_gui_cpp::Settings & plugin_settings,
    const qt_gui_cpp::Settings & instance_settings);

  /// Save configuration into a standalone QSettings store.
  void saveSettings(QSettings & settings) const;

  /// Restore configuration from a standalone QSettings store.
  void restoreSettings(const QSettings & settings);

  /// Stop timers, disconnect application/screen signals, and destroy ROS subscriptions.
  /// Safe to call more than once.
  void shutdownPlugin();

  /// @return Most recently rendered snapshot, if any.
  const std::optional<SkyviewSnapshot> & displayedSnapshot() const noexcept
  {
    return displayed_snapshot_;
  }
  /// @return Currently subscribed topic name, if connected.
  const std::optional<std::string> & currentTopic() const noexcept {return current_topic_;}
  /// @return Topic waiting for a matching publisher to appear, if any.
  const std::optional<std::string> & pendingTopic() const noexcept {return pending_topic_;}
  /// @return Currently selected satellite PRN across all panels, if any.
  std::optional<int32_t> selectedPrn() const noexcept {return selected_prn_;}
  SkyplotWidget * skyplotWidget() const noexcept {return skyplot_;}
  SnrChartWidget * snrChartWidget() const noexcept {return snr_chart_;}
  QTableWidget * satelliteTable() const noexcept {return sat_table_;}
  QLabel * statusBadge() const noexcept {return status_badge_;}
  QLabel * satCountLabel() const noexcept {return sat_count_label_;}
  QLabel * positionLabel() const noexcept {return position_label_;}
  QLabel * dopLabel() const noexcept {return dop_label_;}
  QLabel * timeLabel() const noexcept {return time_label_;}
  QLabel * rateLabel() const noexcept {return rate_label_;}

  /// Synchronize satellite selection across skyplot, SNR chart, and satellite table.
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
  void onGnssFixMsg(const gps_msgs::msg::GNSSFix::ConstSharedPtr & msg);
  void onGnssStatusMsg(const gps_msgs::msg::GNSSStatus::ConstSharedPtr & msg);
  void ingestSnapshot(SkyviewSnapshot snapshot);

  void updateSummary(const SkyviewSnapshot & snapshot);
  void updateRateAndAge(const std::vector<double> & arrivals);
  void updateTable(const SkyviewSnapshot & snapshot);
  /// One summary bar chip as stacked rich text: small muted labels above bold monospace values.
  QString summaryGroup(const std::vector<std::pair<QString, QString>> & fields) const;
  /// Fill the satellite count, position, DOP and GPS time labels (empty without a snapshot).
  void updateSummaryFields(const std::optional<SkyviewSnapshot> & snapshot);
  /// Create a new table row's items; prn_occurrence tells repeated PRNs apart.
  void insertTableRowItems(int row, int prn_occurrence);
  /// Update a row's cells in place, touching only those whose value changed.
  void fillTableRow(
    int row, const SatelliteInfo & sat, ColorMode mode,
    const QPalette & palette);
  /// Set the shared row height from a populated row.
  void updateTableRowHeight();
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
  rclcpp::Subscription<gps_msgs::msg::GNSSFix>::SharedPtr gnss_fix_sub_;
  rclcpp::Subscription<gps_msgs::msg::GNSSStatus>::SharedPtr gnss_status_sub_;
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
  /// Row height needs measuring (appearance changed, or no rows yet).
  bool table_row_height_dirty_{true};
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
  QLabel * time_label_{nullptr};
  QLabel * rate_label_{nullptr};

  QSplitter * main_splitter_{nullptr};
  QSplitter * right_splitter_{nullptr};
  SkyplotWidget * skyplot_{nullptr};
  SnrChartWidget * snr_chart_{nullptr};
  QTableWidget * sat_table_{nullptr};

  QTimer * ui_timer_{nullptr};
  QTimer * discovery_timer_{nullptr};
};

}  // namespace rqt_gnss_skyview

#endif  // RQT_GNSS_SKYVIEW__SKYVIEW_WIDGET_HPP_
