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

#include <rqt_gnss_skyview/skyview_widget.hpp>

#include <QtCore/QCoreApplication>
#include <QtCore/QDebug>
#include <QtCore/QEvent>
#include <QtCore/QList>
#include <QtCore/QObject>
#include <QtCore/QSettings>
#include <QtCore/QStringList>
#include <QtCore/QVariant>
#include <QtCore/Qt>
#include <QtCore/QtGlobal>
#include <QtGui/QBrush>
#include <QtGui/QColor>
#include <QtGui/QFont>
#include <QtGui/QFontMetrics>
#include <QtGui/QGuiApplication>
#include <QtGui/QStyleHints>
#include <QtWidgets/QAbstractItemView>
#include <QtWidgets/QApplication>
#include <QtWidgets/QComboBox>
#include <QtWidgets/QFrame>
#include <QtWidgets/QHBoxLayout>  // IWYU pragma: keep
#include <QtWidgets/QHeaderView>
#include <QtWidgets/QLabel>
#include <QtWidgets/QLineEdit>
#include <QtWidgets/QPushButton>
#include <QtWidgets/QSizePolicy>
#include <QtWidgets/QSplitter>
#include <QtWidgets/QStyle>
#include <QtWidgets/QStyleFactory>
#include <QtWidgets/QTableWidget>  // IWYU pragma: keep
#include <QtWidgets/QTableWidgetItem>  // IWYU pragma: keep
#include <QtWidgets/QVBoxLayout>  // IWYU pragma: keep

#include <algorithm>
#include <array>
#include <chrono>  // IWYU pragma: keep
#include <cmath>
#include <cstddef>
#include <exception>
#include <memory>
#include <string_view>

#include <rqt_gnss_skyview/skyplot_widget.hpp>
#include <rqt_gnss_skyview/skyview_data.hpp>
#include <rqt_gnss_skyview/skyview_theme.hpp>
#include <rqt_gnss_skyview/snr_chart_widget.hpp>

namespace rqt_gnss_skyview
{

namespace
{

constexpr std::size_t kMaxArrivalSamples = 20;
constexpr std::size_t kMinRateSamples = 2;
constexpr std::size_t kQosHistoryDepth = 10;

constexpr int kUiTimerIntervalMs = 100;
constexpr int kDiscoveryTimerIntervalMs = 1000;

constexpr int kLayoutMarginPx = 6;
constexpr int kLayoutSpacingPx = 6;
constexpr int kSummaryMarginLeftPx = 6;
constexpr int kSummaryMarginTopPx = 4;
constexpr int kSummaryMarginRightPx = 8;
constexpr int kSummaryMarginBottomPx = 4;
constexpr int kSummarySpacingPx = 8;

constexpr int kInitialTopicComboMinWidthPx = 160;
constexpr int kInitialTableMinSectionSizePx = 36;
constexpr int kMainSplitterLeftStretch = 11;
constexpr int kMainSplitterRightStretch = 10;
constexpr int kConstellationColumnIdx = 1;

constexpr int kMinEmPx = 12;
constexpr int kScaledTopicComboMinWidthPx = 150;
constexpr double kTopicComboEmScale = 10.5;
constexpr int kMinTableSectionSizePx = 30;
constexpr double kTableSectionEmScale = 2.0;
constexpr int kMinTableWidthPx = 320;
constexpr int kTableExtraWidthPx = 88;

constexpr double kStaleMessageAgeSec = 3.0;
constexpr double kMinRateSpanSec = 1e-6;
constexpr int kLatLonPrecision = 6;
constexpr int kAltitudePrecision = 1;
constexpr int kDopPrecision = 2;
constexpr int kGpsTimeTooltipPrecision = 3;
// Summary bar field names are this far from the text color toward the
// window color; the values keep the full text color in monospace bold.
constexpr double kSummaryNameMix = 0.45;
constexpr double kSummaryLabelFontScale = 0.78;
constexpr double kMinSummaryLabelPt = 7.0;
constexpr double kDefaultSummaryLabelPt = 8.0;
constexpr int kSummaryColumnGapPx = 12;
constexpr int kRatePrecision = 1;

constexpr int kPrnCol = 0;
constexpr int kConstellationCol = 1;
constexpr int kSignalCol = 2;
constexpr int kUsedCol = 3;
constexpr int kElevationCol = 4;
constexpr int kAzimuthCol = 5;
constexpr int kSnrCol = 6;

constexpr std::array<std::string_view, 7> kTableHeaders = {
  "PRN", "GNSS", "Signal", "Used", "El (\u00b0)", "Az (\u00b0)", "SNR"
};

constexpr std::array<std::string_view, 7> kTableHeaderTooltips = {
  "Satellite PRN identifier",
  "GNSS constellation",
  "Signal tracked (only for topics that report each signal: GNSSFix)",
  "Whether satellite is used in navigation fix",
  "Elevation angle (degrees)",
  "Azimuth angle clockwise from North (degrees)",
  "Signal-to-Noise Ratio (dB-Hz)"
};

// QTableWidgetItem subclass that sorts by an explicit numeric or string key
// rather than display text (avoids Qt 6's removed QVariant::operator< and
// keeps "--" missing values ordered consistently below valid measurements).
class SortableTableItem : public QTableWidgetItem
{
public:
  SortableTableItem(const QString & text, int sort_key)
  : QTableWidgetItem(text),
    is_numeric_(true),
    numeric_key_(sort_key)
  {
    setData(Qt::UserRole, sort_key);
  }

  SortableTableItem(const QString & text, const QString & sort_key)
  : QTableWidgetItem(text),
    is_numeric_(false),
    text_key_(sort_key)
  {
    setData(Qt::UserRole, sort_key);
  }

  bool operator<(const QTableWidgetItem & other) const override
  {
    const auto * other_sortable = dynamic_cast<const SortableTableItem *>(&other);
    if (other_sortable != nullptr) {
      if (is_numeric_ && other_sortable->is_numeric_) {
        return numeric_key_ < other_sortable->numeric_key_;
      }
      if (!is_numeric_ && !other_sortable->is_numeric_) {
        return text_key_ < other_sortable->text_key_;
      }
    }
    return QTableWidgetItem::operator<(other);
  }

  // Each change to an item notifies the view, so these leave an unchanged
  // item untouched.
  void setValue(const QString & text, int sort_key)
  {
    if (is_numeric_ && numeric_key_ == sort_key && this->text() == text) {
      return;
    }
    is_numeric_ = true;
    numeric_key_ = sort_key;
    text_key_.clear();
    setData(Qt::UserRole, sort_key);
    setText(text);
  }

  void setValue(const QString & text, const QString & sort_key)
  {
    if (!is_numeric_ && text_key_ == sort_key && this->text() == text) {
      return;
    }
    is_numeric_ = false;
    numeric_key_ = 0;
    text_key_ = sort_key;
    setData(Qt::UserRole, sort_key);
    setText(text);
  }

private:
  bool is_numeric_{false};
  int numeric_key_{0};
  QString text_key_;
};

// Which occurrence of its PRN a table row holds. A GNSSFix topic lists a PRN
// once per signal, so rows are matched to entries by
// (PRN, occurrence).
constexpr int kPrnOccurrenceRole = Qt::UserRole + 1;

// Switches a header's ResizeToContents sections to Interactive (keeping their
// current widths) for the object's lifetime. While a ResizeToContents column
// is live, every cell change makes the header re-measure the column's rows;
// with ~70 satellites that cost ~0.7 ms per cell and froze the GUI for
// ~300 ms per update. Restoring the mode measures each column once.
class ResizeToContentsPause
{
public:
  explicit ResizeToContentsPause(QHeaderView * header)
  : header_(header)
  {
    for (int col = 0; col < header_->count(); ++col) {
      if (header_->sectionResizeMode(col) == QHeaderView::ResizeToContents) {
        paused_.push_back(col);
        header_->setSectionResizeMode(col, QHeaderView::Interactive);
      }
    }
  }

  ~ResizeToContentsPause()
  {
    for (const int col : paused_) {
      header_->setSectionResizeMode(col, QHeaderView::ResizeToContents);
    }
  }

  ResizeToContentsPause(const ResizeToContentsPause &) = delete;
  ResizeToContentsPause & operator=(const ResizeToContentsPause &) = delete;

private:
  QHeaderView * header_;
  std::vector<int> paused_;
};

std::string trim_copy(const std::string & input)
{
  const auto first = input.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return {};
  }
  const auto last = input.find_last_not_of(" \t\r\n");
  return input.substr(first, last - first + 1);
}

// Hidden by the ROS 2 naming conventions: a '/'-separated token starts with
// '_'. Buffer-aware rmw implementations add such a "<topic>/_buf_cpu" channel
// beside a topic whose message has a uint8[] field; "ros2 topic list" hides
// them the same way.
bool is_hidden_topic(const std::string & name)
{
  return name.rfind('_', 0) == 0 || name.find("/_") != std::string::npos;
}

bool ends_with(const std::string & str, const std::string & suffix)
{
  return str.size() >= suffix.size() &&
         str.compare(str.size() - suffix.size(), suffix.size(), suffix) == 0;
}

bool variant_to_bool(const QVariant & val, bool default_value)
{
  if (!val.isValid() || val.isNull()) {
    return default_value;
  }
  const QString text = val.toString().trimmed().toLower();
  if (text == QLatin1String("true") || text == QLatin1String("1")) {
    return true;
  }
  if (text == QLatin1String("false") || text == QLatin1String("0")) {
    return false;
  }
  return val.toBool();
}

}  // namespace

std::vector<std::pair<std::string, std::string>> discover_supported_topics(
  const rclcpp::Node::SharedPtr & node)
{
  std::vector<std::pair<std::string, std::string>> found;
  if (!node) {
    return found;
  }

  const auto topics_and_types = node->get_topic_names_and_types();
  for (const auto & entry : topics_and_types) {
    if (is_hidden_topic(entry.first)) {
      continue;
    }
    for (const auto & msg_type : entry.second) {
      if (is_supported_msg_type(msg_type)) {
        found.emplace_back(entry.first, msg_type);
        break;
      }
    }
  }

  // Sort GNSSFix topics ahead of GPSFix (GNSSFix tells signals apart),
  // breaking ties alphabetically by topic name.
  const auto rank = [](const std::string & msg_type) {
      return ends_with(msg_type, "GNSSFix") ? 0 : 1;
    };
  std::sort(
    found.begin(), found.end(),
    [&rank](const std::pair<std::string, std::string> & a,
    const std::pair<std::string, std::string> & b) {
      const int rank_a = rank(a.second);
      const int rank_b = rank(b.second);
      if (rank_a != rank_b) {
        return rank_a < rank_b;
      }
      return a.first < b.first;
    });

  return found;
}

rclcpp::QoS build_compatible_qos(
  const rclcpp::Node::SharedPtr & node,
  const std::string & topic_name)
{
  rclcpp::DurabilityPolicy durability = rclcpp::DurabilityPolicy::Volatile;
  if (node) {
    try {
      const auto pub_infos = node->get_publishers_info_by_topic(topic_name);
      if (!pub_infos.empty()) {
        const bool all_transient_local = std::all_of(
          pub_infos.begin(), pub_infos.end(),
          [](const rclcpp::TopicEndpointInfo & info) {
            return info.qos_profile().durability() == rclcpp::DurabilityPolicy::TransientLocal;
          });
        if (all_transient_local) {
          durability = rclcpp::DurabilityPolicy::TransientLocal;
        }
      }
    } catch (const std::exception &) {
      durability = rclcpp::DurabilityPolicy::Volatile;
    }
  }

  rclcpp::QoS qos{rclcpp::KeepLast(kQosHistoryDepth)};
  qos.reliability(rclcpp::ReliabilityPolicy::BestEffort);
  qos.durability(durability);
  return qos;
}

SkyviewWidget::SkyviewWidget(
  const rclcpp::Node::SharedPtr & node,
  const std::string & initial_topic,
  bool standalone,
  QWidget * parent)
: QWidget(parent),
  node_(node),
  standalone_(standalone),
  initial_topic_(initial_topic),
  trails_(kDefaultMaxTrailPoints)
{
  setObjectName(QStringLiteral("GnssSkyviewWidget"));
  setWindowTitle(QStringLiteral("GNSS Skyview"));
  applying_theme_ = false;

  if (!initial_topic_.empty()) {
    pending_topic_ = initial_topic_;
  }

  capture_desktop_palette();
  if (standalone_) {
    if (auto * app = qobject_cast<QApplication *>(QApplication::instance())) {
      if (QStyle * fusion = QStyleFactory::create(QStringLiteral("Fusion"))) {
        app->setStyle(fusion);
      }
    }
  }

  buildUi();
  connectAppSignals();
  refreshAppearance();

  ui_timer_ = new QTimer(this);
  ui_timer_->setInterval(kUiTimerIntervalMs);
  connect(ui_timer_, &QTimer::timeout, this, &SkyviewWidget::pollUiUpdate);
  ui_timer_->start();

  discovery_timer_ = new QTimer(this);
  discovery_timer_->setInterval(kDiscoveryTimerIntervalMs);
  connect(discovery_timer_, &QTimer::timeout, this, &SkyviewWidget::pollDiscovery);
  discovery_timer_->start();

  refreshTopics(initial_topic_.empty());
  if (!initial_topic_.empty()) {
    setTopic(initial_topic_);
  }
}

SkyviewWidget::~SkyviewWidget()
{
  shutdownPlugin();
}

void SkyviewWidget::buildUi()
{
  auto * root_layout = new QVBoxLayout(this);
  root_layout->setContentsMargins(
    kLayoutMarginPx, kLayoutMarginPx, kLayoutMarginPx, kLayoutMarginPx);
  root_layout->setSpacing(kLayoutSpacingPx);

  auto * toolbar = new QHBoxLayout();
  toolbar->setSpacing(kLayoutSpacingPx);

  toolbar->addWidget(new QLabel(QStringLiteral("Topic:"), this));

  topic_combo_ = new QComboBox(this);
  topic_combo_->setEditable(true);
  topic_combo_->setInsertPolicy(QComboBox::NoInsert);
  topic_combo_->setMinimumWidth(kInitialTopicComboMinWidthPx);
  topic_combo_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Minimum);
  topic_combo_->setToolTip(
    QStringLiteral("Select or enter a GNSSFix or GPSFix topic"));
  connect(
    topic_combo_, QOverload<int>::of(&QComboBox::activated),
    this, &SkyviewWidget::onTopicActivated);
  if (topic_combo_->lineEdit() != nullptr) {
    connect(
      topic_combo_->lineEdit(), &QLineEdit::editingFinished,
      this, &SkyviewWidget::onTopicEdited);
  }
  toolbar->addWidget(topic_combo_, 1);

  refresh_button_ = new QPushButton(QStringLiteral("Refresh"), this);
  refresh_button_->setToolTip(
    QStringLiteral("Refresh available GNSSFix and GPSFix topics"));
  connect(refresh_button_, &QPushButton::clicked, this, [this]() {refreshTopics(false);});
  toolbar->addWidget(refresh_button_);

  toolbar->addWidget(new QLabel(QStringLiteral("Color:"), this));

  color_combo_ = new QComboBox(this);
  color_combo_->addItem(QStringLiteral("SNR"), QStringLiteral("snr"));
  color_combo_->addItem(QStringLiteral("Constellation"), QStringLiteral("constellation"));
  color_combo_->setToolTip(
    QStringLiteral("Color satellites by signal strength or inferred constellation"));
  connect(
    color_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
    this, &SkyviewWidget::onColorModeChanged);
  toolbar->addWidget(color_combo_);

  toolbar->addWidget(new QLabel(QStringLiteral("Theme:"), this));

  theme_combo_ = new QComboBox(this);
  theme_combo_->addItem(QStringLiteral("System"), QStringLiteral("system"));
  theme_combo_->addItem(QStringLiteral("Light"), QStringLiteral("light"));
  theme_combo_->addItem(QStringLiteral("Dark"), QStringLiteral("dark"));
  theme_combo_->setToolTip(
    QStringLiteral("Select theme: System, Light, or Dark"));
  connect(
    theme_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
    this, &SkyviewWidget::onThemeModeChanged);
  toolbar->addWidget(theme_combo_);

  trails_button_ = new QPushButton(QStringLiteral("Trails"), this);
  trails_button_->setCheckable(true);
  trails_button_->setToolTip(QStringLiteral("Show historical satellite sky tracks"));
  connect(trails_button_, &QPushButton::toggled, this, &SkyviewWidget::onTrailsToggled);
  toolbar->addWidget(trails_button_);

  pause_button_ = new QPushButton(QStringLiteral("Pause"), this);
  pause_button_->setCheckable(true);
  pause_button_->setToolTip(
    QStringLiteral("Freeze the current display while keeping subscription open"));
  connect(pause_button_, &QPushButton::toggled, this, &SkyviewWidget::onPauseToggled);
  toolbar->addWidget(pause_button_);

  clear_button_ = new QPushButton(QStringLiteral("Clear"), this);
  clear_button_->setToolTip(QStringLiteral("Clear displayed satellites and recorded trails"));
  connect(clear_button_, &QPushButton::clicked, this, &SkyviewWidget::clearDisplay);
  toolbar->addWidget(clear_button_);

  root_layout->addLayout(toolbar);

  auto * summary_frame = new QFrame(this);
  summary_frame->setObjectName(QStringLiteral("SkyviewSummaryBar"));
  auto * summary_layout = new QHBoxLayout(summary_frame);
  summary_layout->setContentsMargins(
    kSummaryMarginLeftPx, kSummaryMarginTopPx, kSummaryMarginRightPx, kSummaryMarginBottomPx);
  summary_layout->setSpacing(kSummarySpacingPx);

  status_badge_ = new QLabel(QStringLiteral("No Data"), summary_frame);
  status_badge_->setAlignment(Qt::AlignCenter);
  summary_layout->addWidget(status_badge_);

  // Filled by updateSummaryFields(), as stacked rich-text cards: see summaryGroup().
  auto make_summary_chip = [summary_frame](bool visible) {
      auto * label = new QLabel(QString(), summary_frame);
      label->setTextFormat(Qt::RichText);
      label->setProperty("summaryChip", true);
      label->setVisible(visible);
      return label;
    };

  sat_count_label_ = make_summary_chip(true);
  summary_layout->addWidget(sat_count_label_);

  position_label_ = make_summary_chip(false);
  summary_layout->addWidget(position_label_);

  dop_label_ = make_summary_chip(false);
  summary_layout->addWidget(dop_label_);

  time_label_ = make_summary_chip(false);
  summary_layout->addWidget(time_label_);

  summary_layout->addStretch(1);

  rate_label_ = new QLabel(QString(), summary_frame);
  summary_layout->addWidget(rate_label_);

  root_layout->addWidget(summary_frame);

  main_splitter_ = new QSplitter(Qt::Horizontal, this);

  skyplot_ = new SkyplotWidget(main_splitter_);
  connect(
    skyplot_, &SkyplotWidget::satelliteSelected,
    this, &SkyviewWidget::onSatelliteSelectedSignal);
  main_splitter_->addWidget(skyplot_);

  right_splitter_ = new QSplitter(Qt::Vertical, main_splitter_);

  snr_chart_ = new SnrChartWidget(right_splitter_);
  connect(
    snr_chart_, &SnrChartWidget::satelliteSelected,
    this, &SkyviewWidget::onSatelliteSelectedSignal);
  right_splitter_->addWidget(snr_chart_);

  sat_table_ = new QTableWidget(0, static_cast<int>(kTableHeaders.size()), right_splitter_);
  QStringList headers;
  for (const std::string_view label : kTableHeaders) {
    headers.append(QString::fromUtf8(label.data(), static_cast<int>(label.size())));
  }
  sat_table_->setHorizontalHeaderLabels(headers);
  for (std::size_t col = 0; col < kTableHeaderTooltips.size(); ++col) {
    if (QTableWidgetItem * header_item = sat_table_->horizontalHeaderItem(static_cast<int>(col))) {
      const std::string_view tip = kTableHeaderTooltips[col];
      header_item->setToolTip(QString::fromUtf8(tip.data(), static_cast<int>(tip.size())));
    }
  }
  sat_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  sat_table_->setSelectionMode(QAbstractItemView::SingleSelection);
  sat_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  sat_table_->setAlternatingRowColors(true);
  sat_table_->setSortingEnabled(true);
  sat_table_->sortItems(0, Qt::AscendingOrder);
  sat_table_->verticalHeader()->setVisible(false);
  // Every row holds the same font, so rows share one height, measured in
  // updateTableRowHeight() rather than per row on every update.
  sat_table_->verticalHeader()->setSectionResizeMode(QHeaderView::Fixed);

  QHeaderView * header = sat_table_->horizontalHeader();
  header->setMinimumSectionSize(kInitialTableMinSectionSizePx);
  header->setStretchLastSection(false);
  for (std::size_t col = 0; col < kTableHeaders.size(); ++col) {
    const QHeaderView::ResizeMode mode =
      (col == kConstellationColumnIdx) ? QHeaderView::Stretch : QHeaderView::ResizeToContents;
    header->setSectionResizeMode(static_cast<int>(col), mode);
  }
  // Shown only for a topic that says which signal each entry is.
  sat_table_->setColumnHidden(kSignalCol, true);
  connect(
    sat_table_, &QTableWidget::itemSelectionChanged,
    this, &SkyviewWidget::onTableSelectionChanged);
  right_splitter_->addWidget(sat_table_);

  right_splitter_->setStretchFactor(0, 1);
  right_splitter_->setStretchFactor(1, 1);

  main_splitter_->addWidget(right_splitter_);
  main_splitter_->setStretchFactor(0, kMainSplitterLeftStretch);
  main_splitter_->setStretchFactor(1, kMainSplitterRightStretch);

  root_layout->addWidget(main_splitter_, 1);
}

void SkyviewWidget::connectAppSignals()
{
  if (app_signals_connected_) {
    return;
  }
  auto * app = qobject_cast<QGuiApplication *>(QGuiApplication::instance());
  if (app == nullptr) {
    return;
  }
  app_signals_connected_ = true;

#if defined(QT_VERSION) && QT_VERSION >= 0x060500
  if (QStyleHints * hints = QGuiApplication::styleHints()) {
    connect(
      hints, &QStyleHints::colorSchemeChanged, this,
      [this](Qt::ColorScheme) {
        if (theme_mode_ == ThemeMode::System) {
          scheduleAppearanceRefresh();
        }
      });
  }
#endif

  connect(
    app, &QGuiApplication::screenAdded, this,
    [this](QScreen *) {scheduleAppearanceRefresh();});
  connect(
    app, &QGuiApplication::screenRemoved, this,
    [this](QScreen *) {scheduleAppearanceRefresh();});
}

void SkyviewWidget::disconnectAppSignals()
{
  if (!app_signals_connected_) {
    return;
  }
  app_signals_connected_ = false;

#if defined(QT_VERSION) && QT_VERSION >= 0x060500
  if (QStyleHints * hints = QGuiApplication::styleHints()) {
    disconnect(hints, nullptr, this, nullptr);
  }
#endif

  if (auto * app = qobject_cast<QGuiApplication *>(QGuiApplication::instance())) {
    disconnect(app, nullptr, this, nullptr);
  }
  disconnectScreenSignals();
}

void SkyviewWidget::connectWindowScreenSignals()
{
  QWidget * top = window();
  QWindow * handle = (top != nullptr) ? top->windowHandle() : nullptr;
  if (handle == nullptr) {
    return;
  }

  if (handle != connected_window_handle_) {
    disconnectScreenSignals();
    connected_window_handle_ = handle;
    connect(
      handle, &QWindow::screenChanged, this,
      [this](QScreen * screen) {
        attachScreen(screen);
        scheduleAppearanceRefresh();
      });
  }
  attachScreen(handle->screen());
}

void SkyviewWidget::attachScreen(QScreen * screen)
{
  if (screen == connected_screen_) {
    return;
  }
  if (connected_screen_ != nullptr) {
    disconnect(connected_screen_, nullptr, this, nullptr);
  }
  connected_screen_ = screen;
  if (connected_screen_ != nullptr) {
    connect(
      connected_screen_, &QScreen::logicalDotsPerInchChanged, this,
      [this](qreal) {scheduleAppearanceRefresh();});
    connect(
      connected_screen_, &QScreen::physicalDotsPerInchChanged, this,
      [this](qreal) {scheduleAppearanceRefresh();});
  }
}

void SkyviewWidget::disconnectScreenSignals()
{
  attachScreen(nullptr);
  if (connected_window_handle_ != nullptr) {
    disconnect(connected_window_handle_, nullptr, this, nullptr);
    connected_window_handle_.clear();
  }
}

void SkyviewWidget::showEvent(QShowEvent * event)
{
  QWidget::showEvent(event);
  connectWindowScreenSignals();
}

bool SkyviewWidget::event(QEvent * event)
{
  if (!applying_theme_) {
    const QEvent::Type ev_type = event->type();
    bool trigger =
      (ev_type == QEvent::ScreenChangeInternal) ||
      (ev_type == QEvent::ApplicationFontChange);
#if defined(QT_VERSION) && QT_VERSION >= 0x060600
    if (ev_type == QEvent::DevicePixelRatioChange) {
      trigger = true;
    }
#endif
    if (trigger) {
      scheduleAppearanceRefresh();
    }
  }
  return QWidget::event(event);
}

void SkyviewWidget::changeEvent(QEvent * event)
{
  QWidget::changeEvent(event);
  // Guard against re-entrant palette/style change events triggered while we
  // update QApplication or widget stylesheets below.
  if (applying_theme_) {
    return;
  }
  switch (event->type()) {
    case QEvent::PaletteChange:
    case QEvent::ApplicationPaletteChange:
    case QEvent::StyleChange:
    case QEvent::FontChange:
    case QEvent::ApplicationFontChange:
      scheduleAppearanceRefresh();
      break;
    default:
      break;
  }
}

void SkyviewWidget::scheduleAppearanceRefresh()
{
  if (appearance_refresh_pending_) {
    return;
  }
  appearance_refresh_pending_ = true;
  QTimer::singleShot(
    0, this, [this]() {
      appearance_refresh_pending_ = false;
      refreshAppearance();
    });
}

void SkyviewWidget::setThemeMode(ThemeMode mode)
{
  theme_mode_ = mode;
  const QString mode_str = theme_mode_to_string(mode);
  const int idx = theme_combo_->findData(mode_str);
  if (idx >= 0 && theme_combo_->currentIndex() != idx) {
    const bool prev = theme_combo_->blockSignals(true);
    theme_combo_->setCurrentIndex(idx);
    theme_combo_->blockSignals(prev);
  }
  refreshAppearance();
}

void SkyviewWidget::setThemeMode(const QString & mode)
{
  setThemeMode(theme_mode_from_string(mode));
}

void SkyviewWidget::setColorMode(ColorMode mode)
{
  const QString mode_str = QString::fromStdString(color_mode_to_string(mode));
  const int idx = color_combo_->findData(mode_str);
  if (idx >= 0) {
    color_combo_->setCurrentIndex(idx);
  }
}

ColorMode SkyviewWidget::colorMode() const
{
  return color_mode_from_string(color_combo_->currentData().toString().toStdString());
}

void SkyviewWidget::setShowTrails(bool enabled)
{
  trails_button_->setChecked(enabled);
}

bool SkyviewWidget::showTrails() const
{
  return trails_button_->isChecked();
}

QPalette SkyviewWidget::activePalette() const
{
  if (theme_mode_ == ThemeMode::Dark) {
    return skyview_palette(true);
  }
  if (theme_mode_ == ThemeMode::Light) {
    return skyview_palette(false);
  }
  if (standalone_) {
    return skyview_palette(system_prefers_dark());
  }
  if (QApplication::instance() != nullptr) {
    return QApplication::palette();
  }
  return palette();
}

void SkyviewWidget::refreshAppearance()
{
  // Guard against re-entrant palette/style change events triggered while we
  // update QApplication or widget stylesheets below.
  if (applying_theme_) {
    return;
  }
  applying_theme_ = true;

  auto * app = qobject_cast<QApplication *>(QApplication::instance());
  const QFont current_font = font();
  const QPalette active_pal = activePalette();

  if (standalone_ && app != nullptr) {
    app->setPalette(active_pal);
    app->setStyleSheet(skyview_stylesheet(active_pal, current_font));
    setStyleSheet(QString());
    setPalette(QPalette());
    skyplot_->setThemePalette(std::nullopt);
    snr_chart_->setThemePalette(std::nullopt);
    sat_table_->setPalette(QPalette());
  } else if (theme_mode_ != ThemeMode::System) {
    setAutoFillBackground(true);
    setStyleSheet(skyview_stylesheet(active_pal, current_font));
    setPalette(active_pal);
    skyplot_->setThemePalette(active_pal);
    snr_chart_->setThemePalette(active_pal);
    sat_table_->setPalette(active_pal);
  } else {
    setAutoFillBackground(true);
    setStyleSheet(skyview_stylesheet(active_pal, current_font));
    setPalette(QPalette());
    skyplot_->setThemePalette(active_pal);
    snr_chart_->setThemePalette(active_pal);
    sat_table_->setPalette(QPalette());
  }

  skyplot_->setFont(current_font);
  snr_chart_->setFont(current_font);
  applyBadgeStyle(current_badge_level_, active_pal);

  const QFontMetrics metrics(current_font);
  const int em = std::max(kMinEmPx, metrics.height());
  topic_combo_->setMinimumWidth(
    std::max(kScaledTopicComboMinWidthPx, static_cast<int>(std::lround(em * kTopicComboEmScale))));
  sat_table_->horizontalHeader()->setMinimumSectionSize(
    std::max(kMinTableSectionSizePx, static_cast<int>(std::lround(em * kTableSectionEmScale))));
  sat_table_->setMinimumWidth(
    std::max(
      kMinTableWidthPx,
      metrics.horizontalAdvance(QStringLiteral("PRN  GLONASS  Used  El (0)  Az (0)  SNR")) +
      kTableExtraWidthPx));
  table_row_height_dirty_ = true;
  updateTableRowHeight();

  if (displayed_snapshot_.has_value()) {
    recolorTableValues(active_pal);
  }
  // The summary fields carry their name color in their text.
  updateSummaryFields(displayed_snapshot_);

  skyplot_->refreshAppearance();
  snr_chart_->refreshAppearance();
  updateGeometry();
  update();

  applying_theme_ = false;
}

void SkyviewWidget::applyBadgeStyle(
  const std::string & level,
  const std::optional<QPalette> & palette)
{
  current_badge_level_ = level;
  const QPalette active_pal = palette.has_value() ? *palette : activePalette();
  status_badge_->setStyleSheet(status_badge_qss(level, active_pal, font()));
}

void SkyviewWidget::recolorTableValues(const QPalette & palette)
{
  if (!displayed_snapshot_.has_value()) {
    return;
  }
  const ColorMode mode = colorMode();
  // Keyed as updateTable() keys rows, so each signal keeps its own color.
  std::map<std::pair<int32_t, int>, const SatelliteInfo *> sat_by_key;
  std::map<int32_t, int> occurrences;
  for (const auto & sat : displayed_snapshot_->satellites) {
    sat_by_key[std::make_pair(sat.prn, occurrences[sat.prn]++)] = &sat;
  }

  for (int row = 0; row < sat_table_->rowCount(); ++row) {
    QTableWidgetItem * prn_item = sat_table_->item(row, kPrnCol);
    QTableWidgetItem * snr_item = sat_table_->item(row, kSnrCol);
    if (prn_item == nullptr || snr_item == nullptr) {
      continue;
    }
    const auto it = sat_by_key.find(
      std::make_pair(
        prn_item->data(Qt::UserRole).toInt(), prn_item->data(kPrnOccurrenceRole).toInt()));
    if (it != sat_by_key.end()) {
      const RgbColor rgb = satellite_rgb(*it->second, mode);
      snr_item->setForeground(QBrush(table_snr_color(rgb, palette)));
    }
  }
}

std::string SkyviewWidget::extractTopicName(const std::string & text)
{
  std::string cleaned = trim_copy(text);
  if (cleaned.empty()) {
    return {};
  }
  const auto bracket = cleaned.rfind(" [");
  if (bracket != std::string::npos && cleaned.back() == ']') {
    cleaned = trim_copy(cleaned.substr(0, bracket));
  }
  return cleaned;
}

void SkyviewWidget::refreshTopics(bool auto_select)
{
  if (!node_) {
    return;
  }
  const auto topics = discover_supported_topics(node_);
  discovered_topics_.clear();
  for (const auto & entry : topics) {
    discovered_topics_[entry.first] = entry.second;
  }

  const std::string active_topic =
    current_topic_.has_value() ? *current_topic_ :
    (pending_topic_.has_value() ? *pending_topic_ : std::string{});

  updating_topic_combo_ = true;
  topic_combo_->clear();
  for (const auto & entry : topics) {
    const auto slash = entry.second.rfind('/');
    const std::string short_type =
      (slash == std::string::npos) ? entry.second : entry.second.substr(slash + 1);
    const QString label = QStringLiteral("%1 [%2]")
      .arg(QString::fromStdString(entry.first), QString::fromStdString(short_type));
    topic_combo_->addItem(label, QString::fromStdString(entry.first));
  }

  if (!active_topic.empty()) {
    const int idx = topic_combo_->findData(QString::fromStdString(active_topic));
    if (idx >= 0) {
      topic_combo_->setCurrentIndex(idx);
    } else {
      topic_combo_->setEditText(QString::fromStdString(active_topic));
    }
  } else if (auto_select && !topics.empty()) {
    topic_combo_->setCurrentIndex(0);
  } else {
    topic_combo_->setCurrentIndex(-1);
    topic_combo_->setEditText(QString());
  }
  updating_topic_combo_ = false;

  if (auto_select && active_topic.empty() && !topics.empty()) {
    setTopic(topics[0].first, topics[0].second);
  }
}

void SkyviewWidget::setTopic(
  const std::string & topic_name,
  const std::optional<std::string> & msg_type_str)
{
  const std::string cleaned = extractTopicName(topic_name);
  if (cleaned.empty()) {
    destroySubscription();
    current_topic_.reset();
    current_msg_type_.reset();
    pending_topic_.reset();
    skyplot_->setStatusMessage(
      QStringLiteral("Select a GNSSFix or GPSFix topic"));
    return;
  }

  std::optional<std::string> resolved_type = msg_type_str;
  if (!resolved_type.has_value()) {
    auto it = discovered_topics_.find(cleaned);
    if (it != discovered_topics_.end()) {
      resolved_type = it->second;
    } else if (node_) {
      discovered_topics_.clear();
      for (const auto & entry : discover_supported_topics(node_)) {
        discovered_topics_[entry.first] = entry.second;
      }
      it = discovered_topics_.find(cleaned);
      if (it != discovered_topics_.end()) {
        resolved_type = it->second;
      }
    }
  }

  if (current_topic_.has_value() && *current_topic_ == cleaned &&
    current_msg_type_ == resolved_type)
  {
    return;
  }

  destroySubscription();
  clearDisplay();

  if (!resolved_type.has_value() || !is_supported_msg_type(*resolved_type) || !node_) {
    current_topic_.reset();
    current_msg_type_.reset();
    pending_topic_ = cleaned;
    // Keep waiting, in case a fix is published there later, but say why when
    // the topic is already something the skyview can't show.
    const QString unsupported = unsupportedTopicMessage(cleaned);
    skyplot_->setStatusMessage(
      unsupported.isEmpty() ?
      QStringLiteral("Waiting for a GNSSFix or GPSFix publisher on %1...")
      .arg(QString::fromStdString(cleaned)) :
      unsupported);
    updating_topic_combo_ = true;
    topic_combo_->setEditText(QString::fromStdString(cleaned));
    updating_topic_combo_ = false;
    return;
  }

  const rclcpp::QoS qos = build_compatible_qos(node_, cleaned);
  if (ends_with(*resolved_type, "GPSFix")) {
    fix_sub_ = node_->create_subscription<gps_msgs::msg::GPSFix>(
      cleaned, qos,
      [this](const gps_msgs::msg::GPSFix::ConstSharedPtr msg) {
        onGpsFixMsg(msg);
      });
  } else if (ends_with(*resolved_type, "GNSSFix")) {
    gnss_fix_sub_ = node_->create_subscription<gps_msgs::msg::GNSSFix>(
      cleaned, qos,
      [this](const gps_msgs::msg::GNSSFix::ConstSharedPtr msg) {
        onGnssFixMsg(msg);
      });
  }

  current_topic_ = cleaned;
  current_msg_type_ = resolved_type;
  pending_topic_.reset();
  skyplot_->setStatusMessage(
    QStringLiteral("Waiting for messages on %1...").arg(QString::fromStdString(cleaned)));

  updating_topic_combo_ = true;
  const int idx = topic_combo_->findData(QString::fromStdString(cleaned));
  if (idx >= 0) {
    topic_combo_->setCurrentIndex(idx);
  } else {
    topic_combo_->setEditText(QString::fromStdString(cleaned));
  }
  updating_topic_combo_ = false;
}

void SkyviewWidget::destroySubscription()
{
  fix_sub_.reset();
  gnss_fix_sub_.reset();
}

void SkyviewWidget::onGpsFixMsg(const gps_msgs::msg::GPSFix::ConstSharedPtr & msg)
{
  if (!msg) {
    return;
  }
  ingestSnapshot(snapshot_from_gps_fix(*msg));
}

void SkyviewWidget::onGnssFixMsg(const gps_msgs::msg::GNSSFix::ConstSharedPtr & msg)
{
  if (!msg) {
    return;
  }
  ingestSnapshot(snapshot_from_gnss_fix(*msg));
}

void SkyviewWidget::ingestSnapshot(SkyviewSnapshot snapshot)
{
  // Snapshot ingestion may be called from an rclcpp executor thread; hand off
  // to the Qt GUI thread via mutex-protected staging drained by ui_timer_.
  std::lock_guard<std::mutex> lock(mutex_);
  const double received = snapshot.received_monotonic;
  latest_snapshot_ = std::move(snapshot);
  snapshot_dirty_ = true;
  if (arrival_times_.size() >= kMaxArrivalSamples) {
    arrival_times_.pop_front();
  }
  arrival_times_.push_back(received);
}

void SkyviewWidget::applySnapshot(const SkyviewSnapshot & snapshot)
{
  trails_.record(snapshot);
  displayed_snapshot_ = snapshot;
  skyplot_->setSnapshot(displayed_snapshot_, trails_.trails());
  snr_chart_->setSnapshot(displayed_snapshot_);
  updateSummary(snapshot);
  updateTable(snapshot);
}

void SkyviewWidget::pollUiUpdate()
{
  std::optional<SkyviewSnapshot> snapshot;
  std::vector<double> arrivals;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (snapshot_dirty_ && !paused_) {
      snapshot = latest_snapshot_;
      snapshot_dirty_ = false;
    }
    arrivals.assign(arrival_times_.begin(), arrival_times_.end());
  }

  if (snapshot.has_value()) {
    applySnapshot(*snapshot);
  }

  updateRateAndAge(arrivals);
}

QString SkyviewWidget::unsupportedTopicMessage(const std::string & topic) const
{
  if (!node_) {
    return {};
  }
  std::vector<std::string> types;
  for (const auto & entry : node_->get_topic_names_and_types()) {
    if (entry.first == topic) {
      types = entry.second;
      break;
    }
  }
  if (types.empty()) {
    return {};
  }
  const std::string & msg_type = types.front();
  const auto slash = msg_type.rfind('/');
  const QString short_type = QString::fromStdString(
    slash == std::string::npos ? msg_type : msg_type.substr(slash + 1));

  // Suggest the first fix topic there is, as the topic list would pick it.
  QString suggestion;
  const auto fixes = discover_supported_topics(node_);
  if (!fixes.empty()) {
    suggestion = QStringLiteral(" such as %1").arg(QString::fromStdString(fixes.front().first));
  }

  if (msg_type == kGnssStatusMsgType || msg_type == kGpsStatusMsgType) {
    return QStringLiteral(
      "%1 is a %2, which has no position, DOPs or time. Select the fix it comes "
      "with: a GNSSFix or GPSFix topic%3.")
           .arg(QString::fromStdString(topic), short_type, suggestion);
  }
  return QStringLiteral("%1 is a %2. Select a GNSSFix or GPSFix topic%3.")
         .arg(QString::fromStdString(topic), short_type, suggestion);
}

void SkyviewWidget::pollDiscovery()
{
  if (!node_) {
    return;
  }
  if (pending_topic_.has_value()) {
    const auto topics = discover_supported_topics(node_);
    discovered_topics_.clear();
    for (const auto & entry : topics) {
      discovered_topics_[entry.first] = entry.second;
    }
    const auto it = discovered_topics_.find(*pending_topic_);
    if (it != discovered_topics_.end()) {
      const std::string target = *pending_topic_;
      const std::string msg_type = it->second;
      refreshTopics(false);
      setTopic(target, msg_type);
    } else {
      // A topic given at startup reaches here without passing setTopic().
      const QString unsupported = unsupportedTopicMessage(*pending_topic_);
      if (!unsupported.isEmpty() && skyplot_->statusMessage() != unsupported) {
        skyplot_->setStatusMessage(unsupported);
      }
    }
  } else if (!current_topic_.has_value()) {
    refreshTopics(true);
  }
}

void SkyviewWidget::updateSummary(const SkyviewSnapshot & snapshot)
{
  status_badge_->setText(QString::fromStdString(snapshot.fix_status_label));
  applyBadgeStyle(snapshot.fix_status_level);
  updateSummaryFields(snapshot);
}

QString SkyviewWidget::summaryGroup(
  const std::vector<std::pair<QString, QString>> & fields) const
{
  if (fields.empty()) {
    return QString();
  }

  // Render each metric group as a compact two-row table: small muted field
  // names on top, bold monospace live values underneath so labels and live
  // telemetry readings stay visually distinct.
  const QPalette pal = activePalette();
  const QColor text_color = pal.color(QPalette::Active, QPalette::WindowText);
  const QColor name_color = mix_color(
    text_color, pal.color(QPalette::Active, QPalette::Window), kSummaryNameMix);
  const double base_pt = font().pointSizeF();
  const double label_pt = base_pt > 0.0 ?
    std::max(kMinSummaryLabelPt, base_pt * kSummaryLabelFontScale) :
    kDefaultSummaryLabelPt;

  QString header_cells;
  QString value_cells;
  for (std::size_t i = 0; i < fields.size(); ++i) {
    const QString pad = (i + 1 < fields.size()) ?
      QStringLiteral(" padding-right:%1px;").arg(kSummaryColumnGapPx) : QString();
    header_cells += QStringLiteral(
      "<td style=\"color:%1; font-size:%2pt; letter-spacing:0.5px;%3\">%4</td>")
      .arg(name_color.name())
      .arg(label_pt, 0, 'f', 1)
      .arg(pad, fields[i].first.toHtmlEscaped());
    value_cells += QStringLiteral(
      "<td style=\"color:%1; font-family:monospace;%2\"><b>%3</b></td>")
      .arg(text_color.name(), pad, fields[i].second.toHtmlEscaped());
  }

  return QStringLiteral(
    "<table cellspacing=\"0\" cellpadding=\"0\"><tr>%1</tr><tr>%2</tr></table>")
         .arg(header_cells, value_cells);
}

void SkyviewWidget::updateSummaryFields(const std::optional<SkyviewSnapshot> & snapshot)
{
  sat_count_label_->setText(
    summaryGroup(
      {{
        QStringLiteral("Sats"),
        QStringLiteral("%1 used / %2 visible")
        .arg(snapshot.has_value() ? snapshot->satellites_used : 0)
        .arg(snapshot.has_value() ? snapshot->satellites_visible : 0),
      }}));

  std::vector<std::pair<QString, QString>> position_fields;
  if (snapshot.has_value() && snapshot->latitude.has_value() && snapshot->longitude.has_value()) {
    position_fields.emplace_back(
      QStringLiteral("Lat"),
      QStringLiteral("%1\u00b0").arg(*snapshot->latitude, 0, 'f', kLatLonPrecision));
    position_fields.emplace_back(
      QStringLiteral("Lon"),
      QStringLiteral("%1\u00b0").arg(*snapshot->longitude, 0, 'f', kLatLonPrecision));
    if (snapshot->altitude.has_value()) {
      position_fields.emplace_back(
        QStringLiteral("Alt"),
        QStringLiteral("%1 m").arg(*snapshot->altitude, 0, 'f', kAltitudePrecision));
    }
  }
  position_label_->setText(summaryGroup(position_fields));
  position_label_->setVisible(!position_fields.empty());

  std::vector<std::pair<QString, QString>> dop_fields;
  if (snapshot.has_value()) {
    const std::array<std::pair<std::string_view, const std::optional<double> *>, 3> dops = {{
      {"HDOP", &snapshot->hdop},
      {"VDOP", &snapshot->vdop},
      {"PDOP", &snapshot->pdop},
    }};
    for (const auto & [name, value] : dops) {
      if (value->has_value()) {
        dop_fields.emplace_back(
          QString::fromUtf8(name.data(), static_cast<int>(name.size())),
          QString::number(**value, 'f', kDopPrecision));
      }
    }
  }
  dop_label_->setText(summaryGroup(dop_fields));
  dop_label_->setVisible(!dop_fields.empty());

  QString time_text;
  QString time_tooltip;
  if (snapshot.has_value() && snapshot->gps_time.has_value()) {
    const std::string formatted = format_gps_time(*snapshot->gps_time);
    if (!formatted.empty()) {
      time_text = summaryGroup({{QStringLiteral("GPS Time"), QString::fromStdString(formatted)}});
      time_tooltip = QStringLiteral("Reported GPS time (%1 s)")
        .arg(*snapshot->gps_time, 0, 'f', kGpsTimeTooltipPrecision);
    }
  }
  time_label_->setText(time_text);
  time_label_->setToolTip(time_tooltip);
  time_label_->setVisible(!time_text.isEmpty());
}

void SkyviewWidget::updateRateAndAge(const std::vector<double> & arrivals)
{
  if (paused_) {
    rate_label_->setText(QStringLiteral("Paused"));
    return;
  }
  if (arrivals.empty()) {
    rate_label_->setText(QString());
    return;
  }

  const double now = monotonic_seconds();
  const double age = std::max(0.0, now - arrivals.back());
  if (age >= kStaleMessageAgeSec) {
    rate_label_->setText(QStringLiteral("Last msg: %1s ago").arg(age, 0, 'f', kRatePrecision));
  } else if (arrivals.size() >= kMinRateSamples) {
    const double span = arrivals.back() - arrivals.front();
    if (span > kMinRateSpanSec) {
      const double hz = static_cast<double>(arrivals.size() - 1) / span;
      rate_label_->setText(QStringLiteral("%1 Hz").arg(hz, 0, 'f', kRatePrecision));
    } else {
      rate_label_->setText(QStringLiteral("Live"));
    }
  } else {
    rate_label_->setText(QStringLiteral("Live"));
  }
}

void SkyviewWidget::updateTable(const SkyviewSnapshot & snapshot)
{
  const ColorMode mode = colorMode();
  const QPalette active_pal = activePalette();

  updating_table_selection_ = true;
  // Rows move while sorting is on; hold them still while cells change and
  // sort once at the end.
  const bool was_sorting = sat_table_->isSortingEnabled();
  sat_table_->setSortingEnabled(false);
  if (sat_table_->isColumnHidden(kSignalCol) == snapshot.per_signal) {
    sat_table_->setColumnHidden(kSignalCol, !snapshot.per_signal);
  }

  bool has_selected_satellite = false;
  {
    const ResizeToContentsPause pause(sat_table_->horizontalHeader());

    // Rows persist between updates: each satellite updates the row already
    // holding its (PRN, occurrence), so unchanged cells are left alone and
    // only satellites that appeared or disappeared add or remove rows.
    std::map<std::pair<int32_t, int>, int> row_by_key;
    for (int row = 0; row < sat_table_->rowCount(); ++row) {
      if (const QTableWidgetItem * prn_item = sat_table_->item(row, kPrnCol)) {
        row_by_key.emplace(
          std::make_pair(
            prn_item->data(Qt::UserRole).toInt(),
            prn_item->data(kPrnOccurrenceRole).toInt()),
          row);
      }
    }

    std::vector<bool> keep_row(static_cast<std::size_t>(sat_table_->rowCount()), false);
    std::map<int32_t, int> occurrences;
    for (const SatelliteInfo & sat : snapshot.satellites) {
      const int occurrence = occurrences[sat.prn]++;
      int row = 0;
      const auto found = row_by_key.find(std::make_pair(sat.prn, occurrence));
      if (found != row_by_key.end()) {
        row = found->second;
      } else {
        row = sat_table_->rowCount();
        sat_table_->insertRow(row);
        insertTableRowItems(row, occurrence);
        keep_row.push_back(false);
      }
      keep_row[static_cast<std::size_t>(row)] = true;
      fillTableRow(row, sat, mode, active_pal);

      if (selected_prn_.has_value() && *selected_prn_ == sat.prn) {
        has_selected_satellite = true;
      }
    }

    for (int row = sat_table_->rowCount() - 1; row >= 0; --row) {
      if (!keep_row[static_cast<std::size_t>(row)]) {
        sat_table_->removeRow(row);
      }
    }
  }

  if (table_row_height_dirty_) {
    updateTableRowHeight();
  }
  sat_table_->setSortingEnabled(was_sorting);

  if (has_selected_satellite && selected_prn_.has_value()) {
    for (int row = 0; row < sat_table_->rowCount(); ++row) {
      if (QTableWidgetItem * item = sat_table_->item(row, 0)) {
        if (item->data(Qt::UserRole).toInt() == *selected_prn_) {
          sat_table_->selectRow(row);
          break;
        }
      }
    }
  }

  updating_table_selection_ = false;
}

void SkyviewWidget::insertTableRowItems(int row, int prn_occurrence)
{
  const std::array<Qt::Alignment, kTableHeaders.size()> alignments = {
    Qt::AlignCenter,                    // kPrnCol
    Qt::AlignLeft | Qt::AlignVCenter,   // kConstellationCol
    Qt::AlignLeft | Qt::AlignVCenter,   // kSignalCol
    Qt::AlignCenter,                    // kUsedCol
    Qt::AlignRight | Qt::AlignVCenter,  // kElevationCol
    Qt::AlignRight | Qt::AlignVCenter,  // kAzimuthCol
    Qt::AlignRight | Qt::AlignVCenter,  // kSnrCol
  };
  for (std::size_t col = 0; col < alignments.size(); ++col) {
    auto * item = (static_cast<int>(col) == kConstellationCol) ?
      new SortableTableItem(QString(), QString()) :
      new SortableTableItem(QString(), -1);
    item->setTextAlignment(alignments[col]);
    sat_table_->setItem(row, static_cast<int>(col), item);
  }
  sat_table_->item(row, kPrnCol)->setData(kPrnOccurrenceRole, prn_occurrence);
}

void SkyviewWidget::fillTableRow(
  int row, const SatelliteInfo & sat, ColorMode mode,
  const QPalette & palette)
{
  auto cell = [this, row](int col) {
      return dynamic_cast<SortableTableItem *>(sat_table_->item(row, col));
    };
  SortableTableItem * prn_item = cell(kPrnCol);
  SortableTableItem * const_item = cell(kConstellationCol);
  SortableTableItem * signal_item = cell(kSignalCol);
  SortableTableItem * used_item = cell(kUsedCol);
  SortableTableItem * el_item = cell(kElevationCol);
  SortableTableItem * az_item = cell(kAzimuthCol);
  SortableTableItem * snr_item = cell(kSnrCol);
  if (prn_item == nullptr || const_item == nullptr || signal_item == nullptr ||
    used_item == nullptr ||
    el_item == nullptr || az_item == nullptr || snr_item == nullptr)
  {
    return;
  }

  prn_item->setValue(QString::number(sat.prn), sat.prn);

  const QString constellation = QString::fromStdString(sat.constellation);
  const_item->setValue(constellation, constellation);

  // Sorted by signal identifier, which puts each constellation's primary
  // signal first; unknown signals sort below every known one.
  signal_item->setValue(
    sat.signal.empty() ? QStringLiteral("--") : QString::fromStdString(sat.signal),
    sat.sigid.has_value() ? static_cast<int>(*sat.sigid) : -1);

  used_item->setValue(sat.used ? QStringLiteral("Yes") : QStringLiteral("No"), sat.used ? 1 : 0);

  el_item->setValue(
    sat.elevation.has_value() ? QString::number(*sat.elevation) : QStringLiteral("--"),
    sat.elevation.value_or(-1));

  az_item->setValue(
    sat.azimuth.has_value() ? QString::number(*sat.azimuth) : QStringLiteral("--"),
    sat.azimuth.value_or(-1));

  const bool snr_valid = sat.snr.has_value() && *sat.snr > 0;
  snr_item->setValue(
    snr_valid ? QString::number(*sat.snr) : QStringLiteral("--"),
    snr_valid ? *sat.snr : -1);
  const QBrush snr_brush(table_snr_color(satellite_rgb(sat, mode), palette));
  if (snr_item->foreground() != snr_brush) {
    snr_item->setForeground(snr_brush);
  }
}

void SkyviewWidget::updateTableRowHeight()
{
  // Measured from a populated row so the height follows the font, style and
  // stylesheet in use. With no rows yet, stay dirty and measure on the first
  // update that adds one.
  if (sat_table_->rowCount() == 0) {
    table_row_height_dirty_ = true;
    return;
  }
  sat_table_->resizeRowToContents(0);
  const int height = sat_table_->rowHeight(0);
  if (height > 0) {
    sat_table_->verticalHeader()->setDefaultSectionSize(height);
  }
  table_row_height_dirty_ = false;
}

void SkyviewWidget::onTopicActivated(int index)
{
  if (updating_topic_combo_) {
    return;
  }
  QString topic = topic_combo_->itemData(index).toString();
  if (topic.isEmpty()) {
    topic = topic_combo_->itemText(index);
  }
  setTopic(topic.toStdString());
}

void SkyviewWidget::onTopicEdited()
{
  if (updating_topic_combo_) {
    return;
  }
  const std::string cleaned = extractTopicName(topic_combo_->currentText().toStdString());
  const std::string active =
    current_topic_.has_value() ? *current_topic_ :
    (pending_topic_.has_value() ? *pending_topic_ : std::string{});
  if (cleaned != active) {
    setTopic(cleaned);
  }
}

void SkyviewWidget::onColorModeChanged(int index)
{
  Q_UNUSED(index);
  const ColorMode mode = colorMode();
  skyplot_->setColorMode(mode);
  snr_chart_->setColorMode(mode);
  if (displayed_snapshot_.has_value()) {
    updateTable(*displayed_snapshot_);
  }
}

void SkyviewWidget::onThemeModeChanged(int index)
{
  setThemeMode(theme_combo_->itemData(index).toString());
}

void SkyviewWidget::onTrailsToggled(bool checked)
{
  skyplot_->setShowTrails(checked);
}

void SkyviewWidget::onPauseToggled(bool checked)
{
  paused_ = checked;
  pause_button_->setText(paused_ ? QStringLiteral("Resume") : QStringLiteral("Pause"));
}

void SkyviewWidget::selectSatellite(std::optional<int32_t> prn)
{
  selected_prn_ = prn;
  skyplot_->setSelectedPrn(prn);
  snr_chart_->setSelectedPrn(prn);
  syncTableSelection(prn);
}

void SkyviewWidget::onSatelliteSelectedSignal(bool has_selection, int prn)
{
  selectSatellite(has_selection ? std::optional<int32_t>(prn) : std::nullopt);
}

void SkyviewWidget::syncTableSelection(std::optional<int32_t> prn)
{
  updating_table_selection_ = true;
  if (!prn.has_value()) {
    sat_table_->clearSelection();
  } else {
    bool found = false;
    for (int row = 0; row < sat_table_->rowCount(); ++row) {
      if (QTableWidgetItem * item = sat_table_->item(row, 0)) {
        if (item->data(Qt::UserRole).toInt() == *prn) {
          sat_table_->selectRow(row);
          found = true;
          break;
        }
      }
    }
    if (!found) {
      sat_table_->clearSelection();
    }
  }
  updating_table_selection_ = false;
}

void SkyviewWidget::onTableSelectionChanged()
{
  if (updating_table_selection_) {
    return;
  }
  // Always read PRN from column 0 regardless of which cell in the row was
  // clicked, since other columns store their own sort keys in Qt::UserRole.
  const QList<QTableWidgetItem *> selected = sat_table_->selectedItems();
  std::optional<int32_t> prn;
  if (!selected.isEmpty()) {
    if (QTableWidgetItem * prn_item = sat_table_->item(selected.first()->row(), 0)) {
      prn = prn_item->data(Qt::UserRole).toInt();
    }
  }
  selected_prn_ = prn;
  skyplot_->setSelectedPrn(prn);
  snr_chart_->setSelectedPrn(prn);
}

void SkyviewWidget::clearDisplay()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_snapshot_.reset();
    snapshot_dirty_ = false;
    arrival_times_.clear();
  }

  displayed_snapshot_.reset();
  selected_prn_.reset();
  trails_.clear();
  skyplot_->setSelectedPrn(std::nullopt);
  skyplot_->setSnapshot(std::nullopt, TrailHistory::TrailMap{});
  snr_chart_->setSelectedPrn(std::nullopt);
  snr_chart_->setSnapshot(std::nullopt);
  sat_table_->setRowCount(0);
  status_badge_->setText(QStringLiteral("No Data"));
  applyBadgeStyle("idle");
  updateSummaryFields(std::nullopt);
  rate_label_->setText(QString());
}

SkyviewSavedState SkyviewWidget::captureState() const
{
  SkyviewSavedState state;
  const std::string topic =
    current_topic_.has_value() ? *current_topic_ :
    (pending_topic_.has_value() ? *pending_topic_ : std::string{});
  state.topic = QString::fromStdString(topic);
  state.color_mode = QString::fromStdString(color_mode_to_string(colorMode()));
  state.theme_mode = theme_mode_to_string(theme_mode_);
  state.show_trails = trails_button_->isChecked();
  state.main_splitter = main_splitter_->saveState();
  state.right_splitter = right_splitter_->saveState();
  return state;
}

void SkyviewWidget::restoreState(const SkyviewSavedState & state)
{
  const int idx = color_combo_->findData(state.color_mode);
  if (idx >= 0) {
    color_combo_->setCurrentIndex(idx);
  }

  setThemeMode(state.theme_mode);
  trails_button_->setChecked(state.show_trails);

  if (!state.main_splitter.isEmpty()) {
    main_splitter_->restoreState(state.main_splitter);
  }
  if (!state.right_splitter.isEmpty()) {
    right_splitter_->restoreState(state.right_splitter);
  }

  if (initial_topic_.empty() && !state.topic.isEmpty()) {
    setTopic(state.topic.toStdString());
  }
}

void SkyviewWidget::saveSettings(
  qt_gui_cpp::Settings & plugin_settings,
  qt_gui_cpp::Settings & instance_settings) const
{
  Q_UNUSED(plugin_settings);
  const SkyviewSavedState state = captureState();
  instance_settings.setValue(QStringLiteral("topic"), state.topic);
  instance_settings.setValue(QStringLiteral("color_mode"), state.color_mode);
  instance_settings.setValue(QStringLiteral("theme_mode"), state.theme_mode);
  instance_settings.setValue(QStringLiteral("show_trails"), state.show_trails);
  instance_settings.setValue(QStringLiteral("main_splitter"), state.main_splitter);
  instance_settings.setValue(QStringLiteral("right_splitter"), state.right_splitter);
}

void SkyviewWidget::restoreSettings(
  const qt_gui_cpp::Settings & plugin_settings,
  const qt_gui_cpp::Settings & instance_settings)
{
  Q_UNUSED(plugin_settings);
  SkyviewSavedState state;
  state.color_mode =
    instance_settings.value(QStringLiteral("color_mode"), QStringLiteral("snr")).toString();
  state.theme_mode =
    instance_settings.value(QStringLiteral("theme_mode"), QStringLiteral("system")).toString();
  state.show_trails =
    variant_to_bool(instance_settings.value(QStringLiteral("show_trails"), false), false);
  state.main_splitter =
    instance_settings.value(QStringLiteral("main_splitter")).toByteArray();
  state.right_splitter =
    instance_settings.value(QStringLiteral("right_splitter")).toByteArray();
  state.topic =
    instance_settings.value(QStringLiteral("topic"), QString()).toString();
  restoreState(state);
}

void SkyviewWidget::saveSettings(QSettings & settings) const
{
  const SkyviewSavedState state = captureState();
  settings.setValue(QStringLiteral("topic"), state.topic);
  settings.setValue(QStringLiteral("color_mode"), state.color_mode);
  settings.setValue(QStringLiteral("theme_mode"), state.theme_mode);
  settings.setValue(QStringLiteral("show_trails"), state.show_trails);
  settings.setValue(QStringLiteral("main_splitter"), state.main_splitter);
  settings.setValue(QStringLiteral("right_splitter"), state.right_splitter);
}

void SkyviewWidget::restoreSettings(const QSettings & settings)
{
  SkyviewSavedState state;
  state.color_mode =
    settings.value(QStringLiteral("color_mode"), QStringLiteral("snr")).toString();
  state.theme_mode =
    settings.value(QStringLiteral("theme_mode"), QStringLiteral("system")).toString();
  state.show_trails =
    variant_to_bool(settings.value(QStringLiteral("show_trails"), false), false);
  state.main_splitter = settings.value(QStringLiteral("main_splitter")).toByteArray();
  state.right_splitter = settings.value(QStringLiteral("right_splitter")).toByteArray();
  state.topic = settings.value(QStringLiteral("topic"), QString()).toString();
  restoreState(state);
}

void SkyviewWidget::shutdownPlugin()
{
  if (shutdown_done_) {
    return;
  }
  shutdown_done_ = true;
  if (ui_timer_ != nullptr) {
    ui_timer_->stop();
  }
  if (discovery_timer_ != nullptr) {
    discovery_timer_->stop();
  }
  disconnectAppSignals();
  destroySubscription();
}

}  // namespace rqt_gnss_skyview
