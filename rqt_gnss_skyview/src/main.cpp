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

#include <fcntl.h>
#include <sys/types.h>
#include <unistd.h>

#include <QtCore/QByteArray>
#include <QtCore/QList>
#include <QtCore/QObject>
#include <QtCore/QSettings>
#include <QtCore/QSocketNotifier>
#include <QtCore/QString>
#include <QtCore/QStringList>
#include <QtCore/QTimer>
#include <QtCore/QVariant>
#include <QtCore/QtGlobal>
#include <QtWidgets/QApplication>
#include <QtWidgets/QMainWindow>

#include <csignal>
#include <cstddef>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <rqt_gnss_skyview/skyview_plugin.hpp>
#include <rqt_gnss_skyview/skyview_widget.hpp>

namespace
{

constexpr int kDefaultWindowWidth = 960;
constexpr int kDefaultWindowHeight = 560;
constexpr int kRosOkCheckIntervalMs = 200;
constexpr std::size_t kSignalReadBufSize = 16;

// Self-pipe used to bridge POSIX SIGINT/SIGTERM handlers (which may only call
// async-signal-safe functions like write()) into Qt's main event loop.
int g_signal_pipe[2] = {-1, -1};

void handle_posix_signal(int signum)
{
  static_cast<void>(signum);
  if (g_signal_pipe[1] >= 0) {
    const char byte = 1;
    const ssize_t written = ::write(g_signal_pipe[1], &byte, sizeof(byte));
    static_cast<void>(written);
  }
}

void print_usage(std::string_view program)
{
  std::cout
    << "Usage: " << program << " [OPTIONS] [--ros-args ...]\n"
    << "\n"
    << "Options:\n"
    << "  --topic <TOPIC>   Initial GNSSFix, GPSFix, GNSSStatus or GPSStatus topic\n"
    << "  -h, --help        Show this help message and exit\n";
}

}  // namespace

int main(int argc, char ** argv)
{
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (arg == "-h" || arg == "--help") {
      print_usage(argv[0]);
      return 0;
    }
  }

  const std::vector<std::string> non_ros_args = rclcpp::init_and_remove_ros_arguments(argc, argv);

  QStringList arg_list;
  for (std::size_t i = 1; i < non_ros_args.size(); ++i) {
    arg_list.append(QString::fromStdString(non_ros_args[i]));
  }
  const std::string initial_topic =
    rqt_gnss_skyview::GnssSkyviewPlugin::parseTopicArgument(arg_list);

  std::vector<char *> qt_argv;
  qt_argv.reserve(non_ros_args.size() + 1);
  for (const auto & arg : non_ros_args) {
    qt_argv.push_back(const_cast<char *>(arg.c_str()));
  }
  qt_argv.push_back(nullptr);
  int qt_argc = static_cast<int>(non_ros_args.size());

  QApplication app(qt_argc, qt_argv.data());
  app.setOrganizationName(QStringLiteral("swri-robotics"));
  app.setApplicationName(QStringLiteral("rqt_gnss_skyview"));

  std::unique_ptr<QSocketNotifier> signal_notifier;
  if (::pipe(g_signal_pipe) == 0) {
    for (int fd : g_signal_pipe) {
      const int flags = ::fcntl(fd, F_GETFL, 0);
      if (flags >= 0) {
        ::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
      }
    }
    std::signal(SIGINT, handle_posix_signal);
    std::signal(SIGTERM, handle_posix_signal);
    signal_notifier = std::make_unique<QSocketNotifier>(
      g_signal_pipe[0], QSocketNotifier::Read);
#if defined(QT_VERSION) && QT_VERSION >= 0x060000
    QObject::connect(
      signal_notifier.get(), &QSocketNotifier::activated,
      &app, [&app]() {
        char buf[kSignalReadBufSize];
        while (::read(g_signal_pipe[0], buf, sizeof(buf)) > 0) {
        }
        app.quit();
      });
#else
    QObject::connect(
      signal_notifier.get(), SIGNAL(activated(int)),
      &app, SLOT(quit()));
#endif
  }

  // Spin the rclcpp node on a dedicated background thread so subscription
  // callbacks run immediately without polling jitter on the Qt GUI thread.
  auto node = rclcpp::Node::make_shared("rqt_gnss_skyview");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() {executor.spin();});

  QMainWindow window;
  window.setWindowTitle(QStringLiteral("GNSS Skyview"));

  auto * widget = new rqt_gnss_skyview::SkyviewWidget(node, initial_topic, true, &window);
  window.setCentralWidget(widget);
  window.resize(kDefaultWindowWidth, kDefaultWindowHeight);

  QSettings settings;
  const QByteArray geometry = settings.value(QStringLiteral("window_geometry")).toByteArray();
  if (!geometry.isEmpty()) {
    window.restoreGeometry(geometry);
  }
  widget->restoreSettings(settings);
  window.show();

  QTimer ros_ok_timer;
  ros_ok_timer.setInterval(kRosOkCheckIntervalMs);
  QObject::connect(
    &ros_ok_timer, &QTimer::timeout, &app, [&app]() {
      if (!rclcpp::ok()) {
        app.quit();
      }
    });
  ros_ok_timer.start();

  const int exit_code = app.exec();

  // Persist settings and stop Qt timers/subscriptions before cancelling the
  // executor thread and shutting down rclcpp.
  ros_ok_timer.stop();
  settings.setValue(QStringLiteral("window_geometry"), window.saveGeometry());
  widget->saveSettings(settings);
  widget->shutdownPlugin();

  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  executor.remove_node(node);
  node.reset();

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }

  if (signal_notifier) {
    std::signal(SIGINT, SIG_DFL);
    std::signal(SIGTERM, SIG_DFL);
    signal_notifier.reset();
    ::close(g_signal_pipe[0]);
    ::close(g_signal_pipe[1]);
    g_signal_pipe[0] = -1;
    g_signal_pipe[1] = -1;
  }

  return exit_code;
}
