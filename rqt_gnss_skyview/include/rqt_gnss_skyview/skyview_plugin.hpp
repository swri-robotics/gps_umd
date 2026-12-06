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

/// @file skyview_plugin.hpp
/// @brief rqt_gui_cpp::Plugin entry point exposing SkyviewWidget to rqt.

#ifndef RQT_GNSS_SKYVIEW__SKYVIEW_PLUGIN_HPP_
#define RQT_GNSS_SKYVIEW__SKYVIEW_PLUGIN_HPP_

#include <QtCore/QObject>
#include <QtCore/QPointer>
#include <QtCore/QStringList>

#include <string>
#include <type_traits>  // IWYU pragma: keep

#include <rqt_gnss_skyview/upstream_headers.hpp>  // IWYU pragma: keep
#if RQT_GNSS_SKYVIEW_HAS_QT_GUI_CPP_PLUGIN_CONTEXT_HPP
#include <qt_gui_cpp/plugin_context.hpp>  // IWYU pragma: keep
#else
#include "qt_gui_cpp/plugin_context.h"  // IWYU pragma: keep
#endif

#if RQT_GNSS_SKYVIEW_HAS_QT_GUI_CPP_SETTINGS_HPP
#include <qt_gui_cpp/settings.hpp>  // IWYU pragma: keep
#else
#include "qt_gui_cpp/settings.h"  // IWYU pragma: keep
#endif

#if RQT_GNSS_SKYVIEW_HAS_RQT_GUI_CPP_PLUGIN_HPP
#include <rqt_gui_cpp/plugin.hpp>
#else
#include "rqt_gui_cpp/plugin.h"
#endif

#include <rqt_gnss_skyview/skyview_widget.hpp>

namespace rqt_gnss_skyview
{

/// rqt C++ plugin visualizing GNSS satellites from GNSSFix, GPSFix, GNSSStatus or
/// GPSStatus topics.
///
/// Exported via pluginlib as @c rqt_gnss_skyview::GnssSkyviewPlugin. The plugin
/// delegates all UI and ROS 2 subscription management to SkyviewWidget, whose
/// Qt lifetime is owned by the rqt dock container after @c context.addWidget().
class GnssSkyviewPlugin : public rqt_gui_cpp::Plugin
{
  Q_OBJECT

public:
  GnssSkyviewPlugin();

  /// Create and register SkyviewWidget inside the rqt PluginContext.
  void initPlugin(qt_gui_cpp::PluginContext & context) override;

  /// Stop widget timers, disconnect display signals, and release ROS subscriptions.
  void shutdownPlugin() override;

  /// Persist plugin state (topic, color mode, theme, trails, splitters) to rqt settings.
  void saveSettings(
    qt_gui_cpp::Settings & plugin_settings,
    qt_gui_cpp::Settings & instance_settings) const override;

  /// Restore previously persisted plugin state from rqt settings.
  void restoreSettings(
    const qt_gui_cpp::Settings & plugin_settings,
    const qt_gui_cpp::Settings & instance_settings) override;

  /// Extract a @c --topic value (supporting both @c --topic @c NAME and @c --topic=NAME).
  static std::string parseTopicArgument(const QStringList & argv);

  /// @return Non-owning pointer to the active SkyviewWidget, or nullptr if destroyed.
  SkyviewWidget * widget() const noexcept {return widget_.data();}

private:
  QPointer<SkyviewWidget> widget_;
};

}  // namespace rqt_gnss_skyview

#endif  // RQT_GNSS_SKYVIEW__SKYVIEW_PLUGIN_HPP_
