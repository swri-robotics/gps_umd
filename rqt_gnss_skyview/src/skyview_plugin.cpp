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

#include <rqt_gnss_skyview/skyview_plugin.hpp>

#include <QtCore/QList>
#include <QtCore/QString>

#include <functional>

#include <pluginlib/class_list_macros.hpp>
#include <rqt_gnss_skyview/upstream_headers.hpp>  // IWYU pragma: keep
#if RQT_GNSS_SKYVIEW_HAS_QT_GUI_CPP_PLUGIN_CONTEXT_HPP
#include <qt_gui_cpp/plugin_context.hpp>
#else
#include "qt_gui_cpp/plugin_context.h"
#endif
#include <rqt_gnss_skyview/skyview_widget.hpp>

namespace rqt_gnss_skyview
{

GnssSkyviewPlugin::GnssSkyviewPlugin()
: rqt_gui_cpp::Plugin()
{
  setObjectName(QStringLiteral("GnssSkyviewPlugin"));
}

std::string GnssSkyviewPlugin::parseTopicArgument(const QStringList & argv)
{
  const QString prefix = QStringLiteral("--topic=");
  for (int i = 0; i < argv.size(); ++i) {
    const QString & arg = argv.at(i);
    if (arg == QLatin1String("--topic") && (i + 1) < argv.size()) {
      return argv.at(i + 1).toStdString();
    }
    if (arg.startsWith(prefix)) {
      return arg.mid(prefix.size()).toStdString();
    }
  }
  return {};
}

void GnssSkyviewPlugin::initPlugin(qt_gui_cpp::PluginContext & context)
{
  // rqt_gui_cpp injects node_ via passInNode() before invoking initPlugin().
  // context.addWidget() transfers Qt parent ownership of widget_ to rqt's dock
  // widget; QPointer<SkyviewWidget> guards against rqt deleting it before us.
  const std::string initial_topic = parseTopicArgument(context.argv());
  widget_ = new SkyviewWidget(node_, initial_topic, false);

  if (context.serialNumber() > 1) {
    widget_->setWindowTitle(
      QStringLiteral("%1 (%2)")
      .arg(widget_->windowTitle())
      .arg(context.serialNumber()));
  }
  context.addWidget(widget_);
}

void GnssSkyviewPlugin::shutdownPlugin()
{
  if (widget_ != nullptr) {
    widget_->shutdownPlugin();
  }
}

void GnssSkyviewPlugin::saveSettings(
  qt_gui_cpp::Settings & plugin_settings,
  qt_gui_cpp::Settings & instance_settings) const
{
  if (widget_ != nullptr) {
    widget_->saveSettings(plugin_settings, instance_settings);
  }
}

void GnssSkyviewPlugin::restoreSettings(
  const qt_gui_cpp::Settings & plugin_settings,
  const qt_gui_cpp::Settings & instance_settings)
{
  if (widget_ != nullptr) {
    widget_->restoreSettings(plugin_settings, instance_settings);
  }
}

}  // namespace rqt_gnss_skyview

PLUGINLIB_EXPORT_CLASS(rqt_gnss_skyview::GnssSkyviewPlugin, rqt_gui_cpp::Plugin)
