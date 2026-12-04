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

#ifndef RQT_GPS_SKYVIEW__SKYVIEW_PLUGIN_HPP_
#define RQT_GPS_SKYVIEW__SKYVIEW_PLUGIN_HPP_

#include <QtCore/QObject>
#include <QtCore/QPointer>
#include <QtCore/QStringList>

#include <string>
#include <type_traits>  // IWYU pragma: keep

#if __has_include(<qt_gui_cpp/plugin_context.hpp>)
#include <qt_gui_cpp/plugin_context.hpp>  // IWYU pragma: keep
#else
#include "qt_gui_cpp/plugin_context.h"  // IWYU pragma: keep
#endif

#if __has_include(<qt_gui_cpp/settings.hpp>)
#include <qt_gui_cpp/settings.hpp>  // IWYU pragma: keep
#else
#include "qt_gui_cpp/settings.h"  // IWYU pragma: keep
#endif

#if __has_include(<rqt_gui_cpp/plugin.hpp>)
#include <rqt_gui_cpp/plugin.hpp>
#else
#include "rqt_gui_cpp/plugin.h"
#endif

#include <rqt_gps_skyview/skyview_widget.hpp>

namespace rqt_gps_skyview
{

class GpsSkyviewPlugin : public rqt_gui_cpp::Plugin
{
  Q_OBJECT

public:
  GpsSkyviewPlugin();

  void initPlugin(qt_gui_cpp::PluginContext & context) override;
  void shutdownPlugin() override;
  void saveSettings(
    qt_gui_cpp::Settings & plugin_settings,
    qt_gui_cpp::Settings & instance_settings) const override;
  void restoreSettings(
    const qt_gui_cpp::Settings & plugin_settings,
    const qt_gui_cpp::Settings & instance_settings) override;

  static std::string parseTopicArgument(const QStringList & argv);

  SkyviewWidget * widget() const noexcept {return widget_.data();}

private:
  QPointer<SkyviewWidget> widget_;
};

}  // namespace rqt_gps_skyview

#endif  // RQT_GPS_SKYVIEW__SKYVIEW_PLUGIN_HPP_
