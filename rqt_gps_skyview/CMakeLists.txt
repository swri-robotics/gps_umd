cmake_minimum_required(VERSION 3.14.4)
project(rqt_gps_skyview)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gps_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(qt_gui_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rqt_gui_cpp REQUIRED)

if(DEFINED qt_gui_cpp_USE_QT_MAJOR_VERSION
    AND NOT "${qt_gui_cpp_USE_QT_MAJOR_VERSION}" STREQUAL "")
  set(RQT_GPS_SKYVIEW_QT_MAJOR "${qt_gui_cpp_USE_QT_MAJOR_VERSION}")
else()
  find_package(Qt6 QUIET COMPONENTS Core Gui Widgets)
  if(Qt6_FOUND)
    set(RQT_GPS_SKYVIEW_QT_MAJOR 6)
  else()
    set(RQT_GPS_SKYVIEW_QT_MAJOR 5)
  endif()
endif()
find_package(Qt${RQT_GPS_SKYVIEW_QT_MAJOR} REQUIRED COMPONENTS Core Gui Widgets)

if(TARGET rqt_gui_cpp::rqt_gui_cpp)
  set(RQT_GUI_CPP_LINK_TARGET rqt_gui_cpp::rqt_gui_cpp)
  set(RQT_GUI_CPP_EXTRA_INCLUDES "")
else()
  set(RQT_GUI_CPP_LINK_TARGET ${rqt_gui_cpp_LIBRARIES})
  set(RQT_GUI_CPP_EXTRA_INCLUDES ${rqt_gui_cpp_INCLUDE_DIRS})
endif()

if(TARGET qt_gui_cpp::qt_gui_cpp)
  set(QT_GUI_CPP_LINK_TARGET qt_gui_cpp::qt_gui_cpp)
  set(QT_GUI_CPP_EXTRA_INCLUDES "")
else()
  set(QT_GUI_CPP_LINK_TARGET ${qt_gui_cpp_LIBRARIES})
  set(QT_GUI_CPP_EXTRA_INCLUDES ${qt_gui_cpp_INCLUDE_DIRS})
endif()

add_library(${PROJECT_NAME} SHARED
  include/rqt_gps_skyview/skyplot_widget.hpp
  include/rqt_gps_skyview/skyview_data.hpp
  include/rqt_gps_skyview/skyview_plugin.hpp
  include/rqt_gps_skyview/skyview_theme.hpp
  include/rqt_gps_skyview/skyview_widget.hpp
  include/rqt_gps_skyview/snr_chart_widget.hpp
  src/skyplot_widget.cpp
  src/skyview_data.cpp
  src/skyview_plugin.cpp
  src/skyview_theme.cpp
  src/skyview_widget.cpp
  src/snr_chart_widget.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${RQT_GUI_CPP_EXTRA_INCLUDES}
    ${QT_GUI_CPP_EXTRA_INCLUDES}
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
    ${gps_msgs_TARGETS}
    ${RQT_GUI_CPP_LINK_TARGET}
    ${QT_GUI_CPP_LINK_TARGET}
    pluginlib::pluginlib
    rclcpp::rclcpp
    Qt${RQT_GPS_SKYVIEW_QT_MAJOR}::Core
    Qt${RQT_GPS_SKYVIEW_QT_MAJOR}::Gui
    Qt${RQT_GPS_SKYVIEW_QT_MAJOR}::Widgets
)

add_executable(${PROJECT_NAME}_app
  src/main.cpp
)
set_target_properties(${PROJECT_NAME}_app PROPERTIES
  OUTPUT_NAME ${PROJECT_NAME}
)
target_link_libraries(${PROJECT_NAME}_app
  PRIVATE
    ${PROJECT_NAME}
)

pluginlib_export_plugin_description_file(rqt_gui plugin.xml)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_cppcheck_LANGUAGE "c++")
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(class_loader REQUIRED)

  ament_add_gtest(test_skyview_data
    test/test_skyview_data.cpp
  )
  target_link_libraries(test_skyview_data
    ${PROJECT_NAME}
  )

  ament_add_gtest(test_skyview_widgets
    test/test_skyview_widgets.cpp
    ENV QT_QPA_PLATFORM=offscreen
  )
  target_link_libraries(test_skyview_widgets
    ${PROJECT_NAME}
  )

  ament_add_gtest(test_skyview_ros
    test/test_skyview_ros.cpp
    ENV QT_QPA_PLATFORM=offscreen
    TIMEOUT 120
  )
  target_link_libraries(test_skyview_ros
    ${PROJECT_NAME}
    class_loader::class_loader
  )
  target_compile_definitions(test_skyview_ros PRIVATE
    RQT_GPS_SKYVIEW_LIBRARY="$<TARGET_FILE:${PROJECT_NAME}>"
    RQT_GPS_SKYVIEW_PLUGIN_XML="${CMAKE_CURRENT_SOURCE_DIR}/plugin.xml"
  )
  add_dependencies(test_skyview_ros ${PROJECT_NAME})
endif()

#############
## Install ##
#############

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS ${PROJECT_NAME}_app
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  gps_msgs
  pluginlib
  qt_gui_cpp
  rclcpp
  rqt_gui_cpp
)

ament_package()
