^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package gps_tools
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

4.1.0 (2026-12-06)
------------------
* Support multiband satellite constellations (`#232 <https://github.com/swri-robotics/gps_umd/issues/232>`_)
* Contributors: David Anthony

4.0.0 (2026-12-05)
------------------
* Enabling Include What You Use and cleaning up includes (`#219 <https://github.com/swri-robotics/gps_umd/issues/219>`_)
* Log UTM zone at DEBUG instead of INFO in UtmOdometryToNavSatFixComponent (`#218 <https://github.com/swri-robotics/gps_umd/issues/218>`_)
* Handle lowercase bands, spaces, and null zone in UTMtoLL() (`#213 <https://github.com/swri-robotics/gps_umd/issues/213>`_)
* Fix empty zone parameter, bare frame_id zone, and non-finite positions in UtmOdometryToNavSatFixComponent (`#212 <https://github.com/swri-robotics/gps_umd/issues/212>`_)
* Use VOLATILE durability for fix_translator subscriptions (`#208 <https://github.com/swri-robotics/gps_umd/issues/208>`_)
* Fixing linter failure (`#207 <https://github.com/swri-robotics/gps_umd/issues/207>`_)
* Moving information into per-package READMEs so the documentation is easier to scrape (`#206 <https://github.com/swri-robotics/gps_umd/issues/206>`_)
* Improving handling of uncertainty in covariances with UTM conversion (`#205 <https://github.com/swri-robotics/gps_umd/issues/205>`_)
* Deprecate conversions.h and move functionality to conversions.hpp (`#201 <https://github.com/swri-robotics/gps_umd/issues/201>`_)
* Drop the shutdown test that signals during node construction (`#197 <https://github.com/swri-robotics/gps_umd/issues/197>`_)
* Port bag_converter to rosbag2 (`#195 <https://github.com/swri-robotics/gps_umd/issues/195>`_)
* Exit fix_translator cleanly on a signal during startup (`#192 <https://github.com/swri-robotics/gps_umd/issues/192>`_)
* Report dead-reckoned, time-only and simulated fixes on extended_fix (`#189 <https://github.com/swri-robotics/gps_umd/issues/189>`_)
* Stop fix_translator hanging on a signal under load (`#185 <https://github.com/swri-robotics/gps_umd/issues/185>`_)
* Load fix_translator in tests without SourceFileLoader.load_module() (`#181 <https://github.com/swri-robotics/gps_umd/issues/181>`_)
* Exit fix_translator cleanly on SIGINT and SIGTERM (`#179 <https://github.com/swri-robotics/gps_umd/issues/179>`_)
* Drop fixes without a position in UtmOdometryComponent (`#171 <https://github.com/swri-robotics/gps_umd/issues/171>`_)
* Install gps_tools' scripts where ros2 run finds them (`#163 <https://github.com/swri-robotics/gps_umd/issues/163>`_)
* Treat SERVICE_COMPASS as BeiDou in gps_message_converter (`#161 <https://github.com/swri-robotics/gps_umd/issues/161>`_)
* Fix fix_translator on Iron and later, map GPSFix statuses to NavSatFix (`#156 <https://github.com/swri-robotics/gps_umd/issues/156>`_)
* Fix utm components interpretation (`#154 <https://github.com/swri-robotics/gps_umd/issues/154>`_)
* Enable cppcheck (`#145 <https://github.com/swri-robotics/gps_umd/issues/145>`_)
* Enable cpplint (`#144 <https://github.com/swri-robotics/gps_umd/issues/144>`_)
* Add BSD license headers and enable ament_copyright (`#143 <https://github.com/swri-robotics/gps_umd/issues/143>`_)
* Reformat C++ with ament_uncrustify and enable uncrustify (`#142 <https://github.com/swri-robotics/gps_umd/issues/142>`_)
* Enable flake8 and pep257 (`#141 <https://github.com/swri-robotics/gps_umd/issues/141>`_)
* Add ament_lint_auto and pre-commit, enable xmllint and lint_cmake (`#140 <https://github.com/swri-robotics/gps_umd/issues/140>`_)
* Cleaning up build dependencies, versions, scope, etc. (`#137 <https://github.com/swri-robotics/gps_umd/issues/137>`_)
* Adding raw GPSd logging (`#133 <https://github.com/swri-robotics/gps_umd/issues/133>`_)
* Contributors: David Anthony

3.1.1 (2026-08-15)
------------------

3.1.0 (2026-07-22)
------------------

2.2.0 (2026-07-08)
------------------

2.1.2 (2026-03-13)
------------------

2.1.1 (2025-07-07)
------------------
* Declare parameters so they correctly load. (`#115 <https://github.com/swri-robotics/gps_umd/issues/115>`_)
  Co-authored-by: James Pace <jpace121@gmail.com>
* Contributors: jpace121

2.1.0 (2025-05-27)
------------------
* Update deprecated call to ament_target_dependencies (`#110 <https://github.com/swri-robotics/gps_umd/issues/110>`_)
* Contributors: David V. Lu!!, David Anthony

2.0.5 (2025-05-20)
------------------
* Removing all ament_target_dependencies() calls (`#111 <https://github.com/swri-robotics/gps_umd/issues/111>`_)
* Contributors: David Anthony

2.0.4 (2024-05-07)
------------------
* Updating CI process (`#85 <https://github.com/swri-robotics/gps_umd/issues/85>`_)
* Contributors: David Anthony

2.0.3 (2023-09-06)
------------------

2.0.2 (2023-06-23)
------------------

2.0.1 (2023-06-08)
------------------
* Fixed Iron Build Error (`#76 <https://github.com/swri-robotics/gps_umd/issues/76>`_)
* Contributors: RoboTech Vision

1.0.7 (2023-04-04)
------------------
* Specifying correct libraries to export (`#71 <https://github.com/swri-robotics/gps_umd/issues/71>`_)
* Contributors: David Anthony

1.0.6 (2023-04-04)
------------------

1.0.5 (2022-08-30)
------------------
* Fix truncation warning for UTM zone snprintf() (`#45 <https://github.com/swri-robotics/gps_umd/issues/45>`_)
* Contributors: Kevin Hallenbeck

1.0.4 (2020-08-14)
------------------

1.0.3 (2020-06-10)
------------------
* Foxy support (`#29 <https://github.com/swri-robotics/gps_umd/issues/29>`_)
* Contributors: P. J. Reed

1.0.2 (2020-03-05)
------------------

1.0.1 (2020-03-05)
------------------

1.0.0 (2019-10-04)
------------------
* Support ROS2 (`#24 <https://github.com/pjreed/gps_umd/issues/24>`_)
* Contributors: P. J. Reed

0.3.0 (2019-10-03)
------------------

0.2.0 (2017-11-16)
------------------

0.1.9 (2017-05-08)
------------------

0.1.8 (2016-10-31)
------------------

0.1.7 (2014-05-08 01:05:33 -0400)
---------------------------------

0.1.6 (2013-08-02 09:59)
------------------------
