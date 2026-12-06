^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package gpsd_client
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

4.1.0 (2026-12-06)
------------------
* Support multiband satellite constellations (`#232 <https://github.com/swri-robotics/gps_umd/issues/232>`_)
* Contributors: David Anthony

4.0.0 (2026-12-05)
------------------
* Fix undecodable GPSd reports disconnecting device (`#228 <https://github.com/swri-robotics/gps_umd/issues/228>`_)
* Adding support for GPSd 3.28 (`#226 <https://github.com/swri-robotics/gps_umd/issues/226>`_)
* Add skyview visualization (`#223 <https://github.com/swri-robotics/gps_umd/issues/223>`_)
* Fixing satellites not reported on /extended_fix (`#222 <https://github.com/swri-robotics/gps_umd/issues/222>`_)
* Enabling Include What You Use and cleaning up includes (`#219 <https://github.com/swri-robotics/gps_umd/issues/219>`_)
* Fix nested member guards, array depth, typedef cache, and dead code in generate_raw_msgs.py (`#217 <https://github.com/swri-robotics/gps_umd/issues/217>`_)
* Map GPSFix err to sep and err_horz to eph (gated by legacy_fix_semantics) (`#216 <https://github.com/swri-robotics/gps_umd/issues/216>`_)
* Guard NavSatFix GPS timestamp against post-2038 and out-of-range values (`#215 <https://github.com/swri-robotics/gps_umd/issues/215>`_)
* Validate reconnect_interval against non-finite and overflowing values (`#214 <https://github.com/swri-robotics/gps_umd/issues/214>`_)
* Publish gpsd_raw per report inside the read loop (`#210 <https://github.com/swri-robotics/gps_umd/issues/210>`_)
* Clamp skyview satellite counts and guard NaN-to-int casts in GpsdParserBase (`#209 <https://github.com/swri-robotics/gps_umd/issues/209>`_)
* Fixing linter failure (`#207 <https://github.com/swri-robotics/gps_umd/issues/207>`_)
* Moving information into per-package READMEs so the documentation is easier to scrape (`#206 <https://github.com/swri-robotics/gps_umd/issues/206>`_)
* Improving handling of uncertainty in covariances with UTM conversion (`#205 <https://github.com/swri-robotics/gps_umd/issues/205>`_)
* Reconnect to GPSd when it goes away (`#199 <https://github.com/swri-robotics/gps_umd/issues/199>`_)
* Publish NaN, not zeros, in extended_fix without a fix (`#193 <https://github.com/swri-robotics/gps_umd/issues/193>`_)
* Report dead-reckoned, time-only and simulated fixes on extended_fix (`#189 <https://github.com/swri-robotics/gps_umd/issues/189>`_)
* Publish position covariance as variances, and fill it on extended_fix (`#187 <https://github.com/swri-robotics/gps_umd/issues/187>`_)
* Give test_gpsd_client_launch the libgps library path (`#177 <https://github.com/swri-robotics/gps_umd/issues/177>`_)
* Stop gpsd_client from blocking its executor (`#175 <https://github.com/swri-robotics/gps_umd/issues/175>`_)
* Test gpsd_client-launch.py and declare what it needs (`#173 <https://github.com/swri-robotics/gps_umd/issues/173>`_)
* Fix a hang in test_gpsd_client_node's executor teardown (`#169 <https://github.com/swri-robotics/gps_umd/issues/169>`_)
* Clamp gpsd_client's publish_rate to 1000 Hz (`#167 <https://github.com/swri-robotics/gps_umd/issues/167>`_)
* Publish altitude above the WGS 84 ellipsoid (`#165 <https://github.com/swri-robotics/gps_umd/issues/165>`_)
* Refactoring how gps.h is included so it does not have collide with other constants (`#159 <https://github.com/swri-robotics/gps_umd/issues/159>`_)
* Stamp NavSatFix with the node clock when a report has no time (`#157 <https://github.com/swri-robotics/gps_umd/issues/157>`_)
* Enable cppcheck (`#145 <https://github.com/swri-robotics/gps_umd/issues/145>`_)
* Enable cpplint (`#144 <https://github.com/swri-robotics/gps_umd/issues/144>`_)
* Add BSD license headers and enable ament_copyright (`#143 <https://github.com/swri-robotics/gps_umd/issues/143>`_)
* Reformat C++ with ament_uncrustify and enable uncrustify (`#142 <https://github.com/swri-robotics/gps_umd/issues/142>`_)
* Enable flake8 and pep257 (`#141 <https://github.com/swri-robotics/gps_umd/issues/141>`_)
* Add ament_lint_auto and pre-commit, enable xmllint and lint_cmake (`#140 <https://github.com/swri-robotics/gps_umd/issues/140>`_)
* Cleaning up build dependencies, versions, scope, etc. (`#137 <https://github.com/swri-robotics/gps_umd/issues/137>`_)
* Add option to launch as a managed lifecycle node (`#136 <https://github.com/swri-robotics/gps_umd/issues/136>`_)
* Marking covariance as UNKNOWN when value is NaN (`#134 <https://github.com/swri-robotics/gps_umd/issues/134>`_)
* Adding raw GPSd logging (`#133 <https://github.com/swri-robotics/gps_umd/issues/133>`_)
* Contributors: David Anthony

3.1.1 (2026-08-15)
------------------
* Improved check for constant definition, and adding dependency on pkg-config to find gpsd (`#128 <https://github.com/swri-robotics/gps_umd/issues/128>`_)
* Contributors: David Anthony

3.1.0 (2026-07-22)
------------------
* Cleaning up unreachable code from include guards (`#125 <https://github.com/swri-robotics/gps_umd/issues/125>`_)
* Added user ability to override correction source (`#124 <https://github.com/swri-robotics/gps_umd/issues/124>`_)
  * Adding flag to override augmentation source of corrections
  * Adding parameters to readme. Also making sure the default yaml and code defaults match each other
* Implement Version Specific GPSd Parsers (`#120 <https://github.com/swri-robotics/gps_umd/issues/120>`_)
  * Implementing parsing functionality as version specific parsers rather than conditionally compiling code.
  ---------
  Co-authored-by: DangitBen <30333928+DangitBen@users.noreply.github.com>
* Contributors: David Anthony

2.2.0 (2026-07-08)
------------------
* gpsd_client: fix GPS status mapping and satellite PRN reporting (`#119 <https://github.com/swri-robotics/gps_umd/issues/119>`_)
  Restore corrected-fix status handling that was accidentally broken during
  the gpsd API 10 migration.  The DGPS/SBAS/RTK status checks now have real
  bodies again and update GPSFix.status.status instead of falling through to
  the next statement.  This allows GPSFix to report SBAS, DGPS, RTK fixed,
  and RTK float states instead of always publishing a plain fix.
  Update NavSatFix status handling to use fix mode as the validity gate and
  gpsd status as the correction-quality qualifier.  This prevents valid 2D/3D
  fixes with unrecognized or newer gpsd status values from being reported as
  NO_FIX, while still mapping SBAS/DGPS/RTK corrections to the closest
  NavSatStatus values.
  Fix satellite_used_prn population for newer gpsd APIs by collecting the PRN
  from each used skyview entry.  The previous code stored the boolean "used"
  flag instead of the satellite PRN and assumed the first satellites_used
  skyview entries were the used satellites.
  Also harden startup by avoiding timer creation when gpsd fails to open and
  guarding against invalid publish_rate values before computing the timer
  period.
* Contributors: engnfrc

2.1.2 (2026-03-13)
------------------
* Fixing time conversion (`#117 <https://github.com/swri-robotics/gps_umd/issues/117>`_)
* Contributors: David Anthony

2.1.1 (2025-07-07)
------------------

2.1.0 (2025-05-27)
------------------
* Update deprecated call to ament_target_dependencies (`#110 <https://github.com/swri-robotics/gps_umd/issues/110>`_)
* Contributors: David V. Lu!!, David Anthony

2.0.5 (2025-05-20)
------------------
* Removing all ament_target_dependencies() calls (`#111 <https://github.com/swri-robotics/gps_umd/issues/111>`_)
* Changing hard coded default port value and improving string allocation (`#101 <https://github.com/swri-robotics/gps_umd/issues/101>`_)
* Updating package search (`#99 <https://github.com/swri-robotics/gps_umd/issues/99>`_)
  * Updating package search
  * Removing pkg_check_modules call
* Check mode Field (`#100 <https://github.com/swri-robotics/gps_umd/issues/100>`_)
  * Switching to use mode of fix instead of status to be more robust to changes in API
  * Making altitude NaN if in 2D fix mode
* Port of https://github.com/swri-robotics/gps_umd/pull/74 (`#98 <https://github.com/swri-robotics/gps_umd/issues/98>`_)
* Contributors: David Anthony

2.0.4 (2024-05-07)
------------------
* Fix queue build up issue in gpsd_client (`#89 <https://github.com/swri-robotics/gps_umd/issues/89>`_)
* Updating CI process (`#85 <https://github.com/swri-robotics/gps_umd/issues/85>`_)
* Contributors: David Anthony, Erik Botö

2.0.3 (2023-09-06)
------------------
* Fix uninitialized parameter exception in gpsd_client (`#83 <https://github.com/swri-robotics/gps_umd/issues/83>`_)
* Contributors: Erik Botö

2.0.2 (2023-06-23)
------------------
* declare host and port parameters (`#80 <https://github.com/swri-robotics/gps_umd/issues/80>`_)
* Contributors: Adam Aposhian

2.0.1 (2023-06-08)
------------------

1.0.7 (2023-04-04)
------------------

1.0.6 (2023-04-04)
------------------

1.0.5 (2022-08-30)
------------------
* Cleaner shutdown after unload
* Fix build issues with gpsd 3.21 and 3.23
* Fixing build warnings about deprecated API. DISTRIBUTION A. Approved for public release; distribution unlimited. OPSEC `#4584 <https://github.com/swri-robotics/gps_umd/issues/4584>`_ (`#61 <https://github.com/swri-robotics/gps_umd/issues/61>`_)
* Adding debug message to help diagnose failures (`#60 <https://github.com/swri-robotics/gps_umd/issues/60>`_)
* User configurable publish rate (`#58 <https://github.com/swri-robotics/gps_umd/issues/58>`_)
 * Add demo launch file
* Fix ros2 component topics (`#46 <https://github.com/swri-robotics/gps_umd/issues/46>`_)
* Contributors: Dave Mohamad, David Anthony, Philip Cheney

1.0.4 (2020-08-14)
------------------

1.0.3 (2020-06-10)
------------------
* Foxy support (`#29 <https://github.com/swri-robotics/gps_umd/issues/29>`_)
* Contributors: P. J. Reed

1.0.2 (2020-03-05)
------------------
* Fix for gpsd-3.19 compatibility (`#26 <https://github.com/swri-robotics/gps_umd/issues/26>`_)
* Contributors: P. J. Reed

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
* Add include for <cmath> in gpsd_client
* Add parameter to set frame_id.
* Contributors: Kris Kozak, P. J. Reed

0.1.9 (2017-05-08)
------------------

0.1.8 (2016-10-31)
------------------
* Use pre-processor defines to handle different libgps API versions
  Fixes `#1 <https://github.com/swri-robotics/gps_umd/issues/1>`_
* Contributors: P. J. Reed

0.1.7 (2014-05-08)
------------------
* Fix a segfault when there is no GPS fix: time will be NaN which causes the ROS timestamp message to throw a Boost rounding exception.
* Contributors: Stuart Alldritt

0.1.6
-----
* Initial catkin release
