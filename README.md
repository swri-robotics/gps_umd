gps_umd
=======

This package contains messages for representing data from GPS devices and algorithms for manipulating it. It uses GPSd as the underlying method of reading data from GPS receivers.

GPSd Integration and Usage
--------------------------

By default, this package is built against the version of GPSd shipped with the Linux distribution the underlying ROS 2 software is built against. However, the `gps_umd` package supports building against arbitrary versions of GPSd and matching its behavior to the GPSd API version supplied by the library.

Depending on the GPS receiver, GPSd is capable of providing a great deal of information. By default, the package publishes a condensed version of this data as a `gps_msgs/GPSFix` message. Alternatively, the information may be published as a standard ROS 2 `sensor_msgs/NavSatFix` message. These messages provide the localization and error estimates that most robots need to operate in most conditions.

`gps_umd` can also publish the entire set of information provided by GPSd. These messages are in the `gps_msgs` package and published as `GPSDRaw<MAJOR>v<MINOR>` types, where `<MAJOR>` and `<MINOR>` correspond to the GPSd API version that provides the information. The [GPSd Parsers](#gpsd-parsers) table under Build Status lists the currently supported set of GPSd and API versions the system is built and tested against.

Three GPSd API versions are not matched to a GPSd version. These GPSd versions are given as their commit hash instead. To add more versions of the GPSd API, see: [docs/adding-a-gpsd-api-version.md](docs/adding-a-gpsd-api-version.md).

Packages
--------

Each package's README covers its nodes, topics and parameters.

Package | Description
:------ | :----------
[`gpsd_client`](gpsd_client/README.md) | Connects to a GPSd server and publishes its fixes as `sensor_msgs/NavSatFix` and `gps_msgs/GPSFix`, and optionally everything else GPSd reports. Runs as a plain or a managed (lifecycle) node.
[`gps_msgs`](gps_msgs/README.md) | `GPSFix` and `GPSStatus`, and the `GPSDRaw<MAJOR>v<MINOR>` and `GPSDJson` messages mirroring GPSd's data.
[`gps_tools`](gps_tools/README.md) | Translates between `NavSatFix` and `GPSFix`, live or in recorded bags, and converts fixes to and from UTM odometry.
[`gps_umd`](gps_umd/README.md) | Metapackage that installs the others.

To get started:

```bash
ros2 launch gpsd_client gpsd_client-launch.py
```

Further Documentation
---------------------

* [docs/gpsd-raw-message-structure.md](docs/gpsd-raw-message-structure.md): message layout and what changes between API versions
* [docs/gpsd-quirks.md](docs/gpsd-quirks.md): GPSd behaviours worth knowing before subscribing
* [docs/adding-a-gpsd-api-version.md](docs/adding-a-gpsd-api-version.md): adding support for a new GPSd API version

Disclaimer
------------
This project is not affiliated with the GPSd project. `gps_umd` utilizes the GPSd library as an interface to GPS receivers but is not a part of the GPSd project itself.

Build Status
------------

### GPSd Parsers

[![GPSd generator](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_generator.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_generator.yml)

| API | GPSd revision | Message | Status |
|---|---|---|---|
| **9.0** | `3.20` | `GPSDRaw9v0` | [![GPSd API 9.0](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_9v0.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_9v0.yml) |
| **9.1** | `e5279ef52` *(unreleased)* | `GPSDRaw9v1` | [![GPSd API 9.1](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_9v1.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_9v1.yml) |
| **10.0** | `3.21` | `GPSDRaw10v0` | [![GPSd API 10.0](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_10v0.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_10v0.yml) |
| **10.1** | `42f816d59` *(unreleased)* | `GPSDRaw10v1` | [![GPSd API 10.1](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_10v1.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_10v1.yml) |
| **11.0** | `3.22` | `GPSDRaw11v0` | [![GPSd API 11.0](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_11v0.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_11v0.yml) |
| **12.0** | `3.23.1` | `GPSDRaw12v0` | [![GPSd API 12.0](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_12v0.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_12v0.yml) |
| **13.0** | `264e808c6` *(unreleased)* | `GPSDRaw13v0` | [![GPSd API 13.0](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_13v0.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_13v0.yml) |
| **14.0** | `3.26.1` | `GPSDRaw14v0` | [![GPSd API 14.0](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_14v0.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_14v0.yml) |
| **16.0** | `3.27.3` | `GPSDRaw16v0` | [![GPSd API 16.0](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_16v0.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_16v0.yml) |
| **16.1** | `3.27.5` | `GPSDRaw16v1` | [![GPSd API 16.1](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_16v1.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/actions/workflows/gpsd_api_16v1.yml) |

### Branches

&nbsp; | **Humble** | **Jazzy** | **Kilted** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---: | :---:
Branch | [`humble`](https://github.com/swri-robotics/gps_umd/tree/ros2-devel) | [`jazzy`](https://github.com/swri-robotics/gps_umd/tree/ros2-devel) | [`kilted`](https://github.com/swri-robotics/gps_umd/tree/ros2-devel) | [`lyrical`](https://github.com/swri-robotics/gps_umd/tree/ros2-devel) | [`rolling`](https://github.com/swri-robotics/gps_umd/tree/ros2-devel)

### Released Versions

&nbsp; | **Humble** | **Jazzy** | **Kilted** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---: | :---:
Version | [![ROS2 Humble](https://img.shields.io/ros/v/humble/gps_umd.svg?style=flat-square)](https://index.ros.org/r/gps_umd/#humble) | [![ROS2 Jazzy](https://img.shields.io/ros/v/jazzy/gps_umd.svg?style=flat-square)](https://index.ros.org/r/gps_umd/#jazzy) | [![ROS2 Kilted](https://img.shields.io/ros/v/kilted/gps_umd.svg?style=flat-square)](https://index.ros.org/r/gps_umd/#kilted) | [![ROS2 Lyrical](https://img.shields.io/ros/v/lyrical/gps_umd.svg?style=flat-square)](https://index.ros.org/r/gps_umd/#lyrical) | [![ROS2 Rolling](https://img.shields.io/ros/v/rolling/gps_umd.svg?style=flat-square)](https://index.ros.org/r/gps_umd/#rolling)

### CI

&nbsp; | **Humble** | **Jazzy** | **Kilted** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---: | :---:
GitHub Actions | [![CI](https://github.com/swri-robotics/gps_umd/actions/workflows/humble.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/.github/workflows/humble.yml) | [![CI](https://github.com/swri-robotics/gps_umd/actions/workflows/jazzy.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/.github/workflows/jazzy.yml) | [![CI](https://github.com/swri-robotics/gps_umd/actions/workflows/kilted.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/.github/workflows/kilted.yml) | [![CI](https://github.com/swri-robotics/gps_umd/actions/workflows/lyrical.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/.github/workflows/lyrical.yml) | [![CI](https://github.com/swri-robotics/gps_umd/actions/workflows/rolling.yml/badge.svg?branch=ros2-devel)](https://github.com/swri-robotics/gps_umd/blob/ros2-devel/.github/workflows/rolling.yml)

### amd64 dev

&nbsp; | **Humble** | **Jazzy** | **Kilted** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---: | :---:
[`gps_umd`](https://github.com/swri-robotics/gps_umd) | [![dev](https://build.ros2.org/buildStatus/icon?job=Hdev__gps_umd__ubuntu_jammy_amd64)](https://build.ros2.org/job/Hdev__gps_umd__ubuntu_jammy_amd64/) | [![dev](https://build.ros2.org/buildStatus/icon?job=Jdev__gps_umd__ubuntu_noble_amd64)](https://build.ros2.org/job/Jdev__gps_umd__ubuntu_noble_amd64/) | [![dev](https://build.ros2.org/buildStatus/icon?job=Kdev__gps_umd__ubuntu_noble_amd64)](https://build.ros2.org/job/Kdev__gps_umd__ubuntu_noble_amd64/) | [![dev](https://build.ros2.org/buildStatus/icon?job=Ldev__gps_umd__ubuntu_resolute_amd64)](https://build.ros2.org/job/Ldev__gps_umd__ubuntu_resolute_amd64/) | [![dev](https://build.ros2.org/buildStatus/icon?job=Rdev__gps_umd__ubuntu_resolute_amd64)](https://build.ros2.org/job/Rdev__gps_umd__ubuntu_resolute_amd64/)

### amd64 bin

Package | **Humble** | **Jazzy** | **Kilted** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---: | :---:
[`gps_msgs`](https://index.ros.org/p/gps_msgs/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_uJ64__gps_msgs__ubuntu_jammy_amd64__binary)](https://build.ros2.org/job/Hbin_uJ64__gps_msgs__ubuntu_jammy_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_uN64__gps_msgs__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Jbin_uN64__gps_msgs__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Kbin_uN64__gps_msgs__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Kbin_uN64__gps_msgs__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_uR64__gps_msgs__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Lbin_uR64__gps_msgs__ubuntu_resolute_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_uR64__gps_msgs__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Rbin_uR64__gps_msgs__ubuntu_resolute_amd64__binary/)
[`gps_tools`](https://index.ros.org/p/gps_tools/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_uJ64__gps_tools__ubuntu_jammy_amd64__binary)](https://build.ros2.org/job/Hbin_uJ64__gps_tools__ubuntu_jammy_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_uN64__gps_tools__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Jbin_uN64__gps_tools__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Kbin_uN64__gps_tools__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Kbin_uN64__gps_tools__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_uR64__gps_tools__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Lbin_uR64__gps_tools__ubuntu_resolute_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_uR64__gps_tools__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Rbin_uR64__gps_tools__ubuntu_resolute_amd64__binary/)
[`gpsd_client`](https://index.ros.org/p/gpsd_client/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_uJ64__gpsd_client__ubuntu_jammy_amd64__binary)](https://build.ros2.org/job/Hbin_uJ64__gpsd_client__ubuntu_jammy_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_uN64__gpsd_client__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Jbin_uN64__gpsd_client__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Kbin_uN64__gpsd_client__ubuntu_noble_amd64__binary)](https://build.ros2.org/job/Kbin_uN64__gpsd_client__ubuntu_noble_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_uR64__gpsd_client__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Lbin_uR64__gpsd_client__ubuntu_resolute_amd64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_uR64__gpsd_client__ubuntu_resolute_amd64__binary)](https://build.ros2.org/job/Rbin_uR64__gpsd_client__ubuntu_resolute_amd64__binary/)

### arm64 bin

Package | **Humble** | **Jazzy** | **Kilted** | **Lyrical** | **Rolling**
:--- | :---: | :---: | :---: | :---: | :---:
[`gps_msgs`](https://index.ros.org/p/gps_msgs/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_ujv8_uJv8__gps_msgs__ubuntu_jammy_arm64__binary)](https://build.ros2.org/job/Hbin_ujv8_uJv8__gps_msgs__ubuntu_jammy_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_unv8_uNv8__gps_msgs__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Jbin_unv8_uNv8__gps_msgs__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Kbin_unv8_uNv8__gps_msgs__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Kbin_unv8_uNv8__gps_msgs__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_armv8_uRv8__gps_msgs__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Lbin_armv8_uRv8__gps_msgs__ubuntu_resolute_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_unv8_uRv8__gps_msgs__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Rbin_unv8_uRv8__gps_msgs__ubuntu_resolute_arm64__binary/)
[`gps_tools`](https://index.ros.org/p/gps_tools/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_ujv8_uJv8__gps_tools__ubuntu_jammy_arm64__binary)](https://build.ros2.org/job/Hbin_ujv8_uJv8__gps_tools__ubuntu_jammy_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_unv8_uNv8__gps_tools__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Jbin_unv8_uNv8__gps_tools__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Kbin_unv8_uNv8__gps_tools__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Kbin_unv8_uNv8__gps_tools__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_armv8_uRv8__gps_tools__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Lbin_armv8_uRv8__gps_tools__ubuntu_resolute_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_unv8_uRv8__gps_tools__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Rbin_unv8_uRv8__gps_tools__ubuntu_resolute_arm64__binary/)
[`gpsd_client`](https://index.ros.org/p/gpsd_client/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Hbin_ujv8_uJv8__gpsd_client__ubuntu_jammy_arm64__binary)](https://build.ros2.org/job/Hbin_ujv8_uJv8__gpsd_client__ubuntu_jammy_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Jbin_unv8_uNv8__gpsd_client__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Jbin_unv8_uNv8__gpsd_client__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Kbin_unv8_uNv8__gpsd_client__ubuntu_noble_arm64__binary)](https://build.ros2.org/job/Kbin_unv8_uNv8__gpsd_client__ubuntu_noble_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Lbin_armv8_uRv8__gpsd_client__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Lbin_armv8_uRv8__gpsd_client__ubuntu_resolute_arm64__binary/) | [![bin](https://build.ros2.org/buildStatus/icon?job=Rbin_unv8_uRv8__gpsd_client__ubuntu_resolute_arm64__binary)](https://build.ros2.org/job/Rbin_unv8_uRv8__gpsd_client__ubuntu_resolute_arm64__binary/)
