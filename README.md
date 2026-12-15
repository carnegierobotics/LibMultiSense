# LibMultiSense

[![codecov](https://codecov.io/gh/carnegierobotics/LibMultiSense/branch/master/graph/badge.svg)](https://codecov.io/gh/carnegierobotics/LibMultiSense)

LibMultiSense is a C++ and Python library designed to simplify interaction with the MultiSense S family of stereo
sensors developed by Carnegie Robotics. It provides a comprehensive, easy-to-use API for capturing and processing
stereo sensor data an generating depth images, color images, and 3D point clouds.

**Official product page:** [Carnegie Robotics MultiSense Products](https://carnegierobotics.com/products)

**Detailed documentation:** [LibMultiSense Documentation](https://docs.carnegierobotics.com/docs/software/libmultisense.html)

LibMultiSense was recently refactored to have a new API. The following examples in the README all assume the user
is using the new API. To build with the new API, the following CMake arguments should be set.

    -DBUILD_LEGACY_API=0FF

The README for the Legacy API can be found [here](source/Legacy/README.md).

The LibMultiSense C++ and Python library has been tested with the following operating systems

- Ubuntu
    - 20.04
    - 22.04
    - 24.04
 - MacOS Sequoia
 - Windows 11

## Table of Contents

- [Client Networking Prerequisite](#client-networking-prerequisite)
- [Quickstart Guide](#quickstart-guide)
  - [Python](#python)
  - [C++](#c)
- [Optional Dependencies](#optional-dependencies)
  - [OpenCV](#opencv)
  - [nlohmann_json](#nlohmann_json)
  - [pybind11](#pybind11)
  - [googletest](#googletest)
  - [SIMD Color Conversion](#simd-color-conversion)
- [Installation](#installation)
  - [Linux](#linux)
    - [Python](#python-1)
    - [C++](#c-1)
  - [MacOS](#macos)
    - [Python](#python-2)
    - [C++](#c-2)
  - [Windows](#windows)
    - [Python](#python-3)
    - [C++](#c-3)
- [CMake Project Integration](#cmake-project-integration)
  - [Local Installation](#local-installation)
  - [Git Submodule](#git-submodule)
- [Documentation](#documentation)
- [Support](#support)
- [Wireshark Plugin](#wireshark-plugin)
- [Camera Configuration](#camera-configuration)
  - [Python](#python-4)
  - [C++](#c-4)
- [One-Time Requests](#one-time-requests)
  - [Python](#python-5)
  - [C++](#c-5)
- [Point Cloud Generation](#point-cloud-generation)
  - [Python](#python-6)
  - [C++](#c-6)
- [Depth Image Generation](#depth-image-generation)
  - [Python](#python-7)
  - [C++](#c-7)
- [Color Image Generation](#color-image-generation)
  - [Python](#python-8)
  - [C++](#c-8)
- [Lighting Control](#lighting-control)
  - [Python](#python-9)
  - [C++](#c-9)
- [IMU Data Streaming](#imu-data-streaming)
  - [Python](#python-10)
  - [C++](#c-10)
- [Query Camera Calibration](#query-camera-calibration)
  - [Python](#python-11)
  - [C++](#c-11)
- [Secondary Applications](#secondary-applications)
  - [Python](#python-12)
  - [C++](#c-12)
- [Feature Rendering](#feature-rendering)
  - [Python](#python-13)
  - [C++](#c-13)

## Client Networking Prerequisite

The MultiSense comes preconfigured with a static 10.66.171.21 IP address with a /24 subnet. To connect to the
MultiSense, a client machine must be updated with an IP address on the 10.66.171 subnet.

Please see the [host network configuration](https://docs.carnegierobotics.com/network/network.html) for details
on how to set a client machine's IP address and MTU.


##  Quickstart Guide

Below are minimal examples demonstrating basic usage of LibMultiSense to capture rectified images from the camera.

Before running the examples make sure [LibMultiSense is installed](#Installation), and your machines network is
[properly configured](#client-networking-prerequisite).

For new users, it's recommended to start with the Python version of LibMultiSense. After installing the `libmultisense` package,
several command-line utilities are automatically installed and can be run directly from your terminal:

- `multisense_device_info_utility`: Display information about a connected MultiSense device.
- `multisense_save_image_utility`: Save images (rectified, color, depth) from the camera to disk.
- `multisense_point_cloud_utility`: Generate and save 3D point clouds in `.ply` format.
- `multisense_version_info_utility`: Show firmware and hardware version information.
- `multisense_change_ip_utility`: Update the network configuration of a MultiSense device.
- `multisense_image_cal_utility`: Query or set the intrinsic and extrinsic calibration of the MultiSense device.
- `multisense_multi_channel_utility`: Synchronize outputs from multiple MultiSense devices (requires PTP synchronization).
- `multisense_ptp_utility`: Check the current PTP sync of the MultiSense device.
- `multisense_rectified_focal_length_utility`: Update the focal length of the rectified image used to compute disparity.
- `multisense_feature_detector_utility`: Display a live feed of detected features on the left rectified image.
- `multisense_thermal_utility`: Read thermal frame groups from the thermal secondary application.
- `multisense_thermal_cal_utility`: Manage per-imager thermal calibrations.

Example usage:
```bash
multisense_device_info_utility --ip_address 10.66.171.21
```

### Python

Install the LibMultiSenes python client and OpenCV dependency via

```
pip install libmultisense opencv-python
```

```python
import libmultisense as lms
import cv2

channel_config = lms.ChannelConfig()
channel_config.ip_address = "10.66.171.21"
with lms.Channel.create(channel_config) as channel:
    channel.start_streams([lms.DataSource.LEFT_RECTIFIED_RAW, lms.DataSource.RIGHT_RECTIFIED_RAW])

    while True:
        frame = channel.get_next_image_frame()
        if frame:
            for source, image in frame.images.items():
                cv2.imwrite(str(source) + ".png", image.as_array)
```

### C++

```c++
#include <MultiSense/MultiSenseChannel.hh>
#include <MultiSense/MultiSenseUtilities.hh>

namespace lms = multisense;

int main()
{
    const auto channel = lms::Channel::create(lms::Channel::Config{"10.66.171.21"});
    channel->start_streams({lms::DataSource::LEFT_RECTIFIED_RAW, lms::DataSource::RIGHT_RECTIFIED_RAW});

    while(true)
    {
        if (const auto image_frame = channel->get_next_image_frame(); image_frame)
        {
            for (const auto &[source, image]: image_frame->images)
            {
                const auto path = std::to_string(image_frame->frame_id) +  "_" +
                                  std::to_string(static_cast<int>(source)) + ".png";
                lms::write_image(image, path);
            }
        }
    }
    return 0;
}
```

---

## Optional Dependencies When Building From Source

### OpenCV

LibMultiSense optionally has OpenCV utility functions to make the LibMultiSense client API easier to integrate
with existing systems. To build the OpenCV helpers the following CMake argument should be set

    -DBUILD_OPENCV=ON

This will require a system installation of OpenCV, or an installation which can be pointed to with CMake's
`CMAKE_PREFIX_PATH` argument

### nlohmann json

LibMultiSense optionally uses nlohmann_json for serialization of base LibMultiSense types. To build the
nlohmann_json serialization helpers the following CMake argument should be set

    -DBUILD_JSON_SERIALIZATION=ON

This will require a system installation of nlohmann_json, or an installation which can be pointed to with CMake's
`CMAKE_PREFIX_PATH` argument

### pybind11

LibMultiSense optionally uses pybind11 to generate python bindings for the C++ API. To build the pybind11 python
bindings the following CMake argument should be set

    -DBUILD_PYTHON_BINDINGS=ON

This will require a system installation of pybind11, or an installation which can be pointed to with CMake's
`CMAKE_PREFIX_PATH` argument

### googletest

LibMultiSense optionally uses googletest for unit testing the C++ API. To build the googletest unit tests
the following CMake argument should be set

    -DBUILD_TESTS=ON

This will require a system installation of googletest, or an installation which can be pointed to with CMake's
`CMAKE_PREFIX_PATH` argument

### SIMD Color Conversion

The modern API can optionally accelerate `create_bgr_from_ycbcr420` and `create_bgr_image`
with AVX2. Enable it when configuring the library:

```bash
cmake -S . -B build -DBUILD_LEGACY_API=OFF -DBUILD_SIMD=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
```

`BUILD_SIMD` defaults to `OFF` and requires no additional dependencies. When enabled
on a supported x86 compiler/target, the library checks CPU and operating-system AVX support once
at runtime. It uses AVX2 when available and the scalar implementation otherwise. Unsupported
targets or toolchains also build with the scalar implementation. The option does not affect the
legacy API.

Only the specialized conversion kernel is compiled with AVX2 instructions; the rest of the library
keeps its baseline instruction set. Do not add global `-mavx2`, `/arch:AVX2`, or `-march=native`
flags when building a binary intended for older CPUs. The conversion retains the current color
coefficients, truncation, BGR layout, and public API. Python bindings use the same selection when
built against a library configured with this option.

### Code Coverage

LibMultiSense supports generating unit test coverage reports using `lcov` and `genhtml`.
To enable coverage instrumentation, set the following CMake argument:

    -DENABLE_COVERAGE=ON

Once enabled, you can generate the coverage report by running:

```bash
make coverage
```

The report will be generated in `build/coverage_report/index.html`. This requires `lcov` and `genhtml` to be installed on the system and is supported on Linux with GCC or Clang.

---

## Installation

### Linux

#### Python

##### PyPi (Recommended)

The following command installs/updates to the latest version of the LibMultisense Python API:

```
pip install --upgrade libmultisense
```

To avoid conflicts with other Python packages, it's recommended to utilize 
[venv](https://docs.python.org/3/library/venv.html) to isolate dependency installations.

##### From Source

LibMultiSense uses pybind11 to generate Python bindings for the base LibMultiSense API. These bindings can be
installed via pip into a Python virtual environment or a local Python project.

To install the LibMultiSense Python bindings

    > sudo apt install build-essential pybind11-dev nlohmann-json3-dev

    > git clone https://github.com/carnegierobotics/LibMultiSense.git
    > cd LibMultiSense
    > pip install .

#### C++

LibMultiSense uses CMake for its build system.

To build the standalone LibMultiSense library and demonstration applications.

    # Note this only needs to be run once before building
    > sudo apt install build-essential nlohmann-json3-dev

    > git clone https://github.com/carnegierobotics/LibMultiSense.git
    > cd LibMultiSense
    > mkdir build
    > cd build && cmake -DBUILD_LEGACY_API=OFF -DBUILD_JSON_SERIALIZATION=ON -DCMAKE_INSTALL_PREFIX=../install ..
    > make install
    > cd ../install

To build the standalone LibMultiSense library without the demonstration applications,
set the cmake variable `-DMULTISENSE_BUILD_UTILITIES=OFF`

---

### MacOS

#### Python

##### PyPi (Recommended)

The following command installs/updates to the latest version of the LibMultisense Python API:

```
pip install --upgrade libmultisense
```

To avoid conflicts with other Python packages, it's recommended to utilize 
[venv](https://docs.python.org/3/library/venv.html) to isolate dependency installations.

##### From Source

LibMultiSense uses pybind11 to generate Python bindings for the base LibMultiSense API. These bindings can be
installed via pip into a Python virtual environment or a local Python project.

To install the LibMultiSense Python bindings

    > brew install pybind11 nlohmann-json

    > git clone https://github.com/carnegierobotics/LibMultiSense.git
    > cd LibMultiSense
    > pip install .

#### C++

LibMultiSense uses CMake for its build system.

To build the standalone LibMultiSense library and demonstration applications.

    # Note this only needs to be run once before building
    > brew install nlohmann-json

    > git clone https://github.com/carnegierobotics/LibMultiSense.git
    > cd LibMultiSense
    > mkdir build
    > cd build && cmake -DBUILD_LEGACY_API=OFF -DBUILD_JSON_SERIALIZATION=ON -DCMAKE_INSTALL_PREFIX=../install ..
    > make install
    > cd ../install

To build the standalone LibMultiSense library without the demonstration applications,
set the cmake variable `-DMULTISENSE_BUILD_UTILITIES=OFF`

---

### Windows

#### Python

##### PyPi (Recommended)

The following command installs/updates to the latest version of the LibMultisense Python API.

After installing Python via the Microsoft Store execute the following command in a Powershell terminal

```
pip install --upgrade libmultisense
```

To avoid conflicts with other Python packages, it's recommended to utilize
[venv](https://docs.python.org/3/library/venv.html) to isolate dependency installations.

##### From Source

LibMultiSense uses pybind11 to generate Python bindings for the base LibMultiSense API. These bindings can be
installed via pip into a Python virtual environment or a local Python project. To ensure Windows has the proper build
tools installed, please install Microsoft Visual Studio with the C++ and CMake extensions.

Note you will need to have a version of Python installed on your Windows system. This was tested with
Python 3.9 installed via the Microsoft Store on Windows 11.

To install the LibMultiSense Python bindings open a powershell terminal and execute the following commands

    > git clone https://github.com/carnegierobotics/LibMultiSense.git
    > cd LibMultiSense
    > git clone https://github.com/microsoft/vcpkg.git
    > ./vcpkg/bootstrap-vcpkg.bat

    > $Env:VCPKG_ROOT = ./vcpkg

    > pip install .

#### C++

LibMultiSense uses CMake and vcpkg to build the LibMultiSense library. To ensure Windows has the proper build
tools installed, please install Microsoft Visual Studio with the C++ and CMake extensions.

Open a powershell terminal and execute the following commands:

    > git clone https://github.com/carnegierobotics/LibMultiSense.git
    > cd LibMultiSense
    > git clone https://github.com/microsoft/vcpkg.git
    > ./vcpkg/bootstrap-vcpkg.bat

    > $Env:VCPKG_ROOT = ./vcpkg

    > cmake --build build --config Release --target install

---

### CMake Project Integration

Integrating LibMultiSense into an existing CMake project is easy. There are two
primary methods for integration: a local install on your system, or a submodule
clone within your repository

#### Local Installation

LibMultiSense is installed on your system (i.e. in a location like /opt/multisense)

    find_package(MultiSense)
    target_link_libraries(<your-library-or-binary> MultiSense)

When running CMake, make sure to specify the location of the LibMultiSense install
via `-DCMAKE_PREFIX_PATH`

#### Git Submodule

Clone the LibMultiSense repository into the existing project's source tree.
In the main CMakeLists.txt file of the project, add the following lines:

     include_directories(LibMultiSense/source/LibMultiSense)
     add_subdirectory(LibMultiSense/source/LibMultiSense)

---

## Documentation

Documentation of high-level LibMultiSense concepts can be found
[here](https://docs.carnegierobotics.com/docs/software/libmultisense.html)

Doxygen documentation can be built for LibMultisense by running the Doxygen
configuration file located in the docs directory

    > cd LibMultiSense/docs
    > doxygen Doxyfile

HTML and LaTex documentation will be generated in the docs directory.

Usage examples are included in the Doxygen documentation.

---

## Support

To report an issue with this library or request a new feature,
please use the [GitHub issues system](https://github.com/carnegierobotics/LibMultiSense/issues)

For product support, please see the [support section of our website](https://carnegierobotics.com/support)
Individual support requests can be created in our [support portal](https://carnegierobotics.com/submitaticket)

## Wireshark Plugin

A Wireshark Lua dissector is provided in the `wireshark` directory to help analyze MultiSense network traffic on UDP port 9001.

### Installation

To install the plugin:

#### Linux

Copy the plugin to your personal Wireshark plugins directory:

```bash
mkdir -p ~/.local/lib/wireshark/plugins
cp wireshark/multisense.lua ~/.local/lib/wireshark/plugins/
```

#### Windows

Copy `wireshark/multisense.lua` to `%APPDATA%\Wireshark\plugins`.

#### MacOS

Copy `wireshark/multisense.lua` to `~/.config/wireshark/plugins`.

#### Manual Loading

Alternatively, you can load the plugin manually when starting Wireshark:

```bash
wireshark -X lua_script:wireshark/multisense.lua
```

---

## Camera Configuration

Camera settings like resolution, exposure, FPS, gain, gamma, and white balance can be configured
via the LibMultiSense `image::Config`

### Python

```python
import libmultisense as lms
import cv2

def main():
    channel_config = lms.ChannelConfig()
    channel_config.ip_address = "10.66.171.21"

    with lms.Channel.create(channel_config) as channel:
        if not channel:
            print("Invalid channel")
            exit(1)

        config = channel.get_config()
        config.frames_per_second = 10.0
        config.width = 960
        config.height = 600
        config.disparities = lms.MaxDisparities.D256
        config.image_config.auto_exposure_enabled = True
        config.image_config.gamma = 2.2
        if channel.set_config(config) != lms.Status.OK:
            print("Cannot set configuration")
            exit(1)

if __name__ == "__main__":
    main()
```

### C++

```c++
#include <iostream>

#include <MultiSense/MultiSenseChannel.hh>
#include <MultiSense/MultiSenseUtilities.hh>
#include <MultiSense/MultiSenseUtilities.hh>

namespace lms = multisense;

int main(int argc, char** argv)
{
    const auto channel = lms::Channel::create(lms::Channel::Config{"10.66.171.21"});
    if (!channel)
    {
        std::cerr << "Failed to create channel" << std::endl;;
        return 1;
    }

    auto config = channel->get_config();
    config.frames_per_second = 10.0;
    config.width = 960;
    config.height = 600;
    config.disparities = lms::MultiSenseConfig::MaxDisparities::D256;
    config.image_config.auto_exposure_enabled = true;
    config.image_config.gamma = 2.2;
    if (const auto status = channel->set_config(config); status != lms::Status::OK)
    {
        std::cerr << "Cannot set config" << std::endl;
        return 1;
    }

    return 0;
}
```
---

## One-Time Requests

The API separates four kinds of camera data:

| Type | Purpose | Channel operation |
| --- | --- | --- |
| `MultiSenseInfo` | Static device information and capabilities | `get_info()` |
| `MultiSenseStatus` | Dynamic operating state | `get_system_status()` |
| `MultiSenseConfig` | Persistent settings controlled by the user | `get_config()`, `set_config()` |
| `MultiSenseRequest` | One-time actions requested by the user | `send_request()` |

`MultiSenseRequest` contains optional request groups. An empty request performs
no actions. Its nested `ShutterRequest` selects `CALIBRATE`, `DELAY`, or `RESUME`;
other request groups can be added alongside `shutter` as needed. Requests are
never stored as camera configuration or automatically replayed by config updates.
Sending the same request object again asks for a new action; transport retries
retain the identity of the original send. `Status::OK` acknowledges acceptance,
not completion. Use status to observe the camera's dynamic state.

The examples below connect to the camera, submit a five-second delay request,
check the response, and print its calibration status. Change `DELAY` to
`CALIBRATE` or `RESUME` to issue either of the other shutter actions.

### Python

```python
from datetime import timedelta
import sys

import libmultisense as lms


def main():
    channel_config = lms.ChannelConfig()
    channel_config.ip_address = "10.66.171.21"

    try:
        with lms.Channel.create(channel_config) as channel:
            if not channel:
                print("Failed to create channel", file=sys.stderr)
                return 1

            ShutterRequest = lms.MultiSenseRequest.ShutterRequest
            shutter = ShutterRequest()
            shutter.action = ShutterRequest.Action.DELAY
            shutter.delay = timedelta(seconds=5)

            request = lms.MultiSenseRequest()
            request.shutter = shutter
            result = channel.send_request(request)
            if result != lms.Status.OK:
                print(f"Cannot send shutter request: {result}", file=sys.stderr)
                return 1

            status = channel.get_system_status()
            if status is None:
                print("Cannot query camera status", file=sys.stderr)
                return 1

            print("Calibration required:", status.camera.calibration_required)
            print("Calibration in progress:", status.camera.calibration_in_progress)
            print("Calibration delayed:", status.camera.calibration_delayed)
            return 0
    except RuntimeError as error:
        print(f"Camera request failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
```

### C++

```c++
#include <chrono>
#include <exception>
#include <iostream>

#include <MultiSense/MultiSenseChannel.hh>
#include <MultiSense/MultiSenseUtilities.hh>

namespace lms = multisense;

int main()
{
    try
    {
        lms::Channel::Config channel_config;
        channel_config.ip_address = "10.66.171.21";
        const auto channel = lms::Channel::create(channel_config);
        if (!channel)
        {
            std::cerr << "Failed to create channel" << std::endl;
            return 1;
        }

        using ShutterRequest = lms::MultiSenseRequest::ShutterRequest;
        lms::MultiSenseRequest request;
        request.shutter = ShutterRequest{ShutterRequest::Action::DELAY,
                                        std::chrono::milliseconds{5000}};
        if (const auto result = channel->send_request(request); result != lms::Status::OK)
        {
            std::cerr << "Cannot send shutter request: " << lms::to_string(result) << std::endl;
            return 1;
        }

        const auto status = channel->get_system_status();
        if (!status)
        {
            std::cerr << "Cannot query camera status" << std::endl;
            return 1;
        }

        std::cout << std::boolalpha
                  << "Calibration required: " << status->camera.calibration_required << '\n'
                  << "Calibration in progress: " << status->camera.calibration_in_progress << '\n'
                  << "Calibration delayed: " << status->camera.calibration_delayed << std::endl;
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << "Camera request failed: " << error.what() << std::endl;
        return 1;
    }
}
```

`ShutterRequest::delay` defaults to 5000 ms and is used only for `DELAY`, with a
supported range of 1..60000 ms. Each new delay request starts a fresh deadline.
`CALIBRATE` overrides an active delay and `RESUME` cancels it. A calibration
already running is not interrupted or queued a second time.

The `camera` status contains independent `calibration_required`,
`calibration_in_progress`, and `calibration_delayed` flags. Required and delayed
can both be true. Required is polled from the thermal imagers approximately every
60 seconds, or set by a firmware-scheduled calibration. In-progress describes
the firmware calibration command window, including preparation and the existing
300 ms settling wait; it is not sensor feedback confirming mechanical shutter
position or calibration completion.

## Point Cloud Generation

Disparity images can be converted to 3D point cloud images using the client API.

The following modified version of the [Quickstart](#quickstart-guide) example,
converts disparity images to 3D point clouds colorized using the left rectified image.

### Python

```python
import libmultisense as lms
import cv2

def main():
    channel_config = lms.ChannelConfig()
    channel_config.ip_address = "10.66.171.21"

    with lms.Channel.create(channel_config) as channel:
        if not channel:
            print("Invalid channel")
            exit(1)

        if channel.start_streams([lms.DataSource.LEFT_RECTIFIED_RAW, lms.DataSource.LEFT_DISPARITY_RAW]) != lms.Status.OK:
            print("Unable to start streams")
            exit(1)

        while True:
            frame = channel.get_next_image_frame()
            if frame:
                point_cloud = lms.create_gray8_pointcloud(frame,
                                                         args.max_range,
                                                         lms.DataSource.LEFT_RECTIFIED_RAW,
                                                         lms.DataSource.LEFT_DISPARITY_RAW)

                print("Saving pointcloud for frame id: ", frame.frame_id)
                lms.write_pointcloud_ply(point_cloud, str(frame.frame_id) + ".ply")

if __name__ == "__main__":
    main()
```

### C++

```c++
#include <iostream>

#include <MultiSense/MultiSenseChannel.hh>
#include <MultiSense/MultiSenseUtilities.hh>

namespace lms = multisense;

volatile bool done = false;

int main(int argc, char** argv)
{
    const auto channel = lms::Channel::create(lms::Channel::Config{"10.66.171.21"});
    if (!channel)
    {
        std::cerr << "Failed to create channel" << std::endl;;
        return 1;
    }

    if (const auto status = channel->start_streams({lms::DataSource::LEFT_RECTIFIED_RAW,
                                                    lms::DataSource::LEFT_DISPARITY_RAW}); status != lms::Status::OK)
    {
        std::cerr << "Cannot start streams: " << lms::to_string(status) << std::endl;
        return 1;
    }

    const double max_range_m = 20.0;

    while(!done)
    {
        if (const auto image_frame = channel->get_next_image_frame(); image_frame)
        {
            if (const auto point_cloud = lms::create_color_pointcloud<uint8_t>(image_frame.value(),
                                                                               max_range_m,
                                                                               lms::DataSource::LEFT_RECTIFIED_RAW,
                                                                               lms::DataSource::LEFT_DISPARITY_RAW); point_cloud)
            {
                std::cout << "Saving pointcloud for frame id: " << image_frame->frame_id << std::endl;
                lms::write_pointcloud_ply(point_cloud.value(), std::to_string(image_frame->frame_id) + ".ply");
            }
        }
    }

    return 0;
}
```

---

## Depth Image Generation

Disparity images can be converted to depth images using the client API

The following modified version of the [Quickstart](#quickstart-guide) example,
converts disparity images to openni depth images and saves them to disk using OpenCV.

### Python

```python
import libmultisense as lms
import cv2

def main():
    channel_config = lms.ChannelConfig()
    channel_config.ip_address = "10.66.171.21"

    with lms.Channel.create(channel_config) as channel:
        if not channel:
            print("Invalid channel")
            exit(1)

        if channel.start_streams([lms.DataSource.LEFT_DISPARITY_RAW]) != lms.Status.OK:
            print("Unable to start streams")
            exit(1)

        # Set to true to save the depth image in the frame of the aux color camera
        in_aux_frame = False

        while True:
            frame = channel.get_next_image_frame()
            if frame:
                # MONO16 depth images are quantized to 1 mm per 1 pixel value to match the OpenNI standard.
                # For example, a depth image pixel with a value of 10 would correspond to a depth of 10mm
                depth_image = lms.create_depth_image(frame, lms.PixelFormat.MONO16, lms.DataSource.LEFT_DISPARITY_RAW, in_aux_frame, 65535)
                if depth_image:
                    print("Saving depth image for frame id: ", frame.frame_id)
                    cv2.imwrite(str(frame.frame_id) + ".png", depth_image.as_array)

if __name__ == "__main__":
    main()
```

### C++

```c++
#include <iostream>

#include <opencv2/opencv.hpp>

#include <MultiSense/MultiSenseChannel.hh>
#include <MultiSense/MultiSenseUtilities.hh>

namespace lms = multisense;

volatile bool done = false;

int main(int argc, char** argv)
{
    const auto channel = lms::Channel::create(lms::Channel::Config{"10.66.171.21"});
    if (!channel)
    {
        std::cerr << "Failed to create channel" << std::endl;;
        return 1;
    }

    if (const auto status = channel->start_streams({lms::DataSource::LEFT_DISPARITY_RAW}); status != lms::Status::OK)
    {
        std::cerr << "Cannot start streams: " << lms::to_string(status) << std::endl;
        return 1;
    }

    // Set to true to save the depth image in the frame of the aux color camera
    const bool in_aux_frame = false;

    while(!done)
    {
        if (const auto image_frame = channel->get_next_image_frame(); image_frame)
        {
            //
            // MONO16 depth will be quantized to mm to match OpenNI's depth format
            //
            if (const auto depth_image = lms::create_depth_image(image_frame.value(),
                                                                 lms::Image::PixelFormat::MONO16,
                                                                 lms::DataSource::LEFT_DISPARITY_RAW,
                                                                 in_aux_frame,
                                                                 65535); depth_image)
            {
                std::cout << "Saving depth image for frame id: " << image_frame->frame_id << std::endl;
                cv::imwrite(std::to_string(image_frame->frame_id) + ".png", depth_image->cv_mat());
            }
        }
    }

    return 0;
}
```

---

## Color Image Generation

Luma and Chroma Aux images can be converted to BGR color images using the client API

The following modified version of the [Quickstart](#quickstart-guide) example,
converts luma and chroma aux images to BGR images and saves them to disk using OpenCV.

### Python

```python
import libmultisense as lms
import cv2

def main():
    channel_config = lms.ChannelConfig()
    channel_config.ip_address = "10.66.171.21"

    with lms.Channel.create(channel_config) as channel:
        if not channel:
            print("Invalid channel")
            exit(1)

        if channel.start_streams([lms.DataSource.AUX_RAW]) != lms.Status.OK:
            print("Unable to start streams")
            exit(1)

        while True:
            frame = channel.get_next_image_frame()
            if frame:
                bgr = lms.create_bgr_image(frame, lms.DataSource.AUX_RAW)
                if bgr:
                    cv2.imwrite(str(frame.frame_id) + ".png", bgr.as_array)

if __name__ == "__main__":
    main()
```

### C++

```c++
#include <iostream>

#include <opencv2/opencv.hpp>

#include <MultiSense/MultiSenseChannel.hh>
#include <MultiSense/MultiSenseUtilities.hh>

namespace lms = multisense;

volatile bool done = false;

int main(int argc, char** argv)
{
    const auto channel = lms::Channel::create(lms::Channel::Config{"10.66.171.21"});
    if (!channel)
    {
        std::cerr << "Failed to create channel" << std::endl;;
        return 1;
    }

    if (const auto status = channel->start_streams({lms::DataSource::AUX_RAW}); status != lms::Status::OK)
    {
        std::cerr << "Cannot start streams: " << lms::to_string(status) << std::endl;
        return 1;
    }

    while(!done)
    {
        if (const auto image_frame = channel->get_next_image_frame(); image_frame)
        {
            if (const auto bgr = create_bgr_image(image_frame.value(), lms::DataSource::AUX_RAW); bgr)
            {
                cv::imwrite(std::to_string(image_frame->frame_id) + ".png", bgr->cv_mat());
            }
        }
    }

    return 0;
}
```

---

## Lighting Control

MultiSense units like the KS21 contain integrated lighting which can be controlled via the `lighting_config`. Some units also support driving external LEDs via GPIO.


### Python

```python
import libmultisense as lms

def main():
    channel_config = lms.ChannelConfig()
    channel_config.ip_address = "10.66.171.21"

    with lms.Channel.create(channel_config) as channel:
        if not channel:
            print("Invalid channel")
            exit(1)

        config = channel.get_config()

        # Check if the camera supports lighting
        if config.lighting_config is not None:
            # Internal LEDs (Integrated into the camera)
            if config.lighting_config.internal is not None:
                # Set the lighting intensity to 50%
                config.lighting_config.internal.intensity = 50.0
                # Enable flashing. When enabled the lights will only be on while the camera is exposing
                config.lighting_config.internal.flash = True

            # External LEDs (Driven via external GPIO)
            if config.lighting_config.external is not None:
                # Set the external lighting intensity to 100%
                config.lighting_config.external.intensity = 100.0
                # Sync external flash with the main stereo pair
                config.lighting_config.external.flash = lms.FlashMode.SYNC_WITH_MAIN_STEREO
                # Number of pulses per exposure (useful for human persistence of vision)
                config.lighting_config.external.pulses_per_exposure = 1

            if channel.set_config(config) != lms.Status.OK:
                print("Cannot set configuration")
                exit(1)

if __name__ == "__main__":
    main()
```

### C++

```c++
#include <iostream>
#include <MultiSense/MultiSenseChannel.hh>

namespace lms = multisense;

int main(int argc, char** argv)
{
    const auto channel = lms::Channel::create(lms::Channel::Config{"10.66.171.21"});
    if (!channel)
    {
        std::cerr << "Failed to create channel" << std::endl;
        return 1;
    }

    auto config = channel->get_config();

    // Check if the camera supports lighting
    if (config.lighting_config)
    {
        // Internal LEDs (Integrated into the camera)
        if (config.lighting_config->internal)
        {
            // Set the lighting intensity to 50%
            config.lighting_config->internal->intensity = 50.0f;
            // Enable flashing. When enabled the lights will only be on while the camera is exposing
            config.lighting_config->internal->flash = true;
        }

        // External LEDs (Driven via external GPIO)
        if (config.lighting_config->external)
        {
            // Set the external lighting intensity to 100%
            config.lighting_config->external->intensity = 100.0f;
            // Sync external flash with the main stereo pair
            config.lighting_config->external->flash = lms::MultiSenseConfig::LightingConfig::ExternalConfig::FlashMode::SYNC_WITH_MAIN_STEREO;
            // Number of pulses per exposure (useful for human persistence of vision)
            config.lighting_config->external->pulses_per_exposure = 1;
        }

        if (const auto status = channel->set_config(config); status != lms::Status::OK)
        {
            std::cerr << "Cannot set configuration" << std::endl;
            return 1;
        }
    }

    return 0;
}
```

---

## IMU Data Streaming

LibMultiSense supports streaming IMU data from the camera. The IMU must first be configured
to enable the desired sensors (accelerometer, gyroscope) and set their sample rates
and ranges.

### Python

```python

import libmultisense as lms

def main():
    channel_config = lms.ChannelConfig()
    channel_config.ip_address = "10.66.171.21"

    with lms.Channel.create(channel_config) as channel:
        if not channel:
            print("Invalid channel")
            exit(1)

        #
        # Get the current configuration
        #
        config = channel.get_config()

        #
        # Configure the IMU. We first need to get the IMU info to find supported rates and ranges
        #
        info = channel.get_info()
        if not info.imu:
            print("Sensor does not have an IMU")
            exit(1)

        imu_config = lms.ImuConfig()
        imu_config.samples_per_frame = 10 # Number of samples per ImuFrame

        # Enable Accelerometer. Select appropriate rate/range
        if info.imu.accelerometer:
            accel_mode = lms.ImuOperatingMode()
            accel_mode.enabled = True
            accel_mode.rate = info.imu.accelerometer.rates[0]
            accel_mode.range = info.imu.accelerometer.ranges[0]
            imu_config.accelerometer = accel_mode

        # Enable Gyroscope. Select appropriate rate/range
        if info.imu.gyroscope:
            gyro_mode = lms.ImuOperatingMode()
            gyro_mode.enabled = True
            gyro_mode.rate = info.imu.gyroscope.rates[0]
            gyro_mode.range = info.imu.gyroscope.ranges[0]
            imu_config.gyroscope = gyro_mode

        config.imu_config = imu_config
        if channel.set_config(config) != lms.Status.OK:
            print("Failed to set IMU configuration")
            exit(1)

        #
        # Start the IMU stream
        #
        if channel.start_streams([lms.DataSource.IMU]) != lms.Status.OK:
            print("Unable to start IMU stream")
            exit(1)

        while True:
            imu_frame = channel.get_next_imu_frame()
            if imu_frame:
                for sample in imu_frame.samples:
                    if sample.accelerometer:
                        print(f"Accel: x={sample.accelerometer.x}, y={sample.accelerometer.y}, z={sample.accelerometer.z}")
                    if sample.gyroscope:
                        print(f"Gyro: x={sample.gyroscope.x}, y={sample.gyroscope.y}, z={sample.gyroscope.z}")

if __name__ == "__main__":
    main()
```

### C++

```c++
#include <iostream>
#include <MultiSense/MultiSenseChannel.hh>

namespace lms = multisense;

int main(int argc, char** argv)
{
    const auto channel = lms::Channel::create(lms::Channel::Config{"10.66.171.21"});
    if (!channel)
    {
        std::cerr << "Failed to create channel" << std::endl;
        return 1;
    }

    //
    // Get the current configuration
    //
    auto config = channel->get_config();

    //
    // Configure the IMU. We first need to get the IMU info to find supported rates and ranges
    //
    const auto info = channel->get_info();
    if (!info.imu)
    {
        std::cerr << "Sensor does not have an IMU" << std::endl;
        return 1;
    }

    lms::MultiSenseConfig::ImuConfig imu_config;
    imu_config.samples_per_frame = 10;

    // Enable Accelerometer
    if (info.imu->accelerometer)
    {
        lms::MultiSenseConfig::ImuConfig::OperatingMode accel_mode;
        accel_mode.enabled = true;
        accel_mode.rate = info.imu->accelerometer->rates[0];
        accel_mode.range = info.imu->accelerometer->ranges[0];
        imu_config.accelerometer = accel_mode;
    }

    // Enable Gyroscope
    if (info.imu->gyroscope)
    {
        lms::MultiSenseConfig::ImuConfig::OperatingMode gyro_mode;
        gyro_mode.enabled = true;
        gyro_mode.rate = info.imu->gyroscope->rates[0];
        gyro_mode.range = info.imu->gyroscope->ranges[0];
        imu_config.gyroscope = gyro_mode;
    }

    config.imu_config = imu_config;
    if (const auto status = channel->set_config(config); status != lms::Status::OK)
    {
        std::cerr << "Failed to set IMU configuration: " << lms::to_string(status) << std::endl;
        return 1;
    }

    //
    // Start the IMU stream
    //
    if (const auto status = channel->start_streams({lms::DataSource::IMU}); status != lms::Status::OK)
    {
        std::cerr << "Cannot start IMU stream: " << lms::to_string(status) << std::endl;
        return 1;
    }

    while(true)
    {
        if (const auto imu_frame = channel->get_next_imu_frame(); imu_frame)
        {
            for (const auto& sample : imu_frame->samples)
            {
                if (sample.accelerometer)
                {
                    std::cout << "Accel: x=" << sample.accelerometer->x
                              << ", y=" << sample.accelerometer->y
                              << ", z=" << sample.accelerometer->z << std::endl;
                }
                if (sample.gyroscope)
                {
                    std::cout << "Gyro: x=" << sample.gyroscope->x
                              << ", y=" << sample.gyroscope->y
                              << ", z=" << sample.gyroscope->z << std::endl;
                }
            }
        }
    }

    return 0;
}
```

---

## Query Camera Calibration

The camera's internal stereo calibration can be queried from the MultiSense. This calibration corresponds to the
full-resolution operating mode of the camera and can be used to rectify raw images or project 3D points.

### Python

```python
import libmultisense as lms

def main():
    channel_config = lms.ChannelConfig()
    channel_config.ip_address = "10.66.171.21"

    with lms.Channel.create(channel_config) as channel:
        if not channel:
            print("Invalid channel")
            exit(1)

        # Query the camera calibration. NOTE this is for the full resolution operating mode. Each frame
        # also contains a scaled calibration which can be easier to handle depending on the application
        calibration = channel.get_calibration()

        # Print the intrinsic matrix (K) for the left camera
        print("Left Camera Intrinsic Matrix (K):")
        print(calibration.left.K)

        # Print the rectified projection matrix (P) for the left camera
        print("Left Camera Rectified Projection Matrix (P):")
        print(calibration.left.P)

        # Print the distortion coefficients (D) for the left camera
        print("Left Camera Distortion Coefficients (D):")
        print(calibration.left.D)

        # Access aux camera calibration if present
        if calibration.aux is not None:
             print("Aux Camera Intrinsic Matrix (K):")
             print(calibration.aux.K)

        # Create a Q matrix to convert disparity pixels to 3D point clouds
        Q = lms.QMatrix(calibration.left, calibration.right);
        print(Q.matrix())

if __name__ == "__main__":
    main()
```

### C++

```c++
#include <iostream>
#include <MultiSense/MultiSenseChannel.hh>
#include <MultiSense/MultiSenseUtilities.hh>

namespace lms = multisense;

int main(int argc, char** argv)
{
    const auto channel = lms::Channel::create(lms::Channel::Config{"10.66.171.21"});
    if (!channel)
    {
        std::cerr << "Failed to create channel" << std::endl;
        return 1;
    }

    // Query the camera calibration. NOTE this is for the full resolution operating mode. Each frame also contains
    // a scaled calibration which can be easier to handle depending on the application
    const auto calibration = channel->get_calibration();

    // Access intrinsic matrix (K) for the left camera
    std::cout << "Left Camera Intrinsic Matrix (K):" << std::endl;
    for (const auto& row : calibration.left.K)
    {
        for (float val : row)
        {
            std::cout << val << " ";
        }
        std::cout << std::endl;
    }

    // Access rectified projection matrix (P) for the left camera
    std::cout << "Left Camera Rectified Projection Matrix (P):" << std::endl;
    for (const auto& row : calibration.left.P)
    {
        for (float val : row)
        {
            std::cout << val << " ";
        }
        std::cout << std::endl;
    }

    // Generate a Q matrix to convert disparity points to 3D point clouds
    const auto Q = QMatrix(calibration.left, calibration.right);

    return 0;
}
```

---

## Secondary Applications

The new API exposes secondary applications as opaque extensions. LibMultiSense handles application discovery,
activation, control, and transport, but the application owns the format of its configuration, metadata, and output
payloads. The generic `DataSource.SECONDARY_APPLICATION_0` through `SECONDARY_APPLICATION_5` values select the
application's reserved output slots without assigning semantic types to them. `DataSource.THERMAL` is a convenience
mapping for the thermal application's frame-group output on slot 0; the feature sources provide equivalent semantic
mappings for the feature-detector application.

### Python

```python
import libmultisense as lms

with lms.Channel.create(lms.ChannelConfig()) as channel:
    # start_streams discovers and activates the thermal application.
    channel.start_streams([lms.DataSource.THERMAL])
    config = lms.secondary_application.thermal.query_config(channel)
    if config is not None:
        config.rectified = True
        lms.secondary_application.thermal.send_config(channel, config)

    # Query the standard CameraCalibration for thermal imager 0 (0a).
    calibration = lms.secondary_application.thermal.get_calibration(channel, 0)
    if calibration is None:
        raise RuntimeError("failed to query thermal calibration for imager 0")
    print("thermal imager 0 intrinsic matrix (K):")
    print(calibration.K)

    packet = channel.get_next_secondary_application_data()
    if packet is not None:
        # C++ validates the complete group and every image descriptor.
        group = lms.secondary_application.thermal.deserialize_frame_group(packet.payload)
        for thermal_image in group:
            # Zero-copy view with the correct shape and uint8/uint16 dtype.
            image = thermal_image.image.as_array
            print(
                f"imager {thermal_image.imager_id}: "
                f"{image.shape}, {image.dtype}"
            )

    channel.stop_streams([lms.DataSource.THERMAL])
```

### C++

```cpp
#include <iostream>

#include <MultiSense/MultiSenseChannel.hh>
#include <MultiSense/MultiSenseSecondaryApplication.hh>

namespace thermal = multisense::secondary_application::thermal;

int main()
{
    auto channel = multisense::Channel::create(
        multisense::Channel::Config{"10.66.171.21"});
    if (!channel || channel->start_streams({multisense::DataSource::THERMAL}) !=
                        multisense::Status::OK)
        return 1;

    if (auto config = thermal::query_config(*channel))
    {
        config->rectified = true;
        if (thermal::send_config(*channel, *config) != multisense::Status::OK)
            return 1;

        std::cout << "thermal depth: " << static_cast<unsigned>(config->bits_per_pixel)
                  << " bits\n";
    }

    const auto calibration = thermal::get_calibration(*channel, 0);
    if (!calibration)
        return 1;

    std::cout << "thermal imager 0 intrinsic matrix (K):\n";
    for (const auto &row : calibration->K)
    {
        for (const float value : row)
            std::cout << value << ' ';
        std::cout << '\n';
    }

    if (const auto packet = channel->get_next_secondary_application_data();
        packet && packet->payload)
    {
        const auto group = thermal::deserialize_frame_group(packet->payload);
        if (!group)
            return 1;

        for (const auto &thermal_image : group->images)
        {
            const auto &image = thermal_image.image;
            const uint8_t *pixels = image.raw_data->data() + image.image_data_offset;

            std::cout << "imager " << static_cast<unsigned>(thermal_image.imager_id)
                      << ": " << image.width << "x" << image.height
                      << ", first byte=" << static_cast<unsigned>(pixels[0]) << '\n';
        }
    }

    channel->stop_streams({multisense::DataSource::THERMAL});
    return 0;
}
```

Generic application packages remain responsible for their own payload protocols. `thermal.FrameGroup` is a
secondary-application helper whose entries reuse the standard `multisense::Image` type; the transport remains generic
secondary-application data rather than becoming a native camera output in the Channel API. In both C++ and Python,
thermal settings follow the same `query_config`, modify fields, then `send_config` workflow. Per-imager thermal
calibrations are returned as the standard `CameraCalibration` type by `thermal.get_calibration` in Python and
`thermal::get_calibration` in C++.

Use `thermal::imager_state(hardware_revision, imager_enable_mask, imager_id)` in C++ or
`thermal.imager_state(...)` in Python to decode a slot from a configuration or frame group.
STT6 uses two camera-presence bits per deserializer. STT8 reports one state per imager ID
from 0 through 7 and distinguishes a link from an operational camera.

Complete C++ and Python image-capture examples are also available as `ThermalUtility` and
`multisense_thermal_utility`. `ThermalCalUtility` and `multisense_thermal_cal_utility` manage
per-imager calibrations. These utilities support STT6 and STT8 boxes. Calibration imager IDs
range from 0 to 5 on STT6 and from 0 to 7 on STT8.

```bash
ThermalUtility -a 10.66.171.21 -n 1 -o thermal_output
ThermalCalUtility -a 10.66.171.21 -c get -i 0 -f thermal_calibration.yml
multisense_thermal_utility --ip-address 10.66.171.21 --frame-groups 1
multisense_thermal_cal_utility --ip-address 10.66.171.21 --action get --imager 0 --file thermal_calibration.yml
```

---

## Feature Rendering

LibMultiSense supports retrieving image features computed on-camera. These are synchronized with the
corresponding image frames.

The following example demonstrates how to retrieve and render features on a rectified image.

> [!NOTE]
> MultiSense firmware version v7.36 or newer is required to use the onboard feature detector

### Python

```python
import libmultisense as lms
import cv2

def main():
    channel_config = lms.ChannelConfig()
    channel_config.ip_address = "10.66.171.21"

    with lms.Channel.create(channel_config) as channel:
        if not channel:
            print("Invalid channel")
            exit(1)

        # Set the feature detector config to enable the feature detector
        config = channel.get_config()
        config.feature_detector_config = lms.FeatureDetectorConfig()
        config.feature_detector_config.number_of_features = 1500
        config.feature_detector_config.grouping_enabled = True
        channel.set_config(config)

        # Start both the rectified image and the corresponding feature stream
        sources = [lms.DataSource.LEFT_MONO_RAW, lms.DataSource.LEFT_ORB_FEATURES]
        if channel.start_streams(sources) != lms.Status.OK:
            print("Unable to start streams")
            exit(1)

        while True:
            frame = channel.get_next_image_frame()
            if frame and frame.has_image(lms.DataSource.LEFT_MONO_RAW):
                img = frame.get_image(lms.DataSource.LEFT_MONO_RAW).as_array

                # Convert grayscale to BGR for color rendering
                display_img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

                if frame.has_feature(lms.DataSource.LEFT_ORB_FEATURES):
                    features = frame.get_feature(lms.DataSource.LEFT_ORB_FEATURES)
                    print(f"Frame {frame.frame_id}: Received {len(features.keypoints)} features")

                    for kp in features.keypoints:
                        cv2.circle(display_img, (int(kp.x), int(kp.y)), 3, (0, 255, 0), -1)

                cv2.imshow("MultiSense Features", display_img)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break

if __name__ == "__main__":
    main()
```

### C++

```c++
#include <iostream>
#include <opencv2/opencv.hpp>

#include <MultiSense/MultiSenseChannel.hh>
#include <MultiSense/MultiSenseUtilities.hh>

namespace lms = multisense;

int main(int argc, char** argv)
{
    const auto channel = lms::Channel::create(lms::Channel::Config{"10.66.171.21"});
    if (!channel)
    {
        std::cerr << "Failed to create channel" << std::endl;
        return 1;
    }

    //
    // Set the feature detector config to enable the feature detector
    //
    auto config = channel->get_config();
    config.feature_detector_config = lms::MultiSenseConfig::FeatureDetectorConfig{number_of_features, true, 1};
    channel->set_config(config);

    // Start both the rectified image and the corresponding feature stream
    const std::vector<lms::DataSource> sources = {
        lms::DataSource::LEFT_MONO_RAW,
        lms::DataSource::LEFT_ORB_FEATURES
    };

    if (const auto status = channel->start_streams(sources); status != lms::Status::OK)
    {
        std::cerr << "Cannot start streams: " << lms::to_string(status) << std::endl;
        return 1;
    }

    while(true)
    {
        if (const auto frame = channel->get_next_image_frame(); frame)
        {
            if (frame->has_image(lms::DataSource::LEFT_MONO_RAW))
            {
                cv::Mat img = frame->get_image(lms::DataSource::LEFT_MONO_RAW).cv_mat();
                cv::Mat display_img;
                cv::cvtColor(img, display_img, cv::COLOR_GRAY2BGR);

                if (frame->has_feature(lms::DataSource::LEFT_ORB_FEATURES))
                {
                    const auto& features = frame->get_feature(lms::DataSource::LEFT_ORB_FEATURES);

                    // Use the native OpenCV utility to convert keypoints and draw them
                    cv::drawKeypoints(display_img, features.cv_keypoints(), display_img, cv::Scalar(0, 255, 0));
                }

                cv::imshow("MultiSense Features", display_img);
                if (cv::waitKey(1) == 'q') break;
            }
        }
    }

    return 0;
}
```
