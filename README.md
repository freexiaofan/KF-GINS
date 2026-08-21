# KF-GINS

[[中]](./README_CN.md) &ensp; [[EN]](./README.md)

## An EKF-Based GNSS/INS Integrated Navigation System

## Introduction

We open-source KF-GINS[^1], an EKF-based GNSS/INS integrated navigation system. KF-GINS implements the classical integrated navigation solution of GNSS positioning results and IMU data. The KF-GINS follows the course content of "Inertial Navigation Principles and GNSS/INS Integrated Navigation" by Prof. Xiaoji Niu and Dr. Qijin Chen, as a supporting resource for the cource. The software is developed in C++ programming language, and CMake is used to manage the project.

The main features of KF-GINS are as follows:

- A GNSS/INS loosely-coupled integrated navigation algorithm based on the extended Kalman filter architecture (error state vector), including IMU error compensation, inertial navigation solution, Kalman filter, error feedback, etc.
- 21-dimensional error states are defined in the system, including position errors, velocity errors, attitude errors, IMU bias errors, and IMU scale factor errors
- The attitude errors adopt the Phi-angle model, and the velocity errors and position errors are defined in the navigation frame.
- The inertial navigation solution adopts the two-sample mechanization algorithm based on the linear assumption, which compensates for the second-order coning correction, the rotational motion, and the sculling motion.

**Origanization:** [Integrated and Intelligent Navigation (i2Nav) Group](http://www.i2nav.com/), GNSS Research Center, Wuhan University.

**Related Reference:**

- X. Niu, L. Wang, Q. Chen, H. Tang, Q. Zhang, and T. Zhang, “KF-GINS: an open-sourced software for GNSS/INS integrated navigation,” GPS Solut, vol. 29, no. 4, p. 202, Oct. 2025, doi: 10.1007/s10291-025-01967-w.
- 牛小骥, 陈起金, 张全, "惯性导航原理与算法设计", 高等学校导航工程专业规划教材. 武汉: 武汉大学出版社, 2025.
- 牛小骥, 陈起金, "[惯性导航原理与GNSS/INS组合导航课程讲义](http://www.i2nav.com/index/newListDetail_zw.do?newskind_id=13a8654e060c40c69e5f3d4c13069078&newsinfo_id=40f3c65b158742c099ba3b600c983aa1)", 武汉大学多源智能导航实验室, 2022.
- 牛小骥, 陈起金, "[惯性导航原理与GNSS/INS组合导航课程视频](https://www.bilibili.com/video/BV1na411Z7rQ?spm_id_from=333.999.0.0&vd_source=a417ebe0768fc96919fe8e34c55ed591)", 武汉大学多源智能导航实验室, 2022.
- X. Niu, Q. Zhang, L. Gong, C. Liu, H. Zhang, C. Shi, J. Wang and M. Coleman (2014). "Development and evaluation of GNSS/INS data processing software for position and orientation systems." Survey Review 2014; 47(341), 87-98.
- 严恭敏, 翁浚, 捷联惯导算法与组合导航原理. 西北工业大学出版社, 2019.
- E.-H. Shin, "Estimation techniques for low-cost inertial navigation," Ph.D. dissertation, Dept. Geomatics Eng., Univ. of Calary, AB, Cabada, 2005
- [Savage, P.G.](http://www.strapdownassociates.com/), "Strapdown analytics, Part I", Maple Plain, MN: Strapdown Associates, 2000.
- Titterton David, JohnL. Weston, and John Weston, "Strapdown inertial navigation technology", The Institution of Electrical Engineers, 2004.
- P. D. Groves, "Principles of GNSS, Inertial, and Multi-sensor Integrated Navigation Systems", 2nd ed., vol. 39. Artech House, 2013.

**If you use this software for your academic research, please give acknowledgment as follows and cite our [related document and papers](./ref.bib)**

```
English version: “The authors would like to acknowledge the team of Prof. Xiaoji Niu of the Integrated and Intelligent Navigation (i2Nav) group from GNSS Research Center of Wuhan University for providing the open-source KF-GINS software that was used in the paper.”
中文模板：“本文作者感谢武汉大学卫星导航定位技术研究中心多源智能导航实验室(i2Nav)牛小骥教授团队开源的KF-GINS软件平台。”
```

**Contacts:**

- For any technique problem, you can send an email to Liqiang Wang (wlq@whu.edu.cn) or Dr. Hailiang Tang (thl@whu.edu.cn).
- For Chinese users, we also provide a QQ group (481173293) for discussion. You are requested to provide your organization and name to join the QQ group.

## 1 Program Compilation and Execution

### 1.1 Compilation environment

KF-GINS is managed by CMake and can be compiled on all of Linux, MacOS and Windows. We recommend you choose Linux environment first.

The configuration file is used as a parameter to run KF-GINS after successfully compiling it. To debug the program, it is also required to add the configuration file as a parameter.

### 1.2 Dependency libraries

KF-GINS requires another three libraries, which are Eigen3, abseil-cpp, and yaml-cpp. We have appended them as the thirdparty libraries in the **ThirdParty** directory.

### 1.3 Compile under Linux

We recommend you use g++ compiler of Ubuntu18.04 or Ubuntu20.04 to compile KF-GINS. You should install the build-essential libraries following the commonds:

```shell
sudo apt-get install cmake
sudo apt-get install build-essential
```

After preparing your own compilation environment, you can clone the repository locally and compile KF-GINS as follows:

```shell
# Clone the repository
git clone https://github.com/i2Nav-WHU/KF-GINS.git ~/

# Build KF-GINS
cd ~/KF-GINS
mkdir build && cd build

cmake ../ -DCMAKE_BUILD_TYPE=Release 
make -j8

# Run demo dataset
cd ~/KF-GINS
./bin/KF-GINS ./dataset/kf-gins.yaml

# Wait until the program finish
```

### 1.4 Compile under Windows

The MSVC(Microsoft Visual C/C++) compiler is generally used in Windows. We recommend you to compile KF-GINS in the VSCode software.

You should first install the MSVC compiler and VScode software (including the necessary plug-ins, such as C/C++, C/C++ Extension Pack, CMake, and CMake Tools).

After preparing your own compilation environment, you can clone the repository locally and open the KF-GINS folder in VSCode:

- Set compiler: open the Command Palette (Ctrl+Shift+P) and type "CMake: Select a Kit", select the MSVC compilier
- Set compile parameter: type "CMake: Select Variant" in the Command Palette, select "Release"
- Configure CMake: type "CMake: Configure" in the Command Palette
- Compile Project: type "CMake: Build" in the Command Palette

Open a PowerShell or CMD terminal in the project directory and run the test dataset:

```shell
.\bin\KF-GINS.exe .\dataset\kf-gins.yaml
# The executable file may be generated in the '.\bin\Release' directory. Then the command is:
# .\bin\Release\KF-GINS.exe .\dataset\kf-gins.yaml
```

### 1.5 Compile under MacOS

xcode-select and cmake in MacOS.  You should install these tools following the commonds:

```shell
xcode-select --install
brew install cmake
```

After preparing your own compilation environment, you can clone the repository locally and compile KF-GINS as follows:

```shell
# Clone the repository
git clone https://github.com/i2Nav-WHU/KF-GINS.git ~/

# Build KF-GINS
cd ~/KF-GINS
mkdir build && cd build

cmake ../ -DCMAKE_BUILD_TYPE=Release 
make -j8

# Run demo dataset
cd ~/KF-GINS
./bin/KF-GINS ./dataset/kf-gins.yaml

# Wait until the program finish
```

### 1.6 Debug by VSCode

GDB debugging tool is required to debug KF-GINS under Linux. You should install it following the command.

```shell
sudo apt-get install gdb
```

The debug operation is as follows:

- Set compiler: open the Command Palette (Ctrl+Shift+P) and type "CMake: Select a Kit", select GCC for Linux, select "clang 15.0.0 arm64-apple-darwin23.5.0"(or above) for MacOS with M-series Chip or select the MSVC compilier for Windows
- Set compile parameter: type "CMake: Select Variant" in the Command Palette, select **Debug**
- Configure CMake: type "CMake: Configure" in the Command Palette, Compile Project: type "CMake: Build" in the Command Palette
- Set debug startup option: click the fourth button on the left side of VSCode to open the "Run and Debug" menu (or the shortcut key Ctrl+Shift+D), and select "Windows 启动", "Linux gdb 启动" or "Mac lldb 启动" at the top of this menu window.
- Start debugging, click the green triangle symbol at the top of the left window (or the shortcut key F5) to start debugging.

### 1.7 ROS1 node

`ros/` is a standalone catkin package (`kf_gins_ros`) that wires the very same filter to ROS
topics: it subscribes `sensor_msgs/Imu` and `sensor_msgs/NavSatFix` and publishes the filtered
state as `nav_msgs/Odometry`. The node lives in [src/ros/kf_gins_ros.cpp](src/ros/kf_gins_ros.cpp)
and is only a data interface -- the algorithm sources (`src/kf-gins/`) are shared with the offline
`bin/KF-GINS` binary, with no copy and no fork.

Build it by placing the repository under the `src/` directory of a catkin workspace:

```shell
cd ~/catkin_ws
catkin_make --pkg kf_gins_ros
source devel/setup.bash
```

Running it only requires the two topic names:

```shell
roslaunch kf_gins_ros kf_gins.launch imu_topic:=/imu/data gnss_topic:=/gnss/fix

# or
rosrun kf_gins_ros kf_gins_ros_node \
    _config:=$(rospack find kf_gins_ros)/config/kf-gins-ros.yaml \
    _imu_topic:=/imu/data _gnss_topic:=/gnss/fix
```

**Published topics**

| Topic                 | Type                    | Content                                     |
| --------------------- | ----------------------- | ------------------------------------------- |
| `/kf_gins/odometry`   | `nav_msgs/Odometry`     | filtered pose, velocity and covariance      |
| `/kf_gins/fix`        | `sensor_msgs/NavSatFix` | filtered absolute position                  |
| `/kf_gins/path`       | `nav_msgs/Path`         | trajectory for rviz                         |
| `/kf_gins/gyro_bias`  | `Vector3Stamped`        | estimated gyro bias, $deg/h$                |
| `/kf_gins/accel_bias` | `Vector3Stamped`        | estimated accelerometer bias, $mGal$        |
| `/kf_gins/origin`     | `sensor_msgs/NavSatFix` | local frame origin, latched                 |
| tf                    | -                       | `world_frame` -> `body_frame`               |

By default the odometry follows the ROS conventions: position and velocity in a local **ENU**
frame about the alignment point, orientation as **ENU -> FLU**, and the twist expressed in
`child_frame_id` per REP-103. Set `_output_enu:=false` to keep the native NED / FRD of KF-GINS,
which is what you want when cross-checking against offline results.

**Filter parameters** still live in the yaml file (pointed at by `~config`) and are parsed by the
same code as the offline version ([src/kf-gins/gins_config.h](src/kf-gins/gins_config.h)), so a
yaml you already tuned works unchanged. The file paths and the processing interval in it are
ignored online.

**Interface parameters** (see `loadParameters` in the node for the full list):

| Parameter           | Default     | Meaning                                                              |
| ------------------- | ----------- | -------------------------------------------------------------------- |
| `imu_frame`         | `flu`       | frame of the raw IMU: `flu` (ROS standard) / `frd` (KF-GINS native) / `rfu` |
| `gyro_unit`         | `rad/s`     | also `deg/s`                                                         |
| `accel_unit`        | `m/s^2`     | also `g`, which many integrated-navigation boards report             |
| `imu_integration`   | `trapezoid` | rate-to-increment rule; `rectangle` reproduces increment-derived data |
| `align_mode`        | `motion`    | initial alignment, see below                                         |
| `sync_delay`        | `0.10` s    | how far behind the newest IMU to process, leaving room for late GNSS  |
| `gnss_std`          | `[0.5, 0.5, 1.0]` | fallback std when the NavSatFix covariance is unusable, NED, $m$ |
| `gnss_max_std`      | `10.0` m    | reject fixes above this std; 0 disables the check                     |
| `output_enu`        | `true`      | ENU/FLU output; `false` keeps NED/FRD                                |

**Initial alignment.** The offline version takes the initial position, velocity and attitude from
the yaml by hand, which is not an option online, so there are three modes:

- `motion` (default): wait until the vehicle moves and take the heading from a long-baseline GNSS
  displacement, with roll/pitch from accelerometer levelling of a stopped interval. The baseline is
  `align_window` (1 s by default): two adjacent epochs (0.1 s, only 0.9 m at 9 m/s) with 1.6 cm of
  position noise give a 1-sigma heading of ~1.4 deg, while a 9 m baseline gives ~0.15 deg.
- `static`: first GNSS as the position, zero velocity, levelled roll/pitch, yaw from `initatt`.
- `config`: use `initpos/initvel/initatt` from the yaml verbatim, for replaying a known dataset.

Levelling only runs while the GNSS speed is below `level_max_speed` (0.5 m/s by default). The IMU
alone cannot separate a tilt from a horizontal acceleration: while cruising at constant speed the
angular rate is small and the specific force magnitude still equals gravity, so an IMU-only test
accepts cruising and reads the longitudinal acceleration as pitch (measured: 0.5~1.3 deg of
roll/pitch error).

### 1.8 Validation of the ROS node

[scripts/kfgins_txt2ros.py](scripts/kfgins_txt2ros.py) replays a text dataset onto ROS topics, so
the same data can be fed to both the offline binary and the node and compared epoch by epoch
(120 s, 100 Hz IMU, 10 Hz GNSS, `static_log: true`).

With `align_mode:=config`, over the 11016 common epochs:

| Quantity            | Mean      | p99      | Max      |
| ------------------- | --------- | -------- | -------- |
| Horizontal position | 0.46 mm   | 1.1 cm   | 3.4 cm   |
| Height              | 0.13 mm   | -        | 7.8 cm   |
| Velocity            | 1.2 mm/s  | 3.1 cm/s | 0.23 m/s |
| Roll / pitch        | -         | 0.02 deg | 0.29 deg |
| Yaw                 | -         | 0.04 deg | 0.40 deg |

The residual comes from an inherent difference between streaming and offline processing: a GNSS
epoch stamped exactly on an IMU epoch is already in hand offline (`isToUpdate` returns 2 and
updates the current epoch), while online it necessarily arrives after that IMU frame and can only
be consumed on the next epoch as "near the previous epoch" (return 1).

With the default `align_mode:=motion` the position still converges to within 7~14 cm of the
offline result and roll/pitch to ~0.03 deg, but **the heading keeps an offset of a few degrees**:
with GNSS position as the only measurement the heading is weakly observable and the filter never
recovers from a bad initial value (measured: an initial 1 deg error grew to 8 deg). Two notes:

- Enabling `nhc: true` (the non-holonomic constraint) cuts the heading offset from 6.5 deg to
  2.2 deg, because it injects the information that the velocity must point along the vehicle's
  forward axis, which makes the heading observable.
- The remaining 2 deg cannot be removed, because in this dataset the velocity direction and the
  vehicle heading genuinely differ by 2.1 deg (mounting misalignment plus sideslip). No
  velocity-derived heading can see that offset; it needs a dual-antenna heading or a calibrated
  mounting angle.

So: the ROS node is equivalent to the offline version in position accuracy, while the heading
accuracy depends on the initial alignment. Where an accurate heading matters, use
`align_mode:=config`, enable `nhc`, or bring in an external heading source.

## 2 Use KF-GINS

### 2.1 Prerequisite Knowledge

**Frame defination:**

- IMU frame: the origin is the IMU center, the three axes point forward-right-down
- Navigation reference frame: the origin coincides with the IMU frame, the three axes point north-east-down

**Navigation state:**

- position: the geodetic coordinates of the IMU position in the Earth frame (latitude-longitude-ellipsoid height)
- velocity: the IMU velocity to the Earth projected in the navigation reference frame (north speed-east speed-down speed)
- attitude: IMU attitude to navigation frame (quaternion, direction consine matrix, or euler angles. euler angles are defined as yaw-pitch-roll, ZYX rotation order)

**IMU noise model:**

- IMU measurement noises are modeled as the Gaussian white noise
- IMU bias errors are modeled as the firt-order Gauss-Markov process
- IMU scale factor errors are modeled as the firt-order Gauss-Markov process

For more details on the algorithm, please refer to [惯性导航原理与GNSS/INS组合导航课程讲义](http://www.i2nav.com/index/newListDetail_zw.do?newskind_id=13a8654e060c40c69e5f3d4c13069078&newsinfo_id=40f3c65b158742c099ba3b600c983aa1).

### 2.2 Data format

- The IMU text file format is defined as:

| Columns | Data description                | Units   |
| ------- | ------------------------------- | ------- |
| 1       | GNSS seconds of week            | $s$   |
| 2~4     | X-Y-Z axes incremental angles   | $rad$ |
| 5~7     | X-Y-Z axes incremental velocity | $m/s$ |

- The GNSS position text file format is defined as:

| Columns | Data description               | Units   |
| ------- | ------------------------------ | ------- |
| 1       | GNSS seconds of  week          | $s$   |
| 2       | latitude                       | $deg$ |
| 3       | longitude                      | $deg$ |
| 4       | ellipsoid altitude             | $m$   |
| 5~7     | position STD (north-east-down) | $m$   |

- The text file format of the navigation result and the ground-truth is defined as:

| Columns | Data description                 | Units   |
| ------- | -------------------------------- | ------- |
| 1       | GNSS week                        | -       |
| 2       | GNSS seconds of week             | $s$   |
| 3       | latitude                         | $deg$ |
| 4       | longitude                        | $deg$ |
| 5       | ellipsoid altitude               | $m$   |
| 6~8     | 3-D velocity (north-east-down)   | $m/s$ |
| 9~11    | attitude angles (roll-pitch-yaw) | $deg$ |

- The IMU error text file format(all double data) is defined as:

| Columns | Data description                       | Units     |
| ------- | -------------------------------------- | --------- |
| 1       | GNSS seconds of week                   | $s$     |
| 2~4     | X-Y-Z axes gyroscope biases            | $deg/h$ |
| 5~7     | X-Y-Z axes accelerometer biases        | $mGal$  |
| 8~10    | X-Y-Z axes gyroscope scale factors     | $ppm$   |
| 11~13   | X-Y-Z axes accelerometer scale factors | $ppm$   |

- The state STD text file format(all double data) is defined as:

| Columns | Data description                          | Units     |
| ------- | ----------------------------------------- | --------- |
| 1       | GNSS seconds of week                      | $s$     |
| 2~4     | 3-D position STD (north-east-down)        | $m$     |
| 5~7     | 3-D velocity STD (north-east-down)        | $m/s$   |
| 8~10    | 3-D attitude STD (roll-pitch-yaw)         | $deg$   |
| 11~13   | X-Y-Z axes gyroscope bias STD             | $deg/h$ |
| 14~16   | X-Y-Z axes accelerometer bias STD         | $mGal$  |
| 17~19   | X-Y-Z axes gyroscope scale factor STD     | $ppm$   |
| 20~22   | X-Y-Z axes accelerometer scale factor STD | $ppm$   |

### 2.3 Initial align

KF-GINS only supports initial alignment given all initial states currently. The initial states need to be set in the configuration file (kf-gins.yaml) before executing the program.

## 3 Datasets

### 3.1 Demo dataset

We offer a demo dataset with the configuration file, which is located in the **dataset** directory.

### 3.2 awesome-gins-datasets

Users can find our open-sourced datasets at **[awesome-gins-datasets](https://github.com/i2Nav-WHU/awesome-gins-datasets)**.

### 3.3 Your own dataset

The data formats used in KF-GINS are the same as the formats defined at **[awesome-gins-datasets](https://github.com/i2Nav-WHU/awesome-gins-datasets)**. You can follow the formats to prepare your own datasets.

## 4 License

The source code is released under GPLv3 license.

We are still working on improving the code reliability. For any technical issues, please contact Liqiang Wang (wlq@whu.edu.cn) or Hailiang Tang (thl@whu.edu.cn), or open an issue at this repository.
For commercial usage, please contact Prof. Xiaoji Niu (xjniu@whu.edu.cn).

[^1]: We also open-sourced [OB_GINS](https://github.com/i2Nav-WHU/OB_GINS), an optimization-based GNSS/INS integrated navigation system.
