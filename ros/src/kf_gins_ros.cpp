/*
 * KF-GINS: An EKF-Based GNSS/INS Integrated Navigation System
 *
 * ROS1 节点封装 / ROS1 wrapper node
 *
 * 这个文件只做"数据接口"的事: 把 ROS 话题喂给原来的 GIEngine, 再把滤波结果发成
 * nav_msgs/Odometry。滤波算法本身(src/kf-gins/)一行没动, 离线的 bin/KF-GINS 仍然照原样用。
 *
 * This file is only the data interface: it feeds ROS topics into the original GIEngine and
 * publishes the filtered result as nav_msgs/Odometry. The filter itself (src/kf-gins/) is
 * untouched and the offline binary bin/KF-GINS keeps working exactly as before.
 *
 * 用法 / usage:
 *   rosrun kf_gins_ros kf_gins_ros_node \
 *       _config:=/path/to/kf-gins.yaml _imu_topic:=/imu/data _gnss_topic:=/gnss/fix
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <algorithm>
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>
#include <tf2_ros/transform_broadcaster.h>

#include "common/angle.h"
#include "common/earth.h"
#include "common/rotation.h"
#include "kf-gins/gi_engine.h"
#include "kf-gins/gins_config.h"

namespace {

// 标准重力, 只用于把单位是 g 的加速度换成 m/s^2 (很多板卡, 例如 CHCNAV, 输出的就是 g)
// standard gravity, only used to convert accelerations reported in g into m/s^2
constexpr double kStandardGravity = 9.80665;

// 和 GIEngine::TIME_ALIGN_ERR 保持一致的时间对齐容差。观测时刻和某个 IMU 历元差在这以内,
// GIEngine 就认为两者对齐、直接更新那个历元, 所以"已经过去了"的判据也必须留出同样的余量,
// 否则时间戳正好等于上一历元的 GNSS 会被当成迟到丢掉, 而离线版本是会用它的
// the same time alignment tolerance as GIEngine::TIME_ALIGN_ERR: within it the engine treats a
// measurement as aligned with that IMU epoch, so the "already in the past" test must allow the
// same slack, otherwise a GNSS stamped exactly on the previous epoch would be dropped as late
// while the offline version does use it
constexpr double kTimeAlignErr = 0.001;

// NED -> ENU 的坐标变换; 它同时也是 ENU -> NED (自逆), 且 det = +1, 是个真旋转,
// 所以位置、速度、旋转矢量、协方差都能直接用它左乘/相似变换
// transform from NED to ENU; it is its own inverse and a proper rotation (det = +1), so
// positions, velocities, rotation vectors and covariances all transform with it directly
inline Eigen::Matrix3d nedToEnu() {
    Eigen::Matrix3d m;
    m << 0, 1, 0, 1, 0, 0, 0, 0, -1;
    return m;
}

// 前右下(FRD, KF-GINS 的载体系) -> 前左上(FLU, ROS REP-103 的载体系)
// forward-right-down (FRD, the body frame of KF-GINS) -> forward-left-up (FLU, ROS REP-103)
inline Eigen::Matrix3d frdToFlu() {
    return Eigen::Vector3d(1, -1, -1).asDiagonal();
}

} // namespace

class KfGinsRos {

public:
    KfGinsRos(ros::NodeHandle &nh, ros::NodeHandle &pnh)
        : nh_(nh)
        , pnh_(pnh) {

        ok_ = loadParameters();
        if (!ok_) {
            return;
        }

        // 发布器 / publishers
        odom_pub_ = pnh_.advertise<nav_msgs::Odometry>("odometry", 100);
        fix_pub_  = pnh_.advertise<sensor_msgs::NavSatFix>("fix", 100);
        path_pub_ = pnh_.advertise<nav_msgs::Path>("path", 2);
        gyrbias_pub_ = pnh_.advertise<geometry_msgs::Vector3Stamped>("gyro_bias", 10);
        accbias_pub_ = pnh_.advertise<geometry_msgs::Vector3Stamped>("accel_bias", 10);
        // 原点是 latched 的: 后接的节点随时上线都能拿到本次运行的局部坐标原点
        // the origin is latched so that downstream nodes can georeference at any time
        origin_pub_ = pnh_.advertise<sensor_msgs::NavSatFix>("origin", 1, true);

        // 订阅器。队列给得大一些: 对齐阶段和 rosbag play 加速回放时会瞬间涌进很多数据
        // subscribers with generous queues: alignment and fast rosbag playback burst a lot of data
        imu_sub_  = nh_.subscribe(imu_topic_, 2000, &KfGinsRos::imuCallback, this);
        gnss_sub_ = nh_.subscribe(gnss_topic_, 200, &KfGinsRos::gnssCallback, this);

        // 轮速计: 只有 yaml 里 wheelodom:true 时才订阅，两个开关都要打开才会真正用上轮速
        // wheel odometer: subscribed only when the yaml has wheelodom:true; both switches must be on
        // for the wheel speed to actually be used
        if (options_.wheelodomopt.enable) {
            if (wheelodom_topic_.empty()) {
                ROS_WARN("'wheelodom' is enabled in the configuration but '~wheelodom_topic' is empty; "
                         "wheel-odometer aiding will not run.");
            } else {
                wheelodom_sub_ = nh_.subscribe(wheelodom_topic_, 200, &KfGinsRos::wheelodomCallback, this);
                ROS_INFO_STREAM("Wheel-odometer aiding: ON, topic = " << wheelodom_topic_ << ", max gap = " << wheelodom_max_gap_
                                                                       << " s");
            }
        }

        report_timer_ = nh_.createTimer(ros::Duration(5.0), &KfGinsRos::reportTimer, this);

        path_.header.frame_id = world_frame_;

        ROS_INFO_STREAM("KF-GINS ROS node ready:"
                        << "\n    imu topic   : " << imu_topic_ << "\n    gnss topic  : " << gnss_topic_
                        << "\n    odometry    : " << pnh_.resolveName("odometry") << "\n    world frame : "
                        << world_frame_ << " (" << (output_enu_ ? "ENU" : "NED") << ")"
                        << "\n    body frame  : " << body_frame_ << " ("
                        << (output_enu_ ? "FLU, ROS convention" : "FRD, KF-GINS convention") << ")"
                        << "\n    align mode  : " << align_mode_);
    }

    bool ok() const {
        return ok_;
    }

    /**
     * @brief 节点退出前打印最终估计结果(零偏/比例因子/杆臂等慢变量)。这些量在reportTimer里
     *        每5秒也会打印一次，但混在滚动日志里不好找，退出时单独摘出来打一遍
     *        print the final estimate of the slowly-varying states (bias/scale/leverarm) right
     *        before the node exits. reportTimer already logs them every 5 s, but that scrolls by;
     *        this pulls them out once at shutdown so they are easy to find
     * */
    void printFinalSummary() const {
        if (!engine_) {
            ROS_WARN("KF-GINS never aligned, no final estimate to report.");
            return;
        }
        NavState nav = engine_->getNavState();
        ROS_INFO("KF-GINS final estimate @ t = %.3f s:", engine_->timestamp());
        ROS_INFO("  gyro bias : %.3f %.3f %.3f deg/h", nav.imuerror.gyrbias.x() * R2D * 3600,
                 nav.imuerror.gyrbias.y() * R2D * 3600, nav.imuerror.gyrbias.z() * R2D * 3600);
        ROS_INFO("  accel bias: %.3f %.3f %.3f mGal", nav.imuerror.accbias.x() * 1e5, nav.imuerror.accbias.y() * 1e5,
                 nav.imuerror.accbias.z() * 1e5);
        if (options_.wheelodomopt.enable) {
            ROS_INFO("  wheelodom scale: %.3f %%", engine_->getWheelOdomScale() * 1e2);
        }
        if (options_.antlever_est) {
            Eigen::Vector3d lever = engine_->getAntennaLeverArm();
            ROS_INFO("  antenna leverarm: %.3f %.3f %.3f m  (configured antlever was %.3f %.3f %.3f m)", lever.x(),
                     lever.y(), lever.z(), options_.antlever.x(), options_.antlever.y(), options_.antlever.z());
        }
    }

private:
    // ========================================================================
    // 参数 / parameters
    // ========================================================================
    bool loadParameters() {

        pnh_.param<std::string>("imu_topic", imu_topic_, "/imu/data");
        pnh_.param<std::string>("gnss_topic", gnss_topic_, "/gnss/fix");
        // 轮速计话题, 参照 nav_msgs/Odometry 的定义: 取 twist.twist.linear.x 作为车体系
        // 前向速度(该话题的 twist 通常就是表达在车体/base_link系下的, 和 KF-GINS 需要的
        // 前向速度定义一致)。留空表示不接轮速, 即使 yaml 里 wheelodom:true 也不会订阅。
        // wheel-odometer topic, following the nav_msgs/Odometry convention: twist.twist.linear.x
        // is taken as the forward velocity in the vehicle frame (that topic's twist is normally
        // expressed in the vehicle/base_link frame already, matching what KF-GINS wants here).
        // Empty means no odometer input, even if the yaml has wheelodom:true.
        pnh_.param<std::string>("wheelodom_topic", wheelodom_topic_, "");
        // 轮速数据最大允许陈旧时间 [s]: 超过这个间隔就认为轮速失效, 该IMU历元当作没有轮速
        // (wheelodomvalid=false), 不会拿一个过期很久的速度值去当前向速度约束。
        // maximum allowed staleness of the wheel-speed sample [s]: beyond it the odometer is
        // treated as unavailable for this IMU epoch (wheelodomvalid=false), so a long-stale speed value
        // never gets used as the forward-velocity constraint.
        pnh_.param<double>("wheelodom_max_gap", wheelodom_max_gap_, 0.5);
        pnh_.param<std::string>("world_frame", world_frame_, "utm");
        pnh_.param<std::string>("body_frame", body_frame_, "imu_link");
        pnh_.param<bool>("publish_tf", publish_tf_, true);
        pnh_.param<bool>("output_enu", output_enu_, true);
        pnh_.param<bool>("twist_in_body", twist_in_body_, true);
        // 默认发布IMU中心的位姿(滤波状态本身)。
        // 打开后改发GNSS天线相位中心的位姿
        // (state.pos经杆臂换算过去，用的是当前杆臂估计，杆臂在线估计开着时会跟着一起收敛)，
        // 这样输出轨迹的每一时刻(包括高程)都和原始GNSS天线报的是同一个物理点，
        // 不再夹带杆臂本身的常值偏移和随姿态变化的投影。
        // by default the published pose is the IMU centre (the filter state itself). When on,
        // the published pose is instead the GNSS antenna phase centre (state.pos translated by
        // the current leverarm estimate -- which itself keeps converging if antlever_est is on),
        // so the output trajectory (height included) tracks the very same physical point the raw
        // GNSS antenna reports, instead of carrying the leverarm's constant offset and its
        // attitude-dependent projection.
        pnh_.param<bool>("publish_at_antenna", publish_at_antenna_, false);
        // X/Y还是相对对齐原点的局部坐标(经纬度没法直接塞进pose.position)，但Z换成绝对大地高，
        // 不再是"从对齐点爬升了多少"，而是和GNSS本身报的高程同一个数, 换运行、换原点都不会变
        // X/Y stay local coordinates about the alignment origin (lat/lon cannot be stuffed into
        // pose.position directly), but Z is switched to the absolute geodetic height -- no longer
        // "climbed how much since alignment", but the same number GNSS itself reports, unaffected
        // by which run or which alignment point was used
        pnh_.param<bool>("publish_absolute_z", publish_absolute_z_, false);
        pnh_.param<double>("path_interval", path_interval_, 0.2);
        pnh_.param<int>("path_max_size", path_max_size_, 20000);
        pnh_.param<double>("output_interval", output_interval_, 0.0);

        // 配置文件: 复用离线版本那份 kf-gins.yaml, 滤波参数完全同一套语义
        // configuration file: the very same kf-gins.yaml the offline binary reads
        std::string configfile;
        pnh_.param<std::string>("config", configfile, "");
        if (configfile.empty()) {
            ROS_ERROR("Parameter '~config' is empty. Please point it at a kf-gins.yaml file.");
            return false;
        }
        YAML::Node config;
        try {
            config = YAML::LoadFile(configfile);
        } catch (std::exception &e) {
            ROS_ERROR_STREAM("Failed to read configuration file '" << configfile << "': " << e.what()
                                                                  << "\nThe path must point at the .yaml file itself.");
            return false;
        }
        if (!loadGinsOptions(config, options_)) {
            ROS_ERROR("Error occurs in the configuration file!");
            return false;
        }

        // 这几项离线版本是从 yaml 里读的, 这里也照读, 再允许 ROS 参数覆盖,
        // 这样同一份 yaml 在线离线都能用
        // these come from the yaml in the offline version; read them the same way here and let ROS
        // parameters override, so one yaml file serves both paths
        double yaml_maxgap = readYaml(config, "imumaxgap", 0.1);
        double yaml_ginter = readYaml(config, "gnssinterval", 10.0);
        bool yaml_swapxy   = readYaml(config, "imuswapxy", false);
        int yaml_rate      = readYaml(config, "imudatarate", 200);

        pnh_.param<double>("imu_max_gap", imu_max_gap_, yaml_maxgap);
        pnh_.param<double>("gnss_interval", gnss_interval_, yaml_ginter);
        // gnss_rate (Hz) 是 gnss_interval 的友好别名; 若同时设置, gnss_rate 优先
        // gnss_rate (Hz) is a friendlier alias for gnss_interval; if both are set, gnss_rate wins
        double gnss_rate = 0.0;
        pnh_.param<double>("gnss_rate", gnss_rate, 0.0);
        if (gnss_rate > 0.0) {
            gnss_interval_ = 1.0 / gnss_rate;
        }
        pnh_.param<bool>("imu_swap_xy", imu_swap_xy_, yaml_swapxy);
        pnh_.param<int>("imu_rate", imu_rate_, yaml_rate);

        // IMU 原始数据的坐标系和单位。KF-GINS 要求 前-右-下 / rad/s / m/s^2
        // frame and units of the raw IMU. KF-GINS wants forward-right-down, rad/s and m/s^2
        pnh_.param<std::string>("imu_frame", imu_frame_, "flu");
        pnh_.param<std::string>("gyro_unit", gyro_unit_, "rad/s");
        pnh_.param<std::string>("accel_unit", accel_unit_, "m/s^2");
        if (!buildImuTransform()) {
            return false;
        }

        // 角速度/比力 -> 采样间隔内的增量, 用哪种积分。默认梯形(前后两帧取平均), 比矩形少一阶误差。
        // rectangle 只用当前帧的瞬时值乘 dt, 它的用处是: 当数据本身是从增量反算出来的速率时
        // (例如用 IMU.txt 回放来和离线结果对账), 矩形能把原始增量原封不动还原出来。
        // rule for turning rates into per-interval increments. Trapezoidal (the mean of the two
        // samples) by default, one order better than the rectangular rule. 'rectangle' exists so
        // that data derived from increments -- e.g. replaying IMU.txt to cross-check the offline
        // result -- reproduces the original increments bit for bit.
        pnh_.param<std::string>("imu_integration", imu_integration_, "trapezoid");
        if (imu_integration_ != "trapezoid" && imu_integration_ != "rectangle") {
            ROS_ERROR_STREAM("Unknown '~imu_integration': " << imu_integration_ << " (trapezoid | rectangle)");
            return false;
        }
        trapezoid_ = (imu_integration_ == "trapezoid");

        // 时间同步: GNSS 相对 IMU 总是晚到(解算+传输), 所以处理落后最新 IMU 一个 sync_delay,
        // 给 GNSS 留出追上来的时间。滤波要求观测按时间顺序进来, 迟到的历元只能丢掉。
        // 代价就是 sync_delay 的输出延迟, 想要低延迟就调小, 但会丢更多 GNSS。
        // time sync: GNSS always arrives later than IMU (solution + transport), so processing lags
        // the newest IMU by sync_delay to let GNSS catch up. The filter needs measurements in time
        // order, so late epochs must be dropped. The price is sync_delay of output latency.
        pnh_.param<double>("sync_delay", sync_delay_, 0.10);

        // GNSS 观测噪声。协方差类型是 UNKNOWN、或者协方差里有非正数/NaN 时用 gnss_std 兜底;
        // gnss_max_std 用来直接丢掉明显不可信的解(单点定位、多路径), 0 表示不检查
        // GNSS measurement noise: gnss_std is the fallback when the covariance is UNKNOWN or
        // contains non-positive/NaN entries; gnss_max_std rejects obviously bad fixes (0 disables)
        std::vector<double> gstd{0.5, 0.5, 1.0};
        if (pnh_.hasParam("gnss_std") && !pnh_.getParam("gnss_std", gstd)) {
            // roscpp 的命令行私有参数(rosrun 后面那些 _name:=value)只会把值当 int/double/bool/string
            // 解析, **不会**解析 YAML 列表 —— 写 _gnss_std:=[0.05,0.05,0.10] 会存成一个字符串,
            // getParam<vector<double>> 取不到, 于是悄悄用默认的 0.5 m。观测噪声差一个数量级,
            // 滤波结果会明显变松(实测这个坑让残差从 3 cm 变成 26 cm), 但没有任何报错。
            // 所以这里必须硬失败, 而不是回落到默认值。
            // roscpp parses command-line private parameters (the _name:=value after rosrun) as
            // int/double/bool/string only -- it does NOT parse YAML lists, so _gnss_std:=[...] is
            // stored as a string, getParam<vector<double>> fails, and the default 0.5 m is used
            // silently. That is an order of magnitude of measurement noise (measured: the residual
            // went from 3 cm to 26 cm) with no error anywhere, so fail hard instead.
            ROS_ERROR("Parameter '~gnss_std' exists but is not a list of 3 numbers. A list cannot be "
                      "passed as 'rosrun ... _gnss_std:=[...]' (roscpp parses only scalars there). Use a "
                      "launch file:\n    <rosparam param=\"gnss_std\">[0.05, 0.05, 0.10]</rosparam>\n"
                      "or:\n    rosparam set /<node>/gnss_std \"[0.05, 0.05, 0.10]\"");
            return false;
        }
        if (gstd.size() != 3) {
            ROS_ERROR("Parameter '~gnss_std' must have 3 elements [north, east, down].");
            return false;
        }
        gnss_std_ = Eigen::Vector3d(gstd.data());
        pnh_.param<double>("gnss_max_std", gnss_max_std_, 10.0);
        pnh_.param<bool>("gnss_require_fix", gnss_require_fix_, true);

        // 初始对齐。离线版本的初始位置/速度/姿态是人肉填在 yaml 里的, 在线跑不能这么干。
        //   motion: 等车动起来, 用 GNSS 位置差分出的速度定航向, 水平姿态用静止段的加计调平
        //   static: 第一个 GNSS 定位置, 速度置零, 加计调平定水平姿态, 航向用 yaml 的 initatt
        //   config: 完全照 yaml 的 initpos/initvel/initatt 初始化(重放已知数据集时用)
        // initial alignment. The offline version takes the initial state from the yaml by hand,
        // which is not an option online.
        //   motion: wait until the vehicle moves, take the heading from the GNSS-differenced
        //           velocity and the roll/pitch from accelerometer levelling of a static interval
        //   static: first GNSS as position, zero velocity, levelled roll/pitch, yaw from the yaml
        //   config: use initpos/initvel/initatt from the yaml verbatim (replaying a known dataset)
        pnh_.param<std::string>("align_mode", align_mode_, "motion");
        if (align_mode_ != "motion" && align_mode_ != "static" && align_mode_ != "config") {
            ROS_ERROR_STREAM("Unknown '~align_mode': " << align_mode_ << " (motion | static | config)");
            return false;
        }
        pnh_.param<double>("align_speed", align_speed_, 2.0);
        pnh_.param<double>("align_window", align_window_, 1.0);
        pnh_.param<double>("align_yaw_std", align_yaw_std_, 5.0);
        pnh_.param<double>("level_max_speed", level_max_speed_, 0.5);
        align_yaw_std_ *= D2R;

        pnh_.param<bool>("use_header_stamp", use_header_stamp_, true);

        // TUM 格式轨迹输出文件, 空字符串表示不输出
        // TUM trajectory output file; empty string disables it
        pnh_.param<std::string>("tum_file", tum_file_, "");
        if (!tum_file_.empty()) {
            tum_ofs_.open(tum_file_, std::ios::out | std::ios::trunc);
            if (!tum_ofs_.is_open()) {
                ROS_ERROR_STREAM("Cannot open TUM trajectory file for writing: '" << tum_file_ << "'");
                return false;
            }
            tum_ofs_ << std::fixed << std::setprecision(9);
            ROS_INFO_STREAM("TUM trajectory will be saved to: " << tum_file_);
        }

        options_.print_options();
        ROS_INFO_STREAM(" - IMU frame: " << imu_frame_ << (imu_swap_xy_ ? " + x/y swapped" : "") << ", gyro in "
                                         << gyro_unit_ << ", accel in " << accel_unit_ << ", " << imu_integration_
                                         << " integration"
                                         << "\n - GNSS fallback std (used when the NavSatFix covariance is "
                                            "UNKNOWN): "
                                         << gnss_std_.transpose() << " m (north-east-down)"
                                         << "\n - IMU gap threshold: " << imu_max_gap_ << " s"
                                         << "\n - GNSS/IMU sync delay: " << sync_delay_ << " s"
                                         << (options_.wheelodomopt.enable
                                                 ? "\n - Wheel-odometer topic: " +
                                                       (wheelodom_topic_.empty() ? std::string("(none, disabled)")
                                                                            : wheelodom_topic_)
                                                 : "")
                                         << (gnss_interval_ > 0
                                                 ? "\n - GNSS decimated to " + std::to_string(1.0 / gnss_interval_) +
                                                       " Hz"
                                                 : ""));
        return true;
    }

    template <typename T>
    static T readYaml(const YAML::Node &config, const std::string &key, const T &fallback) {
        try {
            if (config[key]) {
                return config[key].as<T>();
            }
        } catch (std::exception &) {
        }
        return fallback;
    }

    // 原始 IMU 三轴 -> KF-GINS 的前右下。用一个 3x3 矩阵表示, 预设之外的安装方式
    // 只要往这里加一个分支即可
    // raw IMU axes -> the forward-right-down frame of KF-GINS, expressed as a 3x3 matrix
    bool buildImuTransform() {

        if (imu_frame_ == "frd") {
            // 已经是前右下, 不动 / already forward-right-down
            imu_rot_ = Eigen::Matrix3d::Identity();
        } else if (imu_frame_ == "flu") {
            // ROS REP-103 的标准载体系: 前左上 / the ROS standard body frame
            imu_rot_ = frdToFlu(); // 自逆 / self-inverse
        } else if (imu_frame_ == "rfu") {
            // 右前上, 例如 CHCNAV hcinspvatzcb 的 vehicle_* 字段
            // right-forward-up, e.g. the vehicle_* fields of CHCNAV hcinspvatzcb
            imu_rot_ << 0, 1, 0, 1, 0, 0, 0, 0, -1;
        } else {
            ROS_ERROR_STREAM("Unknown '~imu_frame': " << imu_frame_ << " (frd | flu | rfu)");
            return false;
        }

        if (imu_swap_xy_) {
            // 兼容 yaml 里的 imuswapxy: 只对调分量, 不管手性。这是个应急开关,
            // 真实安装关系应该用 imu_frame 表达
            // kept for compatibility with 'imuswapxy' in the yaml: it only relabels the two
            // components regardless of handedness. Prefer expressing the real mounting via imu_frame
            Eigen::Matrix3d swap;
            swap << 0, 1, 0, 1, 0, 0, 0, 0, 1;
            imu_rot_ = swap * imu_rot_;
            ROS_WARN("imu_swap_xy is on: IMU x/y components are swapped after the frame transform.");
        }

        if (gyro_unit_ == "rad/s") {
            gyro_scale_ = 1.0;
        } else if (gyro_unit_ == "deg/s") {
            gyro_scale_ = D2R;
        } else {
            ROS_ERROR_STREAM("Unknown '~gyro_unit': " << gyro_unit_ << " (rad/s | deg/s)");
            return false;
        }

        if (accel_unit_ == "m/s^2") {
            accel_scale_ = 1.0;
        } else if (accel_unit_ == "g") {
            accel_scale_ = kStandardGravity;
        } else {
            ROS_ERROR_STREAM("Unknown '~accel_unit': " << accel_unit_ << " (m/s^2 | g)");
            return false;
        }
        return true;
    }

    // ========================================================================
    // 回调 / callbacks
    //
    // 用单线程 spinner, 两个回调天然串行, 所以下面所有状态都不需要加锁。
    // 21 维滤波在 200 Hz 上的耗时远小于一个采样间隔, 直接在回调里跑得完。
    // A single-threaded spinner serialises both callbacks, so none of the state below needs a
    // lock. A 21-state filter at 200 Hz costs far less than one sampling interval.
    // ========================================================================
    void imuCallback(const sensor_msgs::ImuConstPtr &msg) {

        double time = use_header_stamp_ ? msg->header.stamp.toSec() : ros::Time::now().toSec();
        imu_count_++;

        Eigen::Vector3d gyr(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
        Eigen::Vector3d acc(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
        gyr = imu_rot_ * gyr * gyro_scale_;
        acc = imu_rot_ * acc * accel_scale_;

        if (!has_last_imu_) {
            has_last_imu_  = true;
            last_imu_time_ = time;
            last_gyr_      = gyr;
            last_acc_      = acc;
            return;
        }

        double dt = time - last_imu_time_;
        if (dt <= 0) {
            // 时间戳没有前进: 重复帧或乱序帧。增量没法定义, 直接丢
            // the stamp did not advance: duplicated or out-of-order frame, no increment to form
            ROS_WARN_THROTTLE(5.0, "IMU timestamp did not advance (dt = %.6f s), sample dropped.", dt);
            imu_bad_dt_++;
            return;
        }

        // ROS 的 IMU 消息给的是角速度和比力, KF-GINS 要的是一个采样间隔内的增量。
        // 用梯形积分(前后两帧的均值乘 dt), 比直接用当前帧的瞬时值乘 dt 少一阶误差。
        // ROS publishes angular rate and specific force; KF-GINS wants the increments over one
        // sampling interval. Trapezoidal integration (mean of the two samples times dt) is one
        // order more accurate than the rectangular rule.
        IMU imu;
        imu.time   = time;
        imu.dt     = dt;
        imu.dtheta = trapezoid_ ? Eigen::Vector3d(0.5 * (last_gyr_ + gyr) * dt) : Eigen::Vector3d(gyr * dt);
        imu.dvel   = trapezoid_ ? Eigen::Vector3d(0.5 * (last_acc_ + acc) * dt) : Eigen::Vector3d(acc * dt);

        // 轮速: 零阶保持最近一次收到的车体前向速度, 换算成和dtheta/dvel同样的增量形式。
        // 超过 wheelodom_max_gap 没收到新的轮速就当作没有(wheelodomvalid=false), 不拿陈旧值去约束。
        // wheel speed: zero-order hold the most recently received forward speed, converted into
        // the same increment convention as dtheta/dvel. If no fresh sample arrived within
        // wheelodom_max_gap, treat it as unavailable (wheelodomvalid=false) rather than using a stale value.
        bool wheelodom_fresh = has_wheelodom_ && std::fabs(time - last_wheelodom_time_) < wheelodom_max_gap_;
        imu.wheelodomvel     = wheelodom_fresh ? last_wheelodom_speed_ * dt : 0.0;
        imu.wheelodomvalid   = wheelodom_fresh;

        last_imu_time_ = time;
        last_gyr_      = gyr;
        last_acc_      = acc;

        imubuf_.push_back(imu);
        // 缓存上限只是个保险, 正常情况下 process() 每帧都会把它清到只剩 sync_delay 那点
        // the cap is just a safety net; process() normally drains it down to sync_delay worth
        while (imubuf_.size() > 20000) {
            imubuf_.pop_front();
        }

        // 对齐用的调平滑窗, 只保留最近 align_window 秒
        // levelling window for alignment, only the most recent align_window seconds
        if (!engine_) {
            levelwin_.push_back(imu);
            while (!levelwin_.empty() && levelwin_.back().time - levelwin_.front().time > align_window_) {
                levelwin_.pop_front();
            }
        }

        process();
    }

    void gnssCallback(const sensor_msgs::NavSatFixConstPtr &msg) {

        gnss_count_++;

        if (gnss_require_fix_ && msg->status.status == sensor_msgs::NavSatStatus::STATUS_NO_FIX) {
            ROS_WARN_THROTTLE(5.0, "GNSS reports NO_FIX, epoch skipped.");
            gnss_rejected_++;
            return;
        }
        if (!std::isfinite(msg->latitude) || !std::isfinite(msg->longitude) || !std::isfinite(msg->altitude)) {
            ROS_WARN_THROTTLE(5.0, "GNSS position is not finite, epoch skipped.");
            gnss_rejected_++;
            return;
        }

        GNSS gnss;
        gnss.time    = use_header_stamp_ ? msg->header.stamp.toSec() : ros::Time::now().toSec();
        gnss.blh     = Eigen::Vector3d(msg->latitude * D2R, msg->longitude * D2R, msg->altitude);
        gnss.std     = extractGnssStd(*msg);
        gnss.isvalid = true;

        if (gnss_max_std_ > 0 && gnss.std.maxCoeff() > gnss_max_std_) {
            ROS_WARN_THROTTLE(5.0, "GNSS std [%.2f %.2f %.2f] m exceeds gnss_max_std = %.2f m, epoch skipped.",
                              gnss.std[0], gnss.std[1], gnss.std[2], gnss_max_std_);
            gnss_rejected_++;
            return;
        }

        // 抽稀: 和离线版本用同一套判据(时间戳落在哪个 interval 长的区间, 每区间只留第一个),
        // 这样"把 10 Hz 抽成 1 Hz 看惯导侧改进"的实验在线也能复现
        // decimation with the same rule as the offline version (one epoch per interval-long bin),
        // so the "decimate 10 Hz to 1 Hz to expose the INS-side improvements" experiment is
        // reproducible online as well
        if (gnss_interval_ > 0) {
            auto bin = static_cast<long long>(std::floor(gnss.time / gnss_interval_));
            if (bin == gnss_lastbin_) {
                gnss_decimated_++;
                return;
            }
            gnss_lastbin_ = bin;
        }

        gnssbuf_.push_back(gnss);
        while (gnssbuf_.size() > 200) {
            gnssbuf_.pop_front();
        }

        // 对齐用的GNSS滑窗。航向要靠位置差分出来的速度方向定, 基线越长航向越准:
        // 相邻两个历元(0.1 s, 车速9 m/s => 0.9 m 基线)配上 1.6 cm 的位置噪声, 航向1σ约1.4°;
        // 拉到 1 s(9 m 基线)就降到 0.15° 量级。实测这件事很要紧 —— 位置观测的滤波器对航向
        // 只有很弱的可观性, 初始航向错了之后自己纠不回来(实测 1° 的初始误差会长到 8°),
        // 所以宁可多等 1 s 也要把初始航向定准。
        // GNSS window for the alignment. The heading comes from the direction of the
        // position-differenced velocity, so a longer baseline is a better heading: two adjacent
        // epochs (0.1 s, 0.9 m at 9 m/s) with 1.6 cm position noise give a 1-sigma heading of
        // ~1.4 deg, while a 1 s / 9 m baseline gives ~0.15 deg. This matters: a position-only
        // filter observes heading very weakly and never recovers from a bad initial value
        // (measured on this dataset: an initial 1 deg error grew to 8 deg), so waiting one extra
        // second for a good heading is well worth it.
        if (!engine_) {
            gnsswin_.push_back(gnss);
            while (gnsswin_.size() > 2 && gnsswin_.back().time - gnsswin_.front().time > align_window_) {
                gnsswin_.pop_front();
            }
        }

        process();
    }

    // 轮速计回调。只做一件事: 记住"最新一次收到的车体前向速度和它的时刻", 不在这里推进
    // 滤波(推进交给 imuCallback/process(), 和 GNSS 的处理方式不同 —— GNSS 是稀疏的离散
    // 观测按时间对齐着送进 GIEngine, 轮速则是"零阶保持"到每一个IMU历元, 因为轮速的采样率
    // 通常远低于IMU且变化缓慢, 没必要单独做时间内插)。
    // wheel-odometer callback. It only remembers "the most recently received forward speed and
    // its timestamp"; advancing the filter is left to imuCallback/process(), unlike GNSS which is
    // a sparse discrete measurement fed into GIEngine time-aligned. The wheel speed is instead
    // zero-order-held onto every IMU epoch, since its own rate is normally far below the IMU's and
    // it varies slowly, so interpolating it is not worth the complexity.
    void wheelodomCallback(const nav_msgs::OdometryConstPtr &msg) {

        wheelodom_count_++;

        double speed = msg->twist.twist.linear.x;
        if (!std::isfinite(speed)) {
            ROS_WARN_THROTTLE(5.0, "Wheel-odometer forward speed is not finite, sample dropped.");
            return;
        }

        last_wheelodom_speed_ = speed;
        last_wheelodom_time_  = use_header_stamp_ ? msg->header.stamp.toSec() : ros::Time::now().toSec();
        has_wheelodom_        = true;
    }

    // NavSatFix 的协方差是 ENU 顺序的行主序 3x3, KF-GINS 的 std 是北东地
    // the NavSatFix covariance is a row-major 3x3 in ENU order, KF-GINS wants north-east-down std
    Eigen::Vector3d extractGnssStd(const sensor_msgs::NavSatFix &msg) const {

        if (msg.position_covariance_type == sensor_msgs::NavSatFix::COVARIANCE_TYPE_UNKNOWN) {
            return gnss_std_;
        }

        const double var_e = msg.position_covariance[0];
        const double var_n = msg.position_covariance[4];
        const double var_u = msg.position_covariance[8];
        if (!std::isfinite(var_n) || !std::isfinite(var_e) || !std::isfinite(var_u) || var_n <= 0 || var_e <= 0 ||
            var_u <= 0) {
            ROS_WARN_THROTTLE(10.0, "GNSS covariance is not usable, falling back to the '~gnss_std' parameter.");
            return gnss_std_;
        }
        return {std::sqrt(var_n), std::sqrt(var_e), std::sqrt(var_u)};
    }

    // ========================================================================
    // 初始对齐 / initial alignment
    // ========================================================================

    // 加计调平: 静止时比力就是 -g 在载体系的投影, 由此解出横滚和俯仰。
    // 航向解不出来 —— 重力矢量绕垂轴旋转不变, 这正是航向要靠运动或者外部输入的原因。
    // accelerometer levelling: at rest the specific force is -g projected into the body frame,
    // which gives roll and pitch. It cannot give yaw: gravity is invariant under rotation about
    // the vertical, which is exactly why yaw needs motion or an external source.
    bool levelFromWindow(const Eigen::Vector3d &blh, Eigen::Vector2d &roll_pitch) const {

        if (levelwin_.size() < 10) {
            return false;
        }
        double span = levelwin_.back().time - levelwin_.front().time;
        if (span < 0.5 * align_window_) {
            return false;
        }

        Eigen::Vector3d dvel = Eigen::Vector3d::Zero(), dtheta = Eigen::Vector3d::Zero();
        double dt = 0;
        for (const auto &imu : levelwin_) {
            dvel += imu.dvel;
            dtheta += imu.dtheta;
            dt += imu.dt;
        }
        if (dt <= 0) {
            return false;
        }
        Eigen::Vector3d f = dvel / dt;   // 比力均值 / mean specific force
        Eigen::Vector3d w = dtheta / dt; // 角速度均值 / mean angular rate

        // 只有窗内确实"安静"才认这个调平结果: 比力模接近重力, 且角速度很小。
        // 否则说明车在动, 此时比力里混着运动加速度, 调平会把加速度当成倾角。
        // only trust the levelling if the window really is quiet: |f| close to gravity and a small
        // angular rate. Otherwise the vehicle is moving and the levelling would read the
        // manoeuvre acceleration as a tilt.
        double g = Earth::gravity(blh);
        if (std::abs(f.norm() - g) > 0.5 || w.norm() > 1.0 * D2R) {
            return false;
        }

        roll_pitch[0] = atan2(-f[1], -f[2]);
        roll_pitch[1] = atan2(f[0], std::sqrt(f[1] * f[1] + f[2] * f[2]));
        return true;
    }

    // 两个 GNSS 历元差分出北东地速度。GNSS 只给位置, 航向只能从这里来
    // north-east-down velocity differenced from two GNSS epochs; with position-only GNSS this is
    // the only source of heading
    static Eigen::Vector3d gnssVelocity(const GNSS &pre, const GNSS &cur) {
        double dt = cur.time - pre.time;
        if (dt <= 0) {
            return Eigen::Vector3d::Zero();
        }
        return Earth::DR(cur.blh) * (cur.blh - pre.blh) / dt;
    }

    bool tryAlign() {

        if (align_mode_ == "config") {
            // yaml 里已经写好了初始状态, 拿到第一帧 IMU 就能起
            // the yaml already carries the initial state, the first IMU frame is enough
            if (imubuf_.empty()) {
                return false;
            }
            ROS_INFO("Alignment: using initpos/initvel/initatt from the configuration file.");
            return startEngine(options_.initstate.pos, imubuf_.front().time);
        }

        if (gnsswin_.empty()) {
            return false;
        }
        const GNSS &newest = gnsswin_.back();

        // 调平必须在车真的停着的时候做, 判据只能是 GNSS 速度 —— 光看 IMU 是分不出"倾角"和
        // "水平加速度"的: 匀速巡航时角速度很小、比力的模也正好等于重力(9 m/s 巡航时水平分量
        // 0.4 m/s^2 只让模长多 0.008 m/s^2), 所以纯 IMU 判据会把巡航当成静止, 把车的纵向加速度
        // 读成俯仰角。实测这么干会给出 0.5~1.3 deg 的横滚/俯仰误差。
        // 停车时能调平就赶紧存下来: 车一起步就再也没有机会了。
        // Levelling is only valid while the vehicle really is stopped, and only GNSS can tell:
        // the IMU alone cannot separate a tilt from a horizontal acceleration -- while cruising at
        // constant speed the angular rate is small and |f| still equals gravity (a 0.4 m/s^2
        // horizontal component at 9 m/s changes the magnitude by 0.008 m/s^2), so an IMU-only test
        // accepts cruising and reads the longitudinal acceleration as pitch. Measured: 0.5~1.3 deg
        // of roll/pitch error. Latch the levelling as soon as it succeeds -- once the vehicle
        // pulls away there is no second chance.
        Eigen::Vector2d rp;
        if (gnsswin_.size() >= 2) {
            Eigen::Vector3d v_now = gnssVelocity(gnsswin_[gnsswin_.size() - 2], newest);
            if (v_now.head(2).norm() < level_max_speed_ && levelFromWindow(newest.blh, rp)) {
                level_rp_  = rp;
                has_level_ = true;
            }
        }

        Eigen::Vector3d euler = options_.initstate.euler; // 缺省用 yaml 的姿态 / fall back to the yaml
        Eigen::Vector3d vel   = Eigen::Vector3d::Zero();
        Eigen::Vector3d attstd = options_.initstate_std.euler;

        if (align_mode_ == "static") {
            if (!has_level_) {
                ROS_INFO_THROTTLE(2.0, "Alignment (static): waiting for a stopped, quiet interval to level "
                                       "(needs GNSS speed < %.2f m/s)...",
                                  level_max_speed_);
                return false;
            }
            euler[0] = level_rp_[0];
            euler[1] = level_rp_[1];
            ROS_INFO("Alignment (static): levelled roll = %.3f deg, pitch = %.3f deg, yaw = %.3f deg from config.",
                     euler[0] * R2D, euler[1] * R2D, euler[2] * R2D);
        } else {
            // motion: 等车动起来, 用长基线的 GNSS 位移方向定航向
            // motion: wait for the vehicle to move, heading from a long-baseline GNSS displacement
            if (gnsswin_.size() < 2) {
                return false;
            }
            const GNSS &oldest = gnsswin_.front();
            double baseline_dt = newest.time - oldest.time;
            if (baseline_dt < 0.5 * align_window_) {
                ROS_INFO_THROTTLE(2.0, "Alignment (motion): collecting the heading baseline, %.2f s of %.2f s",
                                  baseline_dt, align_window_);
                return false;
            }

            Eigen::Vector3d v_long  = gnssVelocity(oldest, newest);
            Eigen::Vector3d v_short = gnssVelocity(gnsswin_[gnsswin_.size() - 2], newest);
            double speed            = v_long.head(2).norm();
            if (speed < align_speed_) {
                ROS_INFO_THROTTLE(2.0,
                                  "Alignment (motion): waiting for motion, GNSS speed %.2f m/s < align_speed %.2f m/s",
                                  speed, align_speed_);
                return false;
            }

            // 长基线的方向是这段弦的方向, 只有走直线时它才等于对齐时刻的瞬时航向。
            // 用最后一小段的方向做直线性检查: 两者差太多说明在转弯, 再等下一批。
            // the long baseline gives the direction of a chord, which equals the instantaneous
            // heading only while driving straight. Compare it against the direction of the last
            // short segment: a large difference means the vehicle is turning, so wait
            double dpsi = atan2(v_short[1], v_short[0]) - atan2(v_long[1], v_long[0]);
            dpsi        = atan2(sin(dpsi), cos(dpsi));
            if (std::abs(dpsi) > 10.0 * D2R) {
                ROS_INFO_THROTTLE(2.0, "Alignment (motion): vehicle is turning (%.1f deg over the baseline), waiting",
                                  dpsi * R2D);
                return false;
            }

            // 速度状态用最后一小段(它才是对齐时刻附近的速度), 航向用长基线
            // the velocity state comes from the last short segment (that is the velocity near the
            // alignment epoch) while the heading comes from the long baseline
            vel      = v_short;
            euler[2] = atan2(v_long[1], v_long[0]);
            if (has_level_) {
                euler[0] = level_rp_[0];
                euler[1] = level_rp_[1];
            } else {
                ROS_WARN("Alignment (motion): no quiet window was seen, roll/pitch taken from the config file.");
            }

            // 初始速度和航向的标准差按各自基线上的 GNSS 位置噪声算出来, 而不是照抄 yaml ——
            // yaml 里那两个值是给"初始状态来自真值"准备的, 这里的初始状态是现算的, 差着一两个
            // 量级。给虚低的标准差会让滤波过分相信初值, 反而更慢收敛。
            // align_yaw_std 作为航向标准差的下限: 速度方向和 IMU 前向之间还有安装角和侧滑,
            // 那部分误差 GNSS 噪声算不出来。
            // derive the initial velocity and heading std from the GNSS position noise over the
            // respective baseline instead of copying the yaml: those yaml values assume the initial
            // state came from a reference solution, while here it is computed on the spot. An
            // over-optimistic std makes the filter trust a bad initial value and converge slower.
            // align_yaw_std floors the heading std, because the angle between the velocity
            // direction and the IMU forward axis (mounting misalignment, sideslip) is not something
            // the GNSS noise can predict.
            double short_dt = newest.time - gnsswin_[gnsswin_.size() - 2].time;
            double pos_std  = newest.std.head(2).norm();
            if (short_dt > 0) {
                double velstd              = M_SQRT2 * pos_std / short_dt;
                options_.initstate_std.vel = Eigen::Vector3d::Constant(std::max(velstd, 0.05));
            }
            attstd[2] = std::max(align_yaw_std_, atan2(M_SQRT2 * pos_std, speed * baseline_dt));

            ROS_INFO("Alignment (motion): speed = %.2f m/s over a %.2f s baseline, yaw = %.3f deg (std %.2f deg), "
                     "roll = %.3f deg, pitch = %.3f deg",
                     speed, baseline_dt, euler[2] * R2D, attstd[2] * R2D, euler[0] * R2D, euler[1] * R2D);
        }

        // GNSS 给的是天线相位中心的位置, 滤波的状态是 IMU 中心的位置, 差一个杆臂。
        // 更新的时候 gnssUpdate() 会处理这一项, 初始化时也补上, 否则一上来就有一个杆臂大小的偏差
        // GNSS reports the antenna phase centre while the filter state is the IMU centre; they
        // differ by the lever arm. gnssUpdate() accounts for it during updates, so do the same at
        // initialisation, otherwise the state starts off by a lever-arm-sized offset
        Eigen::Matrix3d cbn = Rotation::euler2matrix(euler);
        Eigen::Vector3d pos = newest.blh - Earth::DRi(newest.blh) * cbn * options_.antlever;

        options_.initstate.pos       = pos;
        options_.initstate.vel       = vel;
        options_.initstate.euler     = euler;
        options_.initstate_std.pos   = newest.std;
        options_.initstate_std.euler = attstd;

        return startEngine(pos, newest.time);
    }

    // 用当前 options_ 里的初始状态构造滤波器, 并把对齐时刻之前的 IMU 丢掉
    // construct the filter from the initial state in options_ and drop the IMU before alignment
    bool startEngine(const Eigen::Vector3d &pos, double time) {

        engine_ = std::make_unique<GIEngine>(options_);

        origin_blh_ = pos;
        publishOrigin();

        // 对齐时刻之前的 IMU 已经没用了 / the IMU before the alignment epoch is of no use
        while (!imubuf_.empty() && imubuf_.front().time < time) {
            imubuf_.pop_front();
        }
        // 丢掉对齐时刻之前的 GNSS, 它们已经体现在初始状态里了
        // drop the GNSS before the alignment epoch, it is already folded into the initial state
        while (!gnssbuf_.empty() && gnssbuf_.front().time <= time) {
            gnssbuf_.pop_front();
        }

        // 机械编排要用前后两帧 IMU 算圆锥/划桨补偿项, 所以第一帧只能当"上一时刻"用, 不能拿来
        // 滤波 —— 离线版本也是先 addImuData 一帧再进循环。这里用一个标志让 process() 把
        // 起滤波后的第一帧吞掉, 而不是在这里直接取 imubuf_ 的队首: 对齐时刻的那一帧可能还没到
        // (motion 模式下对齐时刻是 GNSS 时刻), 那时队列是空的, 一旦漏掉这一步, 首个历元就会拿
        // GIEngine 里还没初始化的 imupre_ 去做机械编排, 位置会直接飞掉。
        // The mechanization needs two consecutive IMU epochs for the coning/sculling terms, so the
        // first epoch can only serve as the "previous" one -- the offline version likewise feeds one
        // epoch before entering its loop. A flag makes process() swallow the first epoch instead of
        // taking it from imubuf_ here, because the epoch at the alignment time may not have arrived
        // yet (in motion mode the alignment time is a GNSS time) and the queue is then empty.
        // Skipping this step makes the first mechanization run against the uninitialised imupre_
        // inside GIEngine, which sends the position to nowhere.
        need_first_imu_      = true;
        last_processed_time_ = time;
        filter_start_time_   = time;

        levelwin_.clear();
        gnsswin_.clear();
        
        // 计算UTM坐标
        Eigen::Vector4d utm = Earth::blh2utm(pos);
        ROS_INFO("KF-GINS filter started at t = %.3f, origin = %.9f deg, %.9f deg, %.3f m | UTM Zone %d: E=%.1f m, N=%.1f m, Height=%.1f m",
                 time, pos[0] * R2D, pos[1] * R2D, pos[2],
                 static_cast<int>(utm[3]), utm[0], utm[1], utm[2]);
        return true;
    }

    // ========================================================================
    // 主处理 / main processing
    // ========================================================================
    void process() {

        if (imubuf_.empty()) {
            return;
        }
        if (!engine_ && !tryAlign()) {
            return;
        }
        if (imubuf_.empty()) {
            return;
        }

        // 只处理到"最新 IMU 再往前 sync_delay"为止, 剩下的等 GNSS 追上来
        // only process up to sync_delay behind the newest IMU, leaving room for GNSS to catch up
        const double ready = imubuf_.back().time - sync_delay_;

        while (!imubuf_.empty() && imubuf_.front().time <= ready) {
            IMU imu = imubuf_.front();
            imubuf_.pop_front();

            // 起滤波后的第一帧只当"上一时刻", 不滤波不输出 / the first epoch is the "previous" one
            if (need_first_imu_) {
                engine_->addImuData(imu, true);
                last_processed_time_ = imu.time;
                need_first_imu_      = false;
                continue;
            }

            // IMU 丢数: 空洞期间没有增量, 机械编排无从下手。硬撑过去状态会落后(落后量约等于
            // 车速 x 空洞时长), 随后被 GNSS 猛拽回来, 在轨迹上留下米级尖峰。这里跳过该历元
            // 不滤波, 并用空洞结束时刻的 GNSS 位置重启滤波器。和离线版本同一套处理。
            // IMU gap: no increments exist over the gap, so there is nothing to mechanise. Pushing
            // through leaves the state behind by roughly speed x gap and GNSS then yanks it back,
            // leaving a metre-level spike. Skip the epoch and restart from GNSS instead, exactly
            // as the offline version does.
            if (imu.time - last_processed_time_ > imu_max_gap_) {
                handleImuGap(imu);
                continue;
            }

            // 迟到的 GNSS: 时间戳已经被处理过去了, 滤波没法回退, 只能丢
            // late GNSS: its epoch has already been processed and the filter cannot go back
            while (!gnssbuf_.empty() && gnssbuf_.front().time < last_processed_time_ - kTimeAlignErr) {
                ROS_WARN_THROTTLE(5.0,
                                  "GNSS epoch is %.3f s late (already past the filter), dropped. "
                                  "Consider increasing '~sync_delay'.",
                                  last_processed_time_ - gnssbuf_.front().time);
                gnss_late_++;
                gnssbuf_.pop_front();
            }
            // 落在本历元之前的 GNSS 交给滤波器, 由 GIEngine 自己决定内插到哪一时刻更新
            // hand over the GNSS that falls before this epoch; GIEngine decides how to interpolate
            if (!gnssbuf_.empty() && gnssbuf_.front().time <= imu.time) {
                gnss_fed_ = gnssbuf_.front();
                engine_->addGnssData(gnss_fed_);
                gnssbuf_.pop_front();
                gnss_used_++;
            }

            engine_->addImuData(imu);
            engine_->newImuProcess();
            last_processed_time_ = imu.time;
            epoch_count_++;

            publishResult(imu);
        }
    }

    void handleImuGap(const IMU &imu) {

        double gap = imu.time - last_processed_time_;

        // 把 GNSS 推进到空洞结束时刻之后, 用前后两个历元内插出重启位置
        // advance GNSS past the end of the gap, then interpolate the restart position
        GNSS pre = gnss_fed_;
        while (!gnssbuf_.empty() && gnssbuf_.front().time < imu.time) {
            pre = gnssbuf_.front();
            gnssbuf_.pop_front();
        }

        Eigen::Vector3d blh, blhstd;
        if (!gnssbuf_.empty() && pre.isvalid && pre.time <= imu.time && gnssbuf_.front().time > pre.time) {
            const GNSS &nxt = gnssbuf_.front();
            double lamda    = (imu.time - pre.time) / (nxt.time - pre.time);
            blh             = pre.blh + lamda * (nxt.blh - pre.blh);
            blhstd          = pre.std + lamda * (nxt.std - pre.std);
        } else if (pre.isvalid) {
            // 空洞之后还没有新的 GNSS 到(实时跑时很常见), 用空洞前最后一个定位
            // no GNSS after the gap has arrived yet (common when running live), use the last fix
            blh    = pre.blh;
            blhstd = pre.std;
        } else {
            // 完全没有 GNSS 可用, 位置只能沿用空洞前的估计
            // no GNSS at all, the position can only carry over the pre-gap estimate
            blh    = engine_->getNavState().pos;
            blhstd = options_.initstate_std.pos;
        }

        engine_->restartAfterImuGap(blh, blhstd, imu.time);

        // 只把当前 IMU 压入缓存供下一历元当作上一时刻使用, 本历元不滤波、不输出
        // only cache this IMU as the previous epoch; no filtering and no output here
        engine_->addImuData(imu, true);
        last_processed_time_ = imu.time;
        gap_count_++;

        ROS_WARN("IMU gap %.3f s at t = %.3f, epoch skipped and filter restarted.", gap, imu.time);
    }

    // ========================================================================
    // 输出 / output
    // ========================================================================
    void publishResult(const IMU &imu) {

        if (output_interval_ > 0 && last_output_time_ > 0 &&
            engine_->timestamp() - last_output_time_ < output_interval_) {
            // return;
        }
        last_output_time_ = engine_->timestamp();

        NavState nav      = engine_->getNavState();
        Eigen::MatrixXd P = engine_->getCovariance();
        ros::Time stamp;
        stamp.fromSec(engine_->timestamp());

        Eigen::Matrix3d cbn = Rotation::euler2matrix(nav.euler); // 载体(前右下) -> 导航(北东地)

        // 发布的绝对位置: 默认是滤波状态本身(IMU中心)，publish_at_antenna时换算到GNSS天线
        // 相位中心，用的是当前杆臂估计(antlever_est关闭时就是配置的antlever常量)。换算之后
        // 无论是这里的局部坐标还是下面fix话题的绝对坐标，每一时刻(含高程)都对应原始GNSS
        // 天线的同一个物理点，不再夹带杆臂本身的偏移
        // absolute position to publish: the filter state itself (IMU centre) by default; with
        // publish_at_antenna, translated to the GNSS antenna phase centre using the current
        // leverarm estimate (the configured antlever constant when antlever_est is off). After
        // this both the local coordinates below and the fix topic's absolute coordinates track
        // the same physical point the raw GNSS antenna reports at every instant (height included),
        // no longer carrying the leverarm's own offset
        Eigen::Vector3d pos_geo = nav.pos;
        if (publish_at_antenna_) {
            pos_geo += Earth::DRi(nav.pos) * cbn * engine_->getAntennaLeverArm();
        }

        // 位置: 大地坐标 -> 以对齐点为原点的局部北东地
        // position: geodetic -> local north-east-down about the alignment point
        Eigen::Vector3d ned = Earth::global2local(origin_blh_, pos_geo);

        // 本历元的角速度估计, 用于 twist.angular。滤波器不直接给出它, 用喂进去的增量
        // 减掉估出来的陀螺零偏
        // angular rate of this epoch for twist.angular: the filter does not expose it, so take the
        // increment that was fed in and remove the estimated gyro bias
        Eigen::Vector3d omega = Eigen::Vector3d::Zero();
        if (imu.dt > 0) {
            omega = imu.dtheta / imu.dt - nav.imuerror.gyrbias;
        }

        Eigen::Matrix3d Ppos = P.block(0, 0, 3, 3);
        Eigen::Matrix3d Pvel = P.block(3, 3, 3, 3);
        Eigen::Matrix3d Patt = P.block(6, 6, 3, 3);

        // 输出坐标系: 默认转成 ROS 习惯的 ENU / FLU; output_enu:=false 时保持 KF-GINS 原本的
        // 北东地 / 前右下, 想和离线结果逐位对照时用后者
        // output frame: ENU/FLU by default (the ROS convention); with output_enu:=false the native
        // NED/FRD of KF-GINS is kept, which is what you want when cross-checking offline results
        Eigen::Vector3d pos_out = ned, vel_out = nav.vel;
        Eigen::Matrix3d rot_out = cbn;
        if (output_enu_) {
            const Eigen::Matrix3d E = nedToEnu();
            const Eigen::Matrix3d B = frdToFlu();
            pos_out                 = E * ned;
            vel_out                 = E * nav.vel;
            rot_out                 = E * cbn * B;
            omega                   = B * omega;
            Ppos                    = E * Ppos * E.transpose();
            Pvel                    = E * Pvel * E.transpose();
            Patt                    = E * Patt * E.transpose();
        }

        // 把Z换成绝对大地高。global2local求的局部Z是"相对对齐点爬升了多少"，这里直接拿
        // pos_geo[2](大地高，米，和fix话题、和GNSS本身的高程是同一个数)覆盖掉，
        // ENU下Up为正号直接赋值，NED下Down为正号要取负号
        // switch Z to the absolute geodetic height. The local Z from global2local is "how much
        // climbed since alignment"; overwrite it directly with pos_geo[2] (geodetic height in
        // metres, the same number as the fix topic and GNSS itself) -- ENU's Up is positive so
        // assign directly, NED's Down is positive so negate
        if (publish_absolute_z_) {
            pos_out[2] = output_enu_ ? pos_geo[2] : -pos_geo[2];
        }
        Eigen::Quaterniond q(rot_out);
        q.normalize();

        nav_msgs::Odometry odom;
        odom.header.stamp    = ros::Time::now();
        // odom.header.stamp    = stamp;
        odom.header.frame_id = world_frame_;
        odom.child_frame_id  = body_frame_;

        odom.pose.pose.position.x    = pos_out[0];
        odom.pose.pose.position.y    = pos_out[1];
        odom.pose.pose.position.z    = pos_out[2];
        odom.pose.pose.orientation.w = q.w();
        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();

        // pose.covariance 是 6x6 行主序 [x y z rotx roty rotz]
        // 姿态那块用的是滤波里的失准角(phi 角误差), 小角度下就是旋转矢量的协方差
        // pose.covariance is a row-major 6x6 [x y z rotx roty rotz]; the attitude block is the
        // filter's misalignment (phi-angle) covariance, i.e. a rotation-vector covariance
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                odom.pose.covariance[i * 6 + j]             = Ppos(i, j);
                odom.pose.covariance[(i + 3) * 6 + (j + 3)] = Patt(i, j);
            }
        }

        // twist 按 REP-103 放在 child_frame_id 下 / twist expressed in child_frame_id per REP-103
        Eigen::Vector3d vel_twist = vel_out;
        Eigen::Matrix3d Pvel_twist = Pvel;
        if (twist_in_body_) {
            vel_twist  = rot_out.transpose() * vel_out;
            Pvel_twist = rot_out.transpose() * Pvel * rot_out;
        }
        odom.twist.twist.linear.x  = vel_twist[0];
        odom.twist.twist.linear.y  = vel_twist[1];
        odom.twist.twist.linear.z  = vel_twist[2];
        odom.twist.twist.angular.x = omega[0];
        odom.twist.twist.angular.y = omega[1];
        odom.twist.twist.angular.z = omega[2];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                odom.twist.covariance[i * 6 + j] = Pvel_twist(i, j);
            }
            // 角速度不是滤波状态, 给它单历元的陀螺白噪声方差 (arw^2 / dt)
            // the angular rate is not a filter state; use the single-epoch gyro white noise
            double arw = options_.imunoise.gyr_arw[i];
            odom.twist.covariance[(i + 3) * 6 + (i + 3)] = imu.dt > 0 ? arw * arw / imu.dt : 0.0;
        }
        // TUM 格式: timestamp tx ty tz qx qy qz qw (位置和朝向与 odom 消息一致)
        // TUM format: timestamp tx ty tz qx qy qz qw (same frame as the published odometry)
        if (tum_ofs_.is_open()) {
            tum_ofs_ << engine_->timestamp()
                     << ' ' << pos_out[0]
                     << ' ' << pos_out[1]
                     << ' ' << pos_out[2]
                     << ' ' << q.x()
                     << ' ' << q.y()
                     << ' ' << q.z()
                     << ' ' << q.w()
                     << '\n';
        }

        odom_pub_.publish(odom);

        if (publish_tf_) {
            geometry_msgs::TransformStamped tf;
            tf.header.stamp            = stamp;
            tf.header.frame_id         = world_frame_;
            tf.child_frame_id          = body_frame_;
            tf.transform.translation.x = pos_out[0];
            tf.transform.translation.y = pos_out[1];
            tf.transform.translation.z = pos_out[2];
            tf.transform.rotation      = odom.pose.pose.orientation;
            tf_broadcaster_.sendTransform(tf);
        }

        // 滤波后的绝对位置。局部坐标只在本次运行内有意义, 要跨运行、跨设备对照就得用这个
        // the filtered absolute position; local coordinates only mean something within one run
        if (fix_pub_.getNumSubscribers() > 0) {
            sensor_msgs::NavSatFix fix;
            fix.header.stamp    = stamp;
            fix.header.frame_id = body_frame_;
            fix.status.status   = sensor_msgs::NavSatStatus::STATUS_FIX;
            fix.status.service  = sensor_msgs::NavSatStatus::SERVICE_GPS;
            fix.latitude        = pos_geo[0] * R2D;
            fix.longitude       = pos_geo[1] * R2D;
            fix.altitude        = pos_geo[2];
            // NavSatFix 的协方差固定是 ENU 顺序 / the NavSatFix covariance is always ENU-ordered
            Eigen::Matrix3d Penu = nedToEnu() * P.block(0, 0, 3, 3) * nedToEnu().transpose();
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    fix.position_covariance[i * 3 + j] = Penu(i, j);
                }
            }
            fix.position_covariance_type = sensor_msgs::NavSatFix::COVARIANCE_TYPE_KNOWN;
            fix_pub_.publish(fix);
        }

        // IMU 零偏估计, 单位换成常用的 deg/h 和 mGal, 直接 rqt_plot 看收敛
        // the estimated IMU biases in the usual deg/h and mGal, ready for rqt_plot
        if (gyrbias_pub_.getNumSubscribers() > 0) {
            geometry_msgs::Vector3Stamped m;
            m.header.stamp = stamp;
            m.vector.x     = nav.imuerror.gyrbias[0] * R2D * 3600;
            m.vector.y     = nav.imuerror.gyrbias[1] * R2D * 3600;
            m.vector.z     = nav.imuerror.gyrbias[2] * R2D * 3600;
            gyrbias_pub_.publish(m);
        }
        if (accbias_pub_.getNumSubscribers() > 0) {
            geometry_msgs::Vector3Stamped m;
            m.header.stamp = stamp;
            m.vector.x     = nav.imuerror.accbias[0] * 1e5;
            m.vector.y     = nav.imuerror.accbias[1] * 1e5;
            m.vector.z     = nav.imuerror.accbias[2] * 1e5;
            accbias_pub_.publish(m);
        }

        if (path_interval_ > 0 && engine_->timestamp() - last_path_time_ >= path_interval_) {
            last_path_time_ = engine_->timestamp();
            geometry_msgs::PoseStamped ps;
            ps.header       = odom.header;
            ps.pose         = odom.pose.pose;
            path_.poses.push_back(ps);
            if (path_max_size_ > 0 && (int) path_.poses.size() > path_max_size_) {
                path_.poses.erase(path_.poses.begin());
            }
            path_.header.stamp = stamp;
            path_pub_.publish(path_);
        }
    }

    void publishOrigin() {
        sensor_msgs::NavSatFix msg;
        msg.header.stamp    = ros::Time::now();
        msg.header.frame_id = world_frame_;
        msg.status.status   = sensor_msgs::NavSatStatus::STATUS_FIX;
        msg.latitude        = origin_blh_[0] * R2D;
        msg.longitude       = origin_blh_[1] * R2D;
        msg.altitude        = origin_blh_[2];
        origin_pub_.publish(msg);
    }

    void reportTimer(const ros::TimerEvent &) {
        if (!engine_) {
            ROS_INFO("KF-GINS waiting for alignment: %ld imu, %ld gnss received.", imu_count_, gnss_count_);
            return;
        }
        NavState nav      = engine_->getNavState();
        Eigen::MatrixXd P = engine_->getCovariance();

        // 实测历元率。和配置里的标称频率差得多通常意味着话题/时间戳有问题(订阅错了话题、
        // 时间戳不是单调的、驱动在丢帧), 这类问题在结果里表现为精度变差, 但在这里一眼就能看出来
        // measured epoch rate: a large deviation from the nominal rate usually means a topic or
        // timestamp problem (wrong topic, non-monotonic stamps, a driver dropping frames), which
        // otherwise only shows up as degraded accuracy
        double span = engine_->timestamp() - filter_start_time_;
        double measured_rate = span > 1.0 ? epoch_count_ / span : 0.0;
        if (measured_rate > 0 && !rate_warned_ && std::abs(measured_rate - imu_rate_) > 0.2 * imu_rate_) {
            rate_warned_ = true;
            ROS_WARN("Measured IMU epoch rate is %.1f Hz but the configuration says %d Hz. Check the topic, the "
                     "timestamps and whether the driver is dropping frames.",
                     measured_rate, imu_rate_);
        }

        std::string wheelodom_report;
        if (options_.wheelodomopt.enable) {
            bool wheelodom_fresh = has_wheelodom_ && (ros::Time::now().toSec() - last_wheelodom_time_) < wheelodom_max_gap_;
            wheelodom_report     = " | odo recv " + std::to_string(wheelodom_count_) + (wheelodom_fresh ? " (fresh)" : " (stale!)") +
                          ", scale " + std::to_string(engine_->getWheelOdomScale() * 1e2) + "%";
        }

        // 在线杆臂估计。要收敛需要姿态变化(转弯/上下坡)，长时间直线行驶时会原地不动，
        // 不代表估计出了问题
        // online leverarm estimate; converging needs attitude excitation (turning, grade changes),
        // it will simply sit still during long straight driving -- that is not a sign of trouble
        std::string leverarm_report;
        if (options_.antlever_est) {
            Eigen::Vector3d lever = engine_->getAntennaLeverArm();
            char buf[128];
            std::snprintf(buf, sizeof(buf), " | lever %.3f %.3f %.3f m", lever.x(), lever.y(), lever.z());
            leverarm_report = buf;
        }

        ROS_INFO("KF-GINS t = %.3f | %ld epochs @ %.1f Hz, gnss used %ld / recv %ld (late %ld, rejected %ld, "
                 "decimated %ld) | pos std %.2f %.2f %.2f m | yaw %.2f deg (std %.2f) | %s%ld imu gap(s), "
                 "%ld bad imu dt%s%s",
                 engine_->timestamp(), epoch_count_, measured_rate, gnss_used_, gnss_count_, gnss_late_,
                 gnss_rejected_, gnss_decimated_, std::sqrt(P(0, 0)), std::sqrt(P(1, 1)), std::sqrt(P(2, 2)),
                 nav.euler[2] * R2D, std::sqrt(P(8, 8)) * R2D, engine_->isStatic() ? "STATIC | " : "", gap_count_,
                 imu_bad_dt_, wheelodom_report.c_str(), leverarm_report.c_str());
    }

    // ========================================================================
    ros::NodeHandle nh_, pnh_;
    ros::Subscriber imu_sub_, gnss_sub_, wheelodom_sub_;
    ros::Publisher odom_pub_, fix_pub_, path_pub_, gyrbias_pub_, accbias_pub_, origin_pub_;
    ros::Timer report_timer_;
    tf2_ros::TransformBroadcaster tf_broadcaster_;
    nav_msgs::Path path_;

    bool ok_ = false;

    // 参数 / parameters
    std::string imu_topic_, gnss_topic_, wheelodom_topic_, world_frame_, body_frame_;
    std::string imu_frame_, gyro_unit_, accel_unit_, align_mode_, imu_integration_;
    std::string tum_file_;
    std::ofstream tum_ofs_;
    bool trapezoid_ = true;
    bool publish_tf_ = true, output_enu_ = true, twist_in_body_ = true, publish_at_antenna_ = false,
         publish_absolute_z_ = false;
    bool imu_swap_xy_ = false, use_header_stamp_ = true, gnss_require_fix_ = true;
    int imu_rate_ = 200, path_max_size_ = 20000;
    double imu_max_gap_ = 0.1, gnss_interval_ = 0, sync_delay_ = 0.1, wheelodom_max_gap_ = 0.5;
    double gnss_max_std_ = 10.0, path_interval_ = 0.2, output_interval_ = 0;
    double align_speed_ = 2.0, align_window_ = 1.0, align_yaw_std_ = 5.0 * D2R, level_max_speed_ = 0.5;
    double gyro_scale_ = 1.0, accel_scale_ = 1.0;
    Eigen::Matrix3d imu_rot_  = Eigen::Matrix3d::Identity();
    Eigen::Vector3d gnss_std_ = {0.5, 0.5, 1.0};

    GINSOptions options_;
    std::unique_ptr<GIEngine> engine_;

    // 数据缓存 / data buffers
    std::deque<IMU> imubuf_;
    std::deque<GNSS> gnssbuf_;
    std::deque<IMU> levelwin_;

    // IMU 增量构造 / IMU increment construction
    bool has_last_imu_     = false;
    double last_imu_time_  = 0;
    Eigen::Vector3d last_gyr_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d last_acc_ = Eigen::Vector3d::Zero();

    // 轮速计零阶保持状态 / wheel-odometer zero-order-hold state
    bool has_wheelodom_          = false;
    double last_wheelodom_speed_ = 0;
    double last_wheelodom_time_  = 0;

    // 对齐状态 / alignment state
    bool has_level_ = false;
    std::deque<GNSS> gnsswin_;
    GNSS gnss_fed_{};
    Eigen::Vector2d level_rp_ = Eigen::Vector2d::Zero();
    Eigen::Vector3d origin_blh_ = Eigen::Vector3d::Zero();

    bool need_first_imu_        = false;
    bool rate_warned_           = false;
    double filter_start_time_   = 0;
    double last_processed_time_ = 0;
    double last_output_time_    = 0;
    double last_path_time_      = 0;
    long long gnss_lastbin_     = std::numeric_limits<long long>::min();

    // 统计 / statistics
    long imu_count_ = 0, gnss_count_ = 0, wheelodom_count_ = 0, epoch_count_ = 0, gap_count_ = 0;
    long gnss_used_ = 0, gnss_late_ = 0, gnss_rejected_ = 0, gnss_decimated_ = 0, imu_bad_dt_ = 0;
};

int main(int argc, char **argv) {

    ros::init(argc, argv, "kf_gins_ros");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    KfGinsRos node(nh, pnh);
    if (!node.ok()) {
        return -1;
    }

    // 单线程 spinner: 两个回调串行执行, 滤波状态不用加锁, 顺序也和离线版本一致
    // single-threaded spinner: the callbacks are serialised, so the filter state needs no lock and
    // the processing order matches the offline version
    ros::spin();

    // ros::spin()在收到SIGINT(Ctrl+C)或节点被kill时返回，退出前打印一次最终估计结果
    // ros::spin() returns on SIGINT (Ctrl+C) or when the node is killed; print the final
    // estimate once before exiting
    node.printFinalSummary();
    return 0;
}
