/*
 * KF-GINS: An EKF-Based GNSS/INS Integrated Navigation System
 *
 * Copyright (C) 2022 i2Nav Group, Wuhan University
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef GINS_CONFIG_H
#define GINS_CONFIG_H

// 配置文件解析。原来这段代码在 kf_gins.cpp 里，ROS 节点(src/ros/kf_gins_ros.cpp)也要读
// 同一份 kf-gins.yaml，为了不让两边各存一份、日后调参数改漏一处，抽到这个头文件里共用。
// configuration parsing, shared by the offline main (src/kf_gins.cpp) and the ROS node
// (src/ros/kf_gins_ros.cpp) so that both read exactly the same kf-gins.yaml semantics.

#include <iostream>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "common/angle.h"
#include "kf-gins/kf_gins_types.h"


/**
 * @brief 从配置文件中读取GIEngine相关的初始状态，并转换为标准单位
 *        Load initial states of GIEngine from configuration file and convert them to standard units
 * */
inline bool loadGinsOptions(YAML::Node &config, GINSOptions &options) {

    // 读取初始位置(纬度 经度 高程)、(北向速度 东向速度 垂向速度)、姿态(欧拉角，ZYX旋转顺序, 横滚角、俯仰角、航向角)
    // load initial position(latitude longitude altitude)
    //              velocity(speeds in the directions of north, east and down)
    //              attitude(euler angle, ZYX, roll, pitch and yaw)
    std::vector<double> vec1, vec2, vec3, vec4, vec5, vec6;
    try {
        vec1 = config["initpos"].as<std::vector<double>>();
        vec2 = config["initvel"].as<std::vector<double>>();
        vec3 = config["initatt"].as<std::vector<double>>();
    } catch (YAML::Exception &exception) {
        std::cout << "Failed when loading configuration. Please check initial position, velocity, and attitude!"
                  << std::endl;
        return false;
    }
    for (int i = 0; i < 3; i++) {
        options.initstate.pos[i]   = vec1[i] * D2R;
        options.initstate.vel[i]   = vec2[i];
        options.initstate.euler[i] = vec3[i] * D2R;
    }
    options.initstate.pos[2] *= R2D;

    // 读取IMU误差初始值(零偏和比例因子)
    // load initial imu error (bias and scale factor)
    try {
        vec1 = config["initgyrbias"].as<std::vector<double>>();
        vec2 = config["initaccbias"].as<std::vector<double>>();
        vec3 = config["initgyrscale"].as<std::vector<double>>();
        vec4 = config["initaccscale"].as<std::vector<double>>();
    } catch (YAML::Exception &exception) {
        std::cout << "Failed when loading configuration. Please check initial IMU error!" << std::endl;
        return false;
    }
    for (int i = 0; i < 3; i++) {
        options.initstate.imuerror.gyrbias[i]  = vec1[i] * D2R / 3600.0;
        options.initstate.imuerror.accbias[i]  = vec2[i] * 1e-5;
        options.initstate.imuerror.gyrscale[i] = vec3[i] * 1e-6;
        options.initstate.imuerror.accscale[i] = vec4[i] * 1e-6;
    }

    // 读取初始位置、速度、姿态(欧拉角)的标准差
    // load initial position std, velocity std and attitude(euler angle) std
    try {
        vec1 = config["initposstd"].as<std::vector<double>>();
        vec2 = config["initvelstd"].as<std::vector<double>>();
        vec3 = config["initattstd"].as<std::vector<double>>();
    } catch (YAML::Exception &exception) {
        std::cout << "Failed when loading configuration. Please check initial std of position, velocity, and attitude!"
                  << std::endl;
        return false;
    }
    for (int i = 0; i < 3; i++) {
        options.initstate_std.pos[i]   = vec1[i];
        options.initstate_std.vel[i]   = vec2[i];
        options.initstate_std.euler[i] = vec3[i] * D2R;
    }

    // 读取IMU噪声参数
    // load imu noise parameters
    try {
        vec1 = config["imunoise"]["arw"].as<std::vector<double>>();
        vec2 = config["imunoise"]["vrw"].as<std::vector<double>>();
        vec3 = config["imunoise"]["gbstd"].as<std::vector<double>>();
        vec4 = config["imunoise"]["abstd"].as<std::vector<double>>();
        vec5 = config["imunoise"]["gsstd"].as<std::vector<double>>();
        vec6 = config["imunoise"]["asstd"].as<std::vector<double>>();

        options.imunoise.corr_time = config["imunoise"]["corrtime"].as<double>();
    } catch (YAML::Exception &exception) {
        std::cout << "Failed when loading configuration. Please check IMU noise!" << std::endl;
        return false;
    }
    for (int i = 0; i < 3; i++) {
        options.imunoise.gyr_arw[i]      = vec1[i];
        options.imunoise.acc_vrw[i]      = vec2[i];
        options.imunoise.gyrbias_std[i]  = vec3[i];
        options.imunoise.accbias_std[i]  = vec4[i];
        options.imunoise.gyrscale_std[i] = vec5[i];
        options.imunoise.accscale_std[i] = vec6[i];
    }

    // 读取IMU误差初始标准差,如果配置文件中没有设置，则采用IMU噪声参数中的零偏和比例因子的标准差
    // Load initial imu bias and scale std, set to bias and scale instability std if load failed
    try {
        vec1 = config["initbgstd"].as<std::vector<double>>();
    } catch (YAML::Exception &exception) {
        vec1 = {options.imunoise.gyrbias_std.x(), options.imunoise.gyrbias_std.y(), options.imunoise.gyrbias_std.z()};
    }
    try {
        vec2 = config["initbastd"].as<std::vector<double>>();
    } catch (YAML::Exception &exception) {
        vec2 = {options.imunoise.accbias_std.x(), options.imunoise.accbias_std.y(), options.imunoise.accbias_std.z()};
    }
    try {
        vec3 = config["initsgstd"].as<std::vector<double>>();
    } catch (YAML::Exception &exception) {
        vec3 = {options.imunoise.gyrscale_std.x(), options.imunoise.gyrscale_std.y(),
                options.imunoise.gyrscale_std.z()};
    }
    try {
        vec4 = config["initsastd"].as<std::vector<double>>();
    } catch (YAML::Exception &exception) {
        vec4 = {options.imunoise.accscale_std.x(), options.imunoise.accscale_std.y(),
                options.imunoise.accscale_std.z()};
    }
    // IMU初始误差转换为标准单位
    // convert initial imu errors' units to standard units
    for (int i = 0; i < 3; i++) {
        options.initstate_std.imuerror.gyrbias[i]  = vec1[i] * D2R / 3600.0;
        options.initstate_std.imuerror.accbias[i]  = vec2[i] * 1e-5;
        options.initstate_std.imuerror.gyrscale[i] = vec3[i] * 1e-6;
        options.initstate_std.imuerror.accscale[i] = vec4[i] * 1e-6;
    }

    // IMU噪声参数转换为标准单位
    // convert imu noise parameters' units to standard units
    options.imunoise.gyr_arw *= (D2R / 60.0);
    options.imunoise.acc_vrw /= 60.0;
    options.imunoise.gyrbias_std *= (D2R / 3600.0);
    options.imunoise.accbias_std *= 1e-5;
    options.imunoise.gyrscale_std *= 1e-6;
    options.imunoise.accscale_std *= 1e-6;
    options.imunoise.corr_time *= 3600;

    // GNSS天线杆臂, GNSS天线相位中心在IMU坐标系下位置
    // gnss antenna leverarm, position of GNSS antenna phase center in IMU frame
    try {
        vec1 = config["antlever"].as<std::vector<double>>();
    } catch (YAML::Exception &exception) {
        std::cout << "Failed when loading configuration. Please check antenna leverarm!" << std::endl;
        return false;
    }
    options.antlever = Eigen::Vector3d(vec1.data());

    // GNSS天线杆臂在线估计开关。默认关闭，行为与原版完全一致；打开后需要同时给出
    // antleverstd(初始标准差)，作为EKF状态和antlever初值一起估计
    // GNSS antenna leverarm online estimation switch. Off by default, identical to the original
    // behaviour; when on, antleverstd (initial std) must also be given, and the leverarm is
    // estimated as an EKF state starting from the antlever value above
    try {
        options.antlever_est = config["antlever_est"].as<bool>();
    } catch (YAML::Exception &exception) {
        options.antlever_est = false;
    }
    if (options.antlever_est) {
        try {
            vec1 = config["antleverstd"].as<std::vector<double>>();
        } catch (YAML::Exception &exception) {
            std::cout << "Failed when loading configuration. Please check antenna leverarm std (antleverstd)!"
                      << std::endl;
            return false;
        }
        options.antlever_std = Eigen::Vector3d(vec1.data());
    }

    // 静止约束(ZUPT/ZARU/ZIHR + 静止期冻结不可观状态)。总开关是 static_log，
    // 不写则默认关闭，此时滤波流程与原版完全一致。
    // 子项都在 staticconstraint 下，缺省则用 StaticOptions 里的默认值(已按实测IMU定过)。
    // static constraints; the master switch is 'static_log', absent means off and the filter
    // behaves exactly as before. Sub-entries live under 'staticconstraint' and fall back to the
    // defaults in StaticOptions.
    auto &staticopt = options.staticopt;
    try {
        staticopt.enable = config["static_log"].as<bool>();
    } catch (YAML::Exception &exception) {
        staticopt.enable = false;
    }
    if (staticopt.enable) {
        YAML::Node node = config["staticconstraint"];
        if (node) {
            if (node["window"]) {
                staticopt.window = node["window"].as<double>();
            }
            if (node["gyrthreshold"]) {
                staticopt.gyr_threshold = node["gyrthreshold"].as<double>() * D2R;
            }
            if (node["accthreshold"]) {
                staticopt.acc_threshold = node["accthreshold"].as<double>();
            }
            if (node["velthreshold"]) {
                staticopt.vel_threshold = node["velthreshold"].as<double>();
            }
            if (node["posthreshold"]) {
                staticopt.pos_threshold = node["posthreshold"].as<double>();
            }
            if (node["zupttimeout"]) {
                staticopt.zupt_timeout = node["zupttimeout"].as<double>();
            }
            if (node["hysteresis"]) {
                staticopt.hysteresis = node["hysteresis"].as<double>();
            }
            if (node["zuptstd"]) {
                vec1              = node["zuptstd"].as<std::vector<double>>();
                staticopt.zupt_std = Eigen::Vector3d(vec1.data());
            }
            if (node["zarustd"]) {
                vec1               = node["zarustd"].as<std::vector<double>>();
                staticopt.zaru_std = Eigen::Vector3d(vec1.data()) * D2R;
            }
            if (node["zihrstd"]) {
                staticopt.zihr_std = node["zihrstd"].as<double>() * D2R;
            }
            if (node["zihrinterval"]) {
                staticopt.zihr_interval = node["zihrinterval"].as<double>();
            }
            if (node["freezescale"]) {
                staticopt.freeze_scale = node["freezescale"].as<bool>();
            }
            if (node["freezebias"]) {
                staticopt.freeze_bias = node["freezebias"].as<bool>();
            }
        }
    }

    // 非完整性约束(NHC): 车体系横向/垂向速度为零。开关是 nhc，细项在 nhcoptions 下。
    // GNSS 长时间失锁(隧道、地下)时收益最大，不需要任何额外传感器。
    // non-holonomic constraint; master switch 'nhc', sub-entries under 'nhcoptions'
    auto &nhcopt = options.nhcopt;
    try {
        nhcopt.enable = config["nhc"].as<bool>();
    } catch (YAML::Exception &exception) {
        nhcopt.enable = false;
    }
    if (nhcopt.enable) {
        YAML::Node node = config["nhcoptions"];
        if (node) {
            if (node["std"]) {
                vec1        = node["std"].as<std::vector<double>>();
                nhcopt.std  = Eigen::Vector2d(vec1[0], vec1[1]);
            }
            if (node["usevertical"]) {
                nhcopt.use_vertical = node["usevertical"].as<bool>();
            }
            if (node["lever"]) {
                nhcopt.lever = node["lever"].as<double>();
            }
            if (node["minspeed"]) {
                nhcopt.min_speed = node["minspeed"].as<double>();
            }
            if (node["interval"]) {
                nhcopt.interval = node["interval"].as<double>();
            }
        }
    }

    // 轮速计(里程计)辅助: 观测车体系前向速度。开关是 odo，细项在 wheelodomoptions 下。
    // 和 GNSS/IMU 同源的 IMU::wheelodomvel/wheelodomvalid 字段传入，不需要单独的数据文件路径。
    // wheel-odometer aiding: observes the forward velocity in the vehicle frame. Master switch
    // 'odo', sub-entries under 'wheelodomoptions'. Fed in through IMU::wheelodomvel/wheelodomvalid alongside the
    // regular IMU data, so there is no separate file path to configure.
    auto &wheelodomopt = options.wheelodomopt;
    try {
        wheelodomopt.enable = config["wheelodom"].as<bool>();
    } catch (YAML::Exception &exception) {
        wheelodomopt.enable = false;
    }
    if (wheelodomopt.enable) {
        YAML::Node node = config["wheelodomoptions"];
        if (node) {
            if (node["std"]) {
                wheelodomopt.std = node["std"].as<double>();
            }
            if (node["lever"]) {
                vec1        = node["lever"].as<std::vector<double>>();
                wheelodomopt.lever = Eigen::Vector3d(vec1.data());
            }
            if (node["mountyaw"]) {
                wheelodomopt.mount_yaw = node["mountyaw"].as<double>() * D2R;
            }
            if (node["minspeed"]) {
                wheelodomopt.min_speed = node["minspeed"].as<double>();
            }
            if (node["interval"]) {
                wheelodomopt.interval = node["interval"].as<double>();
            }
            if (node["initscalestd"]) {
                wheelodomopt.init_scale_std = node["initscalestd"].as<double>() * 1e-2;
            }
            if (node["scalestd"]) {
                wheelodomopt.scale_std = node["scalestd"].as<double>() * 1e-2;
            }
        }
    }

    return true;
}

#endif // GINS_CONFIG_H
