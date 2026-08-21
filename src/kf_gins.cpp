/*
 * KF-GINS: An EKF-Based GNSS/INS Integrated Navigation System
 *
 * Copyright (C) 2022 i2Nav Group, Wuhan University
 *
 *     Author : Liqiang Wang
 *    Contact : wlq@whu.edu.cn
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

#include <Eigen/Dense>
#include <absl/time/clock.h>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <utility>
#include <yaml-cpp/yaml.h>

#include "common/angle.h"
#include "fileio/filesaver.h"
#include "fileio/gnssfileloader.h"
#include "fileio/imufileloader.h"

#include "kf-gins/gi_engine.h"
#include "kf-gins/gins_config.h"

void writeNavResult(double time, NavState &navstate, FileSaver &navfile, FileSaver &imuerrfile);
void writeSTD(double time, Eigen::MatrixXd &cov, FileSaver &stdfile);

// ============================================================================
// 临时开关: IMU 的 x/y 轴对调
// 部分车辆(如 Apollo 采集的 WL_CG7797)的 /apollo/sensor/gnss/imu 实际是 右-前-下,
// 而 KF-GINS 要求 前-右-下, 需要把角增量和速度增量的 x/y 同时对调。
// 在配置文件里加一行 imuswapxy: true 即可开启, 不写则默认 false(不改数据)。
// 注意加计和陀螺必须一起换, 只换一路会让两个敏感器的三轴成为镜像关系。
// ============================================================================
static bool g_imu_swap_xy = false;

static inline void swapImuXY(IMU &imu) {
    if (!g_imu_swap_xy) {
        return;
    }
    std::swap(imu.dtheta[0], imu.dtheta[1]);
    std::swap(imu.dvel[0], imu.dvel[1]);
}

// ============================================================================
// GNSS 抽稀。配置文件里 gnssinterval 大于0时，每 gnssinterval 秒只往滤波器里送一个
// GNSS 历元，用来在同一份数据上模拟低频GNSS(例如把10 Hz的 Apollo best_pose 抽成 1 Hz)。
// 这样才能看出静止约束、惯导递推、零偏估计在GNSS变稀之后的真实价值 —— GNSS 又密又准时
// 位置全靠GNSS钉着，任何惯导侧的改进都看不出差别。
// 不写或 <=0 表示不抽稀，用原始全部历元。
//
// 判据用"时间戳落在哪个 interval 长的区间"，每个区间只留第一个历元。
// 不用"距上一个保留历元是否够远"是因为原始历元间隔本身不均匀(这份数据 0.090~0.100 s
// 跳动)，那种写法每步都会多攒一点余量，累积下来实际频率达不到设定值。
// ============================================================================
static double g_gnss_interval  = 0;
static long long g_gnss_lastbin = std::numeric_limits<long long>::min();
static int g_gnss_kept = 0, g_gnss_dropped = 0;

// 读取下一个通过抽稀的GNSS历元。文件读完时直接返回，由调用方原有的 isEof() 负责收尾
// read the next GNSS epoch that passes decimation; at EOF just return and let the caller's
// existing isEof() check take over
static GNSS nextGnss(GnssFileLoader &gnssfile) {
    while (true) {
        GNSS gnss = gnssfile.next();

        if (gnssfile.isEof()) {
            return gnss;
        }
        if (g_gnss_interval <= 0) {
            g_gnss_kept++;
            return gnss;
        }

        auto bin = static_cast<long long>(std::floor(gnss.time / g_gnss_interval));
        if (bin != g_gnss_lastbin) {
            g_gnss_lastbin = bin;
            g_gnss_kept++;
            return gnss;
        }
        g_gnss_dropped++;
    }
}

int main(int argc, char *argv[]) {

    if (argc != 2) {
        std::cout << "usage: KF-GINS kf-gins.yaml" << std::endl;
        return -1;
    }

    std::cout << std::endl << "KF-GINS: An EKF-Based GNSS/INS Integrated Navigation System" << std::endl << std::endl;
    auto ts = absl::Now();

    // 加载配置文件
    // load configuration file
    YAML::Node config;
    // 这里要接住 std::exception 而不只是 YAML::Exception: 传进来的路径是目录时，
    // YAML::LoadFile 抛的是 std::ios_base::failure，只接 YAML::Exception 会漏掉、直接 abort
    // catch std::exception rather than only YAML::Exception: when the given path is a directory,
    // YAML::LoadFile throws std::ios_base::failure, which would otherwise escape and abort
    try {
        config = YAML::LoadFile(argv[1]);
    } catch (std::exception &exception) {
        std::cout << "Failed to read configuration file '" << argv[1] << "': " << exception.what() << std::endl;
        std::cout << "Please check the path and format of the configuration file "
                  << "(the path must point to the .yaml file itself, not to the folder containing it)." << std::endl;
        return -1;
    }

    // 读取配置参数到GINSOptioins中，并构造GIEngine
    // load configuration parameters to GINSOptioins
    GINSOptions options;
    if (!loadGinsOptions(config, options)) {
        std::cout << "Error occurs in the configuration file!" << std::endl;
        return -1;
    }

    // 读取文件路径配置
    // load filepath configuration
    std::string imupath, gnsspath, outputpath;
    try {
        imupath    = config["imupath"].as<std::string>();
        gnsspath   = config["gnsspath"].as<std::string>();
        outputpath = config["outputpath"].as<std::string>();
    } catch (YAML::Exception &exception) {
        std::cout << "Failed when loading configuration. Please check the file path and output path!" << std::endl;
        return -1;
    }

    // imu数据配置，数据处理区间
    // imudata configuration， data processing interval
    int imudatalen, imudatarate;
    double starttime, endtime;
    try {
        imudatalen  = config["imudatalen"].as<int>();
        imudatarate = config["imudatarate"].as<int>();
        starttime   = config["starttime"].as<double>();
        endtime     = config["endtime"].as<double>();
    } catch (YAML::Exception &exception) {
        std::cout << "Failed when loading configuration. Please check the data length, data rate, and the process time!"
                  << std::endl;
        return -1;
    }

    // IMU x/y轴对调开关，配置文件里没写则默认不对调
    // optional switch to swap IMU x/y axes, default false if not configured
    try {
        g_imu_swap_xy = config["imuswapxy"].as<bool>();
    } catch (YAML::Exception &exception) {
        g_imu_swap_xy = false;
    }
    if (g_imu_swap_xy) {
        std::cout << " - IMU x/y axes will be SWAPPED (imuswapxy: true)" << std::endl;
    }

    // IMU丢数判定阈值。超过该间隔认为IMU有空洞，该历元跳过不滤波并重启滤波器。
    // 默认 0.1 s，与 ImuFileLoader 里"dt >= 0.1 就改用标称采样间隔"的阈值保持一致，
    // 因为正是从那里开始 dt 不再可信。
    // IMU data gap threshold; beyond it the epoch is skipped and the filter is restarted.
    double imumaxgap = 0.1;
    try {
        imumaxgap = config["imumaxgap"].as<double>();
    } catch (YAML::Exception &exception) {
        imumaxgap = 0.1;
    }
    std::cout << " - IMU gap threshold: " << imumaxgap << " s (epochs beyond it are skipped)" << std::endl;

    // GNSS抽稀间隔，不写或<=0则不抽稀
    // GNSS decimation interval, absent or <=0 means no decimation
    try {
        g_gnss_interval = config["gnssinterval"].as<double>();
    } catch (YAML::Exception &exception) {
        g_gnss_interval = 0;
    }
    if (g_gnss_interval > 0) {
        std::cout << " - GNSS decimated to " << 1.0 / g_gnss_interval << " Hz (gnssinterval: " << g_gnss_interval
                  << " s)" << std::endl;
    }

    // 加载GNSS文件和IMU文件
    // load GNSS file and IMU file
    GnssFileLoader gnssfile(gnsspath);
    ImuFileLoader imufile(imupath, imudatalen, imudatarate);

    // 构造GIEngine
    // Construct GIEngine
    GIEngine giengine(options);

    // 构造输出文件
    // construct output file
    // navfile: gnssweek(1) + time(1) + pos(3) + vel(3) + euler angle(3) = 11
    // imuerrfile: time(1) + gyrbias(3) + accbias(3) + gyrscale(3) + accscale(3) = 13
    // stdfile: time(1) + pva_std(9) + imubias_std(6) + imuscale_std(6) = 22
    int nav_columns = 11, imuerr_columns = 13, std_columns = 22;
    FileSaver navfile(outputpath + "/KF_GINS_Navresult.nav", nav_columns, FileSaver::TEXT);
    FileSaver imuerrfile(outputpath + "/KF_GINS_IMU_ERR.txt", imuerr_columns, FileSaver::TEXT);
    FileSaver stdfile(outputpath + "/KF_GINS_STD.txt", std_columns, FileSaver::TEXT);

    // 检查文件是否正确打开
    // check if these files are all opened
    if (!gnssfile.isOpen() || !imufile.isOpen() || !navfile.isOpen() || !imuerrfile.isOpen() || !stdfile.isOpen()) {
        std::cout << "Failed to open data file!" << std::endl;
        return -1;
    }

    // 检查处理时间
    // check process time
    if (endtime < 0) {
        endtime = imufile.endtime();
    }
    if (endtime > 604800 || starttime < imufile.starttime() || starttime > endtime) {
        std::cout << "Process time ERROR!" << std::endl;
        return -1;
    }

    // 数据对齐
    // data alignment
    IMU imu_cur;
    do {
        imu_cur = imufile.next();
        swapImuXY(imu_cur);
    } while (imu_cur.time < starttime);

    GNSS gnss;
    do {
        gnss = nextGnss(gnssfile);
    } while (gnss.time <= starttime);

    // 添加IMU数据到GIEngine中，补偿IMU误差
    // add imudata to GIEngine and compensate IMU error
    giengine.addImuData(imu_cur, true);

    // 添加GNSS数据到GIEngine
    // add gnssdata to GIEngine
    giengine.addGnssData(gnss);

    // 用于保存处理结果
    // used to save processing results
    double timestamp;
    NavState navstate;
    Eigen::MatrixXd cov;

    // 用于显示处理进程
    // used to display processing progress
    int percent = 0, lastpercent = 0;
    double interval = endtime - starttime;

    // IMU空洞统计，以及用于内插重启位置的上一个GNSS历元
    // IMU gap statistics, and the previous GNSS epoch used to interpolate the restart position
    double imu_pre_time = imu_cur.time;
    int gap_count       = 0;
    double gap_total    = 0;
    GNSS gnss_pre       = gnss;

    while (true) {
        // 当前IMU状态时间新于GNSS时间时，读取并添加新的GNSS数据到GIEngine
        // load new gnssdata when current state time is newer than GNSS time and add it to GIEngine
        if (gnss.time < imu_cur.time && !gnssfile.isEof()) {
            gnss_pre = gnss;
            gnss     = nextGnss(gnssfile);
            giengine.addGnssData(gnss);
        }

        // 读取并添加新的IMU数据到GIEngine
        // load new imudata and add it to GIEngine
        imu_cur = imufile.next();
        swapImuXY(imu_cur);
        if (imu_cur.time > endtime || imufile.isEof()) {
            break;
        }

        // IMU丢数：空洞期间没有角增量/速度增量，机械编排无从下手。硬撑过去的话状态会
        // 落后(落后量约等于车速 x 空洞时长)，随后被GNSS猛拽回来，在轨迹上留下米级尖峰。
        // 这里直接跳过该历元不滤波，并用空洞结束时刻的GNSS位置重启滤波器。
        // IMU data gap: skip this epoch without filtering and restart the filter from GNSS.
        if (imu_cur.time - imu_pre_time > imumaxgap) {
            double gap = imu_cur.time - imu_pre_time;

            // 把GNSS推进到空洞结束时刻之后，用前后两个历元内插出重启位置
            // advance GNSS past the gap end, then interpolate the restart position
            while (gnss.time < imu_cur.time && !gnssfile.isEof()) {
                gnss_pre = gnss;
                gnss     = nextGnss(gnssfile);
            }

            Eigen::Vector3d blh, blhstd;
            if (gnss_pre.time <= imu_cur.time && gnss.time > gnss_pre.time && gnss.time >= imu_cur.time) {
                double lamda = (imu_cur.time - gnss_pre.time) / (gnss.time - gnss_pre.time);
                blh          = gnss_pre.blh + lamda * (gnss.blh - gnss_pre.blh);
                blhstd       = gnss_pre.std + lamda * (gnss.std - gnss_pre.std);
            } else {
                // GNSS也没有覆盖到该时刻(例如文件已到末尾)，位置只能沿用空洞前的估计
                // GNSS does not cover this epoch, fall back to the pre-gap position estimate
                blh    = giengine.getNavState().pos;
                blhstd = options.initstate_std.pos;
            }

            giengine.restartAfterImuGap(blh, blhstd, imu_cur.time);

            // 只把当前IMU压入缓存供下一历元当作上一时刻使用，本历元不滤波、不输出
            // only cache the current imudata as the previous epoch; no filtering, no output here
            giengine.addImuData(imu_cur, true);

            imu_pre_time = imu_cur.time;
            gap_count++;
            gap_total += gap;
            std::cout << " - IMU gap " << std::fixed << std::setprecision(3) << gap << " s at "
                      << std::setprecision(3) << imu_cur.time << " s, epoch skipped and filter restarted"
                      << std::endl;
            continue;
        }
        imu_pre_time = imu_cur.time;

        giengine.addImuData(imu_cur);

        // 处理新的IMU数据
        // process new imudata
        giengine.newImuProcess();

        // 获取当前时间，IMU状态和协方差
        // get current timestamp, navigation state and covariance
        timestamp = giengine.timestamp();
        navstate  = giengine.getNavState();
        cov       = giengine.getCovariance();

        // 保存处理结果
        // save processing results
        writeNavResult(timestamp, navstate, navfile, imuerrfile);
        writeSTD(timestamp, cov, stdfile);

        // 显示处理进展
        // display processing progress
        percent = int((imu_cur.time - starttime) / interval * 100);
        if (percent - lastpercent >= 1) {
            std::cout << " - Processing: " << std::setw(3) << percent << "%\r" << std::flush;
            lastpercent = percent;
        }
    }

    // 关闭打开的文件
    // close opened file
    imufile.close();
    gnssfile.close();
    navfile.close();
    imuerrfile.close();
    stdfile.close();

    // 处理完毕
    // process finish
    auto te = absl::Now();
    std::cout << std::endl << std::endl << "KF-GINS Process Finish! ";
    std::cout << "From " << starttime << " s to " << endtime << " s, total " << interval << " s!" << std::endl;
    if (gap_count) {
        std::cout << "Skipped " << gap_count << " IMU gap(s), " << std::fixed << std::setprecision(3) << gap_total
                  << " s in total" << std::endl;
    }
    if (g_gnss_interval > 0) {
        std::cout << "GNSS decimation: kept " << g_gnss_kept << ", dropped " << g_gnss_dropped << ", effective rate "
                  << std::fixed << std::setprecision(3) << g_gnss_kept / interval << " Hz" << std::endl;
    }
    std::cout << "Cost " << absl::ToDoubleSeconds(te - ts) << " s in total" << std::endl;

    return 0;
}

/**
 * @brief 保存导航结果和IMU误差，已转换为常用单位
 *        save navigation result and imu error, converted them to common units
 * */
void writeNavResult(double time, NavState &navstate, FileSaver &navfile, FileSaver &imuerrfile) {

    std::vector<double> result;

    // 保存导航结果
    // save navigation result
    result.clear();
    result.push_back(0);
    result.push_back(time);
    result.push_back(navstate.pos[0] * R2D);
    result.push_back(navstate.pos[1] * R2D);
    result.push_back(navstate.pos[2]);
    result.push_back(navstate.vel[0]);
    result.push_back(navstate.vel[1]);
    result.push_back(navstate.vel[2]);
    result.push_back(navstate.euler[0] * R2D);
    result.push_back(navstate.euler[1] * R2D);
    result.push_back(navstate.euler[2] * R2D);
    navfile.dump(result);

    // 保存IMU误差
    // save IMU error
    auto imuerr = navstate.imuerror;
    result.clear();
    result.push_back(time);
    result.push_back(imuerr.gyrbias[0] * R2D * 3600);
    result.push_back(imuerr.gyrbias[1] * R2D * 3600);
    result.push_back(imuerr.gyrbias[2] * R2D * 3600);
    result.push_back(imuerr.accbias[0] * 1e5);
    result.push_back(imuerr.accbias[1] * 1e5);
    result.push_back(imuerr.accbias[2] * 1e5);
    result.push_back(imuerr.gyrscale[0] * 1e6);
    result.push_back(imuerr.gyrscale[1] * 1e6);
    result.push_back(imuerr.gyrscale[2] * 1e6);
    result.push_back(imuerr.accscale[0] * 1e6);
    result.push_back(imuerr.accscale[1] * 1e6);
    result.push_back(imuerr.accscale[2] * 1e6);
    imuerrfile.dump(result);
}

/**
 * @brief 保存标准差，已转换为常用单位
 *        save standard deviation, converted to common units
 * */
void writeSTD(double time, Eigen::MatrixXd &cov, FileSaver &stdfile) {

    std::vector<double> result;

    result.clear();
    result.push_back(time);
    // 保存位置、速度、姿态标准差
    // save position, velocity and attitude std
    for (int i = 0; i < 6; i++) {
        result.push_back(sqrt(cov(i, i)));
    }
    for (int i = 6; i < 9; i++) {
        result.push_back(sqrt(cov(i, i)) * R2D);
    }

    // 保存IMU误差标准差
    // save imu error std
    for (int i = 9; i < 12; i++) {
        result.push_back(sqrt(cov(i, i)) * R2D * 3600);
    }
    for (int i = 12; i < 15; i++) {
        result.push_back(sqrt(cov(i, i)) * 1e5);
    }
    for (int i = 15; i < 21; i++) {
        result.push_back(sqrt(cov(i, i)) * 1e6);
    }
    stdfile.dump(result);
}