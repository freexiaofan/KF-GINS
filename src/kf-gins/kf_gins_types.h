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

#ifndef KF_GINS_TYPES_H
#define KF_GINS_TYPES_H

#include <Eigen/Dense>
#include <iomanip>
#include <iostream>

#include "common/angle.h"

typedef struct Attitude {
    Eigen::Quaterniond qbn;
    Eigen::Matrix3d cbn;
    Eigen::Vector3d euler;
} Attitude;

typedef struct PVA {
    Eigen::Vector3d pos;
    Eigen::Vector3d vel;
    Attitude att;
} PVA;

typedef struct ImuError {
    Eigen::Vector3d gyrbias;
    Eigen::Vector3d accbias;
    Eigen::Vector3d gyrscale;
    Eigen::Vector3d accscale;
} ImuError;

typedef struct NavState {
    Eigen::Vector3d pos;
    Eigen::Vector3d vel;
    Eigen::Vector3d euler;

    ImuError imuerror;
} NavState;

typedef struct ImuNoise {
    Eigen::Vector3d gyr_arw;
    Eigen::Vector3d acc_vrw;
    Eigen::Vector3d gyrbias_std;
    Eigen::Vector3d accbias_std;
    Eigen::Vector3d gyrscale_std;
    Eigen::Vector3d accscale_std;
    double corr_time;
} ImuNoise;

/**
 * 静止约束配置。只有GNSS位置观测时，车辆静止期间航向、水平失准角和全部比例因子都不可观，
 * 状态会随系统噪声自由游走，表现为停车时位置抖动、起步瞬间位置跳变。
 * 这里加两类处理:
 *   1) 检测到静止后追加ZUPT/ZARU/ZIHR三类观测，把速度、陀螺零偏和航向直接约束住;
 *   2) 静止期把不可观状态(比例因子)的系统噪声置零，不让它们随机游走。
 *
 * options for static constraints. With GNSS position as the only measurement, heading,
 * horizontal misalignment and all scale factors are unobservable while the vehicle is
 * stationary, so those states random-walk with the system noise. Two remedies here:
 *   1) ZUPT/ZARU/ZIHR measurements once a static interval is detected;
 *   2) zero the system noise of the unobservable states (scale factors) while static.
 */
typedef struct StaticOptions {

    // 总开关，对应配置文件中的 static_log
    // master switch, the 'static_log' entry in the config file
    bool enable = false;

    // ---- 静止检测 / static detection ----
    // 阈值必须按"宁可漏检不可误检"来定: 漏检只是少加一次约束，误检会把蠕行(0.1~0.5 m/s)当成
    // 静止、被ZUPT强行按成零速，实测能攒出米级位置误差。下面的默认值在实测数据上真静止召回
    // 90%、蠕行段误检 0.4%、行驶段 0。
    // thresholds follow "a miss is cheaper than a false alarm": a miss only skips a constraint,
    // while a false alarm during creep (0.1~0.5 m/s) lets ZUPT force the velocity to zero and
    // measurably builds up metre-level position error. The defaults below give 90% recall on true
    // static intervals, 0.4% false alarms while creeping and 0 while driving on the test dataset.
    // 滑窗时长 [s]
    double window = 1.0;
    // 窗内平均角速度模阈值 [rad/s]
    double gyr_threshold = 0.10 * D2R;
    // 窗内比力模标准差阈值 [m/s^2]
    double acc_threshold = 0.04;
    // 进入静止的速度门限 [m/s]。此时ZUPT还没生效，速度估计是干净的，用它排除匀速直线行驶
    // (那时陀螺和比力也很平静)以及低速蠕行。
    // velocity gate for ENTERING the static state [m/s]. ZUPT is not active yet so the velocity
    // estimate is untouched; this rejects constant-speed straight driving (where the IMU is quiet
    // as well) and slow creeping.
    double vel_threshold = 0.10;
    // ---- ZUPT 的额外准入条件 / extra admission test for ZUPT ----
    // 起步检测在这套硬件上做不快，实测过三种信号都不行:
    //   - 滑窗IMU判据: 有整个窗长的固有延迟(窗里还装满静止样本)，滞后1 s、攒出0.33 m
    //   - 速度估计: ZUPT自己把它压在0.009~0.019 m/s，真静止p99是0.017，完全重叠
    //   - 短窗/长窗比力阶跃: 车起步只有约0.4 m/s^2，短窗均值阶跃p50仅0.07 m/s^2，
    //     而时间戳抖动让真静止段的p99就有0.38 m/s^2，分不开
    // 所以退出延迟的下限就是GNSS间隔，这是这套数据的物理限制。既然如此就限制损害:
    // 三项约束里只有ZUPT能把位置拖住(ZARU只碰陀螺零偏、ZIHR只碰航向，实测起步误差纹丝不动)，
    // 所以只给ZUPT加GNSS确认条件 —— 必须有一个足够新、且位置新息足够小的GNSS历元背书，
    // 才允许这一历元施加零速约束。这样即使起步没及时判出来，ZUPT最多多压 zupt_timeout 秒。
    // Move-off cannot be detected quickly on this hardware; three signals were measured and all
    // failed: the windowed IMU criteria lag by a full window (1 s, 0.33 m of error); the velocity
    // estimate is held at 0.009~0.019 m/s by ZUPT itself against a static p99 of 0.017 m/s (full
    // overlap); and the short-vs-long specific-force step is only 0.07 m/s^2 at move-off (the car
    // pulls away at ~0.4 m/s^2) against a static p99 of 0.38 m/s^2 caused by timestamp jitter.
    // The exit latency is therefore floored by the GNSS interval. So instead, bound the damage:
    // of the three constraints only ZUPT can drag the position (ZARU only touches the gyro bias,
    // ZIHR only the heading; measured move-off error is unchanged by either), so only ZUPT gets a
    // GNSS admission test -- it needs a fresh enough GNSS epoch with a small enough position
    // innovation to endorse it. A missed move-off then costs at most zupt_timeout seconds.
    //
    // 位置新息阈值 [m]。量级参考GNSS位置标准差; 真静止时滤波在平滑GNSS，新息明显小于1个sigma
    // (实测GNSS std模约0.025 m，静止期新息约0.01 m)，所以可以取到sigma以下而不误拒。
    // position innovation threshold [m], scaled to the GNSS position std. While genuinely static
    // the filter smooths GNSS so the innovation sits well below one sigma (measured: std norm
    // ~0.025 m, innovation ~0.01 m), which is why a sub-sigma value does not cause false rejects.
    double pos_threshold = 0.03;
    // 背书用的GNSS历元最大年龄 [s]。取得越小，起步没判出来时ZUPT的过压时间越短，
    // 但GNSS变稀之后ZUPT的占空比也跟着降低。
    // maximum age of the endorsing GNSS epoch [s]. Smaller bounds the over-clamping after a missed
    // move-off more tightly, at the cost of a lower ZUPT duty cycle once GNSS gets sparse.
    double zupt_timeout = 0.15;
    // 退出静止时IMU两项阈值的放宽倍数(滞回)，防止统计量在阈值附近反复进出静止。
    // 只作用在陀螺和比力两项上，速度门限不放宽。
    // relaxation factor applied to the two IMU thresholds when leaving the static state, avoids
    // chattering. It applies to the gyro and specific-force criteria only; the velocity gate is not
    // relaxed.
    double hysteresis = 1.5;

    // ---- 静止约束观测噪声 / measurement noise of the static constraints ----
    // 零速观测(ZUPT)标准差 [m/s]
    Eigen::Vector3d zupt_std = {0.02, 0.02, 0.02};
    // 零角速率观测(ZARU)标准差 [rad/s]，取单历元陀螺白噪声水平
    Eigen::Vector3d zaru_std = {0.05 * D2R, 0.05 * D2R, 0.05 * D2R};
    // 零积分航向观测(ZIHR)标准差 [rad]
    double zihr_std = 0.5 * D2R;
    // ZIHR施加间隔 [s]。参考航向在整个静止段是同一个值，逐历元施加会重复利用同一条信息、
    // 把航向协方差压得虚低，所以降频使用
    // ZIHR is applied at this interval; the reference yaw is constant over the whole static
    // interval, so applying it every epoch would reuse the same information and make the
    // heading covariance unrealistically small
    double zihr_interval = 1.0;

    // ---- 静止期冻结不可观状态 / freeze unobservable states while static ----
    // 冻结比例因子。静止时角速度为零、比力只有重力，比例因子完全不可观，必须冻结
    // scale factors are fully unobservable while static, freezing them is the point
    bool freeze_scale = true;
    // 冻结零偏。默认不冻结: 有了ZARU/ZUPT之后零偏反而是可观的，静止段正是估零偏的好时机
    // biases become observable thanks to ZARU/ZUPT, so a static interval is a good time to
    // estimate them, do not freeze them by default
    bool freeze_bias = false;

} StaticOptions;

/**
 * 非完整性约束(NHC)配置。车轮不侧滑、不离地，所以车体系下的横向和垂向速度约为零。
 * 这个约束不需要任何额外传感器，却能在GNSS中断期间同时约束住速度方向和航向 ——
 * 惯导递推时航向误差本来是自由增长的，NHC把"速度必须指向车头"这个信息注入进来，
 * 直接压住横向误差的累积。GNSS长时间失锁(隧道、地下车库)时收益最大。
 *
 * non-holonomic constraint: the wheels neither slip sideways nor leave the ground, so the lateral
 * and vertical velocity in the vehicle frame are near zero. It needs no extra sensor yet constrains
 * both the velocity direction and the heading during a GNSS outage, where the heading error would
 * otherwise grow unchecked. The payoff is largest during long outages (tunnels, underground).
 */
typedef struct NhcOptions {

    // 总开关，对应配置文件中的 nhc
    // master switch, the 'nhc' entry in the config file
    bool enable = false;

    // 横向、垂向速度观测标准差 [m/s]
    // std of the lateral and vertical velocity measurements [m/s]
    Eigen::Vector2d std = {0.20, 0.50};

    // 是否同时约束垂向速度。默认关闭。
    // 「车轮不离地」听起来和「不侧滑」一样成立，但实测在有坡度变化的路段(海底隧道先下坡再
    // 上坡)这条约束会把高程拽偏: 隧道末端高程误差 +0.04 m -> +2.90 m，而水平最大误差只从
    // 14.38 m 改善到 13.77 m。补了俯仰角速度的杆臂项也几乎没变(+2.94 -> +2.90)，说明不是
    // 杆臂问题，是约束本身在坡道上不成立。所以默认只约束横向。
    // 平坦路面(城市道路、停车场)可以打开，能再多拿一点水平精度。
    // whether to also constrain the vertical velocity. Off by default.
    // "the wheels stay on the ground" sounds as solid as "no sideslip", but on a road with changing
    // grade (the harbour tunnel descends then climbs) it measurably drags the height: tunnel-exit
    // height error goes +0.04 m -> +2.90 m while the horizontal max only improves 14.38 -> 13.77 m.
    // Adding the pitch-rate lever term barely changed it (+2.94 -> +2.90), so this is not a lever
    // problem: the constraint genuinely does not hold on a grade. Enable it on flat roads.
    bool use_vertical = false;

    // IMU 到车辆瞬时转动中心(约等于后轴中心)的纵向距离 [m]。
    // IMU 不在转动中心上时，转弯会让IMU处产生真实的横向速度 v_lat = wz * lever，
    // 转弯越急这个"违反约束"的量越大。直接用固定std会让滤波器在转弯时被错误观测拉偏，
    // 所以把它折进观测噪声: std_lat_eff = sqrt(std_lat^2 + (lever*wz)^2)。
    // 不清楚具体值时给个 1~2 m 的量级即可，宁可偏大。
    // longitudinal distance from the IMU to the vehicle's instantaneous centre of rotation
    // (roughly the rear axle) [m]. Off-centre mounting makes turning produce a genuine lateral
    // velocity v_lat = wz * lever at the IMU, so a fixed std would let the filter be pulled by a
    // measurement that is simply wrong while cornering. Fold it into the noise instead:
    // std_lat_eff = sqrt(std_lat^2 + (lever*wz)^2). When unknown, 1~2 m is a safe over-estimate.
    double lever = 1.5;

    // 低于该速度不施加约束 [m/s]。停车和蠕行时车体前向没有定义，约束反而有害;
    // 静止的情况交给 static_log 那套 ZUPT/ZARU/ZIHR 处理。
    // below this speed the constraint is not applied [m/s]: the vehicle's forward direction is
    // undefined when stopped or creeping, and static intervals are handled by static_log instead.
    double min_speed = 2.0;

    // 施加间隔 [s]。约束误差(侧滑、路面起伏)在时间上是强相关的，逐历元按独立观测施加会
    // 让滤波器过度自信，把协方差压得虚低。降频到 10~20 Hz 量级即可。
    // application interval [s]. The constraint error (sideslip, road undulation) is strongly
    // time-correlated, so applying it every epoch as an independent measurement makes the filter
    // overconfident and drives the covariance unrealistically low. 10~20 Hz is plenty.
    double interval = 0.1;

} NhcOptions;

/**
 * 轮速计(里程计)辅助配置。观测车体系前向速度，正好补上 NHC 留空的那个轴 ——
 * NHC 只管横向/垂向速度为零，前向速度完全没有先验(见 NhcOptions 的说明)。
 * GNSS 长时间失锁(隧道、地下车库)时，纯惯导+NHC 只能压住侧向漂移，位置误差仍随时间
 * 累积；加上轮速的前向速度后，整个水平速度矢量被钉住，误差增长模式从"随时间"的惯性
 * 递推变成"随里程 x 航向误差"的航位推算，是数量级上的改善。
 *
 * wheel-odometer aiding: observes the forward velocity in the vehicle frame, exactly the
 * axis NhcOptions leaves unconstrained (the forward speed has no prior there). During a long
 * GNSS outage (tunnel, underground), pure inertial + NHC only bounds the lateral drift while
 * the along-track position error keeps growing with time; adding the odometer's forward
 * velocity pins down the full horizontal velocity vector, turning inertial coasting into dead
 * reckoning -- the error then grows with distance travelled x heading error instead of time,
 * an order-of-magnitude improvement.
 */
typedef struct WheelOdomOptions {

    // 总开关，对应配置文件中的 wheelodom。不写则默认关闭，此时滤波流程与原版完全一致，
    // 轮速比例因子状态的协方差和过程噪声也钉死为0 (状态永远待在初值上，无副作用)。
    // master switch, the 'wheelodom' entry in the config file. Absent means off and the filter
    // behaves exactly as before; the scale-factor state's covariance and process noise are
    // also pinned to 0 so it stays inert at its initial value.
    bool enable = false;

    // ---- 观测噪声 / measurement noise ----
    // 前向速度观测标准差 [m/s]。经验起点: 主机厂CAN轮速一般有 0.02~0.05 m/s 的量化,
    // 加上转弯时内外轮差速带来的滑移，给 0.15 m/s 是一个不算激进的起点，实测数据到手后
    // 应按 EKF 新息重新调。
    // forward velocity measurement std [m/s]. A reasonable starting point: automotive CAN
    // wheel speed typically quantizes at 0.02~0.05 m/s, plus cornering slip between the inner
    // and outer wheels; 0.15 m/s is not an aggressive default and should be retuned from the
    // filter innovation once real data is available.
    double std = 0.15;

    // ---- 杆臂 / lever arm ----
    // 里程计有效测量点相对IMU的杆臂，IMU坐标系(前右下)下的分量 [m]。
    // 注意和 antlever/nhcopt.lever 不同: 前向速度观测对纵向(x)杆臂不敏感(轮速计和IMU
    // 沿车身前后错开不影响测到的前向速度大小)，只有横向(y)/垂向(z)杆臂才会通过
    // omega x lever 把转弯的偏航角速度、爬坡的俯仰角速度耦合进前向速度里，这里按
    // NHC同样的思路把它折进观测噪声(见 wheelodomUpdate 实现)，不建对应的状态。
    // 大多数安装横向/垂向偏移很小，不清楚时给 0 即可。
    // lever arm from the IMU to the odometer's effective measurement point, in the IMU frame
    // (forward-right-down) [m]. Unlike antlever/nhcopt.lever, the forward-velocity measurement
    // is insensitive to the longitudinal (x) lever (a fore-aft offset along the vehicle body
    // does not change the forward speed magnitude); only the lateral (y) / vertical (z) lever
    // couples the yaw rate (cornering) / pitch rate (grade change) into the forward velocity
    // via omega x lever. That coupling is folded into the measurement noise the same way NHC
    // does it (see wheelodomUpdate), not modelled as its own state. Most installations have a
    // negligible lateral/vertical offset; 0 is a safe default when unknown.
    Eigen::Vector3d lever = {0, 0, 0};

    // ---- 安装偏角 / mounting misalignment ----
    // 里程计测速方向(车辆纵轴)相对IMU x轴绕IMU z轴的安装偏角 [rad]。车辆坐标系和IMU
    // 一般不会精确对齐(标定误差、非刚性安装)，偏角会直接把侧向速度混进前向速度观测。
    // 可观性弱、且这类安装误差变化极慢，这里不做在线估计，只做固定补偿: 用这个角度把
    // 观测方向转回IMU系再送入EKF。没标定过时给0，标定出来再填。
    // mounting yaw of the odometer's sensing direction (the vehicle's longitudinal axis)
    // relative to the IMU x-axis, about the IMU z-axis [rad]. The vehicle frame and the IMU
    // are rarely perfectly aligned (calibration error, non-rigid mounting), and a misalignment
    // leaks lateral velocity straight into the forward-velocity measurement. This is weakly
    // observable and changes extremely slowly, so it is not estimated online -- only a fixed
    // compensation is applied: rotate the measurement direction back into the IMU frame by
    // this angle before feeding the EKF. Use 0 until it has been calibrated.
    double mount_yaw = 0;

    // ---- 最小速度门限 / minimum speed gate ----
    // 低于该速度不施加约束 [m/s]。和 nhcopt.min_speed 同样的道理: 停车和蠕行时轮速计
    // 本身最不可信(启停冲击、原地打滑、编码器量化误差占比大)，这段交给 static_log 的
    // ZUPT 处理即可。
    // below this speed the update is not applied [m/s]. Same reasoning as nhcopt.min_speed:
    // the wheel odometer itself is least trustworthy at a stop or while creeping (stop/start
    // jerk, wheel spin in place, quantization error dominates); static_log's ZUPT already
    // covers that regime.
    double min_speed = 0.5;

    // 施加间隔 [s]。约束误差(滑移、路面起伏)时间上强相关，逐历元当独立观测施加会让
    // 滤波器过度自信；轮速计采样率通常也比IMU低得多，降频到位顺带省算力。
    // application interval [s]. The measurement error (slip, road undulation) is strongly
    // time-correlated, so applying it every epoch as an independent observation makes the
    // filter overconfident; the wheel speed sensor's own rate is usually far below the IMU's,
    // so decimating also saves compute for free.
    double interval = 0.1;

    // ---- 比例因子 / scale factor ----
    // 轮速计"脉冲/转速 -> 速度"的换算系数会随胎压、胎面磨损、温度漂移，不能当常数，
    // 建成一个EKF状态(一阶高斯-马尔科夫过程，复用 imunoise.corrtime 做相关时间: 胎压/
    // 磨损同属小时量级的慢过程，没必要单独配一个相关时间)。
    // 初始标准差 [-] (无量纲, 0.05 = 5%): 装车时标定过给小一点(1%量级)，没标定过给
    // 大一点(5%量级，对应轮胎滚动半径几个百分点的不确定度)。
    // the odometer's "pulse/RPM -> speed" conversion factor drifts with tyre pressure, tread
    // wear and temperature and cannot be treated as constant, so it is modelled as an EKF
    // state (a first-order Gauss-Markov process reusing imunoise.corrtime as the correlation
    // time -- tyre pressure/wear drift is a slow, hours-scale process just like the IMU's,
    // no need for a separate time constant).
    // initial std [-] (unitless, 0.05 = 5%): use something around 1% if it was calibrated at
    // install time, around 5% (a realistic uncertainty on the tyre rolling radius) if not.
    double init_scale_std = 0.05;
    // 比例因子过程噪声标准差 [-]，量级参考IMU比例因子(gsstd/asstd)对应的量级，给一个
    // 很小的值即可，只是让状态能跟着胎压/温度的季节性变化缓慢漂移。
    // process noise std of the scale factor [-], on the same small scale as the IMU's own
    // scale-factor instability (gsstd/asstd) -- just enough for the state to slowly track
    // seasonal tyre pressure/temperature drift.
    double scale_std = 1e-4;

} WheelOdomOptions;

typedef struct GINSOptions {

    // 初始状态和状态标准差
    // initial state and state standard deviation
    NavState initstate;
    NavState initstate_std;

    // IMU噪声参数
    // imu noise parameters
    ImuNoise imunoise;

    // 安装参数
    // install parameters
    Eigen::Vector3d antlever = {0, 0, 0};

    // 是否把GNSS天线杆臂当作EKF状态在线估计。默认关闭，此时行为与原版完全一致
    // (杆臂作为固定常量直接用于gnssUpdate，不引入额外自由度)。
    // 杆臂只有载体姿态变化时才可观(参考antenna_pos的H_phi推导：不同航向/姿态下
    // 杆臂投影到导航系的方向不同，GNSS位置新息才能把杆臂误差和位置误差分开)，
    // 静止或长时间匀速直线行驶时是不可观的，估计值会原地不动，不会发散。
    // whether to estimate the GNSS antenna leverarm online as an EKF state. Off by default,
    // in which case behaviour is identical to the original (the leverarm is used as a fixed
    // constant in gnssUpdate, adding no extra degree of freedom).
    // The leverarm is observable only while the attitude varies (see the H_phi derivation for
    // antenna_pos: at different headings/attitudes the leverarm projects differently into the
    // nav frame, letting the GNSS position innovation separate leverarm error from position
    // error); while static or driving straight at constant speed it is unobservable and the
    // estimate simply stays put rather than diverging.
    bool antlever_est = false;

    // 杆臂估计的初始标准差，IMU坐标系(前右下) [m]。只在antlever_est为true时使用，
    // 决定了EKF一开始允许杆臂偏离antlever初值多少；不需要时留空即可(antlever_est=false)。
    // initial std of the leverarm estimate, IMU frame (forward-right-down) [m]. Used only when
    // antlever_est is true; bounds how far the EKF is allowed to move away from the antlever
    // initial value. Leave unset when antlever_est is false.
    Eigen::Vector3d antlever_std = {0, 0, 0};

    // 静止约束参数
    // static constraint parameters
    StaticOptions staticopt;

    // 非完整性约束参数
    // non-holonomic constraint parameters
    NhcOptions nhcopt;

    // 轮速计辅助参数
    // wheel-odometer aiding parameters
    WheelOdomOptions wheelodomopt;

    void print_options() {
        std::cout << "---------------KF-GINS Options:---------------" << std::endl;

        // 打印初始状态
        // print initial state
        std::cout << " - Initial State: " << std::endl;
        std::cout << '\t' << "- initial position: ";
        std::cout << std::setprecision(12) << initstate.pos[0] * R2D << "  ";
        std::cout << std::setprecision(12) << initstate.pos[1] * R2D << "  ";
        std::cout << std::setprecision(6) << initstate.pos[2] << " [deg, deg, m] " << std::endl;
        std::cout << '\t' << "- initial velocity: " << initstate.vel.transpose() << " [m/s] " << std::endl;
        std::cout << '\t' << "- initial attitude: " << initstate.euler.transpose() * R2D << " [deg] " << std::endl;
        std::cout << '\t' << "- initial gyrbias : " << initstate.imuerror.gyrbias.transpose() * R2D * 3600
                  << " [deg/h] " << std::endl;
        std::cout << '\t' << "- initial accbias : " << initstate.imuerror.accbias.transpose() * 1e5 << " [mGal] "
                  << std::endl;
        std::cout << '\t' << "- initial gyrscale: " << initstate.imuerror.gyrscale.transpose() * 1e6 << " [ppm] "
                  << std::endl;
        std::cout << '\t' << "- initial accscale: " << initstate.imuerror.accscale.transpose() * 1e6 << " [ppm] "
                  << std::endl;

        // 打印初始状态标准差
        // print initial state STD
        std::cout << " - Initial State STD: " << std::endl;
        std::cout << '\t' << "- initial position std: " << initstate_std.pos.transpose() << " [m] " << std::endl;
        std::cout << '\t' << "- initial velocity std: " << initstate_std.vel.transpose() << " [m/s] " << std::endl;
        std::cout << '\t' << "- initial attitude std: " << initstate_std.euler.transpose() * R2D << " [deg] "
                  << std::endl;
        std::cout << '\t' << "- initial gyrbias std: " << initstate_std.imuerror.gyrbias.transpose() * R2D * 3600
                  << " [deg/h] " << std::endl;
        std::cout << '\t' << "- initial accbias std: " << initstate_std.imuerror.accbias.transpose() * 1e5 << " [mGal] "
                  << std::endl;
        std::cout << '\t' << "- initial gyrscale std: " << initstate_std.imuerror.gyrscale.transpose() * 1e6
                  << " [ppm] " << std::endl;
        std::cout << '\t' << "- initial accscale std: " << initstate_std.imuerror.accscale.transpose() * 1e6
                  << " [ppm] " << std::endl;

        // 打印IMU噪声参数
        // print IMU noise parameters
        std::cout << " - IMU noise: " << std::endl;
        std::cout << '\t' << "- arw: " << imunoise.gyr_arw.transpose() * R2D * 60 << " [deg/sqrt(h)] " << std::endl;
        std::cout << '\t' << "- vrw: " << imunoise.acc_vrw.transpose() * 60 << " [m/s/sqrt(h)] " << std::endl;
        std::cout << '\t' << "- gyrbias  std: " << imunoise.gyrbias_std.transpose() * R2D * 3600 << " [deg/h] "
                  << std::endl;
        std::cout << '\t' << "- accbias  std: " << imunoise.accbias_std.transpose() * 1e5 << " [mGal] " << std::endl;
        std::cout << '\t' << "- gyrscale std: " << imunoise.gyrscale_std.transpose() * 1e6 << " [ppm] " << std::endl;
        std::cout << '\t' << "- accscale std: " << imunoise.accscale_std.transpose() * 1e6 << " [ppm] " << std::endl;
        std::cout << '\t' << "- correlation time: " << imunoise.corr_time / 3600.0 << " [h] " << std::endl;

        // 打印GNSS天线杆臂
        // print GNSS antenna leverarm
        std::cout << " - Antenna leverarm: " << antlever.transpose() << " [m], online estimate: "
                  << (antlever_est ? "ON (std " + std::to_string(antlever_std.x()) + " " +
                                          std::to_string(antlever_std.y()) + " " + std::to_string(antlever_std.z()) + " m)"
                                   : "OFF")
                  << std::endl;

        // 打印静止约束参数
        // print static constraint parameters
        std::cout << " - Static constraint (static_log): " << (staticopt.enable ? "ON" : "OFF") << std::endl;
        if (staticopt.enable) {
            std::cout << '\t' << "- detect window: " << staticopt.window << " [s] " << std::endl;
            std::cout << '\t' << "- gyr threshold: " << staticopt.gyr_threshold * R2D << " [deg/s] " << std::endl;
            std::cout << '\t' << "- acc threshold: " << staticopt.acc_threshold << " [m/s^2] " << std::endl;
            std::cout << '\t' << "- vel threshold: " << staticopt.vel_threshold
                      << " [m/s], imu threshold hysteresis on exit: " << staticopt.hysteresis << std::endl;
            std::cout << '\t' << "- ZUPT admission: gnss innovation < " << staticopt.pos_threshold << " [m], age < "
                      << staticopt.zupt_timeout << " [s] " << std::endl;
            std::cout << '\t' << "- ZUPT std: " << staticopt.zupt_std.transpose() << " [m/s] " << std::endl;
            std::cout << '\t' << "- ZARU std: " << staticopt.zaru_std.transpose() * R2D << " [deg/s] " << std::endl;
            std::cout << '\t' << "- ZIHR std: " << staticopt.zihr_std * R2D << " [deg], interval "
                      << staticopt.zihr_interval << " [s] " << std::endl;
            std::cout << '\t' << "- freeze scale: " << (staticopt.freeze_scale ? "yes" : "no")
                      << ", freeze bias: " << (staticopt.freeze_bias ? "yes" : "no") << std::endl;
        }
        // 打印非完整性约束参数
        // print non-holonomic constraint parameters
        std::cout << " - Non-holonomic constraint (nhc): " << (nhcopt.enable ? "ON" : "OFF") << std::endl;
        if (nhcopt.enable) {
            std::cout << '\t' << "- lateral std: " << nhcopt.std[0] << " [m/s], vertical: "
                      << (nhcopt.use_vertical ? std::to_string(nhcopt.std[1]) + " [m/s]" : std::string("OFF"))
                      << std::endl;
            std::cout << '\t' << "- lever to rotation centre: " << nhcopt.lever << " [m] " << std::endl;
            std::cout << '\t' << "- min speed: " << nhcopt.min_speed << " [m/s], interval "
                      << nhcopt.interval << " [s] " << std::endl;
        }

        // 打印轮速计辅助参数
        // print wheel-odometer aiding parameters
        std::cout << " - Wheel-odometer aiding (odo): " << (wheelodomopt.enable ? "ON" : "OFF") << std::endl;
        if (wheelodomopt.enable) {
            std::cout << '\t' << "- forward vel std: " << wheelodomopt.std << " [m/s] " << std::endl;
            std::cout << '\t' << "- lever arm: " << wheelodomopt.lever.transpose() << " [m], mount yaw: "
                      << wheelodomopt.mount_yaw * R2D << " [deg] " << std::endl;
            std::cout << '\t' << "- min speed: " << wheelodomopt.min_speed << " [m/s], interval " << wheelodomopt.interval
                      << " [s] " << std::endl;
            std::cout << '\t' << "- scale factor init std: " << wheelodomopt.init_scale_std * 1e2 << " [%], process std: "
                      << wheelodomopt.scale_std * 1e2 << " [%] " << std::endl;
        }

        std::cout << std::endl;
    }

} GINSOptions;

#endif // KF_GINS_TYPES_H
