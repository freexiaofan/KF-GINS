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

#include <algorithm>

#include "common/earth.h"
#include "common/rotation.h"

#include "gi_engine.h"
#include "insmech.h"

GIEngine::GIEngine(GINSOptions &options) {

    this->options_ = options;
    options_.print_options();
    timestamp_ = 0;

    // 设置协方差矩阵，系统噪声阵和系统误差状态矩阵大小
    // resize covariance matrix, system noise matrix, and system error state matrix
    Cov_.resize(RANK, RANK);
    Qc_.resize(NOISERANK, NOISERANK);
    dx_.resize(RANK, 1);
    Cov_.setZero();
    Qc_.setZero();
    dx_.setZero();

    // 初始化系统噪声阵
    // initialize noise matrix
    auto imunoise                   = options_.imunoise;
    Qc_.block(ARW_ID, ARW_ID, 3, 3) = imunoise.gyr_arw.cwiseProduct(imunoise.gyr_arw).asDiagonal();
    Qc_.block(VRW_ID, VRW_ID, 3, 3) = imunoise.acc_vrw.cwiseProduct(imunoise.acc_vrw).asDiagonal();
    Qc_.block(BGSTD_ID, BGSTD_ID, 3, 3) =
        2 / imunoise.corr_time * imunoise.gyrbias_std.cwiseProduct(imunoise.gyrbias_std).asDiagonal();
    Qc_.block(BASTD_ID, BASTD_ID, 3, 3) =
        2 / imunoise.corr_time * imunoise.accbias_std.cwiseProduct(imunoise.accbias_std).asDiagonal();
    Qc_.block(SGSTD_ID, SGSTD_ID, 3, 3) =
        2 / imunoise.corr_time * imunoise.gyrscale_std.cwiseProduct(imunoise.gyrscale_std).asDiagonal();
    Qc_.block(SASTD_ID, SASTD_ID, 3, 3) =
        2 / imunoise.corr_time * imunoise.accscale_std.cwiseProduct(imunoise.accscale_std).asDiagonal();

    // 轮速计比例因子误差过程噪声。未开启wheelodom时钉死为0，状态永远待在初值(0)上，无副作用
    // wheel-odometer scale factor process noise. Pinned to 0 while wheelodom is disabled, so the state
    // stays inert at its initial value (0) with no side effect
    Qc_(WHEELODOMSSTD_ID, WHEELODOMSSTD_ID) =
        options_.wheelodomopt.enable ? 2 / imunoise.corr_time * options_.wheelodomopt.scale_std * options_.wheelodomopt.scale_std : 0.0;

    // 设置系统状态(位置、速度、姿态和IMU误差)初值和初始协方差
    // set initial state (position, velocity, attitude and IMU error) and covariance
    initialize(options_.initstate, options_.initstate_std);
}

void GIEngine::initialize(const NavState &initstate, const NavState &initstate_std) {

    // 初始化位置、速度、姿态
    // initialize position, velocity and attitude
    pvacur_.pos       = initstate.pos;
    pvacur_.vel       = initstate.vel;
    pvacur_.att.euler = initstate.euler;
    pvacur_.att.cbn   = Rotation::euler2matrix(pvacur_.att.euler);
    pvacur_.att.qbn   = Rotation::euler2quaternion(pvacur_.att.euler);
    // 初始化IMU误差
    // initialize imu error
    imuerror_ = initstate.imuerror;

    // 给上一时刻状态赋同样的初值
    // set the same value to the previous state
    pvapre_ = pvacur_;

    // 初始化协方差
    // initialize covariance
    ImuError imuerror_std            = initstate_std.imuerror;
    Cov_.block(P_ID, P_ID, 3, 3)     = initstate_std.pos.cwiseProduct(initstate_std.pos).asDiagonal();
    Cov_.block(V_ID, V_ID, 3, 3)     = initstate_std.vel.cwiseProduct(initstate_std.vel).asDiagonal();
    Cov_.block(PHI_ID, PHI_ID, 3, 3) = initstate_std.euler.cwiseProduct(initstate_std.euler).asDiagonal();
    Cov_.block(BG_ID, BG_ID, 3, 3)   = imuerror_std.gyrbias.cwiseProduct(imuerror_std.gyrbias).asDiagonal();
    Cov_.block(BA_ID, BA_ID, 3, 3)   = imuerror_std.accbias.cwiseProduct(imuerror_std.accbias).asDiagonal();
    Cov_.block(SG_ID, SG_ID, 3, 3)   = imuerror_std.gyrscale.cwiseProduct(imuerror_std.gyrscale).asDiagonal();
    Cov_.block(SA_ID, SA_ID, 3, 3)   = imuerror_std.accscale.cwiseProduct(imuerror_std.accscale).asDiagonal();

    // 初始化轮速计比例因子误差及其协方差。未开启wheelodom时钉死为0，不引入额外自由度
    // initialize the wheel-odometer scale factor error and its covariance. Pinned to 0 while odo
    // is disabled, introducing no extra degree of freedom
    wheelodomscale_              = 0;
    Cov_(WHEELODOMS_ID, WHEELODOMS_ID) = options_.wheelodomopt.enable ? options_.wheelodomopt.init_scale_std * options_.wheelodomopt.init_scale_std
                                                     : 0.0;

    // 初始化GNSS天线杆臂估计及其协方差。未开启antlever_est时钉死为0，杆臂在gnssUpdate里
    // 恒等于配置的antlever初值，不引入额外自由度
    // initialize the GNSS antenna leverarm estimate and its covariance. Pinned to 0 while
    // antlever_est is disabled, so the leverarm used in gnssUpdate stays exactly at the
    // configured antlever value, introducing no extra degree of freedom
    antlever_ = options_.antlever;
    Cov_.block(LEVER_ID, LEVER_ID, 3, 3).setZero();
    if (options_.antlever_est) {
        Cov_.block(LEVER_ID, LEVER_ID, 3, 3) =
            options_.antlever_std.cwiseProduct(options_.antlever_std).asDiagonal();
    }
}

void GIEngine::restartAfterImuGap(const Eigen::Vector3d &blh, const Eigen::Vector3d &blh_std, double timestamp) {

    NavState state;
    state.pos   = blh;
    state.vel   = pvacur_.vel;
    state.euler = pvacur_.att.euler;
    // IMU零偏和比例因子是慢变量，空洞前的估计仍然可用，保留下来
    // imu bias and scale are slowly varying, keep the estimates learned before the gap
    state.imuerror = imuerror_;

    NavState state_std = options_.initstate_std;
    state_std.pos      = blh_std;

    // 轮速计比例因子和GNSS天线杆臂同样是慢变量(杆臂近乎常量)，initialize()会把它们重置到
    // 初值，重启后手动还原
    // the odometer scale factor and the GNSS antenna leverarm are likewise slowly varying (the
    // leverarm is near-constant); initialize() resets them, so restore them by hand after the call
    double preserved_odoscale         = wheelodomscale_;
    Eigen::Vector3d preserved_antlever = antlever_;
    initialize(state, state_std);
    wheelodomscale_ = preserved_odoscale;
    antlever_        = preserved_antlever;

    timestamp_ = timestamp;

    // 丢掉空洞前的IMU缓存，避免下一历元用跨空洞的两帧做机械编排
    // drop the imudata cached before the gap, so the next epoch does not mechanize across it
    imupre_ = IMU();
    imucur_ = IMU();

    // 空洞前缓存的GNSS已经过期，不要再用它更新
    // the gnssdata cached before the gap is stale, do not use it for update
    gnssdata_.isvalid = false;

    // 静止检测滑窗里的IMU也跨越了空洞，清掉重新攒
    // the detection window also spans the gap, clear it and refill
    staticwindow_.clear();
    isstatic_           = false;
    gnssinnovationtime_ = -1e10;
}

void GIEngine::newImuProcess() {

    // 当前IMU时间作为系统当前状态时间,
    // set current IMU time as the current state time
    timestamp_ = imucur_.time;

    // 静止检测。必须在insPropagation之前做，因为静止期要冻结不可观状态的系统噪声，
    // 构造Qd时就要知道结果。用的是本历元还没补偿的原始IMU，零偏量级(约10 deg/h)远小于
    // 检测阈值，不补偿不影响判断。
    // detect static before insPropagation: freezing the system noise of the unobservable
    // states needs the result while Qd is being built
    bool laststatic = isstatic_;
    isstatic_       = options_.staticopt.enable && detectStatic();

    // 如果GNSS有效，则将更新时间设置为GNSS时间
    // set update time as the gnss time if gnssdata is valid
    double updatetime = gnssdata_.isvalid ? gnssdata_.time : -1;

    // 判断是否需要进行GNSS更新
    // determine if we should do GNSS update
    int res = isToUpdate(imupre_.time, imucur_.time, updatetime);

    if (res == 0) {
        // 只传播导航状态
        // only propagate navigation state
        insPropagation(imupre_, imucur_);
    } else if (res == 1) {
        // GNSS数据靠近上一历元，先对上一历元进行GNSS更新
        // gnssdata is near to the previous imudata, we should firstly do gnss update
        gnssUpdate(gnssdata_);
        stateFeedback();

        pvapre_ = pvacur_;
        insPropagation(imupre_, imucur_);
    } else if (res == 2) {
        // GNSS数据靠近当前历元，先对当前IMU进行状态传播
        // gnssdata is near current imudata, we should firstly propagate navigation state
        insPropagation(imupre_, imucur_);
        gnssUpdate(gnssdata_);
        stateFeedback();
    } else {
        // GNSS数据在两个IMU数据之间(不靠近任何一个), 将当前IMU内插到整秒时刻
        // gnssdata is between the two imudata, we interpolate current imudata to gnss time
        IMU midimu;
        imuInterpolate(imupre_, imucur_, updatetime, midimu);
        // NOTE：内插之后采样间隔会变化，严格上不满足INSMech的假设，但影响较小暂时忽略
        // Interpolation changes sampling interval, slightly violating INSMech's assumption (negligible for now)

        // 对前一半IMU进行状态传播
        // propagate navigation state for the first half imudata
        insPropagation(imupre_, midimu);

        // 整秒时刻进行GNSS更新，并反馈系统状态
        // do GNSS position update at the whole second and feedback system states
        gnssUpdate(gnssdata_);
        stateFeedback();

        // 对后一半IMU进行状态传播
        // propagate navigation state for the second half imudata
        pvapre_ = pvacur_;
        insPropagation(midimu, imucur_);
    }

    // 静止约束。刚进入静止时锁存当前航向作为ZIHR的参考
    // static constraints; latch the current yaw as the ZIHR reference when a static interval begins
    if (isstatic_ && !laststatic) {
        staticyaw_  = pvacur_.att.euler[2];
        statictime_ = timestamp_;
        zihrtime_   = timestamp_;
        std::cout << " - Static detected at " << std::fixed << std::setprecision(3) << timestamp_
                  << " s, yaw locked at " << std::setprecision(3) << staticyaw_ * R2D << " deg" << std::endl;
    } else if (!isstatic_ && laststatic) {
        std::cout << " - Static released at " << std::fixed << std::setprecision(3) << timestamp_ << " s, lasted "
                  << std::setprecision(3) << timestamp_ - statictime_ << " s" << std::endl;
    }
    if (isstatic_) {
        staticUpdate();
        stateFeedback();
    }

    // 非完整性约束。静止时不施加: 车体前向没有定义，静止交给上面那套ZUPT/ZARU/ZIHR。
    // non-holonomic constraint; not applied while static, where the forward direction is undefined
    // and the ZUPT/ZARU/ZIHR set above takes over
    if (options_.nhcopt.enable && !isstatic_ && pvacur_.vel.norm() > options_.nhcopt.min_speed &&
        (timestamp_ - nhctime_) >= options_.nhcopt.interval) {
        nhctime_ = timestamp_;
        nhcUpdate();
        stateFeedback();
    }

    // 轮速计前向速度更新。静止时不施加: 轮速在启停冲击/原地打滑时最不可信，且这段已经
    // 交给static_log的ZUPT/ZARU/ZIHR处理; 补上NHC故意留空的前向轴。
    // wheel-odometer forward-velocity update; not applied while static, where the wheel speed is
    // least trustworthy (stop/start jerk, wheel spin in place) and static_log's ZUPT/ZARU/ZIHR
    // already covers that regime. Fills in the forward axis NHC deliberately leaves alone.
    if (options_.wheelodomopt.enable && !isstatic_ && imucur_.wheelodomvalid && imucur_.dt > 0 &&
        (timestamp_ - wheelodomtime_) >= options_.wheelodomopt.interval) {
        double v_odo = imucur_.wheelodomvel / imucur_.dt;
        if (v_odo > options_.wheelodomopt.min_speed) {
            wheelodomtime_ = timestamp_;
            wheelodomUpdate();
            stateFeedback();
        }
    }

    // 检查协方差矩阵对角线元素
    // check diagonal elements of current covariance matrix
    checkCov();

    // 更新上一时刻的状态和IMU数据
    // update system state and imudata at the previous epoch
    pvapre_ = pvacur_;
    imupre_ = imucur_;
}

void GIEngine::imuCompensate(IMU &imu) {

    // 补偿IMU零偏
    // compensate the imu bias
    imu.dtheta -= imuerror_.gyrbias * imu.dt;
    imu.dvel -= imuerror_.accbias * imu.dt;

    // 补偿IMU比例因子
    // compensate the imu scale
    Eigen::Vector3d gyrscale, accscale;
    gyrscale   = Eigen::Vector3d::Ones() + imuerror_.gyrscale;
    accscale   = Eigen::Vector3d::Ones() + imuerror_.accscale;
    imu.dtheta = imu.dtheta.cwiseProduct(gyrscale.cwiseInverse());
    imu.dvel   = imu.dvel.cwiseProduct(accscale.cwiseInverse());
}

void GIEngine::insPropagation(IMU &imupre, IMU &imucur) {

    // 对当前IMU数据(imucur)补偿误差, 上一IMU数据(imupre)已经补偿过了
    // compensate imu error to 'imucur', 'imupre' has been compensated
    imuCompensate(imucur);
    // IMU状态更新(机械编排算法)
    // update imustate(mechanization)
    INSMech::insMech(pvapre_, pvacur_, imupre, imucur);

    // 系统噪声传播，姿态误差采用phi角误差模型
    // system noise propagate, phi-angle error model for attitude error
    Eigen::MatrixXd Phi, F, Qd, G;

    // 初始化Phi阵(状态转移矩阵)，F阵，Qd阵(传播噪声阵)，G阵(噪声驱动阵)
    // initialize Phi (state transition), F matrix, Qd(propagation noise) and G(noise driven) matrix
    Phi.resizeLike(Cov_);
    F.resizeLike(Cov_);
    Qd.resizeLike(Cov_);
    G.resize(RANK, NOISERANK);
    Phi.setIdentity();
    F.setZero();
    Qd.setZero();
    G.setZero();

    // 使用上一历元状态计算状态转移矩阵
    // compute state transition matrix using the previous state
    Eigen::Vector2d rmrn;
    Eigen::Vector3d wie_n, wen_n;
    double gravity;
    rmrn    = Earth::meridianPrimeVerticalRadius(pvapre_.pos[0]);
    gravity = Earth::gravity(pvapre_.pos);
    wie_n << WGS84_WIE * cos(pvapre_.pos[0]), 0, -WGS84_WIE * sin(pvapre_.pos[0]);
    wen_n << pvapre_.vel[1] / (rmrn[1] + pvapre_.pos[2]), -pvapre_.vel[0] / (rmrn[0] + pvapre_.pos[2]),
        -pvapre_.vel[1] * tan(pvapre_.pos[0]) / (rmrn[1] + pvapre_.pos[2]);

    Eigen::Matrix3d temp;
    Eigen::Vector3d accel, omega;
    double rmh, rnh;

    rmh   = rmrn[0] + pvapre_.pos[2];
    rnh   = rmrn[1] + pvapre_.pos[2];
    accel = imucur.dvel / imucur.dt;
    omega = imucur.dtheta / imucur.dt;

    // 位置误差
    // position error
    temp.setZero();
    temp(0, 0)                = -pvapre_.vel[2] / rmh;
    temp(0, 2)                = pvapre_.vel[0] / rmh;
    temp(1, 0)                = pvapre_.vel[1] * tan(pvapre_.pos[0]) / rnh;
    temp(1, 1)                = -(pvapre_.vel[2] + pvapre_.vel[0] * tan(pvapre_.pos[0])) / rnh;
    temp(1, 2)                = pvapre_.vel[1] / rnh;
    F.block(P_ID, P_ID, 3, 3) = temp;
    F.block(P_ID, V_ID, 3, 3) = Eigen::Matrix3d::Identity();

    // 速度误差
    // velocity error
    temp.setZero();
    temp(0, 0) = -2 * pvapre_.vel[1] * WGS84_WIE * cos(pvapre_.pos[0]) / rmh -
                 pow(pvapre_.vel[1], 2) / rmh / rnh / pow(cos(pvapre_.pos[0]), 2);
    temp(0, 2) = pvapre_.vel[0] * pvapre_.vel[2] / rmh / rmh - pow(pvapre_.vel[1], 2) * tan(pvapre_.pos[0]) / rnh / rnh;
    temp(1, 0) = 2 * WGS84_WIE * (pvapre_.vel[0] * cos(pvapre_.pos[0]) - pvapre_.vel[2] * sin(pvapre_.pos[0])) / rmh +
                 pvapre_.vel[0] * pvapre_.vel[1] / rmh / rnh / pow(cos(pvapre_.pos[0]), 2);
    temp(1, 2) = (pvapre_.vel[1] * pvapre_.vel[2] + pvapre_.vel[0] * pvapre_.vel[1] * tan(pvapre_.pos[0])) / rnh / rnh;
    temp(2, 0) = 2 * WGS84_WIE * pvapre_.vel[1] * sin(pvapre_.pos[0]) / rmh;
    temp(2, 2) = -pow(pvapre_.vel[1], 2) / rnh / rnh - pow(pvapre_.vel[0], 2) / rmh / rmh +
                 2 * gravity / (sqrt(rmrn[0] * rmrn[1]) + pvapre_.pos[2]);
    F.block(V_ID, P_ID, 3, 3) = temp;
    temp.setZero();
    temp(0, 0)                  = pvapre_.vel[2] / rmh;
    temp(0, 1)                  = -2 * (WGS84_WIE * sin(pvapre_.pos[0]) + pvapre_.vel[1] * tan(pvapre_.pos[0]) / rnh);
    temp(0, 2)                  = pvapre_.vel[0] / rmh;
    temp(1, 0)                  = 2 * WGS84_WIE * sin(pvapre_.pos[0]) + pvapre_.vel[1] * tan(pvapre_.pos[0]) / rnh;
    temp(1, 1)                  = (pvapre_.vel[2] + pvapre_.vel[0] * tan(pvapre_.pos[0])) / rnh;
    temp(1, 2)                  = 2 * WGS84_WIE * cos(pvapre_.pos[0]) + pvapre_.vel[1] / rnh;
    temp(2, 0)                  = -2 * pvapre_.vel[0] / rmh;
    temp(2, 1)                  = -2 * (WGS84_WIE * cos(pvapre_.pos(0)) + pvapre_.vel[1] / rnh);
    F.block(V_ID, V_ID, 3, 3)   = temp;
    F.block(V_ID, PHI_ID, 3, 3) = Rotation::skewSymmetric(pvapre_.att.cbn * accel);
    F.block(V_ID, BA_ID, 3, 3)  = pvapre_.att.cbn;
    F.block(V_ID, SA_ID, 3, 3)  = pvapre_.att.cbn * (accel.asDiagonal());

    // 姿态误差
    // attitude error
    temp.setZero();
    temp(0, 0) = -WGS84_WIE * sin(pvapre_.pos[0]) / rmh;
    temp(0, 2) = pvapre_.vel[1] / rnh / rnh;
    temp(1, 2) = -pvapre_.vel[0] / rmh / rmh;
    temp(2, 0) = -WGS84_WIE * cos(pvapre_.pos[0]) / rmh - pvapre_.vel[1] / rmh / rnh / pow(cos(pvapre_.pos[0]), 2);
    temp(2, 2) = -pvapre_.vel[1] * tan(pvapre_.pos[0]) / rnh / rnh;
    F.block(PHI_ID, P_ID, 3, 3) = temp;
    temp.setZero();
    temp(0, 1)                    = 1 / rnh;
    temp(1, 0)                    = -1 / rmh;
    temp(2, 1)                    = -tan(pvapre_.pos[0]) / rnh;
    F.block(PHI_ID, V_ID, 3, 3)   = temp;
    F.block(PHI_ID, PHI_ID, 3, 3) = -Rotation::skewSymmetric(wie_n + wen_n);
    F.block(PHI_ID, BG_ID, 3, 3)  = -pvapre_.att.cbn;
    F.block(PHI_ID, SG_ID, 3, 3)  = -pvapre_.att.cbn * (omega.asDiagonal());

    // IMU零偏误差和比例因子误差，建模成一阶高斯-马尔科夫过程
    // imu bias error and scale error, modeled as the first-order Gauss-Markov process
    F.block(BG_ID, BG_ID, 3, 3) = -1 / options_.imunoise.corr_time * Eigen::Matrix3d::Identity();
    F.block(BA_ID, BA_ID, 3, 3) = -1 / options_.imunoise.corr_time * Eigen::Matrix3d::Identity();
    F.block(SG_ID, SG_ID, 3, 3) = -1 / options_.imunoise.corr_time * Eigen::Matrix3d::Identity();
    F.block(SA_ID, SA_ID, 3, 3) = -1 / options_.imunoise.corr_time * Eigen::Matrix3d::Identity();

    // 轮速计比例因子误差，同样建模成一阶高斯-马尔科夫过程，复用IMU误差的相关时间
    // wheel-odometer scale factor error, likewise a first-order Gauss-Markov process reusing the
    // IMU error correlation time
    F(WHEELODOMS_ID, WHEELODOMS_ID) = -1 / options_.imunoise.corr_time;

    // GNSS天线杆臂误差没有对应的F/G/Qc项: 它是装车后固定不变的物理量，不是随机游走或
    // 高斯-马尔科夫过程，建模成"随机常量"最合适 —— F块留零、不接入G，Phi对应块自然是单位阵，
    // Qc对应块也是零(Qc_在构造函数里setZero后从未写过LEVER_ID块)，估计值只在gnssUpdate里
    // 被观测新息改变，历元传播之间保持不变
    // the GNSS antenna leverarm error has no F/G/Qc term: it is a fixed physical quantity that does
    // not change once mounted, not a random walk or Gauss-Markov process, so "random constant" is
    // the right model -- the F block stays zero and is not wired into G, so the corresponding Phi
    // block is the identity and the corresponding Qc block is zero (Qc_ is zero-initialized in the
    // constructor and its LEVER_ID block is never written). The estimate only moves when gnssUpdate
    // applies a measurement innovation, staying put between epochs.

    // 系统噪声驱动矩阵
    // system noise driven matrix
    G.block(V_ID, VRW_ID, 3, 3)    = pvapre_.att.cbn;
    G.block(PHI_ID, ARW_ID, 3, 3)  = pvapre_.att.cbn;
    G.block(BG_ID, BGSTD_ID, 3, 3) = Eigen::Matrix3d::Identity();
    G.block(BA_ID, BASTD_ID, 3, 3) = Eigen::Matrix3d::Identity();
    G.block(SG_ID, SGSTD_ID, 3, 3) = Eigen::Matrix3d::Identity();
    G.block(SA_ID, SASTD_ID, 3, 3) = Eigen::Matrix3d::Identity();
    G(WHEELODOMS_ID, WHEELODOMSSTD_ID)         = 1;

    // 状态转移矩阵
    // compute the state transition matrix
    Phi.setIdentity();
    Phi = Phi + F * imucur.dt;

    // 静止期冻结不可观状态: 把对应的系统噪声置零，不让它们随机游走。
    // 静止时角速度为零、比力只有重力，比例因子完全没有激励，一旦让它们带着满量的噪声传播，
    // 每次停车都会攒进一段虚假的比例因子，起步后再污染姿态。
    // freeze the unobservable states while static by zeroing their system noise: with zero
    // angular rate and gravity-only specific force the scale factors get no excitation at all,
    // and letting them propagate with full noise accumulates garbage over every stop
    Eigen::MatrixXd Qc = Qc_;
    if (isstatic_) {
        if (options_.staticopt.freeze_scale) {
            Qc.block(SGSTD_ID, SGSTD_ID, 3, 3).setZero();
            Qc.block(SASTD_ID, SASTD_ID, 3, 3).setZero();
            // 静止时轮速计同样完全不可观(轮速本身就是0)，比例因子没有激励，一并冻结
            // while static the wheel odometer is likewise fully unobservable (the wheel speed
            // itself is 0), the scale factor gets no excitation either, freeze it as well
            Qc(WHEELODOMSSTD_ID, WHEELODOMSSTD_ID) = 0.0;
        }
        if (options_.staticopt.freeze_bias) {
            Qc.block(BGSTD_ID, BGSTD_ID, 3, 3).setZero();
            Qc.block(BASTD_ID, BASTD_ID, 3, 3).setZero();
        }
    }

    // 计算系统传播噪声
    // compute system propagation noise
    Qd = G * Qc * G.transpose() * imucur.dt;
    Qd = (Phi * Qd * Phi.transpose() + Qd) / 2;

    // EKF预测传播系统协方差和系统误差状态
    // do EKF predict to propagate covariance and error state
    EKFPredict(Phi, Qd);
}

void GIEngine::gnssUpdate(GNSS &gnssdata) {

    // IMU位置转到GNSS天线相位中心位置。用antlever_(当前杆臂估计)而不是options_.antlever，
    // antlever_est关闭时两者恒相等，开启时antlever_会被gnssUpdate自己的观测持续修正
    // convert IMU position to GNSS antenna phase center position. Uses antlever_ (the current
    // leverarm estimate) rather than options_.antlever -- the two are always equal while
    // antlever_est is off, and antlever_ gets continuously corrected by gnssUpdate itself once on
    Eigen::Vector3d antenna_pos;
    Eigen::Matrix3d Dr, Dr_inv;
    Dr_inv      = Earth::DRi(pvacur_.pos);
    Dr          = Earth::DR(pvacur_.pos);
    antenna_pos = pvacur_.pos + Dr_inv * pvacur_.att.cbn * antlever_;

    // GNSS位置测量新息
    // compute GNSS position innovation
    Eigen::MatrixXd dz;
    dz = Dr * (antenna_pos - gnssdata.blh);

    // 构造GNSS位置观测矩阵
    // construct GNSS position measurement matrix
    //
    // 杆臂误差项的推导: antenna_pos_hat = pos_hat + Dr_inv*Cbn_hat*lever_hat，把lever_hat =
    // lever_true + dlever(和位置/速度/姿态同样的"估计-真值"约定)代入并线性化，多出的一项是
    // Cbn_hat*dlever，所以H在LEVER_ID块直接是当前姿态阵Cbn(和F.block(V_ID,BA_ID)=Cbn用的是
    // 同一个近似: 用估计值本身做线性化系数)。antlever_est关闭时该列对应的协方差恒为0，这一列
    // 乘出来的卡尔曼增益也恒为0，不影响其它状态。
    // derivation of the leverarm-error term: antenna_pos_hat = pos_hat + Dr_inv*Cbn_hat*lever_hat.
    // Substituting lever_hat = lever_true + dlever (same "estimate - truth" convention as
    // position/velocity/attitude) and linearizing leaves an extra Cbn_hat*dlever term, so H's
    // LEVER_ID block is simply the current attitude matrix Cbn (the same trick as
    // F.block(V_ID,BA_ID)=Cbn: use the estimate itself as the linearization coefficient). While
    // antlever_est is off the covariance for that column is always 0, so the resulting Kalman
    // gain column is always 0 and no other state is affected.
    Eigen::MatrixXd H_gnsspos;
    H_gnsspos.resize(3, Cov_.rows());
    H_gnsspos.setZero();
    H_gnsspos.block(0, P_ID, 3, 3)     = Eigen::Matrix3d::Identity();
    H_gnsspos.block(0, PHI_ID, 3, 3)   = Rotation::skewSymmetric(pvacur_.att.cbn * antlever_);
    H_gnsspos.block(0, LEVER_ID, 3, 3) = pvacur_.att.cbn;

    // 记录位置新息，静止约束用它作为ZUPT的准入条件
    // keep the position innovation, the static constraints use it as the ZUPT admission test
    gnssinnovation_     = dz.norm();
    gnssinnovationtime_ = gnssdata.time;

    // 位置观测噪声阵
    // construct measurement noise matrix
    Eigen::MatrixXd R_gnsspos;
    R_gnsspos = gnssdata.std.cwiseProduct(gnssdata.std).asDiagonal();

    // EKF更新协方差和误差状态
    // do EKF update to update covariance and error state
    EKFUpdate(dz, H_gnsspos, R_gnsspos);

    // GNSS更新之后设置为不可用
    // Set GNSS invalid after update
    gnssdata.isvalid = false;
}

void GIEngine::nhcUpdate() {

    const auto &opt = options_.nhcopt;

    // 把速度估计旋到车体系，取横向(体y)和垂向(体z)两个分量作为观测
    // rotate the velocity estimate into the vehicle frame; the lateral (body y) and vertical
    // (body z) components are the measurements
    Eigen::Matrix3d cnb = pvacur_.att.cbn.transpose();
    Eigen::Vector3d v_b = cnb * pvacur_.vel;

    // 观测模型: v_b = Cnb * v_n。对误差状态求导，速度误差和失准角都进来:
    //   v_b_hat - v_b_true = Cnb*dv - Cnb*[v_n x]*phi
    // 失准角那一项是这个约束能压住航向的根本原因 —— 航向错了速度就不指向车头，
    // 横向分量随之不为零。只有速度观测(或只有位置观测)时航向是弱可观的，
    // 加上"速度必须沿车头"这条信息之后就变强了。
    // measurement model v_b = Cnb * v_n. Differentiating w.r.t. the error states brings in both the
    // velocity error and the misalignment:  v_b_hat - v_b_true = Cnb*dv - Cnb*[v_n x]*phi
    // That misalignment term is exactly why this constraint bounds the heading: a wrong heading
    // means the velocity does not point along the vehicle's forward axis, so the lateral component
    // stops being zero.
    Eigen::Matrix3d h_v   = cnb;
    Eigen::Matrix3d h_phi = -cnb * Rotation::skewSymmetric(pvacur_.vel);

    // 前向速度不约束(那是真实车速，没有先验)。垂向是否约束看 use_vertical，见其说明。
    // the forward component is the actual speed and is not constrained; the vertical is optional
    int rows = opt.use_vertical ? 2 : 1;
    Eigen::MatrixXd dz(rows, 1), H(rows, Cov_.rows()), R(rows, rows);
    dz.setZero();
    H.setZero();
    R.setZero();

    for (int row = 0; row < rows; row++) {
        int axis                   = row + 1; // 体y(横向), 体z(垂向)
        dz(row, 0)                 = v_b[axis];
        H.block(row, V_ID, 1, 3)   = h_v.row(axis);
        H.block(row, PHI_ID, 1, 3) = h_phi.row(axis);
    }

    // IMU不在车辆转动中心上时，转动会在IMU处产生真实的横向/垂向速度 omega*lever，这不是约束
    // 被违反，而是约束本身在这个位置不成立。把它折进观测噪声，转得越急越不信这条观测。
    //   横向: 偏航角速度 wz * lever  (转弯)
    //   垂向: 俯仰角速度 wy * lever  (上下坡的坡度变化)
    // 垂向这一项很关键: 海底隧道先下坡再上坡，不补偿的话垂向约束会把高程拽偏
    // (实测隧道末端高程误差 +0.04 m -> +2.94 m)。
    // off-centre mounting produces a genuine lateral/vertical velocity omega*lever at the IMU:
    // the constraint simply does not hold there. Fold it into the noise so the harder the rotation,
    // the less the measurement is trusted. Lateral uses the yaw rate (cornering), vertical uses the
    // pitch rate (grade changes). The vertical term matters: the harbour tunnel descends and then
    // climbs, and without it the vertical constraint drags the height off (measured: tunnel-exit
    // height error +0.04 m -> +2.94 m).
    Eigen::Vector3d omega = imucur_.dt > 0 ? Eigen::Vector3d(imucur_.dtheta / imucur_.dt)
                                           : Eigen::Vector3d::Zero();
    double lat_extra = opt.lever * omega[2];
    R(0, 0)          = opt.std[0] * opt.std[0] + lat_extra * lat_extra;
    if (opt.use_vertical) {
        double ver_extra = opt.lever * omega[1];
        R(1, 1)          = opt.std[1] * opt.std[1] + ver_extra * ver_extra;
    }

    EKFUpdate(dz, H, R);
}

void GIEngine::wheelodomUpdate() {

    const auto &opt = options_.wheelodomopt;

    // 里程计增量除以采样间隔还原成前向速度[m/s]，再用当前比例因子估计补偿。
    // 比例因子口径和IMU零偏/比例因子一致("真值-估计")，所以用(1+wheelodomscale_)相除
    // recover the forward speed [m/s] from the distance increment, then compensate it with the
    // current scale-factor estimate. Same "truth - estimate" convention as the IMU bias/scale
    // states, hence dividing by (1 + wheelodomscale_)
    double v_raw  = imucur_.wheelodomvel / imucur_.dt;
    double v_comp = v_raw / (1.0 + wheelodomscale_);

    // 里程计测速方向在IMU系下的表示，只建模绕IMU z轴的安装偏角
    // the odometer's sensing direction expressed in the IMU frame, modelling only the mounting
    // yaw about the IMU z-axis
    Eigen::Vector3d d_b(cos(opt.mount_yaw), sin(opt.mount_yaw), 0.0);

    Eigen::Matrix3d cnb  = pvacur_.att.cbn.transpose();
    Eigen::Vector3d v_b  = cnb * pvacur_.vel;
    double v_pred        = d_b.dot(v_b);

    // 观测模型: v_pred = d_b^T*Cnb*v_n。对误差状态求导，速度误差和失准角都进来，
    // 和nhcUpdate的h_v/h_phi是同一个推导，只是投影到d_b方向上
    // measurement model v_pred = d_b^T*Cnb*v_n; differentiating w.r.t. the error states brings in
    // the same velocity-error / misalignment terms as nhcUpdate's h_v/h_phi, projected onto d_b
    Eigen::RowVector3d h_v   = d_b.transpose() * cnb;
    Eigen::RowVector3d h_phi = -d_b.transpose() * cnb * Rotation::skewSymmetric(pvacur_.vel);

    // 比例因子误差状态的系数: 对 v_comp = v_raw/(1+wheelodomscale_hat) 在当前估计附近线性化，
    // 用当前补偿值本身近似系数(和F里Cbn*diag(accel)是同一手法: 用测量值本身做系数)
    // coefficient of the scale-factor error state: linearizing v_comp = v_raw/(1+wheelodomscale_hat)
    // around the current estimate, using the compensated value itself as the coefficient -- the
    // same trick as Cbn*diag(accel) in F
    double h_wheelodoms = -v_comp;

    // 杆臂效应折进观测噪声: 横向/垂向杆臂在转弯/俯仰时会在里程计测点产生真实的前向速度分量
    // omega x lever，这不是观测被违反，是约束本身在这个位置不精确成立(和nhcUpdate同思路)
    // fold the lever-arm effect into the measurement noise: a lateral/vertical lever produces a
    // genuine forward-velocity component omega x lever at the odometer's location while cornering
    // or pitching -- the measurement is not being violated, the assumption just does not hold
    // exactly there (same treatment as nhcUpdate)
    Eigen::Vector3d omega = imucur_.dtheta / imucur_.dt;
    double lever_extra    = opt.lever.z() * omega.y() - opt.lever.y() * omega.z();

    Eigen::MatrixXd dz(1, 1), H(1, Cov_.rows()), R(1, 1);
    H.setZero();
    dz(0, 0)                 = v_pred - v_comp;
    H.block(0, V_ID, 1, 3)   = h_v;
    H.block(0, PHI_ID, 1, 3) = h_phi;
    H(0, WHEELODOMS_ID)            = h_wheelodoms;
    R(0, 0)                  = opt.std * opt.std + lever_extra * lever_extra;

    EKFUpdate(dz, H, R);
}

bool GIEngine::detectStatic() {

    const auto &opt = options_.staticopt;

    // 维护滑窗
    // maintain the sliding window
    staticwindow_.push_back(imucur_);
    while (!staticwindow_.empty() && imucur_.time - staticwindow_.front().time > opt.window) {
        staticwindow_.pop_front();
    }

    // 窗口还没攒够(启动阶段、或刚经历IMU空洞清过窗)，宁可漏检不可误检
    // window not filled yet (startup, or just cleared after an IMU gap); prefer a miss over a false alarm
    if (staticwindow_.size() < 2 || staticwindow_.back().time - staticwindow_.front().time < opt.window / 2) {
        return false;
    }

    // 窗内角速度均值，以及比力模的均值和标准差
    // mean angular rate, and mean/std of the specific force magnitude over the window
    Eigen::Vector3d omega_sum = Eigen::Vector3d::Zero();
    double f_sum = 0, f2_sum = 0;
    int count = 0;
    for (const auto &imu : staticwindow_) {
        if (imu.dt <= 0) {
            continue;
        }
        omega_sum += imu.dtheta / imu.dt;
        double f = (imu.dvel / imu.dt).norm();
        f_sum += f;
        f2_sum += f * f;
        count++;
    }
    if (count < 2) {
        return false;
    }

    double omega_norm = (omega_sum / count).norm();
    double f_mean     = f_sum / count;
    double f_std      = sqrt(std::max(f2_sum / count - f_mean * f_mean, 0.0));

    // 滞回: 已经判静止时用放宽的IMU阈值退出。否则统计量在阈值附近抖动会让状态反复进出静止，
    // ZIHR的参考航向被反复重锁，约束就白加了。
    // hysteresis: once static, use relaxed IMU thresholds to leave. Otherwise statistics hovering
    // around the threshold flip the state back and forth and the ZIHR reference yaw keeps being
    // re-latched, defeating the constraint.
    double scale = isstatic_ ? opt.hysteresis : 1.0;

    if (!(omega_norm < opt.gyr_threshold * scale) || !(f_std < opt.acc_threshold * scale)) {
        return false;
    }

    // 速度门限。ZUPT生效后这一项会被压住、对退出基本是瞎的，所以它主要起"进入"时排除蠕行
    // 和匀速直线行驶的作用; ZUPT自身的准入由staticUpdate里的GNSS背书条件把关。
    // velocity gate. Once ZUPT is active this goes blind, so its real job is rejecting creeping and
    // constant-speed driving when ENTERING; ZUPT's own admission is handled by the GNSS endorsement
    // test in staticUpdate.
    return pvacur_.vel.norm() < opt.vel_threshold;
}

void GIEngine::staticUpdate() {

    const auto &opt = options_.staticopt;

    // ZIHR的参考航向在整个静止段是同一个值，逐历元施加等于反复利用同一条信息，会把航向
    // 协方差压得虚低、起步后反而拉不回来，所以按间隔降频施加
    // the ZIHR reference is constant over the static interval, applying it every epoch reuses
    // the same information and drives the heading covariance unrealistically low
    bool use_zihr = (timestamp_ - zihrtime_) >= opt.zihr_interval;
    if (use_zihr) {
        zihrtime_ = timestamp_;
    }

    // ZUPT的准入条件: 必须有一个足够新、位置新息足够小的GNSS历元背书。三项约束里只有ZUPT
    // 能把位置拖住，而起步在这套硬件上探测不快(详见StaticOptions里的说明)，所以给它单独设闸，
    // 把"起步没及时判出来"的代价限制在 zupt_timeout 之内。
    // ZUPT admission: it needs a fresh enough GNSS epoch with a small enough position innovation to
    // endorse it. Of the three constraints only ZUPT can drag the position, and move-off cannot be
    // detected quickly on this hardware (see StaticOptions), so it gets its own gate to bound the
    // cost of a missed move-off to zupt_timeout.
    bool use_zupt = (timestamp_ - gnssinnovationtime_ < opt.zupt_timeout) && (gnssinnovation_ < opt.pos_threshold);

    // 组合观测: 3行ZARU (+ 3行ZUPT) (+ 1行ZIHR)
    // stacked measurement: 3 rows ZARU (+ 3 rows ZUPT) (+ 1 row ZIHR)
    int rows = 3 + (use_zupt ? 3 : 0) + (use_zihr ? 1 : 0);
    Eigen::MatrixXd dz(rows, 1), H(rows, Cov_.rows()), R(rows, rows);
    dz.setZero();
    H.setZero();
    R.setZero();
    int row = 3; // ZARU固定占前3行，后续观测从这里往下排 / ZARU takes rows 0..2

    // ---- ZARU: 静止时陀螺只应敏感地球自转在载体系的投影，残差就是陀螺零偏 ----
    // ---- ZARU: while static the gyro only senses the earth rotation, the residual is the bias ----
    // imucur_已经在insPropagation里补偿过零偏和比例因子，dtheta/dt就是补偿后的角速度估计
    // imucur_ has been compensated inside insPropagation, so dtheta/dt is the compensated rate
    Eigen::Vector3d omega = imucur_.dtheta / imucur_.dt;
    Eigen::Vector3d wie_n(WGS84_WIE * cos(pvacur_.pos[0]), 0, -WGS84_WIE * sin(pvacur_.pos[0]));

    // 注意符号: KF-GINS里位置/速度/姿态误差状态是"估计-真值"，而IMU零偏和比例因子误差状态
    // 是"真值-估计"(看stateFeedback里零偏用+=、位置速度用-=, 以及F(V,BA)=+Cbn)，
    // 所以零偏项取正号: dz = omega_hat - Cnb*wie_n ≈ (bg_true - bg_hat)
    // NOTE on signs: in KF-GINS the position/velocity/attitude error states are
    // (estimate - truth) while the imu bias/scale error states are (truth - estimate) -- see the
    // '+=' for biases against the '-=' for position/velocity in stateFeedback, and F(V,BA)=+Cbn.
    // Hence the positive sign on the bias term.
    dz.block(0, 0, 3, 1)    = omega - pvacur_.att.cbn.transpose() * wie_n;
    H.block(0, BG_ID, 3, 3) = Eigen::Matrix3d::Identity();
    R.block(0, 0, 3, 3)     = opt.zaru_std.cwiseProduct(opt.zaru_std).asDiagonal();

    // 这里故意只观测陀螺零偏，不写失准角项和比例因子项:
    //  - 失准角项本该是 Cnb*[wie_n x]。但地球自转 7.3e-5 rad/s 比这颗MEMS单历元陀螺噪声
    //    7e-4 rad/s 还小一个量级，算出来的增益 P_phi*H_phi/R 约0.11 却不可忽略，等于让滤波器
    //    拿MEMS做罗经对准，实测把航向随机游走推大一倍多。这个量级的IMU对准不了，必须去掉。
    //  - 比例因子项本该是 diag(omega)。静止时omega就是陀螺白噪声本身，用它构造H会让H和dz的
    //    噪声完全相关，滤波器把噪声"解释"成比例因子，实测冲到1e5 ppm。静止时比例因子完全
    //    不可观，正确做法是不观测(并按freeze_scale冻结其系统噪声)。
    // Deliberately only the gyro bias is observed here:
    //  - the misalignment term would be Cnb*[wie_n x], but the earth rate 7.3e-5 rad/s is an order
    //    of magnitude BELOW this MEMS' single-epoch gyro noise of 7e-4 rad/s, while the resulting
    //    gain P_phi*H_phi/R ~ 0.11 is not negligible. That is gyrocompassing with a MEMS; measured
    //    to more than double the heading random walk. This grade of IMU cannot align, drop it.
    //  - the scale term would be diag(omega), but while static omega IS the gyro white noise, so
    //    H becomes perfectly correlated with the noise in dz and the filter "explains" that noise
    //    as a scale factor -- measured to run away to 1e5 ppm. Scale factors are unobservable
    //    while static; do not observe them (freeze their system noise via freeze_scale instead).

    // ---- ZUPT: 静止时载体速度为零 ----
    // ---- ZUPT: the carrier velocity is zero while static ----
    // 误差状态定义为 dx = 估计值 - 真值, 所以新息就是速度估计本身
    // the error state is defined as dx = estimate - truth, so the innovation is the estimate itself
    if (use_zupt) {
        dz.block(row, 0, 3, 1)   = pvacur_.vel;
        H.block(row, V_ID, 3, 3) = Eigen::Matrix3d::Identity();
        R.block(row, row, 3, 3)  = opt.zupt_std.cwiseProduct(opt.zupt_std).asDiagonal();
        row += 3;
    }

    // ---- ZIHR: 静止期间航向不应变化 ----
    // ---- ZIHR: the heading must not change during the static interval ----
    if (use_zihr) {
        double yaw   = pvacur_.att.euler[2];
        double pitch = pvacur_.att.euler[1];

        double dyaw = yaw - staticyaw_;
        if (dyaw > M_PI) {
            dyaw -= 2 * M_PI;
        } else if (dyaw < -M_PI) {
            dyaw += 2 * M_PI;
        }

        // 航向角误差与phi角误差的关系: dyaw = -phi_D - tan(pitch) * (cos(yaw)*phi_N + sin(yaw)*phi_E)
        // 由 yaw = atan2(Cbn(1,0), Cbn(0,0)) 和 Cbn_hat = (I - [phi x]) * Cbn 推得
        // relation between the yaw error and the phi-angle error, derived from
        // yaw = atan2(Cbn(1,0), Cbn(0,0)) and Cbn_hat = (I - [phi x]) * Cbn
        double tanpitch = tan(std::max(std::min(pitch, 80 * D2R), -80 * D2R));

        dz(row, 0)         = dyaw;
        H(row, PHI_ID + 0) = -tanpitch * cos(yaw);
        H(row, PHI_ID + 1) = -tanpitch * sin(yaw);
        H(row, PHI_ID + 2) = -1.0;
        R(row, row)        = opt.zihr_std * opt.zihr_std;
        row += 1;
    }

    EKFUpdate(dz, H, R);
}

int GIEngine::isToUpdate(double imutime1, double imutime2, double updatetime) const {

    if (abs(imutime1 - updatetime) < TIME_ALIGN_ERR) {
        // 更新时间靠近imutime1
        // updatetime is near to imutime1
        return 1;
    } else if (abs(imutime2 - updatetime) <= TIME_ALIGN_ERR) {
        // 更新时间靠近imutime2
        // updatetime is near to imutime2
        return 2;
    } else if (imutime1 < updatetime && updatetime < imutime2) {
        // 更新时间在imutime1和imutime2之间, 但不靠近任何一个
        // updatetime is between imutime1 and imutime2, but not near to either
        return 3;
    } else {
        // 更新时间不在imutimt1和imutime2之间，且不靠近任何一个
        // updatetime is not bewteen imutime1 and imutime2, and not near to either.
        return 0;
    }
}

void GIEngine::EKFPredict(Eigen::MatrixXd &Phi, Eigen::MatrixXd &Qd) {

    assert(Phi.rows() == Cov_.rows());
    assert(Qd.rows() == Cov_.rows());

    // 传播系统协方差和误差状态
    // propagate system covariance and error state
    Cov_ = Phi * Cov_ * Phi.transpose() + Qd;
    dx_  = Phi * dx_;
}

void GIEngine::EKFUpdate(Eigen::MatrixXd &dz, Eigen::MatrixXd &H, Eigen::MatrixXd &R) {

    assert(H.cols() == Cov_.rows());
    assert(dz.rows() == H.rows());
    assert(dz.rows() == R.rows());
    assert(dz.cols() == 1);

    // 计算Kalman增益
    // Compute Kalman Gain
    auto temp         = H * Cov_ * H.transpose() + R;
    Eigen::MatrixXd K = Cov_ * H.transpose() * temp.inverse();

    // 更新系统误差状态和协方差
    // update system error state and covariance
    Eigen::MatrixXd I;
    I.resizeLike(Cov_);
    I.setIdentity();
    I = I - K * H;
    // 如果每次更新后都进行状态反馈，则更新前dx_一直为0，下式可以简化为：dx_ = K * dz;
    // if state feedback is performed after every update, dx_ is always zero before the update
    // the following formula can be simplified as : dx_ = K * dz;
    dx_  = dx_ + K * (dz - H * dx_);
    Cov_ = I * Cov_ * I.transpose() + K * R * K.transpose();
}

void GIEngine::stateFeedback() {

    Eigen::Vector3d vectemp;

    // 位置误差反馈
    // posisiton error feedback
    Eigen::Vector3d delta_r = dx_.block(P_ID, 0, 3, 1);
    Eigen::Matrix3d Dr_inv  = Earth::DRi(pvacur_.pos);
    pvacur_.pos -= Dr_inv * delta_r;

    // 速度误差反馈
    // velocity error feedback
    vectemp = dx_.block(V_ID, 0, 3, 1);
    pvacur_.vel -= vectemp;

    // 姿态误差反馈
    // attitude error feedback
    vectemp                = dx_.block(PHI_ID, 0, 3, 1);
    Eigen::Quaterniond qpn = Rotation::rotvec2quaternion(vectemp);
    pvacur_.att.qbn        = qpn * pvacur_.att.qbn;
    pvacur_.att.cbn        = Rotation::quaternion2matrix(pvacur_.att.qbn);
    pvacur_.att.euler      = Rotation::matrix2euler(pvacur_.att.cbn);

    // IMU零偏误差反馈
    // IMU bias error feedback
    vectemp = dx_.block(BG_ID, 0, 3, 1);
    imuerror_.gyrbias += vectemp;
    vectemp = dx_.block(BA_ID, 0, 3, 1);
    imuerror_.accbias += vectemp;

    // IMU比例因子误差反馈
    // IMU sacle error feedback
    vectemp = dx_.block(SG_ID, 0, 3, 1);
    imuerror_.gyrscale += vectemp;
    vectemp = dx_.block(SA_ID, 0, 3, 1);
    imuerror_.accscale += vectemp;

    // 轮速计比例因子误差反馈
    // wheel-odometer scale factor error feedback
    wheelodomscale_ += dx_(WHEELODOMS_ID, 0);

    // GNSS天线杆臂误差反馈。口径和位置/速度/姿态一致("估计-真值")，所以用"-="，
    // 不是像零偏/比例因子那样的"+="(见gnssUpdate里H_lever的推导)
    // GNSS antenna leverarm error feedback. Same "estimate - truth" convention as
    // position/velocity/attitude, hence '-=' rather than the '+=' used for the bias/scale states
    // (see the H_lever derivation in gnssUpdate)
    vectemp = dx_.block(LEVER_ID, 0, 3, 1);
    antlever_ -= vectemp;

    // 误差状态反馈到系统状态后,将误差状态清零
    // set 'dx' to zero after feedback error state to system state
    dx_.setZero();
}

NavState GIEngine::getNavState() {

    NavState state;

    state.pos      = pvacur_.pos;
    state.vel      = pvacur_.vel;
    state.euler    = pvacur_.att.euler;
    state.imuerror = imuerror_;

    return state;
}
