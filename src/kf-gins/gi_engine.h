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

#ifndef GI_ENGINE_H
#define GI_ENGINE_H

#include <Eigen/Dense>
#include <deque>
#include <vector>

#include "common/types.h"

#include "kf_gins_types.h"

class GIEngine {

public:
    explicit GIEngine(GINSOptions &options);

    ~GIEngine() = default;

    /**
     * @brief 添加新的IMU数据，(不)补偿IMU误差
     *        add new imudata, do (not) compensate imu error
     * @param [in] imu        新的IMU原始数据
     *                        new raw imudata
     * @param [in] compensate 是否补偿IMU误差
     *                        if compensate imu error to new imudata
     * */
    void addImuData(const IMU &imu, bool compensate = false) {

        imupre_ = imucur_;
        imucur_ = imu;

        if (compensate) {
            imuCompensate(imucur_);
        }
    }

    /**
     * @brief 添加新的GNSS数据
     *        add new gnssdata
     * @param [in] gnss 新的GNSS数据
     *                  new gnssdata
     * */
    void addGnssData(const GNSS &gnss) {

        gnssdata_ = gnss;
        // 暂不进行数据有效性检查，GNSS数据默认有效
        // do not check the validity of gnssdata, the gnssdata is valid by default
        gnssdata_.isvalid = true;
    }

    /**
     * @brief 处理新的IMU数据
     *        process new imudata
     * */
    void newImuProcess();

    /**
     * @brief 内插增量形式的IMU数据到指定时刻
     *        interpolate incremental imudata to given timestamp
     * @param [in]     imu1      前一时刻IMU数据
     *                           the previous imudata
     * @param [in,out] imu2      当前时刻IMU数据
     *                           the current imudata
     * @param [in]     timestamp 给定内插到的时刻
     *                           given interpolate timestamp
     * @param [in,out] midimu    输出内插时刻的IMU数据
     *                           output imudata at given timestamp
     * */
    static void imuInterpolate(const IMU &imu1, IMU &imu2, const double timestamp, IMU &midimu) {

        if (imu1.time > timestamp || imu2.time < timestamp) {
            return;
        }

        double lamda = (timestamp - imu1.time) / (imu2.time - imu1.time);

        midimu.time   = timestamp;
        midimu.dtheta = imu2.dtheta * lamda;
        midimu.dvel   = imu2.dvel * lamda;
        midimu.dt     = timestamp - imu1.time;

        imu2.dtheta = imu2.dtheta - midimu.dtheta;
        imu2.dvel   = imu2.dvel - midimu.dvel;
        imu2.dt     = imu2.dt - midimu.dt;

        // 轮速里程增量同样要按lamda拆分，否则GNSS更新把这一历元切成两段传播之后，
        // 后半段的wheelodomvel还是切分前的整段里程，配上被切短的dt会把速度算大
        // split the wheel-odometer distance increment by the same lamda, otherwise once a GNSS
        // update splits this epoch into two mechanization steps, the second half would still carry
        // the un-split full-epoch distance paired with a shortened dt, inflating the recovered speed
        midimu.wheelodomvel   = imu2.wheelodomvel * lamda;
        midimu.wheelodomvalid = imu2.wheelodomvalid;
        imu2.wheelodomvel     = imu2.wheelodomvel - midimu.wheelodomvel;
    }

    /**
     * @brief 获取当前时间
     *        get current time
     * */
    double timestamp() const {
        return timestamp_;
    }

    /**
     * @brief 获取当前IMU状态
     *        get current navigation state
     * */
    NavState getNavState();

    /**
     * @brief 获取当前状态协方差
     *        get current state covariance
     * */
    Eigen::MatrixXd getCovariance() {
        return Cov_;
    }

    /**
     * @brief IMU数据出现空洞后重启滤波
     *        restart the filter after an IMU data gap
     *
     *        空洞期间没有IMU增量可用，无法做机械编排，硬撑过去会让状态落后
     *        (落后量 = 车速 x 空洞时长)，随后被GNSS猛拽回来，产生米级位置尖峰和
     *        十几 m/s 的速度、几度的姿态跳变。这里直接把滤波器重启:
     *          - 位置用空洞结束时刻的GNSS位置重置
     *          - 速度、姿态沿用空洞前的估计(没有别的信息来源)
     *          - 协方差回到配置的初始不确定度
     *          - IMU零偏/比例因子估计保留(慢变量，空洞前学到的仍然有效)
     *
     * @param [in] blh       重启时刻的位置, 纬度[rad] 经度[rad] 椭球高[m]
     *                       position at restart, latitude[rad] longitude[rad] height[m]
     * @param [in] blh_std   位置标准差, 北东地 [m]
     *                       position std, north-east-down [m]
     * @param [in] timestamp 重启时刻
     *                       restart timestamp
     * */
    void restartAfterImuGap(const Eigen::Vector3d &blh, const Eigen::Vector3d &blh_std, double timestamp);

    /**
     * @brief 当前历元是否判定为静止
     *        whether the current epoch is detected as static
     * */
    bool isStatic() const {
        return isstatic_;
    }

    /**
     * @brief 当前估计的轮速计比例因子误差 [-] (0.05 表示轮速计比真实速度快5%)，
     *        仅供日志/调试查看；wheelodom未开启时恒为0
     *        current estimated wheel-odometer scale factor error [-] (0.05 means the odometer
     *        reads 5% faster than the truth), for logging/debugging only; stays 0 when wheelodom is off
     * */
    double getWheelOdomScale() const {
        return wheelodomscale_;
    }

    /**
     * @brief 当前估计的GNSS天线杆臂，IMU坐标系(前右下) [m]，仅供日志/调试查看;
     *        antlever_est未开启时恒为配置里的antlever初值
     *        current estimated GNSS antenna leverarm, IMU frame (forward-right-down) [m], for
     *        logging/debugging only; stays at the configured antlever value while antlever_est is off
     * */
    Eigen::Vector3d getAntennaLeverArm() const {
        return antlever_;
    }

private:
    /**
     * @brief 初始化系统状态和协方差
     *        initialize state and state covariance
     * @param [in] initstate     初始状态
     *                           initial state
     * @param [in] initstate_std 初始状态标准差
     *                           initial state std
     * */
    void initialize(const NavState &initstate, const NavState &initstate_std);

    /**
     * @brief 当前IMU误差补偿到IMU数据中
     *        componsate imu error to the imudata
     * @param [in,out] imu 需要补偿的IMU数据
     *                     imudata to be compensated
     * */
    void imuCompensate(IMU &imu);

    /**
     * @brief 判断是否需要更新,以及更新哪一时刻系统状态
     *        determine if we should do upate and which navstate to update
     * @param [in] imutime1   上一IMU状态时间
     *                        the last state time
     * @param [in] imutime2   当前IMU状态时间
     *                        the current state time
     * @param [in] updatetime 状态更新的时间
     *                        time to update state
     * @return 0: 不需要更新
     *            donot need update
     *         1: 需要更新上一IMU状态
     *            update the last navstate
     *         2: 需要更新当前IMU状态
     *            update the current navstate
     *         3: 需要将IMU进行内插到状态更新时间
     *            need interpolate imudata to updatetime
     * */
    int isToUpdate(double imutime1, double imutime2, double updatetime) const;

    /**
     * @brief 进行INS状态更新(IMU机械编排算法), 并计算IMU状态转移矩阵和噪声阵
     *        do INS state update(INS mechanization), and compute state transition matrix and noise matrix
     * @param [in,out] imupre 前一时刻IMU数据
     *                        imudata at the previous epoch
     * @param [in,out] imucur 当前时刻IMU数据
     *                        imudata at the current epoch
     * */
    void insPropagation(IMU &imupre, IMU &imucur);

    /**
     * @brief 使用GNSS位置观测更新系统状态
     *        update state using gnss position
     * @param [in,out] gnssdata
     * */
    void gnssUpdate(GNSS &gnssdata);

    /**
     * @brief 用当前历元IMU更新静止检测滑窗，并判断是否静止
     *        push the current imudata into the detection window and tell if the carrier is static
     *
     *        三个条件同时满足才判静止:
     *          - 窗内平均角速度的模足够小 (车静止时只剩陀螺零偏，约0.005 deg/s)
     *          - 窗内比力模的标准差足够小 (发动机/路面振动一停就掉一个量级)
     *          - 当前速度估计足够小 (匀速直线行驶时前两个条件也成立，必须靠速度排除)
     *
     *        all three conditions must hold: small mean angular rate, small std of the specific
     *        force magnitude, and small velocity (the last one rejects constant-speed driving,
     *        where the first two hold as well)
     *
     * @return 是否静止 / true if static
     * */
    bool detectStatic();

    /**
     * @brief 非完整性约束(NHC)更新: 车体系横向和垂向速度为零
     *        non-holonomic constraint update: zero lateral and vertical velocity in the vehicle frame
     *
     *        观测量是把当前速度估计旋到车体系后的横向/垂向分量。这两个分量同时依赖速度误差
     *        和失准角，所以 H 在 V 和 PHI 两块都有值 —— 这正是它能约束航向的原因:
     *        航向错了，速度方向就不指向车头，横向分量就不为零。
     * */
    void nhcUpdate();

    /**
     * @brief 轮速计(里程计)前向速度更新
     *        wheel-odometer forward-velocity update
     *
     *        观测量是把当前速度估计旋到车体系后的前向分量(考虑安装偏角mount_yaw)，和轮速计
     *        测到的前向速度(经在线估计的比例因子补偿后)作差。这正是NHC故意不管的那个轴，
     *        两者结合起来车体系三个方向的速度就都被约束住了。
     *
     *        the measurement is the forward component of the velocity estimate rotated into the
     *        vehicle frame (accounting for the mount_yaw misalignment), compared against the
     *        odometer's forward speed after online scale-factor compensation. This is exactly the
     *        axis NHC leaves alone; combined with NHC all three body-frame velocity components end
     *        up constrained.
     * */
    void wheelodomUpdate();

    /**
     * @brief 静止约束更新: ZUPT(零速) + ZARU(零角速率) + ZIHR(零积分航向)
     *        static constraint update: ZUPT + ZARU + ZIHR
     *
     *        ZUPT: 静止时载体速度为零，直接观测速度误差，顺带把水平失准角和加计零偏
     *              从"倾角-零偏"的耦合里分开
     *        ZARU: 静止时陀螺输出只应包含地球自转在载体系的投影，残差即陀螺零偏，
     *              这是静止段能直接观测陀螺零偏的唯一途径
     *        ZIHR: 静止期间航向不应变化，用进入静止时锁存的航向作为参考，
     *              直接把航向误差的增长按住
     * */
    void staticUpdate();

    /**
     * @brief Kalman 预测,
     *        Kalman Filter Predict process
     * @param [in,out] Phi 状态转移矩阵
     *                     state transition matrix
     * @param [in,out] Qd  传播噪声矩阵
     *                     propagation noise matrix
     * */
    void EKFPredict(Eigen::MatrixXd &Phi, Eigen::MatrixXd &Qd);

    /**
     * @brief Kalman 更新
     *        Kalman Filter Update process
     * @param [in] dz 观测新息
     *                measurement innovation
     * @param [in] H  观测矩阵
     *                measurement matrix
     * @param [in] R  观测噪声阵
     *                measurement noise matrix
     * */
    void EKFUpdate(Eigen::MatrixXd &dz, Eigen::MatrixXd &H, Eigen::MatrixXd &R);

    /**
     * @brief 反馈误差状态到当前状态
     *        feedback error state to the current state
     * */
    void stateFeedback();

    /**
     * @brief 检查协方差对角线元素是否都为正
     *        Check if covariance diagonal elements are all positive
     * */
    void checkCov() {

        for (int i = 0; i < RANK; i++) {
            if (Cov_(i, i) < 0) {
                std::cout << "Covariance is negative at " << std::setprecision(10) << timestamp_ << " !" << std::endl;
                std::exit(EXIT_FAILURE);
            }
        }
    }

private:
    GINSOptions options_;

    double timestamp_;

    // 更新时间对齐误差，IMU状态和观测信息误差小于它则认为两者对齐
    // updata time align error
    const double TIME_ALIGN_ERR = 0.001;

    // IMU和GNSS原始数据
    // raw imudata and gnssdata
    IMU imupre_;
    IMU imucur_;
    GNSS gnssdata_;

    // IMU状态（位置、速度、姿态和IMU误差）
    // imu state (position, velocity, attitude and imu error)
    PVA pvacur_;
    PVA pvapre_;
    ImuError imuerror_;

    // Kalman滤波相关
    // ekf variables
    Eigen::MatrixXd Cov_;
    Eigen::MatrixXd Qc_;
    Eigen::MatrixXd dx_;

    // 静止检测与静止约束相关
    // static detection and static constraint variables
    std::deque<IMU> staticwindow_;
    bool isstatic_ = false;
    // 最近一次GNSS位置新息的模及其时刻，作为ZUPT的准入条件
    // magnitude and time of the latest GNSS position innovation, the ZUPT admission test
    double gnssinnovation_     = 0;
    double gnssinnovationtime_ = -1e10;
    // 进入静止时锁存的航向，作为ZIHR的参考 [rad]
    // yaw latched when the static interval begins, the ZIHR reference [rad]
    double staticyaw_ = 0;
    // 静止段开始时刻，以及上一次施加ZIHR的时刻
    // start time of the static interval, and the time ZIHR was last applied
    double statictime_ = 0;
    double zihrtime_   = 0;

    // 上一次施加NHC的时刻
    // the time NHC was last applied
    double nhctime_ = 0;

    // 轮速计比例因子误差估计, 口径和IMU零偏/比例因子一致("真值-估计")；wheelodom未开启时恒为0
    // wheel-odometer scale factor error estimate, same "truth - estimate" convention as the IMU
    // bias/scale states; stays 0 while wheelodom is disabled
    double wheelodomscale_ = 0;
    // 上一次施加轮速更新的时刻
    // the time the odometer update was last applied
    double wheelodomtime_ = 0;

    // 当前估计的GNSS天线杆臂, IMU坐标系(前右下) [m], 口径和位置/速度/姿态一致("估计-真值",
    // 见gnssUpdate的H_phi/H_lever推导和stateFeedback里的"-="反馈)。antlever_est未开启时
    // 恒等于options_.antlever, 对应的协方差和过程噪声也钉死为0, 不引入额外自由度
    // current estimated GNSS antenna leverarm, IMU frame (forward-right-down) [m], same
    // "estimate - truth" convention as position/velocity/attitude (see the H_phi/H_lever
    // derivation in gnssUpdate and the '-=' feedback in stateFeedback). Stays equal to
    // options_.antlever while antlever_est is disabled, with its covariance and process noise
    // pinned to 0, introducing no extra degree of freedom
    Eigen::Vector3d antlever_ = Eigen::Vector3d::Zero();

    const int RANK      = 25;
    const int NOISERANK = 19;

    // 状态ID和噪声ID
    // state ID and noise ID
    enum StateID {
        P_ID          = 0,
        V_ID          = 3,
        PHI_ID        = 6,
        BG_ID         = 9,
        BA_ID         = 12,
        SG_ID         = 15,
        SA_ID         = 18,
        LEVER_ID      = 21,
        WHEELODOMS_ID = 24
    };
    enum NoiseID {
        VRW_ID    = 0,
        ARW_ID    = 3,
        BGSTD_ID  = 6,
        BASTD_ID  = 9,
        SGSTD_ID  = 12,
        SASTD_ID  = 15,
        WHEELODOMSSTD_ID = 18
    };
};

#endif // GI_ENGINE_H
