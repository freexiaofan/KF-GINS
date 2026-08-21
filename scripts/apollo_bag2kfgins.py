#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把 ROS1 bag 里的数据转成 KF-GINS 的输入。三个角色可以分别指定话题:

    --imu-topic     惯导观测      默认 /livox/imu                  (sensor_msgs/Imu)
    --gnss-topic    位置观测      默认 /ublox_driver/receiver_lla   (sensor_msgs/NavSatFix)
    --truth-topic   参考轨迹      默认 /dji_osdk_ros/rtk_position   (sensor_msgs/NavSatFix)

这样组合的意义: 观测用 ublox 单机解(实测水平 RMS 7.0 m)，真值用 DJI RTK(厘米级)，
两者来自**不同接收机**，真值是独立的，可以做真正的精度评估。
(之前把 DJI RTK 同时当观测和真值，位置误差恒等于 7 cm，惯导侧的任何改进都看不出来。)

辅助话题(可选，缺了会降级并提示):
    /ublox_driver/receiver_pvt      GPS 周/周内秒(时间基准)、h_acc/v_acc(观测标准差)、
                                    大地水准面差距(高程基准判定)
    /dji_osdk_ros/attitude          参考姿态，给 initatt 和 truth.nav 的姿态列
    /dji_osdk_ros/rtk_velocity      参考速度(NED)，给 initvel 和 truth.nav 的速度列
    /dji_osdk_ros/imu               参照 IMU，用来自动标定 --imu-topic 的安装旋转

天线杆臂: 用 --antenna-in-lidar 给出天线在 LiDAR 系下的位置，脚本自动换算成 KF-GINS 的
antlever。本数据集的 CAD_extrinsic.yaml 给的就是 LiDAR 系下的值:
    ublox 原始接收机天线  -0.3501  0.1631  0.0
    DJI RTK 天线         -0.1471 -0.3049  0.3448

输出到 -o 目录: IMU.txt / GNSS-RTK.txt / truth.nav / kf-gins.yaml
在 HKairport_GNSS03.bag 上验证过。载体是**无人机**，注意末尾那节。

================================================================================
六个坑，全部在这份数据上实测过。换数据时脚本会把每一项重新验一遍并打印。
================================================================================

1) 不同话题的时间戳不在同一个时间系统里
   /ublox_driver/* 的 header.stamp 比同一条消息的 bag 记录时间晚 18.3089 s
   (标准差只有 0.0032 s，是常数)，也就是 ublox 驱动打的是 **GPS 时间**，
   而 /dji_osdk_ros/* 打的是 **UTC**。18.31 s = 18 闰秒 + 0.31 s 传输延迟。
   不处理的话 ublox 位置相对 IMU 平移 18.3 s，这架飞机 5.5 m/s，
   实测"观测误差"会变成 101 m(真实值 7.0 m)。
   判据不依赖任何跨话题假设: 逐话题算 median(header.stamp - 该话题自己的bag记录时间)，
   接近 0 就是 UTC，接近闰秒就是 GPS 时间。

2) 闰秒要从数据反解再取整，不能直接用中位数偏移
   receiver_pvt 带 (week, tow)，拿记录时间减 tow 得到周起点，但消息有 0.31 s 延迟。
   反解出"隐含闰秒" 18.309 -> 取整 18，再用 week*604800 + 315964800 - leap 算周起点。
   既不硬编码闰秒(换年份自动适应)，又不带延迟偏差。

3) Livox 的加速度单位是 g，不是 m/s^2
   /livox/imu 静止时 |linear_acceleration| 约 0.994，不是 9.81。必须乘重力。
   脚本按 |f| 自动判别: 落在 0.5~2 之间就当 g 处理。

4) 标定 Livox 的安装旋转时**不能用角速度**，只能用比力
   静止时重力几乎正好在 -x(归一化 -0.99997)，所以 x 轴朝下。用已验证的 DJI IMU 做
   Wahba/SVD 标定，解出:
       [[-0.0138 +0.9998 -0.0150]
        [-0.0067 +0.0149 +0.9999]
        [+0.9999 +0.0139 +0.0065]]
   即置换 (y,z,x)(livox y=前, z=右, x=下)，残余安装角只有 [+0.37, -0.80, +0.85] deg。
   关键: 角速度看着更该用(直接含偏航信息)，实测完全不可靠 —— 两个 IMU 时间戳没严格同步
   (DJI 的 stamp 有 0.31 s 延迟、0.029 s 抖动)，而飞机在地面有 110 deg/s 的原地转向,
   0.03 s 时差就是 3.3 deg 的假旋转。仅角速度解出的偏航随平滑窗在 -28 ~ +18 deg 乱跳，
   而仅比力解在所有平滑窗下稳定到同一个值。
   偏航靠飞行中最大约 2 m/s^2 的水平比力定住: H 最小/最大奇异值 = 5e-4 不接近0，
   且人为加偏航误差时残差单调变坏(0 deg 残差 0.1596, +-9 deg 0.1898 m/s^2)，是真极小。

5) 高程基准: 两个源不一样
   /ublox_driver/receiver_lla 的 altitude 和 receiver_pvt 的 altitude 逐位相同，是**椭球高**，
   直接用。而 /dji_osdk_ros/rtk_position 的 altitude 是**海拔**
   (实测 -ublox椭球高 = +2.075 m, -ublox MSL = -0.130 m)，做真值时要加 undulation
   (实测 -2.206 m)转成椭球高，否则真值高程会整体偏 2.2 m。

6) GNSS std 要用"去掉常值偏差后的散布", 不能用对真值的总 RMS
   两头都会错, 都实测过:
     * 照接收机自报的 h_acc(中位数 0.554 m)填 -> 太乐观, 实际总误差 6.98 m;
     * 照对真值的总 RMS(6.98 m)填 -> 太保守。因为那 6.98 m 里均值就占了
       [+6.71, -1.24] m, 去偏后的散布只有 1.43 m。
   偏差不是噪声: 滤波器消不掉共模偏差(无从知道是观测偏了还是自己偏了), 但完全可以
   靠一个"有偏但精密"的观测把轨迹形状跟准。填 7 m 的后果是滤波不敢往观测上靠、
   自己在 1.5 m 不确定度里飘 —— 实测滤波与观测偏离 0.442 m, 而观测自身高频抖动只有 0.08 m。
   改用去偏散布后偏离降到 0.076 m(-83%), 速度精度同时从 0.294 改善到 0.214 m/s。
   所以 --gnss-std-mode measured 用的是去偏散布; 总 RMS 只打印出来供参考。
   不想让真值参与定标就用 --gnss-std-mode hacc 或 --gnss-std 固定值。

================================================================================
无人机数据: 别照搬车载的开关
================================================================================
* nhc(非完整性约束) 必须关。前提是"车轮不侧滑"，多旋翼可以任意横向平移。
* static_log 默认关。这份数据 40% 时间水平速度 <0.3 m/s，但那是悬停不是静止，
  螺旋桨振动让"比力标准差小"这个判据不成立。
* 量地面零偏时"速度小"不等于静止: 实测飞机在地面原地转过向(速度模 <0.1 m/s，
  偏航角速率 110 deg/s)，会把陀螺 z 零偏估成 2869 deg/h(真值约 220)。
  必须再加一个和陀螺无关的旋转判据(用参考姿态算的角速率)。
* 地面静止段测出的零偏**不能**直接当 initgyrbias 用: 实测喂进去航向反而变差
  (RMS 5.24 -> 6.51 deg)，螺旋桨一转、机体升温零偏就变了。那个数只能用来判断
  initbgstd 的量级够不够。
"""

import argparse
import math
import os
import sys

import numpy as np

D2R = math.pi / 180.0
R2D = 180.0 / math.pi
SECONDS_PER_WEEK = 604800.0
GPS_UNIX_OFFSET = 315964800.0
STANDARD_G = 9.80665

IMU_TOPIC = "/livox/imu"
GNSS_TOPIC = "/ublox_driver/receiver_lla"
TRUTH_TOPIC = "/dji_osdk_ros/rtk_position"
PVT_TOPIC = "/ublox_driver/receiver_pvt"
ATT_TOPIC = "/dji_osdk_ros/attitude"
VEL_TOPIC = "/dji_osdk_ros/rtk_velocity"
REF_IMU_TOPIC = "/dji_osdk_ros/imu"


def _perm(spec):
    """带符号轴置换 -> 3x3 旋转(原始轴 -> 前右下)。"""
    m = np.zeros((3, 3))
    for row, (axis, sign) in enumerate(spec):
        m[row, axis] = sign
    return m


ROTATION_PRESETS = {
    "flu": _perm([(0, +1), (1, -1), (2, -1)]),   # 前左上, /dji_osdk_ros/imu 实测
    "rfu": _perm([(1, +1), (0, +1), (2, -1)]),   # 右前上
    "frd": _perm([(0, +1), (1, +1), (2, +1)]),   # 已经是前右下
    "yzx": _perm([(1, +1), (2, +1), (0, +1)]),   # y=前 z=右 x=下, Livox 的标称置换
}

P_NED_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
P_FLU_FRD = np.diag([1.0, -1.0, -1.0])


# ---------------------------------------------------------------- 姿态工具
def quat2matrix(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix2euler(dcm):
    """C_b^n -> (roll, pitch, yaw) [rad]。和 KF-GINS 的 Rotation::matrix2euler 逐行一致，
    否则 initatt / truth.nav 的姿态列会和滤波输出对不上。"""
    pitch = math.atan(-dcm[2, 0] / math.sqrt(dcm[2, 1] ** 2 + dcm[2, 2] ** 2))
    if dcm[2, 0] <= -0.999:
        roll, yaw = 0.0, math.atan2(dcm[1, 2] - dcm[0, 1], dcm[0, 2] + dcm[1, 1])
    elif dcm[2, 0] >= 0.999:
        roll, yaw = 0.0, math.pi + math.atan2(dcm[1, 2] + dcm[0, 1], dcm[0, 2] - dcm[1, 1])
    else:
        roll, yaw = math.atan2(dcm[2, 1], dcm[2, 2]), math.atan2(dcm[1, 0], dcm[0, 0])
    return np.array([roll, pitch, yaw % (2 * math.pi)])


def dji_att_cbn(quat_xyzw):
    """DJI 的 ENU<-FLU 四元数 -> C_ned_frd。"""
    return P_NED_ENU @ quat2matrix(quat_xyzw) @ P_FLU_FRD


def movmean(x, n):
    n = max(int(n), 1)
    x = np.asarray(x, dtype=np.float64)
    if n <= 1:
        return x
    k = np.ones(n) / n
    if x.ndim == 1:
        return np.convolve(x, k, mode="same")
    return np.column_stack([np.convolve(x[:, i], k, mode="same") for i in range(x.shape[1])])


def rate_of(sow):
    if len(sow) < 2 or sow[-1] <= sow[0]:
        return 1.0
    return len(sow) / (sow[-1] - sow[0])


# ---------------------------------------------------------------- 读 bag
def read_bag(path, topics):
    """一次遍历读出所有用到的话题。每条都同时记 header.stamp 和 bag 记录时间 ——
    后者是判断该话题时间戳属于哪个时间系统的唯一依据(见文件头第 1 条)。"""
    try:
        import rosbag
    except ImportError:
        sys.exit("需要 ROS1 的 rosbag 模块，先 source /opt/ros/<distro>/setup.bash")
    if not os.path.isfile(path):
        sys.exit("bag 文件不存在: %s" % path)

    bag = rosbag.Bag(path, "r")
    avail = bag.get_type_and_topic_info().topics
    for role in ("imu", "gnss"):
        if topics[role] not in avail:
            sys.exit("bag 里缺少必需话题 %s (%s)，实际有:\n  %s"
                     % (topics[role], role, "\n  ".join(sorted(avail))))

    print("读 bag: %s" % path)
    for role, tp in topics.items():
        n = avail[tp].message_count if tp in avail else 0
        print("  %-8s %-32s %6d 条%s" % (role, tp, n, "" if tp in avail else "   <-- 缺失"))

    role_of = {}
    for role, tp in topics.items():
        if tp in avail:
            role_of.setdefault(tp, []).append(role)

    out = {role: [] for role in topics}
    for topic, msg, rec in bag.read_messages(topics=list(role_of)):
        st = msg.header.stamp.to_sec() if hasattr(msg, "header") else rec.to_sec()
        for role in role_of[topic]:
            if role in ("imu", "refimu"):
                w, a = msg.angular_velocity, msg.linear_acceleration
                out[role].append([st, rec.to_sec(), w.x, w.y, w.z, a.x, a.y, a.z])
            elif role in ("gnss", "truth"):
                out[role].append([st, rec.to_sec(), msg.latitude, msg.longitude, msg.altitude,
                                  float(msg.status.status)])
            elif role == "att":
                q = msg.quaternion
                out[role].append([st, rec.to_sec(), q.x, q.y, q.z, q.w])
            elif role == "vel":
                out[role].append([st, rec.to_sec(), msg.vector.x, msg.vector.y, msg.vector.z])
            elif role == "pvt":
                out[role].append([st, rec.to_sec(), msg.time.week, msg.time.tow,
                                  msg.altitude, msg.height_msl, msg.h_acc, msg.v_acc])
    bag.close()

    for role in out:
        out[role] = np.asarray(out[role], dtype=np.float64) if out[role] else np.zeros((0, 8))
        if len(out[role]) > 1:
            out[role] = out[role][np.argsort(out[role][:, 0])]
    if len(out["imu"]) < 100:
        sys.exit("IMU 数据太少(%d 条)" % len(out["imu"]))
    if len(out["gnss"]) < 2:
        sys.exit("GNSS 数据太少(%d 条)" % len(out["gnss"]))
    return out


# ---------------------------------------------------------------- 时间
def resolve_leap_and_week(data, leap_fallback):
    """从 receiver_pvt 的 (week, tow) 反解闰秒并取整。见文件头第 2 条。"""
    pvt = data["pvt"]
    if len(pvt) >= 10:
        week = int(np.median(pvt[:, 2]))
        implied = week * SECONDS_PER_WEEK + GPS_UNIX_OFFSET - float(np.median(pvt[:, 1] - pvt[:, 3]))
        leap = int(round(implied))
        print("\nGPS 时间基准:")
        print("  week = %d, tow %.1f ~ %.1f s (来自 %s)" % (week, pvt[0, 3], pvt[-1, 3], PVT_TOPIC))
        print("  隐含闰秒 %.3f -> 取整 %d s (差 %.3f s 是消息延迟，直接用中位数会把IMU相对GNSS平移这么多)"
              % (implied, leap, implied - leap))
        if abs(implied - leap) > 0.6:
            print("  [警告] 延迟 %.3f s 偏大，时间基准可能不可靠" % abs(implied - leap))
    else:
        leap = int(round(leap_fallback))
        week = int(math.floor((float(data["gnss"][0, 1]) - GPS_UNIX_OFFSET + leap) / SECONDS_PER_WEEK))
        print("\nGPS 时间基准 (没有 %s，按 --leap-seconds %d 推算): week = %d" % (PVT_TOPIC, leap, week))

    week_start_utc = week * SECONDS_PER_WEEK + GPS_UNIX_OFFSET - leap
    print("  周起点(UTC) unix = %.1f" % week_start_utc)
    return leap, week, week_start_utc


def topic_sow(arr, role, leap, week_start_utc):
    """把某话题的 header.stamp 转成 GPS 周内秒，先判它用的是哪个时间系统。

    判据: median(header.stamp - 该话题自己的 bag 记录时间)。接近 0 -> UTC；
    接近闰秒 -> GPS 时间(要减掉闰秒)。只用同一话题内部的信息，不依赖跨话题假设。
    """
    if len(arr) == 0:
        return np.zeros(0)
    diff = arr[:, 0] - arr[:, 1]
    d, spread = float(np.median(diff)), float(np.std(diff))
    if abs(d) < 1.0:
        kind, shift = "UTC", 0.0
    elif abs(d - leap) < 1.0:
        kind, shift = "GPS时间", float(leap)
    else:
        kind, shift = "无法判定(按UTC处理)", 0.0
    print("  %-8s stamp-rectime = %+8.4f s (离散度 %.4f) -> %s%s"
          % (role, d, spread, kind, "" if shift == 0 else "，已减去 %d s 闰秒" % leap))
    if kind.startswith("无法判定"):
        print("           [警告] 偏移既不接近0也不接近闰秒，时间对齐可能有问题")
    sow = arr[:, 0] - shift - week_start_utc
    sow = np.where(sow < 0, sow + SECONDS_PER_WEEK, sow)
    return np.where(sow >= SECONDS_PER_WEEK, sow - SECONDS_PER_WEEK, sow)


# ---------------------------------------------------------------- IMU 单位与安装旋转
def resolve_imu_scale(imu, override):
    """判断加速度单位。Livox 驱动给的是 g，DJI 给的是 m/s^2。见文件头第 3 条。"""
    fmag = float(np.median(np.linalg.norm(imu[:, 5:8], axis=1)))
    if override is not None:
        print("\nIMU 加速度单位: 按 --imu-scale %.5f 处理 (原始 |f| 中位数 %.4f)" % (override, fmag))
        return override
    if 0.5 < fmag < 2.0:
        print("\nIMU 加速度单位: |f| 中位数 %.4f -> 判为 g，乘 %.5f 转成 m/s^2" % (fmag, STANDARD_G))
        return STANDARD_G
    print("\nIMU 加速度单位: |f| 中位数 %.4f -> 判为 m/s^2，不缩放" % fmag)
    return 1.0


def estimate_rotation(imu_sow, imu, scale, data, ref_sow, ref_rotation):
    """用参照 IMU 标定待转换 IMU 的安装旋转(Wahba 问题, SVD 求解)。见文件头第 4 条。

    **只用比力，不用角速度**。角速度看着更该用(含偏航信息)，实测却完全不可靠:
    两个 IMU 的时间戳没严格同步(DJI 的 stamp 有 0.31 s 延迟、0.029 s 抖动)，
    而这架飞机在地面有 110 deg/s 的原地转向 —— 0.03 s 时差就等于 3.3 deg 的假旋转。
    仅角速度解出的偏航随平滑窗在 -28 ~ +18 deg 之间乱跳；仅比力解在所有平滑窗下都稳定在
    同一个值(残余角 [+0.37, -0.80, +0.86] deg)。
    偏航靠飞行中最大约 2 m/s^2 的水平比力定住: H 的最小奇异值/最大 = 5e-4 不接近 0，
    且人为在下轴加偏航误差时残差单调变坏(0 deg 时 0.1596，+-9 deg 时 0.1898 m/s^2)，
    说明是真极小而不是欠定。
    返回 3x3 旋转(原始轴 -> 前右下)。
    """
    ref = data["refimu"]
    if len(ref) < 1000:
        return None

    nref = max(int(rate_of(ref_sow) / 2), 3)
    nsrc = max(int(rate_of(imu_sow) / 2), 3)
    ref_a = movmean(ref[:, 5:8] @ ref_rotation.T, nref)
    src_a = movmean(imu[:, 5:8] * scale, nsrc)

    A = np.column_stack([np.interp(imu_sow, ref_sow, ref_a[:, k]) for k in range(3)])
    sel = np.arange(0, len(imu_sow), 5)

    H = A[sel].T @ src_a[sel]
    U, S, Vt = np.linalg.svd(H)
    R = U @ np.diag([1.0, 1.0, float(np.linalg.det(U @ Vt))]) @ Vt

    res = A[sel] - src_a[sel] @ R.T
    print("\n安装旋转自动标定 (仅用比力, %d 个样本):" % len(sel))
    print("  H 的奇异值比 %s -> 最小/最大 = %.1e，%s"
          % (np.round(S / S[0], 4), S[-1] / S[0],
             "三个自由度都定住了" if S[-1] / S[0] > 1e-5 else "偏航欠定，结果不可信"))
    print("  R (原始轴 -> 前右下) =")
    for row in R:
        print("      [%+.4f %+.4f %+.4f]" % tuple(row))
    print("  拟合残差 RMS = %.4f m/s^2 (比力量级 %.2f)"
          % (math.sqrt(float(np.mean(res ** 2))), float(np.mean(np.linalg.norm(A, axis=1)))))

    # 分解成 最接近的置换 + 残余小角，好判断是不是"干净的置换"
    perm = np.zeros((3, 3))
    for i in range(3):
        j = int(np.argmax(np.abs(R[i])))
        perm[i, j] = math.copysign(1.0, R[i, j])
    resid = R @ perm.T
    ang = np.array([math.atan2(resid[2, 1], resid[2, 2]),
                    -math.asin(max(-1.0, min(1.0, resid[2, 0]))),
                    math.atan2(resid[1, 0], resid[0, 0])]) * R2D
    names = ("前", "右", "下")
    print("  最接近的置换: " + ", ".join(
        "%s=%s%s" % (names[i], "+" if perm[i].sum() > 0 else "-", "xyz"[int(np.argmax(np.abs(perm[i])))])
        for i in range(3)))
    print("  置换之外的残余安装角 (绕前/右/下) = [%+.2f, %+.2f, %+.2f] deg" % tuple(ang))
    if float(np.max(np.abs(ang))) > 2.0:
        print("  -> 残余角超过 2 deg，不是干净的置换。必须用整个 R，"
              "只用置换会留下同量级的姿态系统误差")
    return R


# ---------------------------------------------------------------- 天线杆臂
def antenna_lever(ant_in_lidar, lidar_in_imu, rotation):
    """把"天线在 LiDAR 系下的位置"换算成 KF-GINS 要的 antlever(天线在 IMU 前右下系下的位置)。

    两步:
      1) LiDAR 系 -> Livox 内置 IMU 系。Livox Avia 内置 IMU 的轴向和 LiDAR 系平行(旋转为单位阵),
         只差一个平移，所以 p_imu = p_lidar + (LiDAR原点在IMU系下的位置)。
         默认值 [0.04165, 0.02326, -0.0284] 是 Avia 常用的那组(FAST-LIO 的 avia.yaml)，
         量级只有 4 cm；要精确值请查 Avia 用户手册后用 --lidar-to-imu 覆盖。
      2) 再用标定出的安装旋转转到前右下体系: antlever = R * p_imu。

    KF-GINS 里 antenna_pos = pos + Dr_inv * Cbn * antlever，所以 antlever 正是
    "天线相位中心在 IMU 前右下体系下的位置"，和这里算的一致。
    """
    p_imu = np.asarray(ant_in_lidar, float) + np.asarray(lidar_in_imu, float)
    lever = rotation @ p_imu
    print("\n天线杆臂推导:")
    print("  天线在 LiDAR 系      = [%+.4f, %+.4f, %+.4f] m" % tuple(ant_in_lidar))
    print("  LiDAR原点在内置IMU系 = [%+.4f, %+.4f, %+.4f] m (Avia, --lidar-to-imu 可改)" % tuple(lidar_in_imu))
    print("  天线在内置IMU系      = [%+.4f, %+.4f, %+.4f] m" % tuple(p_imu))
    print("  -> antlever (前右下) = [%+.4f, %+.4f, %+.4f] m" % tuple(lever))
    print("     即天线在 IMU %s %.3f m, %s %.3f m, %s %.3f m"
          % ("前方" if lever[0] > 0 else "后方", abs(lever[0]),
             "右侧" if lever[1] > 0 else "左侧", abs(lever[1]),
             "下方" if lever[2] > 0 else "上方", abs(lever[2])))
    return lever


# ---------------------------------------------------------------- 高程基准
def resolve_datum(name, arr, sow, data, pvt_sow, override):
    """判断某个 NavSatFix 的 altitude 是椭球高还是海拔。见文件头第 5 条。"""
    if override is not None:
        print("  %-6s 按命令行给的 undulation %+.3f m 处理" % (name, override))
        return override
    pvt = data["pvt"]
    if len(pvt) < 10:
        print("  %-6s 没有 %s，无法判定，按椭球高原样使用" % (name, PVT_TOPIC))
        return 0.0
    und = float(np.median(pvt[:, 4] - pvt[:, 5]))
    alt = np.interp(pvt_sow, sow, arr[:, 4])
    d_e, d_m = float(np.mean(alt - pvt[:, 4])), float(np.mean(alt - pvt[:, 5]))
    if abs(d_m) < abs(d_e):
        print("  %-6s -椭球高=%+.3f  -MSL=%+.3f  -> 是海拔，加 undulation %+.3f m 转椭球高"
              % (name, d_e, d_m, und))
        return und
    print("  %-6s -椭球高=%+.3f  -MSL=%+.3f  -> 已经是椭球高" % (name, d_e, d_m))
    return 0.0


# ---------------------------------------------------------------- 输出
def build_imu(imu_sow, imu, rotation, scale, args):
    """速率 -> 增量。梯形积分，dt 用相邻时间戳的实际差值。"""
    gyr = imu[:, 2:5] @ rotation.T
    acc = (imu[:, 5:8] * scale) @ rotation.T
    dt = np.diff(imu_sow)
    ok = (dt > 0) & (dt < args.max_imu_gap)
    if (~ok).sum():
        print("  丢弃 %d 个异常采样间隔 (dt<=0 或 >%.3f s)" % (int((~ok).sum()), args.max_imu_gap))
    out = np.column_stack([imu_sow[1:], 0.5 * (gyr[1:] + gyr[:-1]) * dt[:, None],
                           0.5 * (acc[1:] + acc[:-1]) * dt[:, None]])[ok]
    dt = dt[ok]
    rate = 1.0 / float(np.median(dt))
    print("  IMU: %d 帧, %.1f Hz, %.3f ~ %.3f s (%.1f s), dt 中位数 %.6f 范围 %.6f~%.6f"
          % (len(out), rate, out[0, 0], out[-1, 0], out[-1, 0] - out[0, 0],
             np.median(dt), dt.min(), dt.max()))
    return out, dt, rate


def measure_gnss_error(gnss_sow, gnss, gund, truth_sow, truth, tund):
    """拿真值话题量 GNSS 观测的误差，同时给出"总误差"和"去掉常值偏差后的散布"。

    这个区分很要紧, 是踩过坑的: ublox 单机解对真值的总水平 RMS 是 6.98 m, 但其中
    均值(常值偏差)就有 [+6.71, -1.24] m, 去偏后的散布只有 1.43 m。
    **偏差不是噪声**: 滤波器消不掉共模偏差(它无从知道是观测偏了还是自己偏了),
    但完全可以靠一个"有偏但精密"的观测把轨迹形状跟得很准。
    如果照总 RMS 去填 std(7 m), 滤波器就不敢往观测上靠、自己在 1.5 m 不确定度里飘 ——
    实测滤波与观测偏离 0.442 m, 而观测自身高频抖动只有 0.08 m。
    改用去偏散布(1.0 m)后, 偏离降到 0.076 m(-83%), 速度精度同时从 0.294 改善到 0.214 m/s。
    所以 std 用去偏散布, 总误差只作为信息打印出来。
    """
    if len(truth) < 10:
        return None
    lat0 = math.radians(float(np.median(gnss[:, 2])))
    e2 = 0.00669437999013
    rn = 6378137.0 / math.sqrt(1 - e2 * math.sin(lat0) ** 2)
    rm = rn * (1 - e2) / (1 - e2 * math.sin(lat0) ** 2)
    m = (gnss_sow > truth_sow[0]) & (gnss_sow < truth_sow[-1])
    if m.sum() < 10:
        print("\n[警告] GNSS 与真值话题的时间范围几乎不重叠，无法评估观测精度 —— 检查时间系统判定")
        return None
    la = np.interp(gnss_sow[m], truth_sow, truth[:, 2])
    lo = np.interp(gnss_sow[m], truth_sow, truth[:, 3])
    al = np.interp(gnss_sow[m], truth_sow, truth[:, 4]) + tund
    dn = (np.deg2rad(gnss[m, 2]) - np.deg2rad(la)) * rm
    de = (np.deg2rad(gnss[m, 3]) - np.deg2rad(lo)) * rn * math.cos(lat0)
    dv = gnss[m, 4] + gund - al
    hz = np.hypot(dn, de)

    h_rms = math.sqrt(float(np.mean(hz ** 2)))
    v_rms = math.sqrt(float(np.mean(dv ** 2)))
    # 去掉常值偏差后的散布。只减全局均值, 慢漂移仍留在里面 —— 那部分滤波确实需要跟。
    h_std = math.sqrt(float(np.mean((dn - dn.mean()) ** 2 + (de - de.mean()) ** 2)))
    v_std = float(np.std(dv))

    print("\nGNSS 观测精度 (对真值话题, %d 个历元):" % int(m.sum()))
    print("  水平: 总RMS=%.3f  常值偏差=[%+.3f, %+.3f]  去偏散布=%.3f m"
          % (h_rms, dn.mean(), de.mean(), h_std))
    print("  高程: 总RMS=%.3f  常值偏差=%+.3f            去偏散布=%.3f m"
          % (v_rms, dv.mean(), v_std))
    print("  -> std 用去偏散布(%.3f/%.3f), 不用总RMS(%.3f/%.3f): 偏差不是噪声, "
          "照总RMS填会让滤波不敢信观测" % (h_std, v_std, h_rms, v_rms))
    return h_std, v_std


def build_gnss(gnss_sow, gnss, gund, data, pvt_sow, measured, args):
    n = len(gnss_sow)
    height = gnss[:, 4] + gund + args.height_offset
    pvt = data["pvt"]

    if args.gnss_std is not None:
        std_h = np.full(n, args.gnss_std)
        std_v = np.full(n, args.gnss_std)
        how = "固定 %.3f m (--gnss-std)" % args.gnss_std
    elif len(pvt) >= 10:
        std_h = np.interp(gnss_sow, pvt_sow, pvt[:, 6])
        std_v = np.interp(gnss_sow, pvt_sow, pvt[:, 7])
        how = "接收机自报 h_acc/v_acc"
        if args.gnss_std_mode == "measured" and measured is not None:
            kh = measured[0] / max(float(np.mean(std_h)), 1e-9)
            kv = measured[1] / max(float(np.mean(std_v)), 1e-9)
            std_h, std_v = std_h * kh, std_v * kv
            how = "h_acc/v_acc 按真值实测缩放 (x%.2f / x%.2f)" % (kh, kv)
    else:
        std_h = np.full(n, args.gnss_std_fallback)
        std_v = np.full(n, args.gnss_std_fallback)
        how = "缺 %s，用 --gnss-std-fallback %.3f m" % (PVT_TOPIC, args.gnss_std_fallback)

    keep = np.ones(n, dtype=bool)
    if args.gnss_decimate > 1:
        keep &= (np.arange(n) % args.gnss_decimate) == 0

    out = np.column_stack([gnss_sow, gnss[:, 2], gnss[:, 3], height, std_h, std_h, std_v])[keep]
    if len(out) < 2:
        sys.exit("GNSS 只剩 %d 个历元" % len(out))
    print("\n  GNSS: %d / %d 个历元, %.2f Hz" % (len(out), n, len(out) / (out[-1, 0] - out[0, 0])))
    print("        标准差来源: %s -> 水平 %.3f m, 垂向 %.3f m (均值)"
          % (how, float(np.mean(out[:, 4])), float(np.mean(out[:, 6]))))
    return out


def build_truth(week, truth_sow, truth, tund, data, att_sow, vel_sow, args):
    """参考轨迹。位置来自真值话题(和送进滤波的 GNSS 是不同接收机，所以是独立参考)，
    速度来自 rtk_velocity(NED)，姿态来自 attitude(已转 FRD/NED)。"""
    n = len(truth_sow)
    height = truth[:, 4] + tund + args.height_offset
    vned = (np.column_stack([np.interp(truth_sow, vel_sow, data["vel"][:, k]) for k in (2, 3, 4)])
            if len(data["vel"]) >= 2 else np.zeros((n, 3)))
    euler = np.zeros((n, 3))
    if len(data["att"]) >= 2:
        j = np.searchsorted(att_sow, truth_sow).clip(0, len(att_sow) - 1)
        for i in range(n):
            euler[i] = matrix2euler(dji_att_cbn(data["att"][j[i], 2:6])) * R2D
    return np.column_stack([np.full(n, week), truth_sow, truth[:, 2], truth[:, 3], height, vned, euler])


def measure_static_bias(imu_sow, imu, rotation, scale, data, att_sow, vel_sow, gravity):
    """在地面静止段量陀螺零偏和比力模，只为判断 initbgstd/initbastd 的量级够不够。

    两点都是实测踩出来的:
      - "速度小"不等于静止: 飞机在地面原地转过向(速度模<0.1，偏航角速率110 deg/s)，
        会把陀螺 z 零偏估成 2869 deg/h(真值约 220)。所以加一个和陀螺无关的旋转判据。
      - 结果**不要**当 initgyrbias 用: 实测喂进去航向反而变差(5.24 -> 6.51 deg)，
        螺旋桨一转、机体升温零偏就变了。
    """
    if len(data["vel"]) < 10 or len(data["att"]) < 10:
        return None
    sp = np.interp(imu_sow, vel_sow, np.linalg.norm(data["vel"][:, 2:5], axis=1))
    yaw = np.unwrap([matrix2euler(dji_att_cbn(q))[2] for q in data["att"][:, 2:6]])
    yr = np.interp(imu_sow, att_sow, np.abs(np.gradient(yaw, att_sow)) * R2D)
    sel = (sp < 0.1) & (yr < 0.5) & (imu_sow < imu_sow[0] + 120.0)
    if sel.sum() < 500:
        return None
    gyr = imu[sel, 2:5] @ rotation.T
    acc = (imu[sel, 5:8] * scale) @ rotation.T
    bias = np.rad2deg(gyr.mean(axis=0)) * 3600.0
    fmag = float(np.linalg.norm(acc.mean(axis=0)))
    print("\n地面静止段实测 (%d 个样本, 速度<0.1 m/s 且姿态角速率<0.5 deg/s):" % int(sel.sum()))
    print("  陀螺零偏 = [%.1f, %.1f, %.1f] deg/h" % tuple(bias))
    print("  比力模 %.4f vs 本地重力 %.4f -> 差 %.0f mGal (%.0f ppm)"
          % (fmag, gravity, abs(fmag - gravity) * 1e5, abs(fmag / gravity - 1) * 1e6))
    return bias, fmag


def estimate_imu_noise(imu_out, dt_nominal):
    sg = np.std(np.diff(imu_out[:, 1:4], axis=0), axis=0) / math.sqrt(2.0)
    sa = np.std(np.diff(imu_out[:, 4:7], axis=0), axis=0) / math.sqrt(2.0)
    return (sg / dt_nominal * math.sqrt(dt_nominal) * R2D * 60.0,
            sa / dt_nominal * math.sqrt(dt_nominal) * 60.0)


YAML_TEMPLATE = """# KF-GINS configuration —— 由 apollo_bag2kfgins.py 自动生成
# 数据来源: {bag}
#   惯导观测: {imu_topic}
#   位置观测: {gnss_topic}
#             (对真值实测的去偏散布 水平 {gh:.3f} m / 垂向 {gv:.3f} m, GNSS std 就按这个填)
#   参考轨迹: {truth_topic}
#             (不同接收机，独立参考)
# IMU 安装旋转和单位换算已写进 IMU.txt，所以 imuswapxy 必须保持 false
# 载体是无人机: nhc 必须关，static_log 默认关

imupath: "{imupath}"
gnsspath: "{gnsspath}"
outputpath: "{outputpath}"

imudatalen: 7
imudatarate: {imurate:.0f}

starttime: {starttime:.3f}
endtime: -1

imuswapxy: false
imumaxgap: {max_imu_gap}
gnssinterval: 0

# 初始位置 纬度 经度 椭球高 [deg, deg, m] / 速度 北东地 [m/s] / 姿态 横滚俯仰航向 [deg]
initpos: [ {pos[0]:.9f}, {pos[1]:.9f}, {pos[2]:.4f} ]
initvel: [ {vel[0]:.4f}, {vel[1]:.4f}, {vel[2]:.4f} ]
initatt: [ {att[0]:.6f}, {att[1]:.6f}, {att[2]:.6f} ]

initgyrbias: [ 0, 0, 0 ]    # [deg/h]
initaccbias: [ 0, 0, 0 ]    # [mGal]
initgyrscale: [ 0, 0, 0 ]   # [ppm]
initaccscale: [ 0, 0, 0 ]   # [ppm]

initposstd: [ {posstd_h:.3f}, {posstd_h:.3f}, {posstd_v:.3f} ]   # [m] N/E/D
initvelstd: [ 0.5, 0.5, 0.5 ]                                    # [m/s]
initattstd: [ 1.00, 1.00, 2.00 ]                                 # [deg]

# 零偏初始不确定度。不写这两项时 KF-GINS 会拿 gbstd/abstd 当初始std。
# 本数据地面静止段实测: 陀螺零偏 [{gb0:.0f}, {gb1:.0f}, {gb2:.0f}] deg/h，
# 比力模差本地重力 {gerr:.0f} mGal —— 都远超 gbstd({gbstd:.0f})/abstd({abstd:.0f})。
# 这个取舍要看观测质量，两份数据给出过相反结论:
#   * GNSS 全程良好(5 Hz 厘米级)时紧先验更好，起正则化作用，防止零偏状态吸收模型误差;
#   * 有长时间失锁时必须放松，否则零偏来不及收敛，失锁期间全变成姿态漂移。
# 这份数据的观测是米级散布的单机解(去偏后水平 {gh:.2f} m)，介于两者之间，默认放松一档:
initbgstd: [ 1000, 1000, 1000 ]    # [deg/h]
initbastd: [ 5000, 5000, 5000 ]    # [mGal]

# arw/vrw 由高频差分估计，是偏大的上界(混进振动和时间戳抖动)
imunoise:
  arw: [{arw[0]:.4f}, {arw[1]:.4f}, {arw[2]:.4f}]          # [deg/sqrt(hr)]
  vrw: [{vrw[0]:.4f}, {vrw[1]:.4f}, {vrw[2]:.4f}]          # [m/s/sqrt(hr)]
  gbstd: [{gbstd:.1f}, {gbstd:.1f}, {gbstd:.1f}]           # [deg/hr]
  abstd: [{abstd:.1f}, {abstd:.1f}, {abstd:.1f}]           # [mGal]
  gsstd: [1000.0, 1000.0, 1000.0]                          # [ppm]
  asstd: [1000.0, 1000.0, 1000.0]                          # [ppm]
  corrtime: 1.0                                            # [hr]

# 天线杆臂(天线相位中心在 IMU 前-右-下系中的位置) [m]，由 --antenna-in-lidar 换算而来。
# 注意纯垂向分量在只有位置观测时几乎不可观(Cbn*(0,0,l) 与航向无关，被当成常值高程偏差吸收);
# 水平分量才随航向旋转、才真正可观。所以别拿杆臂去调航向 —— 实测把前向分量一路调到
# -1.2 m 能把"航向误差"从 5.24 压到 2.43 deg，但同时速度 RMS 从 0.284 恶化到 0.422、
# 位置最大误差从 0.50 涨到 1.22 m，那是在拟合评估指标而不是标定几何。
antlever: [ {antlever[0]:.3f}, {antlever[1]:.3f}, {antlever[2]:.3f} ]

static_log: false
nhc: false
"""


def main():
    p = argparse.ArgumentParser(description="ROS1 bag -> KF-GINS 输入 (IMU/GNSS/真值话题可分别指定)",
                                formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("-i", "--input", required=True)
    p.add_argument("-o", "--output", default=None)
    p.add_argument("--imu-topic", default=IMU_TOPIC, help="惯导观测")
    p.add_argument("--gnss-topic", default=GNSS_TOPIC, help="位置观测")
    p.add_argument("--truth-topic", default=TRUTH_TOPIC, help="参考轨迹，不进滤波")
    p.add_argument("--pvt-topic", default=PVT_TOPIC)
    p.add_argument("--att-topic", default=ATT_TOPIC)
    p.add_argument("--vel-topic", default=VEL_TOPIC)
    p.add_argument("--ref-imu-topic", default=REF_IMU_TOPIC, help="用来自动标定安装旋转的参照IMU")
    p.add_argument("--ref-imu-axes", choices=sorted(ROTATION_PRESETS), default="flu",
                   help="参照IMU的轴系(必须是已知正确的)")
    p.add_argument("--imu-rotation", default="auto",
                   help="待转换IMU的安装旋转: auto=用参照IMU自动标定; 预设名 %s; 或9个数(行优先)"
                        % "/".join(sorted(ROTATION_PRESETS)))
    p.add_argument("--imu-scale", type=float, default=None,
                   help="加速度单位换算系数。不给则按 |f| 自动判别(g 或 m/s^2)")
    p.add_argument("--leap-seconds", type=float, default=18.0, help="没有 pvt 话题时的兜底闰秒")
    p.add_argument("--max-imu-gap", type=float, default=0.1)
    p.add_argument("--gnss-std-mode", choices=["measured", "hacc"], default="measured",
                   help="measured=把自报 h_acc 按真值实测误差缩放; hacc=直接用自报值(实测乐观13倍)")
    p.add_argument("--gnss-std", type=float, default=None, help="固定位置标准差 [m]，覆盖上面两种模式")
    p.add_argument("--gnss-std-fallback", type=float, default=5.0, help="连 pvt 都没有时用这个 [m]")
    p.add_argument("--gnss-decimate", type=int, default=1)
    p.add_argument("--gnss-undulation", type=float, default=None)
    p.add_argument("--truth-undulation", type=float, default=None)
    p.add_argument("--height-offset", type=float, default=0.0)
    p.add_argument("--antenna-in-lidar", type=float, nargs=3, default=None,
                   help="GNSS天线相位中心在 LiDAR 系下的位置 [m]，给了就自动换算成 antlever。"
                        "本数据集 CAD_extrinsic.yaml: ublox 原始接收机 -0.3501 0.1631 0，"
                        "DJI RTK -0.1471 -0.3049 0.3448")
    p.add_argument("--lidar-to-imu", type=float, nargs=3, default=[0.04165, 0.02326, -0.0284],
                   help="LiDAR 原点在 Livox 内置 IMU 系下的位置 [m] (Avia 默认值)")
    p.add_argument("--antlever", type=float, nargs=3, default=[0.0, 0.0, 0.0],
                   help="直接指定 antlever(天线在IMU前右下系下的位置)，会被 --antenna-in-lidar 覆盖")
    p.add_argument("--gbstd", type=float, default=50.0)
    p.add_argument("--abstd", type=float, default=250.0)
    p.add_argument("--no-truth", action="store_true")
    p.add_argument("--no-yaml", action="store_true")
    args = p.parse_args()

    outdir = args.output or os.path.join(os.path.dirname(os.path.abspath(args.input)),
                                         os.path.splitext(os.path.basename(args.input))[0] + "_kfgins")
    os.makedirs(outdir, exist_ok=True)

    topics = dict(imu=args.imu_topic, gnss=args.gnss_topic, truth=args.truth_topic,
                  pvt=args.pvt_topic, att=args.att_topic, vel=args.vel_topic,
                  refimu=args.ref_imu_topic)
    data = read_bag(args.input, topics)

    leap, week, ws = resolve_leap_and_week(data, args.leap_seconds)
    print("\n各话题的时间系统判定 (见文件头第1条):")
    sow = {role: topic_sow(data[role], role, leap, ws) for role in topics}

    scale = resolve_imu_scale(data["imu"], args.imu_scale)

    ref_rot = ROTATION_PRESETS[args.ref_imu_axes]
    if args.imu_rotation == "auto":
        R = estimate_rotation(sow["imu"], data["imu"], scale, data, sow["refimu"], ref_rot)
        if R is None:
            sys.exit("没有可用的参照IMU(%s)，无法自动标定安装旋转。"
                     "请用 --imu-rotation 指定预设名或9个数" % args.ref_imu_topic)
    elif args.imu_rotation in ROTATION_PRESETS:
        R = ROTATION_PRESETS[args.imu_rotation]
        print("\n安装旋转: 用预设 %r" % args.imu_rotation)
    else:
        vals = [float(x) for x in args.imu_rotation.replace(",", " ").split()]
        if len(vals) != 9:
            sys.exit("--imu-rotation 需要 auto / 预设名 / 9个数，收到 %r" % args.imu_rotation)
        R = np.array(vals).reshape(3, 3)
        print("\n安装旋转: 用命令行给的矩阵")

    if args.antenna_in_lidar is not None:
        args.antlever = antenna_lever(args.antenna_in_lidar, args.lidar_to_imu, R).tolist()

    lat0 = math.radians(float(np.median(data["gnss"][:, 2])))
    gravity = 9.7803267715 * (1 + 0.0052790414 * math.sin(lat0) ** 2 + 0.0000232718 * math.sin(lat0) ** 4)

    print("\n高程基准判定 (见文件头第5条):")
    gund = resolve_datum("gnss", data["gnss"], sow["gnss"], data, sow["pvt"], args.gnss_undulation)
    tund = (resolve_datum("truth", data["truth"], sow["truth"], data, sow["pvt"], args.truth_undulation)
            if len(data["truth"]) else 0.0)

    measured = measure_gnss_error(sow["gnss"], data["gnss"], gund, sow["truth"], data["truth"], tund)
    stat = measure_static_bias(sow["imu"], data["imu"], R, scale, data, sow["att"], sow["vel"], gravity)
    if stat is None:
        print("\n[提示] 没找到地面静止段，无法实测零偏量级")
        stat = (np.zeros(3), gravity)

    print("\n生成输出文件:")
    imu_out, dt, rate = build_imu(sow["imu"], data["imu"], R, scale, args)
    gnss_out = build_gnss(sow["gnss"], data["gnss"], gund, data, sow["pvt"], measured, args)

    np.savetxt(os.path.join(outdir, "IMU.txt"), imu_out, fmt=["%.9f"] + ["%.12f"] * 6, delimiter=" ")
    np.savetxt(os.path.join(outdir, "GNSS-RTK.txt"), gnss_out,
               fmt=["%.9f", "%.10f", "%.10f", "%.4f", "%.4f", "%.4f", "%.4f"], delimiter=" ")

    truth = None
    if len(data["truth"]) >= 2:
        truth = build_truth(week, sow["truth"], data["truth"], tund, data, sow["att"], sow["vel"], args)
        if not args.no_truth:
            np.savetxt(os.path.join(outdir, "truth.nav"), truth,
                       fmt=["%d", "%.9f", "%.10f", "%.10f"] + ["%.4f"] * 7, delimiter=" ")

    if not args.no_yaml:
        t0 = gnss_out[0, 0]
        if truth is not None:
            j = int(np.argmin(np.abs(truth[:, 1] - t0)))
            pos, vel_i, att_i = truth[j, 2:5], truth[j, 5:8], truth[j, 8:11]
        else:
            print("\n[警告] 没有真值话题，初始速度/姿态只能填0，滤波会从错误姿态起步，请手工改 yaml")
            pos, vel_i, att_i = gnss_out[0, 1:4], np.zeros(3), np.zeros(3)
        arw, vrw = estimate_imu_noise(imu_out, float(np.median(dt)))
        with open(os.path.join(outdir, "kf-gins.yaml"), "w") as f:
            f.write(YAML_TEMPLATE.format(
                bag=args.input, imu_topic=args.imu_topic, gnss_topic=args.gnss_topic,
                truth_topic=args.truth_topic if len(data["truth"]) else "(无)",
                gh=measured[0] if measured else float("nan"),
                gv=measured[1] if measured else float("nan"),
                imupath=os.path.join(outdir, "IMU.txt"),
                gnsspath=os.path.join(outdir, "GNSS-RTK.txt"), outputpath=outdir,
                imurate=rate, max_imu_gap=args.max_imu_gap, starttime=t0,
                pos=pos, vel=vel_i, att=att_i,
                posstd_h=float(gnss_out[0, 4]), posstd_v=float(gnss_out[0, 6]),
                arw=arw, vrw=vrw, gbstd=args.gbstd, abstd=args.abstd, antlever=args.antlever,
                gb0=stat[0][0], gb1=stat[0][1], gb2=stat[0][2],
                gerr=abs(stat[1] - gravity) * 1e5))
        print("\n  估计的 IMU 噪声(上界): arw=%s deg/sqrt(hr), vrw=%s m/s/sqrt(hr)"
              % (np.round(arw, 4), np.round(vrw, 4)))
        print("  初始姿态: roll=%.3f pitch=%.3f yaw=%.3f deg" % tuple(att_i))

    print("\n输出目录: %s" % outdir)
    for name in ("IMU.txt", "GNSS-RTK.txt", "truth.nav", "kf-gins.yaml"):
        fp = os.path.join(outdir, name)
        if os.path.isfile(fp):
            print("  %-14s %.1f MB" % (name, os.path.getsize(fp) / 1e6))
    print("\n跑一下:  ./bin/KF-GINS %s" % os.path.join(outdir, "kf-gins.yaml"))


if __name__ == "__main__":
    main()
