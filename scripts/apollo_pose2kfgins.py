#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
只读 /apollo/localization/pose 一个话题，导出 KF-GINS 需要的文本格式。

和 apollo_record2kfgins.py 的区别:
  apollo_record2kfgins.py  IMU 用 /apollo/sensor/gnss/imu, 位置用 /apollo/sensor/gnss/best_pose
  本脚本                   IMU 用 pose.linear_acceleration_vrf / angular_velocity_vrf
                           位置用 pose.position (局部地图系, 加回 map_offset 得到 UTM)
适用于 record 里没有 gnss 话题、只录了 localization 的数据。

输出文件(默认写到 <output>/ 目录):
  IMU.txt        7 列: GPS周内秒 dtheta_x dtheta_y dtheta_z dvel_x dvel_y dvel_z
                 dtheta [rad] / dvel [m/s] 为 前-右-下(FRD) 载体系下的角增量/速度增量
  GNSS-RTK.txt   7 列: GPS周内秒 纬度[deg] 经度[deg] 椭球高[m] std_N std_E std_D [m]
  truth.nav      11 列: GPS周 周内秒 纬度 经度 高程 vN vE vD roll pitch yaw
  kf-gins.yaml   可直接 ./bin/KF-GINS <该文件> 运行的配置

!! 重要: 位置观测和参考轨迹同源 !!
  两者都来自 localization，所以 truth.nav 只能用来看 KF-GINS 有没有跟上，
  不能用来评估定位精度(是循环论证)。要真评估精度得用独立的 GNSS best_pose。

!! 重要: pose.*_vrf 不是 FLU !!
  Apollo 文档里车体系(VRF)是 前-左-上(FLU)，但这批车实测不是。
  实测链条:
    1) vrf = (imu_x, -imu_y, -imu_z)  —— 逐轴相关 ±0.999，均值完全吻合，
       说明 apollo 只是把 /apollo/sensor/gnss/imu 的 y/z 取反后填进 _vrf 字段，
       并没有做任何标定/旋转；
    2) 原始 imu 实测是 (右, 前, 下) —— 用 GNSS 轨迹外部验证，
       f_x 与纵向加速度相关 +0.98、f_y 与向心加速度 v*wz 相关 +0.97；
    3) 于是 vrf = (右, 后, 上)。

  两种映射到 KF-GINS 要的 前-右-下(FRD):
    --vrf-axes flu   (按文档 FLU 理解)  FRD = ( vrf_x, -vrf_y, -vrf_z)
    --vrf-axes rbu   (本项目实测)       FRD = (-vrf_y,  vrf_x, -vrf_z)
  默认 flu，即完全按用户给的约定走、不擅自改数据；脚本会用轨迹做自检并打印结论，
  --vrf-axes auto 则按自检结论自动选。

用法:
  python3 apollo_pose2kfgins.py -i /path/to/record_dir -o /path/to/out_dir \
      --map-offset 275000.0223369 3479281.54229995 --utm-zone 51
"""

import argparse
import glob
import math
import os
import sys

import numpy as np

# ---------------------------------------------------------------- cyber_record 兼容补丁
# 部分 record 中同一个 proto 文件被用不同的文件名注册了两次(例如 control_fusion.proto)，
# 会让 cyber_record 在建描述符池时整体抛异常。这里把失败的 channel 跳过即可。
from google.protobuf import descriptor_pb2, message_factory
from cyber_record import reader as _cr_reader
from cyber_record.cyber.proto import proto_desc_pb2


def _add_dependency(self, proto_desc):
    if proto_desc is None or not proto_desc.desc:
        return
    file_desc_proto = descriptor_pb2.FileDescriptorProto()
    file_desc_proto.ParseFromString(proto_desc.desc)
    for dependency in proto_desc.dependencies:
        self._add_dependency(dependency)
    try:
        self.desc_pool.FindFileByName(file_desc_proto.name)
    except KeyError:
        try:
            self.desc_pool.Add(file_desc_proto)
        except Exception:
            pass  # 重复定义，忽略


def _create_message_type_pool(self):
    for channel_name, channel_cache in self.channels.items():
        if not channel_cache.proto_desc:
            continue
        try:
            proto_desc = proto_desc_pb2.ProtoDesc()
            proto_desc.ParseFromString(channel_cache.proto_desc)
            self._add_dependency(proto_desc)
            descriptor = self.desc_pool.FindMessageTypeByName(channel_cache.message_type)
            self.message_type_pool[channel_name] = \
                message_factory.MessageFactory().GetPrototype(descriptor)
        except Exception:
            pass  # 该 channel 解不出来就不管它


_cr_reader.Reader._add_dependency = _add_dependency
_cr_reader.Reader._create_message_type_pool = _create_message_type_pool

from cyber_record.record import Record  # noqa: E402  必须在打补丁之后 import

# ---------------------------------------------------------------- 常量
GPS_UNIX_OFFSET = 315964800.0   # 1980-01-06 00:00:00 UTC 的 unix 时间
SECONDS_PER_WEEK = 604800.0
R2D = 180.0 / math.pi

POSE_TOPIC = "/apollo/localization/pose"

# pose 数组列定义
# 0:t 1-3:pos xyz 4-7:quat xyzw 8-10:acc_vrf 11-13:gyr_vrf
C_T, C_POS, C_QUAT, C_ACC, C_GYR = 0, slice(1, 4), slice(4, 8), slice(8, 11), slice(11, 14)


def unix2gps(unix_time, leap_seconds):
    """unix 时间 -> (GPS 周, GPS 周内秒)"""
    gps_seconds = unix_time - GPS_UNIX_OFFSET + leap_seconds
    week = np.floor(gps_seconds / SECONDS_PER_WEEK)
    return week, gps_seconds - week * SECONDS_PER_WEEK


def msg_time(msg):
    """优先用 measurement_time，没有就退回 header.timestamp_sec"""
    t = getattr(msg, "measurement_time", 0.0)
    if not t:
        t = msg.header.timestamp_sec
    return t


def _movmean(x, n):
    n = max(1, int(n))
    if n <= 1:
        return x
    kernel = np.ones(n) / n
    return np.convolve(np.pad(x, n // 2, mode="edge"), kernel, mode="same")[n // 2: n // 2 + len(x)]


def _corr(a, b):
    a, b = a - a.mean(), b - b.mean()
    d = a.std() * b.std()
    return (a * b).mean() / d if d > 1e-12 else 0.0


# ---------------------------------------------------------------- 读 record
def read_poses(files):
    rows = []
    for idx, path in enumerate(files):
        size_gb = os.path.getsize(path) / 1024.0 ** 3
        print("  [%d/%d] %s (%.1f GB)" % (idx + 1, len(files), os.path.basename(path), size_gb),
              flush=True)
        try:
            record = Record(path)
        except Exception as exc:
            print("      打开失败，跳过: %s" % exc)
            continue

        for _, msg, _ in record.read_messages(topics=POSE_TOPIC):
            p = msg.pose
            a, w = p.linear_acceleration_vrf, p.angular_velocity_vrf
            rows.append([msg_time(msg),
                         p.position.x, p.position.y, p.position.z,
                         p.orientation.qx, p.orientation.qy, p.orientation.qz, p.orientation.qw,
                         a.x, a.y, a.z, w.x, w.y, w.z])
        print("      累计 %d 帧" % len(rows), flush=True)

    if not rows:
        return np.zeros((0, 14))
    arr = np.asarray(rows, dtype=np.float64)
    arr = arr[np.argsort(arr[:, 0], kind="stable")]
    keep = np.ones(len(arr), dtype=bool)
    keep[1:] = np.diff(arr[:, 0]) > 0        # 去掉重复/回跳的时间戳
    return arr[keep]


# ---------------------------------------------------------------- 坐标/姿态转换
def vrf_to_frd(vec, mode):
    """
    车体系 -> 前-右-下(FRD)。vec 为 (N,3)。
      flu: 按 Apollo 文档的 前-左-上   FRD = ( x, -y, -z)
      rbu: 本项目实测的 右-后-上       FRD = (-y,  x, -z)
    """
    if mode == "rbu":
        return np.column_stack([-vec[:, 1], vec[:, 0], -vec[:, 2]])
    return np.column_stack([vec[:, 0], -vec[:, 1], -vec[:, 2]])


def quat_to_ned_frd_euler(quat_xyzw):
    """
    Apollo localization 的四元数是 载体(FLU) -> 世界(ENU) 的旋转
    (已用 body-x 轴方位角与 heading 逐帧一致验证过, 这个字段是可信的)。
    转成 KF-GINS 的 C_bn: 载体(FRD) -> 导航系(NED)，返回 (roll, pitch, yaw) [rad]。
    """
    from scipy.spatial.transform import Rotation

    p_enu2ned = np.array([[0.0, 1.0, 0.0],
                          [1.0, 0.0, 0.0],
                          [0.0, 0.0, -1.0]])
    q_frd2flu = np.diag([1.0, -1.0, -1.0])

    m = Rotation.from_quat(np.atleast_2d(quat_xyzw)).as_matrix()
    c_bn = p_enu2ned @ m @ q_frd2flu
    zyx = Rotation.from_matrix(c_bn).as_euler("ZYX")   # [yaw, pitch, roll]
    return zyx[:, 2], zyx[:, 1], zyx[:, 0]


def central_diff(t, x, max_gap=0.1, smooth_window=0.25):
    """
    中心差分求导。跨数据缺口的点会算出巨大的假速度，这里判为无效再插值补回，
    最后按时间窗做一次滑动平均压噪声。
    """
    v = np.full(len(t), np.nan)
    dt = t[2:] - t[:-2]
    ok = (dt > 1e-6) & (dt < max_gap)
    v[1:-1][ok] = (x[2:][ok] - x[:-2][ok]) / dt[ok]

    good = ~np.isnan(v)
    if good.sum() < 2:
        return np.zeros(len(t))
    v = np.interp(t, t[good], v[good])

    n = max(1, int(round(smooth_window / max(np.median(np.diff(t)), 1e-6))))
    if n > 1:
        kernel = np.ones(n) / n
        v = np.convolve(np.pad(v, n // 2, mode="edge"), kernel, mode="same")[n // 2: n // 2 + len(t)]
    return v


# ---------------------------------------------------------------- 自检
def check_vrf_axes(pose, vmin=1.0):
    """
    用 pose.position 算出的车辆运动，反查 _vrf 三轴到底是什么朝向。

    车辆纵向加速度 a_long 和向心加速度 v*wz(向右为正) 由轨迹算出，
    再和两种候选映射下的 FRD 比力 f_x / f_y 求相关。装对了应该
        f_x ~ a_long,  f_y ~ v*wz    两个都接近 +1。
    返回 {mode: (得分, corr_x, corr_y)}，得分为两个相关系数之和(满分 2)，
    以及参与统计的样本数。
    """
    t = pose[:, C_T]
    if len(t) < 500:
        return {}, 0

    vx = central_diff(t, pose[:, 1])
    vy = central_diff(t, pose[:, 2])
    speed = np.hypot(vx, vy)
    rate = 1.0 / max(np.median(np.diff(t)), 1e-6)
    a_long = np.gradient(_movmean(speed, rate), t)

    m = speed > vmin
    if m.sum() < 200:
        return {}, int(m.sum())

    out = {}
    for mode in ("flu", "rbu"):
        acc = vrf_to_frd(pose[:, C_ACC], mode)
        gyr = vrf_to_frd(pose[:, C_GYR], mode)
        f_x = _movmean(acc[:, 0], rate)
        f_y = _movmean(acc[:, 1], rate)
        w_z = _movmean(gyr[:, 2], rate)
        cx = _corr(f_x[m], a_long[m])
        cy = _corr(f_y[m], (speed * w_z)[m])
        out[mode] = (cx + cy, cx, cy)
    return out, int(m.sum())


# ---------------------------------------------------------------- 各类输出
def build_imu(pose, mode, args):
    """速率 -> 增量。梯形积分: dtheta = (w_k + w_{k-1})/2 * dt"""
    t = pose[:, C_T]
    dt = np.diff(t)
    acc = vrf_to_frd(pose[:, C_ACC], mode)
    gyr = vrf_to_frd(pose[:, C_GYR], mode)

    gyr_mean = 0.5 * (gyr[1:] + gyr[:-1])
    acc_mean = 0.5 * (acc[1:] + acc[:-1])

    ok = (dt > 0) & (dt < args.max_imu_gap)
    if (~ok).sum():
        print("  丢弃 %d 个异常采样间隔(dt<=0 或 >%.3f s)" % ((~ok).sum(), args.max_imu_gap))

    _, sow = unix2gps(t[1:], args.leap_seconds)
    out = np.column_stack([sow, gyr_mean * dt[:, None], acc_mean * dt[:, None]])
    return out[ok]


def build_truth(pose, args):
    """pose.position + map_offset -> UTM -> 经纬度，组织成 KF-GINS .nav 格式(11 列)"""
    import utm

    t = pose[:, C_T]
    east = pose[:, 1] + args.map_offset[0]
    north = pose[:, 2] + args.map_offset[1]
    height = pose[:, 3] + args.map_offset[2] + args.height_offset

    lat = np.empty(len(t))
    lon = np.empty(len(t))
    for i in range(len(t)):
        lat[i], lon[i] = utm.to_latlon(east[i], north[i], args.utm_zone, northern=args.utm_north)

    # 局部地图系与 ENU 对齐，差分求速度后转 NED
    v_e = central_diff(t, east)
    v_n = central_diff(t, north)
    v_d = -central_diff(t, height)

    roll, pitch, yaw = quat_to_ned_frd_euler(pose[:, C_QUAT])
    yaw = np.mod(yaw * R2D, 360.0)

    week, sow = unix2gps(t, args.leap_seconds)
    return np.column_stack([week, sow, lat, lon, height, v_n, v_e, v_d,
                            roll * R2D, pitch * R2D, yaw])


def build_position_obs(truth, args):
    """把 localization 位置抽稀成位置观测文件(格式同 GNSS-RTK.txt)"""
    dt = max(np.median(np.diff(truth[:, 1])), 1e-6)
    step = max(1, int(round((1.0 / args.obs_rate) / dt)))
    sel = truth[::step]
    std = np.full((len(sel), 3), args.obs_std)
    return np.column_stack([sel[:, 1], sel[:, 2], sel[:, 3], sel[:, 4], std])


def estimate_imu_noise(pose, mode, dt_nominal):
    """
    用相邻采样的差分估计白噪声水平(行车振动会让结果偏保守，作为初值够用)。
      ARW [deg/sqrt(hr)] = sigma_gyr * sqrt(dt) * R2D * 60
      VRW [m/s/sqrt(hr)] = sigma_acc * sqrt(dt) * 60
    """
    acc = vrf_to_frd(pose[:, C_ACC], mode)
    gyr = vrf_to_frd(pose[:, C_GYR], mode)
    sigma_gyr = np.std(np.diff(gyr, axis=0), axis=0) / math.sqrt(2.0)
    sigma_acc = np.std(np.diff(acc, axis=0), axis=0) / math.sqrt(2.0)
    arw = sigma_gyr * math.sqrt(dt_nominal) * R2D * 60.0
    vrw = sigma_acc * math.sqrt(dt_nominal) * 60.0
    return np.clip(arw, 0.05, 5.0), np.clip(vrw, 0.02, 5.0)


YAML_TEMPLATE = """# KF-GINS configuration —— 由 apollo_pose2kfgins.py 自动生成
# 数据来源: {src}
# 只读了 /apollo/localization/pose 一个话题:
#   IMU  <- pose.linear_acceleration_vrf / angular_velocity_vrf
#   位置 <- pose.position + map_offset -> UTM zone {zone} -> 经纬度
# 车体系处理: {axes_note}
# 初始状态: localization pose @ sow={init_sow:.3f}
#
# 注意: GNSS-RTK.txt 与 truth.nav 同源(都来自 localization)，
#       只能看 KF-GINS 有没有跟上，不能用来评估定位精度。

imupath: "{imupath}"
gnsspath: "{gnsspath}"
outputpath: "{outputpath}"

# IMU 文件列数(只用前 7 列)
imudatalen: 7
# IMU 标称频率 [Hz]
imudatarate: {imurate}

# 处理时间段 [GPS 周内秒]，endtime 为 -1 表示处理到文件结束
starttime: {starttime:.3f}
endtime: -1

# 初始位置 纬度 经度 椭球高 [deg, deg, m]
initpos: [ {pos[0]:.9f}, {pos[1]:.9f}, {pos[2]:.3f} ]
# 初始速度 北 东 地 [m/s]
initvel: [ {vel[0]:.4f}, {vel[1]:.4f}, {vel[2]:.4f} ]
# 初始姿态 横滚 俯仰 航向 (ZYX) [deg]
initatt: [ {att[0]:.6f}, {att[1]:.6f}, {att[2]:.6f} ]

# 初始 IMU 零偏与比例因子
initgyrbias: [ 0, 0, 0 ]    # [deg/h]
initaccbias: [ 0, 0, 0 ]    # [mGal]
initgyrscale: [ 0, 0, 0 ]   # [ppm]
initaccscale: [ 0, 0, 0 ]   # [ppm]

# 初始状态标准差
initposstd: [ {posstd:.3f}, {posstd:.3f}, {posstd:.3f} ]                # [m] N/E/D
initvelstd: [ 0.1, 0.1, 0.1 ]                                          # [m/s]
initattstd: [ 1.00, 1.00, 2.00 ]                                       # [deg] roll/pitch/yaw

# IMU 噪声参数
# arw/vrw 由数据的高频差分估计(含行车振动，偏保守)；零偏/比例因子按 MEMS 量级给的经验值。
imunoise:
  arw: [{arw[0]:.4f}, {arw[1]:.4f}, {arw[2]:.4f}]          # [deg/sqrt(hr)]
  vrw: [{vrw[0]:.4f}, {vrw[1]:.4f}, {vrw[2]:.4f}]          # [m/s/sqrt(hr)]
  gbstd: [{gbstd:.1f}, {gbstd:.1f}, {gbstd:.1f}]           # [deg/hr]
  abstd: [{abstd:.1f}, {abstd:.1f}, {abstd:.1f}]           # [mGal]
  gsstd: [1000.0, 1000.0, 1000.0]                          # [ppm]
  asstd: [1000.0, 1000.0, 1000.0]                          # [ppm]
  corrtime: 1.0                                            # [hr]

# 天线杆臂。位置观测取自 localization 的输出点，与 IMU 同点，所以填 0。
antlever: [ {lever[0]:.3f}, {lever[1]:.3f}, {lever[2]:.3f} ]
"""


def main():
    parser = argparse.ArgumentParser(
        description="Apollo localization/pose -> KF-GINS 输入数据（只读一个话题）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("-i", "--input", required=True,
                        help="record 所在目录，或单个 record 文件")
    parser.add_argument("-o", "--output", default=None,
                        help="输出目录，默认 <输入目录>_posekfgins")
    parser.add_argument("--pattern", default="*",
                        help="输入目录下的文件通配，用来只挑一部分 record")
    parser.add_argument("--map-offset", type=float, nargs=3,
                        default=[275000.0223369, 3479281.54229995, 0.0],
                        metavar=("X", "Y", "Z"),
                        help="局部地图原点的 UTM 坐标，pose.position 加上它才是绝对 UTM")
    parser.add_argument("--utm-zone", type=int, default=51,
                        help="UTM 带号（无 GNSS 话题可推断，必须手工指定）")
    parser.add_argument("--utm-south", dest="utm_north", action="store_false",
                        help="位于南半球")
    parser.add_argument("--vrf-axes", choices=["flu", "rbu", "auto"], default="flu",
                        help="pose.*_vrf 的轴向。flu=按 Apollo 文档的 前-左-上，"
                             "rbu=本项目实测的 右-后-上，auto=按轨迹自检结论自动选")
    parser.add_argument("--leap-seconds", type=float, default=18.0,
                        help="GPS 与 UTC 的跳秒差(2017 年以来为 18)")
    parser.add_argument("--imu-rate", type=float, default=None,
                        help="IMU 标称频率，默认由数据中位数间隔推断")
    parser.add_argument("--max-imu-gap", type=float, default=0.1,
                        help="超过该值的采样间隔视为丢包并剔除 [s]")
    parser.add_argument("--obs-rate", type=float, default=10.0,
                        help="位置观测输出频率 [Hz]")
    parser.add_argument("--obs-std", type=float, default=0.1,
                        help="位置观测标准差 [m]，太小会让滤波器过度相信位置")
    parser.add_argument("--height-offset", type=float, default=0.0,
                        help="高程改正 [m]")
    parser.add_argument("--align-skip", type=float, default=0.0,
                        help="起点往后推的秒数，可跳过开头不稳定的一段 [s]")
    parser.add_argument("--antlever", type=float, nargs=3, default=[0.0, 0.0, 0.0],
                        metavar=("X", "Y", "Z"), help="天线杆臂 [m]，同点观测填 0")
    parser.add_argument("--gbstd", type=float, default=50.0, help="陀螺零偏不稳定性 [deg/hr]")
    parser.add_argument("--abstd", type=float, default=250.0, help="加计零偏不稳定性 [mGal]")
    parser.add_argument("--no-yaml", action="store_true",
                        help="不生成/不覆盖 kf-gins.yaml")
    parser.set_defaults(utm_north=True)
    args = parser.parse_args()

    # ---------------- 找 record 文件
    if os.path.isdir(args.input):
        allfiles = sorted(f for f in glob.glob(os.path.join(args.input, args.pattern))
                          if os.path.isfile(f))
        files = [f for f in allfiles if ".record" in os.path.basename(f)] or allfiles
    else:
        files = [args.input]
    if not files:
        print("在 %s 下没找到 record 文件" % args.input)
        return 1

    outdir = args.output or (os.path.normpath(args.input).rstrip("/") + "_posekfgins")
    os.makedirs(outdir, exist_ok=True)

    print("读取 %d 个 record 文件 (只读 %s):" % (len(files), POSE_TOPIC), flush=True)
    pose = read_poses(files)
    print("\n合计 %d 帧" % len(pose))
    if len(pose) < 100:
        print("数据太少，无法转换")
        return 1

    dt_nominal = float(np.median(np.diff(pose[:, C_T])))
    imu_rate = args.imu_rate or round(1.0 / dt_nominal)
    print("中位采样间隔 %.5f s -> 标称 %g Hz, 实际平均 %.2f Hz, 时长 %.0f s"
          % (dt_nominal, imu_rate, (len(pose) - 1) / (pose[-1, C_T] - pose[0, C_T]),
             pose[-1, C_T] - pose[0, C_T]))

    # ---------------- 车体系轴向自检
    print("\n车体系(_vrf)轴向自检:")
    scores, nsample = check_vrf_axes(pose)
    mode = args.vrf_axes if args.vrf_axes != "auto" else "flu"
    if not scores:
        print("  行驶样本不足(%d)，无法判定；按 --vrf-axes=%s 处理" % (nsample, args.vrf_axes))
    else:
        for k, label in (("flu", "flu (前-左-上, Apollo 文档)"), ("rbu", "rbu (右-后-上, 本项目实测)")):
            s, cx, cy = scores[k]
            print("  %-28s 得分 %+.3f   (f_x~纵向a %+.3f, f_y~向心a %+.3f)" % (label, s, cx, cy))
        print("  样本 %d, 满分 2" % nsample)
        best = max(scores, key=lambda k: scores[k][0])
        other = "rbu" if best == "flu" else "flu"
        if scores[best][0] > scores[other][0] + 0.3:
            print("  -> 自检结论: 应按 %s 处理" % best)
            if args.vrf_axes == "auto":
                mode = best
            elif best != mode:
                print("     当前 --vrf-axes=%s 与自检结论不符，仍按你指定的处理；"
                      "要改请加 --vrf-axes %s" % (mode, best))
        else:
            print("  -> 自检结论: 两者接近，判不出来（车速太低时会这样）")
    axes_note = {"flu": "按 前-左-上(FLU) 处理", "rbu": "按 右-后-上(RBU) 处理"}[mode]
    print("  实际采用: %s" % axes_note)

    # ---------------- 各类输出
    print("\nIMU:")
    imu_out = build_imu(pose, mode, args)
    print("  %d 行" % len(imu_out))

    print("\n位置:")
    truth = build_truth(pose, args)
    print("  地图原点 UTM(zone %d) = (%.4f, %.4f, %.4f)"
          % (args.utm_zone, args.map_offset[0], args.map_offset[1], args.map_offset[2]))
    print("  反推经纬度范围: 纬度 %.7f ~ %.7f, 经度 %.7f ~ %.7f"
          % (truth[:, 2].min(), truth[:, 2].max(), truth[:, 3].min(), truth[:, 3].max()))
    obs = build_position_obs(truth, args)
    print("  位置观测 %d 个历元, 平均 %.2f Hz, std %.2f m"
          % (len(obs), (len(obs) - 1) / (obs[-1, 0] - obs[0, 0]), args.obs_std))

    # ---------------- 初值
    starttime = max(imu_out[0, 0], obs[0, 0]) + args.align_skip
    idx = int(np.argmin(np.abs(truth[:, 1] - starttime)))
    row = truth[idx]
    starttime = max(starttime, row[1])
    arw, vrw = estimate_imu_noise(pose, mode, dt_nominal)

    # ---------------- 落盘
    imupath = os.path.join(outdir, "IMU.txt")
    gnsspath = os.path.join(outdir, "GNSS-RTK.txt")
    np.savetxt(imupath, imu_out, fmt="%.9f %.12f %.12f %.12f %.12f %.12f %.12f")
    np.savetxt(gnsspath, obs, fmt="%.3f %.10f %.10f %.4f %.4f %.4f %.4f")
    np.savetxt(os.path.join(outdir, "truth.nav"), truth,
               fmt="%.0f %.3f %.10f %.10f %.4f %.4f %.4f %.4f %.6f %.6f %.6f")

    yamlpath = os.path.join(outdir, "kf-gins.yaml")
    if args.no_yaml and os.path.exists(yamlpath):
        print("\n已存在 kf-gins.yaml，按 --no-yaml 要求保留不覆盖")
    else:
        with open(yamlpath, "w") as fp:
            fp.write(YAML_TEMPLATE.format(
                src=os.path.abspath(args.input), zone=args.utm_zone, axes_note=axes_note,
                init_sow=row[1],
                imupath=os.path.abspath(imupath), gnsspath=os.path.abspath(gnsspath),
                outputpath=os.path.abspath(outdir), imurate=int(imu_rate),
                starttime=starttime,
                pos=[row[2], row[3], row[4]], vel=[row[5], row[6], row[7]],
                att=[row[8], row[9], row[10]],
                posstd=max(args.obs_std, 0.05), arw=arw, vrw=vrw,
                gbstd=args.gbstd, abstd=args.abstd, lever=args.antlever))

    print("\n完成，输出目录: %s" % os.path.abspath(outdir))
    print("  IMU.txt       %7d 行   周内秒 %.3f ~ %.3f" % (len(imu_out), imu_out[0, 0], imu_out[-1, 0]))
    print("  GNSS-RTK.txt  %7d 行   周内秒 %.3f ~ %.3f" % (len(obs), obs[0, 0], obs[-1, 0]))
    print("  truth.nav     %7d 行   (与 GNSS-RTK.txt 同源，只能看跟随不能评精度)" % len(truth))
    print("\n运行:  ./bin/KF-GINS %s" % os.path.abspath(yamlpath))
    return 0


if __name__ == "__main__":
    sys.exit(main())
