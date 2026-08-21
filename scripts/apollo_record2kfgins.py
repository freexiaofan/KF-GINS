#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把 Apollo cyber record 中的 IMU 与 GNSS(best_pose) 数据导出成 KF-GINS 需要的文本格式。

输出文件(默认写到 <output>/ 目录):
  IMU.txt        7 列: GPS周内秒 dtheta_x dtheta_y dtheta_z dvel_x dvel_y dvel_z
                 dtheta [rad] / dvel [m/s] 为 IMU 载体系(前-右-下)下的角增量/速度增量
  GNSS-RTK.txt   7 列: GPS周内秒 纬度[deg] 经度[deg] 椭球高[m] std_N std_E std_D [m]
  truth.nav      11 列(可选): GPS周 周内秒 纬度 经度 高程 vN vE vD roll pitch yaw
                 由 /apollo/localization/pose 生成，用作参考轨迹(不是真值，只是组合导航输出)
  kf-gins.yaml   可直接 ./bin/KF-GINS <该文件> 运行的配置

坐标系说明 —— !! 这批车的 IMU 不是 前-右-下 !!
  /apollo/sensor/gnss/imu 实测是 右-前-下: x 轴指右, y 轴指前, z 轴指下。
  推测是整个 IMU 原始输出为 右-前-上(RFU)，驱动只把 z 取反、没换 x/y，
  于是发出来的成了左手系 (右,前,下)。转成 KF-GINS 要的 前-右-下 只需把 x/y 对调，
  加计和陀螺都要换(只换一路的话两个敏感器就成镜像关系，物理上不成立)。

  怎么验出来的: apollo 自己的 pose.linear_acceleration_vrf / angular_velocity_vrf
  只是把这路数据 y/z 取反后转发，拿它对比是循环论证，验不出来。
  必须用 GNSS 轨迹做外部验证:
      f_x 应与车辆纵向加速度相关, f_y 应与向心加速度 v*wz 相关。
  实测相关系数(原样 -> 交换后):
      CG7797     -0.05/-0.02  ->  +0.98/+0.97
      0805 lane  -0.00/+0.04  ->  +0.94/+0.58
      demo 数据  +0.96/+0.99   (对照组, 本来就是对的)
  直观例子(CG7797, 纯加减速时刻): GNSS 说纵向 +1.54 m/s^2, 实测 f_x 只有 -0.14,
  f_y 却是 +1.66; 纯转弯时刻 v*wz=-1.45, f_x=-1.41 而 f_y 只有 +0.15。

  不换的话 KF-GINS 航向直接跑飞(误差 90~110 deg, 侧滑角 100 deg 以上)，
  换了以后 CG7797: 位置 1.5cm, roll/pitch 0.05/0.24 deg, yaw 2.3 deg。

  !! 脚本默认 --accel-axes keep, 即按 record 里的原始轴向写入、不动数据，
     只跑自检并把结论打印出来。要让它真的对调，请显式加 --accel-axes swap
     (或 auto = 按自检结论自动决定)。

用法:
  python3 apollo_record2kfgins.py -i /path/to/record_dir -o /path/to/out_dir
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
D2R = math.pi / 180.0
R2D = 180.0 / math.pi

IMU_TOPIC = "/apollo/sensor/gnss/imu"
GNSS_TOPIC = "/apollo/sensor/gnss/best_pose"
POSE_TOPIC = "/apollo/localization/pose"

SOL_COMPUTED = 0  # apollo.drivers.gnss.SolutionStatus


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


# ---------------------------------------------------------------- 读 record
def read_records(files, want_pose):
    imu, gnss, pose = [], [], []
    topics = [IMU_TOPIC, GNSS_TOPIC]
    if want_pose:
        topics += [POSE_TOPIC]

    for idx, path in enumerate(files):
        size_gb = os.path.getsize(path) / 1024.0 ** 3
        print("  [%d/%d] %s (%.1f GB)" % (idx + 1, len(files), os.path.basename(path), size_gb),
              flush=True)
        try:
            record = Record(path)
        except Exception as exc:
            print("      打开失败，跳过: %s" % exc)
            continue

        for topic, msg, _ in record.read_messages(topics=topics):
            if topic == IMU_TOPIC:
                acc, gyr = msg.linear_acceleration, msg.angular_velocity
                imu.append([msg_time(msg), gyr.x, gyr.y, gyr.z, acc.x, acc.y, acc.z])

            elif topic == GNSS_TOPIC:
                gnss.append([msg_time(msg), msg.latitude, msg.longitude,
                             msg.height_msl + msg.undulation,
                             msg.latitude_std_dev, msg.longitude_std_dev, msg.height_std_dev,
                             msg.sol_status, msg.sol_type])

            elif topic == POSE_TOPIC:
                p = msg.pose
                pose.append([msg_time(msg),
                             p.position.x, p.position.y, p.position.z,
                             p.orientation.qx, p.orientation.qy, p.orientation.qz, p.orientation.qw])

        print("      累计 IMU %d, best_pose %d, localization %d"
              % (len(imu), len(gnss), len(pose)), flush=True)

    def to_sorted_array(rows, ncol):
        if not rows:
            return np.zeros((0, ncol))
        arr = np.asarray(rows, dtype=np.float64)
        arr = arr[np.argsort(arr[:, 0], kind="stable")]
        keep = np.ones(len(arr), dtype=bool)
        keep[1:] = np.diff(arr[:, 0]) > 0        # 去掉重复/回跳的时间戳
        return arr[keep]

    return to_sorted_array(imu, 7), to_sorted_array(gnss, 9), to_sorted_array(pose, 8)


# ---------------------------------------------------------------- 姿态/坐标转换
def enu_flu_to_ned_frd(quat_xyzw):
    """
    Apollo localization 的四元数是 载体(FLU) -> 世界(ENU) 的旋转。
    转成 KF-GINS 的 C_bn: 载体(FRD) -> 导航系(NED)。
        C_bn = P * M * Q
        P = ENU->NED,  Q = FRD->FLU = diag(1, -1, -1)
    返回 (roll, pitch, yaw) [rad]，ZYX 顺序，与 KF-GINS 一致。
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


def estimate_map_to_utm(pose, gnss, zone, northern):
    """
    localization 的 position 在局部地图系里，best_pose 是经纬度。
    把 GNSS 转到 UTM 后与 localization 做平移标定，就能把局部地图系还原成 UTM。
    两者都与 ENU 对齐，所以只差一个平移。
    返回 (offset[3], 残差std[3])；数据不足时返回 (None, None)。
    """
    import utm

    if len(pose) < 10 or len(gnss) < 10:
        return None, None

    east, north = np.empty(len(gnss)), np.empty(len(gnss))
    for i in range(len(gnss)):
        east[i], north[i], _, _ = utm.from_latlon(gnss[i, 1], gnss[i, 2],
                                                  force_zone_number=zone,
                                                  force_zone_letter="N" if northern else "M")

    # 参考轨迹插值到 GNSS 时刻再比较
    inside = (gnss[:, 0] >= pose[0, 0]) & (gnss[:, 0] <= pose[-1, 0])
    if inside.sum() < 10:
        return None, None
    px = np.interp(gnss[inside, 0], pose[:, 0], pose[:, 1])
    py = np.interp(gnss[inside, 0], pose[:, 0], pose[:, 2])
    pz = np.interp(gnss[inside, 0], pose[:, 0], pose[:, 3])

    delta = np.column_stack([east[inside] - px, north[inside] - py, gnss[inside, 3] - pz])
    return delta.mean(axis=0), delta.std(axis=0)


def central_diff(t, x, max_gap=0.1, smooth_window=0.25):
    """
    中心差分求导。跨数据缺口的点会算出巨大的假速度，这里直接判为无效再插值补回，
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


# ---------------------------------------------------------------- 各类输出
def build_imu(imu, args):
    """速率 -> 增量。用梯形积分: dtheta = (w_k + w_{k-1})/2 * dt"""
    t = imu[:, 0]
    dt = np.diff(t)
    gyr_mean = 0.5 * (imu[1:, 1:4] + imu[:-1, 1:4])
    acc_mean = 0.5 * (imu[1:, 4:7] + imu[:-1, 4:7])

    ok = (dt > 0) & (dt < args.max_imu_gap)
    if (~ok).sum():
        print("  丢弃 %d 个异常采样间隔(dt<=0 或 >%.3f s)" % ((~ok).sum(), args.max_imu_gap))

    _, sow = unix2gps(t[1:], args.leap_seconds)
    out = np.column_stack([sow, gyr_mean * dt[:, None], acc_mean * dt[:, None]])
    return out[ok], dt[ok]


def build_gnss(gnss, args):
    mask = gnss[:, 7] == SOL_COMPUTED
    dropped_sol = (~mask).sum()

    std = gnss[:, 4:7].copy()
    std = np.maximum(std, args.min_gnss_std)
    good = np.all(gnss[:, 4:7] < args.max_gnss_std, axis=1)
    dropped_std = (mask & ~good).sum()
    mask &= good

    if dropped_sol:
        print("  丢弃 %d 个解算无效的 GNSS 历元" % dropped_sol)
    if dropped_std:
        print("  丢弃 %d 个标准差超过 %.1f m 的 GNSS 历元" % (dropped_std, args.max_gnss_std))

    sel = gnss[mask]
    std = std[mask]
    if args.gnss_decimate > 1:
        sel = sel[:: args.gnss_decimate]
        std = std[:: args.gnss_decimate]

    _, sow = unix2gps(sel[:, 0], args.leap_seconds)
    return np.column_stack([sow, sel[:, 1], sel[:, 2], sel[:, 3] + args.height_offset, std])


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


def check_accel_axes(imu_out, gnss_out, vmin=1.0):
    """
    检查 IMU 的 x/y 是否装反(右-前-下 vs 前-右-下)。

    做法: 用 GNSS 位置算出车辆的纵向加速度和向心加速度(v*wz)，
    再和 IMU 的 f_x / f_y 求相关。装对了应该是
        f_x ~ 纵向加速度,  f_y ~ v*wz     两个都接近 +1。
    如果反而是 f_y ~ 纵向、f_x ~ v*wz，说明 x/y 装反了。

    返回 (原样得分, 交换得分, 参与统计的样本数)，得分是两个相关系数之和(最大 2)。
    """
    if len(gnss_out) < 20 or len(imu_out) < 200:
        return None, None, 0

    lat0 = np.deg2rad(gnss_out[0, 1])
    rm, rn = 6335439.0, 6386000.0
    north = np.deg2rad(gnss_out[:, 1] - gnss_out[0, 1]) * rm
    east = np.deg2rad(gnss_out[:, 2] - gnss_out[0, 2]) * rn * np.cos(lat0)
    gnss_dt = np.median(np.diff(gnss_out[:, 0]))
    speed = np.hypot(np.gradient(north, gnss_out[:, 0]), np.gradient(east, gnss_out[:, 0]))
    a_long = np.gradient(_movmean(speed, max(3, 1.0 / gnss_dt)), gnss_out[:, 0])

    t = imu_out[:, 0]
    dt = np.diff(t, prepend=t[0] - np.median(np.diff(t)))
    rate = 1.0 / np.median(dt)
    f_x = _movmean(imu_out[:, 4] / dt, rate)     # ~1s 平滑, 压掉振动
    f_y = _movmean(imu_out[:, 5] / dt, rate)
    w_z = _movmean(imu_out[:, 3] / dt, rate)

    a_long_i = np.interp(t, gnss_out[:, 0], a_long)
    speed_i = np.interp(t, gnss_out[:, 0], speed)
    m = speed_i > vmin
    if m.sum() < 200:
        return None, None, int(m.sum())

    a_cent = (speed_i * w_z)[m]
    orig = _corr(f_x[m], a_long_i[m]) + _corr(f_y[m], a_cent)
    swap = _corr(f_y[m], a_long_i[m]) + _corr(f_x[m], a_cent)
    return orig, swap, int(m.sum())


def build_pseudo_gnss(truth, args):
    """
    record 里没有 best_pose 时的回退方案: 拿 localization 的位置当位置观测喂给 KF-GINS。
    注意这不是 GNSS —— 它是激光/地图定位的输出, 和 truth.nav 同源,
    所以只能用来验证流程和 IMU 数据, 不能用来评估 KF-GINS 的定位精度。
    """
    step = max(1, int(round((1.0 / args.pseudo_gnss_rate) /
                            max(np.median(np.diff(truth[:, 1])), 1e-6))))
    sel = truth[::step]
    std = np.full((len(sel), 3), args.pseudo_gnss_std)
    return np.column_stack([sel[:, 1], sel[:, 2], sel[:, 3], sel[:, 4], std])


def build_truth(pose, offset, args):
    """localization pose -> KF-GINS .nav 格式(11 列)"""
    import utm

    t = pose[:, 0]
    east = pose[:, 1] + offset[0]
    north = pose[:, 2] + offset[1]
    height = pose[:, 3] + offset[2] + args.height_offset

    lat = np.empty(len(t))
    lon = np.empty(len(t))
    zone = int((args.utm_zone))
    for i in range(len(t)):
        lat[i], lon[i] = utm.to_latlon(east[i], north[i], zone, northern=args.utm_north)

    # 速度: 局部地图系与 ENU 对齐，差分后转 NED
    v_e = central_diff(t, east)
    v_n = central_diff(t, north)
    v_d = -central_diff(t, height)

    roll, pitch, yaw = enu_flu_to_ned_frd(pose[:, 4:8])
    yaw = np.mod(yaw * R2D, 360.0)

    week, sow = unix2gps(t, args.leap_seconds)
    return np.column_stack([week, sow, lat, lon, height, v_n, v_e, v_d,
                            roll * R2D, pitch * R2D, yaw])


def estimate_imu_noise(imu, dt_nominal):
    """
    用相邻采样的差分估计白噪声水平(行车振动会让结果偏保守，作为初值够用)。
      ARW [deg/sqrt(hr)] = sigma_gyr * sqrt(dt) * R2D * 60
      VRW [m/s/sqrt(hr)] = sigma_acc * sqrt(dt) * 60
    """
    sigma_gyr = np.std(np.diff(imu[:, 1:4], axis=0), axis=0) / math.sqrt(2.0)
    sigma_acc = np.std(np.diff(imu[:, 4:7], axis=0), axis=0) / math.sqrt(2.0)
    arw = sigma_gyr * math.sqrt(dt_nominal) * R2D * 60.0
    vrw = sigma_acc * math.sqrt(dt_nominal) * 60.0
    return np.clip(arw, 0.05, 5.0), np.clip(vrw, 0.02, 5.0)


def initial_state(imu_sow, gnss_out, truth, args):
    """
    取处理起点时刻的位置/速度/姿态作为 KF-GINS 初值。
    有 localization 参考轨迹就用它(姿态更可靠)，否则只用 GNSS 位置、姿态置零。
    """
    start = max(imu_sow[0], gnss_out[0, 0]) + args.align_skip

    if truth is not None and len(truth):
        idx = int(np.argmin(np.abs(truth[:, 1] - start)))
        row = truth[idx]
        start = max(start, row[1])
        return start, dict(pos=[row[2], row[3], row[4]],
                           vel=[row[5], row[6], row[7]],
                           att=[row[8], row[9], row[10]],
                           source="localization pose @ sow=%.3f" % row[1])

    idx = int(np.argmin(np.abs(gnss_out[:, 0] - start)))
    row = gnss_out[idx]
    return start, dict(pos=[row[1], row[2], row[3]], vel=[0.0, 0.0, 0.0], att=[0.0, 0.0, 0.0],
                       source="best_pose @ sow=%.3f (姿态未知, 需手工填写 initatt!)" % row[0])


YAML_TEMPLATE = """# KF-GINS configuration —— 由 apollo_record2kfgins.py 自动生成
# 数据来源: {src}
# 初始状态来源: {init_src}
# 加速度计轴向: {accel_note}

imupath: "{imupath}"
gnsspath: "{gnsspath}"
outputpath: "{outputpath}"

# IMU 文件列数(只用前 7 列)
imudatalen: 7
# IMU 标称频率 [Hz]
imudatarate: {imurate}

# 处理时间段 [GPS 周内秒]，endtime 为 -1 表示处理到文件结束
starttime: {starttime:.3f}
endtime: {endtime}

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
initposstd: [ {posstd[0]:.3f}, {posstd[1]:.3f}, {posstd[2]:.3f} ]      # [m] N/E/D
initvelstd: [ 0.1, 0.1, 0.1 ]                                          # [m/s]
initattstd: [ {attstd[0]:.2f}, {attstd[1]:.2f}, {attstd[2]:.2f} ]      # [deg] roll/pitch/yaw

# IMU 噪声参数
# arw/vrw 由数据的高频差分估计(含行车振动，偏保守)；零偏/比例因子按 MEMS 量级给的经验值，
# 如果知道 IMU 的真实指标，请按手册修改。
imunoise:
  arw: [{arw[0]:.4f}, {arw[1]:.4f}, {arw[2]:.4f}]          # [deg/sqrt(hr)]
  vrw: [{vrw[0]:.4f}, {vrw[1]:.4f}, {vrw[2]:.4f}]          # [m/s/sqrt(hr)]
  gbstd: [{gbstd:.1f}, {gbstd:.1f}, {gbstd:.1f}]           # [deg/hr]
  abstd: [{abstd:.1f}, {abstd:.1f}, {abstd:.1f}]           # [mGal]
  gsstd: [1000.0, 1000.0, 1000.0]                          # [ppm]
  asstd: [1000.0, 1000.0, 1000.0]                          # [ppm]
  corrtime: 1.0                                            # [hr]

# GNSS 天线杆臂(天线相位中心在 IMU 前-右-下系中的位置) [m]
# 未知时填 0，如果车上实测过请改成真实值，杆臂错了会直接体现为位置偏差和航向耦合误差。
antlever: [ {lever[0]:.3f}, {lever[1]:.3f}, {lever[2]:.3f} ]
"""


def main():

    # /home/tyjt004/liunao/nas/data-captured/road_data/fulu/WL_CG7797_clip_20260723_fulu2/master

    parser = argparse.ArgumentParser(
        description="Apollo cyber record -> KF-GINS 输入数据",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("-i", "--input", required=True,
                        help="record 所在目录，或单个 record 文件")
    parser.add_argument("-o", "--output", default=None,
                        help="输出目录，默认 <输入目录>_kfgins")
    parser.add_argument("--pattern", default="*",
                        help="输入目录下的文件通配，用来只挑一部分 record，比如 'master.0000[01].*'")
    parser.add_argument("--leap-seconds", type=float, default=18.0,
                        help="GPS 与 UTC 的跳秒差(2017 年以来为 18)")
    parser.add_argument("--imu-rate", type=float, default=None,
                        help="IMU 标称频率，默认由数据中位数间隔推断")
    parser.add_argument("--max-imu-gap", type=float, default=0.1,
                        help="超过该值的采样间隔视为丢包并剔除 [s]")
    parser.add_argument("--max-gnss-std", type=float, default=5.0,
                        help="标准差超过该值的 GNSS 历元被剔除 [m]")
    parser.add_argument("--min-gnss-std", type=float, default=0.01,
                        help="GNSS 标准差下限，防止量测权过大 [m]")
    parser.add_argument("--gnss-decimate", type=int, default=1,
                        help="GNSS 抽稀间隔，比如 10 表示 10Hz 降到 1Hz")
    parser.add_argument("--height-offset", type=float, default=0.0,
                        help="高程改正(best_pose 的 height_msl 若不是椭球高，用它补大地水准面差距) [m]")
    parser.add_argument("--align-skip", type=float, default=0.0,
                        help="起点往后推的秒数，可跳过开头不稳定的一段 [s]")
    parser.add_argument("--antlever", type=float, nargs=3, default=[0.0, 0.0, 0.0],
                        metavar=("X", "Y", "Z"),
                        help="GNSS 天线杆臂初值，IMU 前-右-下系 [m]；也可以直接改生成的 kf-gins.yaml")
    parser.add_argument("--no-yaml", action="store_true",
                        help="不生成/不覆盖 kf-gins.yaml，保留已经手工调过的配置")
    parser.add_argument("--utm-zone", type=int, default=None,
                        help="生成参考轨迹用的 UTM 带号，默认按 GNSS 经度自动计算")
    parser.add_argument("--utm-south", dest="utm_north", action="store_false",
                        help="位于南半球")
    parser.add_argument("--map-utm-offset", type=float, nargs=3, default=None,
                        metavar=("X", "Y", "Z"),
                        help="局部地图原点的 UTM 坐标(如 local_utm.yaml 里的 local_utm_offset)。"
                             "record 里没有 odometry 时必须给，否则无法把局部坐标还原成经纬度")
    parser.add_argument("--pseudo-gnss", action="store_true",
                        help="record 里没有 best_pose 时，用 localization 位置当位置观测生成 GNSS 文件。"
                             "它与 truth.nav 同源，只能验证流程，不能评估定位精度")
    parser.add_argument("--pseudo-gnss-rate", type=float, default=10.0,
                        help="伪 GNSS 输出频率 [Hz]")
    parser.add_argument("--pseudo-gnss-std", type=float, default=0.1,
                        help="伪 GNSS 位置标准差 [m]")
    parser.add_argument("--gbstd", type=float, default=50.0, help="陀螺零偏不稳定性 [deg/hr]")
    parser.add_argument("--abstd", type=float, default=250.0, help="加计零偏不稳定性 [mGal]")
    parser.add_argument("--accel-axes", choices=["keep", "auto", "swap"], default="keep",
                        help="IMU x/y 轴处理(加计和陀螺一起)。默认 keep=原样写入，不改数据，"
                             "只做自检并把结论打出来。"
                             "auto=按自检结论自动对调, swap=强制对调。"
                             "注意这批车的 apollo gnss/imu 是 右-前-下，不对调的话 KF-GINS 航向会发散")
    parser.add_argument("--no-truth", action="store_true",
                        help="不生成 truth.nav 参考轨迹")
    parser.set_defaults(utm_north=True)
    args = parser.parse_args()

    # ---------------- 找 record 文件
    # 文件名不一定带 .record(比如 master.00000.20260625094653)，先按 .record 找，找不到就取目录下所有文件
    if os.path.isdir(args.input):
        allfiles = sorted(f for f in glob.glob(os.path.join(args.input, args.pattern))
                          if os.path.isfile(f))
        files = [f for f in allfiles if ".record" in os.path.basename(f)] or allfiles
    else:
        files = [args.input]
    if not files:
        print("在 %s 下没找到 record 文件" % args.input)
        return 1

    outdir = args.output or (os.path.normpath(args.input).rstrip("/") + "_kfgins")
    os.makedirs(outdir, exist_ok=True)

    print("读取 %d 个 record 文件 (只读 imu / best_pose / localization 三个话题):" % len(files),
          flush=True)
    imu, gnss, pose = read_records(files, want_pose=not args.no_truth)
    print("\n合计: IMU %d 帧, best_pose %d 帧, localization %d 帧" % (len(imu), len(gnss), len(pose)))
    if len(imu) < 2:
        print("IMU 数据太少，无法转换")
        return 1
    if len(gnss) < 2 and not args.pseudo_gnss:
        print("\nrecord 里没有 %s，KF-GINS 没有位置观测就跑不了。" % GNSS_TOPIC)
        print("如果只想用 localization 的位置当观测源验证流程，加 --pseudo-gnss "
              "(还需要 --map-utm-offset 指定地图原点)")
        return 1

    # ---------------- IMU
    dt_nominal = float(np.median(np.diff(imu[:, 0])))
    imu_rate = args.imu_rate or round(1.0 / dt_nominal)
    print("\nIMU: 中位采样间隔 %.5f s -> 标称 %g Hz, 实际平均 %.2f Hz"
          % (dt_nominal, imu_rate, (len(imu) - 1) / (imu[-1, 0] - imu[0, 0])))
    imu_out, dt_used = build_imu(imu, args)

    # ---------------- 局部地图系 -> UTM
    if args.utm_zone is None:
        args.utm_zone = int((gnss[0, 2] + 180.0) / 6.0) + 1 if len(gnss) else 51
        if not len(gnss):
            print("\n未指定 --utm-zone，按 %d 带处理（带号错了只影响绝对经纬度，"
                  "对相对轨迹和滤波基本无影响）" % args.utm_zone)

    offset = None
    if len(pose):
        if len(gnss):
            offset, resid = estimate_map_to_utm(pose, gnss, args.utm_zone, args.utm_north)
            if offset is not None and np.any(resid > 2.0):
                print("\n局部地图系与 UTM 的平移标定残差过大 %s，不可信" % np.round(resid, 3))
                offset = None
            elif offset is not None:
                print("\n地图原点 UTM(zone %d) = (%.3f, %.3f, %.3f)，由 best_pose 标定，残差 std = %s"
                      % (args.utm_zone, offset[0], offset[1], offset[2], np.round(resid, 3)))
        if offset is None and args.map_utm_offset is not None:
            offset = np.array(args.map_utm_offset)
            print("\n地图原点 UTM(zone %d) = (%.3f, %.3f, %.3f)，由 --map-utm-offset 指定"
                  % (args.utm_zone, offset[0], offset[1], offset[2]))

    # ---------------- 参考轨迹
    truth = None
    if not args.no_truth and len(pose) and offset is not None:
        truth = build_truth(pose, offset, args)
        print("参考轨迹: %d 个历元" % len(truth))
    elif not args.no_truth and len(pose):
        print("\n无法把局部地图坐标还原成经纬度，跳过 truth.nav")

    # ---------------- GNSS
    print("\nGNSS:")
    if len(gnss) >= 2:
        gnss_out = build_gnss(gnss, args)
    else:
        if truth is None:
            print("  --pseudo-gnss 需要参考轨迹，但参考轨迹没能生成")
            return 1
        gnss_out = build_pseudo_gnss(truth, args)
        print("  ！用 localization 位置代替 GNSS（std %.2f m），"
              "它与 truth.nav 同源，只能验证流程" % args.pseudo_gnss_std)
    print("  保留 %d 个历元, 平均 %.2f Hz"
          % (len(gnss_out), (len(gnss_out) - 1) / (gnss_out[-1, 0] - gnss_out[0, 0])))

    # ---------------- 加速度计轴向自检
    print("\nIMU 轴向自检:")
    orig, swap, nsample = check_accel_axes(imu_out, gnss_out)
    do_swap = args.accel_axes == "swap"
    if orig is None:
        print("  行驶样本不足(%d)，无法判定；按 --accel-axes=%s 处理" % (nsample, args.accel_axes))
    else:
        print("  原样 f_x~纵向a & f_y~向心a 得分 %+.3f | 交换后得分 %+.3f (样本 %d, 满分 2)"
              % (orig, swap, nsample))
        if swap > orig + 0.3:
            print("  -> 自检结论: IMU 是 右-前-下，x/y 需要对调")
            if args.accel_axes == "auto":
                do_swap = True
            elif not do_swap:
                print("     当前 --accel-axes=keep，按原样写入不做修正；"
                      "KF-GINS 跑这份数据航向会发散，要修正请加 --accel-axes swap")
        elif orig > swap + 0.3:
            print("  -> 自检结论: 轴向正常，无需对调")
        else:
            print("  -> 自检结论: 两者接近，判不出来（车速太低时会这样）")
    if do_swap:
        # 加计和陀螺一起换。只换加计的话，两个敏感器的三轴就成了镜像关系，物理上不成立；
        # 一起换才是一个正常旋转(实际是整个 IMU 为 右-前-上，驱动只把 z 取反没换 x/y)。
        # 实测也支持: 只换加计 vs 两个都换, roll/pitch 误差 0.83/0.76 -> 0.05/0.24 deg。
        imu_out[:, [4, 5]] = imu_out[:, [5, 4]]
        imu_out[:, [1, 2]] = imu_out[:, [2, 1]]
        print("  已交换加速度计和陀螺的 x/y")
    accel_note = "已交换 x/y (加计+陀螺)" if do_swap else "原样"

    # ---------------- 初值与噪声
    starttime, init = initial_state(imu_out[:, 0], gnss_out, truth, args)
    arw, vrw = estimate_imu_noise(imu, dt_nominal)
    if do_swap:
        arw[[0, 1]] = arw[[1, 0]]
        vrw[[0, 1]] = vrw[[1, 0]]
    idx = int(np.argmin(np.abs(gnss_out[:, 0] - starttime)))
    posstd = np.maximum(gnss_out[idx, 4:7], 0.05)
    attstd = [1.0, 1.0, 2.0] if truth is not None else [5.0, 5.0, 30.0]

    # ---------------- 落盘
    imupath = os.path.join(outdir, "IMU.txt")
    gnsspath = os.path.join(outdir, "GNSS-RTK.txt")
    np.savetxt(imupath, imu_out, fmt="%.9f %.12f %.12f %.12f %.12f %.12f %.12f")
    np.savetxt(gnsspath, gnss_out, fmt="%.3f %.10f %.10f %.4f %.4f %.4f %.4f")
    if truth is not None:
        np.savetxt(os.path.join(outdir, "truth.nav"), truth,
                   fmt="%.0f %.3f %.10f %.10f %.4f %.4f %.4f %.4f %.6f %.6f %.6f")

    yamlpath = os.path.join(outdir, "kf-gins.yaml")
    if args.no_yaml and os.path.exists(yamlpath):
        print("\n已存在 kf-gins.yaml，按 --no-yaml 要求保留不覆盖")
    else:
        with open(yamlpath, "w") as fp:
            fp.write(YAML_TEMPLATE.format(
                src=os.path.abspath(args.input), init_src=init["source"], accel_note=accel_note,
                imupath=os.path.abspath(imupath), gnsspath=os.path.abspath(gnsspath),
                outputpath=os.path.abspath(outdir), imurate=int(imu_rate),
                starttime=starttime, endtime=-1,
                pos=init["pos"], vel=init["vel"], att=init["att"],
                posstd=posstd, attstd=attstd, arw=arw, vrw=vrw,
                gbstd=args.gbstd, abstd=args.abstd, lever=args.antlever))

    print("\n完成，输出目录: %s" % os.path.abspath(outdir))
    print("  IMU.txt       %7d 行   周内秒 %.3f ~ %.3f" % (len(imu_out), imu_out[0, 0], imu_out[-1, 0]))
    print("  GNSS-RTK.txt  %7d 行   周内秒 %.3f ~ %.3f" % (len(gnss_out), gnss_out[0, 0], gnss_out[-1, 0]))
    if truth is not None:
        print("  truth.nav     %7d 行" % len(truth))
    print("  kf-gins.yaml  初值来自 %s" % init["source"])
    print("\n运行:  ./bin/KF-GINS %s" % os.path.abspath(yamlpath))
    return 0


if __name__ == "__main__":
    sys.exit(main())
