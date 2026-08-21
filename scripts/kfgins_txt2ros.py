#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把 KF-GINS 的文本数据集(IMU.txt + GNSS-RTK.txt)回放成 ROS 话题, 用来测 kf_gins_ros 节点。

为什么需要它: ROS 节点收的是 sensor_msgs/Imu(角速度 + 比力)和 sensor_msgs/NavSatFix,
而数据集里存的是**增量**(dtheta, dvel)和纬经高。没有 bag 的时候, 这个脚本就是唯一
能把同一份数据同时喂给离线 bin/KF-GINS 和在线节点、逐点对账的办法。

对账要点(想让两边结果完全一致时):
  * 节点要用 _imu_integration:=rectangle。脚本发的角速度是 dtheta/dt 反算出来的,
    节点再乘回同一个 dt, 矩形积分能把原始增量原封不动还原; 默认的梯形积分会做一次
    半采样的平滑, 结果只是接近而不是相同。
  * 节点要用 _imu_frame:=frd。数据集里已经是前右下, 不需要再转。
  * 节点要用 _align_mode:=config, 并指向同一份 yaml, 这样初始状态和离线完全一样。

用法:
    rosrun kf_gins_ros ...        # 先起节点
    python3 scripts/kfgins_txt2ros.py \
        --imu  dataset/fulu_gnss_imu/IMU.txt \
        --gnss dataset/fulu_gnss_imu/GNSS-RTK.txt \
        --speed 10

时间戳用的是文件里的 GPS 周内秒, 直接塞进 header.stamp。它不是 UTC, 所以 rviz 之类
按墙上时间显示的东西会觉得奇怪, 但节点只用它做前后时序, 不受影响。
"""

import argparse
import bisect
import math
import sys
import time

import numpy as np

try:
    import rospy
    from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
except ImportError:
    sys.exit("需要先 source ROS 环境: source /opt/ros/noetic/setup.bash")


def load_imu(path, start, end, rate):
    """读 IMU.txt: time dtheta(3) dvel(3), 增量形式。返回 (time, dt, gyr, acc)，gyr/acc 是速率。"""
    a = np.loadtxt(path, usecols=range(7))
    t = a[:, 0]
    m = (t >= start) & (t <= end)
    # 多留一帧: 节点要靠第一帧构造 dt, 那一帧本身不会被滤波
    # keep one extra leading sample: the node needs it to form the first dt and does not filter it
    idx = np.flatnonzero(m)
    if len(idx) == 0:
        sys.exit("IMU 文件里没有落在 [%f, %f] 的数据" % (start, end))
    lo = max(0, idx[0] - 1)
    a = a[lo:idx[-1] + 1]

    t = a[:, 0]
    dt = np.diff(t, prepend=t[0] - 1.0 / rate)
    # 文件里存在时间戳空洞, 那几帧的 dt 不可信; 节点会自己按 imumaxgap 判出来并跳过,
    # 这里照原样发, 不做任何修补
    # the file has timestamp gaps; the node detects them via imumaxgap and skips those epochs,
    # so publish them as they are without patching
    gyr = a[:, 1:4] / dt[:, None]
    acc = a[:, 4:7] / dt[:, None]
    return t, dt, gyr, acc


def load_gnss(path, start, end):
    """读 GNSS-RTK.txt: time lat lon h std_n std_e std_d, 纬经是度。"""
    a = np.loadtxt(path, usecols=range(7))
    t = a[:, 0]
    a = a[(t >= start) & (t <= end)]
    if len(a) == 0:
        sys.exit("GNSS 文件里没有落在 [%f, %f] 的数据" % (start, end))
    return a


def main():
    p = argparse.ArgumentParser(description="把 KF-GINS 文本数据集回放成 ROS 话题")
    p.add_argument("--imu", required=True, help="IMU.txt, 增量形式 7 列")
    p.add_argument("--gnss", required=True, help="GNSS-RTK.txt, 7 列")
    p.add_argument("--imu-topic", default="/imu/data")
    p.add_argument("--gnss-topic", default="/gnss/fix")
    p.add_argument("--frame-id", default="imu_link")
    p.add_argument("--rate", type=float, default=200.0, help="IMU 标称频率, 只用于第一帧的 dt [Hz]")
    p.add_argument("--start", type=float, default=-1e18, help="起始 GPS 周内秒")
    p.add_argument("--end", type=float, default=1e18, help="结束 GPS 周内秒")
    p.add_argument("--speed", type=float, default=10.0,
                   help="回放倍速, 相对数据时间。0 表示不限速(小心把节点的回调队列冲掉)")
    p.add_argument("--wait", type=float, default=1.0, help="发数据前先等几秒, 让订阅建立")
    args = p.parse_args()

    rospy.init_node("kfgins_txt2ros", anonymous=True)
    imu_pub = rospy.Publisher(args.imu_topic, Imu, queue_size=2000)
    gnss_pub = rospy.Publisher(args.gnss_topic, NavSatFix, queue_size=200)

    t, dt, gyr, acc = load_imu(args.imu, args.start, args.end, args.rate)
    gnss = load_gnss(args.gnss, args.start, args.end)
    print("IMU  %d 帧, %.3f ~ %.3f s (%.1f Hz 平均)" % (len(t), t[0], t[-1], (len(t) - 1) / (t[-1] - t[0])))
    print("GNSS %d 帧, %.3f ~ %.3f s" % (len(gnss), gnss[0, 0], gnss[-1, 0]))

    time.sleep(args.wait)

    # 按时间戳归并两路数据, 保证节点收到的顺序就是时间顺序 —— 迟到的观测滤波器没法回退,
    # 只能丢, 所以回放必须严格有序
    # merge both streams by timestamp: the filter cannot roll back, so a late measurement can only
    # be dropped, which makes strict ordering a requirement for the replay
    events = [(t[i], 0, i) for i in range(len(t))] + [(gnss[j, 0], 1, j) for j in range(len(gnss))]
    events.sort(key=lambda e: (e[0], e[1]))

    t0_data = events[0][0]
    t0_wall = time.time()
    n_imu = n_gnss = 0

    for stamp, kind, i in events:
        if rospy.is_shutdown():
            break
        if args.speed > 0:
            target = (stamp - t0_data) / args.speed
            lag = target - (time.time() - t0_wall)
            if lag > 0:
                time.sleep(lag)

        if kind == 0:
            m = Imu()
            m.header.stamp = rospy.Time.from_sec(stamp)
            m.header.frame_id = args.frame_id
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyr[i]
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc[i]
            imu_pub.publish(m)
            n_imu += 1
        else:
            row = gnss[i]
            m = NavSatFix()
            m.header.stamp = rospy.Time.from_sec(stamp)
            m.header.frame_id = args.frame_id
            m.status.status = NavSatStatus.STATUS_FIX
            m.status.service = NavSatStatus.SERVICE_GPS
            m.latitude, m.longitude, m.altitude = row[1], row[2], row[3]
            # NavSatFix 的协方差固定是 ENU 行主序, 文件里的顺序是北东地, 别抄错
            # the NavSatFix covariance is row-major ENU while the file is north-east-down
            m.position_covariance = [0.0] * 9
            m.position_covariance[0] = row[5] ** 2  # E
            m.position_covariance[4] = row[4] ** 2  # N
            m.position_covariance[8] = row[6] ** 2  # U
            m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            gnss_pub.publish(m)
            n_gnss += 1

        if n_imu % 20000 == 0 and kind == 0:
            print("  已发 %d IMU / %d GNSS, 数据时间 %.1f s" % (n_imu, n_gnss, stamp - t0_data))

    print("回放结束: %d IMU, %d GNSS, 墙上时间 %.1f s" % (n_imu, n_gnss, time.time() - t0_wall))


if __name__ == "__main__":
    main()
