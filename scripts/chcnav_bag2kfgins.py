#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把 ROS1 bag 里 CHCNAV 组合导航板卡的 /chcnav/devpvt (chcnav/hcinspvatzcb) 转成 KF-GINS 的输入。

和 apollo_bag2kfgins.py 最大的不同: **一个话题就把三个角色全包了**。
hcinspvatzcb 是板卡的完整组合导航输出，同时含有

    raw/vehicle_angular_velocity + linear_acceleration   -> IMU.txt      (100 Hz)
    latitude/longitude/altitude  + position_stdev        -> GNSS-RTK.txt (抽稀后)
    latitude/longitude/altitude/enu_velocity/roll pitch yaw -> truth.nav (100 Hz)

================================================================================
先说清楚这份数据能评估什么、不能评估什么
================================================================================
观测和"真值"是**同一台板卡、同一个解**。所以 truth.nav 不是独立参考:
KF-GINS 只是在用 CHC 自己的 IMU 去重算 CHC 自己已经算过的东西。
拿它算出来的"位置误差"衡量的是"KF-GINS 和 CHC 组合解的一致性"，不是绝对精度 ——
CHC 解本身错了多少，这个数字一点也看不出来。

这个坑 apollo_bag2kfgins.py 的文件头也记过一次(当时是 DJI RTK 同时当观测和真值，
位置误差恒等于 7 cm，惯导侧的任何改进都看不出来)。这里更彻底: 连接收机都是同一个。

它仍然是有用的:
  * 调 KF-GINS 本身(滤波参数、ZUPT/NHC、代码改动有没有把事情弄坏)——一致性就够了;
  * 把 CHC 解当参考去评估**别的**管线(LIO/LIVO)，那时 CHC 是独立的;
  * 拿板卡的原始 IMU 喂给别的算法。
要真做绝对精度评估，得再引入一路独立的高精度参考(另一台 RTK / 事后差分解)。

脚本会在开头把这段话再打印一遍，别忽略。

================================================================================
七个坑，全部在这份 bag (id4_2026-04-08-14-36-00_3.bag) 上实测验过。
换数据时脚本会把每一项重新验一遍并打印，不要凭这里的结论直接用。
================================================================================

1) 时间基准直接用 msg.second，别碰 header.stamp，更别碰 bag 记录时间
   msg 自带 (week, second, leaps)，second 就是 GPS 周内秒 —— 正是 KF-GINS 要的时间。
   实测 header.stamp == week*604800 + 315964800 + second - leaps 精确成立(残差 <1 ms)，
   也就是 header.stamp 打的是正确的 UTC；但**bag 记录时间比它早 36.00 s**，
   录包那台机器的系统时钟是错的。
   所以: 用 msg.second，闰秒不用猜(msg.leaps 直接给)，录包机时钟错了也不影响。
   脚本会把这三者的关系重新验一遍，任一项不成立就报警。

2) 加速度单位是 g，而且分母是**标准重力 9.80665**，不是当地重力
   raw_acceleration 静止时约 1.0，是 g。但到底除的是哪个 g 很要紧: 当地重力
   9.7943 m/s^2 和标准重力 9.80665 差 0.0129 m/s^2 = 1290 mGal，
   填错了就等于给加计塞进一个 1290 mGal 的常值零偏(abstd 默认才 250)。
   判据不用找静止段: msg 同时给了 vehicle_linear_acceleration 和
   ..._without_g，两者之差**就是板卡自己用的重力矢量**。实测其模长 0.99870，
   0.99870 * 9.80665 = 9.7943 = 当地重力 -> 板卡除的是标准重力。
   脚本按 scale = 当地重力 / |with_g - without_g| 反算，自动适应，并和 9.80665 对账。

3) 车体系是 右-前-上 (RFU)，不是前右下
   vehicle_linear_velocity = (0.052, 6.184, -0.125) 而 speed = 6.185 -> y 是前向;
   vehicle_linear_acceleration.z = +1.069 g(含重力，静止时比力朝上) -> z 是上。
   转 KF-GINS 的前右下: v_frd = [[0,1,0],[1,0,0],[0,0,-1]] @ v_rfu。
   脚本用 enu_velocity 和 vehicle_linear_velocity 交叉验这个置换(实测残差 ~0.01 m/s)。

4) 航向要用 heading2，不能用 yaw
   msg 里 yaw 是"逆时针为正"的 [-180,180]，heading2 是"顺时针为正"的 [0,360]，
   实测 yaw + heading2 = 359.99 ~ 360.00，是同一个量的两种符号约定。
   KF-GINS 的航向是 NED 下从北顺时针，所以 **yaw_kfgins = heading2**。
   roll/pitch 直接用，不需要翻符号 —— 用第 2 条那个重力矢量验过:
   由 (roll,pitch) 算出的机体系上方向 (sinθ, -sinφcosθ, -cosφcosθ)
   和实测的 (0.0007, -0.0178, -0.99988) 一致到 1e-4。
   脚本会把 4 种符号组合都试一遍，选残差最小的并打印，不一致就报警。

5) 长间隔必须切碎，否则 KF-GINS 会把增量除错
   ImuFileLoader::next() 里有一句
       if (dt < 0.1) imu_.dt = dt;  else imu_.dt = dt_;   // dt_ = 1/imudatarate
   dt >= 0.1 s 的那一帧，dt 会被**悄悄换成标称值**，而 dvel 是按真实 0.5 s 攒的 ——
   accel = dvel/dt 会瞬间放大 50 倍。
   所以本脚本把任何超过 --max-step (默认 0.05 s) 的间隔线性拆成多个子步，
   增量按比例分摊(梯形积分对线性插值是精确的，拆完总量不变)。

6) 100 Hz 名义速率，实测有效只有 ~94 Hz，还有 1 ms 时间戳量化
   msg.second 严格落在 1 ms 网格上(残差 ~100 ns)，单步 dt 因此有 ±10% 的抖动;
   同时约 6% 的 100 Hz 时隙是空的(持续性丢帧，不是突发)。
   这两条都不致命(本脚本从速率积分出增量，dt 用真实时间戳，是自洽的)，
   但它意味着协方差传播 Phi=I+F*dt / Qd 每步有 ±10% 误差 ——
   **所以不要照实测噪声去收紧 imunoise，配置里偏大的 Q 正好吸收这部分**。
   脚本会把丢帧率、量化、最大间隔全部统计出来。

7) 杆臂必须填 0，不要拿 ins2gnss_vector 当 antlever —— 已用 A/B 实测定案
   msg 给了 ins2gnss_vector(设备->天线，车体系)，换到前右下是 (0.397, -0.466, -0.548)。
   但送进滤波的 lat/lon/alt 是 stat[0]=2 的**组合导航解**，不是天线处的原始定位，
   板卡的输出点在哪(设备原点? 后轮中心? msg 还给了 gnss2body_vector)光看 msg 定义判不出来。
   跑了个对照(同一份 IMU.txt/GNSS-RTK.txt，只改 antlever，这段数据含一个 90 度转弯):
       antlever=[0,0,0]        水平RMS 0.0120 m  最大 0.0595 m
       用 ins2gnss_vector      水平RMS 0.6036 m  最大 0.7189 m     <-- 差 50 倍
   偏差量正好是杆臂水平模长(0.61 m)，**说明板卡输出的位置就在设备原点**。
   所以默认 antlever=[0,0,0]。--antlever-from-msg 只是留给"输出点确实在天线"的板卡配置，
   换数据时请照上面的办法重新 A/B 一次再决定 —— 这个量单靠看配置猜不出来，
   而且纯垂向分量在只有位置观测时几乎不可观(会被当成常值高程偏差吸收)、错了也报不出来。

8) 车上标定的 INS 外参文件里 vehicle_coordinate_system 那行是**错的**，别照它读
   /media/tyjt/Elements/id4/small72/calib/extrinsics/8_cgi830_2_vehicle_Extrinsics.yaml:
       vehicle_coordinate_system: right(x)-front(y)-up(z)     <-- 这行不可信
       r_quaternion_wxyz: [0.707107, 0, 0, -0.707107]         (绕Z -90 deg)
       t_metric_xyz:      [-0.155, 0.0, 1.149]
   文件名是 *_2_vehicle, 所以旋转方向是 p_vehicle = R @ p_sensor。两种读法只有一种活:
     (a) 车体真是右前上 -> 推出传感器 x=后 y=右 z=上,
         即传感器 y 轴指向**右侧** —— 与实测矛盾(用 enu_velocity 验, y=前向残差 0.0005 m/s,
         "x前y右"这个备选是 8.69 m/s), 差 4 个数量级, 排除;
     (b) 车体是前左上(x=车头) -> 推出传感器 **x=右 y=前 z=上 = RFU**, 与实测一致。
   同一套标定里 0_hesai128_2_vehicle_Extrinsics.yaml 声明的就是 front(x)-left(y)-up(z),
   而且 INS 那份标定时间更早(2025_08_15 vs 2025_11_10)。所以 (b) 成立: **数值是前左上,
   那行标注过期了**。结论是本脚本的 P_RFU_FRD 假设正确, 不用改任何东西 —— 但这个坑值得
   反馈给做标定的人, 别人照那行读会把轴系搞错 90 度。

   t_metric_xyz **不是 antlever**, 两回事:
       antlever  = 天线相对 IMU  -> 实测应为 0(第 7 条)
       t_metric  = IMU 相对整车原点 = 后方 0.155 m / 横向居中 / 上方 1.149 m
   它的纵向分量 0.155 m 正是 KF-GINS 的 nhcoptions.lever(IMU 到瞬时转动中心的纵向距离),
   而 KF-GINS 的默认占位值是 1.5 m, 差 10 倍。用 --extrinsic 让脚本自动读出来填进去。
   独立佐证: 板卡自报的 ins2gnss_vector + gnss2body_vector 相加得 IMU->后轮中心
   前 0.121 / 右 0.034 m, 和标定的 0.155 / 0.000 差 3.4 cm(垂向差 24.6 cm 是参考点不同:
   板卡说的是轮心, 标定原点在接地面附近)。两个完全独立的来源互相印证。

================================================================================
在 id4_2026-04-08-14-36-00_3.bag 上的实测结果 (124 s, 全程 RTK 固定解 + 一个 90 度转弯)
================================================================================
转换本身的三项独立校验:
    重力积分     sum(dvel_D)/span = -9.79368 vs 当地重力 -9.79438  -> 差 69 mGal
    陀螺积分     航向累加 +90.771 deg vs 参考 +90.856 deg          -> 差 0.085 deg (2.5 deg/h)
    纯航位推算   124 s 后速度误差 (-0.011, +0.076, -0.096) m/s，中位数 0.127 m/s;
                 未补的地球自转/牵连项理论上就是 2*Omega*v*t = 0.108 m/s，对得上
KF-GINS 跑完 (1 Hz 位置观测，观测 std 约 0.015 m) 对 CHC 组合解:
    位置 RMS 水平 0.0120 m (最大 0.0595)，速度 RMS 0.0230 m/s，姿态 RMS
    roll 0.113 / pitch 0.249 / yaw 0.379 deg
    加计前向零偏估到 5578 mGal —— 别当真: 0.25 deg 的俯仰误差就等于 4270 mGal 的
    重力泄漏，124 s 的动态不足以把"俯仰误差"和"前向加计零偏"分开，两者在互相顶。
再说一遍: 这些数字是 KF-GINS 与 CHC 组合解的一致性，不是绝对精度。
"""

import argparse
import math
import os
import re
import sys
import time

import numpy as np

D2R = math.pi / 180.0
R2D = 180.0 / math.pi
SECONDS_PER_WEEK = 604800.0
GPS_UNIX_OFFSET = 315964800.0
STANDARD_G = 9.80665

DEVPVT_TOPIC = "/chcnav/devpvt"

# 车体 右前上 -> KF-GINS 前右下。见文件头第 3 条。
P_RFU_FRD = np.array([[0.0, 1.0, 0.0],
                      [1.0, 0.0, 0.0],
                      [0.0, 0.0, -1.0]])

# msg.stat[0] / stat[1] 的含义，抄自 hcinspvatzcb.msg
STAT0 = {0: "初始化", 1: "卫导模式", 2: "组合导航模式", 3: "纯惯导模式"}
STAT1 = {0: "不定位不定向", 1: "单点定位定向", 2: "伪距差分定位定向", 3: "组合推算",
         4: "RTK稳定解定位定向", 5: "RTK浮点解定位定向", 6: "单点定位不定向",
         7: "伪距差分定位不定向", 8: "RTK稳定解定位不定向", 9: "RTK浮点解定位不定向"}

# 读出来的列布局。一个 numpy 数组走到底，比一堆并行 list 好调试。
C = dict(rec=0, stamp=1, week=2, sow=3, leaps=4,
         lat=5, lon=6, alt=7, und=8,
         pstd=9,                  # 9,10,11   lat/lon/alt 标准差 [m]
         roll=12, pitch=13, yaw=14, heading2=15,
         estd=16,                 # 16,17,18  roll/pitch/yaw 标准差 [deg]
         vel=19,                  # 19,20,21  enu_velocity e/n/u [m/s]
         vstd=22,                 # 22,23,24  enu 速度标准差 [m/s]
         vgyr=25,                 # 25,26,27  vehicle_angular_velocity [deg/s]
         vacc=28,                 # 28,29,30  vehicle_linear_acceleration (含g, 单位g)
         vaccng=31,               # 31,32,33  ..._without_g
         rgyr=34,                 # 34,35,36  raw_angular_velocity [deg/s]
         racc=37,                 # 37,38,39  raw_acceleration (含g, 单位g)
         vbody=40,                # 40,41,42  vehicle_linear_velocity 车体系 [m/s]
         stat0=43, stat1=44, ns=45, ns2=46, speed=47, hdop=48, age=49,
         lever=50,                # 50,51,52  ins2gnss_vector 车体系 [m]
         i2b=53,                  # 53,54,55  ins2body_angle 车体->设备 欧拉角 [deg]
         heading=56)              # 航迹角(速度方向) [deg]，和 heading2 之差就是蟹行角
NCOL = 57


def v3(v):
    return [v.x, v.y, v.z]


def rate_of(sow):
    if len(sow) < 2 or sow[-1] <= sow[0]:
        return 1.0
    return len(sow) / (sow[-1] - sow[0])


def local_gravity(lat_deg):
    s2 = math.sin(math.radians(lat_deg)) ** 2
    return 9.7803267715 * (1 + 0.0052790414 * s2 + 0.0000232718 * s2 * s2)


def euler2matrix(roll, pitch, yaw):
    """(roll,pitch,yaw) [rad] -> C_b^n。Z-Y-X，和 KF-GINS 的 Rotation::euler2matrix 一致。"""
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    sy, cy = math.sin(yaw), math.cos(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


# ---------------------------------------------------------------- 读 bag
def load_vehicle_extrinsic(path):
    """读 <id>_<sensor>_2_vehicle_Extrinsics.yaml。见文件头第 8 条。

    这不是标准 yaml: 开头有 '%YAML:1.0' 指令、矩阵带 '!!opencv-matrix' 标签，
    PyYAML 直接报错。所以用正则抠 'r_quaternion_wxyz'/'t_metric_xyz' 后面的 data: [...]。
    """
    try:
        text = open(path).read()
    except OSError:
        return None
    out = {}
    mm = re.search(r'vehicle_coordinate_system\s*:\s*(\S+)', text)
    out["declared"] = mm.group(1) if mm else None
    mm = re.search(r'sensor_name\s*:\s*(\S+)', text)
    out["sensor"] = mm.group(1) if mm else None
    for key, n in (("r_quaternion_wxyz", 4), ("t_metric_xyz", 3)):
        mm = re.search(key + r'.*?data\s*:\s*\[([^\]]*)\]', text, re.S)
        if not mm:
            return None
        vals = [float(x) for x in mm.group(1).replace('\n', ' ').split(',') if x.strip()]
        if len(vals) != n:
            return None
        out[key] = np.array(vals)
    return out


def verify_extrinsic(ext, axis_residual):
    """用车上标定的外参独立校验轴系假设，并反算 NHC 要的杆臂。见文件头第 8 条。

    文件名是 <sensor>_2_vehicle，所以旋转的方向是 p_vehicle = R @ p_sensor。
    返回 (nhc_lever, 传感器轴向是否符合 RFU)。
    """
    q, t = ext["r_quaternion_wxyz"], ext["t_metric_xyz"]
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    print("\n车上标定外参校验 (见文件头第 8 条):")
    print("  sensor=%s  文件头声明的车体系: %s" % (ext["sensor"], ext["declared"]))
    print("  四元数 wxyz = %s -> 绕Z %.2f deg" % (np.round(q, 6), math.degrees(2 * math.acos(min(abs(w), 1.0))) * np.sign(z or 1)))

    # 车体系取 前左上(x=车头): 这是 0_hesai128_2_vehicle 声明的、也是整车的约定。
    # 传感器各轴在车体系里的落点 -> 换成"前/右/下"的物理描述
    names = ("前", "左", "上")
    opp = {"前": "后", "左": "右", "上": "下"}
    got = []
    for k in range(3):
        v = R @ np.eye(3)[k]
        i = int(np.argmax(np.abs(v)))
        got.append(names[i] if v[i] > 0 else opp[names[i]])
    print("  按车体=前左上(x=车头)解读: 传感器 x=%s  y=%s  z=%s" % tuple(got))
    ok = (got[0] == "右" and got[1] == "前" and got[2] == "上")
    if ok:
        print("  -> 传感器是 **右前上(RFU)**，和本脚本的 P_RFU_FRD 假设一致。")
        print("     独立佐证: 用 enu_velocity 实测的轴系残差只有 %.4f m/s(备选 8.69)" % axis_residual)
    else:
        print("  [警告] 外参推出的传感器轴向是 %s，与本脚本假设的右前上不符！" % "".join(got))
        print("         先别信转换结果，把轴系重新定清楚。")
    if ext["declared"] and "right(x)-front(y)" in ext["declared"]:
        print("  [注意] 文件头写的是 %s(右前上)，但那样解读会要求传感器 y 轴指向**右侧**，" % ext["declared"])
        print("         和实测(y 是前向，残差 0.0005 vs 8.69 m/s)矛盾。同一套标定里")
        print("         0_hesai128_2_vehicle 声明的是 front(x)-left(y)-up(z)。")
        print("         => INS 那个文件的这行标注是过期/写错的，数值本身是前左上。值得反馈给标定的人。")

    # t = INS 在车体系(前左上)下的位置。纵向分量就是 IMU 到后轴(≈瞬时转动中心)的距离。
    lever = abs(float(t[0]))
    print("  平移 t=%s (前左上) -> INS 在车体原点 后方 %.3f m / 左侧 %.3f m / 上方 %.3f m"
          % (np.round(t, 4), -t[0] if t[0] < 0 else 0.0, t[1], t[2]))
    print("  => NHC 的 IMU->瞬时转动中心纵向距离 = %.3f m (KF-GINS 里那个 nhcoptions.lever)" % lever)
    print("     注意这**不是** antlever: antlever 是天线相对 IMU，实测应为 0(见第 7 条)；")
    print("     t 是 IMU 相对整车原点，两回事。")
    return lever, ok


def read_bag(path, topic, progress_every):
    """一次遍历只读 devpvt。同时记 bag 记录时间 —— 第 1 条要用它判断录包机时钟。"""
    try:
        import rosbag
    except ImportError:
        sys.exit("需要 ROS1 的 rosbag 模块，先 source /opt/ros/<distro>/setup.bash")
    if not os.path.isfile(path):
        sys.exit("bag 文件不存在: %s" % path)

    t0 = time.time()
    bag = rosbag.Bag(path, "r")
    info = bag.get_type_and_topic_info().topics
    if topic not in info:
        bag.close()
        sys.exit("bag 里没有 %s，实际有:\n  %s" % (topic, "\n  ".join(sorted(info))))
    total = info[topic].message_count
    print("读 bag: %s" % path)
    print("  %s  %d 条 (%s)" % (topic, total, info[topic].msg_type))
    print("  注意: bag 有 %.1f GB，只要一个 100 Hz 的小话题也得把所有 chunk 解压一遍，"
          "耐心等" % (os.path.getsize(path) / 1e9))

    out = np.zeros((total, NCOL))
    n = 0
    for _, m, rec in bag.read_messages(topics=[topic]):
        if n >= total:
            break
        r = out[n]
        r[C["rec"]] = rec.to_sec()
        r[C["stamp"]] = m.header.stamp.to_sec()
        r[C["week"]], r[C["sow"]], r[C["leaps"]] = m.week, m.second, m.leaps
        r[C["lat"]], r[C["lon"]], r[C["alt"]] = m.latitude, m.longitude, m.altitude
        r[C["und"]] = m.undulation
        r[C["pstd"]:C["pstd"] + 3] = m.position_stdev
        r[C["roll"]], r[C["pitch"]], r[C["yaw"]] = m.roll, m.pitch, m.yaw
        r[C["heading2"]] = m.heading2
        r[C["heading"]] = m.heading
        r[C["estd"]:C["estd"] + 3] = m.euler_stdev
        r[C["vel"]:C["vel"] + 3] = v3(m.enu_velocity)
        r[C["vstd"]:C["vstd"] + 3] = m.enu_velocity_stdev
        r[C["vgyr"]:C["vgyr"] + 3] = v3(m.vehicle_angular_velocity)
        r[C["vacc"]:C["vacc"] + 3] = v3(m.vehicle_linear_acceleration)
        r[C["vaccng"]:C["vaccng"] + 3] = v3(m.vehicle_linear_acceleration_without_g)
        r[C["rgyr"]:C["rgyr"] + 3] = v3(m.raw_angular_velocity)
        r[C["racc"]:C["racc"] + 3] = v3(m.raw_acceleration)
        r[C["vbody"]:C["vbody"] + 3] = v3(m.vehicle_linear_velocity)
        r[C["stat0"]], r[C["stat1"]] = m.stat[0], m.stat[1]
        r[C["ns"]], r[C["ns2"]] = m.ns, m.ns2
        r[C["speed"]], r[C["hdop"]], r[C["age"]] = m.speed, m.hdop, m.age
        r[C["lever"]:C["lever"] + 3] = v3(m.ins2gnss_vector)
        r[C["i2b"]:C["i2b"] + 3] = v3(m.ins2body_angle)
        n += 1
        if progress_every and n % progress_every == 0:
            el = time.time() - t0
            print("    %6d / %6d  (%4.1f%%, %.0f s, 预计还要 %.0f s)"
                  % (n, total, 100.0 * n / total, el, el * (total - n) / max(n, 1)))
    bag.close()
    out = out[:n]
    print("  读完 %d 条，用了 %.0f s" % (n, time.time() - t0))
    if n < 100:
        sys.exit("devpvt 只有 %d 条，太少" % n)
    out = out[np.argsort(out[:, C["sow"]])]
    return out


# ---------------------------------------------------------------- 时间
def resolve_time(a):
    """确认 msg.second 是 GPS 周内秒，并交叉验证 header.stamp / bag 记录时间。第 1 条。"""
    week = int(np.median(a[:, C["week"]]))
    leaps = int(np.median(a[:, C["leaps"]]))
    sow = a[:, C["sow"]].copy()

    print("\n时间基准 (见文件头第 1 条):")
    print("  msg 自报: week=%d  leaps=%d  周内秒 %.3f ~ %.3f (%.1f s)"
          % (week, leaps, sow[0], sow[-1], sow[-1] - sow[0]))
    if len(np.unique(a[:, C["week"]])) != 1:
        print("  [警告] week 在文件内不唯一: %s —— 可能跨周，检查是否需要处理翻周"
              % np.unique(a[:, C["week"]]).astype(int))
    if len(np.unique(a[:, C["leaps"]])) != 1:
        print("  [警告] leaps 在文件内不唯一: %s" % np.unique(a[:, C["leaps"]]).astype(int))

    utc_from_sow = week * SECONDS_PER_WEEK + GPS_UNIX_OFFSET + sow - leaps
    d_stamp = a[:, C["stamp"]] - utc_from_sow
    d_rec = a[:, C["rec"]] - utc_from_sow
    print("  header.stamp - (周内秒换算的UTC) : 中位数 %+.4f s, 标准差 %.4f s"
          % (np.median(d_stamp), np.std(d_stamp)))
    print("  bag记录时间  - (周内秒换算的UTC) : 中位数 %+.4f s, 标准差 %.4f s"
          % (np.median(d_rec), np.std(d_rec)))
    if abs(np.median(d_stamp)) < 0.05:
        print("  -> header.stamp 就是正确 UTC，(week, second, leaps) 自洽")
    else:
        print("  [警告] header.stamp 和周内秒换算差 %+.3f s，(week,second,leaps) 或 stamp 有一个不对"
              % np.median(d_stamp))
    if abs(np.median(d_rec)) > 0.5:
        print("  -> 录包机系统时钟偏了 %+.2f s。**不影响本脚本**，因为时间一律用 msg.second"
              % np.median(d_rec))
    return week, leaps, sow


def report_timestamp_quality(sow, nominal_rate):
    """时间戳质量体检。见文件头第 6 条。这些数字直接决定后面要不要切碎、噪声怎么填。"""
    dt = np.diff(sow)
    nom = 1.0 / nominal_rate if nominal_rate else float(np.median(dt))
    print("\n时间戳质量 (见文件头第 6 条):")
    print("  名义 %.1f Hz -> 标称 dt %.6f s;  实测均值 dt %.6f s -> **有效 %.2f Hz**"
          % (1.0 / nom, nom, dt.mean(), 1.0 / dt.mean()))
    print("  dt: 中位数 %.6f  最小 %.6f (%.2fx)  最大 %.6f (%.1fx)  标准差 %.1f us"
          % (np.median(dt), dt.min(), dt.min() / nom, dt.max(), dt.max() / nom, dt.std() * 1e6))
    if (dt <= 0).any():
        print("  [警告] 有 %d 个 dt <= 0，时间戳不单调" % int((dt <= 0).sum()))

    for q in (1e-3, 1e-4):
        res = np.abs(np.round(sow / q) - sow / q).max()
        if res < 0.02:
            print("  时间戳严格落在 %.0f us 网格上(残差 %.4f LSB) -> 分辨率就是 %.0f us，"
                  "单步 dt 抖动 ±%.1f%%" % (q * 1e6, res, q * 1e6, 100 * q / nom))
            break

    ks = np.round(dt / nom).astype(int)
    lost = int(np.clip(ks - 1, 0, None).sum())
    print("  丢帧: %d 个时隙 (占应有 %d 的 %.2f%%)，%d 次间断"
          % (lost, lost + len(sow), 100.0 * lost / (lost + len(sow)), int((ks >= 2).sum())))
    hist = {}
    for k in ks:
        if k >= 2:
            hist[k] = hist.get(k, 0) + 1
    if hist:
        print("        间断长度分布(单位:标称步): %s"
              % "  ".join("%dx%d" % (k, hist[k]) for k in sorted(hist)[:10]))
    big = np.where(dt > 0.1)[0]
    if len(big):
        print("  [重要] 有 %d 处间隔 > 0.1 s，最长 %.3f s。KF-GINS 的 ImuFileLoader 会把这些帧的 dt"
              % (len(big), dt[big].max()))
        print("         悄悄换成标称值(见文件头第 5 条) —— 本脚本会把它们切碎，所以没事:")
        for i in big[:8]:
            print("         t=%.3f (t+%.3f s)  间隔 %.3f s" % (sow[i], sow[i] - sow[0], dt[i]))
    return nom


# ---------------------------------------------------------------- 单位 / 轴系 / 姿态
def resolve_acc_scale(a, gravity, override):
    """从 (含g - 不含g) 反算加速度单位换算系数。见文件头第 2 条。"""
    gvec = a[:, C["vacc"]:C["vacc"] + 3] - a[:, C["vaccng"]:C["vaccng"] + 3]
    gmag = np.linalg.norm(gvec, axis=1)
    med = float(np.median(gmag))
    print("\n加速度单位 (见文件头第 2 条):")
    print("  |vehicle_linear_acceleration - ..._without_g| 中位数 = %.6f (标准差 %.2e)"
          % (med, float(np.std(gmag))))
    if override is not None:
        print("  -> 用命令行给的 --imu-scale %.6f" % override)
        return override, gvec / np.maximum(gmag, 1e-12)[:, None]
    if med < 1e-6:
        print("  [警告] without_g 那一路是空的，只能按 |f| 判别单位")
        fm = float(np.median(np.linalg.norm(a[:, C["racc"]:C["racc"] + 3], axis=1)))
        scale = gravity if 0.5 < fm < 2.0 else 1.0
        print("  |f| 中位数 %.4f -> scale = %.6f" % (fm, scale))
        return scale, None
    scale = gravity / med
    print("  当地重力 %.6f m/s^2 / %.6f = **scale %.6f**" % (gravity, med, scale))
    print("  对账: 标准重力 %.5f，差 %.5f (%.1f ppm)。%s"
          % (STANDARD_G, scale - STANDARD_G, abs(scale / STANDARD_G - 1) * 1e6,
             "板卡除的就是标准重力，符合预期" if abs(scale - STANDARD_G) < 0.01
             else "[警告] 和标准重力差得多，检查一下"))
    print("  如果错按当地重力填(scale=%.5f)，等于给加计塞进 %.0f mGal 的常值零偏"
          % (gravity, abs(scale - gravity) * 1e5))
    return scale, gvec / np.maximum(gmag, 1e-12)[:, None]


def verify_axes(a):
    """用 enu_velocity 交叉验车体系置换。见文件头第 3 条。"""
    vb = a[:, C["vbody"]:C["vbody"] + 3]
    venu = a[:, C["vel"]:C["vel"] + 3]
    psi = np.radians(a[:, C["heading2"]])
    fwd = np.column_stack([np.sin(psi), np.cos(psi), np.zeros(len(psi))])       # ENU
    rgt = np.column_stack([np.cos(psi), -np.sin(psi), np.zeros(len(psi))])
    pred = fwd * vb[:, 1:2] + rgt * vb[:, 0:1]                                  # y=前 x=右
    res = np.linalg.norm(pred[:, :2] - venu[:, :2], axis=1)
    print("\n车体轴系 (见文件头第 3 条):")
    print("  假设 x=右 y=前 z=上，用 heading2 把 vehicle_linear_velocity 投到 ENU，")
    print("  与 enu_velocity 比: 水平残差 中位数 %.4f  p99 %.4f m/s (速度量级 %.2f m/s)"
          % (float(np.median(res)), float(np.quantile(res, 0.99)),
             float(np.median(np.linalg.norm(venu, axis=1)))))
    alt = np.linalg.norm((fwd * vb[:, 0:1] + rgt * vb[:, 1:2])[:, :2] - venu[:, :2], axis=1)
    print("  对照: 若把 x 当前向、y 当右向，残差会是 %.4f m/s" % float(np.median(alt)))
    if float(np.median(res)) > 0.2:
        print("  [警告] 残差偏大，RFU 的假设可能不成立，检查 --gyro-source/轴系")
    else:
        print("  -> RFU 成立，用 v_frd = [[0,1,0],[1,0,0],[0,0,-1]] @ v_rfu")
    return res


def verify_attitude(a, up_body_rfu):
    """用重力方向定 roll/pitch/yaw 的符号约定。见文件头第 4 条。"""
    print("\n姿态角约定 (见文件头第 4 条):")
    yaw_ccw = a[:, C["yaw"]]
    h2 = a[:, C["heading2"]]
    s = (yaw_ccw + h2) % 360.0
    s = np.where(s > 180, s - 360, s)
    print("  yaw + heading2 = %.3f ± %.3f deg -> %s"
          % (float(np.median((yaw_ccw + h2) % 360.0)), float(np.std(s)),
             "同一个量的两种符号约定，航向用 heading2" if abs(float(np.median(s))) < 0.5
             else "[警告] 不满足 yaw+heading2=360，符号约定要重新判"))
    if up_body_rfu is None:
        print("  没有重力矢量可用，跳过 roll/pitch 符号校验")
        return 0.0, 0.0
    # 实测的"机体系上方向"，换到前右下
    up_frd = up_body_rfu @ P_RFU_FRD.T
    roll = np.radians(a[:, C["roll"]])
    pitch = np.radians(a[:, C["pitch"]])
    best = None
    print("  用 (roll,pitch) 预测机体系上方向 (sinθ, -sinφcosθ, -cosφcosθ)，和实测重力矢量比:")
    for sr in (+1, -1):
        for sp in (+1, -1):
            r, p = sr * roll, sp * pitch
            pred = np.column_stack([np.sin(p), -np.sin(r) * np.cos(p), -np.cos(r) * np.cos(p)])
            e = float(np.median(np.linalg.norm(pred - up_frd, axis=1)))
            print("      roll x%+d, pitch x%+d -> 残差 %.6f" % (sr, sp, e))
            if best is None or e < best[0]:
                best = (e, sr, sp)
    e, sr, sp = best
    print("  -> 最优是 roll x%+d, pitch x%+d, 残差 %.6f (%.4f deg)" % (sr, sp, e, math.degrees(e)))
    if (sr, sp) != (1, 1):
        print("  [警告] 需要翻符号，和文件头第 4 条的结论不一致，人工确认后再用")
    if e > 0.01:
        print("  [警告] 残差 %.4f 偏大(>0.57 deg)，姿态和加速度可能不在同一个体系" % e)

    # 蟹行角。写进 truth.nav 的 yaw 是 heading2(双天线基线航向)，而开了 NHC 的 KF-GINS
    # 会把 yaw 拉到**速度方向**上(NHC 就是强制机体横向速度为0)。两者本来差一个蟹行角，
    # 所以"KF-GINS 航向误差"里有这么一份是**定义差异, 不是误差**。踩过: 实测这份数据
    # 蟹行角中位数 +0.367 deg, 而滤波的航向偏差 +0.358 deg —— 差 0.009 deg, 基本就是它。
    # 关掉 NHC 后偏差变成 -0.587 deg(不再被钉住), 反过来印证了机制。
    mv = a[:, C["speed"]] > 2.0
    if mv.sum() > 100:
        crab = (a[mv, C["heading"]] - a[mv, C["heading2"]] + 180) % 360 - 180
        print("  蟹行角(航迹角 heading - 双天线航向 heading2, 速度>2m/s 的 %d 个样本):" % int(mv.sum()))
        print("      中位数 %+.4f  均值 %+.4f  标准差 %.4f deg" % (np.median(crab), crab.mean(), crab.std()))
        print("      注意: truth.nav 的 yaw 列用的是 heading2; 开 NHC 的 KF-GINS 会把 yaw 拉向速度方向,")
        print("      所以两者天然差这个蟹行角 —— 评估航向时别把它算成误差。")
    return sr, sp


# ---------------------------------------------------------------- 输出
def build_imu(sow, gyr_dps, acc_g, scale, args):
    """速率 -> 增量。梯形积分 + 长间隔切碎(见文件头第 5 条)。"""
    gyr = (np.radians(gyr_dps)) @ P_RFU_FRD.T
    acc = (acc_g * scale) @ P_RFU_FRD.T

    dt = np.diff(sow)
    ok = (dt > 0) & (dt < args.max_imu_gap)
    if (~ok).sum():
        print("  丢弃 %d 个异常间隔 (dt<=0 或 >%.3f s)，它们前后被切开、不做跨间隔积分"
              % (int((~ok).sum()), args.max_imu_gap))

    rows = []
    dtrows = []
    nsplit = nsub = 0
    for i in np.where(ok)[0]:
        t0, t1 = sow[i], sow[i + 1]
        h = t1 - t0
        g0, g1 = gyr[i], gyr[i + 1]
        a0, a1 = acc[i], acc[i + 1]
        k = int(math.ceil(h / args.max_step)) if h > args.max_step else 1
        if k > 1:
            nsplit += 1
            nsub += k
        # 线性插值 + 分段梯形 == 整段梯形，切碎不改变总增量
        for j in range(k):
            f0, f1 = j / k, (j + 1) / k
            sub = h * (f1 - f0)
            gm = 0.5 * ((g0 + (g1 - g0) * f0) + (g0 + (g1 - g0) * f1)) * sub
            am = 0.5 * ((a0 + (a1 - a0) * f0) + (a0 + (a1 - a0) * f1)) * sub
            rows.append([t0 + h * f1] + list(gm) + list(am))
            dtrows.append(sub)
    out = np.asarray(rows)
    if len(out) < 100:
        sys.exit("IMU 只剩 %d 帧" % len(out))
    dts = np.diff(out[:, 0])
    dts = dts[(dts > 0) & (dts < args.max_imu_gap)]
    rate = 1.0 / float(np.median(dts))
    print("  IMU: %d 帧 (原始 %d 条, %d 处长间隔切成 %d 个子步), 标称 %.1f Hz"
          % (len(out), len(sow), nsplit, nsub, rate))
    print("       %.3f ~ %.3f s (%.1f s), dt 中位数 %.6f 范围 %.6f~%.6f (全部 < 0.1 s: %s)"
          % (out[0, 0], out[-1, 0], out[-1, 0] - out[0, 0], np.median(dts), dts.min(), dts.max(),
             "是" if dts.max() < 0.1 else "**否，第 5 条的坑还在**"))
    # dtrows 是每一行**增量自己覆盖的时长**，不等于相邻两行时间戳之差 —— 丢弃异常间隔的
    # 地方会断开。写 bag 时要用增量除以它才能还原成角速度/比力，用 diff(时间戳) 会在
    # 断点处除错。
    # dtrows is the interval each increment actually covers, which is NOT the difference of
    # adjacent timestamps: dropped intervals break the chain. Recovering rates for the bag must
    # divide by this, otherwise the samples around a dropped interval come out wrong.
    return out, dts, rate, np.asarray(dtrows)


def build_gnss(a, sow, height, args):
    """位置观测。抽稀 + 用 position_stdev 当观测标准差。"""
    n = len(sow)
    keep = np.ones(n, dtype=bool)
    how = "全部保留 (%.1f Hz)" % rate_of(sow)
    if args.gnss_rate > 0:
        bins = np.floor(sow * args.gnss_rate).astype(np.int64)
        keep = np.concatenate([[True], np.diff(bins) != 0])
        how = "抽稀到 %.2f Hz (--gnss-rate)" % args.gnss_rate
    if args.gnss_status:
        good = np.isin(a[:, C["stat1"]], [2, 4, 5, 7, 8, 9])
        if (~good).sum():
            print("  按 stat[1] 剔掉 %d 个非差分历元" % int((~good).sum()))
        keep &= good

    if args.gnss_std is not None:
        std = np.full((n, 3), args.gnss_std)
        src = "固定 %.3f m (--gnss-std)" % args.gnss_std
    else:
        std = a[:, C["pstd"]:C["pstd"] + 3] * args.gnss_std_inflate
        src = "板卡自报 position_stdev x%.1f (--gnss-std-inflate)" % args.gnss_std_inflate

    out = np.column_stack([sow, a[:, C["lat"]], a[:, C["lon"]], height, std])[keep]
    if len(out) < 2:
        sys.exit("GNSS 只剩 %d 个历元" % len(out))
    print("\n  GNSS: %d / %d 个历元, %.2f Hz —— %s"
          % (len(out), n, rate_of(out[:, 0]), how))
    print("        标准差来源: %s -> N/E/D 均值 %.4f / %.4f / %.4f m"
          % (src, out[:, 4].mean(), out[:, 5].mean(), out[:, 6].mean()))
    print("        注意这是**组合导航解**的位置(stat[0]=2)，不是天线处的原始定位;")
    print("        100 Hz 全送进去等于让 KF-GINS 抄 CHC 的答案，所以默认抽稀。")
    return out


def _euler_to_quat(roll_deg, pitch_deg, yaw_deg):
    """ZYX 欧拉角 (deg, NED/前右下) -> 四元数 (w, x, y, z)。向量化版本。"""
    r = np.radians(roll_deg) * 0.5
    p = np.radians(pitch_deg) * 0.5
    y = np.radians(yaw_deg) * 0.5
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    w = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return w, qx, qy, qz


def _geodetic_to_enu(lat_deg, lon_deg, h, lat0_deg, lon0_deg, h0):
    """大地坐标 -> 以第一帧为原点的局部 ENU [m]。向量化，平面近似，短基线(<50 km)精度优于 1 cm。
    返回 (east, north, up)，其中 up = h - h0 (原始高度差)。
    """
    a  = 6378137.0
    e2 = 0.00669437999014
    sin_lat0 = np.sin(np.radians(lat0_deg))
    N0 = a / np.sqrt(1.0 - e2 * sin_lat0 ** 2)
    M0 = a * (1.0 - e2) / (1.0 - e2 * sin_lat0 ** 2) ** 1.5
    east  = (N0 + h0) * np.cos(np.radians(lat0_deg)) * np.radians(lon_deg - lon0_deg)
    north = (M0 + h0) * np.radians(lat_deg - lat0_deg)
    up    = h - h0
    return east, north, up


def write_rosbag(imu_out, imu_dt, gnss_out, outdir, name, week, leaps, args, truth_out=None):
    """把 IMU.txt / GNSS-RTK.txt 的**同一份数据**写成标准 ROS 话题的 bag，
    给 kf_gins_ros 节点(src/ros/kf_gins_ros.cpp)在线跑。

    truth_out 不为 None 时，还会把参考轨迹(lat/lon/alt/vNED/roll/pitch/yaw)以
    nav_msgs/Odometry 格式写到 args.bag_truth_topic 话题(默认 /truth/nav)，
    供对比使用。Odometry 的字段映射:
        header.frame_id = "map"  (局部 ENU，原点 = truth 第一帧的纬经度)
        pose.pose.position.x/y/z = East/North [m] + 原始椭球高 [m]
        pose.pose.orientation = ZYX 四元数，从 (roll, pitch, yaw_NED) 计算
        twist.twist.linear.x/y/z = vN/vE/vD [m/s]  (NED, child_frame_id="body_frd")

    为什么不直接播原始 bag: /chcnav/devpvt 是板卡自定义消息(chcnav/hcinspvatzcb)，
    一个话题里同时塞着 IMU、位置、姿态，而 ROS 节点收的是标准的 sensor_msgs/Imu +
    sensor_msgs/NavSatFix。与其在节点里再写一套板卡消息的解析(还要引 chcnav_ros 的头文件)，
    不如在这里转一次 —— 而且转出来的 bag 和 IMU.txt/GNSS-RTK.txt 是**同一个数组**，
    离线和在线喂进去的是逐位相同的数据，两边结果能直接对账。

    三个坑:

    1) sensor_msgs/Imu 是**速率**，IMU.txt 是**增量**。这里除以每行增量自己的 dt 还原成
       角速度/比力(不是除以相邻时间戳之差，见 build_imu 末尾的注释)。节点侧必须用
       `_imu_integration:=rectangle`: 它是"当前帧速率 x dt"，正好把增量原封不动还原;
       默认的 trapezoid 会取前后两帧均值，等于多做一次半采样平滑，结果只是接近而不相同。

    2) 轴系。IMU.txt 已经是 KF-GINS 的前右下(FRD)。默认写成 ROS REP-103 的前左上(FLU)
       ——只是 y/z 取反，浮点上是精确可逆的——这样任何 ROS 消费者拿到的都是标准约定，
       节点也不用加参数(它默认就是 flu)。想让 bag 和 IMU.txt 逐列一致就用 --bag-imu-frame frd，
       此时节点要加 `_imu_frame:=frd`。

    3) 时间戳。txt 里是 GPS 周内秒，bag 里默认换成真正的 UTC(week/leaps 都是 msg 自带的，
       见文件头第 1 条)，这样转出来的 bag 和原始 bag 时间对齐，可以和原 bag 里的
       点云/图像话题一起播。要和 truth.nav / KF_GINS_Navresult.nav 的时间轴直接对齐就用
       --bag-time gps，此时 header.stamp 就是周内秒本身。
    """
    try:
        import rosbag
        from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import Quaternion
        from rospy import Time
    except ImportError:
        print("\n  [跳过 bag] 导不进 rosbag/sensor_msgs，先 source /opt/ros/<distro>/setup.bash")
        return None

    if args.bag_time == "unix":
        # GPS 周内秒 -> UTC。leaps 是 msg 自带的，不用猜(第 1 条实测这个关系精确成立)
        offset = week * SECONDS_PER_WEEK + GPS_UNIX_OFFSET - leaps
        tdesc = "UTC (= 周内秒 + %.3f)" % offset
    else:
        offset = 0.0
        tdesc = "GPS 周内秒 (和 truth.nav / KF_GINS_Navresult.nav 同一个时间轴)"

    # 前右下 -> 前左上, 只是 y/z 取反; frd 时不动
    flip = np.array([1.0, -1.0, -1.0]) if args.bag_imu_frame == "flu" else np.ones(3)

    gyr = imu_out[:, 1:4] / imu_dt[:, None] * flip
    acc = imu_out[:, 4:7] / imu_dt[:, None] * flip

    # 预计算 truth 四元数 + ENU 局部坐标（向量化，避免逐帧计算）
    truth_quat = None
    truth_enu  = None
    if truth_out is not None:
        truth_quat = _euler_to_quat(truth_out[:, 8], truth_out[:, 9], truth_out[:, 10])
        # 以 truth 第一帧的纬经度为 ENU 原点；高度保留原始椭球高（不差分）
        lat0, lon0, h0 = truth_out[0, 2], truth_out[0, 3], truth_out[0, 4]
        _e, _n, _ = _geodetic_to_enu(truth_out[:, 2], truth_out[:, 3], truth_out[:, 4],
                                     lat0, lon0, h0)
        truth_enu = np.column_stack([_e, _n])  # shape (N, 2), 高度单独取原始值

    path = os.path.join(outdir, name + ".bag")
    n_imu = n_gnss = n_truth = 0
    t0 = time.time()
    with rosbag.Bag(path, "w") as bag:
        # 三路数据按时间戳归并写入。bag 里的记录时间必须单调, 而且 rosbag play 是按记录
        # 时间发的 —— 观测迟到滤波器没法回退只能丢, 所以顺序在这里就要排好。
        events = ([(imu_out[i, 0], 0, i) for i in range(len(imu_out))] +
                  [(gnss_out[j, 0], 1, j) for j in range(len(gnss_out))])
        if truth_out is not None:
            events += [(truth_out[k, 1], 2, k) for k in range(len(truth_out))]
            print("  truth 事件: %d 条 (%.1f Hz) 将写入 %s"
                  % (len(truth_out), rate_of(truth_out[:, 1]), args.bag_truth_topic))
        else:
            print("  [注意] truth_out=None，bag 里不会有 kind==2 事件。"
                  " 检查: args.bag_truth_topic=%r，args.no_bag=%r"
                  % (getattr(args, 'bag_truth_topic', '?'), getattr(args, 'no_bag', '?')))
        events.sort(key=lambda e: (e[0], e[1]))

        for sow_t, kind, i in events:
            stamp = Time.from_sec(sow_t + offset)

            if kind == 0:
                m = Imu()
                m.header.stamp = stamp
                m.header.frame_id = args.bag_frame_id
                m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyr[i]
                m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = acc[i]
                # 姿态和协方差留空: 这两路数据 IMU.txt 里没有, 填 0 比填猜的值安全
                bag.write(args.bag_imu_topic, m, stamp)
                n_imu += 1
            elif kind == 1:
                row = gnss_out[i]
                m = NavSatFix()
                m.header.stamp = stamp
                m.header.frame_id = args.bag_frame_id
                m.status.status = NavSatStatus.STATUS_FIX
                m.status.service = NavSatStatus.SERVICE_GPS
                m.latitude, m.longitude, m.altitude = row[1], row[2], row[3]
                # NavSatFix 的协方差固定是 **ENU** 行主序, GNSS-RTK.txt 的 std 是 **北东地**,
                # 顺序别抄错(抄错了 N/E 的标准差互换, 各向异性的解会被拧一下)
                m.position_covariance = [0.0] * 9
                m.position_covariance[0] = float(row[5]) ** 2   # E
                m.position_covariance[4] = float(row[4]) ** 2   # N
                m.position_covariance[8] = float(row[6]) ** 2   # U
                m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
                bag.write(args.bag_gnss_topic, m, stamp)
                n_gnss += 1
            else:  # kind == 2: truth
                row = truth_out[i]
                m = Odometry()
                m.header.stamp = stamp
                m.header.frame_id = "map"        # 局部 ENU，原点 = truth 第一帧
                m.child_frame_id = "body_frd"    # twist 是前右下体系 NED 速度
                # 位置: ENU 水平 [m] + 原始椭球高 [m]
                m.pose.pose.position.x = float(truth_enu[i, 0])  # East  [m]
                m.pose.pose.position.y = float(truth_enu[i, 1])  # North [m]
                m.pose.pose.position.z = float(row[4])           # alt   [m]（原始椭球高）
                # 姿态: ZYX 四元数，NED/前右下，和 KF-GINS 的 Rotation::euler2matrix 同约定
                w, qx, qy, qz = (float(truth_quat[k][i]) for k in range(4))
                m.pose.pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=w)
                # 速度: NED [m/s]，存进 linear.x/y/z = vN/vE/vD
                m.twist.twist.linear.x = row[5]  # vN [m/s]
                m.twist.twist.linear.y = row[6]  # vE [m/s]
                m.twist.twist.linear.z = row[7]  # vD [m/s]
                bag.write(args.bag_truth_topic, m, stamp)
                n_truth += 1

    truth_desc = (
        "  + %d 条 %s (nav_msgs/Odometry: pos=East/North[m]+alt[m], twist=vNED[m/s], ori=ZYX四元数)" % (
            n_truth, args.bag_truth_topic)
        if n_truth else "")
    print("\n  %s.bag: %d 条 %s + %d 条 %s%s, %.1f MB, 写了 %.1f s"
          % (name, n_imu, args.bag_imu_topic, n_gnss, args.bag_gnss_topic,
             truth_desc, os.path.getsize(path) / 1e6, time.time() - t0))
    print("        时间戳: %s" % tdesc)
    print("        IMU 轴系: %s (%s), 速率 = IMU.txt 的增量 / 该行的 dt"
          % (args.bag_imu_frame.upper(),
             "ROS REP-103 前左上" if args.bag_imu_frame == "flu" else "KF-GINS 前右下"))
    if n_truth:
        print("        truth: frame_id=map(局部ENU), position=East/North[m]+原始alt[m], "
              "orientation=ZYX四元数(NED/FRD), twist.linear=vN/vE/vD")
    return path


def build_truth(a, sow, week, height, sr, sp):
    """参考轨迹。位置/速度/姿态全来自同一个组合解 —— 不是独立参考，见文件头。

    列: week(1) tow(1) lat lon h(3) vN vE vD(3) roll pitch yaw(3) = 11 列，
    和 KF-GINS 的 KF_GINS_Navresult.nav 逐列对齐，可以直接相减。

    **速度这里已经从 ENU 转成 NED 了，写出去的是北东地，不要再转一次。**
    msg.enu_velocity 是 东北天(e,n,u)，KF-GINS 的 pvacur_.vel 是 北东地
    (见 gi_engine.cpp 的 wen_n = [vE/(rn+h), -vN/(rm+h), -vE*tan(lat)/(rn+h)],
     标准 NED 牵连角速度)，所以这里做 [n, e, -u]。
    踩过: 误以为 truth.nav 的速度是 ENU 又转一遍, N/E 互换 + D 变号, 误差会变成
    9.05 m/s(约 2 倍水平速度)。按误差量级就能定位: 差 ~9 m/s 是 N/E 换了,
    差 0.02 m/s 才是滤波的真实误差(这份数据实测就是 0.0214 m/s)。
    姿态同理已经是 NED/前右下、单位 deg、yaw 在 [0,360)，和滤波输出同基准。
    """
    vned = np.column_stack([a[:, C["vel"] + 1], a[:, C["vel"] + 0], -a[:, C["vel"] + 2]])
    euler = np.column_stack([sr * a[:, C["roll"]], sp * a[:, C["pitch"]],
                            a[:, C["heading2"]] % 360.0])
    return np.column_stack([np.full(len(sow), week), sow,
                            a[:, C["lat"]], a[:, C["lon"]], height, vned, euler])


def measure_static(a, sow, scale, gravity):
    """找静止段，量陀螺零偏和比力模，只为判断 initbgstd/initbastd 的量级够不够。
    判据不用陀螺自己(会被原地转向骗)，用板卡速度 + 航向角速率。"""
    speed = a[:, C["speed"]]
    yaw = np.unwrap(np.radians(a[:, C["heading2"]]))
    yr = np.abs(np.gradient(yaw, sow)) * R2D
    sel = (speed < 0.1) & (yr < 0.5)
    if sel.sum() < 200:
        print("\n[提示] 没找到足够长的静止段 (速度<0.1 且航向角速率<0.5 只有 %d 个样本)，"
              "无法实测零偏量级" % int(sel.sum()))
        return None
    gyr = np.radians(a[sel, C["vgyr"]:C["vgyr"] + 3]) @ P_RFU_FRD.T
    acc = (a[sel, C["vacc"]:C["vacc"] + 3] * scale) @ P_RFU_FRD.T
    bias = np.rad2deg(gyr.mean(axis=0)) * 3600.0
    fmag = float(np.linalg.norm(acc.mean(axis=0)))
    print("\n静止段实测 (%d 个样本, %.1f s):" % (int(sel.sum()), sel.sum() / rate_of(sow)))
    print("  陀螺零偏 = [%.1f, %.1f, %.1f] deg/h" % tuple(bias))
    print("  比力模 %.4f vs 当地重力 %.4f -> 差 %.0f mGal (%.0f ppm)"
          % (fmag, gravity, abs(fmag - gravity) * 1e5, abs(fmag / gravity - 1) * 1e6))
    print("  注意这是板卡**已经补偿过零偏**的输出，量出来接近 0 是正常的，"
          "不代表原始器件零偏小")
    return bias, fmag


def estimate_imu_noise(imu_out, dt_nominal):
    sg = np.std(np.diff(imu_out[:, 1:4], axis=0), axis=0) / math.sqrt(2.0)
    sa = np.std(np.diff(imu_out[:, 4:7], axis=0), axis=0) / math.sqrt(2.0)
    return (sg / dt_nominal * math.sqrt(dt_nominal) * R2D * 60.0,
            sa / dt_nominal * math.sqrt(dt_nominal) * 60.0)


YAML_TEMPLATE = """# KF-GINS configuration —— 由 chcnav_bag2kfgins.py 自动生成
# 数据来源: {bag}
#   话题 {topic} (chcnav/hcinspvatzcb)，一个话题同时提供 IMU / 位置观测 / 参考轨迹
#
# !!! 观测和 truth.nav 是**同一台 CHC 板卡的同一个组合解** !!!
# 所以跑出来的"位置误差"只是 KF-GINS 与 CHC 组合解的一致性，不是绝对精度。
# 调 KF-GINS 本身够用; 要评估绝对精度必须再引一路独立参考。
#
# IMU 已在 IMU.txt 里换算好: 车体 右前上 -> 前右下, deg/s -> rad, g -> m/s^2 (x{scale:.5f})
# 所以 imuswapxy 必须保持 false
# 时间基准: msg.second (GPS 周内秒, week={week}, leaps={leaps})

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

initposstd: [ {posstd[0]:.4f}, {posstd[1]:.4f}, {posstd[2]:.4f} ]   # [m] N/E/D
initvelstd: [ {velstd[0]:.4f}, {velstd[1]:.4f}, {velstd[2]:.4f} ]   # [m/s]
initattstd: [ {attstd[0]:.4f}, {attstd[1]:.4f}, {attstd[2]:.4f} ]   # [deg]

# 零偏初始不确定度。板卡输出的是**已补偿**的 IMU，残余零偏本来就小，
# 但补偿本身会随温度漂，别把这两项掐太死。
initbgstd: [ 1000, 1000, 1000 ]    # [deg/h]
initbastd: [ 5000, 5000, 5000 ]    # [mGal]

# arw/vrw 由高频差分估计，是偏大的上界。
# 这份数据时间戳只有 1 ms 分辨率，单步 dt 抖动 ±{jitter:.0f}%，协方差传播 Phi/Qd 每步就有
# 同量级误差 —— **不要照实测值往小改**，偏大的 Q 正好把这部分吸收掉。
imunoise:
  arw: [{arw[0]:.4f}, {arw[1]:.4f}, {arw[2]:.4f}]          # [deg/sqrt(hr)]
  vrw: [{vrw[0]:.4f}, {vrw[1]:.4f}, {vrw[2]:.4f}]          # [m/s/sqrt(hr)]
  gbstd: [{gbstd:.1f}, {gbstd:.1f}, {gbstd:.1f}]           # [deg/hr]
  abstd: [{abstd:.1f}, {abstd:.1f}, {abstd:.1f}]           # [mGal]
  gsstd: [1000.0, 1000.0, 1000.0]                          # [ppm]
  asstd: [1000.0, 1000.0, 1000.0]                          # [ppm]
  corrtime: 1.0                                            # [hr]

# 天线杆臂 [m] 前右下。默认 0，见 chcnav_bag2kfgins.py 文件头第 7 条:
# msg.ins2gnss_vector 换算过来是 [{lever[0]:.3f}, {lever[1]:.3f}, {lever[2]:.3f}]，但**实测填它更差 50 倍**
# (水平RMS 0.0120 -> 0.6036 m)，板卡输出的位置就在设备原点，不在天线相位中心。
antlever: [ {antlever[0]:.3f}, {antlever[1]:.3f}, {antlever[2]:.3f} ]

# 载体是车: 静止约束和非完整性约束都可以开
static_log: {static_log}
nhc: {nhc}
{nhcblock}"""

NHC_BLOCK = """
# lever = IMU 到瞬时转动中心(≈后轴)的纵向距离 [m]，来自车上标定的 t_metric_xyz 纵向分量。
# KF-GINS 自己的默认值是 1.5 m(「不清楚时宁可偏大」的占位值)，这里填的是实测值。
# 它只进观测噪声: std_lat_eff = sqrt(std_lat^2 + (lever*wz)^2)，填大了等于转弯时放弃约束。
# 实测提醒: 在这段 124 s、全程 1 Hz 厘米级观测的数据上改这个值影响在噪声内
# (水平 RMS +2.7%、航向 -6.0%) —— GNSS 一好 NHC 就没多少活干; 它在失锁段才关键。
nhcoptions:
  lever: {nhc_lever:.3f}
"""


def main():
    p = argparse.ArgumentParser(
        description="ROS1 bag 的 /chcnav/devpvt -> KF-GINS 输入 (IMU.txt / GNSS-RTK.txt / truth.nav / kf-gins.yaml)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("-i", "--input", default="/media/tyjt/Elements/id4/2/id4_2026-04-08-14-36-00_3.bag")
    p.add_argument("-o", "--output", default=None, help="不给就用 /mnt/nvme0n1p2/demo/<bag名>_kfgins")
    p.add_argument("--topic", default=DEVPVT_TOPIC)
    p.add_argument("--imu-source", choices=["vehicle", "raw"], default="vehicle",
                   help="vehicle=vehicle_angular_velocity/linear_acceleration (已转到车体系，"
                        "和 roll/pitch/yaw、ins2gnss_vector 同一个系); raw=设备原始")
    p.add_argument("--imu-scale", type=float, default=None,
                   help="加速度单位换算系数。不给则由 (含g - 不含g) 反算，见第 2 条")
    p.add_argument("--max-imu-gap", type=float, default=1.0,
                   help="超过这个间隔就不做跨间隔积分，直接丢弃该步 [s]")
    p.add_argument("--max-step", type=float, default=0.05,
                   help="单条 IMU 记录允许的最大 dt [s]，更长的间隔按比例切碎。"
                        "必须 < 0.1，否则踩第 5 条的坑")
    p.add_argument("--gnss-rate", type=float, default=2.0,
                   help="位置观测抽稀到多少 Hz，<=0 表示 100 Hz 全送(不推荐，见 build_gnss)")
    p.add_argument("--gnss-std", type=float, default=None, help="固定位置标准差 [m]，覆盖自报值")
    p.add_argument("--gnss-std-inflate", type=float, default=2.0,
                   help="板卡自报 position_stdev 的放大倍数。自报是组合解的形式精度、"
                        "通常偏乐观，觉得滤波太黏观测就往大调")
    p.add_argument("--gnss-status", action="store_true",
                   help="只保留 stat[1] 属于差分/RTK 的历元")
    p.add_argument("--height-mode", choices=["as-is", "add-undulation"], default="as-is",
                   help="as-is=altitude 已是椭球高(实测如此); add-undulation=altitude 是海拔，"
                        "加 undulation 换成椭球高")
    p.add_argument("--height-offset", type=float, default=0.0)
    p.add_argument("--antlever-from-msg", action="store_true",
                   help="用 msg.ins2gnss_vector 当 antlever。默认不用，见第 7 条")
    p.add_argument("--antlever", type=float, nargs=3, default=[0.0, 0.0, 0.0])
    p.add_argument("--gbstd", type=float, default=50.0)
    p.add_argument("--abstd", type=float, default=250.0)
    p.add_argument("--static-log", action="store_true", default=True)
    p.add_argument("--no-static-log", dest="static_log", action="store_false")
    p.add_argument("--nhc", action="store_true", default=True)
    p.add_argument("--no-nhc", dest="nhc", action="store_false")
    p.add_argument("--start", type=float, default=None, help="裁剪起始周内秒")
    p.add_argument("--end", type=float, default=None, help="裁剪结束周内秒")
    p.add_argument("--no-truth", action="store_true")
    p.add_argument("--no-yaml", action="store_true")
    p.add_argument("--no-bag", action="store_true", default=False,
                   help="不写 ROS bag。默认会把同一份 IMU/GNSS 数据写成 <bag名>_kfgins.bag，"
                        "话题是标准的 sensor_msgs/Imu + sensor_msgs/NavSatFix，给 kf_gins_ros 节点用")
    p.add_argument("--bag-imu-topic", default="/imu/data")
    p.add_argument("--bag-gnss-topic", default="/gnss/fix")
    p.add_argument("--bag-frame-id", default="imu_link")
    p.add_argument("--bag-imu-frame", choices=["flu", "frd"], default="flu",
                   help="bag 里 IMU 的轴系。flu=ROS REP-103 前左上(节点默认就认这个); "
                        "frd=和 IMU.txt 一样的前右下(节点要加 _imu_frame:=frd)")
    p.add_argument("--bag-time", choices=["unix", "gps"], default="unix",
                   help="bag 里 header.stamp 用哪个时间。unix=真正的 UTC, 和原始 bag 对齐, "
                        "可以和原 bag 的点云/图像一起播; gps=GPS 周内秒, 和 truth.nav 时间轴一致")
    p.add_argument("--bag-truth-topic", default="/truth/nav",
                   help="参考轨迹话题名 (nav_msgs/Odometry)。"
                        "position=lat/lon/alt[deg], orientation=ZYX四元数(NED/FRD), "
                        "twist.linear=vN/vE/vD[m/s]。空字符串则不写入")
    p.add_argument("--progress-every", type=int, default=2000)
    p.add_argument("--extrinsic", default=None,
                   help="车上标定的 <id>_<sensor>_2_vehicle_Extrinsics.yaml，用来独立校验轴系"
                        "并反算 nhcoptions.lever。本车: "
                        "/media/tyjt/Elements/id4/small72/calib/extrinsics/8_cgi830_2_vehicle_Extrinsics.yaml")
    p.add_argument("--nhc-lever", type=float, default=None,
                   help="IMU 到瞬时转动中心(≈后轴)的纵向距离 [m]，写进 nhcoptions.lever。"
                        "不给且没有 --extrinsic 时不写这一项，KF-GINS 用它自己偏大的默认值 1.5")
    p.add_argument("--force", action="store_true", help="外参校验不通过时也继续")
    p.add_argument("--cache", default=None,
                   help="解析缓存 npz 路径，默认 <输出目录>/devpvt_raw.npz。"
                        "读一次 24.9 GB 的 bag 要 117 s，调参数时靠它省掉")
    p.add_argument("--no-cache", action="store_true", help="忽略并重写缓存，强制重读 bag")
    args = p.parse_args()

    if args.max_step >= 0.1:
        sys.exit("--max-step 必须 < 0.1 s，否则 KF-GINS 会把长间隔的 dt 换成标称值(第 5 条)")

    # 支持目录输入: 扫描目录下所有 .bag，按文件名排序后依次处理，合并成单个输出
    import glob
    if os.path.isdir(args.input):
        bag_files = sorted(glob.glob(os.path.join(args.input, "*.bag")))
        if not bag_files:
            sys.exit("目录 %s 下没有找到任何 .bag 文件" % args.input)
        name = os.path.basename(args.input.rstrip("/\\"))
        is_dir_mode = True
    else:
        bag_files = [args.input]
        name = os.path.splitext(os.path.basename(args.input))[0]
        is_dir_mode = False

    outdir = args.output or os.path.join("/mnt/nvme0n1p2/demo", name + "_kfgins")
    os.makedirs(outdir, exist_ok=True)

    print("=" * 78)
    print("chcnav_bag2kfgins:  /chcnav/devpvt -> KF-GINS")
    print("=" * 78)
    print("【先看清楚】观测和 truth.nav 来自**同一台 CHC 板卡的同一个组合解**。")
    print("  跑出来的位置误差只是 KF-GINS 与 CHC 解的一致性，不是绝对精度。")
    print("  调 KF-GINS 本身够用; 评估绝对精度必须再引一路独立参考。详见脚本文件头。")

    # 解析缓存。bag 24.9 GB、devpvt 平均每个 chunk 才 1.2 条，为这个 100 Hz 小话题
    # 也得把 31.4 GB 全解压一遍(实测 117 s)。调参数时没必要重复付这个代价。
    # 目录模式下，缓存覆盖合并后的完整数组，子 bag 单独缓存在 outdir/<bag名>.npz。
    cache = args.cache or os.path.join(outdir, "devpvt_raw.npz")
    a = None
    if os.path.isfile(cache) and not args.no_cache:
        z = np.load(cache)
        if int(z["ncol"]) == NCOL and str(z["topic"]) == args.topic:
            a = z["a"]
            print("\n用解析缓存: %s (%d 条)。加 --no-cache 强制重读 bag" % (cache, len(a)))
        else:
            print("\n缓存 %s 的列布局/话题不匹配，重读 bag" % cache)
    if a is None:
        if is_dir_mode:
            print("\n目录模式: 共 %d 个 bag，依次读取后合并" % len(bag_files))
            parts = []
            for idx, bf in enumerate(bag_files):
                sub_name = os.path.splitext(os.path.basename(bf))[0]
                sub_cache = os.path.join(outdir, sub_name + "_devpvt.npz")
                sub_a = None
                if os.path.isfile(sub_cache) and not args.no_cache:
                    z = np.load(sub_cache)
                    if int(z["ncol"]) == NCOL and str(z["topic"]) == args.topic:
                        sub_a = z["a"]
                        print("  [%d/%d] 用子缓存: %s (%d 条)"
                              % (idx + 1, len(bag_files), sub_cache, len(sub_a)))
                if sub_a is None:
                    print("  [%d/%d] 读取 %s" % (idx + 1, len(bag_files), bf))
                    sub_a = read_bag(bf, args.topic, args.progress_every)
                    np.savez_compressed(sub_cache, a=sub_a, ncol=NCOL, topic=args.topic)
                    print("    子缓存写入 %s (%.1f MB)"
                          % (sub_cache, os.path.getsize(sub_cache) / 1e6))
                parts.append(sub_a)
            a = np.concatenate(parts, axis=0)
            # 按 GPS 周内秒全局排序，处理跨 bag 边界
            a = a[np.argsort(a[:, C["sow"]])]
            print("合并后共 %d 条，周内秒 %.3f ~ %.3f (%.1f s)"
                  % (len(a), a[0, C["sow"]], a[-1, C["sow"]], a[-1, C["sow"]] - a[0, C["sow"]]))
        else:
            a = read_bag(bag_files[0], args.topic, args.progress_every)
        np.savez_compressed(cache, a=a, ncol=NCOL, topic=args.topic)
        print("  解析缓存已写入 %s (%.1f MB)" % (cache, os.path.getsize(cache) / 1e6))

    week, leaps, sow = resolve_time(a)

    if args.start is not None or args.end is not None:
        m = np.ones(len(sow), dtype=bool)
        if args.start is not None:
            m &= sow >= args.start
        if args.end is not None:
            m &= sow <= args.end
        print("\n裁剪 %.3f ~ %.3f: %d -> %d 条"
              % (args.start if args.start is not None else sow[0],
                 args.end if args.end is not None else sow[-1], len(sow), int(m.sum())))
        a, sow = a[m], sow[m]
        if len(sow) < 100:
            sys.exit("裁剪后只剩 %d 条" % len(sow))

    print("\n解算状态:")
    for key, tbl, label in ((C["stat0"], STAT0, "stat[0] 组合状态"), (C["stat1"], STAT1, "stat[1] GNSS状态")):
        v, c = np.unique(a[:, key].astype(int), return_counts=True)
        print("  %s: %s" % (label, "  ".join("%d=%s(%.1f%%)" % (vv, tbl.get(vv, "?"), 100.0 * cc / len(a))
                                             for vv, cc in zip(v, c))))
    print("  卫星 主天线 %.0f 颗 / 辅天线 %.0f 颗, hdop %.2f, 差分龄期 %.2f s (中位数)"
          % (np.median(a[:, C["ns"]]), np.median(a[:, C["ns2"]]),
             np.median(a[:, C["hdop"]]), np.median(a[:, C["age"]])))
    print("  位置标准差(自报) N/E/D 中位数 %.4f / %.4f / %.4f m"
          % tuple(np.median(a[:, C["pstd"] + k]) for k in range(3)))
    print("  姿态标准差(自报) r/p/y 中位数 %.4f / %.4f / %.4f deg"
          % tuple(np.median(a[:, C["estd"] + k]) for k in range(3)))

    nominal = report_timestamp_quality(sow, round(rate_of(sow) / 10.0) * 10.0)

    lat0 = float(np.median(a[:, C["lat"]]))
    gravity = local_gravity(lat0)
    scale, up_body = resolve_acc_scale(a, gravity, args.imu_scale)
    axis_res = float(np.median(verify_axes(a)))
    sr, sp = verify_attitude(a, up_body)

    # 车上标定的外参: 独立校验轴系, 并反算 NHC 的杆臂
    nhc_lever = args.nhc_lever
    if args.extrinsic:
        ext = load_vehicle_extrinsic(args.extrinsic)
        if ext is None:
            print("\n[警告] 读不出外参文件 %s，跳过校验" % args.extrinsic)
        else:
            lever, ok = verify_extrinsic(ext, axis_res)
            if not ok and not args.force:
                sys.exit("外参推出的轴系和脚本假设不符，加 --force 才继续")
            if nhc_lever is None:
                nhc_lever = lever

    # 高程基准
    und = float(np.median(a[:, C["und"]]))
    print("\n高程基准:")
    print("  altitude 中位数 %.3f m, undulation(高程异常) %.3f m -> 若 altitude 是海拔，"
          "椭球高应为 %.3f m" % (float(np.median(a[:, C["alt"]])), und,
                                float(np.median(a[:, C["alt"]])) + und))
    if args.height_mode == "as-is":
        height = a[:, C["alt"]] + args.height_offset
        print("  -> 按 --height-mode as-is 处理: altitude 直接当椭球高。")
        print("     实测依据: 苏州本地地面海拔约 4~5 m，13.1 - 8.4 = 4.7 m 对得上;"
              "若再加 8.4 就成 21.5 m，明显偏高。")
    else:
        height = a[:, C["alt"]] + und + args.height_offset
        print("  -> 按 --height-mode add-undulation 处理: 加 %.3f m 换成椭球高" % und)

    stat = measure_static(a, sow, scale, gravity)

    lever_frd = P_RFU_FRD @ np.median(a[:, C["lever"]:C["lever"] + 3], axis=0)
    print("\n天线杆臂 (见文件头第 7 条):")
    print("  msg.ins2gnss_vector (车体 右前上) = [%.4f, %.4f, %.4f]"
          % tuple(np.median(a[:, C["lever"] + k]) for k in range(3)))
    print("  换到前右下 = [%.4f, %.4f, %.4f]" % tuple(lever_frd))
    if args.antlever_from_msg:
        args.antlever = lever_frd.tolist()
        print("  -> 按 --antlever-from-msg 采用它。位置是组合解，输出点未必在设备原点，自己确认。")
    else:
        print("  -> 默认 **不用**，antlever = [0, 0, 0]。要用加 --antlever-from-msg。")

    print("\n生成输出文件:")
    if args.imu_source == "vehicle":
        gyr_dps = a[:, C["vgyr"]:C["vgyr"] + 3]
        acc_g = a[:, C["vacc"]:C["vacc"] + 3]
        print("  IMU 源: vehicle_* (车体系，和姿态/杆臂同一个系)")
    else:
        gyr_dps = a[:, C["rgyr"]:C["rgyr"] + 3]
        acc_g = a[:, C["racc"]:C["racc"] + 3]
        print("  IMU 源: raw_* (设备系)。注意 msg.ins2body_angle = [%.3f, %.3f, %.3f] deg (Z-X-Y)"
              " 这个车体->设备的安装偏角没有被补偿，而 roll/pitch/yaw 是车体姿态，两者差这个角"
              % tuple(np.median(a[:, C["i2b"] + k]) for k in range(3)))

    imu_out, dts, rate, imu_dt = build_imu(sow, gyr_dps, acc_g, scale, args)
    gnss_out = build_gnss(a, sow, height, args)

    np.savetxt(os.path.join(outdir, "IMU.txt"), imu_out,
               fmt=["%.9f"] + ["%.12f"] * 6, delimiter=" ")
    np.savetxt(os.path.join(outdir, "GNSS-RTK.txt"), gnss_out,
               fmt=["%.9f", "%.10f", "%.10f", "%.4f", "%.4f", "%.4f", "%.4f"], delimiter=" ")

    bagpath = None
    if not args.no_bag:
        # truth 在 build_truth 之前调用，此处 truth 可能尚未赋值，先构建再传入
        truth_for_bag = build_truth(a, sow, week, height, sr, sp)
        bag_truth = truth_for_bag if args.bag_truth_topic else None
        bagpath = write_rosbag(imu_out, imu_dt, gnss_out, outdir, name + "_kfgins",
                               week, leaps, args, truth_out=bag_truth)

    truth = truth_for_bag if not args.no_bag else build_truth(a, sow, week, height, sr, sp)
    if not args.no_truth:
        np.savetxt(os.path.join(outdir, "truth.nav"), truth,
                   fmt=["%d", "%.9f", "%.10f", "%.10f"] + ["%.4f"] * 7, delimiter=" ")
        print("\n  truth.nav: %d 个历元, %.1f Hz (week tow lat lon h vN vE vD roll pitch yaw)"
              % (len(truth), rate_of(truth[:, 1])))
        print("        速度已从 ENU 转成 **NED(北东地)**、姿态是 **NED/前右下 deg**，")
        print("        和 KF_GINS_Navresult.nav 逐列同基准，直接相减即可 —— 别再转一次。")

    if not args.no_yaml:
        # starttime 必须 >= IMU.txt 的首行时间，否则 kf_gins.cpp:227 直接
        # "Process time ERROR!" 退出。IMU 首行比原始首帧晚一步(速率转增量少一行)，
        # 所以不能直接拿第一个 GNSS 历元当 starttime。
        t0 = max(float(imu_out[0, 0]), float(gnss_out[0, 0]))
        j = int(np.argmin(np.abs(truth[:, 1] - t0)))
        pos, vel_i, att_i = truth[j, 2:5], truth[j, 5:8], truth[j, 8:11]
        arw, vrw = estimate_imu_noise(imu_out, float(np.median(dts)))
        # 初始 std 用板卡自报值兜底放大，别比观测还紧
        posstd = np.maximum(a[j, C["pstd"]:C["pstd"] + 3] * 3.0, 0.05)
        velstd = np.maximum(np.array([a[j, C["vstd"] + 1], a[j, C["vstd"] + 0],
                                      a[j, C["vstd"] + 2]]) * 3.0, 0.05)
        attstd = np.maximum(a[j, C["estd"]:C["estd"] + 3] * 3.0, [0.1, 0.1, 0.2])
        with open(os.path.join(outdir, "kf-gins.yaml"), "w") as f:
            f.write(YAML_TEMPLATE.format(
                bag=args.input, topic=args.topic, scale=scale, week=week, leaps=leaps,
                imupath=os.path.join(outdir, "IMU.txt"),
                gnsspath=os.path.join(outdir, "GNSS-RTK.txt"), outputpath=outdir,
                imurate=rate, max_imu_gap=args.max_imu_gap, starttime=t0,
                pos=pos, vel=vel_i, att=att_i,
                posstd=posstd, velstd=velstd, attstd=attstd,
                jitter=100.0 * 1e-3 / nominal,
                arw=arw, vrw=vrw, gbstd=args.gbstd, abstd=args.abstd,
                lever=lever_frd, antlever=args.antlever,
                static_log=str(args.static_log).lower(), nhc=str(args.nhc).lower(),
                nhcblock=(NHC_BLOCK.format(nhc_lever=nhc_lever)
                          if (args.nhc and nhc_lever is not None) else "")))
        print("\n  估计的 IMU 噪声(上界): arw=%s deg/sqrt(hr), vrw=%s m/s/sqrt(hr)"
              % (np.round(arw, 4), np.round(vrw, 4)))
        print("  初始状态: pos=[%.9f, %.9f, %.4f]" % tuple(pos))
        print("            vel(NED)=[%.4f, %.4f, %.4f]  att=[%.3f, %.3f, %.3f] deg"
              % (vel_i[0], vel_i[1], vel_i[2], att_i[0], att_i[1], att_i[2]))

    print("\n输出目录: %s" % outdir)
    for fn in ("IMU.txt", "GNSS-RTK.txt", "truth.nav", "kf-gins.yaml", name + "_kfgins.bag"):
        fp = os.path.join(outdir, fn)
        if os.path.isfile(fp):
            print("  %-24s %8.1f MB" % (fn, os.path.getsize(fp) / 1e6))
    print("\n离线跑:  ./bin/KF-GINS %s" % os.path.join(outdir, "kf-gins.yaml"))
    print("画图:    python3 scripts/plot_navresult.py %s" % outdir)
    if bagpath:
        # 在线跑。给的参数是"和离线逐位一致"的那一套:
        #   rectangle 积分把增量原封不动还原; align_mode=config 用同一份 yaml 的初始状态;
        #   output_enu=false 保持 KF-GINS 原生的北东地/前右下, 好和 truth.nav 直接相减。
        print("\n在线跑(kf_gins_ros 节点, 和离线同一份数据):")
        print("  rosrun kf_gins_ros kf_gins_ros_node \\")
        print("      _config:=%s \\" % os.path.join(outdir, "kf-gins.yaml"))
        print("      _imu_topic:=%s _gnss_topic:=%s \\" % (args.bag_imu_topic, args.bag_gnss_topic))
        print("      _imu_frame:=%s _imu_integration:=rectangle \\" % args.bag_imu_frame)
        print("      _align_mode:=config _output_enu:=false")
        print("  rosbag play %s" % bagpath)
        if args.bag_time == "unix":
            print("  注意 bag 里是 UTC 时间戳, 节点输出的 stamp 也是 UTC; 要和 truth.nav 的")
            print("       周内秒对齐, 减去 %.3f 即可" % (week * SECONDS_PER_WEEK + GPS_UNIX_OFFSET - leaps))


if __name__ == "__main__":
    main()
