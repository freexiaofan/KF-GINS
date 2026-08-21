#!/usr/bin/python3
# -*- coding: utf-8 -*-

import os
import re

import numpy as np
import math as m
import matplotlib.pyplot as plt

# WGS84参数
WGS84_RA = 6378137.0
WGS84_E1 = 0.00669437999013
WGS84_WIE = 7.2921151467e-5

D2R = np.pi / 180.0
R2D = 180.0 / np.pi

# 位置图是否把每个历元画成一个点。
# 放大看的时候点能直接看出采样密度，这一点很要紧: KF-GINS 每个IMU历元输出一次(几百Hz)，
# 而参考轨迹通常只有几Hz。不画点的话，参考在小窗口里只有两三个点、被连成两三段直线，
# 看着"特别平滑"，很容易被误读成精度差异 —— 实际只是采样密度不对等。
# (实测: 某个 4.8 m 宽的窗口里 KF-GINS 有 239 点、参考只有 3 点; 把两者都降到 5 Hz 再比，
#  高频散布 RMS 分别是 0.0610 和 0.0612 m，平滑度其实一样。)
SHOW_POINTS = True

# 点大小按数据量取: 几十万点时给太大的点会糊成一片
NAV_POINT_STYLE = dict(marker='.', markersize=2.5, linewidth=0.8)
REF_POINT_STYLE = dict(marker='o', markersize=4.0, markerfacecolor='none',
                       markeredgewidth=0.8, linewidth=1.0)

# GNSS 原始观测的点。刻意做得比另两条显眼:
#   - 用 'x' 而不是 'o', 和参考轨迹的空心圆一眼能分开
#   - 不连线(linestyle='none'), 强调它是一个个离散观测而不是轨迹
#   - zorder 抬高, 压在密集的滤波曲线上面, 不然会被盖住
# 全程缩略图上点会显得密, 想稀疏一点就调 GNSS_POINT_EVERY(每N个画一个)
GNSS_POINT_STYLE = dict(linestyle='none', marker='x', markersize=9.0,
                        markeredgewidth=1.8, color='tab:green', zorder=5)
GNSS_POINT_EVERY = 1

# truth.nav 里的位置是哪个点的?
# 实测(见下)是 **DJI RTK 天线相位中心**, 不是 IMU 位置 —— apollo_bag2kfgins.py 的
# build_truth() 直接用 /dji_osdk_ros/rtk_position 的原始经纬高, 没做杆臂归算。
# 判据: 飞机在地面原地转向时, 天线绕转轴画圆。四段独立转向拟合出的机体系水平偏心
#   -0.276/+0.302, -0.283/+0.251, -0.115/+0.248, -0.285/+0.302  (R=0.27~0.42 m)
# 与 CAD_extrinsic.yaml 给的 RTK 天线偏心 -0.285/+0.313 (R=0.423 m) 吻合到 1~2 cm,
# 拟合残差仅 3~4 cm。若已归算到机体中心, 原地转向时位置应几乎不动(实测游走 0.31~0.72 m)。
#
# 所以画图时要把 truth 减掉这个杆臂, 换算成 IMU 位置, 才能和 KF-GINS 的输出直接比。
# 杆臂不写死, 由 loadcadextrinsic() 从 CAD_extrinsic.yaml 现算。
#
# 兜底值必须是 **0**, 不能放某个数据集的杆臂 —— 这里踩过坑:
# 兜底值原来硬编码成 HKairport 的 DJI RTK 杆臂 [-0.2849, 0.3129, -0.1073]。
# HKairport 自己有 CAD_extrinsic.yaml, 永远读得到真值, 所以兜底分支只会在**别的**
# 数据集上触发, 而那时这个值一定是错的。在 CHC 板卡的数据上(truth.nav 就是设备原点位置)
# 它给滤波轨迹凭空加了 Cbn*0.44 m: 直线段看着像固定偏移(实测 北+0.241 东+0.317 地-0.102),
# 过完 90 度弯又变成另一个方向, 于是"对齐平移后"的水平 RMS 从真实的 0.012 m 虚高到 0.142 m。
# 0 的含义是"truth.nav 本来就是 IMU 位置", 这是各转换脚本的默认产出形式, 猜错也只是不换算,
# 不会凭空造出偏移; 真要换算就把外参文件放进数据目录, 或显式改这里。
TRUTH_ANTLEVER = np.zeros(3)

# 可视化时所有位置统一归算到哪个物理点。
#   'rtk' = DJI RTK 天线相位中心 (truth.nav 的原始参考点, 无需换算)
#   'imu' = IMU 中心             (KF-GINS 输出的原始参考点, 无需换算)
# 三份数据的测量点本来在三个不同位置(两两相差 0.4 m 量级), 不统一就直接叠图/相减,
# 会看到杆臂大小的固定偏移, 而且随航向旋转成一段段台阶, 极易误判成"滤波没跟上观测"。
# 换算公式统一成一条: pos_at_target = pos_source + Cbn * (L_target - L_source)
# 其中 L_* 是该点在机体前右下系里的位置; 姿态各用各自数据源自带的(GNSS没有姿态, 借用滤波的)。
PLOT_REFERENCE = 'rtk'

# 评估相对精度时跳过开头这么多秒: 滤波初始收敛不代表稳态精度。
# (本例 initpos 取自 RTK 而观测是有 7 m 偏差的单机解, 起步要几秒滑过去)
ALIGN_SKIP = 20.0

# 相对位移误差的基线长度 [s]
RELATIVE_BASELINES = (1.0, 5.0, 10.0, 30.0)

# LiDAR 原点在 Livox 内置 IMU 系下的位置 [m]。Avia 内置 IMU 的轴向和 LiDAR 系平行
# (旋转为单位阵), 只差这个平移。取自 Avia 常用的那组值(FAST-LIO 的 avia.yaml)。
LIDAR_TO_IMU = np.array([0.04165, 0.02326, -0.0284])

# Livox 原始轴 -> 载体前右下 的旋转。用已验证的 DJI IMU 做 Wahba/SVD 标定的结果是
#     [[-0.0138 +0.9998 -0.0150]
#      [-0.0067 +0.0149 +0.9999]
#      [+0.9999 +0.0139 +0.0065]]
# 即置换 (y,z,x): livox y=前, z=右, x=下, 残余安装角只有 [+0.37,-0.80,+0.85] deg。
# 这里直接用这个置换 —— 残余不到 1 deg, 作用在 0.44 m 的杆臂上只有 8 mm 误差, 可忽略。
# (标定过程见 apollo_bag2kfgins.py 的 estimate_rotation; 注意标定只能用比力不能用角速度。)
LIVOX_TO_FRD = np.array([[0.0, 1.0, 0.0],
                         [0.0, 0.0, 1.0],
                         [1.0, 0.0, 0.0]])


def _style(is_ref=False, npoint=0):
    """位置图的线型。SHOW_POINTS 为假时退回纯线条。"""
    if not SHOW_POINTS:
        return dict(linewidth=1.0)
    style = dict(REF_POINT_STYLE if is_ref else NAV_POINT_STYLE)
    # 点太多就自动缩小，否则连成一片反而看不出密度
    if npoint > 200000:
        style['markersize'] = min(style['markersize'], 1.0)
    elif npoint > 50000:
        style['markersize'] = min(style['markersize'], 1.5)
    return style


# 计算子午圈半径和卯酉圈半径
# 输入参数: lat(纬度)[rad]
def radiusmn(lat):
    tmp = np.square(m.sin(lat))
    tmp = 1 - WGS84_E1 * tmp
    sqrttmp = np.sqrt(tmp)

    radm = WGS84_RA * (1 - WGS84_E1) / (sqrttmp * tmp)
    radn = WGS84_RA / sqrttmp
    return radm, radn


# 地理坐标系增量转成n系下坐标增量
# 参数: rm, rn 子午圈半径和卯酉圈半径; pos当前位置地理位置[rad, rad, m], drad(地理坐标系相对增量)[rad, rad, m]
# @param: return: dm, n系下增量
def drad2dm(rm, rn, pos, drad):
    dm = np.zeros([3, 1])
    dm[0] = drad[0] * (rm + pos[2])
    dm[1] = drad[1] * (rn + pos[2]) * m.cos(pos[0])
    dm[2] = -drad[2]
    return dm


def blh2ned(navresult, blh_station):
    """把结果中的大地坐标转到 blh_station 确定的局部n系, 返回 [北, 东, 地]"""
    rm, rn = radiusmn(blh_station[0])

    ned = np.zeros([len(navresult), 3])
    for i in range(len(navresult)):
        delta_blh = navresult[i, 2:5] - blh_station
        ned[i, :] = drad2dm(rm, rn, blh_station, delta_blh).reshape(1, 3)
    return ned


def loadcadextrinsic(cad_filepath, which='rtk'):
    """从 CAD_extrinsic.yaml 读天线外参, 并换算成 KF-GINS 用的 antlever(天线在IMU前右下系)。

    这个文件不是标准 yaml: 多个块用 '-----' 分隔, 每块的 data: [...] 后面跟一行注释说明
    这组数是什么。所以解析方式是"找 data: [...], 再看紧随其后的注释行"。
        #RTK antenna phase center in LiDAR frame              -> which='rtk'
        #Raw GNSS receiver antenna phase center in LiDAR frame -> which='raw'

    注意文件里给的是 **LiDAR 系** 下的坐标, 要两步换算:
        1) LiDAR 系 -> Livox 内置 IMU 系:  p_imu = p_lidar + LIDAR_TO_IMU
        2) -> 载体前右下:                  lever = LIVOX_TO_FRD @ p_imu
    读不到就返回 None, 由调用方决定兜底。
    """
    try:
        text = open(cad_filepath).read()
    except OSError:
        return None

    key = {'rtk': 'rtk antenna', 'raw': 'raw gnss'}[which]
    found = None
    for hit in re.finditer(r'data\s*:\s*\[([^\]]*)\]', text):
        tail = text[hit.end():hit.end() + 200].lower()
        note = tail.split('#', 1)[1].split('\n')[0] if '#' in tail else ''
        if key in note:
            found = [float(x) for x in hit.group(1).split(',')]
            break
    if found is None or len(found) != 3:
        return None

    p_lidar = np.array(found)
    p_imu = p_lidar + LIDAR_TO_IMU
    lever = LIVOX_TO_FRD @ p_imu
    print('  从 %s 读到%s天线: LiDAR系 %s -> IMU系 %s -> antlever(前右下) %s m'
          % (os.path.basename(cad_filepath), {'rtk': 'RTK', 'raw': '原始GNSS'}[which],
             np.round(p_lidar, 4), np.round(p_imu, 4), np.round(lever, 4)))
    return lever


def loadantlever(yaml_filepath):
    """从 kf-gins.yaml 里抠出 antlever。不用 yaml 库, 一行正则就够。

    为什么必须读它: KF-GINS 输出的是 **IMU 位置**, 而 GNSS 观测是 **天线位置**,
    两者天然差一个 Cbn*antlever。不扣掉就直接比, 会看到一个米级以下的固定偏移,
    很容易误判成"滤波没跟上观测"或"antlever 没生效"。
    """
    try:
        text = open(yaml_filepath).read()
    except OSError:
        return np.zeros(3)
    hit = re.search(r'^\s*antlever\s*:\s*\[([^\]]*)\]', text, re.M)
    if not hit:
        return np.zeros(3)
    return np.array([float(x) for x in hit.group(1).split(',')])


def bodyoffset(euler_deg, lever):
    """把机体系下的杆臂按逐历元姿态转到 n 系。返回 (N,3) 的 [北,东,地] 偏移。

    euler_deg: (N,3) 的 [横滚, 俯仰, 航向], 单位度。
    用法: n系下  天线位置 = IMU位置 + bodyoffset(euler, lever)
                 IMU位置  = 天线位置 - bodyoffset(euler, lever)
    """
    euler_deg = np.atleast_2d(euler_deg)
    off = np.zeros([len(euler_deg), 3])
    if not np.any(lever):
        return off
    for i in range(len(euler_deg)):
        r, p_, y = euler_deg[i] * D2R
        cbn = (np.array([[m.cos(y), -m.sin(y), 0], [m.sin(y), m.cos(y), 0], [0, 0, 1]])
               @ np.array([[m.cos(p_), 0, m.sin(p_)], [0, 1, 0], [-m.sin(p_), 0, m.cos(p_)]])
               @ np.array([[1, 0, 0], [0, m.cos(r), -m.sin(r)], [0, m.sin(r), m.cos(r)]]))
        off[i] = cbn @ lever
    return off


def diagnose_lever(euler_deg, err_ned, tag='滤波-参考'):
    """判断"滤波和参考之间的固定偏移"是杆臂没归算, 还是真的漂了。

    判据是**同一个偏移在哪个坐标系里是常值**:
      - 杆臂没归算  -> 偏移 = Cbn*L, 在**机体系**里是常值, 在 n 系里随航向转;
      - 真的漂了/有共模偏差 -> 在 **n 系**里是常值(共模), 或者干脆两个系里都不稳。
    所以把偏移转到机体系, 比较两个系里的标准差: 机体系明显更小就是杆臂问题,
    并且此时机体系的均值**就是**缺的那个杆臂, 可以直接填回去。
    (这个函数是踩了坑才加的: 兜底杆臂用错数据集的值, 结果水平 RMS 从 0.012 虚高到 0.142 m,
     而图上看起来就是"一个固定偏移", 光看 n 系的数完全分不出是哪种原因。)
    """
    euler_deg = np.atleast_2d(euler_deg)
    err_b = np.zeros_like(err_ned)
    for i in range(len(err_ned)):
        r, p_, y = euler_deg[i] * D2R
        cbn = (np.array([[m.cos(y), -m.sin(y), 0], [m.sin(y), m.cos(y), 0], [0, 0, 1]])
               @ np.array([[m.cos(p_), 0, m.sin(p_)], [0, 1, 0], [-m.sin(p_), 0, m.cos(p_)]])
               @ np.array([[1, 0, 0], [0, m.cos(r), -m.sin(r)], [0, m.sin(r), m.cos(r)]]))
        err_b[i] = cbn.T @ err_ned[i]
    mn, mb = err_ned.mean(axis=0), err_b.mean(axis=0)
    sn, sb = err_ned.std(axis=0), err_b.std(axis=0)
    print('  %s 偏移: n系 均值 %s 标准差 %s' % (tag, np.round(mn, 3), np.round(sn, 3)))
    print('  %s 偏移: 机体系 均值 %s 标准差 %s' % (' ' * len(tag), np.round(mb, 3), np.round(sb, 3)))
    if np.linalg.norm(mb) < 0.05:
        print('    -> 偏移本身就很小(%.3f m), 没有杆臂问题' % np.linalg.norm(mb))
        return None
    hn, hb = np.linalg.norm(sn[:2]), np.linalg.norm(sb[:2])
    if hb < 0.5 * hn:
        print('    -> **像是杆臂没归算**: 机体系水平散布 %.3f m 远小于 n 系的 %.3f m,'
              ' 说明偏移随航向旋转。' % (hb, hn))
        print('       缺的杆臂(前右下) ≈ %s m。要么把它填进 TRUTH_ANTLEVER/外参文件,'
              % np.round(mb, 4))
        print('       要么确认 truth.nav 和滤波输出本来就是同一个物理点(那就该是 0)。')
        return mb
    print('    -> 机体系散布 %.3f m 并不比 n 系的 %.3f m 小, 不像杆臂,'
          ' 更像共模偏差或真实漂移' % (hb, hn))
    return None


def interp_euler(times, navresult):
    """把 navresult 的姿态插值到给定时刻。航向先解缠, 免得在 0/360 跳变处插出错值。"""
    return np.column_stack([
        np.interp(times, navresult[:, 1], navresult[:, 8]),
        np.interp(times, navresult[:, 1], navresult[:, 9]),
        np.interp(times, navresult[:, 1],
                  np.rad2deg(np.unwrap(np.deg2rad(navresult[:, 10])))),
    ])


def loadgnss(gnss_filepath):
    """读 GNSS-RTK.txt。它的列布局和 .nav 不一样(没有GPS周那一列):
           周内秒 纬度[deg] 经度[deg] 高程[m] std_N std_E std_D
    这里补一列凑成和 .nav 一致的 [_, 周内秒, 纬度, 经度, 高程, ...], 好复用 blh2ned。
    """
    raw = np.loadtxt(gnss_filepath)
    gnss = np.zeros([len(raw), max(raw.shape[1] + 1, 8)])
    gnss[:, 1:5] = raw[:, 0:4]          # 周内秒, 纬度, 经度, 高程
    gnss[:, 5:8] = raw[:, 4:7]          # std N/E/D
    gnss[:, 2:4] = gnss[:, 2:4] * D2R
    return gnss


def plotNavresult(navresult_filepath, refresult_filepath=None, gnss_filepath=None,
                  yaml_filepath=None, truth_antlever=None, cad_filepath=None):
    """绘制导航结果。所有位置统一归算到同一个物理点再比较(见 PLOT_REFERENCE)。

    为什么要统一: 三份数据的位置本来在三个不同的物理点上 ——
        KF-GINS 输出  : IMU 位置                     (不用动)
        GNSS-RTK.txt  : GNSS 天线相位中心            (减 kf-gins.yaml 里的 antlever)
        truth.nav     : DJI RTK 天线相位中心         (减 TRUTH_ANTLEVER)
    这三个点在本数据集里两两相差 0.4 m 量级。不归算就直接叠图/相减, 会看到杆臂大小的
    固定偏移, 而且它随航向旋转成一段段台阶, 极易被误判成"滤波没跟上观测"或"参数没生效"。
    truth_antlever 传 [0,0,0] 表示 truth 本来就是 IMU 位置。
    """

    navresult = np.loadtxt(navresult_filepath)
    navresult[:, 2:4] = navresult[:, 2:4] * D2R

    # 小范围内将位置转到第一个位置确定的n系, 参考轨迹和GNSS都用同一个原点才能直接比
    blh_station = navresult[0, 2:5]
    pos = blh2ned(navresult, blh_station)

    # 各数据源的测量点在机体前右下系里的位置
    if truth_antlever is None and cad_filepath is not None:
        truth_antlever = loadcadextrinsic(cad_filepath, 'rtk')
    if truth_antlever is None:
        truth_antlever = TRUTH_ANTLEVER
        print('  [兜底] 没能从外参文件读到RTK天线外参, 用内置默认值 %s m%s'
              % (np.round(truth_antlever, 4),
                 ' (即认为 truth.nav 本来就是 IMU 位置, 不做换算)'
                 if not np.any(truth_antlever) else ''))
    gnss_lever = loadantlever(yaml_filepath) if yaml_filepath else np.zeros(3)

    target = truth_antlever if PLOT_REFERENCE == 'rtk' else np.zeros(3)
    # truth 的杆臂是 0 时 'rtk' 和 'imu' 是同一个点, 别再打印"归算到RTK天线"误导人
    target_name = 'RTK天线' if (PLOT_REFERENCE == 'rtk' and np.any(target)) else 'IMU'
    print('  所有位置统一归算到 **%s** (PLOT_REFERENCE=%r)' % (target_name, PLOT_REFERENCE))

    # KF-GINS 输出的是 IMU 位置(L=0), 推到目标点
    if np.any(target):
        pos = pos + bodyoffset(navresult[:, 8:11], target)
        print('    KF-GINS : IMU  -> %s, 加 Cbn*%s m' % (target_name, np.round(target, 4)))

    refresult, refpos = None, None
    if refresult_filepath is not None:
        refresult = np.loadtxt(refresult_filepath)
        refresult[:, 2:4] = refresult[:, 2:4] * D2R
        refpos = blh2ned(refresult, blh_station)
        # truth 的测量点是 RTK 天线, 用 truth 自己的姿态换算
        dl = target - truth_antlever
        if np.any(dl):
            refpos = refpos + bodyoffset(refresult[:, 8:11], dl)
            print('    truth   : RTK天线 -> %s, 加 Cbn*%s m' % (target_name, np.round(dl, 4)))
        else:
            print('    truth   : 本来就是 %s, 不用换算' % target_name)
        print('plotting estimated navigation result with reference!')
    else:
        print('plotting estimated navigation result!')

    gnss, gnsspos = None, None
    if gnss_filepath is not None:
        gnss = loadgnss(gnss_filepath)
        gnsspos = blh2ned(gnss, blh_station)
        # GNSS 观测的测量点是它自己的天线; 它没有姿态, 借用滤波结果的姿态
        dl = target - gnss_lever
        if np.any(dl):
            gnsspos = gnsspos + bodyoffset(interp_euler(gnss[:, 1], navresult), dl)
            print('    GNSS观测: 自身天线 -> %s, 加 Cbn*%s m' % (target_name, np.round(dl, 4)))
        else:
            print('    GNSS观测: 本来就是 %s, 不用换算' % target_name)

    def addref(xdata, ycols, labels):
        """在当前figure上叠加参考轨迹"""
        if refresult is None:
            return labels
        for k, col in enumerate(ycols):
            plt.plot(xdata, refresult[:, col], '--', linewidth=1.0,
                     color=plt.rcParams['axes.prop_cycle'].by_key()['color'][k])
        return [s + ' (KF-GINS)' for s in labels] + [s + ' (Ref)' for s in labels]

    # 采样率不一样时，把点数打出来，看图时心里有数
    def _rate(arr):
        span = arr[-1, 1] - arr[0, 1]
        return len(arr) / span if span > 0 else float('nan')

    print('  KF-GINS: %d 点, %.1f Hz' % (len(navresult), _rate(navresult)))
    if refresult is not None:
        print('  参考    : %d 点, %.1f Hz' % (len(refresult), _rate(refresult)))
        print('  注意两者采样率差 %.0f 倍, 放大对比平滑度时要按这个折算'
              % max(_rate(navresult) / _rate(refresult), _rate(refresult) / _rate(navresult)))

    nav_style = _style(False, len(navresult))
    ref_style = _style(True, len(refresult) if refresult is not None else 0)

    # 绘图
    plt.figure('horizontal position')
    plt.plot(pos[:, 1], pos[:, 0], label='KF-GINS', **nav_style)
    if refpos is not None:
        plt.plot(refpos[:, 1], refpos[:, 0], linestyle='--', label='Reference', **ref_style)
        plt.legend()
    plt.axis('equal')
    plt.xlabel('East [m]')
    plt.ylabel('North [m]')
    plt.title('Horizontal Position (all referenced to %s)' % target_name)
    plt.grid()
    plt.tight_layout()

    # GNSS 观测 vs 滤波结果。GNSS 是喂给滤波器的原始位置, 点画出来能直观看到
    # 滤波把状态从观测拉开了多少、以及观测本身的散布有多大。
    if gnsspos is not None:
        plt.figure('gnss vs filtered')
        every = max(int(GNSS_POINT_EVERY), 1)
        plt.plot(gnsspos[::every, 1], gnsspos[::every, 0],
                 label='GNSS obs (before filtering)', **GNSS_POINT_STYLE)
        # 三条线现在都在 IMU 点上, 可以直接叠着看
        plt.plot(pos[:, 1], pos[:, 0], label='KF-GINS (after filtering)', **nav_style)
        if refpos is not None:
            plt.plot(refpos[:, 1], refpos[:, 0], linestyle='--', label='Reference', **ref_style)
        plt.legend(fontsize=8)
        plt.axis('equal')
        plt.xlabel('East [m]')
        plt.ylabel('North [m]')
        plt.title('GNSS Observation vs Filtered (all referenced to %s)' % target_name)
        plt.grid()
        plt.tight_layout()

        # 滤波结果减去 GNSS 观测。两者都已经归算到 IMU 点了, 所以这个差里不含杆臂,
        # 均值应该接近 0 —— 这本身就是一次杆臂自检: 如果均值明显不为零且随航向变成台阶,
        # 说明某个 antlever 给错了(或者符号反了)。
        # 上子图 n 系看绝对量, 下子图旋到机体系看是否真的与航向无关;
        # 机体系的标准差才是滤波和观测真正的分歧, 应该和 GNSS 标准差同量级或更小。
        plt.figure('filtered - gnss')
        navpos_at_gnss = np.column_stack(
            [np.interp(gnss[:, 1], navresult[:, 1], pos[:, k]) for k in range(3)])
        diff = navpos_at_gnss - gnsspos
        inside = (gnss[:, 1] >= navresult[0, 1]) & (gnss[:, 1] <= navresult[-1, 1])

        # 旋到机体系。杆臂已经扣掉了, 所以机体系均值应该接近 0
        att = interp_euler(gnss[:, 1], navresult)
        diff_b = np.zeros_like(diff)
        for i in range(len(diff)):
            r, p_, y = att[i] * D2R
            cbn = (np.array([[m.cos(y), -m.sin(y), 0], [m.sin(y), m.cos(y), 0], [0, 0, 1]])
                   @ np.array([[m.cos(p_), 0, m.sin(p_)], [0, 1, 0], [-m.sin(p_), 0, m.cos(p_)]])
                   @ np.array([[1, 0, 0], [0, m.cos(r), -m.sin(r)], [0, m.sin(r), m.cos(r)]]))
            diff_b[i] = cbn.T @ diff[i]

        ax = plt.subplot(2, 1, 1)
        for k, name in enumerate(['North', 'East', 'Down']):
            ax.plot(gnss[inside, 1], diff[inside, k], linewidth=0.8, label=name)
        ax.plot(gnss[inside, 1], gnss[inside, 5], 'k--', linewidth=0.8, label='GNSS std')
        ax.plot(gnss[inside, 1], -gnss[inside, 5], 'k--', linewidth=0.8)
        ax.legend(ncol=4, fontsize=8)
        ax.set_ylabel('n-frame [m]')
        ax.set_title('Filtered minus GNSS observation (both at %s)  -  n-frame' % target_name)
        ax.grid()

        ax = plt.subplot(2, 1, 2)
        for k, name in enumerate(['Forward', 'Right', 'Down']):
            ax.plot(gnss[inside, 1], diff_b[inside, k], linewidth=0.8, label=name)
        ax.plot(gnss[inside, 1], gnss[inside, 5], 'k--', linewidth=0.8, label='GNSS std')
        ax.plot(gnss[inside, 1], -gnss[inside, 5], 'k--', linewidth=0.8)
        ax.legend(ncol=4, fontsize=8)
        ax.set_xlabel('Time [s]')
        ax.set_ylabel('body-frame [m]')
        ax.set_title('body-frame: mean should be ~0; a heading-dependent step means antlever is wrong')
        ax.grid()
        plt.tight_layout()

        print('  滤波 - GNSS  n系 : 均值 %s  标准差 %s m'
              % (np.round(diff[inside].mean(axis=0), 4), np.round(diff[inside].std(axis=0), 4)))
        print('  滤波 - GNSS  机体系: 均值 %s  标准差 %s m'
              % (np.round(diff_b[inside].mean(axis=0), 4), np.round(diff_b[inside].std(axis=0), 4)))
        print('  杆臂自检: 扣掉 antlever 后机体系均值应接近0, 实际 %s m'
              % np.round(diff_b[inside].mean(axis=0), 4))
        print('  GNSS 自报标准差    : 均值 N/E/D = %.4f / %.4f / %.4f m'
              % (gnss[inside, 5].mean(), gnss[inside, 6].mean(), gnss[inside, 7].mean()))

    plt.figure('height')
    plt.plot(navresult[:, 1], blh_station[2] - pos[:, 2], label='KF-GINS', **nav_style)
    if gnsspos is not None:
        every = max(int(GNSS_POINT_EVERY), 1)
        style = dict(GNSS_POINT_STYLE)
        style['markersize'] = style['markersize'] * 0.7   # 时间轴上点更密, 稍微收一点
        # gnsspos 的第3列是"地"(向下为正), 转回高程要取负再加原点高
        plt.plot(gnss[::every, 1], blh_station[2] - gnsspos[::every, 2],
                 label='GNSS obs', **style)
    if refpos is not None:
        plt.plot(refresult[:, 1], blh_station[2] - refpos[:, 2],
                 linestyle='--', label='Reference', **ref_style)
    if gnss is not None or refresult is not None:
        plt.legend()
    plt.xlabel('Time [s]')
    plt.ylabel('Height [m]')
    plt.title('Height (all referenced to %s)' % target_name)
    plt.grid()
    plt.tight_layout()

    # ---------------- 平移对齐后的轨迹, 以及局部精度 ----------------
    # 为什么只对齐平移, 不做旋转和缩放:
    # 这里的系统偏差来自 GNSS 单机解的共模误差(电离层延迟、卫星轨道钟差), 在局部范围内
    # 就是 n 系下的一个平移(实测北 +6.98 东 -1.34 m)。加旋转/缩放(Helmert)去拟合会把
    # 真实的姿态误差和尺度误差也一起吸收掉, 反而看不出问题。所以只减平移。
    if refpos is not None:
        refat = np.column_stack(
            [np.interp(navresult[:, 1], refresult[:, 1], refpos[:, k]) for k in range(3)])
        inref = ((navresult[:, 1] >= refresult[0, 1]) & (navresult[:, 1] <= refresult[-1, 1]))
        # 跳过开头, 初始收敛段不代表稳态精度
        inref &= navresult[:, 1] > navresult[0, 1] + ALIGN_SKIP
        err = pos - refat
        shift = err[inref].mean(axis=0)
        aligned = pos - shift

        print('\n  --- 相对精度(只对齐平移) ---')
        print('  扣掉的常值偏移: 北 %+.3f 东 %+.3f 地 %+.3f m (模 %.3f m)'
              % (shift[0], shift[1], shift[2], np.linalg.norm(shift[:2])))
        # 这个偏移是杆臂没归算还是真漂了? 转到机体系看谁更像常值。
        diagnose_lever(navresult[inref, 8:11], err[inref])
        res = err[inref] - shift
        hz = np.hypot(res[:, 0], res[:, 1])
        print('  对齐后 水平误差 RMS=%.3f p50=%.3f p90=%.3f max=%.3f m'
              % (float(np.sqrt(np.mean(hz ** 2))), *np.percentile(hz, [50, 90]), hz.max()))
        print('  对齐后 高程误差 RMS=%.3f max=%.3f m'
              % (float(np.sqrt(np.mean(res[:, 2] ** 2))), np.abs(res[:, 2]).max()))

        # 相对位移误差: 比较两条轨迹在同一时间间隔内"走了多远、走向哪"。
        # 它对常值偏移和慢漂移都免疫, 是真正衡量局部精度的指标。
        print('  相对位移误差(对常值偏移和慢漂移免疫):')
        rate = len(navresult) / (navresult[-1, 1] - navresult[0, 1])
        for base in RELATIVE_BASELINES:
            lag = max(int(base * rate), 1)
            if lag >= int(inref.sum()) - 1:
                continue
            i0 = np.where(inref)[0]
            i0 = i0[i0 + lag < len(pos)]
            dp = pos[i0 + lag] - pos[i0]
            dr = refat[i0 + lag] - refat[i0]
            d = dp - dr
            dist = np.linalg.norm(dr[:, :2], axis=1)
            e = np.hypot(d[:, 0], d[:, 1])
            ok = dist > 0.5
            print('    基线 %5.1f s (中位移动 %6.2f m): 水平位移误差 RMS=%.3f max=%.3f m'
                  % (base, np.median(dist), float(np.sqrt(np.mean(e ** 2))), e.max())
                  + ('  = 里程的 %.2f%%' % (100 * float(np.sqrt(np.mean(e[ok] ** 2)))
                                            / np.median(dist[ok])) if ok.sum() else ''))

        plt.figure('aligned trajectory')
        plt.plot(refpos[:, 1], refpos[:, 0], linestyle='--', label='Reference', **ref_style)
        plt.plot(aligned[:, 1], aligned[:, 0], label='KF-GINS (shift removed)', **nav_style)
        plt.legend()
        plt.axis('equal')
        plt.xlabel('East [m]')
        plt.ylabel('North [m]')
        plt.title('Trajectory after removing the constant offset (%.2f m)' % np.linalg.norm(shift[:2]))
        plt.grid()
        plt.tight_layout()

        plt.figure('aligned error')
        ax = plt.subplot(2, 1, 1)
        for k, name in enumerate(['North', 'East', 'Down']):
            ax.plot(navresult[inref, 1], res[:, k], linewidth=0.8, label=name)
        ax.legend(ncol=3, fontsize=8)
        ax.set_ylabel('Error [m]')
        ax.set_title('Position error after removing the constant offset')
        ax.grid()
        # 沿轨/横向: 常值偏移已扣掉, 这里看的是残余误差在航迹方向上的分布
        crs = np.arctan2(np.gradient(refat[:, 1]), np.gradient(refat[:, 0]))[inref]
        ax = plt.subplot(2, 1, 2)
        ax.plot(navresult[inref, 1], res[:, 0] * np.cos(crs) + res[:, 1] * np.sin(crs),
                linewidth=0.8, label='Along-track')
        ax.plot(navresult[inref, 1], -res[:, 0] * np.sin(crs) + res[:, 1] * np.cos(crs),
                linewidth=0.8, label='Cross-track')
        ax.legend(ncol=2, fontsize=8)
        ax.set_xlabel('Time [s]')
        ax.set_ylabel('Error [m]')
        ax.grid()
        plt.tight_layout()

    plt.figure('velocity')
    plt.plot(navresult[:, 1], navresult[:, 5:8])
    legend = addref(refresult[:, 1] if refresult is not None else None,
                    [5, 6, 7], ['North', 'East', 'Down'])
    plt.legend(legend)
    plt.xlabel('Time [s]')
    plt.ylabel('Velocity [m/s]')
    plt.title('Velocity')
    plt.grid()
    plt.tight_layout()

    plt.figure('attitude')
    plt.plot(navresult[:, 1], navresult[:, 8:11])
    legend = addref(refresult[:, 1] if refresult is not None else None,
                    [8, 9, 10], ['Roll', 'Pitch', 'Yaw'])
    plt.legend(legend)
    plt.xlabel('Time [s]')
    plt.ylabel('Angle [deg]')
    plt.title('Attitude')
    plt.grid()
    plt.tight_layout()

    plt.show()


def plotIMUerror(imuerr_filepath):

    imuerr = np.loadtxt(imuerr_filepath)
    print('plotting estimated IMU error!')

    plt.figure('gyro bias')
    plt.plot(imuerr[:, 0], imuerr[:, 1:4])
    plt.legend(['X', 'Y', 'Z'])
    plt.xlabel('Time [s]')
    plt.ylabel('Bias [deg/h]')
    plt.title('Gyroscope Bias')
    plt.grid()
    plt.tight_layout()

    plt.figure('accel bias')
    plt.plot(imuerr[:, 0], imuerr[:, 4:7])
    plt.legend(['X', 'Y', 'Z'])
    plt.xlabel('Time [s]')
    plt.ylabel('Bias [mGal]')
    plt.title('Accelerometer Bias')
    plt.grid()
    plt.tight_layout()

    plt.figure('gyro scale')
    plt.plot(imuerr[:, 0], imuerr[:, 7:10])
    plt.legend(['X', 'Y', 'Z'])
    plt.xlabel('Time [s]')
    plt.ylabel('Scale [ppm]')
    plt.title('Gyroscope Scale')
    plt.grid()
    plt.tight_layout()

    plt.figure('accel scale')
    plt.plot(imuerr[:, 0], imuerr[:, 10:13])
    plt.legend(['X', 'Y', 'Z'])
    plt.xlabel('Time [s]')
    plt.ylabel('Scale [ppm]')
    plt.title('Accelerometer Scale')
    plt.grid()
    plt.tight_layout()

    plt.show()


def plotNavError(navresult_filepath, refresult_filepath):

    naverror = calcNavresultError(navresult_filepath, refresult_filepath)
    print('calculate mavigtion result error finished!')
    print('plotting navigation error!')

    # 绘制误差曲线
    plt.figure('position error')
    plt.plot(naverror[:, 1], naverror[:, 2:5])
    plt.legend(['North', 'East', 'Down'])
    plt.xlabel('Time [s]')
    plt.ylabel('Error [m]')
    plt.title('Position Error')
    plt.grid()
    plt.tight_layout()

    plt.figure('velocity error')
    plt.plot(naverror[:, 1], naverror[:, 5:8])
    plt.legend(['North', 'East', 'Down'])
    plt.xlabel('Time [s]')
    plt.ylabel('Error [m/s]')
    plt.title('Velocity Error')
    plt.grid()
    plt.tight_layout()

    plt.figure('attitude error')
    plt.plot(naverror[:, 1], naverror[:, 8:11])
    plt.legend(['Roll', 'Pitch', 'Yaw'])
    plt.xlabel('Time [s]')
    plt.ylabel('Error [deg]')
    plt.title('Attitude Error')
    plt.grid()
    plt.tight_layout()

    plt.show()


def plotSTD(std_filepath):

    std = np.loadtxt(std_filepath)
    print('plotting estimated STD!')

    plt.figure('position std')
    plt.plot(std[:, 0], std[:, 1:4])
    plt.legend(['North', 'East', 'Down'])
    plt.xlabel('Time [s]')
    plt.ylabel('STD [m]')
    plt.title('Position STD')
    plt.grid()
    plt.tight_layout()

    plt.figure('velocity std')
    plt.plot(std[:, 0], std[:, 4:7])
    plt.legend(['North', 'East', 'Down'])
    plt.xlabel('Time [s]')
    plt.ylabel('STD [m/s]')
    plt.title('Velocity STD')
    plt.grid()
    plt.tight_layout()

    plt.figure('attitude std')
    plt.plot(std[:, 0], std[:, 7:10])
    plt.legend(['Roll', 'Pitch', 'Yaw'])
    plt.xlabel('Time [s]')
    plt.ylabel('STD [deg]')
    plt.title('Attitude STD')
    plt.grid()
    plt.tight_layout()

    plt.figure('gyrobias std')
    plt.plot(std[:, 0], std[:, 10:13])
    plt.legend(['X', 'Y', 'Z'])
    plt.xlabel('Time [s]')
    plt.ylabel('STD [deg/h]')
    plt.title('Gyroscope Bias STD')
    plt.grid()
    plt.tight_layout()

    plt.figure('accelbias std')
    plt.plot(std[:, 0], std[:, 13:16])
    plt.legend(['X', 'Y', 'Z'])
    plt.xlabel('Time [s]')
    plt.ylabel('STD [mGal]')
    plt.title('Accelerometer Bias STD')
    plt.grid()
    plt.tight_layout()

    plt.figure('gyroscale std')
    plt.plot(std[:, 0], std[:, 16:19])
    plt.legend(['X', 'Y', 'Z'])
    plt.xlabel('Time [s]')
    plt.ylabel('STD [ppm]')
    plt.title('Gyroscope Scale STD')
    plt.grid()
    plt.tight_layout()

    plt.figure('accelscale std')
    plt.plot(std[:, 0], std[:, 19:22])
    plt.legend(['X', 'Y', 'Z'])
    plt.xlabel('Time [s]')
    plt.ylabel('STD [ppm]')
    plt.title('Accelerometer Scale STD')
    plt.grid()
    plt.tight_layout()

    plt.show()


def calcNavresultError(navresult_filepath, refresult_filepath):

    navresult = np.loadtxt(navresult_filepath)
    refresult = np.loadtxt(refresult_filepath)

    # 航向角平滑
    for i in range(1, len(navresult)):
        if navresult[i, 10] - navresult[i - 1, 10] < -180:
            navresult[i:, 10] = navresult[i:, 10] + 360
        if navresult[i, 10] - navresult[i - 1, 10] > 180:
            navresult[i:, 10] = navresult[i:, 10] - 360

    for i in range(1, len(refresult)):
        if refresult[i, 10] - refresult[i - 1, 10] < -180:
            refresult[i:, 10] = refresult[i:, 10] + 360
        if refresult[i, 10] - refresult[i - 1, 10] > 180:
            refresult[i:, 10] = refresult[i:, 10] - 360

    # 找到数据重合部分，参考结果内插到测试结果
    start_time = refresult[0, 1] if refresult[0, 1] >= navresult [0, 1] else navresult [0, 1]
    end_time = refresult[-1, 1] if refresult[-1, 1] <= navresult [-1, 1] else navresult [-1, 1]
    start_index = np.argwhere(navresult[:, 1] >= start_time)[0, 0]
    end_index = np.argwhere(navresult[:, 1] <= end_time)[-1, 0]
    navresult = navresult[start_index:end_index, :]
    navresult[:, 2:4] = navresult[:, 2:4] * D2R
    refresult[:, 2:4] = refresult[:, 2:4] * D2R

    refinter = np.zeros_like(navresult)
    refinter[:, 1] = navresult[:, 1]
    for col in range(2, 11):
        refinter[:, col] = np.interp(navresult[:, 1], refresult[:, 1], refresult[:, col])

    # 计算误差
    naverror = np.zeros_like(navresult)
    naverror[:, 1] = navresult[:, 1]
    naverror[:, 2:11] = navresult[:, 2:11] - refinter[:, 2:11]

    # 航向角误差处理
    for i in range(len(naverror)):
        if naverror[i, 10] > 180:
            naverror[i, 10] -= 360
        if naverror[i, 10] < -180:
            naverror[i, 10] += 360

    # 位置误差转到第一个位置确定的n系
    blh_station = navresult[0, 2:5]
    rm, rn = radiusmn(blh_station[0])
    for i in range(len(naverror)):
        naverror[i, 2:5] = drad2dm(rm, rn, blh_station, naverror[i, 2:5]).reshape(1, 3)

    return naverror


if __name__ == '__main__':

    # working_dir = '/home/tyjt/Desktop/ros_ws/src/KF-GINS/dataset/'
    # working_dir = '/home/tyjt/Desktop/ros_ws/src/KF-GINS/dataset/fulu_gnss_imu/'
    # working_dir = '/home/tyjt/Desktop/drivewise_v101/data/0729_pose/'
    # working_dir = '/home/tyjt/Desktop/drivewise_v101/data/0729_pose/'
    # working_dir = "/home/tyjt/Desktop/drivewise_v101/data/0805/turn_kfgins"
    # working_dir = "/mnt/nvme0n1p2/demo/CHTunnel_kfgins"
    # working_dir = "/mnt/nvme0n1p2/demo/HKairport_livox"
    working_dir = "/mnt/nvme0n1p2/demo/id4_2026-04-08-14-36-00_3_kfgins"

    

    print('working_dir: ', working_dir)

    # 导航结果和导航误差
    navresult_filepath = working_dir + '/KF_GINS_Navresult.nav'
    refresult_filepath = working_dir + '/truth.nav'
    # 送进滤波器的GNSS观测, 用来看滤波前后的位置变化(不想看就把第三个参数去掉)
    gnss_filepath = working_dir + '/GNSS-RTK.txt'
    # 导航结果, 传入参考轨迹则一起画出来对比(不想对比就把第二个参数去掉)
    # kf-gins.yaml: 从里面读 antlever, 把滤波位置推到天线处再和GNSS比
    yaml_filepath = working_dir + '/kf-gins.yaml'
    # 外参文件: truth.nav 是 DJI RTK 天线位置, 要靠它换算成 IMU 位置才能和滤波输出直接比。
    # 先在数据目录里找, 再回退到上一级(两种放法都见过)。
    cad_filepath = None
    for cand in (working_dir + '/CAD_extrinsic.yaml',
                 os.path.dirname(working_dir.rstrip('/')) + '/CAD_extrinsic.yaml'):
        if os.path.isfile(cand):
            cad_filepath = cand
            break
    if cad_filepath is None:
        print('没找到 CAD_extrinsic.yaml, truth 的杆臂将用内置默认值')
    plotNavresult(navresult_filepath, refresult_filepath, gnss_filepath, yaml_filepath,
                  cad_filepath=cad_filepath)
    # 计算并绘制导航误差
    # plotNavError(navresult_filepath, refresult_filepath)

    # 估计的IMU误差
    imuerr_filepath = working_dir + '/KF_GINS_IMU_ERR.txt'
    # plotIMUerror(imuerr_filepath)

    # 估计的导航状态标准差和IMU误差标准差
    std_filepath = working_dir + '/KF_GINS_STD.txt'
    # plotSTD(std_filepath)
