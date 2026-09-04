# KF-GINS 原理与实现笔记

> 项目来源：武汉大学 i2Nav 组，作者 Liqiang Wang  
> 项目全称：**An EKF-Based GNSS/INS Integrated Navigation System**  
> 核心思想：以 IMU 机械编排（INS Mechanization）为系统模型，以 GNSS 位置为观测，通过扩展卡尔曼滤波（EKF）融合两种传感器，实现高精度位置/速度/姿态（PVA）解算，并同时估计 IMU 误差。

---

## 目录

0. [KF → EKF → ESKF 入门推导](#0-kf--ekf--eskf-入门推导)
1. [系统框架与文件结构](#1-系统框架与文件结构)
2. [坐标系与基础定义](#2-坐标系与基础定义)
3. [数据类型与状态向量](#3-数据类型与状态向量)
4. [IMU 误差模型](#4-imu-误差模型)
5. [INS 机械编排算法](#5-ins-机械编排算法)
6. [EKF 误差状态方程](#6-ekf-误差状态方程)
7. [GNSS 观测更新](#7-gnss-观测更新)
8. [时间同步与内插策略](#8-时间同步与内插策略)
9. [状态反馈（闭环校正）](#9-状态反馈闭环校正)
10. [主处理流程](#10-主处理流程)
11. [关键数学知识点](#11-关键数学知识点)
12. [配置参数说明](#12-配置参数说明)

---

## 0. KF → EKF → ESKF 入门推导

> 本节从零推导三种滤波器，建立从基础到本项目所用方法的完整认知链路。

---

### 0.1 卡尔曼滤波（KF）——线性最优估计

#### 问题设定

设系统状态为 $\mathbf{x}_k$，满足**线性离散**模型：

$$\mathbf{x}_k = \mathbf{A}\mathbf{x}_{k-1} + \mathbf{B}\mathbf{u}_k + \mathbf{w}_k, \quad \mathbf{w}_k \sim \mathcal{N}(\mathbf{0}, \mathbf{Q})$$

$$\mathbf{z}_k = \mathbf{H}\mathbf{x}_k + \mathbf{v}_k, \quad \mathbf{v}_k \sim \mathcal{N}(\mathbf{0}, \mathbf{R})$$

其中 $\mathbf{A}$ 是状态转移矩阵，$\mathbf{H}$ 是观测矩阵，$\mathbf{Q}$、$\mathbf{R}$ 分别是过程噪声和观测噪声协方差。

#### 目标

在已知历史观测 $\{\mathbf{z}_1, \ldots, \mathbf{z}_k\}$ 的条件下，找到 $\mathbf{x}_k$ 的**最小均方误差（MMSE）估计** $\hat{\mathbf{x}}_k$。

#### 推导思路

设估计误差 $\mathbf{e}_k = \mathbf{x}_k - \hat{\mathbf{x}}_k$，协方差 $\mathbf{P}_k = \mathbb{E}[\mathbf{e}_k\mathbf{e}_k^T]$。

KF 的核心是**贝叶斯递推**：在高斯假设下，后验分布仍是高斯，只需传播均值和协方差。

**预测步（Predict）**——利用系统模型向前传播：

$$\hat{\mathbf{x}}_k^- = \mathbf{A}\hat{\mathbf{x}}_{k-1}$$

$$\mathbf{P}_k^- = \mathbf{A}\mathbf{P}_{k-1}\mathbf{A}^T + \mathbf{Q}$$

**更新步（Update）**——用新的观测修正预测：

新息（预测残差）：$\boldsymbol{\nu}_k = \mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_k^-$

**最优增益推导（使 $\text{tr}(\mathbf{P}_k)$ 最小）：**

> **本推导用到的工具定理**
>
> | 编号 | 定理/规则 | 表达式 |
> |------|----------|--------|
> | T1 | 期望的线性性 | $\mathbb{E}[\mathbf{A}\mathbf{x} + \mathbf{b}] = \mathbf{A}\mathbb{E}[\mathbf{x}] + \mathbf{b}$ |
> | T2 | 协方差定义 | $\text{Cov}(\mathbf{x}) = \mathbb{E}[(\mathbf{x}-\mu)(\mathbf{x}-\mu)^T]$ |
> | T3 | 独立变量协方差可加 | 若 $\mathbf{a},\mathbf{b}$ 独立，$\text{Cov}(\mathbf{a}+\mathbf{b}) = \text{Cov}(\mathbf{a}) + \text{Cov}(\mathbf{b})$ |
> | T4 | 线性变换协方差 | $\text{Cov}(\mathbf{A}\mathbf{x}) = \mathbf{A}\,\text{Cov}(\mathbf{x})\,\mathbf{A}^T$ |
> | T5 | 迹的循环置换性 | $\text{tr}(\mathbf{ABC}) = \text{tr}(\mathbf{BCA}) = \text{tr}(\mathbf{CAB})$ |
> | T6 | 矩阵微分——线性项 | $\dfrac{\partial}{\partial \mathbf{K}}\text{tr}(\mathbf{K}\mathbf{A}) = \mathbf{A}^T$ |
> | T7 | 矩阵微分——二次型（$\mathbf{S}$ 对称） | $\dfrac{\partial}{\partial \mathbf{K}}\text{tr}(\mathbf{K}\mathbf{S}\mathbf{K}^T) = 2\mathbf{K}\mathbf{S}$ |
> | T8 | 二阶充分条件 | $\mathbf{S}$ 正定 $\Rightarrow$ 驻点是全局最小值 |

---

**Step 1：设定估计器形式，推导更新后误差**

设一般线性估计器：

$$\hat{\mathbf{x}}_k = \hat{\mathbf{x}}_k^- + \mathbf{K}(\mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_k^-) \tag{1}$$

定义预测误差 $\mathbf{e}_k^- = \mathbf{x}_k - \hat{\mathbf{x}}_k^-$，则真值可写为：

$$\mathbf{x}_k = \hat{\mathbf{x}}_k^- + \mathbf{e}_k^- \tag{2}$$

将观测方程代入 $(1)$，展开新息，分三个子步骤：

**Step 1.1**：写出观测方程原式，将 $\mathbf{z}_k$ 用其定义展开：

$$\mathbf{z}_k = \mathbf{H}\mathbf{x}_k + \mathbf{v}_k \tag{3a}$$

**Step 1.2**：将 $(3a)$ 代入新息 $\boldsymbol{\nu}_k = \mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_k^-$，逐项展开：

$$\boldsymbol{\nu}_k = \mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_k^-$$

$$= (\mathbf{H}\mathbf{x}_k + \mathbf{v}_k) - \mathbf{H}\hat{\mathbf{x}}_k^- \quad \text{（代入 (3a)）}$$

$$= \mathbf{H}\mathbf{x}_k - \mathbf{H}\hat{\mathbf{x}}_k^- + \mathbf{v}_k \quad \text{（拆开括号）}$$

$$= \mathbf{H}(\mathbf{x}_k - \hat{\mathbf{x}}_k^-) + \mathbf{v}_k \quad \text{（提取公因子 } \mathbf{H}\text{）}$$

**Step 1.3**：识别括号内的量就是预测误差 $\mathbf{e}_k^-$ 的定义：

$$\mathbf{e}_k^- \triangleq \mathbf{x}_k - \hat{\mathbf{x}}_k^- \tag{2}$$

代入得：

$$\boxed{\boldsymbol{\nu}_k = \mathbf{H}\mathbf{e}_k^- + \mathbf{v}_k} \tag{3}$$

> **含义**：新息由两部分组成——$\mathbf{H}\mathbf{e}_k^-$ 是真实误差在观测空间的投影（"应该能看到多少误差"），$\mathbf{v}_k$ 是纯粹的观测噪声。

更新后的估计误差定义为：

$$\mathbf{e}_k \triangleq \mathbf{x}_k - \hat{\mathbf{x}}_k \tag{4a}$$

**关键问题**：$\hat{\mathbf{x}}_k$ 是什么？它由估计器公式 $(1)$ 给出：

$$\hat{\mathbf{x}}_k = \hat{\mathbf{x}}_k^- + \mathbf{K}(\mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_k^-) \tag{1}$$

**第一次代入**：将 $(1)$ 代入 $(4a)$ 中的 $\hat{\mathbf{x}}_k$，用估计器的完整表达式替换：

$$\mathbf{e}_k = \mathbf{x}_k - \hat{\mathbf{x}}_k$$

$$= \mathbf{x}_k - \underbrace{\left[\hat{\mathbf{x}}_k^- + \mathbf{K}(\mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_k^-)\right]}_{\text{用公式 (1) 替换 } \hat{\mathbf{x}}_k}$$

$$= \mathbf{x}_k - \hat{\mathbf{x}}_k^- - \mathbf{K}(\mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_k^-) \quad \text{（展开方括号，注意前面是减号，整体取负）} \tag{4b}$$

**第二次代入**：注意到 $(4b)$ 前两项 $\mathbf{x}_k - \hat{\mathbf{x}}_k^-$ 正好是预测误差 $\mathbf{e}_k^-$ 的定义 $(2)$：

$$\mathbf{e}_k^- \triangleq \mathbf{x}_k - \hat{\mathbf{x}}_k^- \tag{2}$$

同时，括号内 $\mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_k^-$ 正是新息 $\boldsymbol{\nu}_k$，将其展开后（公式 $(3)$）得 $\boldsymbol{\nu}_k = \mathbf{H}\mathbf{e}_k^- + \mathbf{v}_k$。

将两者同时代入 $(4b)$：

$$\mathbf{e}_k = \underbrace{(\mathbf{x}_k - \hat{\mathbf{x}}_k^-)}_{\mathbf{e}_k^-} - \mathbf{K}\underbrace{(\mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_k^-)}_{\boldsymbol{\nu}_k = \mathbf{H}\mathbf{e}_k^- + \mathbf{v}_k} \tag{4c}$$

$$= \mathbf{e}_k^- - \mathbf{K}(\mathbf{H}\mathbf{e}_k^- + \mathbf{v}_k) \tag{4d}$$

**展开分配律**：将 $\mathbf{K}$ 乘入括号：

$$= \mathbf{e}_k^- - \mathbf{K}\mathbf{H}\mathbf{e}_k^- - \mathbf{K}\mathbf{v}_k$$

$$= (\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{e}_k^- - \mathbf{K}\mathbf{v}_k \quad \text{（提取 } \mathbf{e}_k^- \text{ 的公因子）}$$

$$\boxed{\mathbf{e}_k = (\mathbf{I} - \mathbf{K}\mathbf{H})\,\mathbf{e}_k^- - \mathbf{K}\mathbf{v}_k} \tag{4}$$

> **理解要点**：整个推导只做了两件事——①用估计器公式 $(1)$ 展开 $\hat{\mathbf{x}}_k$；②识别出已定义的量 $\mathbf{e}_k^-$ 和 $\boldsymbol{\nu}_k$ 并用各自的展开式替换。没有任何新假设，纯粹是符号代换和代数运算。

**Step 2：计算后验协方差（Joseph 形式）**

**Step 2.1**：从定义出发，写出 $\mathbf{P}_k$ 的原始定义。

$$\mathbf{P}_k = \mathbb{E}[\mathbf{e}_k\,\mathbf{e}_k^T] \quad \text{（由 T2，均值为零时协方差即二阶矩）} \tag{5a}$$

**Step 2.2**：将 $(4)$ 代入 $(5a)$，展开乘积：

$$\mathbf{P}_k = \mathbb{E}\!\left[\left((\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{e}_k^- - \mathbf{K}\mathbf{v}_k\right)\left((\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{e}_k^- - \mathbf{K}\mathbf{v}_k\right)^T\right] \tag{5b}$$

展开转置，令 $\mathbf{L} \triangleq \mathbf{I} - \mathbf{K}\mathbf{H}$，则：

$$\left(\mathbf{L}\mathbf{e}_k^- - \mathbf{K}\mathbf{v}_k\right)^T = (\mathbf{e}_k^-)^T\mathbf{L}^T - \mathbf{v}_k^T\mathbf{K}^T$$

展开矩阵乘积（类比 $(\mathbf{a}-\mathbf{b})(\mathbf{a}-\mathbf{b})^T = \mathbf{a}\mathbf{a}^T - \mathbf{a}\mathbf{b}^T - \mathbf{b}\mathbf{a}^T + \mathbf{b}\mathbf{b}^T$）：

$$\mathbf{P}_k = \mathbb{E}\!\left[\mathbf{L}\mathbf{e}_k^-(\mathbf{e}_k^-)^T\mathbf{L}^T\right] - \mathbb{E}\!\left[\mathbf{L}\mathbf{e}_k^-\mathbf{v}_k^T\mathbf{K}^T\right] - \mathbb{E}\!\left[\mathbf{K}\mathbf{v}_k(\mathbf{e}_k^-)^T\mathbf{L}^T\right] + \mathbb{E}\!\left[\mathbf{K}\mathbf{v}_k\mathbf{v}_k^T\mathbf{K}^T\right] \tag{5c}$$

**Step 2.3**：利用 **T3** 处理交叉项。

$\mathbf{e}_k^-$ 是 $k-1$ 时刻之前所有信息决定的预测误差，$\mathbf{v}_k$ 是 $k$ 时刻新引入的观测噪声，两者**相互独立**，因此：

$$\mathbb{E}[\mathbf{e}_k^-\,\mathbf{v}_k^T] = \mathbb{E}[\mathbf{e}_k^-]\,\mathbb{E}[\mathbf{v}_k^T] = \mathbf{0} \cdot \mathbf{0}^T = \mathbf{0} \tag{5d}$$

（$\mathbf{e}_k^-$ 是零均值估计误差，$\mathbf{v}_k$ 是零均值噪声）

将 $(5d)$ 代入 $(5c)$，中间两个交叉项消失：

$$\mathbf{P}_k = \mathbb{E}\!\left[\mathbf{L}\mathbf{e}_k^-(\mathbf{e}_k^-)^T\mathbf{L}^T\right] + \mathbb{E}\!\left[\mathbf{K}\mathbf{v}_k\mathbf{v}_k^T\mathbf{K}^T\right] \tag{5e}$$

**Step 2.4**：用 **T4** 将常数矩阵提到期望外面。

对第一项，$\mathbf{L} = \mathbf{I} - \mathbf{K}\mathbf{H}$ 是与随机变量无关的确定矩阵，由 **T4**：

$$\mathbb{E}\!\left[\mathbf{L}\mathbf{e}_k^-(\mathbf{e}_k^-)^T\mathbf{L}^T\right] = \mathbf{L}\,\mathbb{E}\!\left[\mathbf{e}_k^-(\mathbf{e}_k^-)^T\right]\mathbf{L}^T = \mathbf{L}\,\mathbf{P}_k^-\,\mathbf{L}^T \tag{6}$$

将 $\mathbf{L}$ 还原，得到：

$$\mathbb{E}\!\left[\mathbf{L}\mathbf{e}_k^-(\mathbf{e}_k^-)^T\mathbf{L}^T\right] = (\mathbf{I}-\mathbf{K}\mathbf{H})\,\mathbf{P}_k^-\,(\mathbf{I}-\mathbf{K}\mathbf{H})^T \tag{6'}$$

对第二项，$\mathbf{K}$ 是确定矩阵，由 **T4**：

$$\mathbb{E}\!\left[\mathbf{K}\mathbf{v}_k\mathbf{v}_k^T\mathbf{K}^T\right] = \mathbf{K}\,\underbrace{\mathbb{E}[\mathbf{v}_k\mathbf{v}_k^T]}_{\mathbf{R}}\,\mathbf{K}^T = \mathbf{K}\mathbf{R}\mathbf{K}^T \tag{7}$$

**Step 2.5**：合并 $(6')$ 和 $(7)$，得到对**任意** $\mathbf{K}$ 均成立的 **Joseph 形式**：

$$\boxed{\mathbf{P}_k = (\mathbf{I}-\mathbf{K}\mathbf{H})\,\mathbf{P}_k^-\,(\mathbf{I}-\mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}\mathbf{K}^T} \tag{8}$$

> 称之为 Joseph 形式是因为它直接来自误差协方差的定义，不依赖 $\mathbf{K}$ 是否最优——只要 $(4)$ 成立（即估计器是线性的），$(8)$ 就精确成立。

**Step 3：展开 $\mathbf{P}_k$，提取关于 $\mathbf{K}$ 的结构**

展开 $(8)$ 中第一项（利用 $(\mathbf{A}+\mathbf{B})^T = \mathbf{A}^T + \mathbf{B}^T$）：

$$(\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}_k^-(\mathbf{I}-\mathbf{K}\mathbf{H})^T = \mathbf{P}_k^- - \mathbf{K}\mathbf{H}\mathbf{P}_k^- - \mathbf{P}_k^-\mathbf{H}^T\mathbf{K}^T + \mathbf{K}\mathbf{H}\mathbf{P}_k^-\mathbf{H}^T\mathbf{K}^T \tag{9}$$

将 $(9)$ 和 $(7)$ 合并代入 $(8)$，令 $\mathbf{S} = \mathbf{H}\mathbf{P}_k^-\mathbf{H}^T + \mathbf{R}$（新息协方差，注意 $\mathbf{S}$ 对称正定）：

$$\mathbf{P}_k = \mathbf{P}_k^- - \mathbf{K}\mathbf{H}\mathbf{P}_k^- - \mathbf{P}_k^-\mathbf{H}^T\mathbf{K}^T + \mathbf{K}\underbrace{(\mathbf{H}\mathbf{P}_k^-\mathbf{H}^T + \mathbf{R})}_{\mathbf{S}}\mathbf{K}^T \tag{10}$$

**Step 4：构造目标函数 $J = \text{tr}(\mathbf{P}_k)$**

优化目标为最小化所有状态分量的均方误差之和，即 $J = \text{tr}(\mathbf{P}_k) = \sum_i P_{k,ii}$。

对 $(10)$ 取迹，利用 **T5**（循环置换性）化简：

$$\text{tr}(\mathbf{K}\mathbf{H}\mathbf{P}_k^-) \stackrel{T5}{=} \text{tr}(\mathbf{P}_k^-\mathbf{H}^T\mathbf{K}^T) \tag{11}$$

因此两个交叉项合并系数为 $-2$：

$$J = \text{tr}(\mathbf{P}_k^-) - 2\,\text{tr}(\mathbf{K}\mathbf{H}\mathbf{P}_k^-) + \text{tr}(\mathbf{K}\mathbf{S}\mathbf{K}^T) \tag{12}$$

**Step 5：对 $\mathbf{K}$ 求偏导**

对 $(12)$ 各项分别用矩阵微分规则：

第一项 $\text{tr}(\mathbf{P}_k^-)$ 与 $\mathbf{K}$ 无关，偏导为 $\mathbf{0}$。

第二项，令 $\mathbf{A} = \mathbf{H}\mathbf{P}_k^-$，用 **T6**：

$$\frac{\partial}{\partial\mathbf{K}}\left[-2\,\text{tr}(\mathbf{K}\mathbf{A})\right] = -2\mathbf{A}^T = -2(\mathbf{H}\mathbf{P}_k^-)^T = -2\mathbf{P}_k^-\mathbf{H}^T \tag{13}$$

第三项，$\mathbf{S}$ 对称正定，用 **T7**：

$$\frac{\partial}{\partial\mathbf{K}}\text{tr}(\mathbf{K}\mathbf{S}\mathbf{K}^T) = 2\mathbf{K}\mathbf{S} \tag{14}$$

合并 $(13)(14)$，令梯度为零：

$$\frac{\partial J}{\partial\mathbf{K}} = -2\mathbf{P}_k^-\mathbf{H}^T + 2\mathbf{K}\mathbf{S} = \mathbf{0} \tag{15}$$

**Step 6：解方程，得最优增益**

由 $(15)$ 解出 $\mathbf{K}$：

$$\mathbf{K}\mathbf{S} = \mathbf{P}_k^-\mathbf{H}^T$$

$$\boxed{\mathbf{K}_k = \mathbf{P}_k^-\mathbf{H}^T\,\underbrace{(\mathbf{H}\mathbf{P}_k^-\mathbf{H}^T + \mathbf{R})^{-1}}_{\mathbf{S}^{-1}}} \tag{16}$$

由 **T8**：$\mathbf{S} = \mathbf{H}\mathbf{P}_k^-\mathbf{H}^T + \mathbf{R}$ 正定（$\mathbf{P}_k^-$ 正定，$\mathbf{R}$ 正定），故 $\mathbf{S}^{-1}$ 存在，且该驻点是 $J$ 的全局最小值点。

> **物理直觉**
>
> | 极端情况 | 对应 $\mathbf{K}$ | 含义 |
> |---------|-----------------|------|
> | $\mathbf{R} \to \infty$（观测极不可信） | $\mathbf{K} \to \mathbf{0}$ | $\hat{\mathbf{x}} = \hat{\mathbf{x}}^-$，完全忽略观测 |
> | $\mathbf{P}_k^- \to \infty$（预测极不可信） | $\mathbf{K} \to \mathbf{H}^{-1}$ | $\hat{\mathbf{x}} \approx \mathbf{H}^{-1}\mathbf{z}$，完全信任观测 |
> | 一般情况 | $0 < \mathbf{K} < \mathbf{H}^{-1}$ | 按不确定性大小加权融合 |

**Step 7：代入最优 $\mathbf{K}$，化简协方差**

将 $(16)$ 代入 $(10)$，利用 $\mathbf{K}\mathbf{S} = \mathbf{P}_k^-\mathbf{H}^T$：

$$\mathbf{K}\mathbf{S}\mathbf{K}^T = \mathbf{P}_k^-\mathbf{H}^T\mathbf{K}^T \tag{17}$$

代入 $(10)$，最后两项合并：

$$\mathbf{P}_k = \mathbf{P}_k^- - \mathbf{K}\mathbf{H}\mathbf{P}_k^- - \mathbf{P}_k^-\mathbf{H}^T\mathbf{K}^T + \mathbf{P}_k^-\mathbf{H}^T\mathbf{K}^T = \mathbf{P}_k^- - \mathbf{K}\mathbf{H}\mathbf{P}_k^-$$

$$\boxed{\mathbf{P}_k = (\mathbf{I} - \mathbf{K}_k\mathbf{H})\,\mathbf{P}_k^-} \tag{18}$$

> ⚠️ **$(18)$ 的标准简化形式仅在 $\mathbf{K}_k$ 取最优值时成立**。若数值误差导致 $\mathbf{K}$ 偏离最优，$(18)$ 可能使 $\mathbf{P}_k$ 失去对称正定性。工程实现中统一使用 $(8)$（Joseph 形式），它对任意 $\mathbf{K}$ 均保持 $\mathbf{P}_k \succeq 0$。

状态和协方差更新：

$$\hat{\mathbf{x}}_k = \hat{\mathbf{x}}_k^- + \mathbf{K}_k\boldsymbol{\nu}_k$$

$$\mathbf{P}_k = (\mathbf{I} - \mathbf{K}_k\mathbf{H})\mathbf{P}_k^-(\mathbf{I} - \mathbf{K}_k\mathbf{H})^T + \mathbf{K}_k\mathbf{R}\mathbf{K}_k^T$$

#### KF 的局限

KF 要求系统方程和观测方程都是**线性**的。而 GNSS/INS 中：
- INS 方程包含旋转矩阵乘法、三角函数——**强非线性**
- 姿态用四元数/旋转矩阵表示——**流形上的状态**，不在欧氏空间

KF 直接失效，需要推广。

---

### 0.2 扩展卡尔曼滤波（EKF）——非线性一阶线性化

#### 问题设定

系统变为非线性：

$$\mathbf{x}_k = f(\mathbf{x}_{k-1}, \mathbf{u}_k) + \mathbf{w}_k$$

$$\mathbf{z}_k = h(\mathbf{x}_k) + \mathbf{v}_k$$

#### 核心思想：在当前估计处做泰勒展开

在预测值 $\hat{\mathbf{x}}_k^-$ 处对 $f$、$h$ 做一阶泰勒展开：

$$f(\mathbf{x}) \approx f(\hat{\mathbf{x}}) + \underbrace{\frac{\partial f}{\partial \mathbf{x}}\bigg|_{\hat{\mathbf{x}}}}_{\mathbf{F}_k}(\mathbf{x} - \hat{\mathbf{x}})$$

$$h(\mathbf{x}) \approx h(\hat{\mathbf{x}}) + \underbrace{\frac{\partial h}{\partial \mathbf{x}}\bigg|_{\hat{\mathbf{x}}}}_{\mathbf{H}_k}(\mathbf{x} - \hat{\mathbf{x}})$$

用线性化后的雅可比矩阵 $\mathbf{F}_k$、$\mathbf{H}_k$ 替代 KF 中的 $\mathbf{A}$、$\mathbf{H}$，其余流程与 KF 完全相同：

| 步骤 | KF | EKF |
|------|-----|-----|
| 状态预测 | $\hat{\mathbf{x}}^- = \mathbf{A}\hat{\mathbf{x}}$ | $\hat{\mathbf{x}}^- = f(\hat{\mathbf{x}})$（直接积分非线性方程） |
| 协方差预测 | $\mathbf{P}^- = \mathbf{A}\mathbf{P}\mathbf{A}^T+\mathbf{Q}$ | $\mathbf{P}^- = \mathbf{F}_k\mathbf{P}\mathbf{F}_k^T+\mathbf{Q}$ |
| 新息 | $\boldsymbol{\nu} = \mathbf{z} - \mathbf{H}\hat{\mathbf{x}}^-$ | $\boldsymbol{\nu} = \mathbf{z} - h(\hat{\mathbf{x}}^-)$ |
| 卡尔曼增益 | $\mathbf{K} = \mathbf{P}^-\mathbf{H}^T(\mathbf{H}\mathbf{P}^-\mathbf{H}^T+\mathbf{R})^{-1}$ | 同左，用 $\mathbf{H}_k$ 替换 |
| 状态更新 | $\hat{\mathbf{x}} = \hat{\mathbf{x}}^- + \mathbf{K}\boldsymbol{\nu}$ | 同左 |

#### EKF 的局限

对于 GNSS/INS，即便用了 EKF，还有一个根本问题：**姿态**（旋转矩阵/四元数）不在欧氏空间，直接把它放进状态向量 $\mathbf{x}$ 做加减法是不合法的。

例如：更新步 $\hat{\mathbf{x}} = \hat{\mathbf{x}}^- + \mathbf{K}\boldsymbol{\nu}$，如果 $\mathbf{x}$ 包含四元数，$\hat{\mathbf{x}}^- + \Delta$ 的结果不一定是单位四元数——**约束被破坏**。

此外，当运动剧烈时，一阶线性化误差大，EKF 性能下降。

---

### 0.3 误差状态卡尔曼滤波（ESKF）——本项目所用方法

#### 核心理念的转变

ESKF（Error-State KF，也叫间接法 EKF / Indirect EKF）不再试图直接估计导航状态 $\mathbf{x}$，而是将状态分解为两部分：

$$\mathbf{x}^{true} = \mathbf{x}^{nominal} \oplus \delta\mathbf{x} \tag{E1}$$

- **标称状态** $\mathbf{x}^{nominal}$：由 INS 机械编排（纯积分）维护，它在正确的流形上（四元数始终归一、旋转矩阵始终正交），但会因 IMU 误差积累漂移。
- **误差状态** $\delta\mathbf{x}$：真值与标称值之差，通常很小，可以在欧氏空间线性近似，不受流形约束。

对于欧氏空间中的量（位置、速度、零偏等），$\oplus$ 就是普通加法：

$$\mathbf{r}^{true} = \mathbf{r}^{nom} + \delta\mathbf{r}, \quad \mathbf{v}^{true} = \mathbf{v}^{nom} + \delta\mathbf{v} \tag{E2}$$

对于姿态（旋转矩阵/四元数），$\oplus$ 需要用乘法（旋转的复合）。采用 **phi 角误差模型**，将小角度误差 $\boldsymbol{\phi}$ 建模为左扰动旋转矩阵：

$$\mathbf{C}^{true} = (\mathbf{I} - [\boldsymbol{\phi}]_\times)\mathbf{C}^{nom} \approx e^{-[\boldsymbol{\phi}]_\times}\mathbf{C}^{nom} \tag{E3}$$

> **为何是左乘？** 简短说：左乘意味着把姿态误差角写在 n 系下，和位置误差、速度误差、重力、GNSS 观测同系，误差方程和观测方程都最简，且状态转移矩阵的姿态块只含地球自转这类极慢变量。
> 注意"$\boldsymbol{\phi}$ 在 n 系下所以左乘"和"左乘所以 $\boldsymbol{\phi}$ 在 n 系下"是同一件事的两种说法，互相不能当作理由——完整推理见 [为什么必须是"左乘"](#为什么必须是左乘)。

KF/EKF 只对**误差状态** $\delta\mathbf{x}$ 建立滤波。

---

#### 三步循环

```
┌─────────────────────────────────────────────────────────┐
│  标称状态传播（INS 机械编排，无滤波，纯积分）             │
│  x_nominal ← f(x_nominal, u_IMU)                        │
└────────────────────┬────────────────────────────────────┘
                     │ 每个 IMU 帧（~100 Hz）
                     ▼
┌─────────────────────────────────────────────────────────┐
│  误差状态协方差传播（EKF Predict）                       │
│  δx⁻ = Φ·δx，P⁻ = Φ·P·Φᵀ + Qd                        │
└────────────────────┬────────────────────────────────────┘
                     │ 每个 GNSS 帧（~1 Hz）
                     ▼
┌─────────────────────────────────────────────────────────┐
│  误差状态更新（EKF Update）                              │
│  δx = K·(z - h(x_nominal))，P 更新                      │
└────────────────────┬────────────────────────────────────┘
                     │
                     ▼
┌─────────────────────────────────────────────────────────┐
│  状态反馈（Injection / Reset）                           │
│  x_nominal ← x_nominal ⊕ δx，然后 δx ← 0              │
└─────────────────────────────────────────────────────────┘
```

---

#### 为何 ESKF 优于直接法 EKF

| 问题 | 直接法 EKF | ESKF |
|------|-----------|------|
| 流形约束（四元数归一） | ❌ 更新后需强制归一化，理论不严格 | ✅ 标称状态始终在流形上，误差状态在欧氏空间 |
| 线性化精度 | ❌ 对大状态线性化，误差大 | ✅ 误差量很小，线性化精度高 |
| 数值稳定性 | ❌ 大状态协方差数值病态 | ✅ 小误差状态协方差条件数好 |
| IMU 积分 | ❌ 纯靠 EKF 预测，精度低 | ✅ 机械编排高精度积分，与滤波解耦 |

---

#### phi 角误差的几何含义

在推导误差方程之前，需要先理解 phi 角误差模型的几何意义。

**问题背景**：如何描述"真实姿态"与"标称姿态"之间的差异？

由于旋转矩阵不在欧氏空间，不能直接做减法 $\mathbf{C}^{true} - \mathbf{C}^{nom}$（结果不是旋转矩阵）。正确的方式是用另一个旋转矩阵来描述两者之间的"旋转差"。

**几何构造**：设从标称姿态到真实姿态之间还差一个小旋转 $\delta\mathbf{R}$，即：

$$\mathbf{C}^{true} = \delta\mathbf{R} \cdot \mathbf{C}^{nom} \tag{P1}$$

这个 $\delta\mathbf{R}$ 是一个**微小旋转矩阵**，可以用旋转向量 $\boldsymbol{\phi}$（三维小量）来参数化：

$$\delta\mathbf{R} = e^{[\boldsymbol{\phi}]_\times} \approx \mathbf{I} + [\boldsymbol{\phi}]_\times \tag{P2}$$

其中 $[\boldsymbol{\phi}]_\times$ 是 $\boldsymbol{\phi}$ 的反对称矩阵（叉乘矩阵），$\|\boldsymbol{\phi}\|$ 是旋转角度大小，$\boldsymbol{\phi}/\|\boldsymbol{\phi}\|$ 是旋转轴方向。

代入 $(P1)$，得到 **phi 角误差模型**：

$$\boxed{\mathbf{C}^{true} = (\mathbf{I} + [\boldsymbol{\phi}]_\times)\mathbf{C}^{nom} \approx (\mathbf{I} - [-\boldsymbol{\phi}]_\times)\mathbf{C}^{nom}} \tag{P3}$$

> **本项目的符号约定**（从代码反推确认）：KF-GINS 用的就是 $(P3)$ 这个方向，即
> $\mathbf{C}^{true} = (\mathbf{I} + [\boldsymbol{\phi}]_\times)\mathbf{C}^{nom}$，等价地 $\mathbf{C}^{nom} = (\mathbf{I} - [\boldsymbol{\phi}]_\times)\mathbf{C}^{true}$。
> 两处独立佐证见本节末尾"代码对照"。注意 $\boldsymbol{\phi}$ 与位置/速度误差的**正负号定义方向是相反的**：
> $\delta\mathbf{r}, \delta\mathbf{v}$ 定义为"标称 − 真值"（反馈时做减法），而 $\boldsymbol{\phi}$ 定义为"标称 → 真值"的旋转（反馈时左乘 $+\boldsymbol{\phi}$）。

---

### 为什么必须是"左乘"

这是理解 phi 角模型的关键，下面分四层讲。

#### 第一层：左乘/右乘是两种合法的参数化，先搞清区别

旋转矩阵不在欧氏空间，"真值 = 标称 + 误差"没法直接写成加法，只能写成**旋转的复合**。而复合有左右两种放法：

$$\text{左扰动(全局/n 系)}: \quad \mathbf{C}^{true} = \delta\mathbf{R}_n \cdot \mathbf{C}^{nom}, \qquad \delta\mathbf{R}_n = e^{[\boldsymbol{\phi}]_\times}$$

$$\text{右扰动(局部/b 系)}: \quad \mathbf{C}^{true} = \mathbf{C}^{nom} \cdot \delta\mathbf{R}_b, \qquad \delta\mathbf{R}_b = e^{[\boldsymbol{\psi}]_\times}$$

关键点：**两者描述的是同一个物理误差，只是把这个误差的旋转向量写在了不同坐标系里**。由

$$\delta\mathbf{R}_n \mathbf{C}^{nom} = \mathbf{C}^{nom}\delta\mathbf{R}_b \;\Longrightarrow\; \delta\mathbf{R}_n = \mathbf{C}^{nom}\,\delta\mathbf{R}_b\,(\mathbf{C}^{nom})^{T}$$

配合恒等式 $\mathbf{R}[\mathbf{a}]_\times\mathbf{R}^T = [\mathbf{R}\mathbf{a}]_\times$，得到

$$\boxed{\boldsymbol{\phi} = \mathbf{C}_b^n \boldsymbol{\psi}}$$

即 $\boldsymbol{\phi}$ 是这个误差角在 **n 系**下的坐标，$\boldsymbol{\psi}$ 是同一个误差角在 **b 系**下的坐标。所以"左乘还是右乘"**不是对错问题，是选哪套坐标更好用的问题**。

（顺带说明：$\boldsymbol{\phi}$ 定义在 n 系下 → 必须左乘；反过来说，选了左乘 → $\boldsymbol{\phi}$ 就自动是 n 系下的量。这两句是同一件事，不能拿其中一句去"证明"另一句。真正的理由是下面三层。）

#### 第二层：机械编排方程里，n 系的旋转本来就出现在左边

姿态微分方程（见 [insmech.cpp](src/kf-gins/insmech.cpp)）：

$$\dot{\mathbf{C}}_b^n = \mathbf{C}_b^n [\boldsymbol{\omega}_{ib}^b]_\times - [\boldsymbol{\omega}_{in}^n]_\times \mathbf{C}_b^n$$

- 第一项：陀螺测的角速度在 **b 系**，所以**右乘**；
- 第二项：地球自转 + 位移引起的牵连角速度在 **n 系**，所以**左乘**。

这两项的误差来源完全不同：$\delta\boldsymbol{\omega}_{ib}^b$ 来自陀螺零偏/比例因子，$\delta\boldsymbol{\omega}_{in}^n$ 来自位置和速度误差（$\boldsymbol{\omega}_{ie}^n$ 依赖纬度，$\boldsymbol{\omega}_{en}^n$ 依赖速度和曲率半径）。

**选左乘，$\delta\boldsymbol{\omega}_{in}^n$ 就能原封不动地进入 $\dot{\boldsymbol{\phi}}$**，因为它和 $\boldsymbol{\phi}$ 已经在同一个系、同一边。选右乘的话，这一项得先用 $\mathbf{C}_n^b$ 转到 b 系才能进方程，凭空多一层耦合。

推导（令 $\hat{\mathbf{C}} = (\mathbf{I} - [\boldsymbol{\phi}]_\times)\mathbf{C}$，对两边求导后消去公共项，只保留一阶小量）：

$$\boxed{\dot{\boldsymbol{\phi}} = -[\boldsymbol{\omega}_{in}^n]_\times \boldsymbol{\phi} \;-\; \mathbf{C}_b^n\,\delta\boldsymbol{\omega}_{ib}^b \;+\; \delta\boldsymbol{\omega}_{in}^n}$$

三项一一对应代码里的三个矩阵块，见文末对照表。注意 $\delta\boldsymbol{\omega}_{in}^n$ 项前面**没有任何旋转矩阵**——这就是左乘换来的好处。

#### 第三层：状态转移矩阵的数值条件

上式中 $\boldsymbol{\phi}$ 自身的系数是 $-[\boldsymbol{\omega}_{in}^n]_\times$。$\boldsymbol{\omega}_{in}^n$ 是地球自转率（15 °/h）加牵连角速度（车速 10 m/s 时约 0.0001 °/s 量级），**极小且变化极慢**，所以一个 IMU 周期内

$$\boldsymbol{\Phi}_{\phi\phi} = \mathbf{I} - [\boldsymbol{\omega}_{in}^n]_\times \Delta t \approx \mathbf{I}$$

数值上非常干净。

如果改用右扰动 $\boldsymbol{\psi}$（b 系），对应的系数会变成 $-[\boldsymbol{\omega}_{ib}^b]_\times$——那是**载体的完整角速度**。本项目 CG7797 数据里 $\omega_z$ 峰值到 34.5 °/s，转弯时 $\boldsymbol{\Phi}_{\psi\psi}$ 每步都在明显变化。虽然理论上仍然成立，但矩阵条件数差得多，且高动态下一阶近似的误差更大。

#### 第四层：观测量和重力都在 n 系，整个状态向量能统一

误差状态 $\delta\mathbf{x}$ 里，位置误差 $\delta\mathbf{r}$（n 系下的米）、速度误差 $\delta\mathbf{v}$（n 系）本来就是 n 系量；GNSS 观测的是 n 系位置；重力 $\mathbf{g}^n$ 也在 n 系。姿态误差也放在 n 系，**整个 21 维状态就是同一个坐标系下的量**，好处是：

1. **耦合项形式最简**。速度误差方程：

   $$\delta\dot{\mathbf{v}} = [\mathbf{C}_b^n \mathbf{f}^b]_\times \boldsymbol{\phi} - \mathbf{C}_b^n \delta\mathbf{f}^b + \cdots$$

   系数就是"n 系比力"的反对称阵，即代码里的 `skewSymmetric(cbn * accel)`。用了右扰动则是 $-\mathbf{C}_b^n[\mathbf{f}^b]_\times$，多带一个矩阵乘。

2. **观测矩阵形式最简**。带杆臂的 GNSS 位置观测，新息对 $\boldsymbol{\phi}$ 的偏导直接是 $[\mathbf{C}_b^n \mathbf{l}^b]_\times$，即 `skewSymmetric(cbn * antlever)`。

3. **协方差可直接解读**。$\mathbf{P}$ 的姿态对角块开根号就是北向倾斜、东向倾斜、航向的标准差（$\phi_N, \phi_E, \phi_D$），可以直接和 GNSS 定位精度比较、直接输出到 `KF_GINS_STD.txt`。若用 b 系的 $\boldsymbol{\psi}$，还得再转一次才有物理意义。

4. **有历史/物理对应**。平台式惯导时代，$\boldsymbol{\phi}$ 就是稳定平台相对当地水平面的**实际物理失准角**（水平失准 + 方位失准），可以用陀螺力矩器直接"扶正"。捷联惯导里平台是数学平台（"计算导航系"），但这个物理直觉完整保留了下来——所以 $\phi_N, \phi_E$ 叫水平失准角、$\phi_D$ 叫方位失准角。

#### 一句话总结

左乘不是因为"$\boldsymbol{\phi}$ 定义在 n 系所以必须左乘"（那是循环论证），而是：**惯导里除了陀螺测量本身，其余所有东西（重力、地球自转、牵连角速度、GNSS 观测、位置速度误差）都在 n 系，把姿态误差也放到 n 系（即左乘），可以让误差方程、观测方程、协方差解释全部达到最简，并且状态转移矩阵的姿态块只含地球自转这种极慢变量，数值条件最好。**

#### 代码对照

| 公式项 | 代码 | 位置 |
|---|---|---|
| $\dot{\boldsymbol{\phi}}$ 中 $-[\boldsymbol{\omega}_{in}^n]_\times \boldsymbol{\phi}$ | `F.block(PHI_ID, PHI_ID) = -skewSymmetric(wie_n + wen_n)` | [gi_engine.cpp:269](src/kf-gins/gi_engine.cpp#L269) |
| $\dot{\boldsymbol{\phi}}$ 中 $-\mathbf{C}_b^n \delta\mathbf{b}_g$ | `F.block(PHI_ID, BG_ID) = -pvapre_.att.cbn` | [gi_engine.cpp:270](src/kf-gins/gi_engine.cpp#L270) |
| $\dot{\boldsymbol{\phi}}$ 中 $+\delta\boldsymbol{\omega}_{in}^n$（速度引起） | `F.block(PHI_ID, V_ID)`，元素即 $\partial\boldsymbol{\omega}_{en}^n/\partial\mathbf{v}$，符号为正 | [gi_engine.cpp:265-268](src/kf-gins/gi_engine.cpp#L265-L268) |
| $\delta\dot{\mathbf{v}}$ 中 $+[\mathbf{C}_b^n\mathbf{f}^b]_\times\boldsymbol{\phi}$ | `F.block(V_ID, PHI_ID) = skewSymmetric(cbn * accel)` | [gi_engine.cpp:251](src/kf-gins/gi_engine.cpp#L251) |
| 杆臂观测 $\partial\mathbf{z}/\partial\boldsymbol{\phi} = [\mathbf{C}_b^n\mathbf{l}^b]_\times$ | `H_gnsspos.block(0, PHI_ID) = skewSymmetric(cbn * antlever)` | [gi_engine.cpp:325](src/kf-gins/gi_engine.cpp#L325) |
| 反馈 $\mathbf{C} \leftarrow e^{[\boldsymbol{\phi}]_\times}\mathbf{C}$（**左乘**） | `qbn = qpn * qbn`，`qpn` 由 $+\boldsymbol{\phi}$ 生成 | [gi_engine.cpp:416-417](src/kf-gins/gi_engine.cpp#L416-L417) |

最后两行是确认符号约定的两个独立证据：

- 由 `H_gnsspos` 是 $+[\mathbf{C}_b^n\mathbf{l}]_\times$ 反推：新息 $\mathbf{z} = \delta\mathbf{r} + (\mathbf{C}^{nom} - \mathbf{C}^{true})\mathbf{l}$，要凑出 $+[\mathbf{C}\mathbf{l}]_\times\boldsymbol{\phi}$，必须 $\mathbf{C}^{nom} - \mathbf{C}^{true} = -[\boldsymbol{\phi}]_\times\mathbf{C}^{true}$，即 $\mathbf{C}^{nom} = (\mathbf{I} - [\boldsymbol{\phi}]_\times)\mathbf{C}^{true}$。
- 由反馈代码是**左乘** $e^{+[\boldsymbol{\phi}]_\times}$ 反推：修正后应等于真值，即 $\mathbf{C}^{true} = (\mathbf{I} + [\boldsymbol{\phi}]_\times)\mathbf{C}^{nom}$。

两者互为逆，一致。

**形象理解**：

```
b 系（IMU体坐标系，唯一真实存在）
     │
     │  C^nom（IMU积分算出的姿态，有漂移误差）
     ▼
标称 n 系（IMU积分给出的"当地水平系"，有点歪）
     │
     │  δR = I + [φ]×（小旋转，把歪的 n 系扶正）
     ▼
真实 n 系（真正的当地水平系，正北/正东/正下方向准确）
```

$\boldsymbol{\phi}$ 就是那个"把标称 n 系扶正所需的三轴旋转角"，分量分别是：
- $\phi_N$：北向倾斜误差（北向轴偏离真正北方向的角度）
- $\phi_E$：东向倾斜误差
- $\phi_D$：航向误差（偏航角误差）

**线性化的合法性**：因为 $\|\boldsymbol{\phi}\|$ 很小（误差状态），$e^{[\boldsymbol{\phi}]_\times} \approx \mathbf{I} + [\boldsymbol{\phi}]_\times$ 的高阶项 $O(\|\boldsymbol{\phi}\|^2)$ 可以忽略，线性近似成立。

---

#### ESKF 误差状态方程详细推导

误差状态 $\delta\mathbf{x}$ 满足线性动力学方程 $\dot{\delta\mathbf{x}} = \mathbf{F}\delta\mathbf{x} + \mathbf{G}\mathbf{w}$。下面逐行推导 $\mathbf{F}$ 矩阵中各子块。

---

##### 推导工具

**工具 A（叉积线性化）**：对小角度 $\boldsymbol{\phi}$，有近似：

$$(\mathbf{I} - [\boldsymbol{\phi}]_\times)\mathbf{a} \approx \mathbf{a} - \boldsymbol{\phi}\times\mathbf{a} = \mathbf{a} + \mathbf{a}\times\boldsymbol{\phi}$$

**工具 B（旋转矩阵对误差角的偏导）**：

$$[\boldsymbol{\phi}]_\times\mathbf{C}\mathbf{a} = \boldsymbol{\phi}\times(\mathbf{C}\mathbf{a}) = -(\mathbf{C}\mathbf{a})\times\boldsymbol{\phi}$$

**工具 C（乘积法则）**：若 $\mathbf{P} = \mathbf{Q}\mathbf{R}$，则 $\dot{\mathbf{P}} = \dot{\mathbf{Q}}\mathbf{R} + \mathbf{Q}\dot{\mathbf{R}}$。

**工具 D（高阶小量忽略）**：$\boldsymbol{\phi}$ 是小量，$\boldsymbol{\phi}\times\boldsymbol{\phi} \approx \mathbf{0}$，含 $\delta(\cdot)\cdot\delta(\cdot)$ 的项均忽略。

---

##### 推导 1：姿态误差方程 $\dot{\boldsymbol{\phi}}$

> **推导思路的直觉说明**
>
> 你的问题触及了推导的核心。逐一求偏导（Jacobian 法）是一种等价方式，但在这里用的是更直接的**"误差定义求导"法**，两者本质相同，但后者思路更清晰：
>
> | 方法 | 思路 |
> |------|------|
> | **Jacobian 法（间接）** | 把 $\dot{\boldsymbol{\phi}}$ 看作 $\boldsymbol{\phi}, \delta\mathbf{b}_g, \delta\mathbf{s}_g, \ldots$ 的函数，分别对每个误差量求偏导，拼成 F 矩阵一行 |
> | **误差定义求导法（直接）** | 从误差的几何定义 $\mathbf{C}^{true} = (\mathbf{I}-[\boldsymbol{\phi}]_\times)\mathbf{C}^{nom}$ 出发，**两边对时间求导**，代入各自的运动方程，展开后自然出现 $\boldsymbol{\phi}, \delta\mathbf{b}_g, \delta\mathbf{s}_g$ 的系数，即 F 矩阵各子块 |
>
> **最原始的依据**：姿态矩阵满足运动方程 $\dot{\mathbf{C}} = \mathbf{C}[\boldsymbol{\omega}]_\times$（李群上的微分方程）。真实姿态由真实角速度驱动，标称姿态由含误差的 IMU 测量值驱动，两者之差就产生了 $\dot{\boldsymbol{\phi}}$。
>
> 所以流程是：**①写出误差几何定义 → ②对时间求导 → ③代入运动方程 → ④展开并忽略高阶小量 → ⑤认出各误差量前的系数矩阵**。

**Step A**：写出真实姿态和标称姿态各自的运动方程。

真实 IMU 角速度 $\boldsymbol{\omega}^{b,true}$ 与标称值 $\tilde{\boldsymbol{\omega}}^b$（IMU 测量值，含误差）的关系：

$$\boldsymbol{\omega}^{b,true} = \tilde{\boldsymbol{\omega}}^b - \delta\mathbf{b}_g - \text{diag}(\boldsymbol{\omega}^b)\delta\mathbf{s}_g - \mathbf{w}_{ARW} \tag{E4}$$

其中 $\delta\mathbf{b}_g$ 是陀螺零偏误差，$\delta\mathbf{s}_g$ 是比例因子误差，$\mathbf{w}_{ARW}$ 是角度随机游走噪声。

真实姿态矩阵 $\mathbf{C}^{true}$（从 b 系到 n 系）满足：

$$\dot{\mathbf{C}}^{true} = \mathbf{C}^{true}[\boldsymbol{\omega}_{nb}^{b,true}]_\times \tag{E5}$$

其中 $\boldsymbol{\omega}_{nb}^{b,true} = \boldsymbol{\omega}_{ib}^{b,true} - \mathbf{C}_n^b(\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n)$ 是 b 系相对 n 系的角速度在 b 系下的投影。

标称姿态 $\mathbf{C}^{nom}$ 用含误差的 IMU 输出 $\tilde{\boldsymbol{\omega}}^b$ 传播：

$$\dot{\mathbf{C}}^{nom} = \mathbf{C}^{nom}[\tilde{\boldsymbol{\omega}}_{nb}^b]_\times \tag{E6}$$

**Step B**：对误差定义 $\mathbf{C}^{true} = (\mathbf{I} - [\boldsymbol{\phi}]_\times)\mathbf{C}^{nom}$ 两边求导（用工具 C）：

$$\dot{\mathbf{C}}^{true} = -[\dot{\boldsymbol{\phi}}]_\times\mathbf{C}^{nom} + (\mathbf{I} - [\boldsymbol{\phi}]_\times)\dot{\mathbf{C}}^{nom} \tag{E7}$$

**Step C**：将 $(E5)(E6)$ 代入 $(E7)$，左边用 $(E5)$，右边 $\dot{\mathbf{C}}^{nom}$ 用 $(E6)$：

$$\mathbf{C}^{true}[\boldsymbol{\omega}_{nb}^{b,true}]_\times = -[\dot{\boldsymbol{\phi}}]_\times\mathbf{C}^{nom} + (\mathbf{I} - [\boldsymbol{\phi}]_\times)\mathbf{C}^{nom}[\tilde{\boldsymbol{\omega}}_{nb}^b]_\times$$

左边再用 $(E3)$ 展开 $\mathbf{C}^{true}$：

$$(\mathbf{I} - [\boldsymbol{\phi}]_\times)\mathbf{C}^{nom}[\boldsymbol{\omega}_{nb}^{b,true}]_\times = -[\dot{\boldsymbol{\phi}}]_\times\mathbf{C}^{nom} + (\mathbf{I} - [\boldsymbol{\phi}]_\times)\mathbf{C}^{nom}[\tilde{\boldsymbol{\omega}}_{nb}^b]_\times \tag{E8}$$

**Step D**：利用 $[\mathbf{A}\mathbf{b}]_\times = \mathbf{A}[\mathbf{b}]_\times\mathbf{A}^T$（当 $\mathbf{A}$ 为旋转矩阵），将 b 系角速度转到 n 系：

$$\mathbf{C}^{nom}[\boldsymbol{\omega}]_\times(\mathbf{C}^{nom})^{-1} = [\mathbf{C}^{nom}\boldsymbol{\omega}]_\times$$

对 $(E8)$ 右乘 $(\mathbf{C}^{nom})^{-1}$，化简，忽略 $\boldsymbol{\phi}\times$ 与 $\delta\boldsymbol{\omega}$ 的二阶小量乘积，整理出 $\dot{\boldsymbol{\phi}}$：

$$\dot{\boldsymbol{\phi}} = -[\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n]_\times\boldsymbol{\phi} + \mathbf{C}^{nom}(\boldsymbol{\omega}_{nb}^{b,true} - \tilde{\boldsymbol{\omega}}_{nb}^b) \tag{E9}$$

**Step E**：代入 $(E4)$，$\boldsymbol{\omega}_{nb}^{b,true} - \tilde{\boldsymbol{\omega}}_{nb}^b = -\delta\mathbf{b}_g - \text{diag}(\boldsymbol{\omega}^b)\delta\mathbf{s}_g - \mathbf{w}_{ARW}$：

$$\boxed{\dot{\boldsymbol{\phi}} = \underbrace{-[\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n]_\times}_{F_{\phi\phi}}\boldsymbol{\phi} + \underbrace{(-\mathbf{C}_b^n)}_{F_{\phi,bg}}\delta\mathbf{b}_g + \underbrace{(-\mathbf{C}_b^n\,\text{diag}(\boldsymbol{\omega}^b))}_{F_{\phi,sg}}\delta\mathbf{s}_g + \underbrace{\delta\boldsymbol{\omega}_{in}^n}_{\to F_{\phi P},\,F_{\phi V}} + \mathbf{C}_b^n\mathbf{w}_{ARW}} \tag{E10}$$

> **别漏掉 $\delta\boldsymbol{\omega}_{in}^n$**：$\boldsymbol{\omega}_{in}^n = \boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n$ 本身依赖位置（纬度、高程）和速度，所以位置误差和速度误差会通过它进入 $\dot{\boldsymbol{\phi}}$：
>
> $$\delta\boldsymbol{\omega}_{in}^n = \frac{\partial\boldsymbol{\omega}_{in}^n}{\partial\mathbf{r}}\delta\mathbf{r} + \frac{\partial\boldsymbol{\omega}_{en}^n}{\partial\mathbf{v}}\delta\mathbf{v}$$
>
> 这两个雅可比就是代码里的 `F.block(PHI_ID, P_ID)`（[L263](src/kf-gins/gi_engine.cpp#L263)）和 `F.block(PHI_ID, V_ID)`（[L268](src/kf-gins/gi_engine.cpp#L268)），符号为正。可以验证 $\partial\boldsymbol{\omega}_{en}^n/\partial\mathbf{v}$ 的三个非零元 $1/R_{Nh}$、$-1/R_{Mh}$、$-\tan L/R_{Nh}$ 与代码逐项一致。

> 这就是 $\mathbf{F}$ 矩阵中姿态行五个子块的来源，以及噪声矩阵 $\mathbf{G}$ 中 $G_{\phi,ARW} = \mathbf{C}_b^n$ 的来源。至于"为什么推出微分方程就等于得到了 $\mathbf{F}$ 的块"，见下面 [从微分方程到 F 矩阵](#从微分方程到-f-矩阵)。

---

##### 推导 2：速度误差方程 $\dot{\delta\mathbf{v}}$

真实速度的运动方程（n 系下的牛顿第二定律）：

$$\dot{\mathbf{v}}^{true} = \mathbf{C}^{true}\mathbf{f}^{b,true} - (2\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n)\times\mathbf{v}^{true} + \mathbf{g}^n \tag{E11}$$

标称速度用标称量传播：

$$\dot{\mathbf{v}}^{nom} = \mathbf{C}^{nom}\tilde{\mathbf{f}}^b - (2\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n)\times\mathbf{v}^{nom} + \mathbf{g}^n \tag{E12}$$

**Step A**：两式相减，得 $\dot{\delta\mathbf{v}} = \dot{\mathbf{v}}^{true} - \dot{\mathbf{v}}^{nom}$：

$$\dot{\delta\mathbf{v}} = \mathbf{C}^{true}\mathbf{f}^{b,true} - \mathbf{C}^{nom}\tilde{\mathbf{f}}^b - (2\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n)\times\delta\mathbf{v} \tag{E13}$$

**Step B**：展开第一项，代入 $(E3)$ 和加速度计误差模型 $\mathbf{f}^{b,true} = \tilde{\mathbf{f}}^b - \delta\mathbf{b}_a - \text{diag}(\mathbf{f}^b)\delta\mathbf{s}_a - \mathbf{w}_{VRW}$：

$$\mathbf{C}^{true}\mathbf{f}^{b,true} = (\mathbf{I} - [\boldsymbol{\phi}]_\times)\mathbf{C}^{nom}(\tilde{\mathbf{f}}^b - \delta\mathbf{b}_a - \text{diag}(\mathbf{f}^b)\delta\mathbf{s}_a - \mathbf{w}_{VRW})$$

展开，忽略 $\boldsymbol{\phi}$ 与 $\delta(\cdot)$ 的二阶乘积（工具 D）：

$$\approx \mathbf{C}^{nom}\tilde{\mathbf{f}}^b - [\boldsymbol{\phi}]_\times\mathbf{C}^{nom}\tilde{\mathbf{f}}^b - \mathbf{C}^{nom}\delta\mathbf{b}_a - \mathbf{C}^{nom}\,\text{diag}(\mathbf{f}^b)\delta\mathbf{s}_a - \mathbf{C}^{nom}\mathbf{w}_{VRW} \tag{E14}$$

**Step C**：利用 $[\boldsymbol{\phi}]_\times\mathbf{C}^{nom}\tilde{\mathbf{f}}^b = \boldsymbol{\phi}\times(\mathbf{C}^{nom}\tilde{\mathbf{f}}^b) = -(\mathbf{C}^{nom}\tilde{\mathbf{f}}^b)\times\boldsymbol{\phi} = -[\mathbf{C}^{nom}\tilde{\mathbf{f}}^b]_\times\boldsymbol{\phi}$（工具 B）：

将 $(E14)$ 代入 $(E13)$，$\mathbf{C}^{nom}\tilde{\mathbf{f}}^b$ 项相消：

$$\boxed{\dot{\delta\mathbf{v}} = \underbrace{[\mathbf{C}_b^n\mathbf{f}^b]_\times}_{F_{V,\phi}}\boldsymbol{\phi} + \underbrace{(-2\boldsymbol{\omega}_{ie}^n - \boldsymbol{\omega}_{en}^n)_\times}_{F_{VV}}\delta\mathbf{v} + \underbrace{\mathbf{C}_b^n}_{F_{V,ba}}\delta\mathbf{b}_a + \underbrace{\mathbf{C}_b^n\,\text{diag}(\mathbf{f}^b)}_{F_{V,sa}}\delta\mathbf{s}_a + \mathbf{C}_b^n\mathbf{w}_{VRW}} \tag{E15}$$

> 其中 $\mathbf{f}^b \approx \tilde{\mathbf{f}}^b$ 为标称比力（加速度计测量值），$[\mathbf{C}_b^n\mathbf{f}^b]_\times$ 是比力在 n 系下的反对称矩阵，反映姿态误差对速度的影响。

---

##### 推导 3：位置误差方程 $\dot{\delta\mathbf{r}}$

在 NED 坐标系下，位置 $\mathbf{r} = [\varphi, \lambda, h]^T$（纬度、经度、高程）与速度 $\mathbf{v} = [v_N, v_E, v_D]^T$ 的运动方程为：

$$\dot{\mathbf{r}} = \mathbf{D}_R^{-1}\mathbf{v} \tag{E16}$$

其中 $\mathbf{D}_R^{-1} = \text{diag}(\frac{1}{R_M+h}, \frac{1}{(R_N+h)\cos\varphi}, -1)$ 是从速度（m/s）到位置变化率（rad/s, rad/s, m/s）的转换矩阵。

真实位置减标称位置的导数：

$$\dot{\delta\mathbf{r}} = \mathbf{D}_R^{-1,true}\mathbf{v}^{true} - \mathbf{D}_R^{-1,nom}\mathbf{v}^{nom} \tag{E17}$$

**Step A**：对 $\mathbf{D}_R^{-1}$ 关于位置误差 $\delta\mathbf{r}$ 进行线性化（$\mathbf{D}_R^{-1}$ 是 $\mathbf{r}$ 的函数）：

$$\mathbf{D}_R^{-1,true} \approx \mathbf{D}_R^{-1,nom} + \frac{\partial \mathbf{D}_R^{-1}}{\partial \mathbf{r}}\bigg|_{nom}\delta\mathbf{r}$$

**Step B**：代入 $(E17)$，展开，忽略 $\delta\mathbf{r}$ 与 $\delta\mathbf{v}$ 的二阶乘积：

$$\dot{\delta\mathbf{r}} \approx \frac{\partial \mathbf{D}_R^{-1}}{\partial \mathbf{r}}\bigg|_{nom}\mathbf{v}^{nom}\cdot\delta\mathbf{r} + \mathbf{D}_R^{-1,nom}\delta\mathbf{v} \tag{E18}$$

第一项的系数矩阵即 $F_{PP}$，第二项的系数 $\mathbf{D}_R^{-1,nom} \approx \mathbf{I}_3$（在误差方程中常近似为单位阵，精确形式见 [gi_engine.cpp L225](src/kf-gins/gi_engine.cpp#L225)）：

$$\boxed{\dot{\delta\mathbf{r}} = \underbrace{F_{PP}}_{见代码L225}\delta\mathbf{r} + \underbrace{\mathbf{I}_3}_{F_{PV}}\delta\mathbf{v}} \tag{E19}$$

---

##### 推导 4：IMU 误差动力学（一阶 GM 过程）

零偏 $\mathbf{b}$ 建模为一阶高斯-马尔科夫过程，其连续时间微分方程为：

$$\dot{\mathbf{b}} = -\frac{1}{\tau_c}\mathbf{b} + \mathbf{w}_b \tag{E20}$$

对误差状态 $\delta\mathbf{b} = \mathbf{b}^{true} - \mathbf{b}^{nom}$ 求导，真值和标称值都满足同形式的方程：

$$\dot{\delta\mathbf{b}} = -\frac{1}{\tau_c}\delta\mathbf{b} + \mathbf{w}_b \tag{E21}$$

因此 $F_{bg,bg} = F_{ba,ba} = F_{sg,sg} = F_{sa,sa} = -\frac{1}{\tau_c}\mathbf{I}_3$，驱动噪声直接进入 $\mathbf{G}$ 矩阵对角位置。

---

##### 汇总：连续误差状态方程

将 $(E10)(E15)(E19)(E21)$ 组合，得完整的连续误差状态方程：

$$\dot{\delta\mathbf{x}} = \mathbf{F}\,\delta\mathbf{x} + \mathbf{G}\,\mathbf{w} \tag{E22}$$

其中 $\mathbf{F}$（$21\times21$）和 $\mathbf{G}$（$21\times18$）的非零子块汇总如下：

| 行\列 | $\delta\mathbf{r}$ | $\delta\mathbf{v}$ | $\boldsymbol{\phi}$ | $\delta\mathbf{b}_g$ | $\delta\mathbf{b}_a$ | $\delta\mathbf{s}_g$ | $\delta\mathbf{s}_a$ |
|------|------|------|------|------|------|------|------|
| $\dot{\delta\mathbf{r}}$ | $F_{PP}$ | $\mathbf{I}_3$ | — | — | — | — | — |
| $\dot{\delta\mathbf{v}}$ | $F_{VP}$ | $F_{VV}$ | $[\mathbf{C}_b^n\mathbf{f}^b]_\times$ | — | $\mathbf{C}_b^n$ | — | $\mathbf{C}_b^n\text{diag}(\mathbf{f}^b)$ |
| $\dot{\boldsymbol{\phi}}$ | $F_{\phi P}$ | $F_{\phi V}$ | $-[\boldsymbol{\omega}_{ie}^n+\boldsymbol{\omega}_{en}^n]_\times$ | $-\mathbf{C}_b^n$ | — | $-\mathbf{C}_b^n\text{diag}(\boldsymbol{\omega}^b)$ | — |
| $\dot{\delta\mathbf{b}}_g$ | — | — | — | $-\frac{1}{\tau_c}\mathbf{I}$ | — | — | — |
| $\dot{\delta\mathbf{b}}_a$ | — | — | — | — | $-\frac{1}{\tau_c}\mathbf{I}$ | — | — |
| $\dot{\delta\mathbf{s}}_g$ | — | — | — | — | — | $-\frac{1}{\tau_c}\mathbf{I}$ | — |
| $\dot{\delta\mathbf{s}}_a$ | — | — | — | — | — | — | $-\frac{1}{\tau_c}\mathbf{I}$ |

$\mathbf{G}$ 矩阵非零块（对应噪声向量 $\mathbf{w} = [\mathbf{w}_{VRW}, \mathbf{w}_{ARW}, \mathbf{w}_{bg}, \mathbf{w}_{ba}, \mathbf{w}_{sg}, \mathbf{w}_{sa}]^T$）：

$$G_{V,VRW} = \mathbf{C}_b^n, \quad G_{\phi,ARW} = \mathbf{C}_b^n, \quad G_{b_g} = G_{b_a} = G_{s_g} = G_{s_a} = \mathbf{I}_3 \tag{E23}$$

---

#### 从微分方程到 F 矩阵

推完 $(E10)(E15)(E19)(E21)$ 之后，很自然会有个疑问：**这些都是微分方程，怎么就"变成"了 $\mathbf{F}$ 矩阵的块？** 这里最容易混的一点是：

> **$\mathbf{F}$ 不是状态转移矩阵，它就是这个微分方程组的系数矩阵本身。**
>
> 需要额外一步积分的是 $\mathbf{F}\to\boldsymbol{\Phi}$，那是下一节的事。

##### (1) 为什么"推出方程"就等于"写出 F 的块"

21 维误差状态满足一个**线性常微分方程组** $\dot{\delta\mathbf{x}} = \mathbf{F}\delta\mathbf{x} + \mathbf{G}\mathbf{w}$，按行展开就是 21 个标量方程。$(E10)$ 正是其中第 7~9 行（$\boldsymbol{\phi}$ 那三行）的向量形式。而 $\mathbf{F}$ 的定义就是"$\delta\mathbf{x}$ 各分量前面的系数"，所以推导完成后只需**照着系数抄进对应位置**：

| $(E10)$ 里的项 | 抄到 $\mathbf{F}$ 的哪个块 | 代码 |
|---|---|---|
| $\boldsymbol{\phi}$ 的系数 | 行 `PHI_ID`(6)，列 `PHI_ID`(6) | [L269](src/kf-gins/gi_engine.cpp#L269) |
| $\delta\mathbf{b}_g$ 的系数 | 行 `PHI_ID`(6)，列 `BG_ID`(9) | [L270](src/kf-gins/gi_engine.cpp#L270) |
| $\delta\mathbf{s}_g$ 的系数 | 行 `PHI_ID`(6)，列 `SG_ID`(15) | [L271](src/kf-gins/gi_engine.cpp#L271) |
| $\delta\mathbf{r}$、$\delta\mathbf{v}$ 的系数（经 $\delta\boldsymbol{\omega}_{in}^n$） | 行 `PHI_ID`(6)，列 `P_ID`(0)、`V_ID`(3) | [L263](src/kf-gins/gi_engine.cpp#L263)、[L268](src/kf-gins/gi_engine.cpp#L268) |
| $\mathbf{w}_{ARW}$ 的系数 | 不进 $\mathbf{F}$，进 $\mathbf{G}$ | [L282](src/kf-gins/gi_engine.cpp#L282) |

等价的看法是 $\mathbf{F} = \left.\dfrac{\partial\,\dot{\delta\mathbf{x}}}{\partial\,\delta\mathbf{x}}\right|_{\text{标称轨迹}}$，即**雅可比矩阵**。之所以能"直接抄"而不必真的求偏导，是因为推导时已经丢掉了二阶小量，方程对 $\delta\mathbf{x}$ 已经严格线性，系数即偏导。

##### (2) 分块结构是怎么拼起来的https://file+.vscode-resource.vscode-cdn.net/home/tyjt/Desktop/ros_ws/src/KF-GINS/src/kf-gins/gi_engine.cpp#L436

状态排布见 [gi_engine.h L260](src/kf-gins/gi_engine.h#L260)：$\delta\mathbf{x}=[\delta\mathbf{r},\delta\mathbf{v},\boldsymbol{\phi},\delta\mathbf{b}_g,\delta\mathbf{b}_a,\delta\mathbf{s}_g,\delta\mathbf{s}_a]^T$，7 组 × 3 维 = 21。**每推导一个方程 = 填满一个块行**：

```
              δr     δv      φ      δbg    δba     δsg      δsa
        ┌────────────────────────────────────────────────────────┐
δṙ  E19 │  Fpp    I3      0       0      0       0        0      │
δv̇  E15 │  Fvp    Fvv   [Cf]ₓ     0      C       0    C·diag(f)  │
φ̇   E10 │  Fφp    Fφv  -[ωin]ₓ   -C      0   -C·diag(ω)   0      │
δḃg E21 │   0      0      0     -I/τ     0       0        0      │
δḃa E21 │   0      0      0       0    -I/τ      0        0      │
δṡg E21 │   0      0      0       0      0     -I/τ       0      │
δṡa E21 │   0      0      0       0      0       0      -I/τ     │
        └────────────────────────────────────────────────────────┘
```

零块的物理含义是"该状态不**直接**驱动这一行的导数"。例如 $\delta\mathbf{b}_a$ 那一列在 $\dot{\boldsymbol{\phi}}$ 行是 0 —— 加计零偏不直接影响姿态误差变化率，它只能通过 速度 → 位置 → $\delta\boldsymbol{\omega}_{in}^n$ 间接影响，那是后续传播步骤的事。

##### (3) 最关键：这个方程根本不是用来算误差的

这往往才是困惑的真正来源。看 [EKFPredict L369-370](src/kf-gins/gi_engine.cpp#L369-L370)：

```cpp
Cov_ = Phi * Cov_ * Phi.transpose() + Qd;   // ← Φ 的真正用途
dx_  = Phi * dx_;                            // ← 恒等于 0
```

KF-GINS 是**反馈式 ESKF**：每次 `gnssUpdate` 后立刻调用 `stateFeedback`（[L113-114](src/kf-gins/gi_engine.cpp#L113-L114)、[L122-123](src/kf-gins/gi_engine.cpp#L122-L123)、[L138-139](src/kf-gins/gi_engine.cpp#L138-L139)），而 `stateFeedback` 最后一句是 `dx_.setZero()`（[L436](src/kf-gins/gi_engine.cpp#L436)）。所以 `dx_` 进入传播时**永远是零向量**，那行 `dx_ = Phi * dx_` 实际是空操作。

也就是说：

> 推导 $(E10)$ 这些微分方程，**不是为了算出误差是多少** —— 误差是随机量，其均值本来就是 0，算不出来。
> 是为了知道**误差的不确定度如何随时间增长、各状态之间的相关性如何建立**，即协方差 $\mathbf{P}$ 的演化。

而这个相关性正是整个 ESKF 的命门。举例：$F_{V\phi}=[\mathbf{C}_b^n\mathbf{f}^b]_\times$ 这一块会让 $\mathbf{P}$ 中"速度–姿态"的互协方差随时间累积；等 GNSS 位置观测到来时，卡尔曼增益 $\mathbf{K}=\mathbf{P}\mathbf{H}^T(\cdot)^{-1}$ 就是靠这个互协方差，**把一个纯位置观测的信息分配给姿态和零偏**。没有这一块，GNSS 永远修不了航向。

> **一个实战印证**：若 IMU 轴向装反（比如加计 x/y 与实际前右方向不符），则 $\mathbf{f}^b$ 是错的 → $F_{V\phi}$ 是错的 → $\mathbf{P}$ 中建立的相关性是错的 → GNSS 的信息被分配到了错误的状态上。实测现象是陀螺 z 零偏被估到 2000 °/h 量级、航向误差上百度，**而位置依然很准**（因为位置是直接观测量，不依赖这些互相关）。这也说明：位置精度好 ≠ 解算正确。

一句话概括分工：**INS 机械编排负责算"值"，$\mathbf{F}/\boldsymbol{\Phi}$ 负责算"值有多不准、以及不准的方式"，卡尔曼增益再据此把观测信息按比例分配给各个状态。**

---

#### 离散化：从连续方程到离散更新

连续方程 $(E22)$ 的精确离散解为矩阵指数（**状态转移矩阵**）：

$$\boldsymbol{\Phi}(t+\Delta t, t) = e^{\mathbf{F}\Delta t} = \mathbf{I} + \mathbf{F}\Delta t + \frac{(\mathbf{F}\Delta t)^2}{2!} + \cdots \tag{E24}$$

工程中取一阶近似：

$$\boxed{\boldsymbol{\Phi} \approx \mathbf{I} + \mathbf{F}\Delta t} \tag{E25}$$

对应代码 [L291-292](src/kf-gins/gi_engine.cpp#L291-L292)。这一步有**两个隐含条件**：

1. **$\mathbf{F}$ 在 $\Delta t$ 内视为常数**（分段常数假设）。$\mathbf{F}$ 依赖标称状态，代码用的是**上一历元**的 `pvapre_` 而非 `pvacur_`，正是基于此假设；10 ms 内标称位置/速度/姿态的变化可忽略。

2. **$\|\mathbf{F}\Delta t\|$ 足够小**，使二阶项 $(\mathbf{F}\Delta t)^2/2$ 可略。$\mathbf{F}$ 中最大的元素是 $F_{V\phi}=[\mathbf{C}_b^n\mathbf{f}^b]_\times$，量级约 $g\approx 9.8$：

   | IMU 频率 | $\Delta t$ | 一阶项 $\|\mathbf{F}\Delta t\|$ | 二阶项 $\|\mathbf{F}\Delta t\|^2/2$ | 结论 |
   |---|---|---|---|---|
   | 200 Hz | 0.005 s | 0.049 | 0.0012 | 可略 |
   | 100 Hz | 0.01 s | 0.098 | 0.0048 | 可略 |
   | 10 Hz | 0.1 s | 0.98 | 0.48 | **完全不能略** |

   这就是 KF-GINS 要求高频 IMU 的原因之一。

离散系统噪声协方差的精确表达式为：

$$\mathbf{Q}_d = \int_0^{\Delta t} \boldsymbol{\Phi}(\tau)\,\mathbf{G}\mathbf{Q}_c\mathbf{G}^T\,\boldsymbol{\Phi}^T(\tau)\,d\tau \tag{E26}$$

一阶近似 $\boldsymbol{\Phi}(\tau) \approx \mathbf{I} + \mathbf{F}\tau$，代入 $(E26)$：

$$\mathbf{Q}_d \approx \int_0^{\Delta t} (\mathbf{I} + \mathbf{F}\tau)\,\mathbf{G}\mathbf{Q}_c\mathbf{G}^T\,(\mathbf{I} + \mathbf{F}\tau)^T\,d\tau$$

取 $\tau = 0$ 的零阶近似得 $\mathbf{Q}_d^{(0)} = \mathbf{G}\mathbf{Q}_c\mathbf{G}^T\Delta t$，代码中再做对称化（等效于梯形积分）：

$$\boxed{\mathbf{Q}_d = \frac{\boldsymbol{\Phi}\,\mathbf{Q}_d^{(0)}\,\boldsymbol{\Phi}^T + \mathbf{Q}_d^{(0)}}{2}} \tag{E27}$$

---

#### ESKF 预测步（Predict）

在已知 $k-1$ 时刻误差状态均值 $\hat{\delta\mathbf{x}}_{k-1}$ 和协方差 $\mathbf{P}_{k-1}$ 的条件下，向前传播至 $k$ 时刻：

$$\hat{\delta\mathbf{x}}_k^- = \boldsymbol{\Phi}\,\hat{\delta\mathbf{x}}_{k-1} \tag{E28}$$

$$\mathbf{P}_k^- = \boldsymbol{\Phi}\,\mathbf{P}_{k-1}\,\boldsymbol{\Phi}^T + \mathbf{Q}_d \tag{E29}$$

> 每次 GNSS 更新后做状态反馈将 $\hat{\delta\mathbf{x}}$ 清零，因此预测步 $(E28)$ 输出始终为零向量，但 $(E29)$ 中协方差的传播是实质性的——反映 IMU 积分不确定性随时间积累。

---

#### ESKF 更新步（Update）

当 GNSS 观测 $\mathbf{z}_k$ 到达时，计算新息（用标称状态，不是真实状态）：

$$\boldsymbol{\nu}_k = \mathbf{z}_k - h(\mathbf{x}_k^{nom}) \tag{E30}$$

其中 $h(\mathbf{x}^{nom}) = \mathbf{D}_R(\mathbf{r}^{nom}_{ant} - \mathbf{r}^{nom}) = \mathbf{0}$（若天线与 IMU 重合），一般情况下含杆臂修正。

线性化观测方程（对误差状态 $\delta\mathbf{x}$ 求偏导得 $\mathbf{H}$ 矩阵），然后标准 EKF 更新：

$$\mathbf{K}_k = \mathbf{P}_k^-\mathbf{H}^T(\mathbf{H}\mathbf{P}_k^-\mathbf{H}^T + \mathbf{R})^{-1} \tag{E31}$$

$$\hat{\delta\mathbf{x}}_k = \hat{\delta\mathbf{x}}_k^- + \mathbf{K}_k(\boldsymbol{\nu}_k - \mathbf{H}\hat{\delta\mathbf{x}}_k^-) = \mathbf{K}_k\boldsymbol{\nu}_k \tag{E32}$$

$$\mathbf{P}_k = (\mathbf{I} - \mathbf{K}_k\mathbf{H})\mathbf{P}_k^-(\mathbf{I} - \mathbf{K}_k\mathbf{H})^T + \mathbf{K}_k\mathbf{R}\mathbf{K}_k^T \tag{E33}$$

---

#### 状态反馈（Injection）

将估计到的误差 $\hat{\delta\mathbf{x}}_k$ 注入标称状态，实现闭环校正：

对欧氏空间分量（位置、速度、零偏、比例因子）直接加减：

$$\mathbf{r}^{nom} \leftarrow \mathbf{r}^{nom} - \mathbf{D}_R^{-1}\hat{\delta\mathbf{r}}, \quad \mathbf{v}^{nom} \leftarrow \mathbf{v}^{nom} - \hat{\delta\mathbf{v}} \tag{E34}$$

$$\mathbf{b}_g \leftarrow \mathbf{b}_g + \hat{\delta\mathbf{b}}_g, \quad \mathbf{b}_a \leftarrow \mathbf{b}_a + \hat{\delta\mathbf{b}}_a \tag{E35}$$

对姿态（流形上的量），用 phi 角误差对应的旋转四元数左乘：

$$q_{bn}^{nom} \leftarrow q(\hat{\boldsymbol{\phi}}) \otimes q_{bn}^{nom} \tag{E36}$$

其中 $q(\hat{\boldsymbol{\phi}}) \approx [1, \frac{1}{2}\hat{\boldsymbol{\phi}}^T]^T$ 是小角度对应的旋转四元数。

最后将误差状态清零（Reset）：

$$\hat{\delta\mathbf{x}} \leftarrow \mathbf{0} \tag{E37}$$

> **为何要 Reset？** 注入后标称状态已经包含了估计误差，继续保留 $\hat{\delta\mathbf{x}} \neq \mathbf{0}$ 会导致下一周期 EKF 预测时重复叠加，因此必须清零，让下一轮从零开始积累新的误差。

---

#### 与 KF/EKF 的公式级对比

$$\boxed{\text{KF: } \mathbf{x}_k = \mathbf{A}\mathbf{x}_{k-1} + \mathbf{w}}$$

$$\boxed{\text{EKF: } \mathbf{x}_k = f(\mathbf{x}_{k-1}) + \mathbf{w},\ \text{用雅可比 } \mathbf{F}_k \text{ 传播协方差}}$$

$$\boxed{\text{ESKF: } \underbrace{\mathbf{x}^{nom}_k = f(\mathbf{x}^{nom}_{k-1}, u)}_\text{机械编排（精确非线性）},\quad \underbrace{\delta\mathbf{x}_k^- = \boldsymbol{\Phi}\delta\mathbf{x}_{k-1},\quad \mathbf{P}_k^- = \boldsymbol{\Phi}\mathbf{P}_{k-1}\boldsymbol{\Phi}^T + \mathbf{Q}_d}_\text{误差状态线性传播}}$$

---

#### 本项目的 ESKF 全流程（对应代码）

| 步骤 | 数学操作 | 公式编号 | 代码 |
|------|---------|---------|------|
| ① 标称状态传播 | INS 机械编排积分 $\mathbf{x}^{nom}_{k} = f(\mathbf{x}^{nom}_{k-1}, \tilde{u})$ | — | `INSMech::insMech()` |
| ② 线性化 $\mathbf{F}$, $\mathbf{G}$ | 在当前标称状态处按 $(E10)(E15)(E19)(E21)$ 计算 | $(E22)$ | `insPropagation()` 中构造 F/G |
| ③ 离散化 $\boldsymbol{\Phi}$, $\mathbf{Q}_d$ | $(E25)(E27)$ | $(E25)(E27)$ | [gi_engine.cpp L291–297](src/kf-gins/gi_engine.cpp#L291) |
| ④ 协方差传播 | $\mathbf{P}^- = \boldsymbol{\Phi}\mathbf{P}\boldsymbol{\Phi}^T + \mathbf{Q}_d$ | $(E29)$ | `EKFPredict()` |
| ⑤ 计算新息 | $\boldsymbol{\nu} = \mathbf{D}_R(\mathbf{r}^{nom}_{ant} - \mathbf{r}^{GNSS})$ | $(E30)$ | `gnssUpdate()` |
| ⑥ 卡尔曼增益 | $\mathbf{K} = \mathbf{P}^-\mathbf{H}^T(\mathbf{H}\mathbf{P}^-\mathbf{H}^T + \mathbf{R})^{-1}$ | $(E31)$ | `EKFUpdate()` |
| ⑦ 误差状态更新 | $\hat{\delta\mathbf{x}} = \mathbf{K}\boldsymbol{\nu}$，$\mathbf{P}$ Joseph 更新 | $(E32)(E33)$ | `EKFUpdate()` |
| ⑧ 状态反馈 | $(E34)(E35)(E36)$，然后 $\hat{\delta\mathbf{x}} \leftarrow \mathbf{0}$ | $(E37)$ | `stateFeedback()` |

---

## 1. 系统框架与文件结构

```
src/
├── kf_gins.cpp            # 主程序：数据读取、主循环、结果输出
├── common/
│   ├── types.h            # 基础数据结构（GNSS, IMU, Pose）
│   ├── earth.h            # WGS84 椭球模型、地球参数、坐标变换
│   ├── rotation.h         # 旋转表示转换（四元数/矩阵/欧拉角/旋转向量）
│   └── angle.h            # 角度单位转换常数（D2R, R2D）
├── fileio/                # 文件读写（IMU/GNSS/结果）
└── kf-gins/
    ├── kf_gins_types.h    # 扩展数据结构（PVA, ImuError, NavState, GINSOptions）
    ├── gi_engine.h/.cpp   # 核心引擎：EKF 预测/更新/状态反馈
    ├── insmech.h/.cpp     # INS 机械编排：速度/位置/姿态更新
```

### 整体数据流

```
IMU 原始数据 ──► 误差补偿 ──► INS 机械编排（传播）
                                    │
                         EKF 状态协方差传播（Predict）
                                    │
GNSS 位置观测 ──────────────► EKF 量测更新（Update）
                                    │
                         状态反馈（闭环误差补偿）
                                    │
                         输出 PVA + IMU 误差
```

---

### EKF Predict — 数学原理与代码对应

#### 背景：连续误差状态方程

IMU 机械编排本质上是对真实导航状态的积分。对该非线性系统在当前估计值处线性化，得到**误差状态**的连续动力学方程：

$$\dot{\mathbf{x}} = \mathbf{F}\mathbf{x} + \mathbf{G}\mathbf{w}, \quad \mathbf{w} \sim \mathcal{N}(\mathbf{0},\ \mathbf{Q}_c)$$

其中 $\mathbf{x} \in \mathbb{R}^{21}$ 为误差状态向量，$\mathbf{F}$ 为系统矩阵，$\mathbf{G}$ 为噪声驱动矩阵，$\mathbf{Q}_c$ 为连续时间功率谱密度矩阵。

#### 第一步：构造连续系统噪声矩阵 $\mathbf{Q}_c$（初始化时完成，`GIEngine` 构造函数）

18 维噪声向量 $\mathbf{w}$ 的各分量独立，$\mathbf{Q}_c$ 为对角阵：

$$\mathbf{Q}_c = \text{diag}\!\left(\sigma^2_{VRW},\ \sigma^2_{ARW},\ \frac{2\sigma^2_{bg}}{\tau_c},\ \frac{2\sigma^2_{ba}}{\tau_c},\ \frac{2\sigma^2_{sg}}{\tau_c},\ \frac{2\sigma^2_{sa}}{\tau_c}\right)$$

各项块（每块 $3\times3$ 对角）含义：

| 噪声分量 | 索引 | 公式 | 对应参数 |
|---------|------|------|---------|
| 加速度计随机游走（VRW） | `VRW_ID=0` | $\sigma_{VRW}^2 \cdot \mathbf{I}_3$ | `acc_vrw` |
| 陀螺随机游走（ARW） | `ARW_ID=3` | $\sigma_{ARW}^2 \cdot \mathbf{I}_3$ | `gyr_arw` |
| 陀螺零偏驱动噪声 | `BGSTD_ID=6` | $\frac{2\sigma_{bg}^2}{\tau_c} \cdot \mathbf{I}_3$ | `gyrbias_std`, `corr_time` |
| 加速度计零偏驱动噪声 | `BASTD_ID=9` | $\frac{2\sigma_{ba}^2}{\tau_c} \cdot \mathbf{I}_3$ | `accbias_std`, `corr_time` |
| 陀螺比例因子驱动噪声 | `SGSTD_ID=12` | $\frac{2\sigma_{sg}^2}{\tau_c} \cdot \mathbf{I}_3$ | `gyrscale_std`, `corr_time` |
| 加速度计比例因子驱动噪声 | `SASTD_ID=15` | $\frac{2\sigma_{sa}^2}{\tau_c} \cdot \mathbf{I}_3$ | `accscale_std`, `corr_time` |

> **为何 GM 过程噪声是 $2\sigma^2/\tau_c$？**  
> 一阶 GM 过程 $\dot{b} = -\frac{1}{\tau_c}b + w$ 的稳态方差满足 $\sigma_b^2 = \frac{\tau_c}{2}q$，因此使稳态方差等于 $\sigma_b^2$ 所需的驱动噪声强度为 $q = \frac{2\sigma_b^2}{\tau_c}$。

对应代码 → [gi_engine.cpp L47–55](src/kf-gins/gi_engine.cpp#L47)：

```cpp
Qc_.block(ARW_ID,   ARW_ID,   3, 3) = gyr_arw.cwiseProduct(gyr_arw).asDiagonal();       // L47
Qc_.block(VRW_ID,   VRW_ID,   3, 3) = acc_vrw.cwiseProduct(acc_vrw).asDiagonal();       // L48
Qc_.block(BGSTD_ID, BGSTD_ID, 3, 3) = 2/tau_c * gyrbias_std.cwiseProduct(gyrbias_std).asDiagonal(); // L49
Qc_.block(BASTD_ID, BASTD_ID, 3, 3) = 2/tau_c * accbias_std.cwiseProduct(accbias_std).asDiagonal(); // L51
// 同理 SG(L53), SA(L55)
```

---

#### 第二步：构造系统矩阵 $\mathbf{F}$（每个 IMU 历元，`insPropagation`）

$\mathbf{F}$ 是 $21\times21$ 的分块矩阵，由对非线性方程线性化得到，使用**上一历元状态**计算。以下为各非零子块：

**位置误差行（$F_{P\cdot}$）：** → [L225–226](src/kf-gins/gi_engine.cpp#L225)

$$F_{PP} = \begin{bmatrix} -\frac{v_D}{R_M+h} & 0 & \frac{v_N}{R_M+h} \\ \frac{v_E\tan\varphi}{R_N+h} & -\frac{v_D+v_N\tan\varphi}{R_N+h} & \frac{v_E}{R_N+h} \\ 0 & 0 & 0 \end{bmatrix}, \quad F_{PV} = \mathbf{I}_3$$

**速度误差行（$F_{V\cdot}$）：** → [L240–253](src/kf-gins/gi_engine.cpp#L240) 包含重力梯度、哥氏力对位置/速度/姿态/IMU误差的偏导：

$$F_{V,\phi} = \left[\mathbf{C}_b^n \mathbf{f}^b\right]_\times, \quad F_{V,ba} = \mathbf{C}_b^n, \quad F_{V,sa} = \mathbf{C}_b^n \cdot \text{diag}(\mathbf{f}^b)$$

其中 $\mathbf{f}^b = \Delta\mathbf{v} / \Delta t$ 为 b 系下的比力（加速度计输出），$[\cdot]_\times$ 为反对称矩阵。

**姿态误差行（$F_{\phi\cdot}$，phi 角误差模型）：** → [L263–271](src/kf-gins/gi_engine.cpp#L263)

$$F_{\phi\phi} = -\left[\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n\right]_\times, \quad F_{\phi,bg} = -\mathbf{C}_b^n, \quad F_{\phi,sg} = -\mathbf{C}_b^n \cdot \text{diag}(\boldsymbol{\omega}^b)$$

其中 $\boldsymbol{\omega}^b = \Delta\boldsymbol{\theta}/\Delta t$ 为陀螺输出角速度。

**IMU 误差行（一阶 GM 过程）：** → [L275–278](src/kf-gins/gi_engine.cpp#L275)

$$F_{bg,bg} = F_{ba,ba} = F_{sg,sg} = F_{sa,sa} = -\frac{1}{\tau_c}\mathbf{I}_3$$

**噪声驱动矩阵 $\mathbf{G}$（$21\times18$）：** → [L282–287](src/kf-gins/gi_engine.cpp#L282)

$$G_{V,VRW} = \mathbf{C}_b^n, \quad G_{\phi,ARW} = \mathbf{C}_b^n, \quad G_{bg,BGSTD} = G_{ba,BASTD} = G_{sg,SGSTD} = G_{sa,SASTD} = \mathbf{I}_3$$

---

#### 第三步：离散化——状态转移矩阵 $\boldsymbol{\Phi}$ 与离散噪声 $\mathbf{Q}_d$

连续方程 $\dot{\mathbf{x}} = \mathbf{F}\mathbf{x} + \mathbf{G}\mathbf{w}$ 精确离散解为矩阵指数 $\boldsymbol{\Phi} = e^{\mathbf{F}\Delta t}$，工程中取**一阶近似**：

$$\boxed{\boldsymbol{\Phi} \approx \mathbf{I} + \mathbf{F}\Delta t}$$

对应代码 → [L291–292](src/kf-gins/gi_engine.cpp#L291)：
```cpp
Phi.setIdentity();           // L291
Phi = Phi + F * imucur.dt;  // L292
```

离散系统噪声协方差的精确表达式为 $\mathbf{Q}_d = \int_0^{\Delta t} \boldsymbol{\Phi}(\tau)\mathbf{G}\mathbf{Q}_c\mathbf{G}^T\boldsymbol{\Phi}^T(\tau)\,d\tau$，工程近似为：

$$\mathbf{Q}_d^{(0)} = \mathbf{G}\mathbf{Q}_c\mathbf{G}^T \cdot \Delta t$$

再做**对称化处理**，等效于取梯形积分，提高数值精度：

$$\boxed{\mathbf{Q}_d = \frac{\boldsymbol{\Phi}\,\mathbf{Q}_d^{(0)}\,\boldsymbol{\Phi}^T + \mathbf{Q}_d^{(0)}}{2}}$$

对应代码 → [L296–297](src/kf-gins/gi_engine.cpp#L296)：
```cpp
Qd = G * Qc_ * G.transpose() * imucur.dt;      // L296
Qd = (Phi * Qd * Phi.transpose() + Qd) / 2;    // L297
```

---

#### 第四步：EKF 预测传播（`EKFPredict`）

误差状态和协方差矩阵按以下公式传播：

$$\boxed{\hat{\mathbf{x}}^-_{k} = \boldsymbol{\Phi}\,\hat{\mathbf{x}}_{k-1}}$$

$$\boxed{\mathbf{P}^-_{k} = \boldsymbol{\Phi}\,\mathbf{P}_{k-1}\,\boldsymbol{\Phi}^T + \mathbf{Q}_d}$$

> 因为每次 GNSS 更新后都执行状态反馈将 $\hat{\mathbf{x}}$ 清零，所以在两次更新之间 $\hat{\mathbf{x}}^- \equiv \mathbf{0}$，上式第一行始终输出零向量，但仍需保留以支持**无 GNSS 的纯惯导传播**场景。

对应代码 → [gi_engine.cpp L362–371](src/kf-gins/gi_engine.cpp#L362)：
```cpp
void GIEngine::EKFPredict(MatrixXd &Phi, MatrixXd &Qd) {
    Cov_ = Phi * Cov_ * Phi.transpose() + Qd;  // L369 协方差传播
    dx_  = Phi * dx_;                           // L370 误差状态传播
}
```

---

### EKF Update — 数学原理与代码对应

#### 第一步：构造量测方程（`gnssUpdate`）

**杆臂补偿**：IMU 中心与 GNSS 天线相位中心之间存在安装偏移 $\mathbf{l}^b$（在 b 系下已知），需将 IMU 位置换算到天线位置：

$$\mathbf{r}_{ant} = \mathbf{r}_{IMU} + \mathbf{D}_R^{-1}\mathbf{C}_b^n\mathbf{l}^b$$

其中位置转换矩阵将弧度单位转为米：

$$\mathbf{D}_R^{-1} = \text{diag}(R_M+h,\ (R_N+h)\cos\varphi,\ -1)$$

**量测新息**（将位置差从弧度/米混合单位统一为米）：

$$\boxed{\delta\mathbf{z} = \mathbf{D}_R\,(\mathbf{r}_{ant} - \mathbf{r}_{GNSS})}$$

对应代码 → [gi_engine.cpp L304–317](src/kf-gins/gi_engine.cpp#L304)：
```cpp
Dr_inv      = Earth::DRi(pvacur_.pos);
Dr          = Earth::DR(pvacur_.pos);
antenna_pos = pvacur_.pos + Dr_inv * pvacur_.att.cbn * options_.antlever; // L312
dz          = Dr * (antenna_pos - gnssdata.blh);                          // L317
```

**量测矩阵 $\mathbf{H}$（$3\times21$）** → [L320–325](src/kf-gins/gi_engine.cpp#L320) 由量测方程对误差状态求偏导得到。对 $\delta\mathbf{z}$ 关于 $\mathbf{x}$ 线性化：

- 天线位置 $\mathbf{r}_{ant}$ 对位置误差 $\delta\mathbf{r}$ 的偏导 → $\mathbf{I}_3$
- 天线位置对姿态误差 $\boldsymbol{\phi}$ 的偏导（杆臂随姿态旋转）：$\frac{\partial(\mathbf{C}_b^n\mathbf{l}^b)}{\partial\boldsymbol{\phi}} = -[\mathbf{C}_b^n\mathbf{l}^b]_\times$ → 对应 $+[\mathbf{C}_b^n\mathbf{l}^b]_\times$

$$\boxed{H = \begin{bmatrix} \mathbf{I}_3 & \mathbf{0}_3 & [\mathbf{C}_b^n\mathbf{l}^b]_\times & \mathbf{0}_{3\times12} \end{bmatrix}}$$

> 若杆臂为零，$H$ 退化为只有位置列有 $\mathbf{I}_3$，姿态列为零。

**量测噪声矩阵 $\mathbf{R}$（$3\times3$）** → [L328–330](src/kf-gins/gi_engine.cpp#L328)：直接使用 GNSS 输出的位置标准差：

$$\mathbf{R} = \text{diag}(\sigma_N^2,\ \sigma_E^2,\ \sigma_D^2)$$

---

#### 第二步：计算卡尔曼增益 $\mathbf{K}$

$$\boxed{\mathbf{K} = \mathbf{P}^-\mathbf{H}^T\left(\mathbf{H}\mathbf{P}^-\mathbf{H}^T + \mathbf{R}\right)^{-1}}$$

$\mathbf{H}\mathbf{P}^-\mathbf{H}^T + \mathbf{R}$ 是新息协方差矩阵 $\mathbf{S}$（$3\times3$），取逆计算量很小。→ [L381–383](src/kf-gins/gi_engine.cpp#L381)

---

#### 第三步：更新误差状态与协方差（Joseph 形式）

**误差状态更新**：

$$\boxed{\hat{\mathbf{x}} = \hat{\mathbf{x}}^- + \mathbf{K}(\delta\mathbf{z} - \mathbf{H}\hat{\mathbf{x}}^-)}$$

因状态反馈后 $\hat{\mathbf{x}}^- = \mathbf{0}$，实际简化为 $\hat{\mathbf{x}} = \mathbf{K}\,\delta\mathbf{z}$。

**协方差更新（Joseph 对称形式）**：

$$\boxed{\mathbf{P} = (\mathbf{I} - \mathbf{K}\mathbf{H})\,\mathbf{P}^-\,(\mathbf{I} - \mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}\mathbf{K}^T}$$

> **为何不用标准形式 $\mathbf{P} = (\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}^-$？**  
> 标准形式仅在 $\mathbf{K}$ 是**最优**卡尔曼增益时成立，且在数值计算中容易因舍入误差破坏 $\mathbf{P}$ 的对称正定性。Joseph 形式对任意 $\mathbf{K}$ 均保证 $\mathbf{P}$ 对称正定，鲁棒性更强。

对应代码 → [gi_engine.cpp L373–395](src/kf-gins/gi_engine.cpp#L373)：
```cpp
void GIEngine::EKFUpdate(MatrixXd &dz, MatrixXd &H, MatrixXd &R) {
    auto temp = H * Cov_ * H.transpose() + R;           // L381 新息协方差 S
    MatrixXd K = Cov_ * H.transpose() * temp.inverse(); // L383 卡尔曼增益 K

    MatrixXd I;
    I.resizeLike(Cov_);
    I.setIdentity();
    I = I - K * H;                                       // (I - KH)

    dx_  = dx_ + K * (dz - H * dx_);                    // L394 误差状态更新
    Cov_ = I * Cov_ * I.transpose() + K * R * K.transpose(); // L395 Joseph 形式
}
```

---

#### 第四步：状态反馈后协方差的物理意义

更新完成后 $\mathbf{P}$ 对角线元素 $P_{ii}$ 的平方根即为各状态分量的**后验标准差**，反映当前估计不确定性。输出到 `KF_GINS_STD.txt` 的正是 $\sqrt{P_{ii}}$：

```cpp
// 位置/速度标准差（m, m/s）
result.push_back(sqrt(cov(i, i)));
// 姿态标准差转为度
result.push_back(sqrt(cov(i, i)) * R2D);
// 陀螺零偏标准差转为 deg/h
result.push_back(sqrt(cov(i, i)) * R2D * 3600);
```

---

### Predict / Update 公式汇总

| 步骤 | 公式 | 代码跳转 |
|------|------|----------|
| 连续噪声矩阵 | $\mathbf{Q}_c = \text{diag}(\sigma^2_{VRW}, \sigma^2_{ARW}, \frac{2\sigma^2_b}{\tau_c}, \ldots)$ | [gi_engine.cpp L47–55](src/kf-gins/gi_engine.cpp#L47) |
| F 矩阵（位置行） | $F_{PP},\ F_{PV}=\mathbf{I}$ | [gi_engine.cpp L225–226](src/kf-gins/gi_engine.cpp#L225) |
| F 矩阵（速度行） | $F_{V\phi},\ F_{Vba},\ F_{Vsa}$ | [gi_engine.cpp L240–253](src/kf-gins/gi_engine.cpp#L240) |
| F 矩阵（姿态行） | $F_{\phi\phi},\ F_{\phi bg},\ F_{\phi sg}$ | [gi_engine.cpp L263–271](src/kf-gins/gi_engine.cpp#L263) |
| F 矩阵（GM过程） | $F_{bb}=-\frac{1}{\tau_c}\mathbf{I}$ | [gi_engine.cpp L275–278](src/kf-gins/gi_engine.cpp#L275) |
| G 矩阵 | $G_{V,VRW}=\mathbf{C}_b^n$，等 | [gi_engine.cpp L282–287](src/kf-gins/gi_engine.cpp#L282) |
| 状态转移矩阵 | $\boldsymbol{\Phi} = \mathbf{I} + \mathbf{F}\Delta t$ | [gi_engine.cpp L291–292](src/kf-gins/gi_engine.cpp#L291) |
| 离散噪声矩阵 | $\mathbf{Q}_d = \frac{\boldsymbol{\Phi}\mathbf{G}\mathbf{Q}_c\mathbf{G}^T\Delta t\,\boldsymbol{\Phi}^T + \mathbf{G}\mathbf{Q}_c\mathbf{G}^T\Delta t}{2}$ | [gi_engine.cpp L296–297](src/kf-gins/gi_engine.cpp#L296) |
| **EKF 预测** | $\mathbf{P}^- = \boldsymbol{\Phi}\mathbf{P}\boldsymbol{\Phi}^T + \mathbf{Q}_d$ | [gi_engine.cpp L369–370](src/kf-gins/gi_engine.cpp#L369) |
| 天线位置/量测新息 | $\delta\mathbf{z} = \mathbf{D}_R(\mathbf{r}_{ant} - \mathbf{r}_{GNSS})$ | [gi_engine.cpp L312–317](src/kf-gins/gi_engine.cpp#L312) |
| 量测矩阵 H | $H=\begin{bmatrix}\mathbf{I}_3 & \mathbf{0} & [\mathbf{C}_b^n\mathbf{l}^b]_\times & \cdots\end{bmatrix}$ | [gi_engine.cpp L324–325](src/kf-gins/gi_engine.cpp#L324) |
| 量测噪声矩阵 R | $\mathbf{R}=\text{diag}(\sigma_N^2, \sigma_E^2, \sigma_D^2)$ | [gi_engine.cpp L330](src/kf-gins/gi_engine.cpp#L330) |
| 卡尔曼增益 | $\mathbf{K} = \mathbf{P}^-\mathbf{H}^T(\mathbf{H}\mathbf{P}^-\mathbf{H}^T + \mathbf{R})^{-1}$ | [gi_engine.cpp L381–383](src/kf-gins/gi_engine.cpp#L381) |
| 误差状态更新 | $\hat{\mathbf{x}} = \mathbf{K}\,\delta\mathbf{z}$ | [gi_engine.cpp L394](src/kf-gins/gi_engine.cpp#L394) |
| **EKF 更新** | $\mathbf{P} = (\mathbf{I}-\mathbf{K}\mathbf{H})\mathbf{P}^-(\mathbf{I}-\mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}\mathbf{K}^T$ | [gi_engine.cpp L395](src/kf-gins/gi_engine.cpp#L395) |
| 状态反馈（位置） | $\mathbf{r} \mathrel{-}= \mathbf{D}_R^{-1}\delta\mathbf{r}$ | [gi_engine.cpp L406](src/kf-gins/gi_engine.cpp#L406) |
| 状态反馈（速度） | $\mathbf{v} \mathrel{-}= \delta\mathbf{v}$ | [gi_engine.cpp L411](src/kf-gins/gi_engine.cpp#L411) |
| 状态反馈（姿态） | $q_{bn} \leftarrow q(\boldsymbol{\phi})\otimes q_{bn}$ | [gi_engine.cpp L417](src/kf-gins/gi_engine.cpp#L417) |

---

## 2. 坐标系与基础定义

| 坐标系 | 符号 | 说明 |
|--------|------|------|
| 地心地固系 | e 系 | 以地心为原点，x 轴指向本初子午线与赤道交点 |
| 导航坐标系 | n 系 | 当地水平坐标系，x 轴朝北，y 轴朝东，z 轴朝下（NED） |
| 载体坐标系 | b 系 | 固连于 IMU，IMU 输出在 b 系下表示 |

### WGS84 椭球关键参数（`earth.h`）

| 参数 | 值 | 含义 |
|------|-----|------|
| `WGS84_WIE` | $7.2921151467 \times 10^{-5}$ rad/s | 地球自转角速度 |
| `WGS84_RA` | 6378137.0 m | 长半轴 |
| `WGS84_E1` | 0.006694… | 第一偏心率平方 |

### 子午圈半径 $R_M$ 与卯酉圈半径 $R_N$

$$R_M = \frac{a(1-e^2)}{(1-e^2\sin^2\varphi)^{3/2}}, \quad R_N = \frac{a}{\sqrt{1-e^2\sin^2\varphi}}$$

---

## 3. 数据类型与状态向量

### 输入数据结构

```cpp
struct IMU {
    double time;     // GPS 周内秒
    double dt;       // 采样间隔
    Vector3d dtheta; // 角增量（rad）= 陀螺积分
    Vector3d dvel;   // 速度增量（m/s）= 加速度计积分
};

struct GNSS {
    double time;
    Vector3d blh;  // 纬度(rad)、经度(rad)、高程(m)
    Vector3d std;  // 位置标准差(m)
    bool isvalid;
};
```

### EKF 状态向量（21 维）

$$\mathbf{x} = \begin{bmatrix} \delta\mathbf{r} & \delta\mathbf{v} & \boldsymbol{\phi} & \delta\mathbf{b}_g & \delta\mathbf{b}_a & \delta\mathbf{s}_g & \delta\mathbf{s}_a \end{bmatrix}^T$$

| 状态 | 维数 | 含义 | 索引 |
|------|------|------|------|
| $\delta\mathbf{r}$ | 3 | 位置误差（n 系，m） | `P_ID = 0` |
| $\delta\mathbf{v}$ | 3 | 速度误差（n 系，m/s） | `V_ID = 3` |
| $\boldsymbol{\phi}$ | 3 | 姿态误差（phi 角，rad） | `PHI_ID = 6` |
| $\delta\mathbf{b}_g$ | 3 | 陀螺零偏误差（rad/s） | `BG_ID = 9` |
| $\delta\mathbf{b}_a$ | 3 | 加速度计零偏误差（m/s²） | `BA_ID = 12` |
| $\delta\mathbf{s}_g$ | 3 | 陀螺比例因子误差（无量纲） | `SG_ID = 15` |
| $\delta\mathbf{s}_a$ | 3 | 加速度计比例因子误差（无量纲） | `SA_ID = 18` |

---

## 4. IMU 误差模型

### 4.1 IMU 误差补偿（`imuCompensate`）→ [gi_engine.cpp L157](src/kf-gins/gi_engine.cpp#L157)

设测量值为 $\tilde{\boldsymbol{\omega}}$，真值为 $\boldsymbol{\omega}$，则：

$$\tilde{\boldsymbol{\theta}} = (\mathbf{I} + \text{diag}(\mathbf{s}_g)){\boldsymbol{\omega}}\Delta t + \mathbf{b}_g\Delta t + \text{noise}$$

补偿逻辑 → [L161–169](src/kf-gins/gi_engine.cpp#L161)：
```cpp
imu.dtheta -= imuerror_.gyrbias * imu.dt;          // L161 去零偏
imu.dvel   -= imuerror_.accbias * imu.dt;          // L162

// 去比例因子：除以 (1 + scale)
imu.dtheta = imu.dtheta.cwiseProduct((1 + s_g)^{-1}); // L169
imu.dvel   = imu.dvel.cwiseProduct((1 + s_a)^{-1});
```

### 4.2 IMU 误差动力学（一阶高斯-马尔科夫过程）

零偏和比例因子均建模为相关时间 $\tau_c$ 的一阶 GM 过程：

$$\dot{\mathbf{b}} = -\frac{1}{\tau_c}\mathbf{b} + \mathbf{w}_b$$

对应 F 矩阵中的块 → [gi_engine.cpp L275–278](src/kf-gins/gi_engine.cpp#L275)：

```cpp
F.block(BG_ID, BG_ID, 3, 3) = -1/tau_c * I3;  // L275
F.block(BA_ID, BA_ID, 3, 3) = -1/tau_c * I3;  // L276
// 同理：SG(L277), SA(L278)
```

对应连续系统噪声 $Q_c$：

$$Q_{b} = \frac{2\sigma_b^2}{\tau_c}$$

---

## 5. INS 机械编排算法

核心文件：`insmech.cpp` — `INSMech::insMech()`

机械编排的顺序**不可调换**：→ [insmech.cpp L28–35](src/kf-gins/insmech.cpp#L28)
```
速度更新 → 位置更新 → 姿态更新
```

### 5.1 速度更新（`velUpdate`）→ [insmech.cpp L37](src/kf-gins/insmech.cpp#L37)

采用双子样（two-sample）算法，处理旋转效应（Rotation Effect）和划桨效应（Sculling Effect）：

**b 系比力积分（含旋转+划桨补偿）：** → [L57–63](src/kf-gins/insmech.cpp#L57)

$$\delta\mathbf{v}_{fb} = \Delta\mathbf{v}_k + \frac{1}{2}\Delta\boldsymbol{\theta}_k \times \Delta\mathbf{v}_k + \frac{1}{12}(\Delta\boldsymbol{\theta}_{k-1}\times\Delta\mathbf{v}_k + \Delta\mathbf{v}_{k-1}\times\Delta\boldsymbol{\theta}_k)$$

**投影到 n 系（补偿哥氏力和重力）：** → [L69–110](src/kf-gins/insmech.cpp#L69)

$$\delta\mathbf{v}_{fn} = (\mathbf{I} - [\frac{1}{2}(\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n)\Delta t]_\times) \mathbf{C}_b^n \cdot \delta\mathbf{v}_{fb}$$

$$\delta\mathbf{v}_{gn} = (\mathbf{g} - (2\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n)\times\mathbf{v})\Delta t$$

$$\mathbf{v}_k = \mathbf{v}_{k-1} + \delta\mathbf{v}_{fn} + \delta\mathbf{v}_{gn}$$

其中使用**中间时刻**位置/速度重新计算地球参数，以提高精度（外推 + 迭代）。

### 5.2 位置更新（`posUpdate`）→ [insmech.cpp L113](src/kf-gins/insmech.cpp#L113)

利用四元数表示地球旋转，避免奇异性：

$$\tilde{q}_{ne,k} = q_{ee} \otimes q_{ne,k-1} \otimes q_{nn}$$

高程独立更新：→ [L145–146](src/kf-gins/insmech.cpp#L145)

$$h_k = h_{k-1} - \bar{v}_D \cdot \Delta t$$

### 5.3 姿态更新（`attUpdate`）→ [insmech.cpp L149](src/kf-gins/insmech.cpp#L149)

**b 系旋转（含二阶圆锥误差补偿）：** → [L183–184](src/kf-gins/insmech.cpp#L183)

$$\boldsymbol{\zeta}_b = \Delta\boldsymbol{\theta}_k + \frac{1}{12}\Delta\boldsymbol{\theta}_{k-1}\times\Delta\boldsymbol{\theta}_k$$

**n 系旋转（地球自转 + 位移引起的 n 系转动）：**

$$\boldsymbol{\zeta}_n = -(\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n)\Delta t$$

**姿态四元数更新：** → [L188](src/kf-gins/insmech.cpp#L188)

$$q_{bn,k} = q_{nn} \otimes q_{bn,k-1} \otimes q_{bb}$$

---

### 5.4 姿态运动学方程 $\dot{\mathbf{C}} = \mathbf{C}[\boldsymbol{\omega}]_\times$ 的来源与隐含条件

上面的更新式看起来是"凑"出来的（一个左乘 $q_{nn}$、一个右乘 $q_{bb}$、还带个圆锥补偿）。其实每一部分都能从姿态运动学方程严格推出来，而且每一部分都对应一个**隐含条件**。这一节把它讲透。

#### 方程的"形状"由正交性唯一决定

$\mathbf{C}\in SO(3)$ 满足 $\mathbf{C}\mathbf{C}^T=\mathbf{I}$，对时间求导：

$$\dot{\mathbf{C}}\mathbf{C}^T + \mathbf{C}\dot{\mathbf{C}}^T = 0 \;\Longrightarrow\; \dot{\mathbf{C}}\mathbf{C}^T = -(\dot{\mathbf{C}}\mathbf{C}^T)^T$$

即 $\dot{\mathbf{C}}\mathbf{C}^T$ **必然是反对称阵**。任何 $3\times3$ 反对称阵都可写成某个三维向量的叉乘矩阵，记作 $[\boldsymbol{\omega}^n]_\times$。同理 $\mathbf{C}^T\dot{\mathbf{C}}$ 也反对称，记作 $[\boldsymbol{\omega}^b]_\times$。于是有且只有两种写法：

$$\dot{\mathbf{C}} = [\boldsymbol{\omega}^n]_\times\mathbf{C} \quad(\text{左乘}) \qquad\qquad \dot{\mathbf{C}} = \mathbf{C}[\boldsymbol{\omega}^b]_\times \quad(\text{右乘})$$

两者等价，且 $\boldsymbol{\omega}^n = \mathbf{C}\boldsymbol{\omega}^b$ —— **与 $\boldsymbol{\phi} = \mathbf{C}\boldsymbol{\psi}$ 是同一个结构**（李代数元素在左右两侧的坐标由伴随变换联系，见 [为什么必须是"左乘"](#为什么必须是左乘)）。所以"右乘 ⟺ $\boldsymbol{\omega}$ 写在 b 系"不是人为约定，是数学结果。

物理推导也给出同一结果：取固连于 b 系的常向量 $\mathbf{r}^b$，则 $\mathbf{r}^n = \mathbf{C}\mathbf{r}^b$，$\dot{\mathbf{r}}^n = \dot{\mathbf{C}}\mathbf{r}^b$；而刚体运动学给出 $\dot{\mathbf{r}}^n = \boldsymbol{\omega}^n\times\mathbf{r}^n = [\boldsymbol{\omega}^n]_\times\mathbf{C}\mathbf{r}^b$。对任意 $\mathbf{r}^b$ 成立即得左式。

#### 隐含条件 (a)：参考系必须不转 —— 惯导里不满足

$\boldsymbol{\omega}$ 必须是 **$\mathbf{C}$ 所连接的那两个系之间的相对角速度**。对 $\mathbf{C}_b^n$ 而言是 $\boldsymbol{\omega}_{nb}^b$，**但陀螺测的是 $\boldsymbol{\omega}_{ib}^b$**（载体相对惯性系）。n 系随地球自转、随载体移动而转动，因此

$$\boldsymbol{\omega}_{nb}^b = \boldsymbol{\omega}_{ib}^b - \boldsymbol{\omega}_{in}^b = \boldsymbol{\omega}_{ib}^b - \mathbf{C}_n^b\boldsymbol{\omega}_{in}^n$$

代回右乘形式，并用 $\mathbf{C}[\mathbf{C}^T\mathbf{a}]_\times = [\mathbf{a}]_\times\mathbf{C}$：

$$\boxed{\dot{\mathbf{C}}_b^n = \mathbf{C}_b^n[\boldsymbol{\omega}_{ib}^b]_\times - [\boldsymbol{\omega}_{in}^n]_\times\mathbf{C}_b^n}$$

其中 $\boldsymbol{\omega}_{in}^n = \boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n$。这就是更新式里 $q_{nn}$（左）与 $q_{bb}$（右）的来源：

```cpp
pvacur.att.qbn = (qnn * pvapre.att.qbn * qbb).normalized();
//                 ↑左: n系转动(地球自转+牵连)   ↑右: b系转动(陀螺测量)
```

> **要点**：$\dot{\mathbf{C}}=\mathbf{C}[\boldsymbol{\omega}]_\times$ 的简洁形式**只在参考系不转时成立**。惯导必须补左项。这两项误差来源完全不同（右项来自陀螺零偏，左项来自位置速度误差），这正是 phi 角误差模型选左乘的根本原因。

#### 隐含条件 (b)：解不是 $\exp(\int\boldsymbol{\omega}\,dt)$ —— 圆锥误差的来源

这是最容易被忽略的一条。$\dot{\mathbf{C}}=\mathbf{C}[\boldsymbol{\omega}]_\times$ 是**矩阵**微分方程，只有当不同时刻的 $[\boldsymbol{\omega}(t_1)]_\times$ 与 $[\boldsymbol{\omega}(t_2)]_\times$ **对易**（即转轴方向始终不变）时，才有

$$\mathbf{C}(t)=\mathbf{C}(0)\exp\Big(\Big[\int_0^t\boldsymbol{\omega}\,d\tau\Big]_\times\Big)$$

一般情况必须用 Magnus 展开。等效旋转矢量 $\boldsymbol{\Phi}$ 满足 **Bortz 方程**：

$$\dot{\boldsymbol{\Phi}} = \boldsymbol{\omega} + \frac12\boldsymbol{\Phi}\times\boldsymbol{\omega} + \frac1{12}\boldsymbol{\Phi}\times(\boldsymbol{\Phi}\times\boldsymbol{\omega}) + \cdots$$

其中二阶项积分后就是**圆锥误差补偿项**，对应 [insmech.cpp L183](src/kf-gins/insmech.cpp#L183)：

$$\boldsymbol{\zeta}_b = \Delta\boldsymbol{\theta}_k + \frac{1}{12}\Delta\boldsymbol{\theta}_{k-1}\times\Delta\boldsymbol{\theta}_k$$

速度更新中对应的是划桨（sculling）补偿，见 [insmech.cpp L57–59](src/kf-gins/insmech.cpp#L57-L59)。

> **注意**：代码注释明确写了"基于**相同采样间隔**推导"，$1/12$ 这个系数假设前后两个采样周期等长。若 IMU 有丢包导致 $\Delta t$ 不均匀（例如本项目实测的 Apollo 数据有约 5% 丢包，$\Delta t$ 在 0.01 与 0.02 之间跳变），该补偿系数是失配的。圆锥误差本身是二阶小量，一般影响不大，但姿态精度上不去时这是个可查的点。

#### 隐含条件 (c)：必须用角增量而非角速度

同样源于上一条：真正需要的是 $\int\boldsymbol{\omega}\,dt$ 在**整个区间**上的信息，用"区间末角速度 $\times\Delta t$"会丢掉区间内的转动细节。这正是 KF-GINS 的 IMU 文件格式要求填**角增量/速度增量**而非角速度/比力的原因。

若原始数据只有角速度（如 Apollo 的 `/apollo/sensor/gnss/imu`），只能用梯形积分近似：

$$\Delta\boldsymbol{\theta}_k \approx \frac{\boldsymbol{\omega}_k+\boldsymbol{\omega}_{k-1}}{2}\Delta t$$

#### 隐含条件 (d)：数值上 $\mathbf{C}$ 不会自动留在 $SO(3)$

连续时间下正交性是严格保持的（这正是方程的来源），但**任何离散积分都会破坏它**。所以代码全程用四元数并每步 `.normalized()`（[insmech.cpp L188](src/kf-gins/insmech.cpp#L188)、[gi_engine.cpp L417](src/kf-gins/gi_engine.cpp#L417)）。若直接对旋转矩阵做欧拉积分，必须定期正交化。

#### 隐含条件 (e)：其余前提

- **刚体假设**：b 系固连于载体，忽略杆臂形变、振动导致的敏感器间相对转动；
- **纯旋转**：$\mathbf{C}$ 只编码姿态，两系原点的平移由位置/速度方程单独处理；
- **$\mathbf{C}(t)$ 可微**，即 $\boldsymbol{\omega}$ 作为瞬时角速度良定义。

---

## 6. EKF 误差状态方程

### 6.1 连续误差状态方程

$$\dot{\mathbf{x}} = \mathbf{F}\mathbf{x} + \mathbf{G}\mathbf{w}$$

**F 矩阵各子块（phi 角误差模型）：**

| 块 | 含义 |
|----|------|
| $F_{PP}$ | 位置自身的动力学（含 $R_M, R_N$） |
| $F_{PV} = I$ | 速度对位置的影响 |
| $F_{VP}$ | 位置变化对速度误差的耦合（包含哥氏力、重力梯度） |
| $F_{VV}$ | 速度误差的动力学（哥氏力、离心力） |
| $F_{V,\phi} = [\mathbf{C}_b^n \mathbf{f}]_\times$ | 姿态误差对速度的影响（$\mathbf{f}$ 为比力） |
| $F_{V,ba} = \mathbf{C}_b^n$ | 加速度计零偏对速度的影响 |
| $F_{V,sa} = \mathbf{C}_b^n \cdot \text{diag}(\mathbf{f})$ | 加速度计比例因子对速度的影响 |
| $F_{\phi\phi} = -[\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n]_\times$ | 姿态误差动力学 |
| $F_{\phi,bg} = -\mathbf{C}_b^n$ | 陀螺零偏对姿态误差的影响 |
| $F_{\phi,sg} = -\mathbf{C}_b^n\cdot\text{diag}(\boldsymbol{\omega})$ | 陀螺比例因子对姿态误差的影响 |

**G 矩阵（噪声驱动）：**

$$G_{v, \text{VRW}} = \mathbf{C}_b^n, \quad G_{\phi, \text{ARW}} = \mathbf{C}_b^n$$

### 6.2 离散化

一阶近似状态转移矩阵：

$$\boldsymbol{\Phi} \approx \mathbf{I} + \mathbf{F}\Delta t$$

离散系统噪声（对称化处理）：

$$\mathbf{Q}_d = \mathbf{G}\mathbf{Q}_c\mathbf{G}^T\Delta t$$
$$\mathbf{Q}_d = \frac{\boldsymbol{\Phi}\mathbf{Q}_d\boldsymbol{\Phi}^T + \mathbf{Q}_d}{2}$$

### 6.3 EKF 预测

$$\hat{\mathbf{x}}^- = \boldsymbol{\Phi}\hat{\mathbf{x}}$$
$$\mathbf{P}^- = \boldsymbol{\Phi}\mathbf{P}\boldsymbol{\Phi}^T + \mathbf{Q}_d$$

---

## 7. GNSS 观测更新

### 7.1 杆臂补偿

GNSS 天线相位中心位置（考虑安装杆臂 $\mathbf{l}^b$）：

$$\mathbf{r}_{ant} = \mathbf{r}_{IMU} + \mathbf{D}_R^{-1}\mathbf{C}_b^n\mathbf{l}^b$$

其中 $\mathbf{D}_R$ 是位置的地理转换矩阵（将角度差转为米制）：

$$\mathbf{D}_R = \text{diag}\left(\frac{1}{R_M+h},\ \frac{1}{(R_N+h)\cos\varphi},\ -1\right)$$

### 7.2 量测方程

量测新息（单位：米）：

$$\delta\mathbf{z} = \mathbf{D}_R(\mathbf{r}_{ant} - \mathbf{r}_{GNSS})$$

量测矩阵 $H$（$3\times21$）：

$$H = \begin{bmatrix} \mathbf{I}_3 & \mathbf{0} & [\mathbf{C}_b^n\mathbf{l}^b]_\times & \mathbf{0} & \cdots \end{bmatrix}$$

杆臂引入了姿态误差与位置量测的耦合项 $[\mathbf{C}_b^n\mathbf{l}^b]_\times$。

### 7.3 EKF 更新（Joseph 形式）

$$\mathbf{K} = \mathbf{P}^- \mathbf{H}^T(\mathbf{H}\mathbf{P}^-\mathbf{H}^T + \mathbf{R})^{-1}$$

$$\hat{\mathbf{x}} = \hat{\mathbf{x}}^- + \mathbf{K}(\delta\mathbf{z} - \mathbf{H}\hat{\mathbf{x}}^-)$$

$$\mathbf{P} = (\mathbf{I} - \mathbf{K}\mathbf{H})\mathbf{P}^-(\mathbf{I} - \mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}\mathbf{K}^T$$

> 使用 Joseph 形式而非标准形式，保证数值稳定性和协方差矩阵对称正定性。

---

## 8. 时间同步与内插策略

由于 IMU（高频，~100Hz）与 GNSS（低频，~1Hz）时间戳不一定对齐，需要判断何时以及在哪个历元进行更新（`isToUpdate`）。

| 返回值 | 含义 | 处理策略 |
|--------|------|---------|
| `0` | GNSS 时刻不在当前 IMU 区间 | 仅做 INS 传播 |
| `1` | GNSS 时刻靠近**上一个** IMU 时刻 | 先 GNSS 更新+状态反馈，再 INS 传播 |
| `2` | GNSS 时刻靠近**当前** IMU 时刻 | 先 INS 传播，再 GNSS 更新+状态反馈 |
| `3` | GNSS 时刻在两个 IMU 时刻之间 | IMU 内插 → 前段传播 → GNSS 更新 → 后段传播 |

**IMU 增量内插**（线性插值）：

$$\Delta\boldsymbol{\theta}_{mid} = \lambda \cdot \Delta\boldsymbol{\theta}_k, \quad \lambda = \frac{t_{GNSS} - t_{k-1}}{t_k - t_{k-1}}$$

---

## 9. 状态反馈（闭环校正）

每次 GNSS 更新完成后，将误差状态 $\hat{\mathbf{x}}$ 反馈到导航状态并清零。

| 误差量 | 反馈方式 | 代码跳转 |
|--------|----------|----------|
| 位置误差 $\delta\mathbf{r}$ | $\mathbf{r} \leftarrow \mathbf{r} - \mathbf{D}_R^{-1}\delta\mathbf{r}$ | [L406](src/kf-gins/gi_engine.cpp#L406) |
| 速度误差 $\delta\mathbf{v}$ | $\mathbf{v} \leftarrow \mathbf{v} - \delta\mathbf{v}$ | [L411](src/kf-gins/gi_engine.cpp#L411) |
| 姿态误差 $\boldsymbol{\phi}$ | $q_{bn} \leftarrow q(\boldsymbol{\phi}) \otimes q_{bn}$（左乘旋转四元数） | [L417](src/kf-gins/gi_engine.cpp#L417) |
| 陀螺零偏 $\delta\mathbf{b}_g$ | $\mathbf{b}_g \leftarrow \mathbf{b}_g + \delta\mathbf{b}_g$ | [L424](src/kf-gins/gi_engine.cpp#L424) |
| 加速度计零偏 $\delta\mathbf{b}_a$ | $\mathbf{b}_a \leftarrow \mathbf{b}_a + \delta\mathbf{b}_a$ | [L426](src/kf-gins/gi_engine.cpp#L426) |
| 比例因子误差 | 同上 | [L431](src/kf-gins/gi_engine.cpp#L431), [L433](src/kf-gins/gi_engine.cpp#L433) |

---

## 10. 主处理流程

```
main()
│
├─ 读取配置文件（YAML）
├─ 初始化 GIEngine（初始状态 + 协方差）
├─ 打开 IMU / GNSS 文件，数据对齐到 starttime
│
└─ while (未到 endtime)
       │
       ├─ 如果 GNSS 时间 < 当前 IMU 时间，加载下一帧 GNSS
       ├─ 加载下一帧 IMU（addImuData，不补偿，补偿在传播时做）
       │
       └─ giengine.newImuProcess()
              │
              ├─ 判断是否需要 GNSS 更新（isToUpdate）
              ├─ 分支执行（见第 8 节）：
              │    insPropagation()  ← 机械编排 + EKF Predict
              │    gnssUpdate()      ← EKF Update
              │    stateFeedback()   ← 误差反馈
              │
              ├─ checkCov()（协方差对角线正定性检查）
              └─ 更新 pvapre_, imupre_
```

### 输出文件

| 文件 | 列数 | 内容 |
|------|------|------|
| `KF_GINS_Navresult.nav` | 11 | GPS周 + 时间 + 经纬高 + 速度(NED) + 欧拉角 |
| `KF_GINS_IMU_ERR.txt` | 13 | 时间 + 陀螺零偏 + 加速度计零偏 + 比例因子 |
| `KF_GINS_STD.txt` | 22 | 时间 + PVA 标准差 + IMU 误差标准差 |

---

## 11. 关键数学知识点

### 11.1 旋转表示

| 表示 | 优点 | 用途 |
|------|------|------|
| 方向余弦矩阵（DCM）$\mathbf{C}_b^n$ | 直观，可直接旋转向量 | 速度/加速度投影 |
| 四元数 $q_{bn}$ | 无奇异，计算高效 | 姿态积分更新 |
| 欧拉角（ZYX，Roll-Pitch-Yaw） | 直观 | 输出/初始化 |
| 旋转向量 | 小角度近似线性 | 误差状态表示（phi 角） |

关键转换函数均在 `rotation.h` 中实现。

### 11.2 反对称矩阵（叉乘矩阵）

$$[\mathbf{a}]_\times = \begin{bmatrix} 0 & -a_3 & a_2 \\ a_3 & 0 & -a_1 \\ -a_2 & a_1 & 0 \end{bmatrix}$$

大量用于角速度叉乘计算、phi 角误差模型的线性化。

### 11.3 phi 角误差模型

#### 为什么需要误差模型

机械编排（`INSMech::insMech`）是**非线性**的：位置、速度、姿态通过三角函数和旋转矩阵耦合。标准做法是**间接滤波**——让机械编排全速跑，滤波器不估状态本身，只估**状态的误差**；误差是小量，动力学可线性化。KF-GINS 的 21 维状态全是误差量，见 [gi_engine.h L350](src/kf-gins/gi_engine.h#L350)：

$$\delta\mathbf{x}=[\;\delta\mathbf{r},\;\delta\mathbf{v},\;\boldsymbol{\phi},\;\delta\mathbf{b}_g,\;\delta\mathbf{b}_a,\;\delta\mathbf{s}_g,\;\delta\mathbf{s}_a\;]^T$$

`dx_` 全程只装误差，`stateFeedback()` 反馈后立刻清零（[L758](src/kf-gins/gi_engine.cpp#L758)）——这是**闭环**（反馈式）ESKF。

#### phi 角的定义

姿态误差不能像位置速度那样直接相减（旋转矩阵不在向量空间里），必须定义成一个**小旋转**。KF-GINS 采用：

$$\boxed{\;\hat{\mathbf{C}}_b^n = (\mathbf{I} - [\boldsymbol{\phi}\times])\,\mathbf{C}_b^n\;}$$

`^` 表示估计值。即 $\boldsymbol{\phi}$ 是**从真实 n 系转到计算 n 系的小旋转向量，表达在 n 系里**。

这个符号约定可以从 `gnssUpdate` 的量测矩阵反推验证。代码（[L399–413](src/kf-gins/gi_engine.cpp#L399)）：

```cpp
antenna_pos = pvacur_.pos + Dr_inv * pvacur_.att.cbn * options_.antlever;
dz = Dr * (antenna_pos - gnssdata.blh);
H_gnsspos.block(0, PHI_ID, 3, 3) = Rotation::skewSymmetric(pvacur_.att.cbn * options_.antlever);
```

把 $\hat{\mathbf{C}} = (\mathbf{I}-[\boldsymbol{\phi}\times])\mathbf{C}$ 代入天线位置：

$$\hat{\mathbf{r}}_{ant} = \hat{\mathbf{r}} + \mathbf{D}_R^{-1}(\mathbf{I}-[\boldsymbol{\phi}\times])\mathbf{C}\mathbf{l} = \hat{\mathbf{r}} + \mathbf{D}_R^{-1}\mathbf{C}\mathbf{l} + \mathbf{D}_R^{-1}[(\mathbf{C}\mathbf{l})\times]\boldsymbol{\phi}$$

于是 $\delta\mathbf{z} = \delta\mathbf{r} + [(\mathbf{C}\mathbf{l})\times]\boldsymbol{\phi}$，正是代码里的 `H(PHI) = skew(cbn·antlever)`。✓

反馈也自洽（[L737–738](src/kf-gins/gi_engine.cpp#L737)）：`qpn` 由 $+\boldsymbol{\phi}$ 生成后**左乘**，$\mathbf{C}_{new} = (\mathbf{I}+[\boldsymbol{\phi}\times])\hat{\mathbf{C}} = \mathbf{C}_{true}$。

#### phi 角 vs psi 角：区别在哪

最容易混的一点。根源是**导航坐标系本身依赖位置**（当地水平面、北向由经纬度定义）——位置估计错了，算出来的"n 系"就已经和真 n 系差了一个小转角 $\delta\boldsymbol{\theta}$。于是有两种拆法：

| 模型 | 定义 | 含义 |
|------|------|------|
| **psi 角** | $\hat{\mathbf{C}}_b^{n'} = (\mathbf{I}-[\boldsymbol{\psi}\times])\mathbf{C}_b^{n'}$ | 相对**计算 n 系**的姿态误差，**不含**位置误差引起的部分 |
| **phi 角** | $\hat{\mathbf{C}}_b^{n} = (\mathbf{I}-[\boldsymbol{\phi}\times])\mathbf{C}_b^{n}$ | 相对**真 n 系**的姿态误差，**含**位置误差引起的部分 |

两者相差 $\boldsymbol{\phi} = \boldsymbol{\psi} + \delta\boldsymbol{\theta}$，其中

$$\delta\boldsymbol{\theta} = \left[\;\frac{\delta r_E}{R_N+h},\;\; -\frac{\delta r_N}{R_M+h},\;\; -\frac{\delta r_E \tan L}{R_N+h}\;\right]^T$$

- **phi 模型的代价**：位置/速度误差会耦合进姿态误差方程，所以 F 矩阵里 `F(PHI, P)`、`F(PHI, V)` 非零——见 [L333](src/kf-gins/gi_engine.cpp#L333) 和 [L338](src/kf-gins/gi_engine.cpp#L338)。psi 模型这两块是零、更稀疏。
- **phi 模型的好处**：$\boldsymbol{\phi}$ 就是"姿态相对真实世界错了多少"，物理意义直接，观测方程好写（杆臂项、ZIHR 等）。psi 模型的观测方程要额外补 $\delta\boldsymbol{\theta}$ 项。工程上 phi 更常用。

#### 误差动力学（对应 F 矩阵的 PHI 行）

$$\dot{\boldsymbol{\phi}} = -[(\boldsymbol{\omega}_{ie}^n+\boldsymbol{\omega}_{en}^n)\times]\boldsymbol{\phi} \;-\; \mathbf{C}_b^n\delta\mathbf{b}_g \;-\; \mathbf{C}_b^n\text{diag}(\boldsymbol{\omega})\delta\mathbf{s}_g \;+\; \mathbf{F}_{\phi r}\delta\mathbf{r} + \mathbf{F}_{\phi v}\delta\mathbf{v} \;+\; \mathbf{C}_b^n\mathbf{w}_{ARW}$$

逐项对应代码 [L333–341](src/kf-gins/gi_engine.cpp#L333)：

| 项 | 代码 | 物理含义 |
|----|------|----------|
| $-[\boldsymbol{\omega}_{in}^n\times]\boldsymbol{\phi}$ | [L339](src/kf-gins/gi_engine.cpp#L339) `-skewSymmetric(wie_n + wen_n)` | 姿态误差被旋转的导航系"带着转"。不产生误差，只在三轴间重新分配 |
| $-\mathbf{C}_b^n\delta\mathbf{b}_g$ | [L340](src/kf-gins/gi_engine.cpp#L340) `-pvapre_.att.cbn` | **姿态误差的主要来源**。零偏在体系里，要用 $\mathbf{C}_b^n$ 转到 n 系 |
| $-\mathbf{C}_b^n\text{diag}(\boldsymbol{\omega})\delta\mathbf{s}_g$ | [L341](src/kf-gins/gi_engine.cpp#L341) | 比例因子误差，**只在转动时起作用**（$\boldsymbol{\omega}=0$ 时该项为零） |
| $\mathbf{F}_{\phi r}$、$\mathbf{F}_{\phi v}$ | [L333](src/kf-gins/gi_engine.cpp#L333)、[L338](src/kf-gins/gi_engine.cpp#L338) | 上面说的 $\delta\boldsymbol{\theta}$ 耦合，phi 模型特有 |
| $\mathbf{C}_b^n\mathbf{w}_{ARW}$ | 不进 F，进 G：[L353](src/kf-gins/gi_engine.cpp#L353) | 陀螺白噪声驱动 |

第二项的实际后果：长时间无 GNSS 时，未估出的陀螺零偏直接线性积成航向漂移。第三项的实际后果：**静止时比例因子完全不可观**（$\boldsymbol{\omega}\approx0$），必须冻结其系统噪声，否则会随机游走并污染姿态。

#### 符号陷阱：PVA 误差与 IMU 误差的约定相反

这一点在这个代码库里**必须记住**，写新观测方程时踩了会直接发散：

| 状态 | 约定 | `stateFeedback` 的写法 |
|------|------|------------------------|
| $\delta\mathbf{r}$, $\delta\mathbf{v}$, $\boldsymbol{\phi}$ | 估计 − 真值 | [L727](src/kf-gins/gi_engine.cpp#L727) `pos -=`、[L732](src/kf-gins/gi_engine.cpp#L732) `vel -=`、[L738](src/kf-gins/gi_engine.cpp#L738) 左乘 $+\boldsymbol{\phi}$ |
| $\delta\mathbf{b}_g$, $\delta\mathbf{b}_a$, $\delta\mathbf{s}_g$, $\delta\mathbf{s}_a$ | **真值 − 估计** | [L745](src/kf-gins/gi_engine.cpp#L745)、[L747](src/kf-gins/gi_engine.cpp#L747)、[L752](src/kf-gins/gi_engine.cpp#L752)、[L754](src/kf-gins/gi_engine.cpp#L754) 全是 `+=` |

从 F 矩阵可以反推：若 $\delta\mathbf{b}_a$ 也是"估计−真值"，则 `F(V,BA)` 应为 $-\mathbf{C}_b^n$；而代码写的是 `+cbn`（[L322](src/kf-gins/gi_engine.cpp#L322)），故 IMU 误差状态是"真值−估计"。同理 `F(PHI,BG) = -cbn` 也只在这个约定下自洽。

**实际后果**：新增观测的 $\mathbf{H}$ 矩阵，PVA 那几块和 IMU 那几块的符号规则不同。例如 ZARU（零角速率更新）：

$$\delta\mathbf{z} = \hat{\boldsymbol{\omega}} - \hat{\mathbf{C}}_n^b\boldsymbol{\omega}_{ie}^n \approx \underbrace{\hat{\mathbf{C}}^T[\boldsymbol{\omega}_{ie}^n\times]\boldsymbol{\phi}}_{\text{可忽略}} + \delta\mathbf{b}_g + \text{diag}(\boldsymbol{\omega})\delta\mathbf{s}_g$$

故 $\mathbf{H}(\text{BG}) = +\mathbf{I}$。若按统一约定误写成 $-\mathbf{I}$，滤波会把零偏往反方向推，几个历元内姿态即发散。

#### phi 角在观测方程里的三种形式

| 观测 | $\partial\delta\mathbf{z}/\partial\boldsymbol{\phi}$ | 说明 |
|------|------|------|
| GNSS 位置 + 杆臂 | $[(\mathbf{C}_b^n\mathbf{l}^b)\times]$ | 杆臂给了 $\boldsymbol{\phi}$ 一个观测通道；杆臂为零时姿态不可观 |
| NHC 非完整性约束 | $-\mathbf{C}_n^b[\mathbf{v}^n\times]$ 取横向行 | 航向错了速度就不指向车头——这是它能约束航向的根本原因 |
| ZIHR 零积分航向 | $[-\tan\theta\cos\psi,\; -\tan\theta\sin\psi,\; -1]$ | 由 $\psi=\arctan2(C_{10},C_{00})$ 与 phi 定义推得；小俯仰时退化为 $\delta\psi \approx -\phi_D$ |

#### 线性化的适用边界

一阶近似要求 $\boldsymbol{\phi}$ 是小量（几度以内）。前提被打破时模型会真的失效：若 IMU 轴系配错导致航向误差达上百度，$\boldsymbol{\phi}$ 早已不是小量，滤波器会把模型失配全塞进零偏和比例因子状态（实测出现过陀螺零偏 ±700 deg/h、加计标度 16000 ppm 的荒谬估值）。

**因此看结果的顺序应当是：先确认姿态误差在小量范围内，再谈滤波调参**——否则调的是一个已经失效的模型。

### 11.4 圆锥误差与划桨误差

- **圆锥误差（Coning Error）**：角速度旋转时，每步积分累积的非对易误差。根源是 $\dot{\mathbf{C}}=\mathbf{C}[\boldsymbol{\omega}]_\times$ 的解一般不等于 $\exp(\int\boldsymbol{\omega}dt)$（详见 [5.4 隐含条件 (b)](#隐含条件-b解不是-expint-boldsymbolomegadt--圆锥误差的来源)）。通过双子样补偿项 $\frac{1}{12}\Delta\boldsymbol{\theta}_{k-1}\times\Delta\boldsymbol{\theta}_k$ 消除。
- **划桨误差（Sculling Effect）**：比力在旋转坐标系下的积分误差。通过 $\frac{1}{12}(\Delta\boldsymbol{\theta}_{k-1}\times\Delta\mathbf{v}_k + \Delta\mathbf{v}_{k-1}\times\Delta\boldsymbol{\theta}_k)$ 补偿。
- 两者的补偿系数均**基于等采样间隔推导**，IMU 丢包导致 $\Delta t$ 不均匀时会失配。

### 11.5 噪声参数

| 参数 | 英文 | 单位 | 含义 |
|------|------|------|------|
| ARW | Angle Random Walk | deg/√h | 陀螺随机游走（白噪声积分） |
| VRW | Velocity Random Walk | m/s/√h | 加速度计随机游走 |
| Bias Instability | — | deg/h, mGal | 零偏稳定性（GM 过程标准差） |
| Correlation Time | $\tau_c$ | s（配置单位：h） | GM 过程相关时间 |

---

## 12. 配置参数说明

关键配置项（`kf-gins.yaml`）：

```yaml
# 文件路径
imupath: ...
gnsspath: ...
outputpath: ...

# 处理区间（GPS 周内秒）
starttime: ...
endtime: ...
imudatalen: 6      # IMU 每行列数（time + dt + dtheta(3) + dvel(3) 或含odometer）
imudatarate: 200   # IMU 频率（Hz）

# 初始状态
initpos: [lat_deg, lon_deg, alt_m]
initvel: [vN, vE, vD]         # m/s
initatt: [roll, pitch, yaw]   # deg

# IMU 初始误差（将被转为标准单位）
initgyrbias: [bx, by, bz]     # deg/h
initaccbias: [bx, by, bz]     # mGal
initgyrscale: [sx, sy, sz]    # ppm
initaccscale: [sx, sy, sz]    # ppm

# IMU 噪声参数
imunoise:
  arw: [...]      # deg/√h
  vrw: [...]      # m/s/√h
  gbstd: [...]    # deg/h  (零偏稳定性)
  abstd: [...]    # mGal
  gsstd: [...]    # ppm
  asstd: [...]    # ppm
  corrtime: ...   # h（相关时间）

# GNSS 天线杆臂（IMU 体坐标系下，m）
antlever: [lx, ly, lz]
```

---

## 附：单位转换速查

| 从 | 到 | 换算 |
|----|----|------|
| deg/h | rad/s | $\times \frac{\pi}{180 \times 3600}$ |
| mGal | m/s² | $\times 10^{-5}$ |
| ppm | 无量纲 | $\times 10^{-6}$ |
| deg/√h (ARW) | rad/s^{1/2} | $\times \frac{\pi}{180 \times 60}$ |
| m/s/√h (VRW) | m/s^{3/2} | $\div 60$ |
