# 卡尔曼滤波参数辨识学习指南

> 从“预测与观测的高斯融合”开始，逐步推导到路面附着系数估计与整车质量估计，并用一份可运行 Python Demo 再讲一遍。

最后核验日期：2026-07-17

## 0. 项目内容与最快运行方式

本目录包含：

- `docs/kalman_parameter_identification_study.md`：本文档。
- `demo/friction_estimation_kf_demo.py`：独立的路面附着系数教学 Demo，状态为 $[v,\mu]^T$，不估计质量。
- `demo/vehicle_mass_estimation_kf_demo.py`：独立的整车质量教学 Demo，状态为逆质量 $1/m$，不估计附着系数。
- `requirements.txt`：依赖清单。
- `demo/outputs/friction_estimation.png` 与 `.gif`：路面附着估计可视化。
- `demo/outputs/mass_estimation.png` 与 `.gif`：整车质量估计可视化。
- `demo/outputs/friction_summary.json`：附着 Demo 的独立数值结果。
- `demo/outputs/mass_summary.json`：质量 Demo 的独立数值结果。

运行：

```powershell
cd "D:\桌面\lattice规划学习"
python -m pip install -r requirements.txt
python demo/friction_estimation_kf_demo.py
python demo/vehicle_mass_estimation_kf_demo.py
```

两个脚本可分别运行，互不导入、互不共享状态、协方差或测量更新。它们只是在教学上使用同一套卡尔曼递推思想，不是联合估计器。

当前固定随机种子的回归结果为：

| 指标 | 结果 |
|---|---:|
| 路面附着系数稳态区间 RMSE | 0.01254 |
| 湿滑路面真实值 | 0.3500 |
| 最终附着系数估计 | 0.35215 |
| 最终附着系数 95% 置信区间 | [0.31638, 0.38792] |
| 整车真实质量 | 1820 kg |
| 10 s 后质量 RMSE | 2.07 kg |
| 最终质量估计 | 1822.99 kg |
| 最终质量近似 95% 置信区间 | [1808.01, 1837.97] kg |

这些是“模型与生成数据相匹配”的教学仿真结果，不代表实车能够自然达到同样精度。实车误差通常首先受驱动力、坡度、滚阻、轮胎工况和时间同步误差限制，而不是受卡尔曼公式限制。

---

## 1. 抖音视频给出的直觉主线

我最初从[物理通识局：GPS 和阿波罗登月背后的功臣——带你看懂卡尔曼滤波](https://www.douyin.com/video/7663064841283751210)进入这个主题。短链对应作品 ID `7663064841283751210`，页面标注视频时长约 217 s。

视频用“大海上追踪轮船”解释了四个关键点：

1. 模型预测和传感器观测都不完美；
2. 不确定性可以用钟形曲线，即高斯分布描述；
3. 两个高斯信息融合后，均值落在二者之间，方差通常变小；
4. “预测—更新”循环持续进行，卡尔曼增益相当于动态调节信任比例。

我在这份学习笔记中保持这条直觉主线，但将“钟形曲线相乘”“信任比例”和“预测—更新”全部写成可验证的公式，然后把待辨识参数也放进状态向量。

---

## 2. GitHub 开源项目调查与采用策略

### 2.1 筛选结果

| 项目 | 内容 | 适合学习什么 | 我如何使用 |
|---|---|---|---|
| [nikhilkatti99-eng/Tire-Road-Friction-Coefficient-Estimation-using-Kalman-Filter](https://github.com/nikhilkatti99-eng/Tire-Road-Friction-Coefficient-Estimation-using-Kalman-Filter) | MATLAB；分别用车速和加速度估计路面附着系数 | 最接近本任务的路面附着入门案例 | 复现其 $\dot v=-\mu g$ 与 $a=-\mu g$ 思路，重新离散化并用 Python 联合融合车速与加速度 |
| [swedishembedded/control](https://github.com/swedishembedded/control) | C/GNU Octave 控制工具箱，含 RLS、KF、SR-UKF 参数估计 | 非线性参数估计、嵌入式实现、平方根数值方法 | 用来确认“参数是随机游走状态”和 SR-UKF 的通用开源路线；本文先用更透明的线性 KF 完成车辆 Demo |
| [rlabbe/Kalman-and-Bayesian-Filters-in-Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python) | 开源 Jupyter 教材 | 从贝叶斯滤波到 KF/EKF/UKF 的系统学习 | 推荐作为进阶教材；本文采用同样的“概率—代码—图像”教学顺序 |
| [rlabbe/filterpy](https://github.com/rlabbe/filterpy) | Python KF/EKF/UKF 库 | 工程 API 与成熟实现 | Demo 为了让矩阵公式逐行可见，没有调用黑盒库 |
| [jasleon/Vehicle-State-Estimation](https://github.com/jasleon/Vehicle-State-Estimation) | IMU/GNSS/LiDAR 车辆误差状态 EKF | 车辆状态估计、雅可比和协方差传播 | 可作为学完本文后的车辆状态估计延伸，但它不以质量或附着参数辨识为主 |

在公开项目调研中，我找到了可读的路面附着系数 MATLAB 项目，也找到了通用 SR-UKF 参数估计项目；没有找到一个同时满足“整车质量专用、代码完整、依赖清楚、无需私有数据即可复现”的高质量 GitHub 教程。因此：

- 路面附着案例优先复现公开项目的动力学思路；
- 整车质量案例依据纵向动力学独立推导并实现；
- 两个案例各自独立实现“参数状态化—预测—创新—增益—更新”，不把 $m$ 与 $\mu$ 放进同一个滤波器。

### 2.2 对路面附着开源案例的审查

该项目的核心模型是：

$$
\frac{dv}{dt}=-\mu g,
\qquad
a=-\mu g.
$$

它非常适合作为第一课，但原代码有几处不能原样带入工程：

1. 加速度脚本用 `0.5*rand(...)` 生成噪声，均值为 $0.25$，不是零均值白噪声；这会制造系统性偏差。本文改为 `normal(0, sigma)`。
2. 车速脚本声明了 `x0_est`，但 `lsim` 调用没有把它作为初始状态传入，声明值不会按注释那样生效。
3. 将负车速硬截断为零后，系统已不再满足全程线性模型 $\dot v=-\mu g$；停车后的数据必须门控掉或切换模型。
4. $a=-\mu g$ 只在轮胎纵向力接近附着极限时成立。普通轻制动时只能得到“当前利用附着系数”，不能宣称得到极限路面附着系数。
5. 仓库页面未给出明确许可证。本文不复制其代码，只引用公开模型思路并独立实现。

这也是复现开源项目时最重要的一课：先复现“可验证的数学假设”，再判断代码细节是否真的实现了该假设。

---

## 3. 从一个标量开始：两个高斯为什么能够融合

### 3.1 先验与测量

设待估计标量为 $x$。模型先验为：

$$
x\sim\mathcal N(\mu^-,P^-).
$$

符号 $-$ 表示“拿到当前测量之前”。其概率密度为：

$$
p(x)=\frac{1}{\sqrt{2\pi P^-}}
\exp\left[-\frac{(x-\mu^-)^2}{2P^-}\right].
$$

传感器给出测量 $z$：

$$
z=x+v,
\qquad
v\sim\mathcal N(0,R).
$$

因此给定 $x$ 时，测到 $z$ 的似然为：

$$
p(z\mid x)=\frac{1}{\sqrt{2\pi R}}
\exp\left[-\frac{(z-x)^2}{2R}\right].
$$

### 3.2 用贝叶斯公式相乘

贝叶斯公式是：

$$
p(x\mid z)=\frac{p(z\mid x)p(x)}{p(z)}.
$$

$p(z)$ 与 $x$ 无关，只负责最后归一化。因此：

$$
p(x\mid z)\propto p(z\mid x)p(x).
$$

代入两个高斯指数：

$$
p(x\mid z)\propto
\exp\left[
-\frac12\left(
\frac{(x-\mu^-)^2}{P^-}
+\frac{(z-x)^2}{R}
\right)
\right].
$$

分别展开平方项：

$$
(x-\mu^-)^2=x^2-2\mu^-x+(\mu^-)^2,
$$

$$
(z-x)^2=x^2-2zx+z^2.
$$

只收集含 $x$ 的项：

$$
\frac{(x-\mu^-)^2}{P^-}+\frac{(z-x)^2}{R}
=
\left(\frac1{P^-}+\frac1R\right)x^2
-2\left(\frac{\mu^-}{P^-}+\frac zR\right)x
+\text{常数}.
$$

希望把它写成新的高斯平方形式：

$$
\frac{(x-\mu^+)^2}{P^+}
=\frac1{P^+}x^2-2\frac{\mu^+}{P^+}x+\text{常数}.
$$

比较 $x^2$ 系数：

$$
\frac1{P^+}=\frac1{P^-}+\frac1R.
$$

所以：

$$
P^+=\left(\frac1{P^-}+\frac1R\right)^{-1}
=\frac{P^-R}{P^-+R}.
$$

比较 $x$ 系数：

$$
\frac{\mu^+}{P^+}=\frac{\mu^-}{P^-}+\frac zR.
$$

代入 $P^+$：

$$
\mu^+
=\frac{P^-R}{P^-+R}
\left(\frac{\mu^-}{P^-}+\frac zR\right)
=\frac{R}{P^-+R}\mu^-+\frac{P^-}{P^-+R}z.
$$

定义标量卡尔曼增益：

$$
K=\frac{P^-}{P^-+R}.
$$

因为：

$$
1-K=\frac{R}{P^-+R},
$$

所以后验均值可写成：

$$
\mu^+=(1-K)\mu^-+Kz.
$$

再整理：

$$
\boxed{\mu^+=\mu^-+K(z-\mu^-)}.
$$

其中 $z-\mu^-$ 就是创新。视频里的“信任度旋钮”并非人为混合比例，而是由预测方差 $P^-$ 与测量方差 $R$ 自动决定：

- $P^-\gg R$：模型很不确定，$K\to1$，更信测量；
- $R\gg P^-$：传感器很不确定，$K\to0$，更信模型。

---

## 4. 线性卡尔曼滤波完整推导

### 4.1 状态方程与测量方程

离散线性系统为：

$$
\mathbf x_k=\mathbf F_{k-1}\mathbf x_{k-1}
+\mathbf B_{k-1}\mathbf u_{k-1}+\mathbf w_{k-1},
$$

$$
\mathbf z_k=\mathbf H_k\mathbf x_k+\mathbf v_k.
$$

假定：

$$
\mathbf w_{k-1}\sim\mathcal N(\mathbf0,\mathbf Q_{k-1}),
\qquad
\mathbf v_k\sim\mathcal N(\mathbf0,\mathbf R_k),
$$

并且过程噪声、测量噪声与过去估计误差互不相关。

### 4.2 均值预测

上一时刻后验估计为 $\hat{\mathbf x}_{k-1\mid k-1}$。对状态方程取条件期望：

$$
\hat{\mathbf x}_{k\mid k-1}
=E[\mathbf x_k\mid\mathbf z_{1:k-1}].
$$

代入状态方程：

$$
\hat{\mathbf x}_{k\mid k-1}
=\mathbf F_{k-1}E[\mathbf x_{k-1}\mid\mathbf z_{1:k-1}]
+\mathbf B_{k-1}\mathbf u_{k-1}
+E[\mathbf w_{k-1}].
$$

由于 $E[\mathbf w_{k-1}]=\mathbf0$：

$$
\boxed{
\hat{\mathbf x}_{k\mid k-1}
=\mathbf F_{k-1}\hat{\mathbf x}_{k-1\mid k-1}
+\mathbf B_{k-1}\mathbf u_{k-1}
}.
$$

### 4.3 协方差预测

定义上一时刻后验误差：

$$
\mathbf e_{k-1\mid k-1}
=\mathbf x_{k-1}-\hat{\mathbf x}_{k-1\mid k-1}.
$$

当前先验误差：

$$
\mathbf e_{k\mid k-1}
=\mathbf x_k-\hat{\mathbf x}_{k\mid k-1}.
$$

代入状态与预测均值：

$$
\mathbf e_{k\mid k-1}
=\mathbf F_{k-1}\mathbf e_{k-1\mid k-1}+\mathbf w_{k-1}.
$$

协方差为：

$$
\mathbf P_{k\mid k-1}
=E[\mathbf e_{k\mid k-1}\mathbf e_{k\mid k-1}^T].
$$

展开：

$$
\begin{aligned}
\mathbf P_{k\mid k-1}
={}&E[(\mathbf F\mathbf e+\mathbf w)(\mathbf F\mathbf e+\mathbf w)^T]\\
={}&\mathbf F E[\mathbf e\mathbf e^T]\mathbf F^T
+\mathbf F E[\mathbf e\mathbf w^T]
+E[\mathbf w\mathbf e^T]\mathbf F^T
+E[\mathbf w\mathbf w^T].
\end{aligned}
$$

独立性使两个交叉项为零，因此：

$$
\boxed{
\mathbf P_{k\mid k-1}
=\mathbf F_{k-1}\mathbf P_{k-1\mid k-1}\mathbf F_{k-1}^T
+\mathbf Q_{k-1}
}.
$$

### 4.4 创新

由先验状态预测测量：

$$
\hat{\mathbf z}_{k\mid k-1}
=\mathbf H_k\hat{\mathbf x}_{k\mid k-1}.
$$

创新定义为实际测量减预测测量：

$$
\boxed{
\boldsymbol\nu_k
=\mathbf z_k-\mathbf H_k\hat{\mathbf x}_{k\mid k-1}
}.
$$

创新协方差逐步展开：

$$
\boldsymbol\nu_k
=\mathbf H_k(\mathbf x_k-\hat{\mathbf x}_{k\mid k-1})+\mathbf v_k
=\mathbf H_k\mathbf e_{k\mid k-1}+\mathbf v_k.
$$

所以：

$$
\begin{aligned}
\mathbf S_k
&=E[\boldsymbol\nu_k\boldsymbol\nu_k^T]\\
&=\mathbf H_k\mathbf P_{k\mid k-1}\mathbf H_k^T+\mathbf R_k.
\end{aligned}
$$

即：

$$
\boxed{
\mathbf S_k=\mathbf H_k\mathbf P_{k\mid k-1}\mathbf H_k^T+\mathbf R_k
}.
$$

### 4.5 卡尔曼增益从哪里来

设用线性形式修正状态：

$$
\hat{\mathbf x}_{k\mid k}
=\hat{\mathbf x}_{k\mid k-1}+\mathbf K_k\boldsymbol\nu_k.
$$

后验误差：

$$
\begin{aligned}
\mathbf e_{k\mid k}
&=\mathbf x_k-\hat{\mathbf x}_{k\mid k}\\
&=\mathbf e_{k\mid k-1}
-\mathbf K_k(\mathbf H_k\mathbf e_{k\mid k-1}+\mathbf v_k)\\
&=(\mathbf I-\mathbf K_k\mathbf H_k)\mathbf e_{k\mid k-1}
-\mathbf K_k\mathbf v_k.
\end{aligned}
$$

因此后验协方差为：

$$
\boxed{
\mathbf P^+=(\mathbf I-\mathbf K\mathbf H)\mathbf P^-(\mathbf I-\mathbf K\mathbf H)^T+\mathbf K\mathbf R\mathbf K^T
}.
$$

这就是 Joseph 形式。选择 $\mathbf K$ 使 $\operatorname{tr}(\mathbf P^+)$ 最小。将上式展开：

$$
\mathbf P^+
=\mathbf P^- -\mathbf K\mathbf H\mathbf P^-
-\mathbf P^-\mathbf H^T\mathbf K^T
+\mathbf K(\mathbf H\mathbf P^-\mathbf H^T+\mathbf R)\mathbf K^T.
$$

对 $\mathbf K$ 求导并令其为零：

$$
-2\mathbf P^-\mathbf H^T
+2\mathbf K(\mathbf H\mathbf P^-\mathbf H^T+\mathbf R)=\mathbf0.
$$

移项：

$$
\mathbf K(\mathbf H\mathbf P^-\mathbf H^T+\mathbf R)
=\mathbf P^-\mathbf H^T.
$$

右乘逆矩阵：

$$
\boxed{
\mathbf K_k
=\mathbf P_{k\mid k-1}\mathbf H_k^T
(\mathbf H_k\mathbf P_{k\mid k-1}\mathbf H_k^T+\mathbf R_k)^{-1}
}.
$$

数值代码中不应显式计算逆矩阵。Demo 用线性方程求解：

```python
k_gain = np.linalg.solve(innovation_cov, h_mat @ p_pred).T
```

### 4.6 五条核心递推式

$$
\boxed{
\begin{aligned}
\hat{\mathbf x}_{k\mid k-1}
&=\mathbf F\hat{\mathbf x}_{k-1\mid k-1}+\mathbf B\mathbf u,\\
\mathbf P_{k\mid k-1}
&=\mathbf F\mathbf P_{k-1\mid k-1}\mathbf F^T+\mathbf Q,\\
\boldsymbol\nu_k
&=\mathbf z_k-\mathbf H\hat{\mathbf x}_{k\mid k-1},\\
\mathbf K_k
&=\mathbf P^-\mathbf H^T(\mathbf H\mathbf P^-\mathbf H^T+\mathbf R)^{-1},\\
\hat{\mathbf x}_{k\mid k}
&=\hat{\mathbf x}_{k\mid k-1}+\mathbf K_k\boldsymbol\nu_k.
\end{aligned}
}
$$

协方差更新优先使用 Joseph 形式，而不是只用简化式 $(\mathbf I-\mathbf K\mathbf H)\mathbf P^-$。

---

## 5. 卡尔曼滤波怎样变成“参数辨识器”

### 5.1 把参数当成不会快速运动的状态

设未知参数向量为 $\boldsymbol\theta$。最简单的状态模型是常值模型：

$$
\boldsymbol\theta_k=\boldsymbol\theta_{k-1}.
$$

为了允许真实参数缓慢变化，并防止协方差过早塌缩，加入随机游走：

$$
\boxed{
\boldsymbol\theta_k=\boldsymbol\theta_{k-1}+\mathbf w_{\theta,k-1}
},
$$

$$
\mathbf w_{\theta,k-1}\sim\mathcal N(\mathbf0,\mathbf Q_\theta).
$$

因此参数滤波器的状态转移矩阵就是单位阵：

$$
\mathbf F_\theta=\mathbf I.
$$

### 5.2 线性参数测量模型

若经过物理方程整理，可得到：

$$
y_k=\boldsymbol\phi_k^T\boldsymbol\theta_k+r_k,
\qquad
r_k\sim\mathcal N(0,R_k),
$$

其中 $\boldsymbol\phi_k$ 是由已知输入和可测信号组成的回归向量。令：

$$
\mathbf H_k=\boldsymbol\phi_k^T.
$$

参数 KF 完整递推为：

$$
\hat{\boldsymbol\theta}_k^-=\hat{\boldsymbol\theta}_{k-1}^+,
$$

$$
\mathbf P_k^-=\mathbf P_{k-1}^++\mathbf Q_\theta,
$$

$$
\nu_k=y_k-\boldsymbol\phi_k^T\hat{\boldsymbol\theta}_k^-,
$$

$$
S_k=\boldsymbol\phi_k^T\mathbf P_k^-\boldsymbol\phi_k+R_k,
$$

$$
\mathbf K_k=\frac{\mathbf P_k^-\boldsymbol\phi_k}{S_k},
$$

$$
\hat{\boldsymbol\theta}_k^+
=\hat{\boldsymbol\theta}_k^-+\mathbf K_k\nu_k.
$$

### 5.3 与递推最小二乘的关系

当 $\mathbf Q_\theta=\mathbf0$ 且 $R_k=R$ 时，信息矩阵形式为：

$$
(\mathbf P_k^+)^{-1}
=(\mathbf P_{k-1}^+)^{-1}
+\boldsymbol\phi_kR^{-1}\boldsymbol\phi_k^T.
$$

迭代展开：

$$
(\mathbf P_N^+)^{-1}
=(\mathbf P_0^+)^{-1}
+\sum_{k=1}^{N}\boldsymbol\phi_kR^{-1}\boldsymbol\phi_k^T.
$$

这说明参数 KF 在不断累计加权最小二乘的信息。$\mathbf P_0$ 对应参数先验正则化；$\mathbf Q_\theta>0$ 对应遗忘旧信息、允许参数跟踪变化。

### 5.4 可辨识性与持续激励

公式能运行不等于参数能被辨识。对 $p$ 维参数，必须让回归向量在一段窗口内提供足够独立方向：

$$
\boxed{
\sum_{i=k}^{k+N}\boldsymbol\phi_i\boldsymbol\phi_i^T\succeq\alpha\mathbf I,
\qquad \alpha>0
}.
$$

标量参数时，这退化为：

$$
\sum_{i=k}^{k+N}\phi_i^2>0.
$$

若质量估计时车辆匀速、净驱动力几乎为零，则 $\phi\approx0$，再精妙的滤波器也无法从数据中创造质量信息。

### 5.5 非线性时的 EKF

若测量为：

$$
\mathbf z_k=\mathbf h(\boldsymbol\theta_k)+\mathbf v_k,
$$

在当前预测点作一阶泰勒展开：

$$
\mathbf h(\boldsymbol\theta)
\approx
\mathbf h(\hat{\boldsymbol\theta}^-)
+\mathbf H_k(\boldsymbol\theta-\hat{\boldsymbol\theta}^-),
$$

其中雅可比为：

$$
\boxed{
\mathbf H_k
=\left.\frac{\partial\mathbf h}{\partial\boldsymbol\theta}
\right|_{\hat{\boldsymbol\theta}_k^-}
}.
$$

然后用 $\mathbf h(\hat{\boldsymbol\theta}^-)$ 计算创新，用 $\mathbf H_k$ 计算增益。这就是扩展卡尔曼滤波。

---

## 6. Demo 一：路面附着系数估计

本 Demo 对应 `demo/friction_estimation_kf_demo.py`。它只估计车速与路面附着系数：

$$
\mathbf x_\mu=[v,\mu]^T.
$$

状态中没有整车质量；质量不会参与该滤波器的预测或更新。

### 6.1 物理假设先说清楚

教学案例假设车辆直线制动，ABS 将纵向轮胎力维持在附着极限附近，忽略气动阻力、滚阻、坡度和轮胎转动惯量：

$$
F_x=-\mu mg.
$$

由牛顿第二定律：

$$
m\dot v=F_x.
$$

代入 $F_x$：

$$
m\dot v=-\mu mg.
$$

两边约去 $m$：

$$
\boxed{\dot v=-\mu g}.
$$

同时：

$$
\boxed{a_x=-\mu g}.
$$

这正是公开 MATLAB 项目的两阶段模型。本附着 Demo 只在自身内部联合使用车速与加速度两种观测来估计 $[v,\mu]^T$；它不包含整车质量，也不与质量 Demo 交换任何状态。

### 6.2 从连续模型到离散模型

状态定义为：

$$
\mathbf x=
\begin{bmatrix}
v\\
\mu
\end{bmatrix}.
$$

假设一个采样周期内 $\mu$ 不变。用前向欧拉积分：

$$
v_k=v_{k-1}+\dot v_{k-1}\Delta t.
$$

代入 $\dot v=-\mu g$：

$$
v_k=v_{k-1}-g\Delta t\,\mu_{k-1}.
$$

参数采用随机游走：

$$
\mu_k=\mu_{k-1}+w_{\mu,k-1}.
$$

写成矩阵：

$$
\boxed{
\begin{bmatrix}
v_k\\
\mu_k
\end{bmatrix}
=
\begin{bmatrix}
1&-g\Delta t\\
0&1
\end{bmatrix}
\begin{bmatrix}
v_{k-1}\\
\mu_{k-1}
\end{bmatrix}
+\mathbf w_{k-1}
}.
$$

所以：

$$
\mathbf F=
\begin{bmatrix}
1&-g\Delta t\\
0&1
\end{bmatrix}.
$$

### 6.3 测量模型

同时测量车速和纵向加速度：

$$
\mathbf z_k=
\begin{bmatrix}
v_{\mathrm{meas},k}\\
a_{\mathrm{meas},k}
\end{bmatrix}.
$$

根据 $v=v$ 与 $a=-g\mu$：

$$
\boxed{
\mathbf z_k=
\underbrace{
\begin{bmatrix}
1&0\\
0&-g
\end{bmatrix}}_{\mathbf H}
\mathbf x_k+\mathbf v_k
}.
$$

若车速噪声标准差为 $\sigma_v$，加速度噪声标准差为 $\sigma_a$，且二者独立：

$$
\mathbf R=
\begin{bmatrix}
\sigma_v^2&0\\
0&\sigma_a^2
\end{bmatrix}.
$$

Demo 使用：

$$
\Delta t=0.02\ \mathrm{s},
\quad
\sigma_v=0.25\ \mathrm{m/s},
\quad
\sigma_a=0.45\ \mathrm{m/s^2}.
$$

真实路面在 $t=3\ \mathrm{s}$ 时由 $\mu=0.85$ 跳变为 $\mu=0.35$。

### 6.4 为什么 $Q_\mu$ 决定突变跟踪速度

如果设置 $Q_\mu=0$，滤波器会越来越确信 $\mu$ 是严格常量，$P_{\mu\mu}$ 逐渐缩小。当路面突然变化时，增益太小，估计会“粘”在旧值上。

设置：

$$
Q_\mu=(0.008)^2
$$

意味着每个采样周期允许参数发生小幅随机变化。它不是声称真实路面每 20 ms 都随机抖动，而是给未建模变化留下统计通道。

### 6.5 结果

![路面附着系数估计](../demo/outputs/friction_estimation.png)

图中可以看到：

- 突变之前估计在 $0.85$ 附近稳定；
- $t=3$ s 时加速度创新产生明显尖峰；
- $Q_\mu$ 使估计在突变后能够重新收敛；
- 稳态区间 RMSE 为 0.01254；
- 置信带描述的是“给定当前模型、$Q$、$R$ 后的内部不确定性”，不包含模型假设错误。

### 6.6 从代码反向再学一遍

代码中的每一步与公式一一对应：

```python
# 预测均值
x_pred = a_mat @ x_hat

# 预测协方差
p_pred = a_mat @ p_cov @ a_mat.T + q_cov

# 创新
innovation = measurement - h_mat @ x_pred

# 创新协方差
innovation_cov = h_mat @ p_pred @ h_mat.T + r_cov

# 卡尔曼增益
k_gain = np.linalg.solve(innovation_cov, h_mat @ p_pred).T

# 状态更新
x_hat = x_pred + k_gain @ innovation

# Joseph 协方差更新
p_cov = joseph_covariance_update(p_pred, k_gain, h_mat, r_cov)
```

把它用普通话读出来就是：

1. 根据上一个车速与附着系数，预测下一个车速；
2. 因为模型不完美，给预测不确定性加上 $Q$；
3. 比较“传感器实际看到的”与“模型认为应该看到的”；
4. 用 $S$ 判断这个差异在统计上有多大；
5. 用 $K$ 决定改多少；
6. 修正 $v$ 和 $\mu$；
7. 同步更新“自己还有多不确定”。

### 6.7 这个教学模型何时失效

以下任一情况出现时，不能继续把 $a=-\mu g$ 当成极限附着观测：

- 制动力远未达到路面极限；
- 车辆已经停止，却仍套用恒定负加速度；
- 坡度、气动阻力或滚阻不可忽略；
- 轮胎滑移率没有进入可辨识区域；
- 加速度计未补偿俯仰与重力分量。

更真实的实车附着估计通常使用轮速、车速、制动压力/轮端扭矩、轮胎纵向滑移率以及轮胎模型，例如：

$$
\kappa_i=\frac{R_e\omega_i-v_x}{\max(|v_x|,\varepsilon)},
$$

$$
F_{x,i}=f(\kappa_i,F_{z,i},\mu),
$$

再用 EKF/UKF 对 $\mu$ 求解。只有轮胎被充分激励时，$\partial F_x/\partial\mu$ 才会提供足够信息。

---

## 7. Demo 二：整车质量估计

本 Demo 对应 `demo/vehicle_mass_estimation_kf_demo.py`。它只估计：

$$
\theta_m=\frac1m.
$$

状态中没有路面附着系数；$\mu$ 不参与该滤波器的预测或更新。

### 7.1 纵向力平衡

平直坐标系下的纵向动力学写为：

$$
m a_x
=F_{\mathrm{trac}}-F_{\mathrm{aero}}-F_{\mathrm{roll}}-F_{\mathrm{grade}}.
$$

各项采用：

$$
F_{\mathrm{aero}}=\frac12\rho C_dA v^2,
$$

$$
F_{\mathrm{roll}}=mgC_r\cos\alpha,
$$

$$
F_{\mathrm{grade}}=mg\sin\alpha.
$$

代回力平衡：

$$
ma_x
=F_{\mathrm{trac}}-\frac12\rho C_dA v^2
-mgC_r\cos\alpha-mg\sin\alpha.
$$

两边除以 $m$：

$$
a_x
=\frac{F_{\mathrm{trac}}-\frac12\rho C_dA v^2}{m}
-g(C_r\cos\alpha+\sin\alpha).
$$

### 7.2 为什么不直接估计 $m$，而估计 $\theta=1/m$

定义逆质量：

$$
\boxed{\theta=\frac1m}.
$$

将重力与滚阻项移到左边：

$$
a_x+g(C_r\cos\alpha+\sin\alpha)
=\left(F_{\mathrm{trac}}-\frac12\rho C_dA v^2\right)\theta.
$$

定义变换后的测量：

$$
\boxed{
y_k=a_{x,k}+g(C_r\cos\alpha_k+\sin\alpha_k)
},
$$

定义回归量：

$$
\boxed{
\phi_k=F_{\mathrm{trac},k}-\frac12\rho C_dA v_k^2
}.
$$

于是非线性的 $1/m$ 被吸收到参数定义中，得到严格线性的参数测量模型：

$$
\boxed{y_k=\phi_k\theta_k+r_k}.
$$

这一步是整个质量 Demo 最关键的建模技巧：先通过代数变换把参数线性化，再决定是否需要 EKF。这里普通 KF 已足够。

### 7.3 标量参数 KF 不跳步写法

参数随机游走：

$$
\theta_k=\theta_{k-1}+w_{\theta,k-1}.
$$

预测：

$$
\hat\theta_k^-=\hat\theta_{k-1}^+,
$$

$$
P_k^-=P_{k-1}^++Q_\theta.
$$

创新：

$$
\nu_k=y_k-\phi_k\hat\theta_k^-.
$$

创新方差：

$$
S_k=\phi_k^2P_k^-+R.
$$

增益：

$$
K_k=\frac{P_k^-\phi_k}{\phi_k^2P_k^-+R}.
$$

状态更新：

$$
\hat\theta_k^+=\hat\theta_k^-+K_k\nu_k.
$$

标量 Joseph 协方差更新：

$$
\boxed{
P_k^+=(1-K_k\phi_k)^2P_k^-+K_k^2R
}.
$$

最后变回质量：

$$
\boxed{\hat m_k=\frac1{\hat\theta_k}}.
$$

### 7.4 初始协方差怎样从质量传播到逆质量

设初始质量估计 $m_0$ 的标准差为 $\sigma_m$。由于：

$$
\theta(m)=\frac1m,
$$

其导数：

$$
\frac{d\theta}{dm}=-\frac1{m^2}.
$$

一阶误差传播给出：

$$
\sigma_\theta^2
\approx
\left(\frac{d\theta}{dm}\right)^2\sigma_m^2
=\frac{\sigma_m^2}{m_0^4}.
$$

所以：

$$
\boxed{P_{\theta,0}\approx\left(\frac{\sigma_m}{m_0^2}\right)^2}.
$$

Demo 使用 $m_0=1250$ kg、$\sigma_m=550$ kg，而真实质量为 1820 kg，故初值故意偏差很大。

### 7.5 质量置信区间的变换

滤波器直接给出的是 $\theta$ 的方差 $P_\theta$。由于：

$$
m(\theta)=\frac1\theta,
$$

$$
\frac{dm}{d\theta}=-\frac1{\theta^2},
$$

一阶传播得到：

$$
\boxed{
\sigma_m\approx\frac{\sqrt{P_\theta}}{\hat\theta^2}
}.
$$

近似 95% 置信区间为：

$$
\hat m\pm1.96\sigma_m.
$$

注意 $1/\theta$ 是非线性变换，参数不确定性很大时区间会不对称；更严谨的做法是直接变换 $\theta$ 的分位点，或估计 $\eta=\log m$。

### 7.6 结果

![整车质量估计](../demo/outputs/mass_estimation.png)

仿真使用变化驱动力来制造持续激励。真实质量 1820 kg，最终估计 1822.99 kg。结果看起来非常理想，是因为数据生成与滤波器采用相同的滚阻、风阻和坡度模型。把 $C_r$、$C_dA$ 或坡度故意设错，质量估计会把这些模型偏差“吞进质量”，这才更接近实车问题。

### 7.7 从质量代码反向再学一遍

```python
# 模型变换：y = phi * theta，theta=1/m
drag_force_estimated = 0.5 * air_density * drag_area * velocity_measured**2
regressor = traction_force_measured - drag_force_estimated
transformed_measurement = acceleration_measured + G * (
    np.sin(grade_measured)
    + rolling_coefficient * np.cos(grade_measured)
)

# 参数随机游走预测
theta_pred = theta_hat
p_pred = p_var + q_var

# 创新
h_value = regressor[index]
innovation = transformed_measurement[index] - h_value * theta_pred
innovation_var = h_value * p_pred * h_value + r_var

# 更新
gain = p_pred * h_value / innovation_var
theta_hat = theta_pred + gain * innovation
p_var = (1.0 - gain * h_value) ** 2 * p_pred + gain**2 * r_var

# 逆变换回 kg
mass_estimated[index] = 1.0 / theta_hat
```

代码的“参数辨识含义”是：

1. 先从测量中扣掉空气阻力，把剩余驱动力作为 $\phi$；
2. 把坡度与滚阻加速度移到测量左边，得到 $y$；
3. 预测逆质量仍接近上一时刻；
4. 用当前驱动力所能提供的信息修正逆质量；
5. 驱动力越强、测量越干净，$\phi^2/R$ 越大，本次样本提供的信息越多；
6. 最后把逆质量变回 kg。

### 7.8 如果坚持直接估计质量：EKF 形式

如果状态直接选 $m$，测量函数为：

$$
y=h(m)+r=\frac{\phi}{m}+r.
$$

雅可比：

$$
H_m=\frac{\partial h}{\partial m}=-\frac{\phi}{m^2}.
$$

在预测质量 $\hat m^-$ 处：

$$
H_{m,k}=-\frac{\phi_k}{(\hat m_k^-)^2}.
$$

创新：

$$
\nu_k=y_k-\frac{\phi_k}{\hat m_k^-}.
$$

然后把 $H_{m,k}$ 代入标准 KF 更新即可。该 EKF 对初值更敏感，还必须防止质量变成非正数，所以当前 Demo 选择更稳妥的逆质量线性参数化。

### 7.9 估计 $[v,m]$ 的增广状态 EKF

也可使用：

$$
\mathbf x_k=
\begin{bmatrix}
v_k\\m_k
\end{bmatrix}.
$$

定义：

$$
f_v(v,m)=v+\Delta t\left[
\frac{F_{\mathrm{trac}}-\frac12\rho C_dA v^2}{m}
-g(C_r\cos\alpha+\sin\alpha)
\right],
$$

$$
f_m(v,m)=m.
$$

状态雅可比的各元素为：

$$
\frac{\partial f_v}{\partial v}
=1-\Delta t\frac{\rho C_dA v}{m},
$$

因为：

$$
\frac{\partial}{\partial v}
\left(-\frac12\rho C_dA v^2\right)
=-\rho C_dA v.
$$

质量偏导为：

$$
\frac{\partial f_v}{\partial m}
=-\Delta t
\frac{F_{\mathrm{trac}}-\frac12\rho C_dA v^2}{m^2}.
$$

另外：

$$
\frac{\partial f_m}{\partial v}=0,
\qquad
\frac{\partial f_m}{\partial m}=1.
$$

所以：

$$
\boxed{
\mathbf F_k=
\begin{bmatrix}
1-\Delta t\dfrac{\rho C_dA\hat v}{\hat m}
&
-\Delta t\dfrac{F_{\mathrm{trac}}-\frac12\rho C_dA\hat v^2}{\hat m^2}
\\[6pt]
0&1
\end{bmatrix}
}.
$$

若只测车速：

$$
z_k=v_k+r_k,
\qquad
\mathbf H_k=\begin{bmatrix}1&0\end{bmatrix}.
$$

这条路线适合需要同时平滑车速、估计质量且只有车速测量的场景；代价是非线性更强、收敛更依赖激励与初值。

---

## 8. $P_0$、$Q$、$R$ 怎么调

### 8.1 $P_0$：一开始有多不确定

- 初值只是粗猜：设大一些，让滤波器愿意快速修正。
- 初值来自可靠标定：设小一些。
- 不要用 $P_0=0$ 表示“暂时不知道”；它表示“绝对确定”，含义正好相反。

### 8.2 $R$：传感器与等效模型噪声

先用静止或已知工况数据估算传感器方差，再把模型输入误差传播到测量端。

质量模型中：

$$
y=a+g(C_r\cos\alpha+\sin\alpha),
$$

$$
\phi=F-\frac12\rho C_dA v^2.
$$

一阶线性化后，测量残差大致包含：

$$
r_y\approx
n_a
-\theta n_F
+\theta\rho C_dA v n_v
+g(\cos\alpha-C_r\sin\alpha)n_\alpha.
$$

若各噪声独立，其方差近似：

$$
\boxed{
R_y\approx
\sigma_a^2
+\theta^2\sigma_F^2
+\theta^2(\rho C_dA v)^2\sigma_v^2
+g^2(\cos\alpha-C_r\sin\alpha)^2\sigma_\alpha^2
}.
$$

实车中还应加入扭矩传递效率、制动拖滞、风速和滚阻变化的等效方差。

### 8.3 $Q$：参数允许变化多快

- $Q$ 太小：曲线平滑，但路况或载荷变化后跟踪慢；
- $Q$ 太大：跟踪快，但参数抖动、置信区间变宽；
- 固定质量应使用很小 $Q_m$；分段装卸货后可在检测到载荷变化时重置 $P$ 或临时增大 $Q$；
- 路面附着沿路变化更快，通常需要比质量更大的相对过程噪声。

### 8.4 用 NIS 做一致性检查

创新归一化平方为：

$$
\boxed{
\mathrm{NIS}_k=\boldsymbol\nu_k^T\mathbf S_k^{-1}\boldsymbol\nu_k
}.
$$

标量测量时：

$$
\mathrm{NIS}_k=\frac{\nu_k^2}{S_k}.
$$

在模型正确、噪声高斯且 $R/Q$ 合理时，标量 NIS 近似服从自由度为 1 的 $\chi^2$ 分布，其 95% 上阈值约为 3.841。

- NIS 经常远大于阈值：$R$ 可能太小、$Q$ 太小、存在离群点或模型缺项；
- NIS 长期明显过小：$R$ 或 $Q$ 可能过于保守；
- 不要只看估计曲线“顺不顺”，还要看创新是否白、均值是否接近零。

---

## 9. 两个参数能否同时估计：关键陷阱

### 9.1 附着极限制动时，质量会消掉

极限制动模型：

$$
ma=-\mu mg.
$$

约去 $m$：

$$
a=-\mu g.
$$

因此仅凭极限制动加速度，无法同时辨识 $m$ 和 $\mu$：质量根本没有出现在最终观测方程中。这不是滤波器调参问题，而是结构不可辨识。

### 9.2 正常驱动时，附着上限可能不可见

正常驱动若：

$$
|F_x|\ll\mu F_z,
$$

轮胎没有接近饱和，则数据只说明真实 $\mu$ 至少足够大，无法精确知道极限值。此时把 $F_x/F_z$ 当成 $\mu$，得到的是附着利用率或需求系数，不是路面上限。

### 9.3 联合估计需要不同激励或额外测量

联合估计 $[m,\mu]$ 往往需要：

- 非饱和纵向工况辨识质量；
- 接近轮胎饱和的制动/驱动工况辨识附着；
- 轮端扭矩、制动压力、轮速、车速、IMU、坡度和法向载荷估计；
- 工况切换、分层估计或多模型滤波，而不是把所有未知量一次塞进状态后期待自动收敛。

---

## 10. 从仿真升级到实车的建议流程

### 10.1 数据与时间同步

至少记录：

- 四轮轮速；
- 纵向加速度与俯仰角/坡度；
- 车辆纵向速度；
- 电机/发动机扭矩、传动比、传动效率或轮端力；
- 制动压力或估算制动力；
- 转向角、横摆角速度，用于剔除强横向耦合工况。

所有通道必须统一时间戳。几十毫秒的驱动力—加速度错位，就可能比传感器白噪声更严重。

### 10.2 质量估计工况门控

建议只在以下条件满足时更新：

$$
|\phi_k|>\phi_{\min},
$$

$$
|a_x|>a_{\min},
$$

且无强制动、无明显轮胎打滑、坡度估计可信。低激励时可以继续预测但跳过测量更新。

### 10.3 附着估计工况门控

需要滑移率、制动力或轮胎力达到足够激励。低速时滑移率分母不稳定，应设置 $v_{\min}$；车辆停止后切换状态机，不能继续使用极限制动模型。

### 10.4 鲁棒性措施

- 用 NIS 或马氏距离拒绝离群点；
- 用 Joseph 形式或平方根滤波保持协方差半正定；
- 对 $m>0$、$0<\mu<1.5$ 使用投影、截断或对数/Logit 参数化；
- 将 $C_dA$、$C_r$、传动效率的标定误差纳入 $R$ 或扩展参数状态；
- 先离线回放调参，再做在线部署；
- 用不同道路、载荷、温度和轮胎状态做交叉验证。

---

## 11. 一条循序渐进的学习路线

1. 手算本指南第 3 节的标量高斯融合，改变 $P^-$ 和 $R$，观察 $K$。
2. 分别运行两个 Demo，先只改各自的测量噪声，观察各自置信区间。
3. 把路面案例的 $Q_\mu$ 分别缩小/放大 100 倍，观察突变响应与抖动。
4. 把质量案例的驱动力改成常值且接近阻力，观察可辨识性变差。
5. 故意把质量案例的 $C_r$ 改错 30%，理解模型偏差如何污染质量。
6. 将质量状态从 $\theta=1/m$ 改为直接估计 $m$，实现第 7.8 节 EKF。
7. 再学习 `swedishembedded/control` 的 SR-UKF 参数估计，处理无法代数线性化的轮胎模型。
8. 最后进入实车数据：先画原始量、检查单位与时间同步，再运行滤波器。

---

## 12. 常见错误清单

- 把标准差 $\sigma$ 直接填入 $R$，而不是方差 $\sigma^2$。
- 状态单位不一致却随意给 $Q=I$。
- 忘记离散化，直接把连续时间 $\mathbf A$ 当成离散 $\mathbf F$。
- 用 `inv(S)`，而不是解线性方程。
- 把 $P_0=0$ 当作“未知”。
- 没有激励却继续更新参数。
- 只看估计值，不看创新、NIS 和置信区间。
- 在普通制动时把 $-a/g$ 宣称为路面极限附着系数。
- 同时估计过多互相耦合的参数，却不做可辨识性分析。
- 仿真与滤波器使用完全相同模型后，误把漂亮结果当作实车精度。
- 忽略许可证，直接复制无许可证仓库代码到项目中。

---

## 13. 参考链接

### 视频

- [物理通识局：GPS 和阿波罗登月背后的功臣——带你看懂卡尔曼滤波](https://www.douyin.com/video/7663064841283751210)

### GitHub

- [Tire-Road Friction Coefficient Estimation using Kalman Filter](https://github.com/nikhilkatti99-eng/Tire-Road-Friction-Coefficient-Estimation-using-Kalman-Filter)
- [Swedish Embedded Control Systems Toolbox](https://github.com/swedishembedded/control)
- [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python)
- [FilterPy](https://github.com/rlabbe/filterpy)
- [Vehicle State Estimation](https://github.com/jasleon/Vehicle-State-Estimation)

### 本地可运行材料

- `demo/friction_estimation_kf_demo.py`
- `demo/vehicle_mass_estimation_kf_demo.py`
- `demo/outputs/friction_summary.json`
- `demo/outputs/mass_summary.json`
- `demo/outputs/friction_estimation.png`
- `demo/outputs/mass_estimation.png`

---

## 14. 最后用一句话串起来

卡尔曼参数辨识并不是另一套神秘算法：它只是把“未知参数”也视为带不确定性的状态，用物理模型产生预测，用传感器数据产生创新，再由协方差自动计算应当修正多少；真正决定结果上限的，是参数是否在数据中可辨识、模型是否正确，以及 $Q/R/P_0$ 是否诚实地描述了不确定性。
