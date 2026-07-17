# Kalman Filter Parameter Identification Study

这是我整理的一套卡尔曼滤波参数辨识学习与复现实验项目。我从高斯融合和标准 Kalman Filter 的完整推导出发，分别实现了两个互不耦合的车辆参数估计 Demo：路面附着系数估计与整车质量估计。

两个 Demo 互不导入、互不共享状态和协方差：

- 附着 Demo 的状态为 $[v,\mu]^T$，不估计质量；
- 质量 Demo 的状态为逆质量 $\theta=1/m$，不估计附着系数。

## 可视化

### 路面附着系数估计

滤波器跟踪车辆从干燥路面进入湿滑路面时的 $\mu$ 突变：

![road friction estimation](demo/outputs/friction_estimation.gif)

### 整车质量估计

逆质量参数 KF 从错误初值逐步收敛到真实整车质量：

![vehicle mass estimation](demo/outputs/mass_estimation.gif)

## 内容

- 完整学习文档：[docs/kalman_parameter_identification_study.md](docs/kalman_parameter_identification_study.md)
- 路面附着独立 Demo：[demo/friction_estimation_kf_demo.py](demo/friction_estimation_kf_demo.py)
- 整车质量独立 Demo：[demo/vehicle_mass_estimation_kf_demo.py](demo/vehicle_mass_estimation_kf_demo.py)
- 静态结果图：
  - [demo/outputs/friction_estimation.png](demo/outputs/friction_estimation.png)
  - [demo/outputs/mass_estimation.png](demo/outputs/mass_estimation.png)
- 数值结果：
  - [demo/outputs/friction_summary.json](demo/outputs/friction_summary.json)
  - [demo/outputs/mass_summary.json](demo/outputs/mass_summary.json)

## 主要覆盖

- 两个标量高斯相乘到卡尔曼增益的逐步推导
- 线性 KF 的均值预测、协方差传播、创新和 Joseph 更新
- 将未知参数建模为随机游走状态
- 参数 KF 与递推最小二乘的信息形式关系
- 参数可辨识性与持续激励条件
- 路面附着系数 $\dot v=-\mu g$ 模型的离散化与适用边界
- 纵向动力学到逆质量 $\theta=1/m$ 线性回归模型的完整整理
- 整车质量直接参数化的 EKF 与 $[v,m]$ 增广状态 EKF 雅可比
- $P_0$、$Q$、$R$、NIS 和实车工况门控
- 为什么 $m$ 与 $\mu$ 不能在极限制动加速度模型中同时辨识

## 快速运行

安装依赖：

```powershell
pip install -r requirements.txt
```

运行路面附着系数 Demo：

```powershell
python .\demo\friction_estimation_kf_demo.py
```

运行整车质量 Demo：

```powershell
python .\demo\vehicle_mass_estimation_kf_demo.py
```

两个脚本都会执行数值回归断言，并重新生成各自的 PNG、GIF 和 JSON 结果。

## 当前复现结果

| Demo | 指标 | 结果 |
|---|---|---:|
| 路面附着 | 稳态区间 $\mu$ RMSE | 0.01254 |
| 路面附着 | 湿滑路面真实值 / 最终估计 | 0.3500 / 0.35215 |
| 整车质量 | 10 s 后质量 RMSE | 2.07 kg |
| 整车质量 | 真实质量 / 最终估计 | 1820 / 1822.99 kg |

这些结果来自模型匹配的教学仿真。实车精度还会受到驱动力、坡度、滚阻、轮胎工况、传动效率和时间同步误差限制。

## 目录结构

```text
.
├── README.md
├── LICENSE
├── requirements.txt
├── docs
│   └── kalman_parameter_identification_study.md
└── demo
    ├── friction_estimation_kf_demo.py
    ├── vehicle_mass_estimation_kf_demo.py
    └── outputs
        ├── friction_estimation.gif
        ├── friction_estimation.png
        ├── friction_summary.json
        ├── mass_estimation.gif
        ├── mass_estimation.png
        └── mass_summary.json
```

## 开源复现说明

路面附着案例优先复现并修正了公开 MATLAB 项目采用的 $\dot v=-\mu g$ 与 $a=-\mu g$ 教学模型；通用参数估计路线参考了开源 SR-UKF 工具箱。公开仓库未提供明确许可证的代码没有被复制，本仓库中的 Python Demo 为独立实现。

## 参考资料

- [物理通识局：GPS 和阿波罗登月背后的功臣——带你看懂卡尔曼滤波](https://www.douyin.com/video/7663064841283751210)
- [Tire-Road Friction Coefficient Estimation using Kalman Filter](https://github.com/nikhilkatti99-eng/Tire-Road-Friction-Coefficient-Estimation-using-Kalman-Filter)
- [Swedish Embedded Control Systems Toolbox](https://github.com/swedishembedded/control)
- [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python)
- [FilterPy](https://github.com/rlabbe/filterpy)

## License

MIT License. See [LICENSE](LICENSE).
