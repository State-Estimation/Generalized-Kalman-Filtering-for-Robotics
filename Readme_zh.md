# 数据与代码总结文档

## 0 介绍

本文档介绍《Generalized Kalman Filtering for Robotics: A Multi-Kernel Correntropy Approach》所提及到的相关数据与代码。文件夹下包含 **9 个工程模块**（编号为 `1_`–`9_`，无前导零），并按实验平台编排：`1`–`3` 对应 IMU 标定/受控仿真验证（含偏差–方差 DOB 理论仿真），`4`–`6` 对应 IMU 姿态与足部运动估计，`7`–`8` 对应外骨骼扰动观测（`2_CMCESKF` 亦含外骨骼步态演示），`9` 对应四足状态估计。

**统一入口**：每个工程根目录提供与文件夹名对应的 `run_*.m`（如 `1_MKMCKF_VelocityTracking/run_MKMCKF_VelocityTracking.m`、`9_IEKF_MKC_Quadruped/run_IEKF_MKC_Quadruped.m`）。在 MATLAB 中打开对应工程目录后，直接运行该入口即可启动默认示例；原有底层 demo 函数仍保留，可单独调用。四足模块默认跑 Go2 有磁示例；切换其它场景时，在对应子目录入口中修改 `dataset_path` / `data_folder` 后运行。

## 1 MKMCKF for Velocity Tracking

本部分代码对应论文 *Multi-kernel Maximum Correntropy Kalman Filter*（MKMCKF），实现多核最大相关熵卡尔曼滤波在**速度跟踪**场景下的三种仿真示例：非高斯过程噪声、未知过程扰动（操纵力）、未知量测扰动。

### 数据介绍

- **采样与时长**：采样周期 T = 0.1 s，仿真时长 100 s，共 1000 个时间步。
- **状态与量测**：
  - **Example 1 & 2**：状态为速度与加速度（或速度与力），量测为带噪声的速度。
  - **Example 3**：状态为速度与量测扰动，量测为“速度 + 扰动”的叠加并加噪声。
- **噪声与扰动设置**：
  - **Example 1**：过程噪声为混合高斯（约 90% 小方差、10% 大方差），量测噪声为高斯 N(0, 0.04)；用于验证 MKMCKF 对非高斯过程噪声的鲁棒性。
  - **Example 2**：过程与量测均为高斯；在 t ∈ [50, 60] s 施加未知操纵力 f(t) = 20sin(0.4πt)，用于验证对过程扰动的抑制。
  - **Example 3**：在 t ∈ [50, 60] s 施加量测扰动 d(t) = 10sin(0.4πt)，扰动服从衰减一阶马尔可夫 d_{k+1} = 0.8·d_k，用于验证对量测扰动的抑制。
- **真实轨迹**：由各示例的 `trajectoryGenerator*.m` 与 `signalGeneration*.m` 生成；带噪声的量测在代码中记为 `v_n`。

### 代码结构

```
1_MKMCKF_VelocityTracking/
├── run_MKMCKF_VelocityTracking.m  # 统一入口：依次运行示例 1/2/3
├── MKMCKF1.m              # 示例1：非高斯过程噪声，MKMCKF（重构动力学 x*=[a;v]）
├── MKMCKF2.m              # 示例2：未知过程扰动，MKMCKF（重构动力学以规避 Theorem 2）
├── MKMCKF3_.m             # 示例3：未知量测扰动，MKMCKF
├── KF1.m, KF2.m, KF3.m    # 对应示例的传统卡尔曼滤波 / 增广卡尔曼滤波
├── signalGeneration1.m    # 示例1：生成带非高斯过程噪声的速度量测
├── signalGeneration2.m    # 示例2：生成带未知操纵力与高斯噪声的量测
├── signalGeneration3.m    # 示例3：生成带量测扰动与高斯噪声的量测
├── trajectoryGenerator1.m # 示例1：混合高斯过程噪声下的轨迹
├── trajectoryGenerator2.m # 示例2：高斯过程噪声 + 给定操纵力下的轨迹
└── trajectoryGenerator3.m # 示例3：速度与衰减扰动下的轨迹
```

- **MKMCKF 核心**：在 `MKMCKF1/2/3_` 中实现论文 Algorithm 1（Cholesky 分解、多核权重 M_p/M_r、固定点迭代求后验估计与协方差更新）。
- **动力学重构**：示例 1、2 中为规避论文 Theorem 2 的退化形式，将状态顺序改为 x* = [x2, x1]'，对应 `Phi=[1,0;T,1]`、`H=[0,1]`（见论文式 (41)(45)）。

### 运行

- **环境**：MATLAB 2023a，无额外工具箱依赖。
- **推荐入口**：打开 `1_MKMCKF_VelocityTracking`，运行 `run_MKMCKF_VelocityTracking`（依次执行三个示例）。
- **单次运行**（也可单独调用）：
  - 示例 1（非高斯过程噪声）：`MKMCKF1`
  - 示例 2（过程扰动）：`MKMCKF2`
  - 示例 3（量测扰动）：`MKMCKF3_`
- **输出**：每个脚本会绘制估计误差随时间曲线及误差分布直方图，并在工作区中给出速度/加速度（或状态与扰动）的 RMSE 等结果；复现论文中的 Monte Carlo 需在外部循环中多次调用并统计。



## 2 CMCESKF

本部分代码对应论文 *Compact Maximum Correntropy-Based Error State Kalman Filter for Exoskeleton Orientation Estimation*（CMC-ESKF），实现基于**加权相关熵**的紧凑型最大相关熵误差状态卡尔曼滤波，用于**外骨骼姿态估计**（仅融合加速度计与陀螺仪，无磁力计）。在存在外部加速度（冲击或快速变化）时，传统 ESKF 性能退化，CMC-ESKF 通过对不同通道使用不同核带宽（高斯通道用无穷带宽、非高斯通道用有限 σ）提升鲁棒性。

### 数据介绍

- **传感器模型**：陀螺仪含角速度、零偏与白噪声；加速度计量测为“重力在传感器系下的投影 − 线性加速度”再加白噪声；线性加速度建模为一阶马尔可夫（衰减系数 η）。误差状态包含姿态误差、零偏误差、线性加速度误差（9 维）。
- **实验数据**：
  - **动态冲击实验（Dynamic Impact Test）**：Xsens MTI-670 IMU 安装在电机驱动的转轴上，通过连杆撞击产生冲击加速度；真值由光学编码器给出。数据在 `compare/` 中通过加载 `SIN60.mat`、`SIN60TRC.mat`（需放在 `data/Xsense__` 或指定路径）使用。
  - **外骨骼步态实验（Exoskeleton Orientation Estimation）**：自研低成本 IMU（如 IMC20948）固定于外骨骼小腿，模仿行走步态；真值由外骨骼编码器给出。采样频率 500 Hz；步态频率 f = 0.05, 0.2, 0.4, 0.6, 0.8 Hz 多组，用于考察不同强度外部加速度下的表现。数据见 `compare/IMC20948/`（如 `IMU08.mat`、`error08hz.mat` 等）。
- **数据目录**：`data/Xsense_acc/`、`data/Xsense_walk/` 等存放 Xsens 相关数据说明；`reference/` 下含 Xsens 与 IMU 修订版仿真参考脚本。

### 代码结构

```
2_CMCESKF/
├── run_CMCESKF.m                       # 统一入口：默认冲击实验 rotation_with_imp
├── algorithm/                          # 核心算法
│   ├── orientation_estimation.m        # 传统 ESKF
│   ├── orientation_estimation_mcc_1.m   # MCKF 版 ESKF（单一 σ）
│   ├── orientation_estimation_mcc_2.m  # CMC-ESKF（高斯通道 σ_inf，加速度通道 σ）
│   ├── orientation_estimation_mcc_2_icm.m  # CMC-ESKF（ICM 等变体）
│   ├── orientation_estimation_icm.m     # ESKF（ICM 相关）
│   └── madgwick_algorithm_matlab/      # Madgwick 梯度下降法 (GD)
├── compare/                            # 对比实验入口
│   ├── rotation_with_imp.m             # 冲击实验：GD / ESKF / MCKF / CMC-ESKF，与编码器对比
│   ├── linear_motion.m                 # 线性运动场景对比
│   ├── imp_ext_sim.m                   # 冲击/外部加速度仿真
│   └── IMC20948/                       # 外骨骼步态多频率实验
│       ├── parameter_tune08.m          # f=0.8 Hz 等（需 IMU08.mat, error08hz.mat）
│       ├── parameter_tune04.m, ...     # 其他步态频率
│       ├── errorDisplay.m, data_process.m
├── reference/                          # 参考与仿真
│   ├── Xsens_*.m, Xsense_*.m           # Xsens 数据相关脚本
│   └── IMU_Revision_matlab/            # CMCKF/MCKF/KF 等线性模型参考
├── norm_CIM/                           # 相关熵诱导度量 (CIM) 与范数图示
│   ├── norm_plot.m, pnorm.m
└── data/                               # 数据说明或路径
    ├── Xsense_acc/, Xsense_walk/       # 含 readme 说明
```

- **CMC-ESKF 要点**：对应论文 Algorithm 2；过程核带宽设为 σ_p = [σ_inf 对姿态与零偏, σ 对线性加速度]，量测核取 σ_r = σ_inf，从而仅对“加速度误差”通道施加相关熵权重（Λ_p 中前 6 维为 1，后 3 维为 0；˜M_p 中对应 Υ = diag(G_σ(e_p,a))），量测端保持 ˜R_z = R_z。

### 运行

- **环境**：MATLAB 2023a，需 **Robotics System Toolbox**（或兼容工具箱）以使用 `quaternion`、`eulerd` 等函数。
- **推荐入口**：打开 `2_CMCESKF`，运行 `run_CMCESKF`（默认冲击实验）。
- **动态冲击实验**：在 `2_CMCESKF/compare` 下将 Xsens 数据（如 `SIN60.mat`、`SIN60TRC.mat`）放到 `../data/Xsense__` 或修改 `addpath` 与 `load` 路径后，运行 `rotation_with_imp`。脚本会绘制陀螺/加速度计曲线、姿态与编码器对比、GD/ESKF/CMC-ESKF 角度误差及 RMSE、最大误差。
- **外骨骼步态实验**：在 `2_CMCESKF/compare/IMC20948` 下准备对应频率的 IMU 与误差数据（如 `IMU08.mat`、`error08hz.mat`），运行 `parameter_tune08`（或 `parameter_tune04`、`parameter_tune06` 等）。脚本比较 ESKF、CMC-ESKF（及可选 GD 等），输出姿态误差与统计指标。
- **算法单独调用**：在已准备好 `acc`、`gyro`、采样率 `fs` 的前提下，可调用 `orientation_estimation(acc,gyro,fs,times_acc,nv_init)`（ESKF）、`orientation_estimation_mcc_2(acc,gyro,fs,times_ACC_cov,nv_init,sigma)`（CMC-ESKF）等，返回包含四元数等字段的结构体，用于与真值比较。

## 3 Bias–Variance Trade-off of Disturbance Observers

本部分代码对应论文 *Bias-Variance Trade-off in Kalman Filter-Based Disturbance Observers*（MKCDOB-IMM），研究 **卡尔曼滤波扰动观测器（KF-DOB）** 在扰动模型不完备时的 **偏差-方差权衡**。SISE 在任意扰动模型下为无偏最小方差估计，但输出往往噪声大；KF-DOB 在扰动模型准确时为最优，输出平滑，但模型失配时会产生偏差。论文证明：当扰动噪声协方差 D → ∞ 时，KF-DOB 与 SISE 等价（Theorem 5、Corollary 2）；在阶跃类扰动下，增大 D 可加快偏差收敛，但会放大稳态误差协方差，反之亦然（Theorem 3）。为缓解该困境，提出 **MKCKF-DOB**（多核相关熵，对扰动通道使用有限核带宽实现“自适应”扰动协方差）与 **IMMKF-DOB**（交互多模型，多扰动协方差切换融合）。

### 数据介绍

- **系统模型**：线性离散系统 x_k = F_k x_{k−1} + G_k d_{k−1} + w_k，y_k = H_k x_k + v_k；扰动 d_k 可视为状态增广后由 KF 估计。
- **仿真示例**：
  - **车辆跟踪（Vehicle Tracking）**：状态 [p, v]'，量测 [p, v]'；扰动为阶跃信号 + 白噪声；D_nom=0.5，D = exp(η)D*，η 从 0 到 20 考察偏差-方差；对应论文 Fig. 1–5、Table 2。
  - **1-DOF 扭转系统（1-DOF Torsion）**：电机-负载扭转系统，状态含电机/负载角度与角速度；扰动为未知扭转负载 τ_l；在 k ∈ [400,600] 施加阶跃扰动；需 `sys.mat` 存放离散化后的 Ad、Bd1、Bd2、Cd。
  - **1-DOF 机械臂（1-DOF Manipulator）**：状态 [d, θ̇, θ]'，量测为角度；期望 θ_d = 15 sin(0.4πkT)，PD+前馈控制；扰动在 k ∈ [400,600] 为 50 Nm 阶跃；对应论文 Fig. 7。
  - **外骨骼实验（Exoskeleton）**：实际外骨骼数据，`dob_comparisons_01hz.m` 等。
- **扰动设置**：阶跃 + 白噪声 d_k = Σ α_i χ_{A_i}(k) + w_{d,k}；NKF-DOB 不考虑扰动动态，KF-DOB 假设 d_k = d_{k−1} + w_{d,k}。

### 代码结构

```
3_BiasVariance_Tradeoff/
├── run_BiasVariance_Tradeoff.m                          # 统一入口：默认车辆跟踪 Performance_comparison
├── README.md
├── Demo_Code_Tracking/                         # 车辆跟踪
│   ├── Bias_variance_effect.m                  # 偏差-方差可视化（100 次 MC，不同 η）
│   ├── SISE_NKFDOB_KFDOB_Asymptotic.m         # SISE / NKF-DOB / KF-DOB 等价性（D→∞）
│   ├── Performance_comparison.m                # SISE / KF-DOB / MKCKF-DOB / IMMKF-DOB 对比
│   ├── AKF_bias_variance_tradeoff.m            # KF 偏差-方差（不同 η）分析
│   ├── src/                                    # 核心算法
│   │   ├── kf_sise_forward.m                   # SISE 前向
│   │   ├── nkf_forward.m                       # NKF-DOB（无扰动动态）
│   │   ├── kf_dob_forward.m                    # KF-DOB
│   │   ├── kf_dob_forward_imm.m                # IMMKF-DOB
│   │   ├── mkc_dob_forward.m                   # MKCKF-DOB
│   │   ├── kf_forward.m                        # 普通 KF
│   │   └── measurement_generation.m            # 量测与真实轨迹生成
│   └── src_rmse/                               # RMSE 统计用脚本
├── Demo_Code_1DOF_Torsion/                     # 1-DOF 扭转系统
│   ├── performance_comparison_1DOF_torsion.m   # KF-DOB / MKCKF-DOB / IMMKF-DOB 对比
│   ├── performance_comparison_1DOF_torsion_rmse.m
│   ├── system_dynamic_construction.m           # 系统离散化与 sys.mat 生成
│   └── src/
│       ├── kf_dob_forward.m, kf_dob_forward_imm.m, mkc_dob_forward.m
│       └── measurement_generation.m
├── Demo_Code_1DOF_Manipulator/                 # 1-DOF 机械臂
│   ├── KFDOB_1DOF_manipulator.m                # KF-DOB 单跑
│   ├── MKCKFDOB_1DOF_manipulator.m             # MKCKF-DOB 单跑
│   ├── IMMKFDOB_1DOF_manipulator.m             # IMMKF-DOB 单跑
│   ├── performance_comparsion.m                # 三者对比
│   └── src/
│       ├── systemDynamic.m                     # 真实系统动力学（含阶跃扰动）
│       └── ...
└── Demo_Code_Exoskeleton/                      # 外骨骼实验
    ├── dob_comparisons_01hz.m
    ├── native_disturbance_observer.m
    └── DataStoreSISE/
```

- **MKCKF-DOB 要点**：扰动通道取有限 σ_d，状态与量测取 σ_x、σ_r→∞；等价于对扰动子块施加“自适应”膨胀，大误差时权重降低；建议 σ_d 从大往小调以避免发散。
- **IMMKF-DOB 要点**：多模型对应不同 Q_{d,j}；模型 1 取小 Q_d（平滑），模型 2 取大 Q_d（快速跟踪）；马尔可夫转移矩阵 P 控制切换；典型 P = [0.98 0.02; 0.5 0.5]。

### 运行

- **环境**：MATLAB 2023a，无额外工具箱依赖。
- **推荐入口**：打开 `3_BiasVariance_Tradeoff`，运行 `run_BiasVariance_Tradeoff`（默认车辆跟踪四算法对比）。
- **车辆跟踪**：进入 `Demo_Code_Tracking`，运行 `Bias_variance_effect`（偏差-方差曲线）、`SISE_NKFDOB_KFDOB_Asymptotic`（D→∞ 等价性）、`Performance_comparison`（四算法对比）；`measurement_generation` 自动生成阶跃扰动与量测。
- **1-DOF 扭转**：先运行 `system_dynamic_construction` 生成 `sys.mat`（若缺失），再运行 `performance_comparison_1DOF_torsion`；扰动在 4–6 s 施加。
- **1-DOF 机械臂**：运行 `KFDOB_1DOF_manipulator`、`MKCKFDOB_1DOF_manipulator`、`IMMKFDOB_1DOF_manipulator` 单跑，或 `performance_comparsion` 对比；MKCKF-DOB 典型 σ_p = [1.5, 10^8, 10^8]'，IMMKF-DOB 典型 D1 = D*、D2 = exp(4)D*。
- **外骨骼**：运行 `dob_comparisons_01hz` 等，需准备 `DataStoreSISE` 中数据。
- **参数建议**：MKCKF-DOB 核带宽从大到小调；IMMKF-DOB 至少两模型，一小一大 Q_d；更多细节与代码见论文提到的 GitHub 仓库。

## 4 MKMCKF-OE

本部分代码对应论文 *Multi-kernel Maximum Correntropy Kalman Filter for Orientation Estimation*（MKMCKF-OE），针对 **IMU 姿态估计** 场景（陀螺仪 + 加速度计 + 磁力计），利用多核最大相关熵卡尔曼滤波同时抑制 **外部加速度扰动** 与 **磁干扰**，并通过 **贝叶斯优化（Bayesian Optimization, BO）** 自动搜索最优核带宽，使得在无扰动时性能接近传统 ESKF，有扰动时又具备很强的鲁棒性。

### 数据介绍

- **传感器与状态**：
  - 传感器：三轴陀螺仪、三轴加速度计、三轴磁力计。
  - 状态采用误差状态建模，包含：姿态误差、陀螺零偏误差、外部加速度误差、磁扰动误差，共 12 维，对应论文中的误差状态 `x_ε`（\( \theta_\varepsilon, b_\varepsilon, a_\varepsilon, d_\varepsilon \) 四块）。
- **实验设计（对应论文 Table I）**：
  - **线性运动（linear motion）**：IMU 沿直线导轨往复移动，产生加速度扰动 Ad；以无扰动静止时的平均姿态作为真值。
  - **旋转（rotation）**：IMU 固定在外骨骼小腿/摆杆上，以不同步态频率 \( f \) 摆动；外部加速度强度随 \( f \) 增大。
  - **磁扰动（magnetic disturbance, Md）**：通过铁钳靠近 IMU 制造局部磁场畸变，重点影响 yaw 轴。
  - 共 12 组实验：包含无扰动、有 Ad、有 Md、Ad+Md 同时存在等多种组合；其中 1–5 组用作训练集（BO 调参），6–12 组用作测试集（算法对比），论文中的 Table I、II、III 即基于这套数据统计 RMSE。
- **数据文件（本工程部分）**：
  - `4_MKMCKF_OE/data100Hz/` 中提供典型步态数据文件，例如：
    - `gait_02_100hz.mat`：含 `IMU.Acceleration / Gyroscope / Magnetic / fs` 等字段，用于有外部加速度但磁干扰较弱/无的场景。
    - `gait_02_mag_100hz.mat`：在上面的基础上叠加明显磁干扰。
  - 真值（编码器角度等）和用于 BO 训练的完整 12 组实验，在作者公开仓库中给出；当前目录主要用于复现实验中的 **算法对比趋势和 RMSE 级别**。

### 代码结构

```text
4_MKMCKF_OE/
├── run_MKMCKF_OE.m                  # 统一入口：弱/无磁干扰对比
├── run_MKMCKF_OE_mag.m              # 统一入口：显著磁干扰对比
├── AHRS_compare_rot2.m              # 步态场景：GD / ESKF / MKMCKF-OE 对比（弱/无磁干扰）
├── AHRS_compare_rot2_mag.m          # 步态场景：GD / ESKF / MKMCKF-OE 对比（显著磁干扰）
├── README.md                        # 英文简要说明与论文引用
├── readme.txt                       # 其他补充说明
├── MKMCKF-OE/                       # 多核最大相关熵 AHRS 实现
│   └── orientation_estimation_ahrs_mkmc_fun_.m   # MKMCKF-OE 主函数（误差状态 + MKMCKF + 多核带宽）
├── ESKF/                            # 误差状态卡尔曼滤波 (ESKF) 基线
│   └── orientation_estimation_ahrs_fun.m         # 传统 ESKF AHRS 实现
├── madgwick_algorithm_matlab/       # Madgwick 梯度下降 (GD) 参考实现
│   ├── @MadgwickAHRS/MadgwickAHRS.m
│   ├── @MahonyAHRS/MahonyAHRS.m
│   ├── quaternion_library/          # 四元数与欧拉角转换工具
│   └── ExampleScript.m, gradient_example*.m
└── data100Hz/
    ├── gait_02_100hz.mat            # 典型步态数据（弱/无磁干扰）
    ├── gait_02_mag_100hz.mat        # 典型步态 + 磁干扰数据
    └── data_processing*.m           # 从 data/ 下采样并保存至 data100Hz 的预处理脚本
```

### 运行

- **环境**：MATLAB 2023a，需 **Robotics System Toolbox**。
- **推荐入口**：打开 `4_MKMCKF_OE`，运行 `run_MKMCKF_OE`（弱/无磁）或 `run_MKMCKF_OE_mag`（显著磁干扰）。
- **底层脚本**：也可直接运行 `AHRS_compare_rot2` / `AHRS_compare_rot2_mag`。

## 5 CGD / CDOE

本部分代码对应论文 *Multi-kernel Correntropy-based Orientation Estimation of IMUs: Gradient Descent Methods*（CGD/CDOE），将 **多核相关熵损失（MKCL）** 替换传统 **最小二乘（LS）** 准则，在 **梯度下降（GD）** 与 **解耦姿态估计（DOE）** 框架下实现 IMU 姿态估计。传统 GD、DOE 基于 LS 推导，对加速度计与磁力计的重尾噪声（由外部加速度、磁干扰引起）敏感；MKCL 在 MLE 框架下对应一类重尾分布，其影响函数具有“随误差增大而趋零”的 redescending 性质，可有效抑制扰动。CGD 与 CDOE 在保持 GD、DOE 低计算量的同时，显著提升鲁棒性。

### 数据介绍

- **传感器模型**：陀螺仪、加速度计、磁力计；加速度计受外部加速度 S a_k 污染，磁力计受磁干扰 S d_k 污染，二者使 v_A,k、v_M,k 呈重尾分布。
- **实验设计**：
  - **Xsens MTI-670 实验**：采样 400 Hz；运动分为平移（T）与平移+旋转（T&R）；扰动包括 Ad（外部加速度）、Md（磁干扰）。实验 1：T，Ad 或 Md；实验 2：T&R，f=0.1 Hz，几乎无扰动；实验 3：T&R，f=0.5 Hz，Ad；实验 4：T&R，f=0.1 Hz，Md；实验 5：T&R，f=0.5 Hz，Ad 与 Md 同时存在。
  - **低成本 IMU 步态实验**：ICM20948 + STM32F405，固定于鞋上；真值由 Vicon 动捕给出。4 组测试：直行/转弯、有/无铁板（磁干扰）。
- **核带宽**：加速度通道 σ_a，磁力通道 σ_m；无扰实验中残差标准差为 d_a、d_m 时，可取 σ_a=2d_a、σ_m=2d_m。论文中 CGD 典型值 [σ_a, σ_m] = [0.02, 0.01]，CDOE 典型值 [0.05, 0.04]。

### 代码结构

```
5_CGD_CDOE/
├── run_CGD_CDOE.m                        # 统一入口：调用 exp_5_comparison
├── exp_5_comparison.m               # 实验 5 对比入口：加载 gait_0.5_magd.mat，运行并比较 ESKF/MKMC/GD/CGD/DOE/CDOE
├── README.md, readme.txt
├── CGD/                             # 多核相关熵梯度下降 (CGD)
│   ├── @ShileiLiAHRS/ShileiLiAHRS.m # CGD 实现（MKCL 替代 LS，含 Sigma_g/Sigma_m）
│   ├── gradient_example.m, gradient_example_noise.m
│   ├── ExampleScript.m
│   └── quaternion_library/          # 四元数运算
├── CDOE/                            # 多核相关熵解耦姿态估计 (CDOE)
│   └── EMDI_C.m                     # CDOE 实现（Sigma_acc, Sigma_mag 为核带宽）
├── DOE/                             # 传统解耦姿态估计 (DOE)
│   └── EMDI.m                       # DOE 基线
├── GD/                              # 传统梯度下降 (Madgwick)
│   ├── @MadgwickAHRS/, @MahonyAHRS/
│   ├── gradient_example.m, gradient_example_noise.m
│   └── quaternion_library/
├── ESKF/                            # 误差状态卡尔曼滤波
│   ├── orientation_estimation_ahrs_fun.m
│   ├── orientation_estimation_ahrs_fun_xsens.m
│   └── orientation_estimation_ahrs_fun_gn.m
├── MKMCKF-OE/                       # 多核最大相关熵 KF 姿态估计（对比用）
│   └── orientation_estimation_ahrs_mkmc_fun_xsens.m
└── Quaternions/                     # 公共四元数库
    └── rotMat2quatern.m, quatern2euler.m, ...
```

- **CGD 要点**：在 GD 的梯度更新中引入对角衰减矩阵 W = diag[G_σ_i(E_i)]，大误差通道权重趋零；核带宽 σ_a、σ_m 控制鲁棒程度。
- **CDOE 要点**：在 DOE 的修正角 α_ca、α_cm 中引入 MKCL，α_ca = k_a·G_σ_a(α_err,a)·α_err,a，磁力计仅影响航向，保留 DOE 的解耦特性。

### 运行

- **环境**：MATLAB 2023a，需 **Robotics System Toolbox**（或兼容）以使用 `quaternion`、`eulerd`。
- **推荐入口**：打开 `5_CGD_CDOE`，运行 `run_CGD_CDOE`（内部调用 `exp_5_comparison`）。
- **实验 5 对比**：将 `gait_0.5_magd.mat` 放在 `5_CGD_CDOE` 目录下（或修改 `load` 路径），运行 `exp_5_comparison`。脚本会依次运行 ESKF、MKMCKF-OE、Madgwick GD、CGD、DOE、CDOE，绘制原始 IMU 曲线、各算法欧拉角误差对比、RMSE/ME 等，对应论文 Table II 中实验 5 的结果。
- **单独调用 CGD**：`AHRS = ShileiLiAHRS('SamplePeriod', 1/fs, 'Beta', λ, 'Sigma_g', σ_a, 'Sigma_m', σ_m)`，在循环中 `AHRS.Update(Gyro, Acc, Mag)`，从 `AHRS.Quaternion` 取四元数。
- **单独调用 CDOE**：`out = EMDI_C(Acc, Gyr, Mag, sample_freq, TauAcc, TauMag, Zeta, accRating, Sigma_acc, Sigma_mag)`，返回四元数等。
- **算法复杂度**：CGD、CDOE 计算量远低于 ESKF、MKMCKF（论文 Table V：STM32 上 CGD ~0.059 ms、CDOE ~0.080 ms，ESKF ~2.5 ms、MKMC ~3.5 ms），适合低成本微处理器。

## 6 MKMCKF for 6D Foot Motion Tracking

本部分代码对应论文 *Multi-Kernel Correntropy Smoother for 6D Foot Motion Tracking with Inertial Sensors*（MKCRTS/MKCERTS），针对**足部 6D 运动跟踪**（姿态 + 轨迹）场景，提出**多核相关熵 RTS 平滑器**以抑制外部加速度与磁干扰，并设计带**速度约束（ZUPT）**与**位置约束（loop closure、交叉点）**的前向-后向 Kalman 平滑器以抑制位置漂移。足部 IMU 的加速度计、磁力计受步态与室内磁场影响呈重尾噪声，传统 RTS 基于高斯假设性能退化；MKCL 在 MLE 框架下对应重尾分布，提升鲁棒性。论文证明：引入单次 loop closure（起点=终点）可将最大位置误差协方差降至约原先的 1/4；多交叉点可进一步降低不确定性。

### 数据介绍

- **传感器模型**：陀螺仪（近似白噪声）、加速度计（受载体加速度 S a_k 污染，重尾）、磁力计（受磁干扰 S d_k 污染，重尾）；IMU 动力学见论文附录 VII-A。
- **实验设置**：
  - **动捕实验（Motion Capture Lab）**：Xsens MTi-670 固定于足部；Vicon 动捕提供姿态与位置真值；三组路线：楼梯环（stair loop，钢制楼梯磁干扰强）、矩形环（rectangle loop）、八字环（eight-shape loop），对应论文 Table II；受试者回到起点以形成 loop closure。
  - **室外长距离实验**：225 s 步态，在标准房间内；地面贴磁条作为交叉点地标，磁力计检测是否踩到交叉点 M；6 圈矩形路线，每圈经交叉点，对应论文 Fig. 6、11。
- **数据文件**：
  - `Data/` 下 `SQUARE_S2.mat`、`IMU_SQUARE_S2.mat`：矩形/方形路线 IMU 与动捕数据，含 `IMU.Acceleration/Gyroscope/Magnetic/fs`、`imuMC.Euler` 等。
  - `Square_walking/`、`Stair_walking/`、`Stair_slope_walking/`、`Stair_outdoor/` 下 `data/` 中 Xsens 原始 txt 经 `read_data_from_MTI.m`、`xsens_data_handle.m` 读取。
- **ZUPT 检测**：基于陀螺模与自由加速度模的阈值法识别 stance 相（脚静止），对应论文附录 VII-G。

### 代码结构

```
6_MKMCKF_6D_Foot/
├── run_MKMCKF_6D_Foot.m                   # 统一入口：默认 Square_walking_OPC/walking_square
├── Square_walking_OPC/                    # 矩形环（动捕真值，loop closure）
│   ├── walking_square.m                   # 主入口：姿态(EKS/MKCERTS/ESKF/GD/DOE) + 轨迹(ZUPT+position fusion)
│   ├── gyroscope_norm.m                   # 步态分段与 ZUPT 时刻
│   ├── velocity_estimation.m              # 前向-后向速度平滑（ZUPT：v1=vN=0）
│   ├── position_estimation.m              # 前向位置积分
│   ├── position_estimation_b.m            # 后向位置积分
│   ├── position_fusion.m                  # 前后向位置融合（Lemma 3）
│   ├── constrains.m                       # 四元数约束（用于优化）
│   └── nonlinear_func.m
├── Square_walking/                        # 矩形环（双足）入口
│   ├── square_walking_rfoot_lfoot.m
│   └── data/                              # xsens_data_handle, read_data_from_MTI, MT_*.txt
├── Stair_walking/                         # 楼梯环
│   ├── stair_walking_rfoot_lfoot.m
│   └── velocity_estimation.m, position_*.m
├── Stair_slope_walking/                   # 楼梯+坡道
│   ├── stair_slope_walking_rfoot_lfoot.m
│   └── data/                              # MT_*_stair_slope_*.txt
├── Stair_outdoor/                         # 室外交叉点约束
│   ├── stair_walking_pilot_s3_intersection_rfoot.m    # 单足+交叉点
│   ├── stair_walking_pilot_s3_intersection_rfoot_lfoot.m
│   ├── stair_walking_pilot_s3_intersection_shift.m
│   ├── position_estimation_half.m, position_estimation_b_half.m  # 分段位置估计
│   └── gyroscope_norm_loop.m, gyroscope_norm_r.m
├── Orientation/                           # 姿态估计算法
│   ├── SAB/
│   │   ├── SAB_New_MKMC.m                 # MKCERTS 前向：MKCL-EKF 姿态估计（σa, σm）
│   │   └── SAB_New_MKMCS.m                # MKCERTS 后向：RTS 平滑
│   ├── ESKF/                              # 传统 ESKF
│   ├── MKMCKF-OE/                         # 多核最大相关熵 AHRS（对比）
│   └── madgwick_algorithm_matlab/         # GD、DOE 等
├── Data/                                  # 公共数据（SQUARE_S2.mat, IMU_SQUARE_S2.mat 等）
├── Simulation/                            # 线性 MKCRTS 仿真
│   ├── smoother_impulsive_measurement.m   # 重尾量测下 KS vs MKCRTS 对比
│   ├── mkckf_forward.m, mkckf_backward.m  # MKCRTS 前向/后向
│   ├── kf_forward.m, kf_backward.m
│   └── ckf_forward.m, ckf_backward.m
```

- **MKCERTS 要点**：`SAB_New_MKMC` 实现 MKCL 版 EKF 前向；`SAB_New_MKMCS` 实现 RTS 后向；σa、σm 可通过 EM（Algorithm 4）优化，论文典型值 σa≈1.07、σm≈0.92。
- **轨迹估计流程**：姿态 → 自由加速度 → 步态分段 → ZUPT 速度平滑（Theorem 2）→ 前向/后向位置积分 → 位置融合（式 43–44）；若有交叉点，按 Theorem 3 与分段策略估计 M 并融合。

### 运行

- **环境**：MATLAB 2023a，需 **Robotics System Toolbox**（`quaternion`、`eulerd`）。
- **推荐入口**：打开 `6_MKMCKF_6D_Foot`，运行 `run_MKMCKF_6D_Foot`（默认动捕矩形环）。
- **动捕矩形环**：将 `SQUARE_S2.mat`、`IMU_SQUARE_S2.mat` 放在 `Data/`（或修改 `addpath`/`load` 路径），进入 `Square_walking_OPC`，运行 `walking_square`。脚本会依次运行 ESKF、GD、DOE、MKMCKF、EKS、MKCERTS（CEK smoother），绘制姿态误差、步幅误差、全局轨迹、误差率等，对应论文 Table III–V。
- **双足/楼梯/坡道**：进入 `Square_walking`、`Stair_walking` 或 `Stair_slope_walking`，运行对应 `*_rfoot_lfoot.m`；需准备左右足 IMU 数据与动捕真值。
- **室外交叉点**：进入 `Stair_outdoor`，运行 `stair_walking_pilot_s3_intersection_rfoot`（或 `_rfoot_lfoot`）；磁条交叉点通过磁力计模阈值（如 80 μT）检测。
- **线性 MKCRTS 仿真**：进入 `Simulation`，运行 `smoother_impulsive_measurement`，复现论文 Table I 与 Fig. 4（核带宽优化前后对比）。
- **局限**：算法非实时，需整段数据；要求受试者回到起点或踩指定交叉点；更多实验与代码见论文提到的 GitHub 仓库。

## 7 GMKMCKF

本部分代码对应论文 *Generalized Multi-kernel Maximum Correntropy Kalman Filter for Disturbance Estimation*（GMKMCKF），将多核最大相关熵卡尔曼滤波扩展至**广义高斯核（GGD）**，用于**扰动观测器（DOB）**设计。扰动通道通常因建模失配呈现重尾噪声，传统 KF-DOB 基于 MSE 准则在 Gaussian 假设下最优，但难以有效抑制重尾噪声；GMKMCKF 通过对不同通道设置不同核带宽与形状参数 α，在无扰动时接近 KF 性能，有扰动时显著提升鲁棒性。

### 数据介绍

- **系统模型**：单自由度机械臂角跟踪，经反馈线性化后离散化为式 (40)。状态 x_k = [d_k, θ̇_k, θ_k]'（扰动、角速度、角度）；量测为角度 y_k = C x_k + v_k；扰动假设 d_{k+1} = d_k + w_{d,k}，名义模型为恒值扰动。
- **仿真设置**：
  - 采样周期 T = 0.01 s，仿真时长 10 s（1000 步）；期望角度 θ_d,k = 15 sin(0.4πkT)。
  - **阶跃扰动**：在 k ∈ [400, 600] 施加 d = 50 Nm（或 40 Nm，由 `disturbanceGenerator.m` 设定），其余时刻 d = 0。
  - **噪声设置**：分为两种情形——① Laplace 分布（重尾）：w_1,k～L(0, 0.1√2/2)，w_2,k、w_3,k、v_k～L(0, 0.01√2/2)；② Gaussian 分布：w_1,k～N(0, 0.01)，w_2,k、w_3,k、v_k～N(0, 0.0001)。扰动通道 w_1,k 对应建模失配，实际为重尾。
- **对比算法**：KF-DOB、ESO、MCKF、GMKMCKF（α=1.6 与 α=2 两种）、PF（N=1000，systematic resample）；100 次 Monte Carlo 统计 RMSE 与耗时。

### 代码结构

```
7_GMKMCKF/
├── run_GMKMCKF.m                     # 统一入口：Laplace 噪声对比图
├── run_GMKMCKF_Gaussian.m            # 统一入口：Gaussian 噪声对比图
├── Laplace_Dis_control/              # 名义噪声为 Laplace 分布
│   ├── comparison.m                  # 加载各算法误差并绘制对比图
│   ├── KF_DOB.m                      # 传统 KF-DOB
│   ├── ESO_DOB.m                     # 扩张状态观测器 (ESO)
│   ├── MCKF_DOB.m                    # 最大相关熵 KF-DOB (单一核)
│   ├── MKKF_DOB.m                    # GMKMCKF1（α=1.6，广义核）
│   ├── MKKF_DOB1.m                   # GMKMCKF2（α=2，广义核退化为高斯核）
│   ├── PF_DOB.m                      # 粒子滤波 DOB
│   ├── systemDynamic.m               # 真实系统动力学（含 Laplace 噪声）
│   ├── disturbanceGenerator.m        # 阶跃扰动生成
│   └── distribution_plot.m           # 噪声分布图示
├── Disturbance_G_control/            # 名义噪声为 Gaussian 分布
│   ├── comparison.m                  # 同上，Gaussian 情形对比
│   ├── KF_DOB.m, ESO_DOB.m, MCKF_DOB.m, MKKF_DOB.m, MKKF_DOB1.m, PF_DOB.m
│   ├── systemDynamic.m               # 真实系统（Gaussian 噪声）
│   ├── disturbanceGenerator.m
│   ├── MKKF_parameter_influence.m    # GMKMCKF 参数 α、β_1 敏感性分析
│   └── MKKF_adaptive_kb.m, ko_value_mat.m
└── properties/                       # 广义多核相关熵与 GL 性质验证
    ├── Influence_function.m          # 影响函数图示（GL vs LMP）
    ├── influence_function_gaussian_kernel.m, influence_function_gaussian_kernel_icra.m
    ├── GL_induced_PDF.m              # GL 诱导的噪声分布
    ├── pdf_plot.m, pdf_estimation_*.m # PDF 与混合模型估计
    ├── norm_plot_GGD_shape.m         # GGD 形状参数 α 与等高线
    └── mixtureModelNoise/            # ε 污染混合模型相关
        └── distribution_plot.m, mvlaprnd.m
```

- **GMKMCKF 要点**：核函数为广义高斯 κ(x,y) = exp(-|e/β|^α)，对应论文式 (6)；g_C(e_i) = |e_i|^{α-2} exp(-β_i^{-α}|e_i|^α) 构成对角权重 M_p、M_r。扰动通道取 β_1 = 1，其余取 β_2 = β_3 = β_4 = 10^8（近似 ℓ_2）；α = 1.6 适合 Laplace 名义噪声，α = 2 适合 Gaussian。

### 运行

- **环境**：MATLAB 2023a，无额外工具箱依赖；`mvlaprnd.m` 用于生成多元 Laplace 随机数。
- **推荐入口**：打开 `7_GMKMCKF`，运行 `run_GMKMCKF`（Laplace）或 `run_GMKMCKF_Gaussian`（Gaussian）。若缺少 `*_error.mat`，需先在对应子目录运行各 DOB 脚本。
- **Laplace 噪声情形**：进入 `7_GMKMCKF/Laplace_Dis_control`，依次运行 `KF_DOB`、`ESO_DOB`、`MCKF_DOB`、`MKKF_DOB`、`MKKF_DOB1`、`PF_DOB`（各脚本将误差保存为 `*_error.mat`），再运行 `comparison` 绘制扰动估计误差、角速度误差、角度误差及跟踪误差对比曲线。
- **Gaussian 噪声情形**：进入 `7_GMKMCKF/Disturbance_G_control`，同样先运行各 DOB 脚本，再运行 `comparison`。
- **参数敏感性**：在 `Disturbance_G_control` 下运行 `MKKF_parameter_influence` 可复现论文 Fig. 7（不同 α、β_1 下的扰动 RMSE）。
- **性质验证**：`properties/` 下脚本用于绘制影响函数、GL 诱导 PDF、等高线等，可单独运行以理解 GMKC 与 GL 的性质。

## 8 Improved EKF-DOB

本部分代码对应论文 *Improved Extended Kalman Filter-Based Disturbance Observers for Exoskeletons*（EKF-DOB-TIE），将第 7 节的 **偏差-方差权衡** 扩展至 **非线性 EKF-DOB**，针对 **外骨骼** 姿态跟踪场景。外骨骼动力学为 Euler-Lagrange 形式 M(θ)θ̈ + C(θ,θ̇)θ̇ + N(θ) = τ + d；扰动 d 来自未建模摩擦、未知负载与人机交互力。论文证明：在二自由度（前馈+反馈+扰动补偿）控制结构下，误差不变集半径由 lumped 扰动误差上界决定（Corollary 1）；EKF-DOB 在固定扰动协方差下存在与 KF-DOB 相同的偏差-方差冲突。提出 **IMMEKF-DOB**（多扰动协方差切换）与 **MKCEKF-DOB**（多核相关熵，对扰动通道“自适应”协方差），在时变交互力场景下相对 EKF-DOB 分别实现髋关节误差降低 36.3% 与 16.2%、膝关节 46.3% 与 24.4%。

### 数据介绍

- **系统模型**：外骨骼双连杆腿 M(θ)θ̈ + C(θ,θ̇)θ̇ + N(θ) = τ + d；增广状态 x = [d^T, θ^T, θ̇^T]^T ∈ R^6；离散化后 x_k = f(x_{k−1}) + w_k，y_k = g(x_k) + v_k；名义扰动动态 ḋ = 0。
- **仿真**：1-DOF 机械臂，θ_d = 10 sin(0.4πkT)；扰动为库伦+粘性摩擦 d = 20 sign(θ̇) + 0.5 θ̇ + w_{d,k}；Q = diag(η Q_d, Q_s)，η 从 exp(0) 到 exp(40) 考察偏差-方差；对应论文 Fig. 3、4、Table I。
- **外骨骼实验**：
  - **未知负载**：大腿、小腿附加负载模拟人腿；指令髋/膝角度 f = 0.1–0.6 Hz；数据经 MATLAB/Simulink 实时控制采集。
  - **手推**：步态落地相施加脉冲力，模拟快变扰动。
  - **弹性带**：弹性带连接小腿与固定架，随步态拉伸产生周期性扰动。
- **数据文件**：`Demo_Code_Exoskeleton` 下需 `10hznodob.mat`、`10hzmkekf_1.mat`、`10hzimm_1.mat`、`10hzekf_1.mat`（不同 DOB 的实时运行结果）、`optimresultsLeg.mat`（两连杆参数）；`native_disturbance_observer` 根据 d = τ − M·θ̈ − C·θ̇ − N 计算 RDOB 作为参考。

### 代码结构

```
8_ImprovedEKF_DOB/
├── run_ImprovedEKF_DOB.m                           # 统一入口：默认外骨骼 dob_comparisons_01hz
├── README.md
├── Demo_Code_Exoskeleton/                      # 外骨骼实验（核心）
│   ├── dob_comparisons_01hz.m                  # 0.1 Hz 步态：加载 10hz* 数据，比较 EKF/MKCEKF/IMMEKF 扰动估计与跟踪误差
│   ├── native_disturbance_observer.m           # RDOB：d = τ − M·ddq − C·dq − G，需 optimresultsLeg.mat
│   └── DataStoreSISE/                          # 实验数据存储
├── Demo_Code_1DOF_Manipulator/                 # 1-DOF 仿真（论文 Fig. 3）
│   ├── KFDOB_1DOF_manipulator.m                # EKF-DOB
│   ├── MKCKFDOB_1DOF_manipulator.m             # MKCEKF-DOB（σ_d=1.5）
│   ├── IMMKFDOB_1DOF_manipulator.m             # IMMEKF-DOB（Qd1, Qd2=exp(4)Qd1）
│   ├── performance_comparsion.m                # 三者对比
│   └── src/
│       └── systemDynamic.m                     # 真实系统动力学
├── Demo_Code_Tracking/                         # 车辆跟踪（同 07 结构）
│   ├── Bias_variance_effect.m, Performance_comparison.m
│   └── src/                                    # kf_dob_forward, mkc_dob_forward, kf_dob_forward_imm
├── Demo_Code_1DOF_Torsion/                     # 1-DOF 扭转（同 07 结构）
│   └── performance_comparison_1DOF_torsion.m
```

- **IMMEKF-DOB 要点**：多模型对应不同 Q_{j,d}；模型 1 取小 Q_d（平滑），模型 2 取大 Q_d（快速跟踪阶跃）；马尔可夫转移 P；论文典型 Qd1=Qd、Qd2=20Qd，P=[0.99 0.01; 0.01 0.99]。
- **MKCEKF-DOB 要点**：仅扰动通道取有限 σ_d，状态与量测 σ_s、σ_r→∞；固定点迭代实现“自适应”扰动协方差；典型 σ_d=1.5；建议从大往小调。

### 运行

- **环境**：MATLAB 2023a；外骨骼实时实验需 MATLAB/Simulink Real-Time、EtherCAT、1 kHz 控制频率。
- **推荐入口**：打开 `8_ImprovedEKF_DOB`，运行 `run_ImprovedEKF_DOB`（默认外骨骼 DOB 后处理对比）。
- **外骨骼后处理**：将 `10hznodob.mat`、`10hzmkekf_1.mat`、`10hzimm_1.mat`、`10hzekf_1.mat`、`optimresultsLeg.mat` 放在 `Demo_Code_Exoskeleton`（或修改 `load` 路径），运行 `dob_comparisons_01hz`。脚本绘制 RDOB/MKCEKF/IMMEKF/EKF 扰动估计、髋/膝跟踪误差，对应论文 Fig. 6、8。
- **1-DOF 仿真**：进入 `Demo_Code_1DOF_Manipulator`，运行 `KFDOB_1DOF_manipulator`、`MKCKFDOB_1DOF_manipulator`、`IMMKFDOB_1DOF_manipulator` 单跑，或 `performance_comparsion` 对比；复现论文 Fig. 3(b)、Table I。
- **车辆/扭转**：与第 7 节类似，进入 `Demo_Code_Tracking` 或 `Demo_Code_1DOF_Torsion` 运行对应脚本。
- **说明**：外骨骼数据来自真实实验；实时控制与数据采集在 Simulink 中完成，本仓库主要提供后处理与对比脚本；更多细节与代码见论文 GitHub：https://github.com/lsl-zsj/ImprovedEKF-DOB。

## 9 IEKF / IEKF-MKC for Quadruped State Estimation

本部分对应工程 `9_IEKF_MKC_Quadruped/`，面向四足机器人状态估计，提供仿真与真实实验数据及 IEKF / IEKF-MKC 等腿式融合算法，用于验证接触切换、滑移与磁干扰条件下的表现。整体分为三部分：`alingo_simulation`（Gazebo 仿真）、`alingo_real`（A Lingo 实机）、`go2real`（Go2 实机，含 Xsens 磁力计）。

### 数据介绍

- **传感与融合**：机体系 IMU、腿部运动学与接触力；部分数据集额外提供磁力计或 Xsens IMU/磁力计；真值来自 Gazebo 或动捕 / 标定轨迹。
- **alingo_simulation（仿真，39 组可用）**：
  - 场景：`flat_ground`（20）、`heightmap`（5）、`slope_world`（7）、`smooth_belt`（7）；无磁 33 组、有磁 6 组。
  - 无磁文件：`imu.xlsx`、`gazebo_path.xlsx`、`leg_data.xlsx`、四足端 `gazebo_*_FOOT.xlsx`；有磁额外含 `mag.xlsx`（稀疏量测，无效时刻为 NaN）。
  - 子入口：`run_iekf_mkc_no_mag.m`（IEKF-MKC）、`run_iekf_mkc_with_mag.m`（IEKF-MKC + 地磁水平投影解耦）；修改脚本开头 `dataset_path`，总览见 `数据集总览.xlsx`。
- **alingo_real（实机）**：
  - `01_no_mag_IEKF`：无磁；`imu.xlsx`、`leg_data.xlsx`、`ground_truth.xlsx`；典型轨迹如 `straight_2p3m_05-22`、`gentle_arc_3p3m_16-48`；入口 `run_IEKF_IMU_Leg_NoMag.m`。
  - `02_Xsens_mag_IEKF`：含 Xsens IMU/磁力计（约 400 Hz / 100 Hz）；额外 `xsense_imu.xlsx`、`xsense_mag.xlsx`；典型轨迹如直线、单弯、U 形回转、近矩形环；入口 `run_IEKF_IMU_Leg_XsensMag.m`。
- **go2real（Go2 实机，79 段，均含有效 Xsens IMU+磁力计）**：
  - 场景覆盖标定、圆周闭环、复合轨迹、左右转、直线、S 形、湿滑/软地、方形闭环、滑移与坡面等（`01_`–`16_`）。
  - 每段含 `imu.csv`、`leg_kinematics.csv`、`mocap_pose.csv`、`mocap_reference_pose.csv`、`xsens_imu.csv`、`xsens_mag.csv`；目录名可含时长、轨迹长度及参考 IEKF 的位置/姿态 RMSE（P/A）。
  - 子入口：`run_iekf_with_mag.m`，修改 `data_folder`；结果写入 `results/`。

### 代码结构

```
9_IEKF_MKC_Quadruped/
├── run_IEKF_MKC_Quadruped.m                    # 统一入口：默认 go2real/run_iekf_with_mag
├── alingo_simulation/                 # Gazebo 仿真（IEKF-MKC）
│   ├── README.md, 数据集总览.xlsx
│   ├── run_iekf_mkc_no_mag.m          # 无磁入口
│   ├── run_iekf_mkc_with_mag.m        # 有磁入口
│   ├── no_mag/{flat_ground,heightmap,slope_world,smooth_belt}/
│   └── with_mag/{flat_ground,slope_world,smooth_belt}/
├── alingo_real/                       # A Lingo 实机
│   ├── 01_no_mag_IEKF/
│   │   ├── run_IEKF_IMU_Leg_NoMag.m
│   │   └── datasets/
│   └── 02_Xsens_mag_IEKF/
│       ├── run_IEKF_IMU_Leg_XsensMag.m
│       └── datasets/
└── go2real/                           # Go2 实机（有磁 IEKF）
    ├── README.md
    ├── run_iekf_with_mag.m
    ├── 01_calibration_low_dynamic/ … 16_slope/
    └── results/
```

### 运行

- **环境**：MATLAB R2022a / 2023a；无额外工具箱依赖。
- **推荐入口**：打开 `9_IEKF_MKC_Quadruped`，运行 `run_IEKF_MKC_Quadruped`（默认 Go2 有磁 IEKF；请先在 `go2real/run_iekf_with_mag.m` 中设置有效 `data_folder`）。
- **仿真**：进入 `alingo_simulation`，按 `数据集总览.xlsx` 选择路径，修改并运行 `run_iekf_mkc_no_mag` 或 `run_iekf_mkc_with_mag`。
- **A Lingo 实机**：进入 `01_no_mag_IEKF` 或 `02_Xsens_mag_IEKF`，修改 `dataset_path` 后运行对应脚本；结果写入旁侧 `validation_results`，勿写回 `datasets`。
- **Go2 实机**：打开 `go2real/run_iekf_with_mag.m`，将 `data_folder` 指向任一场景下的数据段目录后运行；结果自动保存到 `results/<数据段名>/`。
- **注意**：腿序号约定（如 Go2 原始 `FL,RL,FR,RR` 在 IEKF 内重排为 `FL,FR,RL,RR`）、坐标系与四元数约定以各子目录 README 为准；稀疏磁力计无效时刻应保持 NaN。
