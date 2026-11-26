# A Lingo Quadruped Simulation Dataset

这是面向第一次使用者的精简共享目录，共包含 **39 个已用对应 MATLAB 算法完整运行通过的数据集**：

- `flat_ground`：20 个
- `heightmap`：5 个
- `slope_world`：7 个
- `smooth_belt`：7 个
- 无磁力计：33 个
- 有磁力计：6 个

`flat ground\0.2\1.8` 虽然代码可以运行，但位置 RMSE 约为 1096.65 m，结果严重发散，已按要求排除。

## 第一次使用

1. 打开 `数据集总览.xlsx`，按传感器类型、场景、运动轨迹和速度选择数据集。
2. 复制表格中的“共享路径”。
3. 打开对应 MATLAB 入口，只修改文件前几行的 `dataset_path`：
   - 无 `mag.xlsx`：`run_iekf_mkc_no_mag.m`
   - 有 `mag.xlsx`：`run_iekf_mkc_with_mag.m`
4. 在 MATLAB R2022a 中运行，在命令窗口和图形窗口查看估计指标与轨迹。

## 两个算法入口

### `run_iekf_mkc_no_mag.m`

- 原始算法：`iekf_mkc.m`
- 算法类型：IEKF-MKC（Invariant EKF + 多核相关熵鲁棒足端更新）
- 使用数据：IMU、腿部运动学与接触、Gazebo 真值
- 不读取磁力计数据

### `run_iekf_mkc_with_mag.m`

- 原始算法：`iekf_mkc_mag_decouple_terrain.m`
- 算法类型：IEKF-MKC + 地磁水平投影解耦更新
- 在无磁版本数据基础上额外读取 `mag.xlsx`
- `use_estimated_ground_normal=true`，已启用在线 PCA 地面法向估计
- 该仿真验证版本默认使用 Gazebo 足端真值速度参与预测，并使用 GT 姿态与前 20 个有效磁样本标定导航系地磁参考，不应直接视为完全在线的实机算法

## 目录结构

```text
alingo_simulation/
├─ README.md
├─ 数据集总览.xlsx
├─ run_iekf_mkc_no_mag.m
├─ run_iekf_mkc_with_mag.m
├─ no_mag/
│  └─ scene/
│     ├─ README.md
│     ├─ 数据集清单.xlsx
│     └─ motion_and_speed/
└─ with_mag/
   └─ scene/
      ├─ README.md
      ├─ 数据集清单.xlsx
      └─ motion_and_speed/
```

一级目录表示是否包含磁力计，二级目录表示仿真场景，三级目录名直接描述运动轨迹和速度。

## 每个数据集保留的文件

整理副本只保留算法实际读取的核心数据，不包含 BAG、压缩包、旧说明、截图、视频、`lio.txt` 或冗余的 `mag_100hz.xlsx`。

无磁数据集包含：

- `imu.xlsx`：IMU，7 列
- `gazebo_path.xlsx`：机体 Gazebo 真值，14 列
- `leg_data.xlsx`：四腿运动学、力和接触，53 列
- `gazebo_LF_FOOT.xlsx`
- `gazebo_RF_FOOT.xlsx`
- `gazebo_LH_FOOT.xlsx`
- `gazebo_RH_FOOT.xlsx`

有磁数据集还包含：

- `mag.xlsx`：地磁计，4 列

磁力计为稀疏量测时，无效时刻应保持 NaN，不要把磁更新人为提高到 IMU 频率。

## 说明文件

- 顶层 `README.md` 和 `数据集总览.xlsx`：全局入口
- 每个“传感器类型 / 场景”目录下的 `README.md` 和 `数据集清单.xlsx`：该类数据集的快速说明与路径清单
- 数据集叶目录不再重复放置 README，减少第一次使用时需要阅读的文件数量

