# Xsens 有磁四足真实数据集｜IEKF 快速上手

本目录包含 Xsens IMU 和磁力计。运行算法时融合机器人 IMU、腿运动学/接触信息、Xsens IMU 和磁力计更新，并使用 `ground_truth.xlsx` 做对照。

## 3 步运行

1. 打开 `run_IEKF_IMU_Leg_XsensMag.m`。
2. 修改文件前几行唯一的 `dataset_path`，使它指向 `datasets` 下某一个数据集目录。
3. 点击 MATLAB“运行”。

示例：

```matlab
dataset_path = 'D:\1work\dataset\alingo_real\02_Xsens_mag_IEKF\datasets\straight_3p1m_55-07';
```

脚本会检查 `imu.xlsx`、`leg_data.xlsx`、`ground_truth.xlsx`、`xsense_imu.xlsx` 和 `xsense_mag.xlsx`。基线按 Xsens IMU 400 Hz、磁力计 100 Hz 处理。运行结果写入代码旁的 `validation_results`，不会修改数据集文件夹。

## 数据集列表

| 新目录名 | 原编号 | 轨迹特征 | 约计轨迹长度 | 推荐用途 |
|---|---|---|---:|---|
| `straight_3p1m_55-07` | 55-07 | 单向近直线 | 3.2 m | 最适合第一次有磁运行 |
| `single_curve_3p8m_55-48` | 55-48 | 单次弧形转弯 | 3.8 m | 转弯运动对比 |
| `u_turn_8p2m_56-40` | 56-40 | 大角度 U 形回转 | 8.2 m | 回转运动对比 |
| `rectangular_loop_10p5m_57-28` | 57-28 | 近矩形环绕、未完全闭合 | 10.5 m | 长轨迹和闭环对比 |

目录名中的原编号必须保留；它用于追溯原始数据。轨迹长度由真值 XY 点的累计距离近似，不能替代真实里程标定。

## 输入文件

| 文件 | 内容 |
|---|---|
| `imu.xlsx` | 样本序号、三轴加速度、三轴角速度 |
| `leg_data.xlsx` | 四条腿的 13 列数据块：位置、速度、角速度、力、接触状态 |
| `ground_truth.xlsx` | 样本序号、三维位置、姿态四元数 |
| `xsense_imu.xlsx` | Xsens 样本序号、加速度、角速度、姿态四元数 |
| `xsense_mag.xlsx` | Xsens 磁力计样本序号和三轴磁场 |

原始表格没有表头；第一列是样本序号，不是已确认的真实时间戳。单位、坐标系、四元数约定和 `d0–d3` 的物理腿顺序仍需采集者确认。

## 输出说明

有磁脚本会保留可见结果图，并在 `validation_results` 中保存 `result.mat` 和 PNG 图像。`result.mat` 包含位置历史、姿态历史和 RMSE。不要把输出文件复制回 `datasets` 目录。

ZIP、旧版 `.xls` 和历史算法结果没有复制到本目录。
