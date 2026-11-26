# 11_slippery_y

## 场景

湿滑地面 Y 向；共 5 个可用数据段。目录名称保留原始采集时间，并写入时长、轨迹长度和固定有磁 IEKF 的 P/A 指标。

`P` 是 3D 位置 RMSE（m），`A` 是综合姿态 RMSE（deg）。两者用于描述该固定参考算法在本数据段上的结果，不是数据质量标签。

## 使用

在根目录打开 `run_iekf_with_mag.m`，只修改开头的 `data_folder`。程序只运行有磁力计更新，并将结果保存到根目录 `results/<数据段名>/`。

## 输入与约定

- 当前 IEKF 使用：`imu.csv`、`leg_kinematics.csv`、`mocap_pose.csv`、`mocap_reference_pose.csv`、`xsens_imu.csv`、`xsens_mag.csv`。
- 原始腿块顺序：`FL、RL、FR、RR`；IEKF 内部重排为：`FL、FR、RL、RR`。
- 足端球形接触模型：`<sphere radius="0.022" />`，半径为 22 mm。
- 原始批次与数据集 ID、闭合误差、详细结果见 `数据集清单.xlsx`。

## 数据段

- `20260713_201754__18s_2.8m__P0.052m_A0.44deg`
- `20260713_201838__9s_2.3m__P0.050m_A0.36deg`
- `20260713_201914__13s_3.3m__P0.069m_A0.31deg`
- `20260713_202017__10s_2.9m__P0.088m_A0.31deg`
- `20260713_202050__10s_2.8m__P0.058m_A0.34deg`
