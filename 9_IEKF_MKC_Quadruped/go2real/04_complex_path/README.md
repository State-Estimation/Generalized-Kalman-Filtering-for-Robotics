# 04_complex_path

## 场景

复合轨迹；共 5 个可用数据段。目录名称保留原始采集时间，并写入时长、轨迹长度和固定有磁 IEKF 的 P/A 指标。

`P` 是 3D 位置 RMSE（m），`A` 是综合姿态 RMSE（deg）。两者用于描述该固定参考算法在本数据段上的结果，不是数据质量标签。

## 使用

在根目录打开 `run_iekf_with_mag.m`，只修改开头的 `data_folder`。程序只运行有磁力计更新，并将结果保存到根目录 `results/<数据段名>/`。

## 输入与约定

- 当前 IEKF 使用：`imu.csv`、`leg_kinematics.csv`、`mocap_pose.csv`、`mocap_reference_pose.csv`、`xsens_imu.csv`、`xsens_mag.csv`。
- 原始腿块顺序：`FL、RL、FR、RR`；IEKF 内部重排为：`FL、FR、RL、RR`。
- 足端球形接触模型：`<sphere radius="0.022" />`，半径为 22 mm。
- 原始批次与数据集 ID、闭合误差、详细结果见 `数据集清单.xlsx`。

## 数据段

- `20260713_195310__24s_4.4m__P0.075m_A0.49deg`
- `20260713_195516__24s_4.5m__P0.104m_A0.69deg`
- `20260713_195621__20s_4.3m__P0.082m_A0.41deg`
- `20260713_195739__21s_4.3m__P0.090m_A0.40deg`
- `20260713_195828__20s_4.2m__P0.076m_A0.45deg`
