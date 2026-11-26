# 02_circle_new_closed_loop

## 场景

新版圆周闭环；共 4 个可用数据段。目录名称保留原始采集时间，并写入时长、轨迹长度和固定有磁 IEKF 的 P/A 指标。

`P` 是 3D 位置 RMSE（m），`A` 是综合姿态 RMSE（deg）。两者用于描述该固定参考算法在本数据段上的结果，不是数据质量标签。

## 使用

在根目录打开 `run_iekf_with_mag.m`，只修改开头的 `data_folder`。程序只运行有磁力计更新，并将结果保存到根目录 `results/<数据段名>/`。

## 输入与约定

- 当前 IEKF 使用：`imu.csv`、`leg_kinematics.csv`、`mocap_pose.csv`、`mocap_reference_pose.csv`、`xsens_imu.csv`、`xsens_mag.csv`。
- 原始腿块顺序：`FL、RL、FR、RR`；IEKF 内部重排为：`FL、FR、RL、RR`。
- 足端球形接触模型：`<sphere radius="0.022" />`，半径为 22 mm。
- 原始批次与数据集 ID、闭合误差、详细结果见 `数据集清单.xlsx`。

## 数据段

- `20260713_194907__25s_8.5m__P2.418m_A1.81deg`
- `20260713_194942__20s_7.8m__P0.105m_A0.77deg`
- `20260713_195021__15s_8.7m__P0.099m_A0.89deg`
- `20260713_195046__18s_8.8m__P0.100m_A0.92deg`
