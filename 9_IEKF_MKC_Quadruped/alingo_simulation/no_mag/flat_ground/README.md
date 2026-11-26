# 无磁力计 / flat_ground

场景：平地  
传感器：无磁力计  
算法：IEKF-MKC（不使用磁力计）  
数据集数量：**19**

## 快速运行

1. 打开本目录的 `数据集清单.xlsx`，选择轨迹与速度。
2. 复制“共享路径”。
3. 打开顶层 `run_iekf_mkc_no_mag.m`。
4. 只修改代码前几行的 `dataset_path`，然后运行。

每个叶目录只保留算法实际读取的核心 XLSX。不要改动列顺序、时间戳或 NaN 位置。

## 数据集

- `left_turn_xy0p2`
- `left_turn_xy0p3`
- `left_uturn_xy0p2`
- `left_uturn_xy0p3`
- `right_turn_xy0p2`
- `right_turn_xy0p3`
- `right_uturn_xy0p2`
- `right_uturn_xy0p3`
- `s_curve_xy0p2`
- `s_curve_xy0p3`
- `straight_xy0p2`
- `straight_xy0p3`
- `turning_path_full_xy0p3`
- `turning_path_xy0`
- `turning_path_xy0p1`
- `turning_path_xy0p2`
- `x_negative_y_x_path_xy0p3`
- `x_positive_y_x_path_xy0p2`
- `x_positive_y_x_path_xy0p3`
