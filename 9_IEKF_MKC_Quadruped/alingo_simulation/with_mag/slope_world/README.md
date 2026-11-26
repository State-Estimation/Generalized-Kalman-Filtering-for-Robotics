# 有磁力计 / slope_world

场景：坡地世界  
传感器：有磁力计  
算法：IEKF-MKC + 地磁水平投影解耦（在线 PCA 地面法向估计已启用）  
数据集数量：**4**

## 快速运行

1. 打开本目录的 `数据集清单.xlsx`，选择轨迹与速度。
2. 复制“共享路径”。
3. 打开顶层 `run_iekf_mkc_with_mag.m`。
4. 只修改代码前几行的 `dataset_path`，然后运行。

每个叶目录只保留算法实际读取的核心 XLSX。不要改动列顺序、时间戳或 NaN 位置。

## 数据集

- `straight_xy0p2`
- `turning_path_xy0p3`
- `uphill_rectangle_xy0p2`
- `uphill_s_curve_xy0p2`
