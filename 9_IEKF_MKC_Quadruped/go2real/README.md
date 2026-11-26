# Go2Real 共享数据集

## 开始使用

1. 进入任一场景目录，选择一个数据段。
2. 打开根目录 `run_iekf_with_mag.m`。
3. 只修改脚本开头的 `data_folder` 后运行。

所有 79 个数据段均具备有效的 Xsens IMU 与磁力计数据。该交付只保留有磁力计 IEKF；运行结果会自动写入 `results/`。

## 场景目录

- `01_calibration_low_dynamic`：标定/低动态采集，1 段。
- `02_circle_new_closed_loop`：新版圆周闭环，4 段。
- `03_circle_closed_loop`：圆周闭环，4 段。
- `04_complex_path`：复合轨迹，5 段。
- `05_turn_left`：左转，3 段。
- `06_straight`：直线，3 段。
- `07_turn_right`：右转，3 段。
- `08_s_curve`：S 形轨迹，5 段。
- `09_slippery_soft`：湿滑/软地组合，4 段。
- `10_slippery_x`：湿滑地面 X 向，4 段。
- `11_slippery_y`：湿滑地面 Y 向，5 段。
- `12_soft_z`：原始 soft-z 场景，4 段。
- `13_square_loop`：方形闭环，8 段。
- `14_slip_new_x`：新版滑移 X 向，5 段。
- `15_slip_new_y`：新版滑移 Y 向，11 段。
- `16_slope`：坡面，10 段。

每个场景目录均包含 README、XLSX 和重命名后的数据段。`dataset_browser.html` 是保留的历史浏览文件，不是上手必读文件。
