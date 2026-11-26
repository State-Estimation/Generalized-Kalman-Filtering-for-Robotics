


%% A Lingo simulation: IEKF-MKC with magnetometer
% Algorithm source: iekf_mkc_mag_decouple_terrain.m
% Sensor update: IMU + leg/contact kinematics + horizontal mag decoupling.
% Default source settings use Gazebo foot truth velocity in prediction,
% estimate h_n from the first 20 valid mag samples with GT attitude, and
% use online terrain-normal PCA estimation.
%
% ======================= USER SETTINGS =======================
bundle_root = fileparts(mfilename('fullpath'));
dataset_path = fullfile(bundle_root, 'with_mag', 'smooth_belt', 'straight_xy0p2');
max_steps = inf;             % inf = run the complete dataset
enable_visualization = true; % true = keep result figures visible
% =============================================================

env_steps = str2double(getenv('ALINGO_MAX_STEPS'));
if isfinite(env_steps) && env_steps > 0, max_steps = floor(env_steps); end
if strcmpi(getenv('ALINGO_SHOW_FIGURES'), '0'), enable_visualization = false; end
script_dir = bundle_root;

%% 初始化与噪声参数设置
script_dir = fileparts(mfilename('fullpath'));
gyro_noise_std = 0.002*ones(3,1); 
gyro_bias_noise_std = 0.001*ones(3,1);
accel_noise_std = 0.04*ones(3,1); 
accel_bias_noise_std = 0.001*ones(3,1);
contact_noise_std = 0.05*ones(3,1);
encoder_noise_std = deg2rad(0.5)*ones(3,1);
base_pose_std = [0.01*ones(3,1); 0.01*ones(3,1)]; 
base_velocity_std = 0.1*ones(3,1);
contact_position_std = 1.0*ones(3,1);
gyro_bias_std = 0.01*ones(3,1);
accel_bias_std = 0.1*ones(3,1);
forward_kinematics_std = 0.06*ones(3,1);
% === 地磁计参数初始化 ===
mag_noise_std = 0.1 * ones(3,1); % 地磁计测量噪声，可根据传感器调节
% =========================
% 全局配置：true 时在预测步中使用真实足部速度替代模型速度 fv*_pred
use_true_foot_velocity_in_predict = true;
% use_true_foot_velocity_in_predict = true;
% 地面法向配置：true=使用事件触发 PCA 估计结果（参考 plot_true_stance_footholds），false=使用名义 [0;0;1]
use_estimated_ground_normal = true;

global NU_P_GLOBAL;
NU_P_GLOBAL = [1e6*ones(9,1); 1*ones(12,1); 1e6*ones(3,1);1e6*ones(3,1)];
% 与 ESKF_Vel / ESKF_VB_Auto 一致：过程/测量协方差及初始 P 的整体缩放
noise_scale = 0.0001;
Qg = diag(gyro_noise_std.^2) * noise_scale;
Qbg = diag(gyro_bias_noise_std.^2) * noise_scale;
Qa = diag(accel_noise_std.^2) * noise_scale;
Qba = diag(accel_bias_noise_std.^2) * noise_scale;
Qco = diag(contact_noise_std.^2) * noise_scale;
Qe = diag(encoder_noise_std.^2) * noise_scale;
Np = diag(forward_kinematics_std.^2) * noise_scale;
% === 地磁计测量噪声协方差 ===
N_mag = diag(mag_noise_std.^2) * noise_scale; 
% ============================

%% 数据加载
data_path = dataset_path;

try
    imu_path = fullfile(data_path, 'imu.xlsx');
    if ~isfile(imu_path), imu_path = fullfile(data_path, 'imu.xls'); end
    imu_data = read_spreadsheet(imu_path);
    gt_path = fullfile(data_path, 'gazebo_path.xlsx');
    if ~isfile(gt_path), gt_path = fullfile(data_path, 'gazebo_path.xls'); end
    ground_truth_data = read_spreadsheet(gt_path);
    leg_path = fullfile(data_path, 'leg_data.xlsx');
    if ~isfile(leg_path), leg_path = fullfile(data_path, 'leg_data.xls'); end
    leg_data = read_spreadsheet(leg_path);
    lf_path = fullfile(data_path, 'gazebo_LF_FOOT.xlsx');
    if ~isfile(lf_path), lf_path = fullfile(data_path, 'gazebo_LF_FOOT.xls'); end
    LF = read_spreadsheet(lf_path);
    rf_path = fullfile(data_path, 'gazebo_RF_FOOT.xlsx');
    if ~isfile(rf_path), rf_path = fullfile(data_path, 'gazebo_RF_FOOT.xls'); end
    RF = read_spreadsheet(rf_path);
    lh_path = fullfile(data_path, 'gazebo_LH_FOOT.xlsx');
    if ~isfile(lh_path), lh_path = fullfile(data_path, 'gazebo_LH_FOOT.xls'); end
    LH = read_spreadsheet(lh_path);
    rh_path = fullfile(data_path, 'gazebo_RH_FOOT.xlsx');
    if ~isfile(rh_path), rh_path = fullfile(data_path, 'gazebo_RH_FOOT.xls'); end
    RH = read_spreadsheet(rh_path);
    mag_path = fullfile(data_path, 'mag.xlsx');
    if ~isfile(mag_path), mag_path = fullfile(data_path, 'mag.xls'); end
    MAG = read_spreadsheet(mag_path);
    disp('Loaded Excel files.');
catch e
    disp(['Excel read failed: ', e.message]);
    try
        load(fullfile(script_dir, 'data.mat'));
        disp('Loaded data.mat fallback.');
    catch
        error('Cannot load data files.');
    end
end

% 地面法向估计（改为事件触发 PCA 策略，参考 plot_true_stance_footholds.m）
n_ground_est = [];

%% 数据截取与预处理
num_rows = min([size(imu_data, 1), size(ground_truth_data, 1), size(leg_data, 1)]);
acce_ = transpose(imu_data(:, 2:4));
gyro_ = transpose(imu_data(:, 5:7));
mag_ =  transpose(MAG(:, 2:4));
position_true = transpose(ground_truth_data(:, 2:4));
velocity_true = transpose(ground_truth_data(:, 9:11));
R_true = transpose(ground_truth_data(:, 5:8));
a_R = quaternionToRotationMatrix(ground_truth_data(1, 5:8));
% 1. 将滤波器初始位置重置在 XY 局部原点，只保留高度
p_ = [0; 0; ground_truth_data(1, 4) + 0.355];
% 保存真实的初始平移，用于最后画图时的对齐
p_init_true = transpose(ground_truth_data(1, 2:4));
v_ = [0; 0; 0];
R_ = a_R;
ba_ = [1; 1; 1] * 3.552e-04;
bg_ = [1; 1; 1] * 1.655e-05;
gravity = [0.0; 0.0; -9.81];
dt = 0.001;
num_steps = min([size(acce_, 2), size(gyro_, 2), size(position_true, 2), ...
    size(imu_data, 1), size(ground_truth_data, 1), size(leg_data, 1), ...
    size(LF, 1), size(RF, 1), size(LH, 1), size(RH, 1), size(MAG, 1)]);
if isfinite(max_steps), num_steps = min(num_steps, max_steps); end
time = (0:num_steps - 1) * dt;
fprintf('num_steps = %d\n', num_steps);

% 历史记录变量
p_history = zeros(3, num_steps);
v_history = zeros(3, num_steps);
R_history = zeros(3, num_steps);
o_history = zeros(3, num_steps);
q_history = zeros(4, num_steps);
o_true = zeros(3, num_steps);
iter_history = zeros(1, num_steps);
ac_history =  zeros(3, num_steps);
Cx_history =  zeros(27, num_steps);
Cy_history =  zeros(6, num_steps);
ep_history = nan(27, num_steps);
nu_p_history = nan(27, num_steps);
tau2p_history = nan(27, num_steps);
P_d0_diag_history = nan(3, num_steps);
d0_est_pos_history = nan(3, num_steps);
d1_est_pos_history = nan(3, num_steps);
d2_est_pos_history = nan(3, num_steps);
d3_est_pos_history = nan(3, num_steps);
position_true_resampled = position_true(:, 1:num_steps);
velocity_true_resampled = velocity_true(:, 1:num_steps);
R_true_resampled = R_true(:, 1:num_steps);
d0_measure_pos = leg_data(1:num_steps, 2:4)';
d1_measure_pos = leg_data(1:num_steps, 15:17)';
d2_measure_pos = leg_data(1:num_steps, 28:30)';
d3_measure_pos = leg_data(1:num_steps, 41:43)';
d0_true_pos = LF(1:num_steps,2:4)';
d1_true_pos = RF(1:num_steps,2:4)';
d2_true_pos = LH(1:num_steps,2:4)';
d3_true_pos = RH(1:num_steps,2:4)';
d0_measure_speed = LF(1:num_steps,9:11)';
d1_measure_speed = RF(1:num_steps,9:11)';
d2_measure_speed = LH(1:num_steps,9:11)';
d3_measure_speed = RH(1:num_steps,9:11)';
contact_0 = leg_data(1:num_steps, 14)';
contact_1 = leg_data(1:num_steps, 27)';
contact_2 = leg_data(1:num_steps, 40)';
contact_3 = leg_data(1:num_steps, 53)';
d0_omega = leg_data(1:num_steps, 8:10)';
d1_omega = leg_data(1:num_steps, 21:23)';
d2_omega = leg_data(1:num_steps, 34:36)';
d3_omega = leg_data(1:num_steps, 47:49)';
foot_radius = 0.026;
r_contact_world = cell(1, 4);
for k = 1:4
    r_contact_world{k} = repmat([0; 0; foot_radius], 1, num_steps);
end

n_ground_est = repmat([0; 0; 1], 1, num_steps);
current_normal = [0; 0; 1];
recent_footholds = nan(3, 4);         % 在线维护最近四个落足点（估计值）
foothold_initialized = false(1, 4);   % 每条腿是否已有有效落足点
prev_contact = [contact_0(1) > 0.5, contact_1(1) > 0.5, contact_2(1) > 0.5, contact_3(1) > 0.5];

if ~use_estimated_ground_normal
    fprintf('Ground normal estimation disabled. Use nominal [0,0,1].\n');
end
env_n_ground = getenv('SKKF_EST_GROUND_NORMAL');
if ~use_estimated_ground_normal && ~isempty(env_n_ground)
    n_ground = sscanf(env_n_ground, '%f,%f,%f');
    if numel(n_ground) == 3 && all(isfinite(n_ground))
        n_ground = n_ground(:) / max(norm(n_ground(:)), 1e-12);
        if n_ground(3) < 0
            n_ground = -n_ground;
        end
        for k = 1:4
            r_contact_world{k} = repmat(foot_radius * n_ground, 1, num_steps);
        end
        fprintf('Using estimated ground normal from env: [%.4f, %.4f, %.4f]\n', n_ground(1), n_ground(2), n_ground(3));
    else
        warning('Invalid SKKF_EST_GROUND_NORMAL. Fallback to default [0,0,1].');
    end
end
d0 = [0; 0; 0]; d1 = [0; 0; 0]; d2 = [0; 0; 0]; d3 = [0; 0; 0]; % 占位，马上覆盖
% 2. 使用第一帧的实际测量值，正确初始化全局足端位置
% d_global = p_base + R_base * d_measure
c0_init = leg_data(1, 14) > 0.5;
c1_init = leg_data(1, 27) > 0.5;
c2_init = leg_data(1, 40) > 0.5;
c3_init = leg_data(1, 53) > 0.5;
if c0_init, d0 = p_ + R_ * transpose(leg_data(1, 2:4)); end
if c1_init, d1 = p_ + R_ * transpose(leg_data(1, 15:17)); end
if c2_init, d2 = p_ + R_ * transpose(leg_data(1, 28:30)); end
if c3_init, d3 = p_ + R_ * transpose(leg_data(1, 41:43)); end
P = blkdiag(diag(base_pose_std(1:3).^2), ...
                  diag(base_velocity_std.^2), ...
                  diag(base_pose_std(4:6).^2), ...
                  diag(contact_position_std.^2), ...
                  diag(contact_position_std.^2), ...
                  diag(contact_position_std.^2), ...
                  diag(contact_position_std.^2), ...
                  diag(gyro_bias_std.^2), ...
                  diag(accel_bias_std.^2)) * noise_scale;
 
%% Mag 数据分析画图
if enable_visualization
    plot_mag_mn(R_true_resampled, mag_, time, num_steps);
end

%% === 提取水平基准地磁向量 (h_n) ===
valid_mag_idx = find(all(~isnan(mag_), 1));
num_mag_for_hn = min(20, numel(valid_mag_idx));
use_mag_update = num_mag_for_hn > 0;
if use_mag_update
    m_n_hist = nan(3, num_mag_for_hn);
    for kk = 1:num_mag_for_hn
        idx_k = valid_mag_idx(kk);
        Rk_true = QuaternionToRotationMatrix(R_true_resampled(:, idx_k));
        m_n_hist(:, kk) = Rk_true * mag_(:, idx_k);
    end
    m_n_mean = mean(m_n_hist, 2, 'omitnan');
    % 使用前20个有效地磁样本的均值并剔除全局Z轴分量，得到水平参考向量
    h_n = m_n_mean - dot(m_n_mean, [0; 0; 1]) * [0; 0; 1];
    h_n_norm = norm(h_n);
    if h_n_norm > 1e-9
        h_n = h_n / h_n_norm;
    else
        use_mag_update = false;
    end
    %h_n=[1;0;0];
end

%% 核心滤波主循环 (序贯更新架构)
for i = 1:num_steps
    % 1. 状态传递
    if i == 1
        [X, theta] = ConstructState(R_, v_, p_, d0, d1, d2, d3, bg_, ba_);
    else
        X = X_update;
        theta = theta_update;
        P = P_update;
    end
    
    % 2. 预测步 (IMU 积分)
    % 在线法向估计：当前时刻预测步使用上一时刻已更新的 current_normal。
    if use_estimated_ground_normal
        for k = 1:4
            r_contact_world{k}(:, i) = foot_radius * current_normal;
        end
        n_ground_est(:, i) = current_normal;
    end
    [X_pred, theta_pred, P_pred] = PredictState(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
        d0_omega, d1_omega, d2_omega, d3_omega, d0_measure_speed, d1_measure_speed, d2_measure_speed, d3_measure_speed, ...
        use_true_foot_velocity_in_predict, r_contact_world, Qg, Qa, Qco, Qbg, Qba);
    
    % 3. 序贯更新 1：地磁计正交投影更新 (仅修正 Yaw 和陀螺仪 Z 轴偏置，无多余迭代)
    % 若当前帧磁计数据含 NaN，则跳过地磁更新
    if use_mag_update && all(~isnan(mag_(:, i)))
        [X_upd_mag, theta_upd_mag, P_upd_mag] = UpdateState_Mag_Projected(X_pred, theta_pred, P_pred, mag_(:, i), h_n, N_mag);
    else
        X_upd_mag = X_pred;
        theta_upd_mag = theta_pred;
        P_upd_mag = P_pred;
    end
    
    % 4. 序贯更新 2：足端运动学更新 (输入地磁更新后的状态，修正位置与水平姿态)
    [X_update, theta_update, P_update, out] = UpdateState_forwardkinematics(X_upd_mag, theta_upd_mag, P_upd_mag, ...
        contact_0, contact_1, contact_2, contact_3, d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np);

    % 4.1 在线 PCA 法向更新（使用“估计的”足端位置，不使用真实足端位置）
    if use_estimated_ground_normal
        foot_est_now = {X_update(1:3, 6), X_update(1:3, 7), X_update(1:3, 8), X_update(1:3, 9)};
        contact_now = [contact_0(i) > 0.5, contact_1(i) > 0.5, contact_2(i) > 0.5, contact_3(i) > 0.5];
        is_transition_event = false;

        for k = 1:4
            % 初始化：首次进入支撑时，先填充落足点缓存，避免 PCA 被 NaN/零值污染。
            if contact_now(k) && ~foothold_initialized(k) && all(isfinite(foot_est_now{k}))
                recent_footholds(:, k) = foot_est_now{k};
                foothold_initialized(k) = true;
            end
            % touchdown：用当前估计足端位置刷新落足点缓存。
            if contact_now(k) && ~prev_contact(k) && all(isfinite(foot_est_now{k}))
                recent_footholds(:, k) = foot_est_now{k};
                foothold_initialized(k) = true;
                is_transition_event = true;
            end
            % liftoff：作为事件触发时机，允许法向重新估计。
            if ~contact_now(k) && prev_contact(k)
                is_transition_event = true;
            end
        end

        if is_transition_event && all(foothold_initialized) && all(isfinite(recent_footholds), 'all')
            centroid = mean(recent_footholds, 2);
            M = recent_footholds - centroid;
            Cov = M * M';
            [V, D] = eig(Cov);
            [~, min_idx] = min(diag(D));
            n_raw = V(:, min_idx);
            current_normal = normalize_normal_with_fallback(n_raw, [0; 0; 1]);
        end

        prev_contact = contact_now;
        if i < num_steps
            for k = 1:4
                r_contact_world{k}(:, i + 1) = foot_radius * current_normal;
            end
            n_ground_est(:, i + 1) = current_normal;
        end
    end

    % 5. 记录与存储
    p_history(:, i) = X_update(1:3, 5);
    v_history(:, i) = X_update(1:3, 4);
    o_history(:, i) = RotationMatrixToEulerAngles(X_update(1:3, 1:3));
    q_history(:, i) = rotationMatrixToQuaternion(X_update(1:3, 1:3));
    o_true(:, i) = QuaternionToEulerAngles(R_true_resampled(1:4, i));
    iter_history(:, i)= out.iter;
    Cx_history(:, i)=out.Cx;
    ep_history(:, i) = out.ep;
    nu_p_history(:, i) = out.nu_p;
    P_d0_diag_history(:, i) = diag(P_update(10:12, 10:12));
    d0_est_pos_history(:, i) = X_update(1:3, 6);
    d1_est_pos_history(:, i) = X_update(1:3, 7);
    d2_est_pos_history(:, i) = X_update(1:3, 8);
    d3_est_pos_history(:, i) = X_update(1:3, 9);
end

if use_estimated_ground_normal
    valid_cols = all(isfinite(n_ground_est), 1);
    if any(valid_cols)
        n_dbg = mean(n_ground_est(:, valid_cols), 2);
        n_dbg = n_dbg / max(norm(n_dbg), 1e-12);
        if n_dbg(3) < 0
            n_dbg = -n_dbg;
        end
        fprintf('Online PCA ground normal(mean over valid frames) = [%.6f, %.6f, %.6f], valid=%d/%d\n', ...
            n_dbg(1), n_dbg(2), n_dbg(3), nnz(valid_cols), numel(valid_cols));
    else
        warning('Online PCA ground normal has no valid frames.');
    end
end

%% 后处理与误差计算
for i = 1:num_steps
    position_true_resampled(3,i) = position_true_resampled(3,i)+0.355;
end
% === 新增：将滤波器的相对轨迹对齐到真实的全局坐标系 ===
% 注意：只对齐 X 和 Y，Z 轴我们本身就保留了正确的高度
xy_offset = p_init_true(1:2) - [0; 0];
p_history(1:2, :) = p_history(1:2, :) + xy_offset;
% ======================================================
p_err = p_history - position_true_resampled;
rmse_position = sqrt(mean(sum(p_err.^2, 1)));
rmse_position_xyz = sqrt(mean(p_err.^2, 2));
theta_err = zeros(1, num_steps);
o_euler_est = zeros(3, num_steps);
o_euler_true = zeros(3, num_steps);
for i = 1:num_steps
    R_est = quaternionToRotationMatrix(q_history(:, i));
    R_gt = QuaternionToRotationMatrix(R_true_resampled(:, i));
    R_delta = R_gt * R_est';
    c = (trace(R_delta) - 1) / 2;
    c = min(1, max(-1, real(c)));
    theta_err(i) = acos(c);
    o_euler_est(:, i) = RotationMatrixToEulerAngles(R_est);
    o_euler_true(:, i) = RotationMatrixToEulerAngles(R_gt);
end
rmse_attitude_deg = rad2deg(sqrt(mean(theta_err.^2)));
euler_att_err = o_euler_est - o_euler_true;
euler_att_err = mod(euler_att_err + 180, 360) - 180;
idx_pi_jump = abs(euler_att_err) > 100;
euler_att_err(idx_pi_jump) = euler_att_err(idx_pi_jump) - sign(euler_att_err(idx_pi_jump)) * 180;
rmse_att_rpy = sqrt(mean(euler_att_err.^2, 2));
rmse_att_rpy_combined = sqrt(mean(rmse_att_rpy.^2));
fprintf('RMSE base position (3D): %.4f m\n', rmse_position);
fprintf('RMSE base position X/Y/Z: %.4f, %.4f, %.4f m\n', rmse_position_xyz(1), rmse_position_xyz(2), rmse_position_xyz(3));
fprintf('RMSE attitude (geodesic angle): %.4f deg\n', rmse_attitude_deg);
fprintf('RMSE attitude euler (deg): yaw=%.4f, pitch=%.4f, roll=%.4f\n', ...
    rmse_att_rpy(1), rmse_att_rpy(2), rmse_att_rpy(3));
fprintf('RMSE attitude euler combined (sqrt mean of axis MSEs): %.4f deg\n', rmse_att_rpy_combined);
rmse_vel = compute_rmse(v_history, velocity_true_resampled);
v_err = v_history - velocity_true_resampled;
rmse_vel_norm = sqrt(mean(sum(v_err.^2, 1)));
fprintf('RMSE base velocity Vx/Vy/Vz: %.4f, %.4f, %.4f m/s\n', rmse_vel(1), rmse_vel(2), rmse_vel(3));
fprintf('RMSE base velocity (3D norm): %.4f m/s\n', rmse_vel_norm);

rmse_summary = struct( ...
    'data_path', data_path, ...
    'rmse_position_3d', rmse_position, ...
    'rmse_position_xyz', rmse_position_xyz(:).', ...
    'rmse_attitude_deg', rmse_attitude_deg, ...
    'rmse_attitude_euler', rmse_att_rpy(:).', ...
    'rmse_velocity_3d', rmse_vel_norm, ...
    'rmse_velocity_xyz', rmse_vel(:).');
assignin('base', 'iekf_terrain_last_rmse', rmse_summary);

if ~enable_visualization
    return;
end

plot_results(time, p_history, position_true_resampled, o_history, o_true);

% 第一足(d0, 维度10:12)与第三足(d2, 维度16:18)在支撑态下的 ep / Cx 对比
t_used = time(:).';
c0_used = contact_0(:).';
c1_used = contact_1(:).';
c2_used = contact_2(:).';
c3_used = contact_3(:).';
mask_d0 = (c0_used > 0.5);
mask_d1 = (c1_used > 0.5);
mask_d2 = (c2_used > 0.5);
mask_d3 = (c3_used > 0.5);
ep_d0_plot = ep_history(10:12, :); ep_d0_plot(:, ~mask_d0) = NaN;
Cx_d0_plot = Cx_history(10:12, :); Cx_d0_plot(:, ~mask_d0) = NaN;
ep_d2_plot = ep_history(16:18, :); ep_d2_plot(:, ~mask_d2) = NaN;
Cx_d2_plot = Cx_history(16:18, :); Cx_d2_plot(:, ~mask_d2) = NaN;
figure('Position', [120, 120, 1300, 820], 'Name', 'Stance-only ep/Cx comparison: d0 vs d2');
ax1 = subplot(2, 2, 1);
plot(t_used, ep_d0_plot.', 'LineWidth', 1.0);
grid on; xlabel('Time (s)'); ylabel('ep');
title('Foot d0 ep (dims 10:12, stance only)');
legend('d0_x', 'd0_y', 'd0_z', 'Location', 'best');
ylim([-10,50])
ax2 = subplot(2, 2, 2);
plot(t_used, Cx_d0_plot.', 'LineWidth', 1.0);
grid on; xlabel('Time (s)'); ylabel('Cx');
title('Foot d0 Cx (dims 10:12, stance only)');
legend('d0_x', 'd0_y', 'd0_z', 'Location', 'best');
ylim([-0.1,1])
ax3 = subplot(2, 2, 3);
plot(t_used, ep_d2_plot.', 'LineWidth', 1.0);
grid on; xlabel('Time (s)'); ylabel('ep');
title('Foot d2 ep (dims 16:18, stance only)');
legend('d2_x', 'd2_y', 'd2_z', 'Location', 'best');
ylim([-10,50])
ax4 = subplot(2, 2, 4);
plot(t_used, Cx_d2_plot.', 'LineWidth', 1.0);
grid on; xlabel('Time (s)'); ylabel('Cx');
title('Foot d2 Cx (dims 16:18, stance only)');
legend('d2_x', 'd2_y', 'd2_z', 'Location', 'best');
ylim([-0.1,1])
sgtitle('ep and Cx in stance: foot d0 vs foot d2');
linkaxes([ax1, ax2, ax3, ax4], 'x');

% 支撑态下足端位置估计值与真值对比（按每条腿首次有效支撑帧对齐）
idx_d0_align = find(mask_d0, 1, 'first');
idx_d1_align = find(mask_d1, 1, 'first');
idx_d2_align = find(mask_d2, 1, 'first');
idx_d3_align = find(mask_d3, 1, 'first');
if isempty(idx_d0_align), idx_d0_align = 1; end
if isempty(idx_d1_align), idx_d1_align = 1; end
if isempty(idx_d2_align), idx_d2_align = 1; end
if isempty(idx_d3_align), idx_d3_align = 1; end

d0_align_offset = d0_true_pos(:, idx_d0_align) - d0_est_pos_history(:, idx_d0_align);
d1_align_offset = d1_true_pos(:, idx_d1_align) - d1_est_pos_history(:, idx_d1_align);
d2_align_offset = d2_true_pos(:, idx_d2_align) - d2_est_pos_history(:, idx_d2_align);
d3_align_offset = d3_true_pos(:, idx_d3_align) - d3_est_pos_history(:, idx_d3_align);
d0_est_aligned = d0_est_pos_history + d0_align_offset;
d1_est_aligned = d1_est_pos_history + d1_align_offset;
d2_est_aligned = d2_est_pos_history + d2_align_offset;
d3_est_aligned = d3_est_pos_history + d3_align_offset;

fprintf('Foot alignment by first valid stance frame:\n');
fprintf('d0 idx=%d, t=%.3f s, offset [x y z]=[%.4f %.4f %.4f] m\n', ...
    idx_d0_align, t_used(idx_d0_align), d0_align_offset(1), d0_align_offset(2), d0_align_offset(3));
fprintf('d1 idx=%d, t=%.3f s, offset [x y z]=[%.4f %.4f %.4f] m\n', ...
    idx_d1_align, t_used(idx_d1_align), d1_align_offset(1), d1_align_offset(2), d1_align_offset(3));
fprintf('d2 idx=%d, t=%.3f s, offset [x y z]=[%.4f %.4f %.4f] m\n', ...
    idx_d2_align, t_used(idx_d2_align), d2_align_offset(1), d2_align_offset(2), d2_align_offset(3));
fprintf('d3 idx=%d, t=%.3f s, offset [x y z]=[%.4f %.4f %.4f] m\n', ...
    idx_d3_align, t_used(idx_d3_align), d3_align_offset(1), d3_align_offset(2), d3_align_offset(3));

d0_est_stance = d0_est_aligned; d0_est_stance(:, ~mask_d0) = NaN;
d1_est_stance = d1_est_aligned; d1_est_stance(:, ~mask_d1) = NaN;
d2_est_stance = d2_est_aligned; d2_est_stance(:, ~mask_d2) = NaN;
d3_est_stance = d3_est_aligned; d3_est_stance(:, ~mask_d3) = NaN;
d0_true_stance = d0_true_pos; d0_true_stance(:, ~mask_d0) = NaN;
d1_true_stance = d1_true_pos; d1_true_stance(:, ~mask_d1) = NaN;
d2_true_stance = d2_true_pos; d2_true_stance(:, ~mask_d2) = NaN;
d3_true_stance = d3_true_pos; d3_true_stance(:, ~mask_d3) = NaN;

foot_est_all = {d0_est_stance, d1_est_stance, d2_est_stance, d3_est_stance};
foot_true_all = {d0_true_stance, d1_true_stance, d2_true_stance, d3_true_stance};
foot_name_all = {'d0(LF)', 'd1(RF)', 'd2(LH)', 'd3(RH)'};
axis_name_all = {'x', 'y', 'z'};

figure('Position', [120, 80, 1200, 800], 'Name', 'Stance foot position: estimate vs ground truth (first-stance-frame aligned)');
ax_stance_pos = gobjects(4, 3);
for foot_idx = 1:4
    est_now = foot_est_all{foot_idx};
    true_now = foot_true_all{foot_idx};
    x1 = [];
    x2 = [];
    x3 = [];
    for axis_idx = 1:3
        sp_idx = (foot_idx - 1) * 3 + axis_idx;
        ax_stance_pos(foot_idx, axis_idx) = subplot(4, 3, sp_idx);
        plot(t_used, est_now(axis_idx, :), 'b', 'LineWidth', 1.0);
        hold on;
        plot(t_used, true_now(axis_idx, :), 'r--', 'LineWidth', 1.0);
        grid on;
        xlabel('Time (s)');
        ylabel(sprintf('%s (m)', axis_name_all{axis_idx}));
        title(sprintf('%s-%s (stance only)', foot_name_all{foot_idx}, axis_name_all{axis_idx}));
        if foot_idx == 1 && axis_idx == 1
            legend('Estimate (aligned)', 'Ground truth', 'Location', 'best');
        end
        if axis_idx == 1
            x1 = ax_stance_pos(foot_idx, axis_idx);
        elseif axis_idx == 2
            x2 = ax_stance_pos(foot_idx, axis_idx);
        else
            x3 = ax_stance_pos(foot_idx, axis_idx);
        end
    end
    linkaxes([x1, x2, x3], 'x');
end
sgtitle('Foot position comparison in stance phase (first valid stance aligned)');

% 第一只与第三只足部在支撑态的速度对比（模型估计 fv_pred vs 参考值）
d0_est_vel = zeros(3, num_steps);
d2_est_vel = zeros(3, num_steps);
for k = 1:num_steps
    R_est_k = quaternionToRotationMatrix(q_history(:, k));
    c0_k = contact_0(k) > 0.5;
    c2_k = contact_2(k) > 0.5;
    if iscell(r_contact_world) && numel(r_contact_world) == 4
        r_c0_plot = pick_contact_vector(r_contact_world{1}, k);
        r_c2_plot = pick_contact_vector(r_contact_world{3}, k);
    else
        r_c_shared_plot = pick_contact_vector(r_contact_world, k);
        r_c0_plot = r_c_shared_plot;
        r_c2_plot = r_c_shared_plot;
    end
    omega_w0_k = R_est_k * d0_omega(:, k);
    omega_w2_k = R_est_k * d2_omega(:, k);
    d0_est_vel(:, k) = c0_k * (skew(omega_w0_k) * r_c0_plot);
    d2_est_vel(:, k) = c2_k * (skew(omega_w2_k) * r_c2_plot);
end
d0_vel_ref = d0_measure_speed;
d2_vel_ref = d2_measure_speed;
d0_est_vel(:, ~mask_d0) = NaN;
d2_est_vel(:, ~mask_d2) = NaN;
d0_vel_ref(:, ~mask_d0) = NaN;
d2_vel_ref(:, ~mask_d2) = NaN;

figure('Position', [140, 100, 1400, 760], 'Name', 'Stance foot velocity comparison: d0 vs d2');
ax_v_d0 = gobjects(1, 3);
ax_v_d2 = gobjects(1, 3);
for axis_idx = 1:3
    ax_v_d0(axis_idx) = subplot(2, 3, axis_idx);
    plot(t_used, d0_est_vel(axis_idx, :), 'b', 'LineWidth', 1.0);
    hold on;
    plot(t_used, d0_vel_ref(axis_idx, :), 'r--', 'LineWidth', 1.0);
    grid on;
    xlabel('Time (s)');
    ylabel(sprintf('v_%s (m/s)', axis_name_all{axis_idx}));
    title(sprintf('d0(LF)-v%s (stance only)', axis_name_all{axis_idx}));
    if axis_idx == 1
        legend('Estimate (fv\_pred)', 'Reference (measure)', 'Location', 'best');
    end

    ax_v_d2(axis_idx) = subplot(2, 3, axis_idx + 3);
    plot(t_used, d2_est_vel(axis_idx, :), 'b', 'LineWidth', 1.0);
    hold on;
    plot(t_used, d2_vel_ref(axis_idx, :), 'r--', 'LineWidth', 1.0);
    grid on;
    xlabel('Time (s)');
    ylabel(sprintf('v_%s (m/s)', axis_name_all{axis_idx}));
    title(sprintf('d2(LH)-v%s (stance only)', axis_name_all{axis_idx}));
end
x1 = ax_v_d0(1); x2 = ax_v_d0(2); x3 = ax_v_d0(3); linkaxes([x1, x2, x3], 'x');
x1 = ax_v_d2(1); x2 = ax_v_d2(2); x3 = ax_v_d2(3); linkaxes([x1, x2, x3], 'x');
sgtitle('Stance velocity comparison for foot d0 and d2');

%% ========================== 核心函数定义区域 ==========================
function [X_pred, theta_pred, P_pred] = PredictState(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
        d0_omega, d1_omega, d2_omega, d3_omega, d0_true_speed, d1_true_speed, d2_true_speed, d3_true_speed, ...
        use_true_foot_velocity_in_predict, r_contact_world, Qg, Qa, Qco, Qbg, Qba)
    [R_, v_, p_, d0, d1, d2, d3, bg_, ba_] = SeperateState(X, theta);
    R_pred = R_ * expm(skew((gyro_(1:3, i) - bg_) * dt));
    v_pred = v_ + gravity * dt + R_ * (acce_(1:3, i) - ba_) * dt;
    p_pred = p_ + v_ * dt + 0.5 * gravity * (dt^2) + 0.5 * R_ * (acce_(1:3, i) - ba_) * (dt^2);
    bg_pred = bg_;
    ba_pred = ba_*0.9;
    
    c0 = contact_0(i) > 0.5;
    c1 = contact_1(i) > 0.5;
    c2 = contact_2(i) > 0.5;
    c3 = contact_3(i) > 0.5;
    if iscell(r_contact_world) && numel(r_contact_world) == 4
        r_c0_now = pick_contact_vector(r_contact_world{1}, i);
        r_c1_now = pick_contact_vector(r_contact_world{2}, i);
        r_c2_now = pick_contact_vector(r_contact_world{3}, i);
        r_c3_now = pick_contact_vector(r_contact_world{4}, i);
    else
        r_c_shared = pick_contact_vector(r_contact_world, i);
        r_c0_now = r_c_shared;
        r_c1_now = r_c_shared;
        r_c2_now = r_c_shared;
        r_c3_now = r_c_shared;
    end
    foot_radius_now = mean([norm(r_c0_now), norm(r_c1_now), norm(r_c2_now), norm(r_c3_now)]);
    n_nominal = [0; 0; 1];
    n0_est = normalize_normal_with_fallback(r_c0_now, n_nominal);
    n1_est = normalize_normal_with_fallback(r_c1_now, n_nominal);
    n2_est = normalize_normal_with_fallback(r_c2_now, n_nominal);
    n3_est = normalize_normal_with_fallback(r_c3_now, n_nominal);
    % 规则：摆动态使用名义法向 [0;0;1]；支撑态使用各足、各时刻估计法向
    if c0, n0 = n0_est; else, n0 = n_nominal; end
    if c1, n1 = n1_est; else, n1 = n_nominal; end
    if c2, n2 = n2_est; else, n2 = n_nominal; end
    if c3, n3 = n3_est; else, n3 = n_nominal; end
    r_c0 = foot_radius_now * n0;
    r_c1 = foot_radius_now * n1;
    r_c2 = foot_radius_now * n2;
    r_c3 = foot_radius_now * n3;
    omega_w0 = R_pred * d0_omega(:, i);
    omega_w1 = R_pred * d1_omega(:, i);
    omega_w2 = R_pred * d2_omega(:, i);
    omega_w3 = R_pred * d3_omega(:, i);
    if use_true_foot_velocity_in_predict
        % 使用真实足部速度（支撑态有效）
        fv0_pred = c0 * d0_true_speed(:, i);
        fv1_pred = c1 * d1_true_speed(:, i);
        fv2_pred = c2 * d2_true_speed(:, i);
        fv3_pred = c3 * d3_true_speed(:, i);
    else
        % 使用角速度模型估计足部速度
        fv0_pred = c0 * (skew(omega_w0) * r_c0);
        fv1_pred = c1 * (skew(omega_w1) * r_c1);
        fv2_pred = c2 * (skew(omega_w2) * r_c2);
        fv3_pred = c3 * (skew(omega_w3) * r_c3);
    end
    d0_pred = d0 + fv0_pred * dt;
    d1_pred = d1 + fv1_pred * dt;
    d2_pred = d2 + fv2_pred * dt;
    d3_pred = d3 + fv3_pred * dt;
    Ac = [     zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3);
          skew(gravity), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3);
               zeros(3),   eye(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3);
               zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3);
               zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3);
               zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3);
               zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3), zeros(3)]; 
    Ac = blkdiag(Ac, zeros(6));
    Ac(1:end-6, end-5:end) = [         -R_, zeros(3);
                              -skew(v_)*R_,      -R_;
                              -skew(p_)*R_, zeros(3);
                              -skew(d0)*R_, zeros(3);
                              -skew(d1)*R_, zeros(3);
                              -skew(d2)*R_, zeros(3);
                              -skew(d3)*R_, zeros(3)];
    Ak = eye(size(Ac)) + Ac * dt;
    Lc = blkdiag(Adjoint(X), eye(6));
    Qc = blkdiag(Qg, Qa, zeros(3), (Qco+(1e4*eye(3).*(1-contact_0(i)))), (Qco+(1e4*eye(3).*(1-contact_1(i)))), (Qco+(1e4*eye(3).*(1-contact_2(i)))), (Qco+(1e4*eye(3).*(1-contact_3(i)))), Qbg, Qba);
    Qk = Ak * Lc * Qc * Lc' * Ak' * dt; 
    P_pred =  Ak * P * Ak' + Qk;
    [X_pred, theta_pred] = ConstructState(R_pred, v_pred, p_pred, d0_pred, d1_pred, d2_pred, d3_pred, bg_pred, ba_pred);
end

% ==========================================================
% 【全新优化】独立的、高效的、正交投影地磁测量更新函数
% ==========================================================
function [X_update, theta_update, P_update] = UpdateState_Mag_Projected(X_pred, theta_pred, P_pred, mag_meas, h_n, N_mag)
    % 1. 分离预测状态
    [R_pred, ~, ~, ~, ~, ~, ~, ~, ~] = SeperateState(X_pred, theta_pred);
    
    % 2. 正交投影：剔除平行于重力方向的地磁分量
    r_s_acc = R_pred' * [0; 0; 1];
    m = mag_meas(:);
    m_hat_s = m - dot(m, r_s_acc) * r_s_acc;
    if norm(m_hat_s) > 1e-6
        m_hat_s = m_hat_s / norm(m_hat_s);
    end
    
    % 3. 构造 RIEKF 观测残差
    Z = R_pred * m_hat_s - h_n;
    
    % 4. 构造严格的观测雅可比 H
    H = zeros(3, 27);
    % 关键修复 2：在左不变(Left-Invariant)框架下，H 必须使用先验参考向量 h_n
    H(:, 1:3) = skew(h_n); 
    
    % 5. 噪声协方差变换 (机体系 -> 导航系)
    V = R_pred * N_mag * R_pred';
    
    % 6. 标准 EKF 增益计算 (无任何迭代开销)
    S = H * P_pred * H' + V;
    K = P_pred * H' / S;
    
    % 7. 计算李代数扰动量
    delta = K * Z;
    
    % 8. 状态流形更新
    dX = exp_(delta(1:end-6));
    dtheta = delta(end-5:end);
    X_update = dX * X_pred;
    theta_update = theta_pred + dtheta;
    
    % 9. 协方差更新 (Joseph form，保证半正定)
    I = eye(size(P_pred));
    P_update = (I - K*H) * P_pred * (I - K*H)' + K * V * K';
end

% ==========================================================
% 鲁棒迭代足端更新函数 (供 UpdateState_forwardkinematics 调用)
% ==========================================================
function [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI)
    global NU_P_GLOBAL;
    
    num = 4;
    cnt = 4;
    bp =  chol(P_pred, 'lower');
    n=length(P_pred);
    X_Cell = repmat({X_pred}, 1, length(Y)/size(X_pred, 1));
    Z = blkdiag(X_Cell{:}) * Y - b;
    nu_p = NU_P_GLOBAL;
     while(num>0)
        if(num == cnt)
            x_=zeros(n,1); 
            x_tlast=zeros(n,1); 
        else
             x_tlast=x_t; 
        end
        num=num-1;
        dp= bp\x_;
        wp= bp\x_tlast;
        ep=dp-wp;
         Cx=diag(exp(-ep.*ep ./(2*nu_p.*nu_p)));
        for kk=1:n
            if(Cx(kk,kk)<0.0001)
                Cx(kk,kk)=0.0001;
            end   
        end
        P_1=bp/Cx*bp';
        S = H * P_1 * H' + N;
        K_1 = (P_1 * H')/S;
        x_t = K_1*PI*Z;
        xe=norm(x_t-x_tlast)/(norm(x_tlast)+0.001);
    end
        K=K_1;
        delta=x_t;
        dX = exp_(delta(1:end-6));
        dtheta = delta(end-5:end);
        X_update = dX * X_pred;
        theta_update = dtheta + theta_pred;
        I = eye(size(P_pred));
        P_update = (I - K*H) * P_pred * (I - K*H)' + K * N * K';
        out.iter=cnt-num;
        out.ep = ep;
        out.Cx=diag(Cx);
        out.nu_p = nu_p(:);
end

function [X_update, theta_update, P_update,out] = UpdateState_forwardkinematics(X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np)
    global NU_P_GLOBAL;
    
    [R_pred, v_pred, p_pred, d0, d1, d2, d3, bg_pred, ba_pred] = SeperateState(X_pred, theta_pred);
    
    if contact_0(i) == 1 && contact_1(i) == 1 && contact_2(i) == 1 && contact_3(i) == 1
        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0;
             d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0;
             d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0;
             d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];       
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3), zeros(3), zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np, zeros(3), zeros(3);
             zeros(3), zeros(3), R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), zeros(3), zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,27);
              zeros(3,9), eye(3), zeros(3,6), zeros(3,18);
              zeros(3,18), eye(3), zeros(3,6), zeros(3,9);
              zeros(3,27), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
   
    elseif contact_0(i) == 0 && contact_1(i) == 1 && contact_2(i) == 1 && contact_3(i) == 1
        Y = [d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0;
             d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0;
             d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3), zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,18);
              zeros(3,9), eye(3), zeros(3,6), zeros(3,9);
              zeros(3,18), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 1 && contact_1(i) == 0 && contact_2(i) == 1 && contact_3(i) == 1
        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0;
             d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0;
             d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3), zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,18);
              zeros(3,9), eye(3), zeros(3,6), zeros(3,9);
              zeros(3,18), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 1 && contact_1(i) == 1 && contact_2(i) == 0 && contact_3(i) == 1
        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0;
             d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0;
             d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3), zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,18);
              zeros(3,9), eye(3), zeros(3,6), zeros(3,9);
              zeros(3,18), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 1 && contact_1(i) == 1 && contact_2(i) == 1 && contact_3(i) == 0
        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0;
             d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0;
             d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3), zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,18);
              zeros(3,9), eye(3), zeros(3,6), zeros(3,9);
              zeros(3,18), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    
    elseif contact_0(i) == 0 && contact_1(i) == 0 && contact_2(i) == 1 && contact_3(i) == 1
        Y = [d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0;
             d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 0 && contact_1(i) == 1 && contact_2(i) == 0 && contact_3(i) == 1
        Y = [d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0;
             d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 0 && contact_1(i) == 1 && contact_2(i) == 1 && contact_3(i) == 0
        Y = [d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0;
             d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 1 && contact_1(i) == 0 && contact_2(i) == 0 && contact_3(i) == 1
        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0;
             d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 1 && contact_1(i) == 0 && contact_2(i) == 1 && contact_3(i) == 0
        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0;
             d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 1 && contact_1(i) == 1 && contact_2(i) == 0 && contact_3(i) == 0
        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0;
             d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    
    elseif contact_0(i) == 1 && contact_1(i) == 0 && contact_2(i) == 0 && contact_3(i) == 0
        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 0 && contact_1(i) == 1 && contact_2(i) == 0 && contact_3(i) == 0 
        Y = [d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 0 && contact_1(i) == 0 && contact_2(i) == 1 && contact_3(i) == 0
        Y = [d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    elseif contact_0(i) == 0 && contact_1(i) == 0 && contact_2(i) == 0 && contact_3(i) == 1
        Y = [d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);
    end
    if exist('out', 'var')
        if ~isfield(out, 'nu_p') || isempty(out.nu_p)
            out.nu_p = NU_P_GLOBAL;
        end
    else
        X_update = X_pred;
        theta_update = theta_pred;
        P_update = P_pred;
        out.iter = 0;
        out.ep = zeros(27,1);
        out.Cx = ones(27,1);
        out.nu_p = NU_P_GLOBAL;
    end
end

function [R_, v_, p_, d0, d1, d2, d3, bg_, ba_] = SeperateState(X, theta)
    R_ = X(1:3, 1:3);
    v_ = X(1:3, 4);
    p_ = X(1:3, 5);
    d0 = X(1:3, 6);
    d1 = X(1:3, 7);
    d2 = X(1:3, 8);
    d3 = X(1:3, 9);
    bg_ = theta(1:3);
    ba_ = theta(4:6);
end

function [X, theta] = ConstructState(R_, v_, p_, d0, d1, d2, d3, bg_, ba_)
    X = [R_, v_, p_, d0, d1, d2, d3;
        0, 0, 0, 1, 0, 0, 0, 0, 0;
        0, 0, 0, 0, 1, 0, 0, 0, 0;
        0, 0, 0, 0, 0, 1, 0, 0, 0;
        0, 0, 0, 0, 0, 0, 1, 0, 0;
        0, 0, 0, 0, 0, 0, 0, 1, 0;
        0, 0, 0, 0, 0, 0, 0, 0, 1];
    theta = [bg_; ba_];
end

function A = skew(v)
    A = [0, -v(3), v(2);
        v(3), 0, -v(1);
        -v(2), v(1), 0];
end

function exp_result = exp_(v)
    N = (length(v)-3) / 3;
    Lg = zeros(N + 3);
    Lg(1:3, :) = [skew(v(1:3)), reshape(v(4:end), 3, [])];
    exp_result = expm(Lg);
end

function Adjx = Adjoint(X)
    N = size(X, 2) - 3;
    R = X(1:3, 1:3);
    R_cell = repmat({R}, 1, N + 1);
    Adjx = blkdiag(R_cell{:});
    for i = 1:N
        Adjx(1 + 3*i:3 + 3*i, 1:3) = skew(X(1:3, 3 + i))*R;
    end
end

function euler_angles = RotationMatrixToEulerAngles(rotation_matrix)
    euler_angles = transpose(rotm2eul(rotation_matrix, 'ZYX'));
    euler_angles = rad2deg(euler_angles);
end

function euler_angles = QuaternionToEulerAngles(quaternion)
    x = quaternion(1);
    y = quaternion(2);
    z = quaternion(3);
    w = quaternion(4);
    norm = sqrt(x^2 + y^2 + z^2 + w^2);
    x = x / norm;
    y = y / norm;
    z = z / norm;
    w = w / norm;
    sinr_cosp = 2 * (w * x + y * z);
    cosr_cosp = 1 - 2 * (x * x + y * y);
    roll = atan2(sinr_cosp, cosr_cosp);
    sinp = 2 * (w * y - z * x);
    if abs(sinp) >= 1
        pitch = sign(sinp) * pi / 2;
    else
        pitch = asin(sinp);
    end
    siny_cosp = 2 * (w * z + x * y);
    cosy_cosp = 1 - 2 * (y * y + z * z);
    yaw = atan2(siny_cosp, cosy_cosp);
    euler_angles = transpose([roll, pitch, yaw]);
    euler_angles = rad2deg(euler_angles);
end

function rotation_matrix = QuaternionToRotationMatrix(quaternion)
    x = quaternion(1);
    y = quaternion(2);
    z = quaternion(3);
    w = quaternion(4);
    norm = sqrt(x^2 + y^2 + z^2 + w^2);
    x = x / norm;
    y = y / norm;
    z = z / norm;
    w = w / norm;
    rotation_matrix = [1 - 2*y^2 - 2*z^2, 2*x*y - 2*z*w, 2*x*z + 2*y*w;
                       2*x*y + 2*z*w, 1 - 2*x^2 - 2*z^2, 2*y*z - 2*x*w;
                       2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x^2 - 2*y^2];
end

function R = quaternionToRotationMatrix(quaternion)
    x = quaternion(1);
    y = quaternion(2);
    z = quaternion(3);
    w = quaternion(4);
    norm_q = sqrt(x^2 + y^2 + z^2 + w^2);
    x = x / norm_q;
    y = y / norm_q;
    z = z / norm_q;
    w = w / norm_q;
    R = [1 - 2*y^2 - 2*z^2, 2*x*y - 2*z*w, 2*x*z + 2*y*w;
         2*x*y + 2*z*w, 1 - 2*x^2 - 2*z^2, 2*y*z - 2*x*w;
         2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x^2 - 2*y^2];
end

function quaternion = rotationMatrixToQuaternion(R)
    if abs(det(R) - 1) > 1e-6
        error('Input matrix is not a valid rotation matrix');
    end
    trace_R = trace(R);
    if trace_R > 0
        S = sqrt(trace_R + 1.0) * 2;
        w = 0.25 * S;
        x = (R(3,2) - R(2,3)) / S;
        y = (R(1,3) - R(3,1)) / S;
        z = (R(2,1) - R(1,2)) / S;
    elseif (R(1,1) > R(2,2)) && (R(1,1) > R(3,3))
        S = sqrt(1.0 + R(1,1) - R(2,2) - R(3,3)) * 2;
        w = (R(3,2) - R(2,3)) / S;
        x = 0.25 * S;
        y = (R(1,2) + R(2,1)) / S;
        z = (R(1,3) + R(3,1)) / S;
    elseif R(2,2) > R(3,3)
        S = sqrt(1.0 + R(2,2) - R(1,1) - R(3,3)) * 2;
        w = (R(1,3) - R(3,1)) / S;
        x = (R(1,2) + R(2,1)) / S;
        y = 0.25 * S;
        z = (R(2,3) + R(3,2)) / S;
    else
        S = sqrt(1.0 + R(3,3) - R(1,1) - R(2,2)) * 2;
        w = (R(2,1) - R(1,2)) / S;
        x = (R(1,3) + R(3,1)) / S;
        y = (R(2,3) + R(3,2)) / S;
        z = 0.25 * S;
    end
    quaternion = [x, y, z, w];
end

function plot_mag_mn(R_true_quat_cols, mag_b, time_vec, num_steps)
    nm = min([num_steps, size(mag_b, 2), size(R_true_quat_cols, 2), numel(time_vec)]);
    if nm < 1, return; end
    t_plot = time_vec(1:nm);
    mag_plot = mag_b(:, 1:nm);
    m_n = nan(3, nm);
    for k = 1:nm
        if any(isnan(mag_plot(:, k))) || any(isnan(R_true_quat_cols(:, k)))
            continue; % 当前帧磁计或姿态无效，跳过该点
        end
        R_bn = QuaternionToRotationMatrix(R_true_quat_cols(:, k));
        m_n(:, k) = R_bn * mag_plot(:, k);
    end
    figure('Name', 'm^n (mag)');
    hold on;
    h = gobjects(6, 1);
    for d = 1:3
        valid_mn = ~isnan(m_n(d, :));
        h(d) = plot(t_plot(valid_mn), m_n(d, valid_mn), 'LineWidth', 1.0);
    end
    for d = 1:3
        valid_mb = ~isnan(mag_plot(d, :));
        h(3 + d) = plot(t_plot(valid_mb), mag_plot(d, valid_mb), '--', 'LineWidth', 1.0);
    end
    grid on; xlabel('Time (s)'); ylabel('m^n');
    legend(h, 'N', 'E', 'D', 'Nb', 'Eb', 'Db', 'Location', 'best');
    title('m^n = R_b^n m^b');
end

function rmse = compute_rmse(est, true_val)
    err = est - true_val;
    rmse = sqrt(mean(err.^2, 2));
end

function r_pick = pick_contact_vector(r_hist, idx)
    if isempty(r_hist)
        r_pick = [0; 0; 0.0265];
        return;
    end
    if size(r_hist, 2) >= idx
        r_pick = r_hist(:, idx);
    else
        r_pick = r_hist(:, 1);
    end
end

function n = normalize_normal_with_fallback(r_vec, n_fallback)
    n = r_vec(:);
    if norm(n) > 1e-9
        n = n / norm(n);
    else
        n = n_fallback(:);
    end
    if n(3) < 0
        n = -n;
    end
end

function shade_contact(ax, contact_flag, t, color, alpha)
    ylim_val = get(ax, 'YLim');
    idx_start = find(diff([0, contact_flag]) == 1);
    idx_end = find(diff([contact_flag, 0]) == -1);
    for k = 1:length(idx_start)
        t_start = t(idx_start(k));
        t_end = t(idx_end(k));
        patch(ax, [t_start, t_end, t_end, t_start], ...
              [ylim_val(1), ylim_val(1), ylim_val(2), ylim_val(2)], ...
              color, 'FaceAlpha', alpha, 'EdgeColor', 'none');
    end
end

function plot_results(time, p_history, position_true_resampled, o_history, o_true)
    figure;
    x1 = subplot(3, 1, 1);
    plot(time, p_history(1, :), 'b', time, position_true_resampled(1, :), 'r');
    title('Position - X'); legend('Computed', 'True');
    x2 = subplot(3, 1, 2);
    plot(time, p_history(2, :), 'b', time, position_true_resampled(2, :), 'r');
    title('Position - Y'); legend('Computed', 'True');    
    x3 = subplot(3, 1, 3);
    plot(time, p_history(3, :), 'b', time, position_true_resampled(3, :), 'r');
    title('Position - Z'); legend('Computed', 'True');
    linkaxes([x1, x2, x3], 'x');
    
    figure('Name', 'IEKF-MKC Base Position 3D');
    plot3(position_true_resampled(1, :), position_true_resampled(2, :), position_true_resampled(3, :), 'r-', 'LineWidth', 1.6);
    hold on;
    plot3(p_history(1, :), p_history(2, :), p_history(3, :), 'b-', 'LineWidth', 1.6);
    grid on; axis equal; view(45, 24); hold off;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title('Base Position: 3D Trajectory'); legend('Ground truth', 'Estimated');
    
    figure;
    x1 = subplot(3, 1, 1);
    plot(time, o_history(3, :), 'b', time, o_true(1, :), 'r');
    title('Orientation - Roll'); legend('Computed', 'True');
    x2 = subplot(3, 1, 2);
    plot(time, o_history(2, :), 'b', time, o_true(2, :), 'r');
    title('Orientation - Pitch'); legend('Computed', 'True');
    x3 = subplot(3, 1, 3);
    plot(time, o_history(1, :), 'b', time, o_true(3, :), 'r');
    title('Orientation - Yaw'); legend('Computed', 'True');
    linkaxes([x1, x2, x3], 'x');
    
    figure;
    plot(position_true_resampled(1, :), position_true_resampled(2, :), 'r-', 'LineWidth', 1.5);
    hold on;
    plot(p_history(1, :), p_history(2, :), 'b', 'LineWidth', 1.5);
    title('2D Trajectory - XY Plane'); xlabel('X Position'); ylabel('Y Position');
    legend('True', 'Computed'); hold off;
end

function M = read_spreadsheet(filepath)
% read_spreadsheet  读取 .xlsx/.xls 或文本表格（CSV/制表符分隔）。
%   先按 Excel 工作簿读；若失败（如 .xls 实为文本或格式不兼容），再按文本表格读。
%   M = read_spreadsheet(filepath)
try
    M = readmatrix(filepath);
catch e1
    try
        % 部分 .xls 实为 CSV/制表符等，按文本读
        M = readmatrix(filepath, 'FileType', 'text');
    catch
        try
            T = readtable(filepath, 'FileType', 'text', 'VariableNamingRule', 'preserve');
            M = table2array(T);
        catch e3
            rethrow(e1);
        end
    end
end
end
