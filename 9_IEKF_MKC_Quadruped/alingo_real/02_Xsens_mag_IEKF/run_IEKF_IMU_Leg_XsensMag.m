clear;
clc;
close all;

% ========================================================================
% !!! 新手只修改这里：把下面路径改成要运行的数据集文件夹 !!!
dataset_path = 'D:\1work\dataset\alingo_real\02_Xsens_mag_IEKF\datasets\straight_3p1m_55-07';
% ========================================================================

required_files = {'imu.xlsx', 'leg_data.xlsx', 'ground_truth.xlsx', ...
                  'xsense_imu.xlsx', 'xsense_mag.xlsx'};
if ~isfolder(dataset_path)
    error('数据集文件夹不存在：%s', dataset_path);
end
missing_files = {};
for file_index = 1:numel(required_files)
    required_path = fullfile(dataset_path, required_files{file_index});
    if ~isfile(required_path)
        missing_files{end + 1} = required_files{file_index}; %#ok<SAGROW>
    end
end
if ~isempty(missing_files)
    error('缺失以下必需文件：\n%s', strjoin(missing_files, newline));
end

script_dir = fileparts(mfilename('fullpath'));
[~, dataset_name] = fileparts(dataset_path);
output_folder = fullfile(script_dir, 'validation_results', dataset_name, 'with_mag');
if ~isfolder(output_folder)
    mkdir(output_folder);
end

% Load sensor and ground-truth data.
data_folder = dataset_path;
% read data
imu_path = fullfile(data_folder, 'imu.xlsx');
ground_truth_path = fullfile(data_folder, 'ground_truth.xlsx');
leg_data_path = fullfile(data_folder, 'leg_data.xlsx');
mag_path=fullfile(data_folder, 'xsense_mag.xlsx');
xsense_path=fullfile(data_folder, 'xsense_imu.xlsx');
imu_data = readmatrix(imu_path);
ground_truth_data = readmatrix(ground_truth_path);
leg_data = readmatrix(leg_data_path);
% xsense data
mag_data= readmatrix(mag_path);
xsense_imu= readmatrix(xsense_path);
lenimu=length(xsense_imu);
lenmag=length(mag_data);
lenvalid=min(lenimu,lenmag*4);
% 保持已验证的 400 Hz Xsens IMU 处理与真实 100 Hz 磁更新。
xsense_imu_fs = 400;
mag_fs = 100;
t_imu=0:1/xsense_imu_fs:(lenvalid-1)/xsense_imu_fs;
% time alignment
len=min(size(imu_data,1),size(leg_data,1));
imu_data = imu_data(1:len, :);
leg_data = leg_data(1:len, :);
dt = t_imu(end)/(len-1);
time = 0:dt:t_imu(end);
time_plot = time;
% ground truth data
dt_true = time(end)/(length(ground_truth_data)-1);
end_time = (length(ground_truth_data)-1)*dt_true;
time_true = (0:length(ground_truth_data)-1)*dt_true;
%
num_steps = length(time);
num_steps_true = length(time_true);
fprintf('num_steps = %d\n', num_steps);
fprintf('num_steps true = %d\n', num_steps_true);

% IMU and ground-truth signals.
acce_ = transpose(imu_data(:, 2:4));
gyro_ = transpose(imu_data(:, 5:7));
position_true = ground_truth_data(:, 2:4)';
R_true = ground_truth_data(:, 5:8)';

% 将xsense_imu和mag_data重采样到time频率，并与四足IMU做对比绘图。
xsense_imu_valid = xsense_imu(1:lenvalid, :);
imu_per_mag = round(xsense_imu_fs / mag_fs);
mag_sync_cnt = min(size(mag_data, 1), floor(lenvalid / imu_per_mag));
mag_data_valid = mag_data(1:mag_sync_cnt, :);
xsense_sync_idx = 1:imu_per_mag:(imu_per_mag * mag_sync_cnt);
t_mag_sync = t_imu(xsense_sync_idx);

xsense_acc_raw = xsense_imu_valid(:, 2:4).';
xsense_gyro_raw = xsense_imu_valid(:, 5:7).';
xsense_quat=xsense_imu_valid(:, 8:11).'; % x y z w
mag_raw = mag_data_valid(:, 2:4).';

xsense_acc_resampled = interp1(t_imu, xsense_acc_raw.', time_plot, 'linear', 'extrap').';
xsense_gyro_resampled = interp1(t_imu, xsense_gyro_raw.', time_plot, 'linear', 'extrap').';
xsense_quat_resampled = interp1(t_imu, xsense_quat.', time_plot, 'linear', 'extrap').';

n_quat = size(xsense_quat_resampled, 2);
Qnxsens = zeros(4, n_quat);
for k = 1:n_quat
    qk = xsense_quat_resampled(:, k) / norm(xsense_quat_resampled(:, k));
    Qnxsens(:, k) = qk;
end

% 将ground truth重采样到time频率
R_true_resampled = R_true(:, 1:num_steps_true);
time_plot = (0:num_steps-1) * dt;
% 磁力计使用原始 100 Hz 采样：在估计时间轴上仅保留真实采样点，其余补 NaN。
mag_ = nan(3, num_steps);
idx_mag_on_plot = round(t_mag_sync / dt) + 1;
valid_mag = (idx_mag_on_plot >= 1) & (idx_mag_on_plot <= num_steps);
mag_(:, idx_mag_on_plot(valid_mag)) = mag_raw(:, valid_mag);


% ground truth euler angle
quat_wxyz = [Qnxsens(4, :).', Qnxsens(1, :).', Qnxsens(2, :).', Qnxsens(3, :).'];
eul_xsense_rad = quat2eul(quat_wxyz, 'XYZ');
o_xsense = rad2deg(eul_xsense_rad.');  % 3 x num_steps, quat2eul returns N×3

% Ground truth orientation: columns [x; y; z; w], same as xsense_quat; use quat2eul('XYZ') like o_xsense.
gt_q_norm = R_true_resampled ./ vecnorm(R_true_resampled, 2, 1);
quat_wxyz_gt = [gt_q_norm(4, :).', gt_q_norm(1, :).', gt_q_norm(2, :).', gt_q_norm(3, :).'];
eul_true_rad = quat2eul(quat_wxyz_gt, 'XYZ');
o_true = rad2deg(eul_true_rad.');  % 3 x num_steps_true
for ai = 1:3
    o_true(ai, :) = rad2deg(unwrap(deg2rad(o_true(ai, :))));
end

o_true_on_time = interp1(time_true, o_true.', time_plot, 'linear', 'extrap').';

t= time_plot; ox=o_xsense; og=o_true_on_time;
% xsense to ground truth
Rxg = eul2rotm(deg2rad([0, 0, 138]), 'XYZ'); % emperical transformation
N_rxg = size(Qnxsens, 2);
o_xsense_rxg = zeros(3, N_rxg);
for k = 1:N_rxg
    R_xk = quaternionToRotationMatrix(Qnxsens(:, k).');
    R_rot =  R_xk*Rxg;
    o_xsense_rxg(:, k) = rad2deg(transpose(rotm2eul(R_rot, 'XYZ')));
end
for ai = 1:3
    o_xsense_rxg(ai, :) = rad2deg(unwrap(deg2rad(o_xsense_rxg(ai, :))));
end

% magnerometer in the quadruped robot frame
mag_g = Rxg.' * mag_;
% xsense yaw angle
o_sense_g=o_xsense_rxg;

plot_orientation_rxg_vs_gt(time_plot, o_xsense_rxg, o_true_on_time);
plot_mag_g_xs_gt_nav(time_plot, mag_, Rxg, Qnxsens, time_true, R_true(:, 1:num_steps_true));

% coordinate transformation
a_R = [-1,0,0;0,-1,0;0,0,1];

%%
gyro_noise_std = 0.002*ones(3,1);
gyro_bias_noise_std = 0.001*ones(3,1)*10;

accel_noise_std = 0.04*ones(3,1);
accel_bias_noise_std = 0.001*ones(3,1);

contact_noise_std = 0.09*ones(3,1)*1;
encoder_noise_std = deg2rad(0.5)*ones(3,1);

base_pose_std = [0.01*ones(3,1); 0.01*ones(3,1)];
base_velocity_std = 0.1*ones(3,1);
contact_position_std = 1.0*ones(3,1);
gyro_bias_std = 0.01*ones(3,1);
accel_bias_std = 1*ones(3,1);
forward_kinematics_std = 0.3*ones(3,1);
global NU_P_GLOBAL;
NU_P_GLOBAL = [10000*ones(9,1); 3*ones(12,1); 10000*ones(3,1); 10000*ones(3,1)];

noise_scale = 0.0001;

% Process and measurement covariance matrices.
Qg = diag(gyro_noise_std.^2) * noise_scale;
Qbg = diag(gyro_bias_noise_std.^2) * noise_scale;
Qa = diag(accel_noise_std.^2) * noise_scale;
Qba = diag(accel_bias_noise_std.^2) * noise_scale;
Qco = diag(contact_noise_std.^2) * noise_scale;
Qe = diag(encoder_noise_std.^2) * noise_scale;
Np = diag(forward_kinematics_std.^2) * noise_scale;
% === 地磁计（与 iekf_vb_mag_decouple 一致；量测为四足机体系 mag_g）===
mag_noise_std = 10 * ones(3, 1);
N_mag = diag(mag_noise_std.^2) * noise_scale;

global NU_MAG_GLOBAL;

NU_MAG_GLOBAL = 0.001*ones(3,1);  % robust scale for magnetometer measurement covariance only


% Initial state.
init_R = quaternionToRotationMatrix(ground_truth_data(1, 5:8));
% Align initial pose to the filter internal coordinate frame.
p_ =  transpose(ground_truth_data(1, 2:4)) + [0; 0; 0.0];
v_ = [0; 0; 0];
R_ =  init_R;
ba_ = [1; 1; 1] * 3.552e-04;
bg_ = [1; 1; 1] * 1.655e-05;
gravity = [0; 0; -9.82];


% History buffers.
p_history = zeros(3, num_steps);
v_history = zeros(3, num_steps);
R_history = zeros(3, num_steps);
o_history = zeros(3, num_steps);
q_history = zeros(4, num_steps);
Cx_history = zeros(27, num_steps);
ep_history = nan(27, num_steps);
er_history = nan(3, num_steps);
Cy_history = nan(3, num_steps);

position_true_resampled = position_true(:, 1:num_steps_true);
[position_true_resampled, gt_fix_info] = fix_single_gt_position_outlier(position_true_resampled, time_true);
if gt_fix_info.found
    fprintf('Ground truth outlier fixed at idx=%d, t=%.3f s (axis=%s)\n', ...
        gt_fix_info.index, gt_fix_info.time, gt_fix_info.axis_name);
else
    fprintf('No obvious ground truth position outlier detected.\n');
end

% Leg kinematics and contact signals.
d0_measure_pos = leg_data(:, 2:4)';
d1_measure_pos = leg_data(:, 15:17)';
d2_measure_pos = leg_data(:, 28:30)';
d3_measure_pos = leg_data(:, 41:43)';

d0_measure_speed = leg_data(:, 5:7)';
d1_measure_speed = leg_data(:, 18:20)';
d2_measure_speed = leg_data(:, 31:33)';
d3_measure_speed = leg_data(:, 44:46)';

d0_omega = leg_data(:, 8:10)';
d1_omega = leg_data(:, 21:23)';
d2_omega = leg_data(:, 34:36)';
d3_omega = leg_data(:, 47:49)';
% Smooth leg angular velocity (time dimension) to suppress high-frequency noise.
foot_radius = 0.0265*0.8;
r_contact_world = [0; 0; foot_radius];

d0_force = leg_data(:, 11:13)';
d1_force = leg_data(:, 24:26)';
d2_force = leg_data(:, 37:39)';
d3_force = leg_data(:, 50:52)';

contact_0 = leg_data(:, 14)';
contact_1 = leg_data(:, 27)';
contact_2 = leg_data(:, 40)';
contact_3 = leg_data(:, 53)';

% Initial foothold states.
% Use first-frame FK to initialize footholds in world frame.
d0 = p_ + R_ * d0_measure_pos(1:3, 1);
d1 = p_ + R_ * d1_measure_pos(1:3, 1);
d2 = p_ + R_ * d2_measure_pos(1:3, 1);
d3 = p_ + R_ * d3_measure_pos(1:3, 1);

% Initial covariance.
P = blkdiag(diag(base_pose_std(1:3).^2), ...
                  diag(base_velocity_std.^2), ...
                  diag(base_pose_std(4:6).^2), ...
                  diag(contact_position_std.^2), ...
                  diag(contact_position_std.^2), ...
                  diag(contact_position_std.^2), ...
                  diag(contact_position_std.^2), ...
                  diag(gyro_bias_std.^2),...
                  diag(accel_bias_std.^2)) * noise_scale;

% 动捕四元数对齐到估计时间轴（用于 h_n；符号连续化减轻线性插值破坏）
gt_q_src = R_true(:, 1:num_steps_true);
for k = 2:size(gt_q_src, 2)
    if dot(gt_q_src(:, k), gt_q_src(:, k - 1)) < 0
        gt_q_src(:, k) = -gt_q_src(:, k);
    end
end
gt_quat_on_plot = interp1(time_true, gt_q_src.', time_plot, 'linear', 'extrap').';
gt_quat_on_plot = gt_quat_on_plot ./ max(vecnorm(gt_quat_on_plot, 2, 1), eps);
for k = 2:size(gt_quat_on_plot, 2)
    if dot(gt_quat_on_plot(:, k), gt_quat_on_plot(:, k - 1)) < 0
        gt_quat_on_plot(:, k) = -gt_quat_on_plot(:, k);
    end
end

% === 水平基准地磁 h_n（vb：前若干帧 R_gt * m^b -> nav，再去掉垂直分量）===
valid_mag_idx = find(all(~isnan(mag_g), 1));
num_mag_for_hn = min(20, numel(valid_mag_idx));
use_mag_update = true;
if use_mag_update
    m_n_hist = nan(3, num_mag_for_hn);
    for kk = 1:num_mag_for_hn
        idx_k = valid_mag_idx(kk);
        Rk_true = QuaternionToRotationMatrix(gt_quat_on_plot(:, idx_k));
        m_n_hist(:, kk) = Rk_true * mag_g(:, idx_k);
    end
    m_n_mean = mean(m_n_hist, 2, 'omitnan');
    h_n = m_n_mean - dot(m_n_mean, [0; 0; 1]) * [0; 0; 1];
    h_n_norm = norm(h_n);
    if h_n_norm > 1e-9
        h_n = h_n / h_n_norm;
    else
        use_mag_update = false;
    end
end
if ~use_mag_update
    h_n = [1; 0; 0];
    warning('Insufficient/invalid MAG (mag_g) for h_n. Magnetometer update disabled.');
else
    fprintf('h_n computed from first %d valid mag_g samples (vb-style).\n', num_mag_for_hn);
    fprintf('h_n (unit, nav horizontal ref) = [%.6f, %.6f, %.6f]^T\n', h_n(1), h_n(2), h_n(3));
end

% Main IEKF loop.
for i = 1:num_steps

    % First step uses initialized state.
    if i == 1
        [X, theta] = ConstructState(R_, v_, p_, d0, d1, d2, d3, bg_, ba_);
        [X_pred, theta_pred, P_pred] = PredictState(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
            d0_omega, d1_omega, d2_omega, d3_omega, r_contact_world, Qg, Qa, Qco, Qbg, Qba);
        if use_mag_update && all(~isnan(mag_g(:, i)))
            [X_upd_mag, theta_upd_mag, P_upd_mag, out_mag] = UpdateState_Mag_Projected(X_pred, theta_pred, P_pred, mag_g(:, i), h_n, N_mag);
        else
            X_upd_mag = X_pred;
            theta_upd_mag = theta_pred;
            P_upd_mag = P_pred;
            out_mag = struct('er', nan(3,1), 'Cy', nan(3,1), 'iter', 0);
        end
        [X_update, theta_update, P_update, out] = UpdateState_forwardkinematics(X_upd_mag, theta_upd_mag, P_upd_mag, contact_0, contact_1, contact_2, contact_3, d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np);

        % Save estimated states.
        p_history(:, i) = a_R * X_update(1:3, 5) + [0;0;0.0];
        v_history(:, i) = X_update(1:3, 4);
        o_history(:, i) = a_R * RotationMatrixToEulerAngles(X_update(1:3, 1:3));
        q_history(:, i) =  eulerToQuaternion(o_history(:, i));
        Cx_history(:, i) = out.Cx;
        ep_history(:, i) = out.ep;
        er_history(:, i) = out_mag.er;
        Cy_history(:, i) = out_mag.Cy;

    % Later steps start from previous posterior.
    else
        X = X_update;
        theta = theta_update;
        P = P_update;
        [X_pred, theta_pred, P_pred] = PredictState(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
            d0_omega, d1_omega, d2_omega, d3_omega, r_contact_world, Qg, Qa, Qco, Qbg, Qba);
        if use_mag_update && all(~isnan(mag_g(:, i)))
            [X_upd_mag, theta_upd_mag, P_upd_mag, out_mag] = UpdateState_Mag_Projected(X_pred, theta_pred, P_pred, mag_g(:, i), h_n, N_mag);
        else
            X_upd_mag = X_pred;
            theta_upd_mag = theta_pred;
            P_upd_mag = P_pred;
            out_mag = struct('er', nan(3,1), 'Cy', nan(3,1), 'iter', 0);
        end
        [X_update, theta_update, P_update, out] = UpdateState_forwardkinematics(X_upd_mag, theta_upd_mag, P_upd_mag, contact_0, contact_1, contact_2, contact_3, d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np);

        % Save estimated states.
        p_history(:, i) = a_R * X_update(1:3, 5) + [0;0;0.0];
        v_history(:, i) = X_update(1:3, 4);
        o_history(:, i) = a_R * RotationMatrixToEulerAngles(X_update(1:3, 1:3));
        q_history(:, i) =  eulerToQuaternion(o_history(:, i));
        Cx_history(:, i) = out.Cx;
        ep_history(:, i) = out.ep;
        er_history(:, i) = out_mag.er;
        Cy_history(:, i) = out_mag.Cy;

    end
end

% Repair occasional single-point jumps on GT attitude before visualization/RMSE.
[o_true_repaired, jump_fix_count] = repair_attitude_jump_spikes(o_true);

% Visualize estimate and ground truth.
plot_results(time_plot, p_history, time_true, position_true_resampled, o_history, o_true_repaired);
plot_ep_cx_stance(time_plot, ep_history, Cx_history, contact_0, contact_1, contact_2, contact_3);
plot_er_cy_mag(time_plot, er_history, Cy_history, mag_g);

% RMSE evaluation on a unified time axis (ground truth interpolated to estimator timeline).
position_true_interp = interp1(time_true, position_true_resampled.', time_plot, 'linear', 'extrap').';
p_err = p_history - position_true_interp;
rmse_pos_xyz = sqrt(mean(p_err.^2, 2));
rmse_pos_3d = sqrt(mean(sum(p_err.^2, 1)));

% Attitude RMSE order: Yaw / Pitch / Roll.
yaw_est = o_history(3, :);
pitch_est = o_history(2, :);
roll_est = o_history(1, :);

yaw_true_interp = interp1(time_true, (o_true_repaired(3, :)).', time_plot, 'linear', 'extrap');
pitch_true_interp = interp1(time_true, (o_true_repaired(2, :)).', time_plot, 'linear', 'extrap');
roll_true_interp = interp1(time_true, (o_true_repaired(1, :)).', time_plot, 'linear', 'extrap');
yaw_true_interp = yaw_true_interp(:).';
pitch_true_interp = pitch_true_interp(:).';
roll_true_interp = roll_true_interp(:).';

att_err = [yaw_est - yaw_true_interp;
           pitch_est - pitch_true_interp;
           roll_est - roll_true_interp];
att_err = mod(att_err + 180, 360) - 180;
rmse_att_ypr = sqrt(mean(att_err.^2, 2));
rmse_att_combined = sqrt(mean(rmse_att_ypr.^2));

fprintf('=== RMSE (IEKF) ===\n');
fprintf('Position RMSE X/Y/Z: %.4f, %.4f, %.4f m\n', rmse_pos_xyz(1), rmse_pos_xyz(2), rmse_pos_xyz(3));
fprintf('Position RMSE 3D: %.4f m\n', rmse_pos_3d);
fprintf('Attitude RMSE Yaw/Pitch/Roll: %.4f, %.4f, %.4f deg\n', rmse_att_ypr(1), rmse_att_ypr(2), rmse_att_ypr(3));
fprintf('Attitude RMSE combined: %.4f deg\n', rmse_att_combined);
fprintf('GT attitude jump fixes Roll/Pitch/Yaw: %d, %d, %d points\n', jump_fix_count(1), jump_fix_count(2), jump_fix_count(3));

RMSE = struct( ...
    'position_xyz_m', rmse_pos_xyz, ...
    'position_3d_m', rmse_pos_3d, ...
    'attitude_ypr_deg', rmse_att_ypr, ...
    'attitude_combined_deg', rmse_att_combined);
save(fullfile(output_folder, 'result.mat'), ...
    'p_history', 'o_history', 'RMSE', 'dataset_path');

drawnow;
figures = findall(groot, 'Type', 'figure');
for figure_index = 1:numel(figures)
    png_name = sprintf('figure_%02d.png', figure_index);
    saveas(figures(figure_index), fullfile(output_folder, png_name));
end

fprintf('\n运行完成：有磁 IEKF 结果和图像已保存。\n');
fprintf('输出目录：%s\n', output_folder);


% 正交投影地磁更新（与 iekf_vb_mag_decouple.UpdateState_Mag_Projected 一致）
function [X_update, theta_update, P_update, out_mag] = UpdateState_Mag_Projected(X_pred, theta_pred, P_pred, mag_meas, h_n, N_mag)
    global NU_MAG_GLOBAL;
    [R_pred, ~, ~, ~, ~, ~, ~, ~, ~] = SeperateState(X_pred, theta_pred);
    r_s_acc = R_pred' * [0; 0; 1];
    m = mag_meas(:);
    m_hat_s = m - dot(m, r_s_acc) * r_s_acc;
    if norm(m_hat_s) > 1e-6
        m_hat_s = m_hat_s / norm(m_hat_s);
    end
    Z = R_pred * m_hat_s - h_n;
    H = zeros(3, 27);
    H(:, 1:3) = skew(h_n);
    V = R_pred * N_mag * R_pred';

    % Robust strategy on MEASUREMENT covariance only (iterative reweighting).
    num = 4;
    cnt = 4;
    n = length(P_pred);
    br = chol(V + 1e-12 * eye(3), 'lower');
    nu_mag = NU_MAG_GLOBAL(:);

    while(num > 0)
        if(num == cnt)
            x_ = zeros(n,1);
            x_tlast = zeros(n,1);
        else
            x_tlast = x_t;
        end
        num = num - 1;
        dr = br \ Z;
        wr = br \ (Z - H * x_tlast);
        er = dr - wr;
        Cy = diag(exp(-er.*er ./(2*nu_mag.*nu_mag)));
        for kk = 1:3
            if(Cy(kk,kk) < 0.0001)
                Cy(kk,kk) = 0.0001;
            end
        end
        V_1 = br/Cy*br';
        S = H * P_pred * H' + V_1;
        K_1 = (P_pred * H')/S;
        x_t = K_1 * Z;
        xe = norm(x_t-x_tlast)/(norm(x_tlast)+0.001); %#ok<NASGU>
    end
    K = K_1;
    delta = x_t;
    dX = exp_(delta(1:end-6));
    dtheta = delta(end-5:end);
    X_update = dX * X_pred;
    theta_update = theta_pred + dtheta;
    I = eye(size(P_pred));
    % Joseph update uses ORIGINAL magnetometer covariance (not inflated V_1).
    P_update = (I - K * H) * P_pred * (I - K * H)' + K * V * K';
    out_mag = struct('er', er(:), 'Cy', diag(Cy), 'iter', cnt - num);
end

% State propagation.
function [X_pred, theta_pred, P_pred] = PredictState(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
    d0_omega, d1_omega, d2_omega, d3_omega, r_contact_world, Qg, Qa, Qco, Qbg, Qba)

    [R_, v_, p_, d0, d1, d2, d3, bg_, ba_] = SeperateState(X, theta);
    R_pred = R_ * expm(skew((gyro_(1:3, i) - bg_) * dt));
    v_pred = v_ + gravity * dt + R_ * (acce_(1:3, i) - ba_) * dt;
    p_pred = p_ + v_ * dt + 0.5 * gravity * dt *dt+ 0.5 * R_ * (acce_(1:3, i) - ba_) * dt * dt;
    bg_pred = bg_;
    ba_pred = ba_;
    c0 = contact_0(i) > 0.5;
    c1 = contact_1(i) > 0.5;
    c2 = contact_2(i) > 0.5;
    c3 = contact_3(i) > 0.5;
    r_c = r_contact_world(:);
    omega_w0 = R_pred * d0_omega(:, i);
    omega_w1 = R_pred * d1_omega(:, i);
    omega_w2 = R_pred * d2_omega(:, i);
    omega_w3 = R_pred * d3_omega(:, i);
    fv0_pred = c0 * (skew(omega_w0) * r_c);
    fv1_pred = c1 * (skew(omega_w1) * r_c);
    fv2_pred = c2 * (skew(omega_w2) * r_c);
    fv3_pred = c3 * (skew(omega_w3) * r_c);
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
    [X_pred, theta_pred] =  ConstructState(R_pred, v_pred, p_pred, d0_pred, d1_pred, d2_pred, d3_pred, bg_pred, ba_pred);

end


% Generic IEKF update.
function [X_update, theta_update, P_update, out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI)
    global NU_P_GLOBAL UPDATE_DIAG_LAST;

    num = 4;
    cnt = 4;
    bp = chol(P_pred, 'lower');
    br = chol(N, 'lower');
    n = length(P_pred);
    m = length(N);
    X_Cell = repmat({X_pred}, 1, length(Y)/size(X_pred, 1));
    Z = blkdiag(X_Cell{:}) * Y - b;
    nu_p = NU_P_GLOBAL;

    while(num > 0)
        if(num == cnt)
            x_ = zeros(n,1);
            x_tlast = zeros(n,1);
        else
            x_tlast = x_t;
        end
        num = num - 1;
        dp = bp \ x_;
        wp = bp \ x_tlast;
        ep = dp - wp;
        Cx = diag(exp(-ep.*ep ./(2*nu_p.*nu_p)));

        for kk = 1:n
            if(Cx(kk,kk) < 0.0001)
                Cx(kk,kk) = 0.0001;
            end
        end

        P_1 = bp/Cx*bp';
        S = H * P_1 * H' + N;
        K_1 = (P_1 * H')/S;
        x_t = K_1*PI*Z;
        xe = norm(x_t-x_tlast)/(norm(x_tlast)+0.001);
    end
    K = K_1;
    delta = x_t;
    dX = exp_(delta(1:end-6));
    dtheta = delta(end-5:end);
    X_update = dX * X_pred;
    theta_update = dtheta + theta_pred;
    I = eye(size(P_pred));
    P_update = (I - K*H) * P_pred * (I - K*H)' + K * N * K';
    out.iter = cnt-num;
    out.ep = ep;
    out.Cx = diag(Cx);
    out.nu_p = nu_p(:);
    UPDATE_DIAG_LAST = out;
end


% Contact-aware forward-kinematics update.
function [X_update, theta_update, P_update, out] = UpdateState_forwardkinematics(X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np)
    global NU_P_GLOBAL UPDATE_DIAG_LAST;
    UPDATE_DIAG_LAST = [];

    [R_pred, v_pred, p_pred, d0, d1, d2, d3, bg_pred, ba_pred] = SeperateState(X_pred, theta_pred);

    % Four-leg contact.
    if contact_0(i) > 0.5 && contact_1(i) > 0.5 && contact_2(i) > 0.5 && contact_3(i) > 0.5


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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);


    % Three-leg contact.
    elseif contact_0(i) <= 0.5 && contact_1(i) > 0.5 && contact_2(i) > 0.5 && contact_3(i) > 0.5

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) > 0.5 && contact_1(i) <= 0.5 && contact_2(i) > 0.5 && contact_3(i) > 0.5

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) > 0.5 && contact_1(i) > 0.5 && contact_2(i) <= 0.5 && contact_3(i) > 0.5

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) > 0.5 && contact_1(i) > 0.5 && contact_2(i) > 0.5 && contact_3(i) <= 0.5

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);


    % Two-leg contact.
    elseif contact_0(i) <= 0.5 && contact_1(i) <= 0.5 && contact_2(i) > 0.5 && contact_3(i) > 0.5

        Y = [d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0;
             d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) <= 0.5 && contact_1(i) > 0.5 && contact_2(i) <= 0.5 && contact_3(i) > 0.5

        Y = [d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0;
             d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) <= 0.5 && contact_1(i) > 0.5 && contact_2(i) > 0.5 && contact_3(i) <= 0.5

        Y = [d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0;
             d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) > 0.5 && contact_1(i) <= 0.5 && contact_2(i) <= 0.5 && contact_3(i) > 0.5

        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0;
             d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) > 0.5 && contact_1(i) <= 0.5 && contact_2(i) > 0.5 && contact_3(i) <= 0.5

        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0;
             d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) > 0.5 && contact_1(i) > 0.5 && contact_2(i) <= 0.5 && contact_3(i) <= 0.5

        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0;
             d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6);
             zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6)];
        N = [R_pred*Qe*R_pred' + Np, zeros(3);
             zeros(3), R_pred*Qe*R_pred' + Np];
        PI = [eye(3), zeros(3,6), zeros(3,9);
              zeros(3,9), eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);


    % Single-leg contact.
    elseif contact_0(i) > 0.5 && contact_1(i) <= 0.5 && contact_2(i) <= 0.5 && contact_3(i) <= 0.5

        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) <= 0.5 && contact_1(i) > 0.5 && contact_2(i) <= 0.5 && contact_3(i) <= 0.5

        Y = [d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) <= 0.5 && contact_1(i) <= 0.5 && contact_2(i) > 0.5 && contact_3(i) <= 0.5

        Y = [d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);

    elseif contact_0(i) <= 0.5 && contact_1(i) <= 0.5 && contact_2(i) <= 0.5 && contact_3(i) > 0.5

        Y = [d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI);


    end
    if isempty(UPDATE_DIAG_LAST)
        X_update = X_pred;
        theta_update = theta_pred;
        P_update = P_pred;
        out = struct('ep', zeros(27,1), 'Cx', ones(27,1), 'nu_p', NU_P_GLOBAL);
    elseif ~exist('out', 'var')
        out = UPDATE_DIAG_LAST;
    end
end


% Decompose state matrix and bias vector.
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


% Construct state matrix and bias vector.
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

function rmse_xyz = compute_rmse(p_est, p_true)
    err = p_est - p_true;
    rmse_xyz = sqrt(mean(err.^2, 2));
end
% Euler angles to rotation matrix.
function rotation_matrix = EulerAnglesToRotationMatrix(euler_angles)

    roll = euler_angles(1);
    pitch = euler_angles(2);
    yaw = euler_angles(3);
    Rx = [1, 0, 0; 0, cos(roll), -sin(roll); 0, sin(roll), cos(roll)];
    Ry = [cos(pitch), 0, sin(pitch); 0, 1, 0; -sin(pitch), 0, cos(pitch)];
    Rz = [cos(yaw), -sin(yaw), 0; sin(yaw), cos(yaw), 0; 0, 0, 1];
    rotation_matrix = Rx * Ry * Rz;

end


% Skew-symmetric matrix.
function A = skew(v)

    A = [0, -v(3), v(2);
        v(3), 0, -v(1);
        -v(2), v(1), 0];

end


% Exponential map on the matrix Lie group.
function exp_result = exp_(v)

    N = (length(v)-3) / 3;
    Lg = zeros(N + 3);
    Lg(1:3, :) = [skew(v(1:3)), reshape(v(4:end), 3, [])];
    exp_result = expm(Lg);

end


% Adjoint mapping.
function Adjx = Adjoint(X)

    N = size(X, 2) - 3;
    R = X(1:3, 1:3);
    R_cell = repmat({R}, 1, N + 1);
    Adjx = blkdiag(R_cell{:});
    for i = 1:N
        Adjx(1 + 3*i:3 + 3*i, 1:3) = skew(X(1:3, 3 + i))*R;
    end

end


% Rotation matrix to Euler angles.
function euler_angles = RotationMatrixToEulerAngles(rotation_matrix)

    euler_angles = transpose(rotm2eul(rotation_matrix, 'XYZ'));
    euler_angles = rad2deg(euler_angles);

end


% Quaternion to Euler angles.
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


% Quaternion to rotation matrix.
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

% Quaternion to rotation matrix (duplicate helper).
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

% Rotation matrix to quaternion.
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
function q = eulerToQuaternion(euler)
    roll = deg2rad(euler(1));
    pitch = deg2rad(euler(2));
    yaw = deg2rad(euler(3));

    cy = cos(yaw * 0.5); sy = sin(yaw * 0.5);
    cp = cos(pitch * 0.5); sp = sin(pitch * 0.5);
    cr = cos(roll * 0.5); sr = sin(roll * 0.5);

    qw = cr * cp * cy + sr * sp * sy;
    qx = sr * cp * cy - cr * sp * sy;
    qy = cr * sp * cy + sr * cp * sy;
    qz = cr * cp * sy - sr * sp * cy;

    q = [qx; qy; qz; qw];
end

function plot_orientation_rxg_vs_gt(t, oxr, og)
    figure('Name', 'Xsense after Rxg vs Ground Truth Orientation', 'Color', 'w', 'Visible', 'on');
    lbl = {'Xsense after Rxg', 'Ground truth'};
    titles = {'Yaw', 'Pitch', 'Roll'};
    rows = [3, 2, 1];
    for si = 1:3
        subplot(3, 1, si);
        plot(t, oxr(rows(si), :), 'b-', 'LineWidth', 1); hold on;
        plot(t, og(rows(si), :), 'r--', 'LineWidth', 1); hold off;
        grid on;
        title(['Orientation - ', titles{si}]);
        xlabel('Time (s)'); ylabel('deg');
        legend(lbl, 'Location', 'best');
    end
end

function plot_mag_g_xs_gt_nav(t_plot, mag_, Rxg, Qnxsens, time_true, R_true_cols)
    mag_g = Rxg.' * mag_;
    n = min([size(mag_, 2), size(mag_g, 2), size(Qnxsens, 2), numel(t_plot)]);
    gt_q = R_true_cols;
    for k = 2:size(gt_q, 2)
        if dot(gt_q(:, k), gt_q(:, k - 1)) < 0, gt_q(:, k) = -gt_q(:, k); end
    end
    gt_q_i = interp1(time_true, gt_q.', t_plot(1:n), 'linear', 'extrap').';
    gt_q_i = gt_q_i ./ max(vecnorm(gt_q_i, 2, 1), eps);
    for k = 2:size(gt_q_i, 2)
        if dot(gt_q_i(:, k), gt_q_i(:, k - 1)) < 0, gt_q_i(:, k) = -gt_q_i(:, k); end
    end
    qx = [Qnxsens(4, 1:n); Qnxsens(1, 1:n); Qnxsens(2, 1:n); Qnxsens(3, 1:n)].';
    qg = [gt_q_i(4, :); gt_q_i(1, :); gt_q_i(2, :); gt_q_i(3, :)].';
    vx = nan(3, n);
    vg = nan(3, n);
    for k = 1:n
        mx = mag_(:, k);
        mg = mag_g(:, k);
        if any(isnan(mx)) || any(isnan(mg)) || any(isnan(qx(k, :))) || any(isnan(qg(k, :)))
            continue;
        end
        vx(:, k) = quat2rotm(qx(k, :)) * mx;
        vg(:, k) = quat2rotm(qg(k, :)) * mg;
    end
    mag_g_norm = vecnorm(mag_g(:, 1:n), 2, 1);
    mag_g_norm(~all(~isnan(mag_g(:, 1:n)), 1)) = NaN;
    figure('Name', 'mag: m^b vs R_x m^b vs R_g m_g', 'Visible', 'on');
    leg = {'m^b (Xsense raw, body)', 'R_x m^b (nav)', 'R_g m_g (nav)'};
    t_use = t_plot(1:n);
    for d = 1:3
        subplot(4, 1, d);
        v0 = ~isnan(mag_(d, 1:n));
        v1 = ~isnan(vx(d, 1:n));
        v2 = ~isnan(vg(d, 1:n));
        plot(t_use(v0), mag_(d, v0), '.:', 'LineWidth', 1.1); hold on;
        plot(t_use(v1), vx(d, v1), '-', 'LineWidth', 1);
        plot(t_use(v2), vg(d, v2), '--', 'LineWidth', 1); hold off;
        grid on;
        ylabel(sprintf('axis %d', d));
        if d == 1, legend(leg, 'Location', 'best'); end
    end
    subplot(4, 1, 4);
    vn = ~isnan(mag_g_norm);
    plot(t_use(vn), mag_g_norm(vn), 'k-', 'LineWidth', 1.2);
    grid on;
    title('norm of mag\_g');
    xlabel('Time (s)');
    ylabel('||mag\_g||');

end

function plot_imu_signals(time_est, accel_data, gyro_data)
    figure('Name', 'IMU Signals', 'Color', 'w', 'Position', [120, 120, 1200, 780], 'Visible', 'on');
    accel_norm = vecnorm(accel_data, 2, 1);

    subplot(2, 1, 1);
    plot(time_est, accel_data(1, :), 'r', 'LineWidth', 1.0);
    hold on;
    plot(time_est, accel_data(2, :), 'g', 'LineWidth', 1.0);
    plot(time_est, accel_data(3, :), 'b', 'LineWidth', 1.0);
    plot(time_est, accel_norm, 'k--', 'LineWidth', 1.1);
    hold off;
    grid on;
    title('IMU Accelerometer (with norm)');
    xlabel('Time (s)');
    ylabel('Acceleration (m/s^2)');
    legend('a_x', 'a_y', 'a_z', '||a||', 'Location', 'best');

    subplot(2, 1, 2);
    plot(time_est, gyro_data(1, :), 'r', 'LineWidth', 1.0);
    hold on;
    plot(time_est, gyro_data(2, :), 'g', 'LineWidth', 1.0);
    plot(time_est, gyro_data(3, :), 'b', 'LineWidth', 1.0);
    hold off;
    grid on;
    title('IMU Gyroscope (Angular Velocity)');
    xlabel('Time (s)');
    ylabel('Angular velocity (rad/s)');
    legend('\omega_x', '\omega_y', '\omega_z', 'Location', 'best');
end

function plot_resampled_sensor_comparison(time_est, quad_acc, quad_gyro, xsense_acc, xsense_gyro)
    figure('Name', 'Resampled Sensor Comparison', 'Color', 'w', 'Position', [140, 100, 1000, 800], 'Visible', 'on');
    axis_names = {'X', 'Y', 'Z'};
    quad_colors = {'#1f77b4', '#2ca02c', '#9467bd'};
    xsense_colors = {'#ff7f0e', '#d62728', '#8c564b'};

    for k = 1:3
        subplot(3, 2, 2*k-1);
        plot(time_est, quad_acc(k, :), '-', 'Color', quad_colors{k}, 'LineWidth', 1.0);
        hold on;
        plot(time_est, xsense_acc(k, :), '--', 'Color', xsense_colors{k}, 'LineWidth', 1.0);
        hold off;
        grid on;
        xlabel('Time (s)');
        ylabel('m/s^2');
        title(['Accel ', axis_names{k}]);
        legend('Quadruped IMU', 'Xsense IMU (resampled)', 'Location', 'best');

        subplot(3, 2, 2*k);
        plot(time_est, quad_gyro(k, :), '-', 'Color', quad_colors{k}, 'LineWidth', 1.0);
        hold on;
        plot(time_est, xsense_gyro(k, :), '--', 'Color', xsense_colors{k}, 'LineWidth', 1.0);
        hold off;
        grid on;
        xlabel('Time (s)');
        ylabel('Signal');
        title(['Gyro ', axis_names{k}]);
        legend('Quadruped Gyro', 'Xsense Gyro (resampled)', 'Location', 'best');
    end
end

function plot_results(time_est, p_history, time_true, position_true_resampled, o_history, o_true)

    % Position comparison on XYZ axes.
    figure('Visible', 'on');
    subplot(3, 1, 1);
    plot(time_est, p_history(1, :), 'b', time_true, position_true_resampled(1, :), 'r');
    title('Position - X');
    legend('Computed', 'True');
    xlabel('Time (s)');
    ylabel('X (m)');

    subplot(3, 1, 2);
    plot(time_est, p_history(2, :), 'b', time_true, position_true_resampled(2, :), 'r');
    title('Position - Y');
    legend('Computed', 'True');
    xlabel('Time (s)');
    ylabel('Y (m)');

    subplot(3, 1, 3);
    plot(time_est, p_history(3, :), 'b', time_true, position_true_resampled(3, :), 'r');
    title('Position - Z');
    legend('Computed', 'True');
    xlabel('Time (s)');
    ylabel('Z (m)');

    % 3D trajectory comparison.
    figure('Name', 'IEKF Base Position 3D', 'Visible', 'on');
    plot3(position_true_resampled(1, :), position_true_resampled(2, :), position_true_resampled(3, :), ...
        'r-', 'LineWidth', 1.6);
    hold on;
    plot3(p_history(1, :), p_history(2, :), p_history(3, :), ...
        'b-', 'LineWidth', 1.6);
    hold off;
    grid on;
    xlabel('X (m)');
    ylabel('Y (m)');
    zlabel('Z (m)');
    title('Base Position: 3D Trajectory (Ground Truth vs Estimated)');
    legend('Ground truth', 'Estimated', 'Location', 'best');
    axis equal;
    view(45, 24);

    % Orientation comparison.
    figure('Visible', 'on');
    subplot(3, 1, 1);
    plot(time_est, o_history(1, :), 'b', time_true, o_true(1, :), 'r');
    title('Orientation - Roll');
    legend('Computed', 'True');
    xlabel('Time (s)');
    ylabel('deg');

    subplot(3, 1, 2);
    plot(time_est, o_history(2, :), 'b', time_true, o_true(2, :), 'r');
    title('Orientation - Pitch');
    legend('Computed', 'True');
    xlabel('Time (s)');
    ylabel('deg');

    subplot(3, 1, 3);
    plot(time_est, o_history(3, :), 'b', time_true, o_true(3, :), 'r');
    title('Orientation - Yaw');
    legend('Computed', 'True');
    xlabel('Time (s)');
    ylabel('deg');

    % 2D XY trajectory comparison.
    figure('Visible', 'on');
    plot(position_true_resampled(1, :), position_true_resampled(2, :), 'r-', 'LineWidth', 1.5);
    hold on;
    plot(p_history(1, :), p_history(2, :), 'b', 'LineWidth', 1.5);
    title('2D Trajectory - XY Plane');
    xlabel('X Position');
    ylabel('Y Position');
    legend('True', 'Computed');
    hold off;
    grid on;
end

function plot_ep_cx_stance(time_est, ep_history, Cx_history, contact_0, contact_1, contact_2, contact_3)
    contact_cell = {contact_0, contact_1, contact_2, contact_3};
    leg_names = {'LF (d0)', 'RF (d1)', 'LH (d2)', 'RH (d3)'};
    dim_starts = [10, 13, 16, 19];
    comp_names = {'x', 'y', 'z'};
    figure('Name', 'e_p and Cx in stance only', 'Color', 'w', 'Position', [80, 80, 1400, 900], 'Visible', 'on');
    for k = 1:4
        idx = dim_starts(k):(dim_starts(k) + 2);
        stance_mask = contact_cell{k}(:).' > 0.5;
        ep_plot = ep_history(idx, :);
        cx_plot = Cx_history(idx, :);
        ep_plot(:, ~stance_mask) = NaN;
        cx_plot(:, ~stance_mask) = NaN;
        subplot(4, 2, 2*k - 1);
        plot(time_est, ep_plot.', 'LineWidth', 1.0);
        grid on;
        title([leg_names{k}, ' e_p (stance only)']);
        xlabel('Time (s)');
        ylabel('e_p');
        legend(comp_names, 'Location', 'best');
        subplot(4, 2, 2*k);
        plot(time_est, cx_plot.', 'LineWidth', 1.0);
        grid on;
        title([leg_names{k}, ' Cx (stance only)']);
        xlabel('Time (s)');
        ylabel('Cx');
        legend(comp_names, 'Location', 'best');
    end
end

function plot_er_cy_mag(time_est, er_history, Cy_history, mag_g)
    valid_mag = all(~isnan(mag_g), 1);
    er_plot = er_history;
    cy_plot = Cy_history;
    er_plot(:, ~valid_mag) = NaN;
    cy_plot(:, ~valid_mag) = NaN;
    comp_names = {'x', 'y', 'z'};
    figure('Name', 'e_r and Cy in mag-update only', 'Color', 'w', 'Position', [120, 120, 1200, 700], 'Visible', 'on');
    subplot(2, 1, 1);
    hold on;
    for d = 1:3
        v = ~isnan(er_plot(d, :));
        plot(time_est(v), er_plot(d, v), '.-', 'LineWidth', 1.0, 'MarkerSize', 6);
    end
    hold off;
    grid on;
    title('Mag update residual e_r (valid mag only)');
    xlabel('Time (s)');
    ylabel('e_r');
    legend(comp_names, 'Location', 'best');
    subplot(2, 1, 2);
    hold on;
    for d = 1:3
        v = ~isnan(cy_plot(d, :));
        plot(time_est(v), cy_plot(d, v), '.-', 'LineWidth', 1.0, 'MarkerSize', 6);
    end
    hold off;
    grid on;
    title('Mag update robust weight Cy (valid mag only)');
    xlabel('Time (s)');
    ylabel('Cy');
    legend(comp_names, 'Location', 'best');
end


function [att_repaired, fix_count] = repair_attitude_jump_spikes(att_deg)
    att_repaired = att_deg;
    fix_count = zeros(3, 1);
    for axis_id = 1:3
        x = att_deg(axis_id, :);
        valid = ~isnan(x);
        if nnz(valid) < 3
            continue;
        end
        idx = find(valid);
        xu = rad2deg(unwrap(deg2rad(x(valid))));
        dx = abs(diff(xu));
        base_step = median(dx);
        if ~isfinite(base_step)
            base_step = 0;
        end
        jump_thr = max(20, 6 * base_step);
        bridge_thr = max(8, 3 * base_step);
        changed = 0;
        for pass = 1:3
            changed_this_pass = 0;
            for k = 2:numel(xu)-1
                pred = 0.5 * (xu(k - 1) + xu(k + 1));
                jump_mag = abs(xu(k) - pred);
                neighbor_bridge = abs(xu(k + 1) - xu(k - 1));
                if jump_mag > jump_thr && neighbor_bridge < bridge_thr
                    xu(k) = pred;
                    changed_this_pass = changed_this_pass + 1;
                end
            end
            changed = changed + changed_this_pass;
            if changed_this_pass == 0
                break;
            end
        end
        x_fixed = x;
        x_fixed(idx) = mod(xu + 180, 360) - 180;
        att_repaired(axis_id, :) = x_fixed;
        fix_count(axis_id) = changed;
    end
end

function [p_fixed, info] = fix_single_gt_position_outlier(p_true, time_true)
    p_fixed = p_true;
    n = size(p_true, 2);
    info = struct('found', false, 'index', -1, 'time', NaN, 'axis_name', 'none');
    if n < 3
        return;
    end

    axis_names = {'X', 'Y', 'Z'};
    best_score = -inf;
    best_axis = -1;
    best_idx = -1;
    best_residual = [];

    for axis_id = 1:3
        r = abs(p_true(axis_id, 2:end-1) - 0.5 * (p_true(axis_id, 1:end-2) + p_true(axis_id, 3:end)));
        med_r = median(r);
        mad_r = median(abs(r - med_r));
        scale = 1.4826 * mad_r + 1e-12;
        score = (r - med_r) / scale;
        [axis_best_score, local_idx] = max(score);
        if axis_best_score > best_score
            best_score = axis_best_score;
            best_axis = axis_id;
            best_idx = local_idx + 1; % map from 2..n-1
            best_residual = r;
        end
    end

    % Require a clear single-point anomaly before applying correction.
    if best_score > 8
        abs_thr = max(5 * median(best_residual), 0.02);
        local_r = abs(p_true(best_axis, best_idx) - 0.5 * (p_true(best_axis, best_idx - 1) + p_true(best_axis, best_idx + 1)));
        if local_r > abs_thr
            p_fixed(:, best_idx) = 0.5 * (p_true(:, best_idx - 1) + p_true(:, best_idx + 1));
            info.found = true;
            info.index = best_idx;
            info.time = time_true(best_idx);
            info.axis_name = axis_names{best_axis};
        end
    end
end

function t_sec = normalize_timestamp_to_seconds(raw_t, fs_hint)
    t = raw_t(:);
    if isempty(t)
        t_sec = t;
        return;
    end
    dt_med = median(diff(t));
    if isnan(dt_med) || dt_med <= 0
        t_sec = (0:length(t)-1).' / fs_hint;
        return;
    end

    % If timestamps are frame counters (step close to 1), convert by fs.
    if abs(dt_med - 1) < 1e-3
        t_sec = (t - t(1)) / fs_hint;
    else
        t_sec = t - t(1);
    end
end


function ang_deg = rotation_geodesic_deg(R)
    % Geodesic angle SO(3): angle of R from I, via trace (valid for proper rotation).
    c = 0.5 * (trace(R) - 1);
    c = min(1, max(-1, c));
    ang_deg = rad2deg(acos(c));
end
