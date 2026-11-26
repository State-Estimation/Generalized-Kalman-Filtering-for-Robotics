%% A Lingo simulation: IEKF-MKC without magnetometer
% Algorithm source: iekf_mkc.m
% Sensor update: IMU + leg/contact kinematics; no mag.xlsx is used.
%
% ======================= USER SETTINGS =======================
bundle_root = fileparts(mfilename('fullpath'));
dataset_path = fullfile(bundle_root, 'no_mag', 'flat_ground', 's_curve_xy0p2');
max_steps = inf;             % inf = run the complete dataset
enable_visualization = true; % true = keep result figures visible
% =============================================================

env_steps = str2double(getenv('ALINGO_MAX_STEPS'));
if isfinite(env_steps) && env_steps > 0, max_steps = floor(env_steps); end
if strcmpi(getenv('ALINGO_SHOW_FIGURES'), '0'), enable_visualization = false; end
script_dir = bundle_root;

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
global NU_P_GLOBAL;
NU_P_GLOBAL = [10000*ones(9,1); 1*ones(12,1); 10000*ones(3,1);10000*ones(3,1)];

% 与 ESKF_Vel / ESKF_VB_Auto 一致：过程/测量协方差及初始 P 的整体缩放
noise_scale = 0.0001;

Qg = diag(gyro_noise_std.^2) * noise_scale;
Qbg = diag(gyro_bias_noise_std.^2) * noise_scale;
Qa = diag(accel_noise_std.^2) * noise_scale;
Qba = diag(accel_bias_noise_std.^2) * noise_scale;
Qco = diag(contact_noise_std.^2) * noise_scale;
Qe = diag(encoder_noise_std.^2) * noise_scale;
Np = diag(forward_kinematics_std.^2) * noise_scale;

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

num_rows = min([size(imu_data, 1), size(ground_truth_data, 1), size(leg_data, 1)]);

acce_ = transpose(imu_data(:, 2:4));
gyro_ = transpose(imu_data(:, 5:7));

position_true = transpose(ground_truth_data(:, 2:4));
velocity_true = transpose(ground_truth_data(:, 9:11));
R_true = transpose(ground_truth_data(:, 5:8));

a_R = quaternionToRotationMatrix(ground_truth_data(1, 5:8));
p_ = transpose(ground_truth_data(1, 2:4)) + [0; 0; 0.355];
v_ = [0; 0; 0];
R_ = a_R;
ba_ = [1; 1; 1] * 3.552e-04;
bg_ = [1; 1; 1] * 1.655e-05;
gravity = [0; 0; -9.82];


dt = 0.001;
num_steps = min([size(acce_, 2), size(gyro_, 2), size(position_true, 2), ...
    size(imu_data, 1), size(ground_truth_data, 1), size(leg_data, 1), ...
    size(LF, 1), size(RF, 1), size(LH, 1), size(RH, 1)]);
if isfinite(max_steps), num_steps = min(num_steps, max_steps); end
time = (0:num_steps - 1) * dt;
fprintf('num_steps = %d\n', num_steps);


p_history = zeros(3, num_steps);
v_history = zeros(3, num_steps);
R_history = zeros(3, num_steps);
o_history = zeros(3, num_steps);
q_history = zeros(4, num_steps);
o_true = zeros(3, num_steps);
iter_history = zeros(1, num_steps);
ac_history =  zeros(3, num_steps);
Cx_history =  zeros(27, num_steps);
Cx1_history = zeros(27, num_steps);
Cy_history =  zeros(6, num_steps);
ep_history = nan(27, num_steps);
nu_p_history = nan(27, num_steps);
tau2p_history = nan(27, num_steps);
% P 中足端 d0 对应状态维(10:12)的协方差历史（取对角，便于与 e_p 对齐画曲线）
P_d0_diag_history = nan(3, num_steps);
d0_est_pos_history = nan(3, num_steps);
d1_est_pos_history = nan(3, num_steps);
d2_est_pos_history = nan(3, num_steps);
d3_est_pos_history = nan(3, num_steps);

position_true_resampled = position_true(:, 1:num_steps);
velocity_true_resampled = velocity_true(:, 1:num_steps);
R_true_resampled = R_true(:, 1:num_steps);


% leg_data columns match ESKF_VB_Auto (13 cols per leg)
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
foot_radius = 0.0265;
r_contact_world = [0; 0; foot_radius];

d0 = [0; 0; 0];
d1 = [0; 0; 0];
d2 = [0; 0; 0];
d3 = [0; 0; 0];


P = blkdiag(diag(base_pose_std(1:3).^2), ...
                  diag(base_velocity_std.^2), ...
                  diag(base_pose_std(4:6).^2), ...
                  diag(contact_position_std.^2), ...
                  diag(contact_position_std.^2), ...
                  diag(contact_position_std.^2), ...
                  diag(contact_position_std.^2), ...
                  diag(gyro_bias_std.^2), ...
                  diag(accel_bias_std.^2)) * noise_scale;
%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
for i = 1:num_steps
    if i == 1
        [X, theta] = ConstructState(R_, v_, p_, d0, d1, d2, d3, bg_, ba_);
        [X_pred, theta_pred, P_pred] = PredictState(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
            d0_omega, d1_omega, d2_omega, d3_omega, r_contact_world, Qg, Qa, Qco, Qbg, Qba);
        [X_update, theta_update, P_update,out] = UpdateState_forwardkinematics(X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np);
        
        
        p_history(:, i) = X_update(1:3, 5) + [0;0;0];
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
    
    else
        X = X_update;
        theta = theta_update;
        P = P_update;
        [X_pred, theta_pred, P_pred] = PredictState(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
            d0_omega, d1_omega, d2_omega, d3_omega, r_contact_world, Qg, Qa, Qco, Qbg, Qba);
        [X_update, theta_update, P_update,out] = UpdateState_forwardkinematics(X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np);
        
        
        p_history(:, i) = X_update(1:3, 5) + [0;0;0];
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

end
for i = 1:num_steps
    position_true_resampled(3,i) = position_true_resampled(3,i)+0.355;
end

% RMSE: base position (m) and attitude (geodesic angle between R_est and R_gt, deg)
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
% 若出现接近 ±180° 的跳变（例如由欧拉角等价表示导致），做一次 ±pi(=180°) 修正
idx_pi_jump = abs(euler_att_err) > 100;
euler_att_err(idx_pi_jump) = euler_att_err(idx_pi_jump) - sign(euler_att_err(idx_pi_jump)) * 180;
rmse_att_rpy = sqrt(mean(euler_att_err.^2, 2));
rmse_att_rpy_combined = sqrt(mean(rmse_att_rpy.^2));
fprintf('RMSE base position (3D): %.4f m\n', rmse_position);
fprintf('RMSE base position X/Y/Z: %.4f, %.4f, %.4f m\n', rmse_position_xyz(1), rmse_position_xyz(2), rmse_position_xyz(3));
fprintf('RMSE attitude (geodesic angle): %.4f deg\n', rmse_attitude_deg);
% Euler per axis: same ZYX convention as RotationMatrixToEulerAngles (yaw about Z, pitch Y, roll X)
fprintf('RMSE attitude euler (deg): yaw=%.4f, pitch=%.4f, roll=%.4f\n', ...
    rmse_att_rpy(1), rmse_att_rpy(2), rmse_att_rpy(3));
fprintf('RMSE attitude euler combined (sqrt mean of axis MSEs): %.4f deg\n', rmse_att_rpy_combined);

rmse_vel = compute_rmse(v_history, velocity_true_resampled);
v_err = v_history - velocity_true_resampled;
rmse_vel_norm = sqrt(mean(sum(v_err.^2, 1)));
fprintf('RMSE base velocity Vx/Vy/Vz: %.4f, %.4f, %.4f m/s\n', rmse_vel(1), rmse_vel(2), rmse_vel(3));
fprintf('RMSE base velocity (3D norm): %.4f m/s\n', rmse_vel_norm);

if enable_visualization
plot_results(time, p_history, position_true_resampled, o_history, o_true);
plot_foot_position_stance(time, ...
    {d0_est_pos_history, d1_est_pos_history, d2_est_pos_history, d3_est_pos_history}, ...
    {contact_0, contact_1, contact_2, contact_3}, ...
    {'LF (d0)', 'RF (d1)', 'LH (d2)', 'RH (d3)'});
%plot_error(time,Cx_history,Cy_history,iter_history);

% UpdateState 内 Cx=diag(exp(-ep.^2./(2*nu_p.^2)))：上图 ep、下图 Cx，均为 P 中与足端 d0 对应的状态维 10:12（ep=dp-wp，白化坐标）
t_used = time(:).';
c0_used = contact_0(:).';
c1_used = contact_1(:).';
c2_used = contact_2(:).';
c3_used = contact_3(:).';
% 仅绘制支撑态（参考 ESKF_Vel 的相位展示方式）：摆动态置 NaN 使曲线断开
mask_d0 = (c0_used > 0.5);
ep_d0_plot = ep_history(10:12, :); ep_d0_plot(:, ~mask_d0) = NaN;
Cx_d0_plot = Cx_history(10:12, :); Cx_d0_plot(:, ~mask_d0) = NaN;
Cx1_d0_plot = Cx1_history(10:12, :); Cx1_d0_plot(:, ~mask_d0) = NaN;
nu_p_d0_plot = nu_p_history(10:12, :); nu_p_d0_plot(:, ~mask_d0) = NaN;
tau2p_d0_plot = tau2p_history(10:12, :); tau2p_d0_plot(:, ~mask_d0) = NaN;
P_d0_diag_plot = P_d0_diag_history; P_d0_diag_plot(:, ~mask_d0) = NaN;
figure('Position', [100, 100, 1200, 800]);
ax1 = subplot(2, 1, 1);
plot(t_used, ep_d0_plot.', 'LineWidth', 1);
hold on;
shade_contact(ax1, c0_used, t_used, [0.2, 0.7, 0.2], 0.08);
shade_contact(ax1, c1_used, t_used, [0.2, 0.4, 0.9], 0.08);
shade_contact(ax1, c2_used, t_used, [1, 0.6, 0], 0.08);
shade_contact(ax1, c3_used, t_used, [0.9, 0.2, 0.2], 0.08);
legend('ep d0_x', 'ep d0_y', 'ep d0_z', 'Location', 'best');
title('ep (dims 10:12, whitened: dp-wp) vs Time');
xlabel('Time (s)');
grid on;
ax2 = subplot(2, 1, 2);
h_cx = plot(t_used, Cx_d0_plot.', 'LineWidth', 1);
hold on;
h_cx1 = plot(t_used, Cx1_d0_plot.', 'LineWidth', 1.1, 'LineStyle', '--');
for k = 1:3
    if isgraphics(h_cx1(k))
        h_cx1(k).Color = h_cx(k).Color;
    end
end
shade_contact(ax2, c0_used, t_used, [0.2, 0.7, 0.2], 0.08);
shade_contact(ax2, c1_used, t_used, [0.2, 0.4, 0.9], 0.08);
shade_contact(ax2, c2_used, t_used, [1, 0.6, 0], 0.08);
shade_contact(ax2, c3_used, t_used, [0.9, 0.2, 0.2], 0.08);
legend([h_cx(:); h_cx1(:)], ...
    {'Cx d0_x', 'Cx d0_y', 'Cx d0_z', 'Cx1 d0_x', 'Cx1 d0_y', 'Cx1 d0_z'}, 'Location', 'best');
title('Cx (solid) vs Cx1 (dashed), dims 10:12: Cx=exp(-ep^2/(2 nu_p^2)), Cx1=nu_p./(tau2p.*nu_p+ep.^2)');
xlabel('Time (s)');
grid on;
sgtitle('iekf_stkf: ep and Cx for foot d0 state (shaded: stance)');
linkaxes([ax1, ax2], 'x');
end

function [X_pred, theta_pred, P_pred] = PredictState(X, theta, P, gyro_, acce_, dt, gravity, i, contact_0, contact_1, contact_2, contact_3, ...
        d0_omega, d1_omega, d2_omega, d3_omega, r_contact_world, Qg, Qa, Qco, Qbg, Qba)

    [R_, v_, p_, d0, d1, d2, d3, bg_, ba_] = SeperateState(X, theta);
    R_pred = R_ * expm(skew((gyro_(1:3, i) - bg_) * dt));
    v_pred = v_ + gravity * dt + R_ * (acce_(1:3, i) - ba_) * dt;
    % 与 predict_state_rolling_Vel / ESKF_Vel_ESKF 一致：重力与比力项对位移的贡献均为 O(dt^2)
    p_pred = p_ + v_ * dt + 0.5 * gravity * (dt^2) + 0.5 * R_ * (acce_(1:3, i) - ba_) * (dt^2);
    bg_pred = bg_;
    ba_pred = ba_;

    %  ESKF_Vel / predict_state_rolling_Vel ???
    % fv = c * (skew(R_pred * omega_leg) * r_contact_world)??????? fv=0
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
     Qk = Ak * Lc * Qc * Lc' * Ak' * dt; %
    %Qk = Qc;
    P_pred =  Ak * P * Ak' + Qk;
    [X_pred, theta_pred] = ConstructState(R_pred, v_pred, p_pred, d0_pred, d1_pred, d2_pred, d3_pred, bg_pred, ba_pred);

end



function [X_update, theta_update, P_update,out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI)
    global NU_P_GLOBAL;
    
    num = 4;
    cnt = 4;
    bp =  chol(P_pred, 'lower');
    br =  chol(N, 'lower');
    n=length(P_pred);
    m=length(N);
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
        %z_=nonzeros(Z);
        wp= bp\x_tlast;
        ep=dp-wp;
        %  P_ and R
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
        % stored data for inspectatio
        % if(xe<0.01)
        %     break
        % end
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



function rotation_matrix = EulerAnglesToRotationMatrix(euler_angles)

    roll = euler_angles(1);%x
    pitch = euler_angles(2);%y
    yaw = euler_angles(3);%z
    Rx = [1, 0, 0; 0, cos(roll), -sin(roll); 0, sin(roll), cos(roll)];
    Ry = [cos(pitch), 0, sin(pitch); 0, 1, 0; -sin(pitch), 0, cos(pitch)];
    Rz = [cos(yaw), -sin(yaw), 0; sin(yaw), cos(yaw), 0; 0, 0, 1];
    rotation_matrix = Rx * Ry * Rz;

end



function A = skew(v)

    A = [0, -v(3), v(2);
        v(3), 0, -v(1);
        -v(2), v(1), 0];

end


%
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
    % Roll (x-axis rotation)
    sinr_cosp = 2 * (w * x + y * z);
    cosr_cosp = 1 - 2 * (x * x + y * y);
    roll = atan2(sinr_cosp, cosr_cosp);
    
    % Pitch (y-axis rotation)
    sinp = 2 * (w * y - z * x);
    if abs(sinp) >= 1
        pitch = sign(sinp) * pi / 2; % use 90 degrees if out of range
    else
        pitch = asin(sinp);
    end
    
    % Yaw (z-axis rotation)
    siny_cosp = 2 * (w * z + x * y);
    cosy_cosp = 1 - 2 * (y * y + z * z);
    yaw = atan2(siny_cosp, cosy_cosp);
    
    euler_angles = transpose([roll, pitch, yaw]);
  
    % 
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

%% 
function R = quaternionToRotationMatrix(quaternion)
    %QUATERNIONTOROTATIONMATRIX Converts quaternion to rotation matrix.
    % Input:
    %   x, y, z, w - Quaternion components
    % Output:
    %   R - 3x3 rotation matrix
    x = quaternion(1);
    y = quaternion(2);
    z = quaternion(3);
    w = quaternion(4);
    % Normalize the quaternion
    norm_q = sqrt(x^2 + y^2 + z^2 + w^2);
    x = x / norm_q;
    y = y / norm_q;
    z = z / norm_q;
    w = w / norm_q;
    
    % Compute the rotation matrix elements
    R = [1 - 2*y^2 - 2*z^2, 2*x*y - 2*z*w, 2*x*z + 2*y*w;
         2*x*y + 2*z*w, 1 - 2*x^2 - 2*z^2, 2*y*z - 2*x*w;
         2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x^2 - 2*y^2];
end

%% 
function quaternion = rotationMatrixToQuaternion(R)
    %ROTATIONMATRIXTOQUATERNION Converts rotation matrix to quaternion.
    % Input:
    %   R - 3x3 rotation matrix
    % Output:
    %   x, y, z, w - Quaternion components
    
    % Ensure the matrix is orthogonal and its determinant is 1
    if abs(det(R) - 1) > 1e-6
        error('Input matrix is not a valid rotation matrix');
    end
    
    % Compute the trace of the matrix
    trace_R = trace(R);
    
    if trace_R > 0
        S = sqrt(trace_R + 1.0) * 2; % S = 4 * w
        w = 0.25 * S;
        x = (R(3,2) - R(2,3)) / S;
        y = (R(1,3) - R(3,1)) / S;
        z = (R(2,1) - R(1,2)) / S;
    elseif (R(1,1) > R(2,2)) && (R(1,1) > R(3,3))
        S = sqrt(1.0 + R(1,1) - R(2,2) - R(3,3)) * 2; % S = 4 * x
        w = (R(3,2) - R(2,3)) / S;
        x = 0.25 * S;
        y = (R(1,2) + R(2,1)) / S;
        z = (R(1,3) + R(3,1)) / S;
    elseif R(2,2) > R(3,3)
        S = sqrt(1.0 + R(2,2) - R(1,1) - R(3,3)) * 2; % S = 4 * y
        w = (R(1,3) - R(3,1)) / S;
        x = (R(1,2) + R(2,1)) / S;
        y = 0.25 * S;
        z = (R(2,3) + R(3,2)) / S;
    else
        S = sqrt(1.0 + R(3,3) - R(1,1) - R(2,2)) * 2; % S = 4 * z
        w = (R(2,1) - R(1,2)) / S;
        x = (R(1,3) + R(3,1)) / S;
        y = (R(2,3) + R(3,2)) / S;
        z = 0.25 * S;
    end
    quaternion = [x, y, z, w];
end


function plot_results(time, p_history, position_true_resampled, o_history, o_true)

    %???????
    figure;
    subplot(3, 1, 1);
    plot(time, p_history(1, :), 'b', time, position_true_resampled(1, :), 'r');
    title('Position - X');
    legend('Computed', 'True');

    subplot(3, 1, 2);
    plot(time, p_history(2, :), 'b', time, position_true_resampled(2, :), 'r');
    title('Position - Y');
    legend('Computed', 'True');    

    subplot(3, 1, 3);
    plot(time, p_history(3, :), 'b', time, position_true_resampled(3, :), 'r');
    title('Position - Z');
    legend('Computed', 'True');

    % 3D 基座位置：ground truth 与估计（与 XY 图同一坐标；GT z 已在主脚本中与 IEKF 对齐 +0.355）
    figure('Name', 'IEKF-MKC Base Position 3D');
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

    %
    figure;
    subplot(3, 1, 1);
    plot(time, o_history(3, :), 'b', time, o_true(1, :), 'r');
    title('Orientation - Roll');
    legend('Computed', 'True');

    subplot(3, 1, 2);
    plot(time, o_history(2, :), 'b', time, o_true(2, :), 'r');
    title('Orientation - Pitch');
    legend('Computed', 'True');

    subplot(3, 1, 3);
    plot(time, o_history(1, :), 'b', time, o_true(3, :), 'r');
    title('Orientation - Yaw');
    legend('Computed', 'True');

    %?????????
    figure;
    plot(position_true_resampled(1, :), position_true_resampled(2, :), 'r-', 'LineWidth', 1.5);
    hold on;
    plot(p_history(1, :), p_history(2, :), 'b', 'LineWidth', 1.5);
    title('2D Trajectory - XY Plane');
    xlabel('X Position');
    ylabel('Y Position');
    legend('True', 'Computed');
    hold off;


end

function plot_foot_position_stance(time, foot_pos_cell, contact_cell, leg_names)
    colors = [0.85 0.2 0.2; 0.2 0.6 0.2; 0.2 0.35 0.85];
    comp_names = {'x', 'y', 'z'};
    figure('Name', 'Estimated foot position in stance', 'Color', 'w', 'Position', [70, 70, 1280, 860]);
    ax_all = gobjects(4, 1);
    for k = 1:4
        ax = subplot(2, 2, k);
        hold(ax, 'on');
        p_est = foot_pos_cell{k};
        c = contact_cell{k}(:).' > 0.5;
        p_plot = p_est;
        p_plot(:, ~c) = NaN; % 仅显示支撑态
        for j = 1:3
            plot(ax, time, p_plot(j, :), 'LineWidth', 1.2, 'Color', colors(j, :));
        end
        grid(ax, 'on');
        xlabel(ax, 'Time (s)');
        ylabel(ax, 'Position (m)');
        title(ax, leg_names{k});
        legend(ax, comp_names, 'Location', 'best');
        ax_all(k) = ax;
    end
    linkaxes(ax_all, 'x');
    sgtitle('Estimated foot position changes during stance phase');
end

function plot_error(time,Cx_history,Cy_history,iter_history)

    figure;
    subplot(4, 1, 1);
    plot(time, Cx_history(10:12, :),  'LineWidth', 0.5);
    title('leg o');
    legend('Column 1', 'Column 2', 'Column 3'); % 
    xlabel('Time');
    ylabel('Value');
    
    subplot(4, 1, 2);
    plot(time, Cx_history(13:15, :),  'LineWidth', 0.5);
    title('leg 1');
    legend('Column 1', 'Column 2', 'Column 3'); % 
    
    subplot(4, 1, 3);
    plot(time, Cx_history(16:18, :),  'LineWidth', 0.5);
    title('leg 2');
    legend('Column 1', 'Column 2', 'Column 3'); % 
    
    subplot(4, 1, 4);
    plot(time, Cx_history(19:21, :),  'LineWidth', 0.5);
    title('leg 3');
    legend('Column 1', 'Column 2', 'Column 3'); %  
    
    figure;
    hold on;
    plot(time, Cx_history(1:6, :),  'LineWidth', 0.5);
    title('errory');
    xlabel('Time');
    ylabel(' error cy');
    hold off;
    
     figure;
    hold on;
    plot(time, iter_history(1, :), 'r', 'LineWidth', 0.5);
    title('iter times');
    xlabel('Time');
    ylabel(' iter');
    hold off;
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

function rmse_xyz = compute_rmse(p_est, p_true)
    err = p_est - p_true;
    rmse_xyz = sqrt(mean(err.^2, 2));
end

function shade_contact(ax, contact_signal, time, color, alpha, phase)
    % phase: 'stance' (default) shade when contact>0.5; 'swing' shade when contact<=0.5
    if nargin < 4, color = 'green'; end
    if nargin < 5, alpha = 0.15; end
    if nargin < 6, phase = 'stance'; end
    if strcmpi(phase, 'swing')
        contact_bin = double(contact_signal <= 0.5);
    else
        contact_bin = double(contact_signal > 0.5);
    end
    in_contact = false;
    t_start = 0;
    hold(ax, 'on');
    for k = 1:length(contact_bin)
        if contact_bin(k) == 1 && ~in_contact
            in_contact = true;
            t_start = time(k);
        elseif contact_bin(k) == 0 && in_contact
            in_contact = false;
            area = fill(ax, [t_start, time(k), time(k), t_start], [ax.YLim(1), ax.YLim(1), ax.YLim(2), ax.YLim(2)], ...
                 color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
            uistack(area, 'bottom');
        end
    end
    if in_contact
        area = fill(ax, [t_start, time(end), time(end), t_start], [ax.YLim(1), ax.YLim(1), ax.YLim(2), ax.YLim(2)], ...
             color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
        uistack(area, 'bottom');
    end
    hold(ax, 'off');
end
