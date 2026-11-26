clear; clc;
%% EDIT ONLY THE NEXT LINE: select one renamed dataset directory.
data_folder = 'C:\Users\Lenovo\Nutstore\1\四足数据集\go2real\02_circle_new_closed_loop\20260713_194907__25s_8.5m__P2.418m_A1.81deg';

%% No changes are normally needed below this line.
entry_dir = fileparts(mfilename('fullpath'));
result_root = fullfile(entry_dir, 'results');
assert(isfolder(data_folder), 'Dataset folder does not exist: %s', data_folder);
required_files = {'imu.csv','leg_kinematics.csv','mocap_pose.csv', ...
    'mocap_reference_pose.csv','xsens_imu.csv','xsens_mag.csv'};
for k = 1:numel(required_files)
    assert(isfile(fullfile(data_folder, required_files{k})), ...
        'Missing required file: %s', required_files{k});
end
result = iekf_go2real_with_mag(data_folder, result_root); %#ok<NASGU>

function result = iekf_go2real_with_mag(data_folder, result_root)
data_folder = char(data_folder);
assert(isfolder(data_folder), 'go2real:MissingDataFolder', ...
    'Data folder not found: %s', data_folder);
assert(isfolder(result_root) || mkdir(result_root), 'go2real:ResultsFolder', ...
    'Cannot create results root: %s', result_root);
[~, dataset_stem, dataset_extension] = fileparts(data_folder);
dataset_name = [dataset_stem dataset_extension];
results_folder = fullfile(result_root, dataset_name);
if ~isfolder(results_folder), mkdir(results_folder); end

Xsens_to_base_yaw_deg = 161.8;
forward_kinematics_std = 0.08;
contact_noise_std = 0.1;
nu_mag = 0.3;
mocap_marker_to_base_rpy_deg = [4.19094335, -3.15016367, 0.37924471];
mocap_marker_to_base_translation_m = [-0.02961641, -0.00076245, 0.19504754];

fprintf('\n=== Go2Real fixed-parameter VB-IEKF (magnetometer enabled) ===\n');
fprintf('Data folder: %s\n', data_folder);
fprintf('Fixed Xsens->base yaw: %.4f deg\n', Xsens_to_base_yaw_deg);
fprintf('Fixed FK/contact std: %.4f / %.4f\n', ...
    forward_kinematics_std, contact_noise_std);
fprintf('Fixed nu_mag: %.8g\n', nu_mag);
fprintf('Mocap marker->base RPY: [%.8f %.8f %.8f] deg\n', ...
    mocap_marker_to_base_rpy_deg);
fprintf('Mocap marker->base translation: [%.8f %.8f %.8f] m\n', ...
    mocap_marker_to_base_translation_m);

data = prepare_go2real_data(data_folder, Xsens_to_base_yaw_deg, ...
    mocap_marker_to_base_rpy_deg, mocap_marker_to_base_translation_m);
params = fixed_iekf_params(forward_kinematics_std, contact_noise_std);
result = finalize_case_result(data, run_iekf_case(data, params, nu_mag), ...
    results_folder, Xsens_to_base_yaw_deg, forward_kinematics_std, ...
    contact_noise_std, nu_mag, data_folder);
print_case_metrics(result);
end

function result = finalize_case_result(data, result, results_folder, Xsens_to_base_yaw_deg, ...
    forward_kinematics_std, contact_noise_std, nu_mag, data_folder)
result.parameters = struct( ...
    'xsens_to_base_yaw_deg', Xsens_to_base_yaw_deg, ...
    'forward_kinematics_std', forward_kinematics_std, ...
    'contact_noise_std', contact_noise_std, ...
    'nu_mag', nu_mag, 'magnetometer_update', true);
result.time = data.time;
result.gt = data.gt;
result.data_folder = data_folder;
result = display_and_save_fixed_results(data, result, results_folder);
end

function print_case_metrics(result)
fprintf('\n=== Fixed-parameter IEKF result ===\n');
print_metrics_block(result.metrics);
fprintf('Magnetometer updates: %d\n', result.mag_update_count);
fprintf('MAT saved to: %s\n', result.output_files.mat);
fprintf('Figures saved under: %s\n', fileparts(result.output_files.trajectory_attitude));
end

function print_metrics_block(metrics)
fprintf('Position RMSE:\n');
fprintf('  x: %.6f m\n', metrics.rmse_pos_xyz(1));
fprintf('  y: %.6f m\n', metrics.rmse_pos_xyz(2));
fprintf('  z: %.6f m\n', metrics.rmse_pos_xyz(3));
fprintf('Pos 3D RMSE: %.6f m\n', metrics.rmse_pos_3d);
fprintf('Attitude axis RMSE:\n');
fprintf('  roll: %.6f deg\n', metrics.rmse_att_rpy(1));
fprintf('  pitch: %.6f deg\n', metrics.rmse_att_rpy(2));
fprintf('  yaw: %.6f deg\n', metrics.rmse_att_rpy(3));
fprintf('Attitude RMSE: %.6f deg (combined roll/pitch/yaw)\n', ...
    metrics.rmse_att_combined);
fprintf('Segment RMSE (%.1f s):\n', metrics.segment_duration_s);
for k = 1:numel(metrics.segments)
    s = metrics.segments(k);
    fprintf(['  %.3f-%.3f s: pos3D=%.6f m, ', ...
        'roll/pitch/yaw=%.6f/%.6f/%.6f deg\n'], ...
        s.t_start, s.t_end, s.rmse_pos_3d, s.rmse_att_rpy);
end
t = metrics.terminal;
fprintf('Terminal error at %.3f s:\n', t.time);
fprintf('  position xyz/norm: %.6f, %.6f, %.6f / %.6f m\n', ...
    t.pos_error_xyz, t.pos_error_3d);
fprintf('  attitude roll/pitch/yaw: %.6f, %.6f, %.6f deg\n', ...
    t.att_error_rpy);
fprintf('  attitude SO(3) geodesic: %.6f deg\n', ...
    t.att_error_geodesic_deg);
end

function result = display_and_save_fixed_results(data, result, results_folder)
prefix='go2real_with_mag'; style='r-'; estimate_label='With magnetometer';
t=data.time; gt_eul=true_euler_rpy(data.gt.quat_xyzw);
axis_chars='xyz'; angle_labels={'roll','pitch','yaw'};

f1=figure('Visible','on','Color','w','Name',[prefix,' position and attitude']);
for axis_id=1:3
    subplot(3,2,2*axis_id-1);
    plot(t,data.gt.position(axis_id,:),'k-','LineWidth',1.1); hold on;
    plot(t,result.p_history(axis_id,:),style,'LineWidth',1.0);
    grid on; ylabel(sprintf('p_%s (m)',axis_chars(axis_id)));
    if axis_id==1, legend('GT',estimate_label,'Location','best'); end
    subplot(3,2,2*axis_id);
    plot(t,gt_eul(axis_id,:),'k-','LineWidth',1.1); hold on;
    plot(t,result.o_history(axis_id,:),style,'LineWidth',1.0);
    grid on; ylabel(sprintf('%s (deg)',angle_labels{axis_id}));
end
subplot(3,2,5); xlabel('Time (s)'); subplot(3,2,6); xlabel('Time (s)');
trajectory_attitude_path=fullfile(results_folder,[prefix,'_trajectory_attitude.png']);
exportgraphics(f1,trajectory_attitude_path,'Resolution',150);

f2=figure('Visible','on','Color','w','Name',[prefix,' 2D and 3D trajectory']);
subplot(1,2,1);
plot(data.gt.position(1,:),data.gt.position(2,:),'k-','LineWidth',1.2); hold on;
plot(result.p_history(1,:),result.p_history(2,:),style,'LineWidth',1.0);
axis equal; grid on; xlabel('X (m)'); ylabel('Y (m)');
legend('GT',estimate_label,'Location','best');
subplot(1,2,2);
plot3(data.gt.position(1,:),data.gt.position(2,:),data.gt.position(3,:), ...
    'k-','LineWidth',1.2); hold on;
plot3(result.p_history(1,:),result.p_history(2,:),result.p_history(3,:), ...
    style,'LineWidth',1.0);
axis equal; grid on; xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)'); view(45,24);
trajectory_2d_3d_path=fullfile(results_folder,[prefix,'_trajectory_2d_3d.png']);
exportgraphics(f2,trajectory_2d_3d_path,'Resolution',150);

mag_diagnostics_path='';
    valid=all(isfinite(result.er_history),1);
    f3=figure('Visible','on','Color','w','Name',[prefix,' mag residual and weights']);
    subplot(2,1,1); plot(data.time(valid),result.er_history(:,valid).');
    grid on; ylabel('e_r'); legend('x','y','z'); title('Magnetometer robust residual');
    subplot(2,1,2); plot(data.time(valid),result.Cy_history(:,valid).');
    grid on; ylabel('Cy'); xlabel('Time (s)'); legend('x','y','z');
    title('Magnetometer robust weight');
    mag_diagnostics_path=fullfile(results_folder,[prefix,'_mag_residual_weights.png']);
    exportgraphics(f3,mag_diagnostics_path,'Resolution',150);

result.output_files=struct( ...
    'mat',fullfile(results_folder,[prefix,'_results.mat']), ...
    'trajectory_attitude',trajectory_attitude_path, ...
    'trajectory_2d_3d',trajectory_2d_3d_path, ...
    'mag_diagnostics',mag_diagnostics_path);
save(result.output_files.mat,'result','-v7.3');
end

function eul_rpy = true_euler_rpy(q_xyzw_cols)
q = q_xyzw_cols.';
eul_rpy = rad2deg(quat2eul([q(:,4), q(:,1:3)], 'XYZ')).';
end

function data = prepare_go2real_data(data_folder, Xsens_to_base_yaw_deg, ...
    mocap_marker_to_base_rpy_deg, mocap_marker_to_base_translation_m)
files = struct( ...
    'imu', 'imu.csv', ...
    'leg', 'leg_kinematics.csv', ...
    'mocap', 'mocap_pose.csv', ...
    'mocap_ref', 'mocap_reference_pose.csv', ...
    'xsens', 'xsens_imu.csv', ...
    'mag', 'xsens_mag.csv');
names = fieldnames(files);
for k = 1:numel(names)
    path_k = fullfile(data_folder, files.(names{k}));
    if ~isfile(path_k)
        error('go2real:MissingFile', 'Required file not found: %s', path_k);
    end
end

imu_tbl = readtable(fullfile(data_folder, files.imu), 'VariableNamingRule', 'preserve');
leg_tbl = readtable(fullfile(data_folder, files.leg), 'VariableNamingRule', 'preserve');
mocap_tbl = readtable(fullfile(data_folder, files.mocap), 'VariableNamingRule', 'preserve');
mocap_ref_tbl = readtable(fullfile(data_folder, files.mocap_ref), 'VariableNamingRule', 'preserve');
xsens_tbl = readtable(fullfile(data_folder, files.xsens), 'VariableNamingRule', 'preserve');
mag_tbl = readtable(fullfile(data_folder, files.mag), 'VariableNamingRule', 'preserve');

require_columns(imu_tbl, files.imu, {'record_timestamp','source_timestamp', ...
    'angular_velocity_x','angular_velocity_y','angular_velocity_z', ...
    'linear_acceleration_x','linear_acceleration_y','linear_acceleration_z'});
require_columns(leg_tbl, files.leg, {'record_timestamp','source_timestamp'});
require_columns(mocap_tbl, files.mocap, {'record_timestamp','source_timestamp', ...
    'relative_position_x','relative_position_y','relative_position_z', ...
    'relative_orientation_x','relative_orientation_y','relative_orientation_z','relative_orientation_w'});
require_columns(mocap_ref_tbl, files.mocap_ref, {'record_timestamp','source_timestamp', ...
    'position_x','position_y','position_z','orientation_x','orientation_y','orientation_z','orientation_w'});
require_columns(xsens_tbl, files.xsens, {'record_timestamp','source_timestamp', ...
    'orientation_x','orientation_y','orientation_z','orientation_w', ...
    'angular_velocity_x','angular_velocity_y','angular_velocity_z'});
require_columns(mag_tbl, files.mag, {'record_timestamp','source_timestamp', ...
    'magnetic_field_x','magnetic_field_y','magnetic_field_z'});

[imu_tbl, stats.imu] = sanitize_time_table(imu_tbl, files.imu, 'source_timestamp');
[leg_tbl, stats.leg] = sanitize_time_table(leg_tbl, files.leg, 'source_timestamp');
[mocap_tbl, stats.mocap] = sanitize_time_table(mocap_tbl, files.mocap, 'source_timestamp');
[xsens_tbl, stats.xsens] = sanitize_time_table(xsens_tbl, files.xsens, 'source_timestamp');
[mag_tbl, stats.mag] = sanitize_time_table(mag_tbl, files.mag, 'source_timestamp');

[clock_a, clock_b, clock_info] = fit_xsens_clock( ...
    xsens_tbl.source_timestamp, xsens_tbl.record_timestamp);
t_xsens_abs = clock_a * xsens_tbl.source_timestamp + clock_b;
t_mag_abs = clock_a * mag_tbl.source_timestamp + clock_b;
t_imu_src = imu_tbl.source_timestamp;
t_leg_src = leg_tbl.source_timestamp;
t_mocap_src = mocap_tbl.source_timestamp;

common_start = max([t_imu_src(1), t_leg_src(1), t_mocap_src(1), ...
    t_xsens_abs(1), t_mag_abs(1)]);
common_end = min([t_imu_src(end), t_leg_src(end), t_mocap_src(end), ...
    t_xsens_abs(end), t_mag_abs(end)]);
if ~(isfinite(common_start) && isfinite(common_end) && common_end > common_start)
    error('go2real:EmptyCommonInterval', 'Sensor streams have no non-empty common interval.');
end

imu_keep = t_imu_src >= common_start & t_imu_src <= common_end;
imu_tbl = imu_tbl(imu_keep, :);
time_abs = imu_tbl.source_timestamp;
time = time_abs - time_abs(1);
dt_series = [NaN; diff(time_abs)];
assert(all(dt_series(2:end) > 0), 'IMU dt must be strictly positive.');

data = struct();
data.data_folder = data_folder;
data.time_abs = time_abs;
data.time = time;
data.dt_series = dt_series;
data.num_steps = numel(time_abs);
data.imu.accel = table_columns(imu_tbl, { ...
    'linear_acceleration_x','linear_acceleration_y','linear_acceleration_z'}).';
data.imu.gyro = table_columns(imu_tbl, { ...
    'angular_velocity_x','angular_velocity_y','angular_velocity_z'}).';
data.leg = build_leg_signals(leg_tbl, time_abs);

mocap_pos = table_columns(mocap_tbl, { ...
    'relative_position_x','relative_position_y','relative_position_z'});
mocap_q_marker = table_columns(mocap_tbl, { ...
    'relative_orientation_x','relative_orientation_y', ...
    'relative_orientation_z','relative_orientation_w'});
[mocap_pos_base, mocap_q_base] = marker_to_base_relative_pose( ...
    mocap_pos, mocap_q_marker, mocap_marker_to_base_rpy_deg, ...
    mocap_marker_to_base_translation_m);
data.gt.position = interp1(t_mocap_src, mocap_pos_base, time_abs, 'linear').';
data.gt.quat_xyzw = interp_quat_xyzw(t_mocap_src, mocap_q_base, time_abs).';
data.gt.native_time = t_mocap_src;
data.gt.native_position = mocap_pos_base.';
data.gt.native_quat_xyzw = mocap_q_base.';
data.gt.reference = mocap_ref_tbl(1, :);

xsens_q = table_columns(xsens_tbl, { ...
    'orientation_x','orientation_y','orientation_z','orientation_w'});
data.xsens.time_abs = t_xsens_abs;
data.xsens.quat_xyzw = xsens_q.';
data.xsens.gyro = table_columns(xsens_tbl, { ...
    'angular_velocity_x','angular_velocity_y','angular_velocity_z'}).';
data.xsens.quat_on_imu_xyzw = interp_quat_xyzw(t_xsens_abs, xsens_q, time_abs).';
data.xsens.clock_a = clock_a;
data.xsens.clock_b = clock_b;
data.xsens.clock_info = clock_info;
data.xsens.yaw_to_base_deg = Xsens_to_base_yaw_deg;

mag_values = table_columns(mag_tbl, { ...
    'magnetic_field_x','magnetic_field_y','magnetic_field_z'});
mag_in_common = t_mag_abs >= time_abs(1) & t_mag_abs <= time_abs(end);
t_mag_common = t_mag_abs(mag_in_common);
mag_values_common = mag_values(mag_in_common, :);
[mag_tick, mag_keep] = nearest_unique_events(t_mag_common, time_abs);
mag_on_imu = nan(3, data.num_steps);
mag_on_imu(:, mag_tick) = mag_values_common(mag_keep, :).';
data.mag.time_abs = t_mag_common;
data.mag.values_xsens = mag_values_common.';
data.mag.on_imu_xsens = mag_on_imu;
data.mag.tick_idx = mag_tick;
data.mag.event_keep = mag_keep;
data.mag.raw_count = numel(t_mag_common);
data.mag.update_count = numel(mag_tick);
assert(data.mag.update_count <= data.mag.raw_count, ...
    'Magnetometer update count exceeds raw event count.');

data.common_start = common_start;
data.common_end = common_end;
data.stats = stats;
print_preprocess_summary(data);
end

function [a, b, info] = fit_xsens_clock(source_t, record_t)
source_t = source_t(:);
record_t = record_t(:);
assert(numel(source_t) == numel(record_t) && numel(source_t) >= 2);
s0 = median(source_t);
r0 = median(record_t);
ds = source_t - s0;
a = (ds.' * (record_t - r0)) / sum(ds.^2);
b = r0 - a * s0;
residual = record_t - (a * source_t + b);
abs_residual = sort(abs(residual));
p95_idx = max(1, ceil(0.95 * numel(abs_residual)));
info = struct('rms', sqrt(mean(residual.^2)), ...
    'p95_abs', abs_residual(p95_idx), 'max_abs', max(abs_residual));
end

function leg = build_leg_signals(leg_tbl, t_imu_abs)
t_leg = leg_tbl.source_timestamp;
order = {'FL', 'FR', 'RL', 'RR'};
n = numel(t_imu_abs);
leg.pos = zeros(3, n, 4);
leg.vel = zeros(3, n, 4);
leg.omega = zeros(3, n, 4);
leg.force = zeros(3, n, 4);
leg.contact = zeros(4, n);
for k = 1:4
    prefix = order{k};
    pos_names = strcat(prefix, {'_foot_pos_x','_foot_pos_y','_foot_pos_z'});
    vel_names = strcat(prefix, {'_foot_vel_x','_foot_vel_y','_foot_vel_z'});
    omega_names = strcat(prefix, { ...
        '_foot_angular_vel_x','_foot_angular_vel_y','_foot_angular_vel_z'});
    force_names = strcat(prefix, { ...
        '_foot_force_observation_x','_foot_force_observation_y', ...
        '_foot_force_observation_z'});
    contact_name = [prefix '_foot_contact'];
    selected = [pos_names, vel_names, omega_names, force_names, {contact_name}];
    require_columns(leg_tbl, 'leg_kinematics.csv', selected);
    assert(all(startsWith(selected, [prefix '_'])), ...
        'Leg field mapping for %s contains a different leg prefix.', prefix);
    leg.pos(:, :, k) = interp1(t_leg, table_columns(leg_tbl, pos_names), ...
        t_imu_abs, 'linear').';
    leg.vel(:, :, k) = interp1(t_leg, table_columns(leg_tbl, vel_names), ...
        t_imu_abs, 'linear').';
    leg.omega(:, :, k) = interp1(t_leg, table_columns(leg_tbl, omega_names), ...
        t_imu_abs, 'linear').';
    leg.force(:, :, k) = interp1(t_leg, table_columns(leg_tbl, force_names), ...
        t_imu_abs, 'linear').';
    leg.contact(k, :) = previous_hold(t_leg, leg_tbl.(contact_name), t_imu_abs).';
end
if any(~isfinite([leg.pos(:); leg.vel(:); leg.omega(:); leg.force(:); leg.contact(:)]))
    error('go2real:InvalidLegData', 'Aligned leg signals contain non-finite values.');
end
if ~all(ismember(leg.contact(:), [0, 1]))
    error('go2real:InvalidContact', 'Foot contact must remain binary after previous hold.');
end
leg.order = order;
end

function values = table_columns(tbl, names)
require_columns(tbl, 'table', names);
values = zeros(height(tbl), numel(names));
for k = 1:numel(names)
    values(:, k) = tbl.(names{k});
end
if any(~isfinite(values(:)))
    error('go2real:NonFiniteSignal', 'Signal columns contain non-finite values.');
end
end

function q_query_xyzw = interp_quat_xyzw(t, q_xyzw, tq)
t = t(:);
tq = tq(:);
q_xyzw = normalize_quat_rows(make_quat_continuous_rows(q_xyzw));
if tq(1) < t(1) || tq(end) > t(end)
    error('go2real:QuaternionExtrapolation', 'Quaternion query exceeds source time range.');
end
left = interp1(t, (1:numel(t)).', tq, 'previous');
left(tq == t(end)) = numel(t) - 1;
left = min(max(left, 1), numel(t) - 1);
alpha = (tq - t(left)) ./ (t(left + 1) - t(left));
q_obj = quaternion(q_xyzw(:, 4), q_xyzw(:, 1), q_xyzw(:, 2), q_xyzw(:, 3));
q_interp = slerp(q_obj(left), q_obj(left + 1), alpha);
wxyz = compact(q_interp);
q_query_xyzw = [wxyz(:, 2:4), wxyz(:, 1)];
end

function q = make_quat_continuous_rows(q)
for k = 2:size(q, 1)
    if dot(q(k, :), q(k - 1, :)) < 0
        q(k, :) = -q(k, :);
    end
end
end

function q = normalize_quat_rows(q)
n = vecnorm(q, 2, 2);
if any(~isfinite(n) | n < 1e-12)
    error('go2real:InvalidQuaternion', 'Quaternion rows must have finite nonzero norms.');
end
q = q ./ n;
end

function print_preprocess_summary(data)
fprintf('go2real common interval: %.6f .. %.6f (%.3f s), IMU samples=%d\n', ...
    data.common_start,data.common_end,data.time(end),data.num_steps);
fprintf('IMU dt: median=%.6f s, min=%.6f s, max=%.6f s\n', ...
    median(data.dt_series(2:end)),min(data.dt_series(2:end)),max(data.dt_series(2:end)));
fprintf('Xsens clock: robot_time = %.12f * source_time + %.6f\n', ...
    data.xsens.clock_a,data.xsens.clock_b);
fprintf('Xsens clock residual: RMS=%.6f s, P95=%.6f s, max=%.6f s\n', ...
    data.xsens.clock_info.rms,data.xsens.clock_info.p95_abs,data.xsens.clock_info.max_abs);
fprintf('Leg mapping: d0=FL, d1=FR, d2=RL, d3=RR\n');
fprintf('Fixed Xsens->base yaw: %.6f deg\n',data.xsens.yaw_to_base_deg);
fprintf('Mag events: raw=%d, unique IMU updates=%d (%.3f Hz)\n', ...
    data.mag.raw_count,data.mag.update_count,data.mag.update_count/data.time(end));
end

function params = fixed_iekf_params(forward_kinematics_std, contact_noise_std)
noise_scale = 0.0001;
params.gravity = [0; 0; -9.5775844];
params.bg0 = [-0.00541776447; -0.00189676647; -0.00292339321];
params.ba0 = [0; 0; 0] ;
params.Qg = diag((0.008 * ones(3, 1)).^2) * noise_scale;
params.Qbg = diag((0.0025  * ones(3, 1)).^2) * noise_scale;
params.Qa = diag((0.16 * ones(3, 1)).^2) * noise_scale;
params.Qba = diag((0.00025 * ones(3, 1)).^2) * noise_scale;
params.Qco = diag((contact_noise_std * ones(3, 1)).^2) * noise_scale;
params.Qe = diag((deg2rad(0.5) * ones(3, 1)).^2) * noise_scale;
params.Np = diag((forward_kinematics_std * ones(3, 1)).^2) * noise_scale;
params.N_mag = diag((10 * ones(3, 1)).^2) * noise_scale;
params.r_contact_world = [0; 0; 0.022];
params.P0 = blkdiag(diag((0.01 * ones(3, 1)).^2), ...
    diag((0.1 * ones(3, 1)).^2), ...
    diag((0.01 * ones(3, 1)).^2), ...
    diag((1.0 * ones(3, 1)).^2), ...
    diag((1.0 * ones(3, 1)).^2), ...
    diag((1.0 * ones(3, 1)).^2), ...
    diag((1.0 * ones(3, 1)).^2), ...
    diag((0.01 * ones(3, 1)).^2), ...
    diag((1.0 * ones(3, 1)).^2)) * noise_scale;
params.noise_scale = noise_scale;
params.forward_kinematics_std = forward_kinematics_std;
params.contact_noise_std = contact_noise_std;
end

function result = run_iekf_case(data, params, nu_mag)
global NU_P RHO_P TAU2P NU_MAG_GLOBAL;
NU_P = [1e6 * ones(9, 1); 5 * ones(12, 1); 1e6 * ones(6, 1)];
RHO_P = [ones(9, 1); repmat([0.8; 0.8; 1], 4, 1); ones(6, 1)];
TAU2P = ones(27, 1);
NU_MAG_GLOBAL = nu_mag * ones(3, 1);

n = data.num_steps;
q0 = data.gt.quat_xyzw(:, 1);
R0 = QuaternionToRotationMatrix(q0.');
p0 = data.gt.position(:, 1);
v0 = zeros(3, 1);
leg_pos = cell(1, 4);
leg_omega = cell(1, 4);
contact = cell(1, 4);
foothold = cell(1, 4);
for k = 1:4
    leg_pos{k} = data.leg.pos(:, :, k);
    leg_omega{k} = data.leg.omega(:, :, k);
    contact{k} = data.leg.contact(k, :);
    foothold{k} = p0 + R0 * leg_pos{k}(:, 1);
end
[X, theta] = ConstructState(R0, v0, p0, foothold{1}, foothold{2}, ...
    foothold{3}, foothold{4}, params.bg0, params.ba0);
P = params.P0;

p_history = zeros(3, n);
o_history = zeros(3, n);
er_history = nan(3, n);
Cy_history = nan(3, n);
p_history(:, 1) = p0;
o_history(:, 1) = RotationMatrixToEulerAngles(R0);

R_XB = eul2rotm(deg2rad([0, 0, data.xsens.yaw_to_base_deg]), 'XYZ');
mag_bias_xsens = [-0.233; 0.058; -0.178];
mag_xsens_corrected = data.mag.on_imu_xsens - mag_bias_xsens;
mag_body = R_XB.' * mag_xsens_corrected;
[h_n, mag_available] = initial_horizontal_mag_reference( ...
    mag_body, data.gt.quat_xyzw);
mag_update_count = 0;

for i = 2:n
    dt = data.dt_series(i);
    [X_pred, theta_pred, P_pred] = PredictState(X, theta, P, ...
        data.imu.gyro, data.imu.accel, dt, params.gravity, i, ...
        contact{1}, contact{2}, contact{3}, contact{4}, ...
        leg_omega{1}, leg_omega{2}, leg_omega{3}, leg_omega{4}, ...
        params.r_contact_world, params.Qg, params.Qa, params.Qco, ...
        params.Qbg, params.Qba);
    P_pred = enforce_covariance_symmetry(P_pred);
    if mag_available && all(isfinite(mag_body(:, i)))
        [X_mag, theta_mag, P_mag, out_mag] = UpdateState_Mag_Projected( ...
            X_pred, theta_pred, P_pred, mag_body(:, i), h_n, params.N_mag);
        er_history(:, i) = out_mag.er;
        Cy_history(:, i) = out_mag.Cy;
        mag_update_count = mag_update_count + 1;
    else
        X_mag = X_pred;
        theta_mag = theta_pred;
        P_mag = P_pred;
    end
    P_mag = enforce_covariance_symmetry(P_mag);
    [X, theta, P] = UpdateState_forwardkinematics( ...
        X_mag, theta_mag, P_mag, contact{1}, contact{2}, contact{3}, contact{4}, ...
        leg_pos{1}, leg_pos{2}, leg_pos{3}, leg_pos{4}, i, params.Qe, params.Np);
    P = enforce_covariance_symmetry(P);
    p_history(:, i) = X(1:3, 5);
    o_history(:, i) = RotationMatrixToEulerAngles(X(1:3, 1:3));
end

metrics = compute_case_metrics(p_history, o_history, data.gt.position, ...
    data.gt.quat_xyzw, data.time);
valid_cy = Cy_history(isfinite(Cy_history));
if isempty(valid_cy)
    cy_median = NaN;
    cy_floor_fraction = NaN;
else
    cy_median = median(valid_cy);
    cy_floor_fraction = mean(valid_cy <= 1.0001e-4);
end
result = struct('nu_mag', nu_mag, ...
    'p_history', p_history, 'o_history', o_history, ...
    'er_history', er_history, 'Cy_history', Cy_history, ...
    'mag_body', mag_body, 'mag_bias_xsens', mag_bias_xsens, 'h_n', h_n, ...
    'mag_update_count', mag_update_count, 'metrics', metrics, ...
    'cy_median', cy_median, 'cy_floor_fraction', cy_floor_fraction);
end

function [h_n, available] = initial_horizontal_mag_reference(mag_body, gt_quat_xyzw)
valid = find(all(isfinite(mag_body), 1), 20, 'first');
available = ~isempty(valid);
h_n = [1; 0; 0];
if ~available
    return;
end
m_nav = zeros(3, numel(valid));
for k = 1:numel(valid)
    q = gt_quat_xyzw(:, valid(k));
    R = QuaternionToRotationMatrix(q.');
    m_nav(:, k) = R * mag_body(:, valid(k));
end
h = mean(m_nav, 2);
h(3) = 0;
if norm(h) < 1e-9
    available = false;
else
    h_n = h / norm(h);
end
end

function metrics = compute_case_metrics(p_est, o_est, p_true, q_true_xyzw, time)
p_err = p_est - p_true;
metrics.rmse_pos_xyz = sqrt(mean(p_err.^2, 2));
metrics.rmse_pos_3d = sqrt(mean(sum(p_err.^2, 1)));
q_rows = q_true_xyzw.';
eul_true = rad2deg(quat2eul([q_rows(:, 4), q_rows(:, 1:3)], 'XYZ')).';
att_err_rpy = wrap_to_180(o_est - eul_true);
metrics.rmse_att_rpy = sqrt(mean(att_err_rpy.^2, 2));
metrics.rmse_att_ypr = metrics.rmse_att_rpy([3, 2, 1]);
metrics.rmse_att_combined = sqrt(mean(metrics.rmse_att_ypr.^2));

metrics.segment_duration_s = 10;
t_end = time(end);
t_start = 0:metrics.segment_duration_s:t_end;
if numel(t_start) > 1 && abs(t_start(end) - t_end) < 10 * eps(t_end)
    t_start(end) = [];
end
segment_template = struct('t_start', 0, 't_end', 0, 'sample_count', 0, ...
    'rmse_pos_xyz', zeros(3, 1), 'rmse_pos_3d', 0, ...
    'rmse_att_rpy', zeros(3, 1), 'rmse_att_ypr', zeros(3, 1), ...
    'rmse_att_combined', 0);
metrics.segments = repmat(segment_template, 1, numel(t_start));
for k = 1:numel(t_start)
    segment_end = min(t_start(k) + metrics.segment_duration_s, t_end);
    if k < numel(t_start)
        idx = time >= t_start(k) & time < segment_end;
    else
        idx = time >= t_start(k) & time <= segment_end;
    end
    segment = segment_template;
    segment.t_start = t_start(k);
    segment.t_end = segment_end;
    segment.sample_count = nnz(idx);
    segment.rmse_pos_xyz = sqrt(mean(p_err(:, idx).^2, 2));
    segment.rmse_pos_3d = sqrt(mean(sum(p_err(:, idx).^2, 1)));
    segment.rmse_att_rpy = sqrt(mean(att_err_rpy(:, idx).^2, 2));
    segment.rmse_att_ypr = segment.rmse_att_rpy([3, 2, 1]);
    segment.rmse_att_combined = sqrt(mean(segment.rmse_att_ypr.^2));
    metrics.segments(k) = segment;
end

terminal = struct();
terminal.time = t_end;
terminal.pos_error_xyz = p_err(:, end);
terminal.pos_error_3d = norm(terminal.pos_error_xyz);
terminal.att_error_rpy = att_err_rpy(:, end);
terminal.att_error_ypr = terminal.att_error_rpy([3, 2, 1]);
terminal.att_error_combined = sqrt(mean(terminal.att_error_rpy.^2));
R_est = eul2rotm(deg2rad(o_est(:, end).'), 'XYZ');
R_true = quat2rotm([q_rows(end, 4), q_rows(end, 1:3)]);
cos_angle = max(-1, min(1, (trace(R_true.' * R_est) - 1) / 2));
terminal.att_error_geodesic_deg = rad2deg(acos(cos_angle));
metrics.terminal = terminal;
end

function P = enforce_covariance_symmetry(P)
P = 0.5 * (P + P.');
end

function values_q = previous_hold(t, values, tq)
t = t(:);
tq = tq(:);
values_q = interp1(t, values, tq, 'previous');
end

function [tick_idx, event_keep] = nearest_unique_events(t_event, t_tick)
t_event = t_event(:);
t_tick = t_tick(:);
candidate_tick = interp1(t_tick, (1:numel(t_tick)).', t_event, 'nearest');
valid = isfinite(candidate_tick);
event_ids = find(valid);
candidate_tick = candidate_tick(valid);
unique_ticks = unique(candidate_tick, 'stable');
event_keep = zeros(numel(unique_ticks), 1);
for k = 1:numel(unique_ticks)
    members = event_ids(candidate_tick == unique_ticks(k));
    [~, local] = min(abs(t_event(members) - t_tick(unique_ticks(k))));
    event_keep(k) = members(local);
end
tick_idx = unique_ticks;
end

function angle_deg = wrap_to_180(angle_deg)
angle_deg = mod(angle_deg + 180, 360) - 180;
end

function require_columns(tbl, file_name, required_names)
required_names = cellstr(required_names);
missing = required_names(~ismember(required_names, tbl.Properties.VariableNames));
if ~isempty(missing)
    error('go2real:MissingColumns', '%s missing columns: %s', ...
        file_name, strjoin(missing, ', '));
end
end

function [tbl, info] = sanitize_time_table(tbl, file_name, time_name)
require_columns(tbl, file_name, {time_name});
t = tbl.(time_name);
if ~isnumeric(t) || any(~isfinite(t))
    error('go2real:InvalidTimestamp', '%s.%s must be finite numeric values.', ...
        file_name, time_name);
end
[~, order] = sort(t, 'ascend');
tbl = tbl(order, :);
t = tbl.(time_name);
[~, unique_idx] = unique(t, 'stable');
duplicate_count = height(tbl) - numel(unique_idx);
tbl = tbl(unique_idx, :);
t = tbl.(time_name);
if numel(t) < 2 || any(diff(t) <= 0)
    error('go2real:InvalidTimestamp', ...
        '%s.%s cannot form a strictly increasing time axis.', file_name, time_name);
end
info = struct('duplicate_count', duplicate_count, 'sample_count', height(tbl), ...
    'start_time', t(1), 'end_time', t(end), ...
    'median_dt', median(diff(t)));
end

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
        er = mag_whitened_innovation(br, Z, H, x_tlast);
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
    % Joseph update uses the same final effective covariance that produced K.
    P_update = joseph_covariance_update(P_pred, K, H, V_1);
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

function [X_update, theta_update, P_update, out] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3)
    global NU_P RHO_P TAU2P UPDATE_DIAG_LAST;
    nu_p = NU_P;
    rhop = RHO_P;
    tau2p = TAU2P;
    nu_p_ = nu_p;
    n = length(P_pred);
    for ii = 1:n
        if rhop(ii) ~= 1
            nu_p_(ii) = rhop(ii) * nu_p(ii);
            nu_p(ii) = nu_p_(ii) + 1;
        end
    end
    NU_P = nu_p;

    num = 4;
    cnt = 4;
    bp = chol(P_pred, 'lower');
    X_Cell = repmat({X_pred}, 1, length(Y)/size(X_pred, 1));
    Z = blkdiag(X_Cell{:}) * Y - b;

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
        Cx = diag((nu_p + 1) ./ (tau2p .* nu_p + ep .* ep));

        for kk = 1:n
            if(Cx(kk,kk) < 0.0001)
                Cx(kk,kk) = 0.0001;
            end
        end

        P_1 = bp/Cx*bp';
        S = H * P_1 * H' + N;
        K_1 = (P_1 * H')/S;
        x_t = K_1*PI*Z;
    end
    K = K_1;
    delta = x_t;
    dX = exp_(delta(1:end-6));
    dtheta = delta(end-5:end);
    X_update = dX * X_pred;
    theta_update = dtheta + theta_pred;
    I = eye(size(P_pred));
    P_update = (I - K*H) * P_pred * (I - K*H)' + K * N * K';

    c0_stance = contact_0(i) > 0.5;
    c1_stance = contact_1(i) > 0.5;
    c2_stance = contact_2(i) > 0.5;
    c3_stance = contact_3(i) > 0.5;
    stance_mask = true(n, 1);
    % error-state ordering (27): [R(1:3), v(4:6), p(7:9), d0(10:12), d1(13:15), d2(16:18), d3(19:21), bg(22:24), ba(25:27)]
    stance_mask(10:12) = c0_stance;
    stance_mask(13:15) = c1_stance;
    stance_mask(16:18) = c2_stance;
    stance_mask(19:21) = c3_stance;
    if i >= 20
        W_top = bp \ eye(n);
        vp = sum(W_top .* (P_update * W_top')', 2);
        for ii = 1:n
            if ~stance_mask(ii)
                tau2p(ii) = 1;
            elseif rhop(ii) == 1
            else
                tau2p(ii) = rhop(ii) * tau2p(ii) + (ep(ii) * ep(ii)') / nu_p(ii) + vp(ii) / nu_p(ii);
            end
        end
    end
    TAU2P = tau2p;

    out.iter = cnt-num;
    out.ep = ep;
    out.Cx = diag(Cx);
    out.nu_p = nu_p(:);
    out.tau2p = tau2p(:);
    UPDATE_DIAG_LAST = out;
end


% Contact-aware forward-kinematics update.

function [X_update, theta_update, P_update, out] = UpdateState_forwardkinematics(X_pred, theta_pred, P_pred, contact_0, contact_1, contact_2, contact_3, d0_measure_pos, d1_measure_pos, d2_measure_pos, d3_measure_pos, i, Qe, Np)
    global NU_P TAU2P UPDATE_DIAG_LAST;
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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);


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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);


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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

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
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

    
    % Single-leg contact.
    elseif contact_0(i) > 0.5 && contact_1(i) <= 0.5 && contact_2(i) <= 0.5 && contact_3(i) <= 0.5

        Y = [d0_measure_pos(1:3, i); 0; 1; -1; 0; 0; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), eye(3), zeros(3), zeros(3), zeros(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

    elseif contact_0(i) <= 0.5 && contact_1(i) > 0.5 && contact_2(i) <= 0.5 && contact_3(i) <= 0.5 

        Y = [d1_measure_pos(1:3, i); 0; 1; 0; -1; 0; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), eye(3), zeros(3), zeros(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

    elseif contact_0(i) <= 0.5 && contact_1(i) <= 0.5 && contact_2(i) > 0.5 && contact_3(i) <= 0.5

        Y = [d2_measure_pos(1:3, i); 0; 1; 0; 0; -1; 0];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), eye(3), zeros(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);

    elseif contact_0(i) <= 0.5 && contact_1(i) <= 0.5 && contact_2(i) <= 0.5 && contact_3(i) > 0.5

        Y = [d3_measure_pos(1:3, i); 0; 1; 0; 0; 0; -1];
        b = zeros(size(Y));
        H = [zeros(3), zeros(3), -eye(3), zeros(3), zeros(3), zeros(3), eye(3), zeros(3, 6)];
        N = R_pred*Qe*R_pred' + Np;
        PI = [eye(3), zeros(3,6)];
        [X_update, theta_update, P_update] = UpdateState(X_pred, theta_pred, P_pred, Y, b, H, N, PI, i, contact_0, contact_1, contact_2, contact_3);


    end
    if isempty(UPDATE_DIAG_LAST)
        X_update = X_pred;
        theta_update = theta_pred;
        P_update = P_pred;
        out = struct('ep', zeros(27,1), 'Cx', ones(27,1), 'nu_p', NU_P(:), 'tau2p', TAU2P(:));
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

function [p_base, q_base_xyzw] = marker_to_base_relative_pose( ...
    p_marker, q_marker_xyzw, rpy_deg, p_BM)
validateattributes(p_marker, {'numeric'}, {'2d', 'ncols', 3, 'finite'}, ...
    mfilename, 'p_marker');
validateattributes(q_marker_xyzw, {'numeric'}, {'2d', 'ncols', 4, 'finite'}, ...
    mfilename, 'q_marker_xyzw');
validateattributes(rpy_deg, {'numeric'}, {'vector', 'numel', 3, 'finite'}, ...
    mfilename, 'rpy_deg');
validateattributes(p_BM, {'numeric'}, {'vector', 'numel', 3, 'finite'}, ...
    mfilename, 'p_BM');
assert(size(p_marker, 1) == size(q_marker_xyzw, 1), ...
    'output6:PoseSizeMismatch', 'Position and quaternion row counts must match.');

q_marker_xyzw = normalize_and_continuous_quat_rows(q_marker_xyzw);
R_BM = eul2rotm(deg2rad(reshape(rpy_deg, 1, [])), 'XYZ');
p_BM = p_BM(:);
p_base = zeros(size(p_marker));
q_base_xyzw = zeros(size(q_marker_xyzw));
for k = 1:size(q_marker_xyzw, 1)
    q = q_marker_xyzw(k, :);
    R_M0Mt = quat2rotm([q(4), q(1:3)]);
    R_B0Bt = R_BM * R_M0Mt * R_BM.';
    p_base(k, :) = (R_BM * p_marker(k, :).' + ...
        (eye(3) - R_B0Bt) * p_BM).';
    q_wxyz = rotm2quat(R_B0Bt);
    q_base_xyzw(k, :) = [q_wxyz(2:4), q_wxyz(1)];
end
q_base_xyzw = marker_make_quat_continuous_rows(q_base_xyzw);
end

function q_rows = normalize_and_continuous_quat_rows(q_rows)
q_rows = marker_make_quat_continuous_rows(q_rows);
n = sqrt(sum(q_rows.^2, 2));
assert(all(n > 0), 'output6:ZeroQuaternion', 'Quaternion norm must be positive.');
q_rows = q_rows ./ n;
end

function q_rows = marker_make_quat_continuous_rows(q_rows)
for k = 2:size(q_rows, 1)
    if dot(q_rows(k - 1, :), q_rows(k, :)) < 0
        q_rows(k, :) = -q_rows(k, :);
    end
end
end

function er = mag_whitened_innovation(br, Z, H, delta)
er = br \ (Z - H * delta);
end

function P_update = joseph_covariance_update(P, K, H, V_effective)
I = eye(size(P));
P_update = (I - K * H) * P * (I - K * H)' + ...
    K * V_effective * K';
end
