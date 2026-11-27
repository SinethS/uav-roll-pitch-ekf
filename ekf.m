%% UAV Roll and Pitch Estimation using Extended Kalman Filter (EKF)
% Octave & MATLAB Compatible Version (Consistent Euler & Body Rates)
clear; clc; close all;

% Fix random seed (works on both older Octave and Octave 11+ / MATLAB)
if exist('rng', 'file') || exist('rng', 'builtin')
    rng(1);
else
    rand('state', 1);
    randn('state', 1);
end

%% =========================================================================
% STEP 1: GENERATE THE GROUND TRUTH (Consistent Euler & Body Rates)
% =========================================================================
dt = 0.01;                  % Time step (100 Hz simulation)
t = 0:dt:60;                % Simulate for 60 seconds
N = length(t);

% Simulate smooth drone movement using sine waves (Convert degrees to radians)
phi_true   = deg2rad(15 * sin(0.5 * t));       % True Roll:  +/- 15 degrees
theta_true = deg2rad(10 * cos(0.5 * t));       % True Pitch: +/- 10 degrees

% True Euler angle rates (time derivatives, assuming psi_dot = 0)
phi_dot   = deg2rad(15 * 0.5 * cos(0.5 * t));
theta_dot = deg2rad(-10 * 0.5 * sin(0.5 * t));

% Convert Euler rates to consistent body-frame angular velocities (Z-Y-X sequence)
p_true = phi_dot;
q_true = theta_dot .* cos(phi_true);
r_true = -theta_dot .* sin(phi_true);

%% =========================================================================
% STEP 2: SIMULATE NOISY SENSOR MEASUREMENTS
% =========================================================================
% 2A. Simulate 3-Axis Gyroscope (Add Constant Bias on p,q + Electrical Noise)
bias_p_true = deg2rad(0.5);   % Gyro Roll Bias (Drift)
bias_q_true = deg2rad(-0.3);  % Gyro Pitch Bias (Drift)
gyro_noise  = deg2rad(0.1);   % Gyro noise standard deviation

gyro_p = p_true + bias_p_true + gyro_noise * randn(1, N);
gyro_q = q_true + bias_q_true + gyro_noise * randn(1, N);
gyro_r = r_true + gyro_noise * randn(1, N); % Yaw-rate gyro (assumed bias-free)

% 2B. Simulate 3-Axis Accelerometer (Gravity Distribution + Heavy Vibration Noise)
g = 9.81;                     % Gravity (m/s^2)
accel_noise = 0.5;            % High noise from drone propellers

acc_x = -g * sin(theta_true)                  + accel_noise * randn(1, N);
acc_y =  g * sin(phi_true) .* cos(theta_true) + accel_noise * randn(1, N);
acc_z =  g * cos(phi_true) .* cos(theta_true) + accel_noise * randn(1, N);

%% =========================================================================
% STEP 3: EKF INITIALIZATION
% =========================================================================
% State Vector x = [Roll; Pitch; Gyro_Bias_Roll; Gyro_Bias_Pitch]
x = [0; 0; 0; 0];                     % Initial guess

% Covariance Matrix (P) - Represents our uncertainty in the initial guess
P = eye(4) * 0.1;

% Process Noise Matrix (Q) - Tuning parameter for Gyro trust
Q = diag([1e-4, 1e-4, 1e-6, 1e-6]);

% Measurement Noise Matrix (R) - Tuning parameter for Accel trust
R = diag([1e-2, 1e-2]);

% Measurement Mapping Matrix (H) - We only measure Roll and Pitch
H = [1, 0, 0, 0;
     0, 1, 0, 0];

% Arrays to store the EKF results for plotting
x_est_history = zeros(4, N);
x_est_history(:, 1) = x;

accel_roll_raw  = zeros(1, N);
accel_pitch_raw = zeros(1, N);

%% =========================================================================
% STEP 4: THE EXTENDED KALMAN FILTER LOOP
% =========================================================================
for k = 2:N
    phi   = x(1);
    theta = x(2);
    bp    = x(3);
    bq    = x(4);

    p = gyro_p(k);
    q = gyro_q(k);
    r = gyro_r(k);

    % ---------------------------------------------------------
    % A. PREDICTION STEP (Full Non-Linear Kinematic Equations)
    % ---------------------------------------------------------
    phi_new   = phi   + ((p - bp) + (q - bq)*sin(phi)*tan(theta) + r*cos(phi)*tan(theta)) * dt;
    theta_new = theta + ((q - bq)*cos(phi) - r*sin(phi)) * dt;

    x_pred = [phi_new; theta_new; bp; bq];

    % Calculate the exact Jacobian Matrix (F) including r terms
    F11 = 1 + ((q - bq)*cos(phi)*tan(theta) - r*sin(phi)*tan(theta)) * dt;
    F12 = ((q - bq)*sin(phi) + r*cos(phi)) * (sec(theta)^2) * dt;
    F13 = -dt;
    F14 = -sin(phi)*tan(theta) * dt;

    F21 = (-(q - bq)*sin(phi) - r*cos(phi)) * dt;
    F22 = 1;
    F23 = 0;
    F24 = -cos(phi) * dt;

    F = [F11, F12, F13, F14;
         F21, F22, F23, F24;
           0,   0,   1,   0;
           0,   0,   0,   1];

    P_pred = F * P * F' + Q;

    % ---------------------------------------------------------
    % B. UPDATE STEP (Using Accelerometer Data)
    % ---------------------------------------------------------
    z_phi   = atan2(acc_y(k), acc_z(k));
    z_theta = atan2(-acc_x(k), sqrt(acc_y(k)^2 + acc_z(k)^2));
    z = [z_phi; z_theta];

    accel_roll_raw(k)  = z_phi;
    accel_pitch_raw(k) = z_theta;

    y = z - H * x_pred;
    S = H * P_pred * H' + R;
    K = P_pred * H' / S;

    x = x_pred + K * y;
    P = (eye(4) - K * H) * P_pred;
    P = 0.5 * (P + P');

    x_est_history(:, k) = x;
end

%% =========================================================================
% STEP 5: VISUALIZATION & RESULTS (PLOTS 1-6)
% =========================================================================
phi_true_deg   = rad2deg(phi_true);
theta_true_deg = rad2deg(theta_true);
ekf_roll_deg   = rad2deg(x_est_history(1, :));
ekf_pitch_deg  = rad2deg(x_est_history(2, :));
ekf_bias_p_deg = rad2deg(x_est_history(3, :));
ekf_bias_q_deg = rad2deg(x_est_history(4, :));

gyro_p_deg = rad2deg(gyro_p);
gyro_q_deg = rad2deg(gyro_q);
gyro_r_deg = rad2deg(gyro_r);

% --- Plot 1: Noisy Gyro Readings ---
figure('Name', '1. Noisy Gyro Readings', 'Position', [50, 50, 700, 350]);
plot(t, gyro_p_deg, 'Color', [0.4 0.6 0.9]); hold on;
plot(t, gyro_q_deg, 'Color', [0.9 0.5 0.5]);
plot(t, gyro_r_deg, 'Color', [0.5 0.8 0.5]);
title('1. Simulated Noisy Gyroscope Measurements');
xlabel('Time (s)'); ylabel('Angular Velocity (Deg/s)');
legend('Gyro X (p)', 'Gyro Y (q)', 'Gyro Z (r)', 'Location', 'Best');
grid on;

% --- Plot 2: Noisy Accelerometer Readings ---
figure('Name', '2. Noisy Accelerometer', 'Position', [100, 100, 700, 350]);
plot(t, acc_x, 'r'); hold on;
plot(t, acc_y, 'g');
plot(t, acc_z, 'b');
title('2. Simulated Noisy Accelerometer Measurements');
xlabel('Time (s)'); ylabel('Acceleration (m/s^2)');
legend('Accel X', 'Accel Y', 'Accel Z', 'Location', 'Best');
grid on;

% --- Plot 3: Actual Pitch vs Estimated Pitch ---
figure('Name', '3. Pitch Estimation', 'Position', [150, 150, 700, 350]);
plot(t, theta_true_deg, 'g', 'LineWidth', 2); hold on;
plot(t, ekf_pitch_deg, 'r--', 'LineWidth', 2);
title('3. UAV Pitch Angle (\theta): Actual vs Estimated');
xlabel('Time (s)'); ylabel('Angle (Degrees)');
legend('Actual Pitch', 'Estimated Pitch (EKF)', 'Location', 'Best');
grid on;

% --- Plot 4: Actual Roll vs Estimated Roll ---
figure('Name', '4. Roll Estimation', 'Position', [200, 200, 700, 350]);
plot(t, phi_true_deg, 'g', 'LineWidth', 2); hold on;
plot(t, ekf_roll_deg, 'b--', 'LineWidth', 2);
title('4. UAV Roll Angle (\phi): Actual vs Estimated');
xlabel('Time (s)'); ylabel('Angle (Degrees)');
legend('Actual Roll', 'Estimated Roll (EKF)', 'Location', 'Best');
grid on;

% --- Plot 5: Estimated vs Actual Roll Bias ---
figure('Name', '5. Roll Bias Tracking', 'Position', [250, 250, 700, 350]);
plot(t, ekf_bias_p_deg, 'b', 'LineWidth', 2); hold on;
plot([t(1), t(end)], [rad2deg(bias_p_true), rad2deg(bias_p_true)], 'k--', 'LineWidth', 1.5);
title('5. Gyroscope Roll Bias Tracking');
xlabel('Time (s)'); ylabel('Bias (Degrees/s)');
legend('Estimated Roll Bias', 'Actual Roll Bias', 'Location', 'Best');
grid on;

% --- Plot 6: Estimated vs Actual Pitch Bias ---
figure('Name', '6. Pitch Bias Tracking', 'Position', [300, 300, 700, 350]);
plot(t, ekf_bias_q_deg, 'r', 'LineWidth', 2); hold on;
plot([t(1), t(end)], [rad2deg(bias_q_true), rad2deg(bias_q_true)], 'k--', 'LineWidth', 1.5);
title('6. Gyroscope Pitch Bias Tracking');
xlabel('Time (s)'); ylabel('Bias (Degrees/s)');
legend('Estimated Pitch Bias', 'Actual Pitch Bias', 'Location', 'Best');
grid on;

%% =========================================================================
% STEP 6: BASELINE ESTIMATES (Consistent with r)
% =========================================================================
acc_roll  = atan2(acc_y, acc_z);
acc_pitch = atan2(-acc_x, sqrt(acc_y.^2 + acc_z.^2));

gyro_roll  = zeros(1, N);   gyro_pitch = zeros(1, N);
gyro_roll(1)  = phi_true(1);
gyro_pitch(1) = theta_true(1);
for k = 2:N
    ph = gyro_roll(k-1);  th = gyro_pitch(k-1);
    gyro_roll(k)  = ph + (gyro_p(k) + gyro_q(k)*sin(ph)*tan(th) + gyro_r(k)*cos(ph)*tan(th)) * dt;
    gyro_pitch(k) = th + (gyro_q(k)*cos(ph) - gyro_r(k)*sin(ph)) * dt;
end

alpha = 0.98;
cf_roll  = zeros(1, N);   cf_pitch = zeros(1, N);
for k = 2:N
    ph = cf_roll(k-1);  th = cf_pitch(k-1);
    roll_pred  = ph + (gyro_p(k) + gyro_q(k)*sin(ph)*tan(th) + gyro_r(k)*cos(ph)*tan(th)) * dt;
    pitch_pred = th + (gyro_q(k)*cos(ph) - gyro_r(k)*sin(ph)) * dt;
    cf_roll(k)  = alpha * roll_pred  + (1 - alpha) * acc_roll(k);
    cf_pitch(k) = alpha * pitch_pred + (1 - alpha) * acc_pitch(k);
end

%% =========================================================================
% STEP 7: ERROR METRICS (All in Degrees, Octave-compatible printout)
% =========================================================================
roll_acc_deg  = rad2deg(acc_roll);    pitch_acc_deg  = rad2deg(acc_pitch);
roll_gyr_deg  = rad2deg(gyro_roll);   pitch_gyr_deg  = rad2deg(gyro_pitch);
roll_cf_deg   = rad2deg(cf_roll);     pitch_cf_deg   = rad2deg(cf_pitch);

e_roll  = [roll_acc_deg;  roll_gyr_deg;  roll_cf_deg;  ekf_roll_deg ] - phi_true_deg;
e_pitch = [pitch_acc_deg; pitch_gyr_deg; pitch_cf_deg; ekf_pitch_deg] - theta_true_deg;

idx = t >= 2;

rmse = @(e) sqrt(mean(e.^2, 2));
maxe = @(e) max(abs(e), [], 2);

Method       = {'Accelerometer only'; 'Gyro only'; 'Complementary filter'; 'EKF'};
RMSE_Roll    = rmse(e_roll(:, idx));
RMSE_Pitch   = rmse(e_pitch(:, idx));
MaxErr_Roll  = maxe(e_roll(:, idx));
MaxErr_Pitch = maxe(e_pitch(:, idx));

fprintf('\nError metrics after t = 2 s (degrees):\n');
fprintf('%-22s %10s %10s %12s %12s\n', 'Method', 'RMSE_Roll', 'RMSE_Pitch', 'MaxErr_Roll', 'MaxErr_Pitch');
fprintf('%-22s %10s %10s %12s %12s\n', '----------------------', '---------', '----------', '-----------', '------------');
for i = 1:4
    fprintf('%-22s %10.4f %10.4f %12.4f %12.4f\n', ...
            Method{i}, RMSE_Roll(i), RMSE_Pitch(i), MaxErr_Roll(i), MaxErr_Pitch(i));
end
fprintf('\n');

fprintf('Roll  bias: true = %.3f, EKF final = %.3f deg/s\n', ...
        rad2deg(bias_p_true), ekf_bias_p_deg(end));
fprintf('Pitch bias: true = %.3f, EKF final = %.3f deg/s\n', ...
        rad2deg(bias_q_true), ekf_bias_q_deg(end));

%% =========================================================================
% STEP 8: COMPARISON PLOTS (PLOTS 7-10)
% =========================================================================
% --- Plot 7: Roll, all methods ---
figure('Name', '7. Roll Comparison', 'Position', [50 50 800 400]);
plot(t, roll_acc_deg, 'Color', [0.8 0.8 0.8]); hold on;
plot(t, roll_gyr_deg, 'm', 'LineWidth', 1.2);
plot(t, phi_true_deg, 'g', 'LineWidth', 2);
plot(t, ekf_roll_deg, 'b--', 'LineWidth', 2);
title('7. Roll Angle: Measurement-Only Estimates vs EKF');
xlabel('Time (s)'); ylabel('Roll (deg)');
legend('Accelerometer only', 'Gyro only', 'True', 'EKF', 'Location', 'best');
grid on;

% --- Plot 8: Pitch, all methods ---
figure('Name', '8. Pitch Comparison', 'Position', [100 100 800 400]);
plot(t, pitch_acc_deg, 'Color', [0.8 0.8 0.8]); hold on;
plot(t, pitch_gyr_deg, 'm', 'LineWidth', 1.2);
plot(t, theta_true_deg, 'g', 'LineWidth', 2);
plot(t, ekf_pitch_deg, 'r--', 'LineWidth', 2);
title('8. Pitch Angle: Measurement-Only Estimates vs EKF');
xlabel('Time (s)'); ylabel('Pitch (deg)');
legend('Accelerometer only', 'Gyro only', 'True', 'EKF', 'Location', 'best');
grid on;

% --- Plot 9: Roll ERROR vs time ---
figure('Name', '9. Roll Error', 'Position', [150 150 800 400]);
plot(t, e_roll(1,:), 'Color', [0.8 0.8 0.8]); hold on;
plot(t, e_roll(2,:), 'm', 'LineWidth', 1.2);
plot(t, e_roll(3,:), 'Color', [0.9 0.6 0.1], 'LineWidth', 1.2);
plot(t, e_roll(4,:), 'b', 'LineWidth', 2);
plot([t(1), t(end)], [0, 0], 'k--');
title('9. Roll Estimation Error'); xlabel('Time (s)'); ylabel('Error (deg)');
legend('Accelerometer only', 'Gyro only', 'Complementary', 'EKF', 'Location', 'best');
grid on;

% --- Plot 10: Pitch ERROR vs time ---
figure('Name', '10. Pitch Error', 'Position', [200 200 800 400]);
plot(t, e_pitch(1,:), 'Color', [0.8 0.8 0.8]); hold on;
plot(t, e_pitch(2,:), 'm', 'LineWidth', 1.2);
plot(t, e_pitch(3,:), 'Color', [0.9 0.6 0.1], 'LineWidth', 1.2);
plot(t, e_pitch(4,:), 'r', 'LineWidth', 2);
plot([t(1), t(end)], [0, 0], 'k--');
title('10. Pitch Estimation Error'); xlabel('Time (s)'); ylabel('Error (deg)');
legend('Accelerometer only', 'Gyro only', 'Complementary', 'EKF', 'Location', 'best');
grid on;

%% =========================================================================
% STEP 9: AUTO-SAVE ALL 10 PLOTS FOR OVERLEAF (Matches LaTeX Filenames)
% =========================================================================
% Note: If using Octave Online and subfolders don't show in your file list,
% change 'EKF_media' to '.' and upload the PNGs into EKF_media/ on Overleaf.
out_dir = 'EKF_media';
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

for k = 1:10
    fname = sprintf('%s/figure_%d.png', out_dir, k - 1);
    print(k, fname, '-dpng', '-r300');
end

fprintf('All 10 plots saved as figure_0.png through figure_9.png in "%s/".\n', out_dir);
