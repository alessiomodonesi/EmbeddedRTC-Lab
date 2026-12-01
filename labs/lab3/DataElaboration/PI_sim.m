close all; clear; clc;

% --- SYSTEM PARAMETERS ---
% values estimated on motor 1 at Va = 3.84 V (63.2 % method), then used to
% design the controller in open loop with Ziegler-Nichols.
Kp = 1.6196;           % proportional gain of the PI controller
Ki = 8.9979;           % integral gain of the PI controller [V/(rad/s)/s]
K_awd = sqrt(Kp / Ki); % anti-windup gain (back-calculation rule of thumb)
tau = 0.06;            % pure time delay of the motor model [s]
mu = 2.4080;           % motor static gain [rad/s per V]
T = 0.26;              % motor time constant [s]
Ts = 0.01;             % sample time (10 ms based on STM32 config)

% --- SIMULATION SETUP ---
total_time = 5;      % simulate for 5 seconds
N = total_time / Ts; % number of samples
t = (0:N-1) * Ts;    % time vector [s]

w_target = 10; % desired target velocity (10 rad/s)
V_max = 6.0;   % maximum voltage allowed by the driver (50 % of V_PSU)
n_delay = round(tau/Ts); % delay expressed in samples (tau / Ts)

% =========================================================================
% SIMULATION 1: PI WITH BACK-CALCULATION ANTI-WINDUP (matching main.c)
% =========================================================================
w_measured_awd      = zeros(1, N);
applied_voltage_awd = zeros(1, N);
P_log_awd           = zeros(1, N); % matches data.p1 in main.c
I_log_awd           = zeros(1, N); % matches data.i1 in main.c
I_awd               = 0;
Va_hist_awd         = zeros(1, N + n_delay);

for k = 1:N-1
    w_current = w_measured_awd(k);
    error = w_target - w_current;

    P = Kp * error;
    I_pred = I_awd + Ki * error * Ts;

    P_log_awd(k) = P; % data.p1 = P

    Va = P + I_pred;

    if Va > V_max
        e_s = Va - V_max;
        I_awd = I_awd + Ki * (error - K_awd * e_s) * Ts;
    elseif Va < -V_max
        e_s = Va + V_max;
        I_awd = I_awd + Ki * (error - K_awd * e_s) * Ts;
    else
        I_awd = I_pred;
    end

    I_log_awd(k) = I_awd; % data.i1 = I1

    Va = P + I_awd;

    % physical saturation of the actuator
    if Va > V_max
        Va = V_max;
    elseif Va < -V_max
        Va = -V_max;
    end

    applied_voltage_awd(k) = Va;
    Va_hist_awd(k + n_delay) = Va;

    w_measured_awd(k+1) = w_measured_awd(k) + (Ts / T) * (-w_measured_awd(k) + mu * Va_hist_awd(k));
end

% =========================================================================
% SIMULATION 2: PI WITH ONLY VOLTAGE CLAMP AT +-6V (NO ANTI-WINDUP)
% =========================================================================
w_measured_clamp      = zeros(1, N);
applied_voltage_clamp = zeros(1, N);
P_log_clamp           = zeros(1, N); % matches data.p1 in main.c
I_log_clamp           = zeros(1, N); % matches data.i1 in main.c
I_clamp               = 0;
Va_hist_clamp         = zeros(1, N + n_delay);

for k = 1:N-1
    w_current = w_measured_clamp(k);
    error = w_target - w_current;

    % standard PI without anti-windup (integrator keeps accumulating)
    P = Kp * error;
    I_clamp = I_clamp + Ki * error * Ts;

    P_log_clamp(k) = P;       % data.p1 = P
    I_log_clamp(k) = I_clamp; % data.i1 = I1

    Va = P + I_clamp;

    % only physical saturation at +-V_max
    if Va > V_max
        Va = V_max;
    elseif Va < -V_max
        Va = -V_max;
    end

    applied_voltage_clamp(k) = Va;
    Va_hist_clamp(k + n_delay) = Va;

    w_measured_clamp(k+1) = w_measured_clamp(k) + (Ts / T) * (-w_measured_clamp(k) + mu * Va_hist_clamp(k));
end

% --- PLOT 1: Closed-loop PI simulation (with Anti-Windup) ---
figure('Color', 'w', 'Name', 'Closed-loop PI simulation (Anti-Windup)');
sgtitle('Closed-loop PI simulation (With Anti-Windup)');

subplot(3,1,1);
plot(t, w_measured_awd, 'b', 'LineWidth', 1.5); hold on;
yline(w_target, 'r--', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Velocity (rad/s)');
title('Closed-Loop Motor Response');
legend('Measured Velocity (Anti-Windup)', 'Target Velocity', 'Location', 'southeast');
grid on;

subplot(3,1,2);
plot(t, applied_voltage_awd, 'g', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Voltage (V)');
title('Control Action (Applied Voltage u)');
grid on;

subplot(3,1,3);
plot(t, P_log_awd, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.5); hold on;
plot(t, I_log_awd, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Voltage (V)');
title('PI Internal Terms (Logged P and I)');
legend('P term (Kp * error)', 'I term (Integral)', 'Location', 'best');
grid on;

% --- PLOT 2: Closed-loop PI simulation (Only Voltage Clamp at 6V, No Anti-Windup) ---
figure('Color', 'w', 'Name', 'Closed-loop PI simulation (Only 6V Clamp)');
sgtitle('Closed-loop PI simulation (Only Voltage Clamp at 6 V - No Anti-Windup)');

subplot(3,1,1);
plot(t, w_measured_clamp, 'm', 'LineWidth', 1.5); hold on;
yline(w_target, 'r--', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Velocity (rad/s)');
title('Closed-Loop Motor Response (With Windup Overshoot)');
legend('Measured Velocity (Only Clamp)', 'Target Velocity', 'Location', 'southeast');
grid on;

subplot(3,1,2);
plot(t, applied_voltage_clamp, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Voltage (V)');
title('Control Action (Saturated at 6 V)');
grid on;

subplot(3,1,3);
plot(t, P_log_clamp, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.5); hold on;
plot(t, I_log_clamp, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Voltage (V)');
title('PI Internal Terms (Logged P and I)');
legend('P term (Kp * error)', 'I term (Integral)', 'Location', 'best');
grid on;