close all; clear; clc;

% --- CONFIGURATION ---
fname = 'linear_voltage_test.mat'; % <-- enter the name of the logger .mat file here
Ts = 0.01;                         % sample time [s]
min_samples = 5;                   % minimum number of consecutive moving samples (5 * 10 ms = 50 ms)

% --- DATA LOADING ---
S = load(fname);
w = double(S.data.signals{1}); % 2xN: angular velocities [rad/s]
u = double(S.data.signals{2}); % 2xN: applied voltages [V]
N = size(w, 2);
t = (0:N-1) * Ts;

% --- DEADZONE ANALYSIS (FORWARD vs REVERSE) ---
fprintf('=== DEADZONE ANALYSIS (BREAKAWAY VOLTAGE) ===\n');
fprintf('Motor  | Direction | Breakaway Voltage [V] | Time [s] | First Detected Speed [rad/s]\n');
fprintf('------------------------------------------------------------------------------------\n');

results = struct();

for m = 1:2
    % Find the peak of the first ramp (where u returns to 0 after the first 15 s)
    [~, idx_peak] = max(u(m, 1:round(N/2) + 100));
    
    % Ramp 1: Forward (from start up to the peak of the first ramp)
    idx_fwd = find(u(m, 1:idx_peak) > 0.01);
    
    % Ramp 2: Reverse (after the peak of the first ramp)
    idx_rev_rel = find(u(m, idx_peak+1:end) > 0.01);
    idx_rev = idx_peak + idx_rev_rel;

    % --- 1. FORWARD (w > 0.05 rad/s) ---
    moving_fwd = w(m, idx_fwd) > 0.05;
    rel_fwd = strfind(moving_fwd, true(1, min_samples));
    if ~isempty(rel_fwd)
        k_fwd = idx_fwd(rel_fwd(1));
        V_start_fwd = u(m, k_fwd);
        t_start_fwd = t(k_fwd);
        w_start_fwd = w(m, k_fwd);
    else
        V_start_fwd = NaN; t_start_fwd = NaN; w_start_fwd = NaN;
    end

    % --- 2. REVERSE (w < -0.05 rad/s) ---
    moving_rev = w(m, idx_rev) < -0.05;
    rel_rev = strfind(moving_rev, true(1, min_samples));
    if ~isempty(rel_rev)
        k_rev = idx_rev(rel_rev(1));
        V_start_rev = -abs(u(m, k_rev)); % negative to indicate reverse direction
        t_start_rev = t(k_rev);
        w_start_rev = w(m, k_rev);
    else
        V_start_rev = NaN; t_start_rev = NaN; w_start_rev = NaN;
    end

    results(m).V_fwd = V_start_fwd;
    results(m).t_fwd = t_start_fwd;
    results(m).V_rev = V_start_rev;
    results(m).t_rev = t_start_rev;

    fprintf('  M%d   | Forward   |       %+6.3f V       |  %6.2f s |          %+6.3f rad/s\n', ...
        m, V_start_fwd, t_start_fwd, w_start_fwd);
    fprintf('  M%d   | Reverse   |       %+6.3f V       |  %6.2f s |          %+6.3f rad/s\n', ...
        m, V_start_rev, t_start_rev, w_start_rev);
end

% Colors matching the example script
c1 = [0.000 0.447 0.741]; % blue (Motor 1)
c2 = [0.850 0.325 0.098]; % red/orange (Motor 2)

% --- FIGURE 1: DEADZONE IDENTIFICATION ---
figure('Name', 'Deadzone Identification', 'NumberTitle', 'off', 'Color', 'w');

for m = 1:2
    % Top subplot: Angular velocity over time
    subplot(2, 2, m); hold on; grid on; box on;
    plot(t, w(m, :), 'Color', c1, 'LineWidth', 1.2);
    if ~isnan(results(m).t_fwd)
        xline(results(m).t_fwd, '--', 'Color', [0.17 0.63 0.17], 'LineWidth', 1.4, ...
            'Label', sprintf('Fwd: %.2f V', results(m).V_fwd));
    end
    if ~isnan(results(m).t_rev)
        xline(results(m).t_rev, '--', 'Color', [0.84 0.15 0.16], 'LineWidth', 1.4, ...
            'Label', sprintf('Rev: %.2f V', results(m).V_rev));
    end
    xlim([t(1), t(end)]);
    ylabel(sprintf('\\omega_%d [rad/s]', m));
    title(sprintf('Motor %d - Velocity', m));

    % Bottom subplot: Static characteristic curve (Velocity vs Signed Voltage)
    subplot(2, 2, m + 2); hold on; grid on; box on;
    u_signed = u(m, :);
    [~, idx_peak] = max(u(m, 1:round(N/2) + 100));
    u_signed(idx_peak+1:end) = -u_signed(idx_peak+1:end);
    
    plot(u_signed, w(m, :), '.', 'Color', [0.45 0.45 0.45], 'MarkerSize', 6);
    if ~isnan(results(m).V_fwd)
        xline(results(m).V_fwd, '--', 'Color', [0.17 0.63 0.17], 'LineWidth', 1.4);
    end
    if ~isnan(results(m).V_rev)
        xline(results(m).V_rev, '--', 'Color', [0.84 0.15 0.16], 'LineWidth', 1.4);
    end
    xlabel(sprintf('Voltage u_%d [V]', m));
    ylabel(sprintf('\\omega_%d [rad/s]', m));
    title(sprintf('Motor %d - Characteristic \\omega(u)', m));
end

% --- FIGURE 2: RAW COLLECTED DATA ---
figure('Name', 'Raw Collected Data', 'NumberTitle', 'off', 'Color', 'w');

% Top subplot: Measured encoder velocities (w1 in blue, w2 in red/orange)
ax1 = subplot(2, 1, 1);
hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
plot(t, w(1, :), '-', 'Color', c1, 'LineWidth', 1.2);
plot(t, w(2, :), '-', 'Color', c2, 'LineWidth', 1.2);
ylabel('Speed (rad/s)');
title('Measured Wheel Velocities');
xlim([t(1), t(end)]);
legend({'Motor 1 (\omega_1)', 'Motor 2 (\omega_2)'}, 'Location', 'best');

% Bottom subplot: Applied motor voltages (u1 in blue, u2 in red/orange)
ax2 = subplot(2, 1, 2);
hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
plot(t, u(1, :), '-', 'Color', c1, 'LineWidth', 1.2);
plot(t, u(2, :), '--', 'Color', c2, 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('Voltage (V)');
title('Applied Motor Voltages');
xlim([t(1), t(end)]);
legend({'Motor 1 (u_1)', 'Motor 2 (u_2)'}, 'Location', 'best');