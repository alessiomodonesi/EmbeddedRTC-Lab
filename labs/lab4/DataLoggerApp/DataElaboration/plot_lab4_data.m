close all; clear; clc;

%% 1. Configuration
Ts = 0.01;                                 % nominal control period [s]
folder = fileparts(mfilename('fullpath')); % folder of this script
files = dir(fullfile(folder, '*.mat'));
assert(~isempty(files), 'No .mat file in %s', folder);

for i = 1:numel(files)
  name = files(i).name;
  S = load(fullfile(folder, name));
  assert(isfield(S, 'data'), '%s: no "data" struct', name);
  d = S.data;

  assert(d.size > 0, '%s: no samples', name);
  assert(numel(d.time) == d.size, '%s: time vector does not match size', name);
  t = d.time - d.time(1);

  % both firmwares log 4 signals, in this order:
  %   1) w1, w2   2) u1, u2   3) w1_target, w2_target   4) controller dependent
  assert(numel(d.signals) == 4, '%s: 4 signals expected', name);
  w1  = d.signals{1}(1, :); w2  = d.signals{1}(2, :);
  u1  = d.signals{2}(1, :); u2  = d.signals{2}(2, :);
  w1t = d.signals{3}(1, :); w2t = d.signals{3}(2, :);

  % the 4th signal tells the two firmwares apart:
  %   dumb controller: [lx_most; rx_most] (2 rows, uint8)
  %   yaw controller : yaw_error = e_SL / H (1 row, float)
  is_yaw = size(d.signals{4}, 1) == 1;

  %% 2. Plot
  figure('Name', name, 'NumberTitle', 'off');

  ax(1) = subplot(4, 1, 1);
  plot(t, w1, t, w2);
  grid on; ylabel('\omega [rad/s]');
  legend('\omega_1 (right)', '\omega_2 (left)', 'Location', 'best');

  ax(2) = subplot(4, 1, 2);
  plot(t, u1, t, u2);
  grid on; ylabel('u [V]');
  legend('u_1', 'u_2', 'Location', 'best');

  ax(3) = subplot(4, 1, 3);
  plot(t, w1t, t, w2t);
  grid on; ylabel('\omega^* [rad/s]');
  legend('\omega_1^*', '\omega_2^*', 'Location', 'best');

  ax(4) = subplot(4, 1, 4);
  if is_yaw
    plot(t, d.signals{4}(1, :));
    grid on; ylabel('yaw error [rad]');
    legend('e_{SL} / H', 'Location', 'best');
  else
    stairs(t, d.signals{4}');
    ylim([-0.2 1.2]); grid on; ylabel('outer sensors');
    legend('lx\_most (bit 0)', 'rx\_most (bit 7)', 'Location', 'best');
  end
  xlabel('t [s]');
  title(name, 'Interpreter', 'none');
  linkaxes(ax, 'x');

  %% 3. One-line summary of the run
  active = abs(w1) > 0.5 | abs(w2) > 0.5;
  fprintf('%-32s %4d samples (%.2f s), active %5.2f s\n', ...
          name, d.size, t(end), sum(active) * Ts);
end
