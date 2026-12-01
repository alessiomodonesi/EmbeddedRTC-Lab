close all; clear; clc;

% --- CONFIGURAZIONE ---
fname = 'motor_deadzone.mat'; % <-- inserisci qui il nome del file .mat del logger
Ts = 0.01;                    % sample time [s]
min_samples = 5;              % numero minimo di campioni consecutivi in movimento (5 * 10ms = 50ms)

% --- CARICAMENTO DATI (stessa struttura di lab2_extra_analysis.m) ---
S = load(fname);
w = double(S.data.signals{1}); % 2xN: velocita' angolari [rad/s]
u = double(S.data.signals{2}); % 2xN: tensioni applicate [V]
N = size(w, 2);
t = (0:N-1) * Ts;

% --- ANALISI DEADZONE (FORWARD vs REVERSE) ---
fprintf('=== ANALISI DEADZONE (TENSIONE DI SPUNTO) ===\n');
fprintf('Motore | Direzione | Tensione di stacco [V] | Istante [s] | Prima velocita'' rilevata [rad/s]\n');
fprintf('----------------------------------------------------------------------------------------------\n');

results = struct();

for m = 1:2
    % Separiamo la fase forward (u > 0) da quella reverse (u < 0)
    idx_fwd = find(u(m, :) > 0.01);
    idx_rev = find(u(m, :) < -0.01);

    % --- 1. FORWARD (tensione positiva -> velocita' > 0) ---
    % Richiede almeno 'min_samples' campioni consecutivi con w > 0.05 rad/s
    % (1 tick encoder = 2*pi / (3840 * 0.01) = 0.1636 rad/s)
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

    % --- 2. REVERSE (tensione negativa -> velocita' < 0) ---
    % Usiamo abs(w) > 0.05 cosi' funziona indipendentemente dal segno di w in reverse
    moving_rev = abs(w(m, idx_rev)) > 0.05;
    rel_rev = strfind(moving_rev, true(1, min_samples));
    if ~isempty(rel_rev)
        k_rev = idx_rev(rel_rev(1));
        V_start_rev = u(m, k_rev);
        t_start_rev = t(k_rev);
        w_start_rev = w(m, k_rev);
    else
        V_start_rev = NaN; t_start_rev = NaN; w_start_rev = NaN;
    end

    results(m).V_fwd = V_start_fwd;
    results(m).t_fwd = t_start_fwd;
    results(m).V_rev = V_start_rev;
    results(m).t_rev = t_start_rev;

    fprintf('  M%d   | Forward   |       %+6.3f V        |   %6.2f s  |          %+6.3f rad/s\n', ...
        m, V_start_fwd, t_start_fwd, w_start_fwd);
    fprintf('  M%d   | Reverse   |       %+6.3f V        |   %6.2f s  |          %+6.3f rad/s\n', ...
        m, V_start_rev, t_start_rev, w_start_rev);
end

% --- PLOT DI VERIFICA ---
c1 = [0.12 0.37 0.75]; % blu
c2 = [0.84 0.15 0.16]; % rosso

fig = figure('Color', 'w', 'Position', [100 100 850 520]);
theme(fig, 'light');
sgtitle('Identificazione Deadzone (Tensione minima di movimento)');

for m = 1:2
    % Subplot superiore: Velocita' angolare nel tempo
    subplot(2, 2, m); hold on; grid on; box on;
    plot(t, w(m, :), 'Color', c1, 'LineWidth', 1.3);
    if ~isnan(results(m).t_fwd)
        xline(results(m).t_fwd, '--', 'Color', [0.17 0.63 0.17], 'LineWidth', 1.4, ...
            'Label', sprintf('Fwd: %.2f V', results(m).V_fwd));
    end
    if ~isnan(results(m).t_rev)
        xline(results(m).t_rev, '--', 'Color', c2, 'LineWidth', 1.4, ...
            'Label', sprintf('Rev: %.2f V', results(m).V_rev));
    end
    ylabel(sprintf('\\omega_%d [rad/s]', m));
    title(sprintf('Motore %d - Velocita''', m));

    % Subplot inferiore: Curva caratteristica statica (Velocita' vs Tensione)
    subplot(2, 2, m + 2); hold on; grid on; box on;
    plot(u(m, :), w(m, :), '.', 'Color', [0.5 0.5 0.5], 'MarkerSize', 6);
    if ~isnan(results(m).V_fwd)
        xline(results(m).V_fwd, '--', 'Color', [0.17 0.63 0.17], 'LineWidth', 1.4);
    end
    if ~isnan(results(m).V_rev)
        xline(results(m).V_rev, '--', 'Color', c2, 'LineWidth', 1.4);
    end
    xlabel(sprintf('Tensione u_%d [V]', m));
    ylabel(sprintf('\\omega_%d [rad/s]', m));
    title(sprintf('Motore %d - Caratteristica \\omega(u)', m));
end