%% ========================================================================
%  LOCKED ANTI-PHASE + AUTO-COMPARE WITH PREVIOUS SIGN-MAGNITUDE RUN
%  - Save Directory : D:\work\RMXLAB2_Actuator\AI\DCmotor
%  - LAP Sweep      : 0 - 100% (starts at 50% stop, pauses at 50% stop, n=3)
%  - Comparison     : Loads latest Sign-Magnitude *_data.mat from base_dir
% ========================================================================
clear; clc; close all;

%% 1. ตั้งค่าพารามิเตอร์
base_dir  = 'D:\work\RMXLAB2_Actuator\AI\DCmotor';
exp_tag   = 'NoLoad_LockedAntiPhase_vs_SignMag';
mdl       = 'MotorXploer';
duty_blk  = 'MotorXploer/PWM Range';
freq_blk  = 'MotorXploer/Motor Frequency';
sig_names = {'ang_vel', 'curr_raw', 'curr_scaled'};
out_vars  = {'simout2', 'raw_data', 'simout'};

V_supply  = 12.0;
n_rep     = 3;
duty_seq  = [50, 60, 70, 80, 90, 100, 40, 30, 20, 10, 0]; % ครบ 0-100% เริ่มจากหยุดนิ่ง 50%
duty_stop = 50;                                         % จุดหยุดนิ่งของ Locked Anti-Phase

t_run     = 2.5;
t_stop    = 1.2;
settle    = 1.0;

if ~exist(base_dir, 'dir'), mkdir(base_dir); end
addpath(base_dir, fileparts(base_dir), fileparts(fileparts(base_dir)));

stamp    = datestr(now, 'yyyymmdd_HHMMSS');
run_name = sprintf('%s_%s', stamp, exp_tag);
out_dir  = fullfile(base_dir, run_name);
mkdir(out_dir);

load_system(mdl);
if ~strcmp(get_param(mdl, 'SimulationStatus'), 'running')
    error('กรุณากดปุ่ม Run สีเขียวใน %s.slx (ตั้ง PWM Range = 50 ไว้ก่อนเปิดไฟ 12V)', mdl);
end

cleanupObj = onCleanup(@() safeStopLAP(duty_blk, freq_blk, mdl));

%% 2. รันการทดสอบ Locked Anti-Phase (0 - 100%, n = 3 รอบ)
set_param(freq_blk, 'Value', '2000');
set_param(duty_blk, 'Value', num2str(duty_stop));
set_param(mdl, 'SimulationCommand', 'update');
drawnow;

nD    = numel(duty_seq);
t_on  = zeros(nD, n_rep);
t_off = zeros(nD, n_rep);

fprintf('=== เริ่มทดสอบ Locked Anti-Phase (0-100%%, n = %d Reps) ===\n', n_rep);
for iD = 1:nD
    d = duty_seq(iD);
    for r = 1:n_rep
        set_param(duty_blk, 'Value', num2str(d));
        set_param(mdl, 'SimulationCommand', 'update');
        drawnow;

        t_on(iD, r) = get_param(mdl, 'SimulationTime');
        fprintf('[%2d/%2d] Duty = %3d%% | Rep %d/%d\n', iD, nD, d, r, n_rep);
        pause(t_run);

        % พักมอเตอร์ที่ 50% (หยุดนิ่ง)
        set_param(duty_blk, 'Value', num2str(duty_stop));
        set_param(mdl, 'SimulationCommand', 'update');
        drawnow;

        t_off(iD, r) = get_param(mdl, 'SimulationTime');
        pause(t_stop);
    end
end

set_param(mdl, 'SimulationCommand', 'stop');
fprintf('กำลังอัปโหลดข้อมูลจาก Simulink...');
timeout = 60; tic;
while ~evalin('base', 'exist(''out'', ''var'')') || ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    pause(0.5); fprintf('.');
    if toc > timeout, error('\nหมดเวลารอข้อมูลจาก Simulink'); end
end
fprintf(' เสร็จสิ้น!\n');

%% 3. ประมวลผลข้อมูล Locked Anti-Phase
out_obj = evalin('base', 'out');
t_raw   = out_obj.(out_vars{1}).Time(:);
sigs    = cell(1, numel(out_vars));
min_len = numel(t_raw);
for k = 1:numel(out_vars)
    sigs{k} = squeeze(out_obj.(out_vars{k}).Data(:));
    min_len = min(min_len, numel(sigs{k}));
end
t = t_raw(1:min_len);

duty_cmd = ones(size(t)) * duty_stop;
for iD = 1:nD
    for r = 1:n_rep
        m = (t >= t_on(iD, r) & t < t_off(iD, r));
        duty_cmd(m) = duty_seq(iD);
    end
end

raw_lap = table(t, duty_cmd);
for k = 1:numel(sig_names)
    raw_lap.(sig_names{k}) = sigs{k}(1:min_len);
end

rows_lap = {};
for iD = 1:nD
    d = duty_seq(iD);
    V_eff = ((d - 50.0) / 50.0) * V_supply;
    vel_r = zeros(n_rep, 1);
    cur_r = zeros(n_rep, 1);
    rip_r = zeros(n_rep, 1);
    pin_r = zeros(n_rep, 1);
    for r = 1:n_rep
        idx = (raw_lap.t >= t_on(iD, r) + settle) & (raw_lap.t < t_off(iD, r));
        vel_r(r) = mean(raw_lap.ang_vel(idx));
        cur_r(r) = mean(raw_lap.curr_scaled(idx));
        rip_r(r) = max(raw_lap.curr_scaled(idx)) - min(raw_lap.curr_scaled(idx));
        pin_r(r) = abs(V_eff) * max(abs(cur_r(r)), 0);
    end
    rows_lap(iD, :) = {d, V_eff, mean(vel_r), std(vel_r), mean(cur_r), std(cur_r), mean(rip_r), mean(pin_r)};
end

summary_lap = cell2table(rows_lap, 'VariableNames', { ...
    'Duty_pct', 'V_eff_V', 'ang_vel_mean', 'ang_vel_std', ...
    'curr_mean', 'curr_std', 'curr_ripple_pp_A', 'Pin_W'});
summary_lap = sortrows(summary_lap, 'Duty_pct');

%% 4. โหลดข้อมูล Sign-Magnitude เก่าอัตโนมัติเพื่อนำมาเปรียบเทียบ
sm_file = findLatestSignMagMat(base_dir, run_name);
if isempty(sm_file)
    [fn, fp] = uigetfile(fullfile(base_dir, '*_data.mat'), 'เลือกไฟล์ *_data.mat ของการทดลอง Sign-Magnitude เก่า');
    if isequal(fn, 0)
        error('ไม่ได้เลือกไฟล์ Sign-Magnitude เก่า จึงไม่สามารถสร้างกราฟเปรียบเทียบ 2 โหมดได้');
    end
    sm_file = fullfile(fp, fn);
end

fprintf('โหลดข้อมูล Sign-Magnitude เก่าจาก:\n  %s\n', sm_file);
sm_data = load(sm_file);

% สกัดตาราง Sign-Magnitude ที่ 2000 Hz (รองรับทั้งไฟล์ MasterSuite และไฟล์รอบก่อนหน้า)
if isfield(sm_data, 'summary') && ismember('PWM_Freq_Hz', sm_data.summary.Properties.VariableNames)
    s_sm = sm_data.summary(sm_data.summary.PWM_Freq_Hz == 2000, :);
    s_sm = sortrows(s_sm, 'Duty_pct');
    sm_duty = s_sm.Duty_pct;
    sm_vel  = s_sm.ang_vel_mean;
    sm_velS = s_sm.ang_vel_std;
    sm_cur  = s_sm.curr_mean;
    sm_curS = s_sm.curr_std;
    if ismember('curr_ripple_pp_A', s_sm.Properties.VariableNames)
        sm_rip = s_sm.curr_ripple_pp_A;
    else
        sm_rip = nan(size(sm_duty));
    end
elseif isfield(sm_data, 'summary') && ismember('curr_scaled_mean', sm_data.summary.Properties.VariableNames)
    s_sm = sortrows(sm_data.summary, 'Duty_pct');
    sm_duty = s_sm.Duty_pct;
    sm_vel  = s_sm.ang_vel_mean;
    sm_velS = s_sm.ang_vel_std;
    sm_cur  = s_sm.curr_scaled_mean;
    sm_curS = s_sm.curr_scaled_std;
    sm_rip  = nan(size(sm_duty));
else
    error('โครงสร้างตัวแปรในไฟล์ Sign-Magnitude ไม่ตรงกับที่คาดไว้');
end

% สร้างตารางเปรียบเทียบแบบจับคู่ Duty Cycle (0% ถึง 100%)
common_duty = intersect(summary_lap.Duty_pct, sm_duty);
comp_rows = {};
for k = 1:numel(common_duty)
    d_val = common_duty(k);
    r_sm  = find(sm_duty == d_val, 1);
    r_lap = find(summary_lap.Duty_pct == d_val, 1);
    comp_rows(k, :) = { ...
        d_val, ...
        sm_vel(r_sm),  summary_lap.ang_vel_mean(r_lap), summary_lap.ang_vel_mean(r_lap) - sm_vel(r_sm), ...
        sm_cur(r_sm),  summary_lap.curr_mean(r_lap),    summary_lap.curr_mean(r_lap) - sm_cur(r_sm), ...
        sm_rip(r_sm),  summary_lap.curr_ripple_pp_A(r_lap) ...
    };
end
summary_comp = cell2table(comp_rows, 'VariableNames', { ...
    'Duty_pct', ...
    'SM_Speed_rad_s', 'LAP_Speed_rad_s', 'Diff_Speed_LAP_minus_SM', ...
    'SM_Curr_A', 'LAP_Curr_A', 'Diff_Curr_LAP_minus_SM', ...
    'SM_Ripple_A', 'LAP_Ripple_A'});

disp('=== ตารางเปรียบเทียบ Sign-Magnitude vs. Locked Anti-Phase ===');
disp(summary_comp);

%% 5. บันทึกไฟล์ข้อมูล (.mat, .csv, .xlsx)
save(fullfile(out_dir, [run_name '_data.mat']), ...
    'raw_lap', 'summary_lap', 'summary_comp', 'sm_file', 't_on', 't_off', 'duty_seq');
writetable(raw_lap,      fullfile(out_dir, [run_name '_raw_LAP.csv']));
xlsx_out = fullfile(out_dir, [run_name '_comparison.xlsx']);
writetable(summary_comp, xlsx_out, 'Sheet', 'Mode_Comparison');
writetable(summary_lap,  xlsx_out, 'Sheet', 'LAP_Summary');

%% 6. สร้างกราฟเปรียบเทียบ 2 โหมด (300 DPI + .fig)
set(0, 'DefaultAxesFontName', 'Arial', 'DefaultAxesFontSize', 11, 'DefaultTextFontName', 'Arial');
c_sm  = [0.00, 0.45, 0.74]; % น้ำเงิน = Sign-Magnitude
c_lap = [0.85, 0.33, 0.10]; % ส้มแดง = Locked Anti-Phase

fig = figure('Name', 'Sign-Magnitude vs Locked Anti-Phase', 'Color', 'w', 'Position', [80, 60, 1240, 760]);
tlo = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo, 'Comparison: Sign-Magnitude vs. Locked Anti-Phase (0-100% Duty, 2000 Hz)', ...
    'FontSize', 14, 'FontWeight', 'bold');

% A. ความเร็วเชิงมุมเทียบ Duty Cycle
ax1 = nexttile; hold on; grid on; box on;
errorbar(sm_duty, sm_vel, sm_velS, 'o-', 'Color', c_sm, 'MarkerFaceColor', c_sm, ...
    'LineWidth', 1.6, 'CapSize', 5, 'DisplayName', 'Sign-Magnitude');
errorbar(summary_lap.Duty_pct, summary_lap.ang_vel_mean, summary_lap.ang_vel_std, 's-', ...
    'Color', c_lap, 'MarkerFaceColor', c_lap, 'LineWidth', 1.6, 'CapSize', 5, 'DisplayName', 'Locked Anti-Phase');
xline(50, '--k', '50% (LAP Stop)', 'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
yline(0, ':k', 'HandleVisibility', 'off');
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold'); ylabel('Angular Velocity (rad/s)', 'FontWeight', 'bold');
title('A. Speed vs. Duty Cycle (0-100%)', 'FontWeight', 'bold');
xlim([-5 105]); xticks(0:10:100); legend('Location', 'northwest'); set(ax1, 'GridAlpha', 0.25);

% B. กระแสเฉลี่ยเทียบ Duty Cycle
ax2 = nexttile; hold on; grid on; box on;
errorbar(sm_duty, sm_cur, sm_curS, 'o-', 'Color', c_sm, 'MarkerFaceColor', c_sm, ...
    'LineWidth', 1.6, 'CapSize', 5, 'DisplayName', 'Sign-Magnitude');
errorbar(summary_lap.Duty_pct, summary_lap.curr_mean, summary_lap.curr_std, 's-', ...
    'Color', c_lap, 'MarkerFaceColor', c_lap, 'LineWidth', 1.6, 'CapSize', 5, 'DisplayName', 'Locked Anti-Phase');
xline(50, '--k', 'HandleVisibility', 'off'); yline(0, ':k', 'HandleVisibility', 'off');
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold'); ylabel('Mean Current (A)', 'FontWeight', 'bold');
title('B. Mean Current vs. Duty Cycle (0-100%)', 'FontWeight', 'bold');
xlim([-5 105]); xticks(0:10:100); legend('Location', 'northwest'); set(ax2, 'GridAlpha', 0.25);

% C. กระแสกระเพื่อม (Current Ripple) ของ Locked Anti-Phase เทียบ Duty Cycle
ax3 = nexttile; hold on; grid on; box on;
plot(summary_lap.Duty_pct, summary_lap.curr_ripple_pp_A, 's-', 'Color', c_lap, ...
    'MarkerFaceColor', c_lap, 'LineWidth', 1.7, 'DisplayName', 'Locked Anti-Phase Ripple');
if any(~isnan(sm_rip))
    plot(sm_duty, sm_rip, 'o-', 'Color', c_sm, 'MarkerFaceColor', c_sm, ...
        'LineWidth', 1.7, 'DisplayName', 'Sign-Magnitude Ripple');
end
xline(50, '--k', '50% (LAP Stop)', 'HandleVisibility', 'off');
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold'); ylabel('Current Ripple \DeltaI_{pp} (A)', 'FontWeight', 'bold');
title('C. Current Ripple \DeltaI_{pp} vs. Duty Cycle', 'FontWeight', 'bold');
xlim([-5 105]); xticks(0:10:100); legend('Location', 'best'); set(ax3, 'GridAlpha', 0.25);

% D. เทียบสภาวะหยุดนิ่ง (0% Duty ใน SM vs. 50% Duty ใน LAP)
ax4 = nexttile; hold on; grid on; box on;
i_sm0   = find(sm_duty == 0, 1);
i_lap50 = find(summary_lap.Duty_pct == 50, 1);
idle_vals = [abs(sm_cur(i_sm0)), abs(summary_lap.curr_mean(i_lap50)); ...
             0, summary_lap.curr_ripple_pp_A(i_lap50)];
b = bar(categorical({'SM @ 0% (Idle)', 'LAP @ 50% (Idle)'}), idle_vals', 'grouped');
b(1).FaceColor = c_sm;
b(2).FaceColor = c_lap;
ylabel('Current Magnitude (A)', 'FontWeight', 'bold');
title('D. Idle State Comparison: Mean Current vs. Ripple', 'FontWeight', 'bold');
legend({'Mean Current |I| (A)', 'Peak-to-Peak Ripple \DeltaI_{pp} (A)'}, 'Location', 'northwest');
set(ax4, 'GridAlpha', 0.25);

exportgraphics(fig, fullfile(out_dir, [run_name '_01_SM_vs_LAP_Comparison.png']), 'Resolution', 300);
savefig(fig,        fullfile(out_dir, [run_name '_01_SM_vs_LAP_Comparison.fig']));

fprintf('\n=== เสร็จสมบูรณ์! บันทึกกราฟเปรียบเทียบและตารางสรุปไว้ที่ ===\n%s\n', out_dir);

%% ========================================================================
%  HELPER FUNCTIONS
% =========================================================================
function safeStopLAP(duty_blk, freq_blk, mdl)
    try
        set_param(duty_blk, 'Value', '50');
        set_param(freq_blk, 'Value', '2000');
        set_param(mdl, 'SimulationCommand', 'update');
        drawnow;
    catch
    end
end

function mat_path = findLatestSignMagMat(base_dir, current_run_name)
    mat_path = '';
    files = dir(fullfile(base_dir, '**', '*_data.mat'));
    if isempty(files), return; end

    % กรองเอาเฉพาะไฟล์ที่อยู่ในโฟลเดอร์การรันอื่น และไม่ใช่ LockedAntiPhase
    valid = false(numel(files), 1);
    for k = 1:numel(files)
        full_p = fullfile(files(k).folder, files(k).name);
        is_self = contains(full_p, current_run_name);
        is_lap  = contains(lower(full_p), 'lockedantiphase') || contains(lower(full_p), '_lap');
        valid(k) = (~is_self) && (~is_lap);
    end
    files = files(valid);
    if isempty(files), return; end

    [~, idx_latest] = max([files.datenum]);
    mat_path = fullfile(files(idx_latest).folder, files(idx_latest).name);
end