%% ========================================================================
%  ALL-IN-ONE MASTER SUITE: Complete No-Load DC Motor Characterization
%  - Save Directory : D:\work\RMXLAB2_Actuator\AI\DCmotor
%  - Simulink Mode  : Normal Mode (Green Run Button, Stop Time = inf)
%  - Coverage       :
%      1. Multi-PWM Frequency Sweep (100, 500, 2000, 15000 Hz) x (0-100%)
%      2. Repeatability: n = 3 independent repetitions per condition
%      3. Bidirectional Deadband & Zero-Crossing Sweep (-30% to +30%, n = 3)
%      4. FFT Noise Spectrum Comparison + 1st-Order LPF + Bode Plot
%      5. Clean 300-DPI Report Figures + Multi-Sheet Excel Summary
% ========================================================================
clear; clc; close all;

%% 1. ตั้งค่าโฟลเดอร์เก็บงานและพารามิเตอร์การทดลอง
base_dir  = 'D:\work\RMXLAB2_Actuator\AI\DCmotor';
exp_tag   = 'NoLoad_MasterSuite';
mdl       = 'MotorXploer';
duty_blk  = 'MotorXploer/PWM Range';
freq_blk  = 'MotorXploer/Motor Frequency';
sig_names = {'ang_vel', 'curr_raw', 'curr_scaled'};
out_vars  = {'simout2', 'raw_data', 'simout'};

% พารามิเตอร์การทดลอง (ปรับแก้ได้ตามต้องการ)
V_supply     = 12.0;                        % แรงดันไฟเลี้ยงมอเตอร์ (V)
n_rep        = 3;                           % จำนวนรอบทำซ้ำ (Repeatability n = 3)
freq_list    = [100, 500, 2000, 15000];     % ความถี่ PWM ที่เปรียบเทียบ (Hz)
duty_list    = 0:10:100;                    % Duty Cycle หลัก (%)
db_list      = -30:5:30;                    % ช่วงทดสอบ Deadband ข้ามจุดศูนย์ (%)
fc_lpf       = 15.0;                        % Cutoff Frequency ของ Low-Pass Filter (Hz)

% เวลาต่อขั้น (ออกแบบให้รันครบทุกเงื่อนไขภายใน ~9.5 นาที)
t_run        = 2.5;                         % เวลาค้างแต่ละขั้นในลูปหลัก (วินาที)
t_stop       = 1.0;                         % เวลาหยุดพักมอเตอร์ระหว่างขั้น (วินาที)
settle       = 1.0;                         % ตัดช่วงออกตัวออกก่อนเฉลี่ย (วินาที)

t_db_run     = 2.0;                         % เวลาค้างแต่ละขั้นช่วง Deadband (วินาที)
t_db_stop    = 0.8;                         % เวลาพักช่วง Deadband (วินาที)
db_settle    = 0.8;                         % ตัดช่วงออกตัวช่วง Deadband (วินาที)

% สร้างโฟลเดอร์ย่อยแยกตามวันเวลาใน D:\work\RMXLAB2_Actuator\AI\DCmotor
if ~exist(base_dir, 'dir'), mkdir(base_dir); end
addpath(base_dir, fileparts(base_dir), fileparts(fileparts(base_dir)));

stamp    = datestr(now, 'yyyymmdd_HHMMSS');
run_name = sprintf('%s_%s', stamp, exp_tag);
out_dir  = fullfile(base_dir, run_name);
mkdir(out_dir);

load_system(mdl);
if ~strcmp(get_param(mdl, 'SimulationStatus'), 'running')
    error('Simulink ยังไม่ได้ทำงาน! กรุณากดปุ่ม Run สีเขียวในหน้าต่าง %s.slx (Stop Time = inf) ก่อนรันสคริปต์นี้', mdl);
end

% ระบบความปลอดภัย: หากเกิด Error หรือกด Ctrl+C ให้รีเซ็ต PWM เป็น 0 และความถี่เป็น 2000 Hz ทันที
cleanupObj = onCleanup(@() safeResetBlocks(duty_blk, freq_blk, mdl));

%% 2. เริ่มรันการทดสอบอัตโนมัติ (Multi-Freq x Duty x 3 Reps + Deadband x 3 Reps)
nF  = numel(freq_list);
nD  = numel(duty_list);
nDB = numel(db_list);

total_steps = (nF * nD * n_rep) + (nDB * n_rep);
est_sec     = (nF * nD * n_rep * (t_run + t_stop)) + (nDB * n_rep * (t_db_run + t_db_stop)) + 4;
fprintf('====================================================================\n');
fprintf('เริ่มการทดลอง No-Load ครบทุก Criteria: %s\n', run_name);
fprintf('จำนวนขั้นทั้งหมด: %d ขั้น | เวลาโดยประมาณ: %.1f นาที (%.0f วินาที)\n', total_steps, est_sec/60, est_sec);
fprintf('โฟลเดอร์บันทึกผล: %s\n', out_dir);
fprintf('====================================================================\n\n');

t_on  = zeros(nF, nD, n_rep);
t_off = zeros(nF, nD, n_rep);
step_cnt = 0;
t_start_tic = tic;

% --- ส่วนที่ 2A: กวาดความถี่ PWM x Duty Cycle x ทำซ้ำ 3 รอบ ---
for iF = 1:nF
    set_param(freq_blk, 'Value', num2str(freq_list(iF)));
    set_param(mdl, 'SimulationCommand', 'update');
    drawnow;
    fprintf('--- [ชุดที่ %d/%d: ความถี่ PWM = %d Hz] ---\n', iF, nF, freq_list(iF));

    for iD = 1:nD
        d = duty_list(iD);
        for r = 1:n_rep
            step_cnt = step_cnt + 1;
            rem_sec  = max(0, est_sec - toc(t_start_tic));

            set_param(duty_blk, 'Value', num2str(d));
            set_param(mdl, 'SimulationCommand', 'update');
            drawnow;

            t_on(iF, iD, r) = get_param(mdl, 'SimulationTime');
            fprintf('[%3d/%3d] %5d Hz | Duty %3d%% | Rep %d/%d  (เหลือ ~%.1f นาที)\n', ...
                step_cnt, total_steps, freq_list(iF), d, r, n_rep, rem_sec/60);
            pause(t_run);

            set_param(duty_blk, 'Value', '0');
            set_param(mdl, 'SimulationCommand', 'update');
            drawnow;

            t_off(iF, iD, r) = get_param(mdl, 'SimulationTime');
            pause(t_stop);
        end
    end
end

% --- ส่วนที่ 2B: ทดสอบช่วง Deadband ข้ามจุดศูนย์ (-30% ถึง +30%) ทำซ้ำ 3 รอบ ---
fprintf('\n--- [ชุดสุดท้าย: ทดสอบ Deadband ข้ามจุดศูนย์ (-30%% ถึง +30%%) ที่ 2000 Hz] ---\n');
set_param(freq_blk, 'Value', '2000');
set_param(mdl, 'SimulationCommand', 'update');
drawnow;

t_db_on  = zeros(nDB, n_rep);
t_db_off = zeros(nDB, n_rep);

for iB = 1:nDB
    d = db_list(iB);
    for r = 1:n_rep
        step_cnt = step_cnt + 1;
        rem_sec  = max(0, est_sec - toc(t_start_tic));

        set_param(duty_blk, 'Value', num2str(d));
        set_param(mdl, 'SimulationCommand', 'update');
        drawnow;

        t_db_on(iB, r) = get_param(mdl, 'SimulationTime');
        fprintf('[%3d/%3d] Deadband | Duty %+4d%% | Rep %d/%d  (เหลือ ~%.1f นาที)\n', ...
            step_cnt, total_steps, d, r, n_rep, rem_sec/60);
        pause(t_db_run);

        set_param(duty_blk, 'Value', '0');
        set_param(mdl, 'SimulationCommand', 'update');
        drawnow;

        t_db_off(iB, r) = get_param(mdl, 'SimulationTime');
        pause(t_db_stop);
    end
end

% สั่งหยุด Simulink และรออัปโหลดข้อมูลกลับเข้า Workspace
set_param(mdl, 'SimulationCommand', 'stop');
fprintf('\nกำลังอัปโหลดข้อมูลจาก Simulink...');
timeout = 60; tic;
while ~evalin('base', 'exist(''out'', ''var'')') || ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    pause(0.5);
    fprintf('.');
    if toc > timeout
        error('\nหมดเวลารอข้อมูลจาก Simulink กรุณาตรวจสอบการเชื่อมต่อ');
    end
end
fprintf(' เสร็จสิ้น! (ใช้เวลารวม %.2f นาที)\n', toc(t_start_tic)/60);

%% 3. ประมวลผลข้อมูลดิบและสร้างตารางสรุปผล (Repeatability Mean ± SD)
out_obj = evalin('base', 'out');
ts0     = out_obj.(out_vars{1});
t_raw   = ts0.Time(:);

% ปรับความยาวเวกเตอร์ให้เท่ากันทุกตัวแปรป้องกัน Sample เหลื่อม
sigs = cell(1, numel(out_vars));
min_len = numel(t_raw);
for k = 1:numel(out_vars)
    sigs{k} = squeeze(out_obj.(out_vars{k}).Data(:));
    min_len = min(min_len, numel(sigs{k}));
end

t  = t_raw(1:min_len);
dt = median(diff(t));
fs = 1 / dt;

duty_cmd = zeros(size(t));
freq_cmd = nan(size(t));
phase_id = zeros(size(t)); % 1 = Main Sweep, 2 = Deadband Sweep

for iF = 1:nF
    for iD = 1:nD
        for r = 1:n_rep
            m = (t >= t_on(iF, iD, r) & t < t_off(iF, iD, r));
            duty_cmd(m) = duty_list(iD);
            freq_cmd(m) = freq_list(iF);
            phase_id(m) = 1;
        end
    end
end
for iB = 1:nDB
    for r = 1:n_rep
        m = (t >= t_db_on(iB, r) & t < t_db_off(iB, r));
        duty_cmd(m) = db_list(iB);
        freq_cmd(m) = 2000;
        phase_id(m) = 2;
    end
end

raw = table(t, phase_id, freq_cmd, duty_cmd);
for k = 1:numel(sig_names)
    raw.(sig_names{k}) = sigs{k}(1:min_len);
end

% --- ตาราง 1: Multi-Frequency x Duty Cycle Summary (Mean ± SD จาก n = 3 รอบ) ---
rows = {}; idxR = 1;
for iF = 1:nF
    for iD = 1:nD
        vel_r  = zeros(n_rep, 1);
        rpm_r  = zeros(n_rep, 1);
        cur_r  = zeros(n_rep, 1);
        craw_r = zeros(n_rep, 1);
        rip_r  = zeros(n_rep, 1);
        pin_r  = zeros(n_rep, 1);
        V_eff  = (duty_list(iD) / 100.0) * V_supply;

        for r = 1:n_rep
            idx = (raw.t >= t_on(iF, iD, r) + settle) & (raw.t < t_off(iF, iD, r));
            vel_r(r)  = mean(raw.ang_vel(idx));
            rpm_r(r)  = vel_r(r) * (60 / (2 * pi));
            cur_r(r)  = mean(raw.curr_scaled(idx));
            craw_r(r) = mean(raw.curr_raw(idx));
            rip_r(r)  = max(raw.curr_scaled(idx)) - min(raw.curr_scaled(idx));
            pin_r(r)  = V_eff * max(cur_r(r), 0);
        end

        rows(idxR, :) = { ...
            freq_list(iF), duty_list(iD), V_eff, ...
            mean(vel_r), std(vel_r), ...
            mean(rpm_r), std(rpm_r), ...
            mean(cur_r), std(cur_r), ...
            mean(craw_r), mean(rip_r), ...
            mean(pin_r), std(pin_r) ...
        };
        idxR = idxR + 1;
    end
end

summary = cell2table(rows, 'VariableNames', { ...
    'PWM_Freq_Hz', 'Duty_pct', 'V_eff_V', ...
    'ang_vel_mean', 'ang_vel_std', ...
    'RPM_mean', 'RPM_std', ...
    'curr_mean', 'curr_std', ...
    'curr_raw_mean', 'curr_ripple_pp_A', ...
    'Pin_mean_W', 'Pin_std_W'});

% --- ตาราง 2: Linear Fit & Deadband Summary ต่อความถี่ PWM ---
fit_rows = {};
for iF = 1:nF
    s = summary(summary.PWM_Freq_Hz == freq_list(iF), :);
    act = abs(s.ang_vel_mean) > (0.05 * max(abs(s.ang_vel_mean)));
    if sum(act) >= 2
        p  = polyfit(s.Duty_pct(act), s.ang_vel_mean(act), 1);
        R2 = 1 - sum((s.ang_vel_mean(act) - polyval(p, s.Duty_pct(act))).^2) / ...
                 sum((s.ang_vel_mean(act) - mean(s.ang_vel_mean(act))).^2);
        db_est = max(0, -p(2) / p(1));
    else
        p = [NaN, NaN]; R2 = NaN; db_est = NaN;
    end
    fit_rows(iF, :) = {freq_list(iF), p(1), p(2), R2, db_est, max(s.ang_vel_mean), max(s.RPM_mean)};
end
summary_fit = cell2table(fit_rows, 'VariableNames', { ...
    'PWM_Freq_Hz', 'Slope_rad_s_per_pct', 'Intercept_rad_s', 'R_squared', ...
    'Est_Deadband_pct', 'Max_Speed_rad_s', 'Max_Speed_RPM'});

% --- ตาราง 3: Bidirectional Deadband Sweep Summary (n = 3 รอบ) ---
db_vel_m = zeros(nDB, 1); db_vel_s = zeros(nDB, 1);
db_cur_m = zeros(nDB, 1); db_cur_s = zeros(nDB, 1);
for iB = 1:nDB
    v_tmp = zeros(n_rep, 1);
    c_tmp = zeros(n_rep, 1);
    for r = 1:n_rep
        idx = (raw.t >= t_db_on(iB, r) + db_settle) & (raw.t < t_db_off(iB, r));
        v_tmp(r) = mean(raw.ang_vel(idx));
        c_tmp(r) = mean(raw.curr_scaled(idx));
    end
    db_vel_m(iB) = mean(v_tmp); db_vel_s(iB) = std(v_tmp);
    db_cur_m(iB) = mean(c_tmp); db_cur_s(iB) = std(c_tmp);
end
summary_db = table(db_list(:), db_vel_m, db_vel_s, db_cur_m, db_cur_s, ...
    'VariableNames', {'Duty_pct', 'ang_vel_mean', 'ang_vel_std', 'curr_mean', 'curr_std'});

% --- ตาราง 4: วิเคราะห์ FFT + 1st-Order Digital Low-Pass Filter ---
[~, i50] = min(abs(duty_list - 50));
tau_f    = 1 / (2 * pi * fc_lpf);
alpha    = dt / (tau_f + dt);

fft_data = struct();
fft_rows = {};
for iF = 1:nF
    idx   = (raw.t >= t_on(iF, i50, 1) + settle) & (raw.t < t_off(iF, i50, 1));
    t_seg = raw.t(idx) - raw.t(find(idx, 1, 'first'));
    v_seg = raw.ang_vel(idx);

    v_flt = zeros(size(v_seg));
    v_flt(1) = v_seg(1);
    for k = 2:numel(v_seg)
        v_flt(k) = alpha * v_seg(k) + (1 - alpha) * v_flt(k-1);
    end

    N_f    = numel(v_seg);
    Y_raw  = fft(v_seg - mean(v_seg));
    P1_raw = abs(Y_raw / N_f); P1_raw = P1_raw(1:floor(N_f/2)+1); P1_raw(2:end-1) = 2 * P1_raw(2:end-1);
    Y_flt  = fft(v_flt - mean(v_flt));
    P1_flt = abs(Y_flt / N_f); P1_flt = P1_flt(1:floor(N_f/2)+1); P1_flt(2:end-1) = 2 * P1_flt(2:end-1);
    f_ax   = fs * (0:floor(N_f/2)) / N_f;

    valid_f = f_ax >= 5;
    [pk_raw, pk_idx] = max(P1_raw(valid_f));
    f_sub   = f_ax(valid_f);
    pk_hz   = f_sub(pk_idx);
    pk_flt  = P1_flt(find(f_ax == pk_hz, 1));

    fft_data(iF).freq   = freq_list(iF);
    fft_data(iF).t_seg  = t_seg;
    fft_data(iF).v_raw  = v_seg;
    fft_data(iF).v_flt  = v_flt;
    fft_data(iF).f_ax   = f_ax;
    fft_data(iF).P1_raw = P1_raw;
    fft_data(iF).P1_flt = P1_flt;

    fft_rows(iF, :) = {freq_list(iF), pk_hz, pk_raw, pk_flt, std(v_seg), std(v_flt)};
end
summary_fft = cell2table(fft_rows, 'VariableNames', { ...
    'PWM_Freq_Hz', 'Dominant_Noise_Hz', 'Raw_Peak_Amp', 'Filtered_Peak_Amp', ...
    'Raw_Speed_SD', 'Filtered_Speed_SD'});

disp('=== ตารางสรุป Linear Fit & Deadband แยกตามความถี่ PWM ===');
disp(summary_fit);
disp('=== ตารางสรุป FFT & Low-Pass Filter ===');
disp(summary_fft);

%% 4. บันทึกไฟล์ข้อมูล (.mat, .csv, .xlsx 4 ชีต) ลงใน D:\work\RMXLAB2_Actuator\AI\DCmotor
save(fullfile(out_dir, [run_name '_data.mat']), ...
    'raw', 'summary', 'summary_fit', 'summary_db', 'summary_fft', 'fft_data', ...
    't_on', 't_off', 't_db_on', 't_db_off', 'freq_list', 'duty_list', 'db_list', ...
    'settle', 'db_settle', 'n_rep', 'V_supply', 'fc_lpf', 'alpha', 'fs', 'exp_tag', 'run_name');

writetable(raw,         fullfile(out_dir, [run_name '_raw.csv']));
xlsx_path = fullfile(out_dir, [run_name '_summary.xlsx']);
writetable(summary,     xlsx_path, 'Sheet', 'MultiFreq_Summary');
writetable(summary_fit, xlsx_path, 'Sheet', 'Linear_Fit_Params');
writetable(summary_db,  xlsx_path, 'Sheet', 'Deadband_Sweep');
writetable(summary_fft, xlsx_path, 'Sheet', 'FFT_Noise_Summary');

%% 5. สร้างกราฟระดับรายงาน (5 ชุด, 300 DPI + .fig)
set(0, 'DefaultAxesFontName', 'Arial', 'DefaultAxesFontSize', 11, 'DefaultTextFontName', 'Arial');
cols     = lines(nF);
mkrs     = {'o', 's', '^', 'd'};
c_blue   = [0.00, 0.45, 0.74];
c_orange = [0.85, 0.33, 0.10];
c_purple = [0.49, 0.18, 0.56];
c_green  = [0.20, 0.65, 0.30];
c_gray   = [0.45, 0.45, 0.45];

% =========================================================================
% FIGURE 1: เปรียบเทียบผลของความถี่ PWM ทั้ง 4 ระดับ (Mean ± 1 SD จาก 3 รอบ)
% =========================================================================
fig1 = figure('Name', '1. PWM Frequency Comparison', 'Color', 'w', 'Position', [60, 50, 1240, 780]);
tlo1 = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo1, sprintf('Effect of PWM Frequency on No-Load Motor Performance (n = %d Reps)', n_rep), ...
    'FontSize', 14, 'FontWeight', 'bold');

ax1 = nexttile; hold on; grid on; box on;
for iF = 1:nF
    s = summary(summary.PWM_Freq_Hz == freq_list(iF), :);
    errorbar(s.Duty_pct, s.ang_vel_mean, s.ang_vel_std, ['-' mkrs{iF}], ...
        'Color', cols(iF,:), 'MarkerFaceColor', cols(iF,:), 'LineWidth', 1.5, ...
        'DisplayName', sprintf('%d Hz', freq_list(iF)));
end
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold');
ylabel('Angular Velocity (rad/s)', 'FontWeight', 'bold');
title('A. Angular Velocity vs. Duty Cycle', 'FontWeight', 'bold');
xlim([-5 105]); xticks(0:10:100); legend('Location', 'northwest'); set(ax1, 'GridAlpha', 0.25);

ax2 = nexttile; hold on; grid on; box on;
for iF = 1:nF
    s = summary(summary.PWM_Freq_Hz == freq_list(iF), :);
    errorbar(s.Duty_pct, s.curr_mean, s.curr_std, ['-' mkrs{iF}], ...
        'Color', cols(iF,:), 'MarkerFaceColor', cols(iF,:), 'LineWidth', 1.5, ...
        'DisplayName', sprintf('%d Hz', freq_list(iF)));
end
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold');
ylabel('Mean Armature Current (A)', 'FontWeight', 'bold');
title('B. Mean Current vs. Duty Cycle', 'FontWeight', 'bold');
xlim([-5 105]); xticks(0:10:100); legend('Location', 'northwest'); set(ax2, 'GridAlpha', 0.25);

ax3 = nexttile; hold on; grid on; box on;
for iF = 1:nF
    s = summary(summary.PWM_Freq_Hz == freq_list(iF), :);
    plot(s.Duty_pct, s.curr_ripple_pp_A, ['-' mkrs{iF}], ...
        'Color', cols(iF,:), 'MarkerFaceColor', cols(iF,:), 'LineWidth', 1.6, ...
        'DisplayName', sprintf('%d Hz', freq_list(iF)));
end
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold');
ylabel('Current Ripple \DeltaI_{pp} (A)', 'FontWeight', 'bold');
title('C. Peak-to-Peak Current Ripple vs. Duty Cycle', 'FontWeight', 'bold');
xlim([-5 105]); xticks(0:10:100); legend('Location', 'best'); set(ax3, 'GridAlpha', 0.25);

ax4 = nexttile; hold on; grid on; box on;
for iF = 1:nF
    s = summary(summary.PWM_Freq_Hz == freq_list(iF), :);
    errorbar(s.Duty_pct, s.Pin_mean_W, s.Pin_std_W, ['-' mkrs{iF}], ...
        'Color', cols(iF,:), 'MarkerFaceColor', cols(iF,:), 'LineWidth', 1.5, ...
        'DisplayName', sprintf('%d Hz', freq_list(iF)));
end
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold');
ylabel('No-Load Input Power P_{in} (W)', 'FontWeight', 'bold');
title('D. No-Load Input Power Loss vs. Duty Cycle', 'FontWeight', 'bold');
xlim([-5 105]); xticks(0:10:100); legend('Location', 'northwest'); set(ax4, 'GridAlpha', 0.25);

% =========================================================================
% FIGURE 2: เจาะลึกรายละเอียดที่ 2000 Hz พร้อมตัวเลขกำกับทุกจุด + สมการ R^2
% =========================================================================
[~, i2k] = min(abs(freq_list - 2000));
s2k      = summary(summary.PWM_Freq_Hz == freq_list(i2k), :);
f2k_row  = summary_fit(i2k, :);

fig2 = figure('Name', '2. 2000Hz Detailed Characteristics', 'Color', 'w', 'Position', [90, 90, 1240, 520]);
tlo2 = tiledlayout(1, 2, 'TileSpacing', 'loose', 'Padding', 'compact');
title(tlo2, sprintf('Detailed Steady-State Response at %d Hz (Mean \\pm SD, n = %d Reps)', freq_list(i2k), n_rep), ...
    'FontSize', 14, 'FontWeight', 'bold');

ax2_1 = nexttile; hold on; grid on; box on;
errorbar(s2k.Duty_pct, s2k.ang_vel_mean, s2k.ang_vel_std, 'o-', ...
    'Color', c_orange, 'MarkerFaceColor', c_orange, 'MarkerSize', 7, ...
    'LineWidth', 1.6, 'CapSize', 6, 'DisplayName', 'Measured Speed (Mean \pm SD)');
if ~isnan(f2k_row.Slope_rad_s_per_pct)
    act = abs(s2k.ang_vel_mean) > (0.05 * max(abs(s2k.ang_vel_mean)));
    x_fit = linspace(min(s2k.Duty_pct(act)), max(s2k.Duty_pct(act)), 100);
    y_fit = f2k_row.Slope_rad_s_per_pct * x_fit + f2k_row.Intercept_rad_s;
    plot(x_fit, y_fit, '--', 'Color', c_gray, 'LineWidth', 1.5, ...
        'DisplayName', sprintf('Fit: y = %.3fx %+.2f (R^2 = %.4f)', ...
        f2k_row.Slope_rad_s_per_pct, f2k_row.Intercept_rad_s, f2k_row.R_squared));
end
v_off = max((max(s2k.ang_vel_mean) - min(s2k.ang_vel_mean)) * 0.04, 0.15);
for i = 1:nD
    text(s2k.Duty_pct(i), s2k.ang_vel_mean(i) + s2k.ang_vel_std(i) + v_off, ...
        sprintf('%.2f', s2k.ang_vel_mean(i)), 'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'bottom', 'FontSize', 9.5, 'FontWeight', 'bold', 'Color', [0.2 0.2 0.2]);
end
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold'); ylabel('Angular Velocity (rad/s)', 'FontWeight', 'bold');
title('A. Angular Velocity vs. Duty Cycle', 'FontWeight', 'bold');
xlim([-6 106]); xticks(0:10:100);
ylim([min(0, min(s2k.ang_vel_mean)-v_off*2), max(s2k.ang_vel_mean+s2k.ang_vel_std)+v_off*3.5]);
legend('Location', 'northwest'); set(ax2_1, 'GridAlpha', 0.25);

ax2_2 = nexttile; hold on; grid on; box on;
errorbar(s2k.Duty_pct, s2k.curr_mean, s2k.curr_std, 's-', ...
    'Color', c_purple, 'MarkerFaceColor', c_purple, 'MarkerSize', 7, ...
    'LineWidth', 1.8, 'CapSize', 6, 'DisplayName', 'Armature Current (Mean \pm SD)');
c_off = max((max(s2k.curr_mean) - min(s2k.curr_mean)) * 0.045, 0.015);
for i = 1:nD
    text(s2k.Duty_pct(i), s2k.curr_mean(i) + s2k.curr_std(i) + c_off, ...
        sprintf('%.2f A', s2k.curr_mean(i)), 'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'bottom', 'FontSize', 9.5, 'FontWeight', 'bold', 'Color', [0.25 0.1 0.3]);
end
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold'); ylabel('Current (A)', 'FontWeight', 'bold');
title('B. Motor Current vs. Duty Cycle', 'FontWeight', 'bold');
xlim([-6 106]); xticks(0:10:100);
ylim([min(0, min(s2k.curr_mean)-c_off*2), max(s2k.curr_mean+s2k.curr_std)+c_off*3.5]);
legend('Location', 'northwest'); set(ax2_2, 'GridAlpha', 0.25);

% =========================================================================
% FIGURE 3: กราฟทดสอบช่วง Deadband ข้ามจุดศูนย์ (-30% ถึง +30%, n = 3 รอบ)
% =========================================================================
fig3 = figure('Name', '3. Bidirectional Deadband', 'Color', 'w', 'Position', [120, 110, 960, 480]);
hold on; grid on; box on;
errorbar(summary_db.Duty_pct, summary_db.ang_vel_mean, summary_db.ang_vel_std, '-o', ...
    'Color', c_blue, 'MarkerFaceColor', c_blue, 'MarkerSize', 7, 'LineWidth', 1.7, 'CapSize', 6, ...
    'DisplayName', 'Measured Speed (Mean \pm SD)');
xline(0, '--k', 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(0, '--k', 'LineWidth', 1.1, 'HandleVisibility', 'off');

% ไฮไลต์ช่วง Deadband (จุดที่ความเร็วใกล้ศูนย์ < 0.2 rad/s)
db_mask = abs(summary_db.ang_vel_mean) < 0.2;
if any(db_mask)
    db_min = min(summary_db.Duty_pct(db_mask));
    db_max = max(summary_db.Duty_pct(db_mask));
    yl_db  = ylim;
    h_db   = patch([db_min db_max db_max db_min], [yl_db(1) yl_db(1) yl_db(2) yl_db(2)], ...
                   [0.9 0.2 0.2], 'FaceAlpha', 0.10, 'EdgeColor', 'none', ...
                   'DisplayName', sprintf('Deadband Zone (%+d%% to %+d%%)', db_min, db_max));
    ylim(yl_db);
end

xlabel('Commanded Duty Cycle (%)', 'FontWeight', 'bold');
ylabel('Angular Velocity (rad/s)', 'FontWeight', 'bold');
title(sprintf('Bidirectional Zero-Crossing & Static Friction Deadband (2000 Hz, n = %d Reps)', n_rep), ...
    'FontSize', 13, 'FontWeight', 'bold');
xticks(db_list); legend('Location', 'northwest'); set(gca, 'GridAlpha', 0.25);

% =========================================================================
% FIGURE 4: เปรียบเทียบ FFT ข้ามความถี่ PWM + Low-Pass Filter + Bode Plot
% =========================================================================
fig4 = figure('Name', '4. FFT Comparison & LPF Bode', 'Color', 'w', 'Position', [150, 60, 1220, 740]);
tlo4 = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo4, sprintf('Speed FFT Noise Comparison & 1st-Order Low-Pass Filter (Duty = %d%%, f_c = %.0f Hz)', ...
    duty_list(i50), fc_lpf), 'FontSize', 13.5, 'FontWeight', 'bold');

ax_f1 = nexttile; hold on; grid on; box on;
for iF = 1:nF
    plot(fft_data(iF).f_ax, fft_data(iF).P1_raw, 'Color', cols(iF,:), 'LineWidth', 1.2, ...
        'DisplayName', sprintf('f_{PWM} = %d Hz', fft_data(iF).freq));
end
xline(fc_lpf, '--r', sprintf('Cutoff f_c = %.0f Hz', fc_lpf), 'LineWidth', 1.3, 'HandleVisibility', 'off');
xlim([0, fs/2]); xlabel('Frequency (Hz)', 'FontWeight', 'bold'); ylabel('Amplitude (rad/s)', 'FontWeight', 'bold');
title('A. Single-Sided FFT Spectrum Across PWM Frequencies', 'FontWeight', 'bold');
legend('Location', 'northeast'); set(ax_f1, 'GridAlpha', 0.25);

ax_f2 = nexttile; hold on; grid on; box on;
z_m = fft_data(1).t_seg <= min(1.5, max(fft_data(1).t_seg));
plot(fft_data(1).t_seg(z_m), fft_data(1).v_raw(z_m), 'Color', [0.7 0.7 0.7], 'LineWidth', 1.1, ...
    'DisplayName', sprintf('Raw Speed (%d Hz PWM)', fft_data(1).freq));
plot(fft_data(1).t_seg(z_m), fft_data(1).v_flt(z_m), 'Color', c_blue, 'LineWidth', 1.9, ...
    'DisplayName', sprintf('LPF Filtered (f_c = %.0f Hz)', fc_lpf));
xlabel('Time (s)', 'FontWeight', 'bold'); ylabel('Angular Velocity (rad/s)', 'FontWeight', 'bold');
title('B. Time-Domain Noise Attenuation (Raw vs. LPF)', 'FontWeight', 'bold');
legend('Location', 'best'); set(ax_f2, 'GridAlpha', 0.25);

f_bode = logspace(0, log10(max(fs/2, 500)), 400);
wc = 2 * pi * fc_lpf;
H  = wc ./ (1j * 2 * pi * f_bode + wc);

ax_f3 = nexttile; hold on; grid on; box on;
semilogx(f_bode, 20*log10(abs(H)), 'Color', c_blue, 'LineWidth', 2.0);
xline(fc_lpf, '--r', sprintf('f_c = %.0f Hz (-3 dB)', fc_lpf)); yline(-3.01, ':k');
set(ax_f3, 'XScale', 'log', 'GridAlpha', 0.25);
xlabel('Frequency (Hz)', 'FontWeight', 'bold'); ylabel('Magnitude (dB)', 'FontWeight', 'bold');
title('C. 1st-Order LPF Bode Plot — Magnitude', 'FontWeight', 'bold');

ax_f4 = nexttile; hold on; grid on; box on;
semilogx(f_bode, rad2deg(angle(H)), 'Color', c_orange, 'LineWidth', 2.0);
xline(fc_lpf, '--r', sprintf('f_c = %.0f Hz (-45^\\circ)', fc_lpf)); yline(-45, ':k');
set(ax_f4, 'XScale', 'log', 'GridAlpha', 0.25);
xlabel('Frequency (Hz)', 'FontWeight', 'bold'); ylabel('Phase (deg)', 'FontWeight', 'bold');
title('D. 1st-Order LPF Bode Plot — Phase', 'FontWeight', 'bold');

% =========================================================================
% FIGURE 5: Time-Domain Audit Trail (ตรวจสอบความนิ่งทุกขั้นและทุกรอบ)
% =========================================================================
valid_t = raw.t > 0.5;
fig5 = figure('Name', '5. Full Time-Domain Audit', 'Color', 'w', 'Position', [180, 50, 1240, 760]);
tlo5 = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo5, sprintf('Complete Time-Domain Audit Trail (%s, n = %d Reps)', strrep(exp_tag, '_', ' '), n_rep), ...
    'FontSize', 14, 'FontWeight', 'bold');

ax_t1 = nexttile; hold on; grid on; box on;
area(raw.t, raw.duty_cmd, 'FaceColor', c_blue, 'FaceAlpha', 0.15, 'EdgeColor', c_blue, 'LineWidth', 1.2);
ylabel('Duty (%)', 'FontWeight', 'bold'); ylim([-35 110]);
title('1. Automated PWM Duty Cycle Sequence (4 Frequencies + Deadband)', 'FontWeight', 'bold');
set(ax_t1, 'GridAlpha', 0.25);

ax_t2 = nexttile; hold on; grid on; box on;
h_vel = plot(raw.t, raw.ang_vel, 'Color', c_orange, 'LineWidth', 1.0);
ylabel('Speed (rad/s)', 'FontWeight', 'bold');
title('2. Measured Angular Velocity (All Repetitions)', 'FontWeight', 'bold');
set(ax_t2, 'GridAlpha', 0.25);

ax_t3 = nexttile; hold on; grid on; box on;
h_cur = plot(raw.t, raw.curr_scaled, 'Color', c_purple, 'LineWidth', 1.0);
y3_min = min(raw.curr_scaled(valid_t)); y3_max = max(raw.curr_scaled(valid_t));
pad3   = max((y3_max - y3_min) * 0.15, 0.05);
ylim([y3_min - pad3, y3_max + pad3]);
ylabel('Current (A)', 'FontWeight', 'bold'); xlabel('Time (s)', 'FontWeight', 'bold');
title('3. Measured Armature Current (Auto-Zoomed)', 'FontWeight', 'bold');
set(ax_t3, 'GridAlpha', 0.25);

linkaxes([ax_t1, ax_t2, ax_t3], 'x');
xlim([min(raw.t) max(raw.t)]);

% บันทึกไฟล์ภาพกราฟทั้งหมดที่ 300 DPI และไฟล์แก้ไข .fig
figs   = {fig1, fig2, fig3, fig4, fig5};
fnames = {'01_MultiFreq_Characteristics', '02_2000Hz_Detailed_Summary', ...
          '03_Deadband_ZeroCrossing', '04_FFT_LPF_Bode_Analysis', '05_TimeDomain_Audit'};
for k = 1:numel(figs)
    exportgraphics(figs{k}, fullfile(out_dir, [run_name '_' fnames{k} '.png']), 'Resolution', 300);
    savefig(figs{k},        fullfile(out_dir, [run_name '_' fnames{k} '.fig']));
end

fprintf('\n=== เสร็จสมบูรณ์! ข้อมูลและกราฟทั้ง 5 ชุดถูกบันทึกไว้ที่ ===\n%s\n', out_dir);

%% ========================================================================
%  HELPER FUNCTION
% =========================================================================
function safeResetBlocks(duty_blk, freq_blk, mdl)
    try
        set_param(duty_blk, 'Value', '0');
        set_param(freq_blk, 'Value', '2000');
        set_param(mdl, 'SimulationCommand', 'update');
        drawnow;
    catch
    end
end