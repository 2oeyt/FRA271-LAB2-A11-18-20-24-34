%% ========================================================================
%  LOADED DC MOTOR SUITE: 0-100% Duty Sweep Across Multiple PWM Frequencies
%  - Lever Arm Radius (r) : 11.5 cm (0.115 m)
%  - Save Directory       : D:\work\RMXLAB2_Actuator\AI\DCmotor
% ========================================================================
clear; clc; close all;

%% 1. ตั้งค่าพารามิเตอร์การทดลอง
base_dir  = 'D:\work\RMXLAB2_Actuator\AI\DCmotor';
exp_tag   = 'Loaded_DutySweep_MultiFreq';
mdl       = 'MotorXploer';
duty_blk  = 'MotorXploer/PWM Range';
freq_blk  = 'MotorXploer/Motor Frequency';
sig_names = {'ang_vel', 'curr_raw', 'curr_scaled'};
out_vars  = {'simout2', 'raw_data', 'simout'};

V_supply  = 12.0;                   % แรงดันแหล่งจ่าย (V)
r_arm     = 0.115;                  % รัศมีแขนวัดแรงบิด = 11.5 cm = 0.115 m
g_acc     = 9.80665;                % ความเร่งโน้มถ่วง (m/s^2)

freq_list = [500, 1000, 2000, 4000]; % ความถี่ PWM ที่ต้องการทดสอบ (Hz) — แก้ไขเพิ่ม/ลดได้
duty_list = 0:10:100;               % กวาด Duty Cycle 0% - 100% ทีละ 10%
t_run     = 2.5;                    % เวลาจ่ายไฟต่อจุด (วินาที)
settle    = 0.8;                    % ตัดช่วงกระชากตอนเริ่ม 0.8 วินาทีแรก

if ~exist(base_dir, 'dir'), mkdir(base_dir); end
addpath(base_dir, fileparts(base_dir), fileparts(fileparts(base_dir)));

stamp    = datestr(now, 'yyyymmdd_HHMMSS');
run_name = sprintf('%s_%s', stamp, exp_tag);
out_dir  = fullfile(base_dir, run_name);
mkdir(out_dir);

load_system(mdl);
if ~strcmp(get_param(mdl, 'SimulationStatus'), 'running')
    error('กรุณากดปุ่ม Run สีเขียวใน %s.slx (ตั้ง PWM Range = 0) ก่อนรันโค้ดนี้', mdl);
end

cleanupObj = onCleanup(@() safeStopMotor(duty_blk, freq_blk, mdl));
set_param(duty_blk, 'Value', '0');
set_param(mdl, 'SimulationCommand', 'update');
drawnow;

%% 2. เริ่มรันทีละความถี่ และให้กรอกค่าน้ำหนักจากตราชั่งในแต่ละ Duty Cycle
fprintf('=========================================================================\n');
fprintf('  เริ่มการทดลองแบบมีโหลด (r = %.2f cm | V = %.1f V)\n', r_arm*100, V_supply);
fprintf('  วิธีกรอกค่า: พิมพ์ตัวเลขกรัมแล้วกด Enter | กด Enter เปล่า = 0 g | พิมพ์ q = จบก่อนกำหนด\n');
fprintf('=========================================================================\n\n');

records = [];
pt = 0;
stop_early = false;

for iF = 1:numel(freq_list)
    f_hz = freq_list(iF);
    set_param(freq_blk, 'Value', num2str(f_hz));
    set_param(duty_blk, 'Value', '0');
    set_param(mdl, 'SimulationCommand', 'update');
    drawnow;

    fprintf('-------------------------------------------------------------------------\n');
    fprintf('>>> ความถี่ PWM = %d Hz (เช็กปุ่ม TARE บนตราชั่งให้เป็น 0.0 g ก่อนเริ่ม)\n', f_hz);
    fprintf('-------------------------------------------------------------------------\n');

    for iD = 1:numel(duty_list)
        d = duty_list(iD);

        % จ่ายไฟขับมอเตอร์ตาม Duty Cycle
        set_param(duty_blk, 'Value', num2str(d));
        set_param(mdl, 'SimulationCommand', 'update');
        drawnow;

        t_on = get_param(mdl, 'SimulationTime');
        if d == 0
            pause(1.2); % จุด 0% เก็บค่าพื้นฐานสั้นๆ
        else
            fprintf('[Freq %4d Hz | Duty %3d%%] กำลังเดินเครื่อง %.1f วินาที (ดูตัวเลขบนตราชั่ง)...\n', f_hz, d, t_run);
            pause(t_run);
        end
        t_off = get_param(mdl, 'SimulationTime');

        % ตัดไฟกลับเป็น 0% ทันทีระหว่างรอกรอกค่าน้ำหนัก
        set_param(duty_blk, 'Value', '0');
        set_param(mdl, 'SimulationCommand', 'update');
        drawnow;

        % รับค่าน้ำหนักจากผู้ใช้ (มีระบบกันพิมพ์ผิดไม่ให้โปรแกรมหลุด)
        while true
            raw_in = strtrim(input(sprintf('   -> กรอกน้ำหนักที่วัดได้ @ %d Hz, Duty %3d%% (กรัม) [Enter=0, q=จบ]: ', f_hz, d), 's'));
            if isempty(raw_in)
                mass_g = 0.0;
                break;
            elseif strcmpi(raw_in, 'q')
                stop_early = true;
                break;
            else
                val = str2double(raw_in);
                if ~isnan(val)
                    mass_g = val;
                    break;
                else
                    fprintf('   ! กรุณาพิมพ์เป็นตัวเลข (เช่น 45.5) หรือกด Enter สำหรับ 0 กรัม\n');
                end
            end
        end

        if stop_early
            fprintf('\nหยุดเก็บข้อมูลก่อนกำหนดตามคำสั่ง กำลังประมวลผลข้อมูลที่เก็บได้ทั้งหมด...\n');
            break;
        end

        pt = pt + 1;
        tau_preview = (mass_g / 1000.0) * g_acc * r_arm * 1000.0; % mN.m
        records(pt).pt       = pt;
        records(pt).freq_hz  = f_hz;
        records(pt).duty_pct = d;
        records(pt).mass_g   = mass_g;
        records(pt).t_on     = t_on;
        records(pt).t_off    = t_off;
        fprintf('   [บันทึกแล้ว] Mass = %.2f g  -->  Torque = %.2f mN.m\n', mass_g, tau_preview);
    end

    if stop_early, break; end
    fprintf('\n');
end

if isempty(records)
    error('ยังไม่มีข้อมูลที่ถูกบันทึก');
end

%% 3. หยุด Simulink และดึงสัญญาณมาคำนวณค่าทางกล-ไฟฟ้า
set_param(mdl, 'SimulationCommand', 'stop');
fprintf('กำลังอัปโหลดข้อมูลจาก Simulink...');
timeout = 60; tic;
while ~evalin('base', 'exist(''out'', ''var'')') || ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    pause(0.5); fprintf('.');
    if toc > timeout, error('\nหมดเวลารอข้อมูลจาก Simulink'); end
end
fprintf(' เสร็จสิ้น!\n');

out_obj = evalin('base', 'out');
t_raw   = out_obj.(out_vars{1}).Time(:);
sigs    = cell(1, numel(out_vars));
min_len = numel(t_raw);
for k = 1:numel(out_vars)
    sigs{k} = squeeze(out_obj.(out_vars{k}).Data(:));
    min_len = min(min_len, numel(sigs{k}));
end
t = t_raw(1:min_len);

raw = table(t);
for k = 1:numel(sig_names)
    raw.(sig_names{k}) = sigs{k}(1:min_len);
end

rows = {};
for i = 1:numel(records)
    idx = (raw.t >= records(i).t_on + settle) & (raw.t <= records(i).t_off);
    if sum(idx) < 2
        idx = (raw.t >= records(i).t_on) & (raw.t <= records(i).t_off);
    end

    w_rad_s = abs(mean(raw.ang_vel(idx)));
    rpm     = w_rad_s * 60 / (2 * pi);
    I_amp   = abs(mean(raw.curr_scaled(idx)));
    V_eff   = (records(i).duty_pct / 100.0) * V_supply;

    F_N     = (records(i).mass_g / 1000.0) * g_acc;
    tau_Nm  = F_N * r_arm;
    tau_mNm = tau_Nm * 1000.0;

    P_in    = V_eff * I_amp;
    P_out   = tau_Nm * w_rad_s;
    if P_in > 0.05
        eff_pct = (P_out / P_in) * 100.0;
    else
        eff_pct = 0.0;
    end

    rows(i, :) = {records(i).pt, records(i).freq_hz, records(i).duty_pct, V_eff, ...
                  records(i).mass_g, F_N, tau_Nm, tau_mNm, w_rad_s, rpm, I_amp, P_in, P_out, eff_pct};
end

summary = cell2table(rows, 'VariableNames', { ...
    'Point', 'PWM_Freq_Hz', 'Duty_pct', 'V_eff_V', 'Mass_g', 'Force_N', ...
    'Torque_Nm', 'Torque_mNm', 'Speed_rad_s', 'Speed_RPM', 'Current_A', ...
    'Pin_W', 'Pout_W', 'Efficiency_pct'});

disp('=== ตารางสรุปผลการทดลองแบบมีโหลด (r = 11.5 cm) ===');
disp(summary);

% คำนวณค่าคงที่แรงบิด Kt จากทุกจุดที่เก็บได้
p_kt   = polyfit(summary.Current_A, summary.Torque_Nm, 1);
Kt_est = p_kt(1);
fprintf('ค่าคงที่แรงบิดโดยประมาณ (Kt) = %.4f N.m/A (%.2f mN.m/A)\n', Kt_est, Kt_est*1000);

%% 4. บันทึกไฟล์ข้อมูล (.mat, .csv, .xlsx)
save(fullfile(out_dir, [run_name '_data.mat']), 'raw', 'summary', 'records', 'r_arm', 'Kt_est');
writetable(raw,     fullfile(out_dir, [run_name '_raw.csv']));
writetable(summary, fullfile(out_dir, [run_name '_summary.xlsx']));

%% 5. พล็อตกราฟเปรียบเทียบทุกความถี่ PWM (300 DPI + .fig)
set(0, 'DefaultAxesFontName', 'Arial', 'DefaultAxesFontSize', 11);
tested_freqs = unique(summary.PWM_Freq_Hz);
cmap = lines(max(numel(tested_freqs), 4));

fig = figure('Name', 'Loaded DC Motor Multi-Frequency Analysis', 'Color', 'w', 'Position', [80, 60, 1240, 760]);
tlo = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo, sprintf('Loaded DC Motor Characteristics (0-100%% Duty, r = %.1f cm, V = %.0f V)', r_arm*100, V_supply), ...
    'FontSize', 14, 'FontWeight', 'bold');

% A. Torque vs. Duty Cycle (แยกเส้นตามความถี่ PWM)
ax1 = nexttile; hold on; grid on; box on;
for iF = 1:numel(tested_freqs)
    sub = sortrows(summary(summary.PWM_Freq_Hz == tested_freqs(iF), :), 'Duty_pct');
    plot(sub.Duty_pct, sub.Torque_mNm, 'o-', 'Color', cmap(iF,:), 'MarkerFaceColor', cmap(iF,:), ...
        'LineWidth', 1.6, 'DisplayName', sprintf('%d Hz', tested_freqs(iF)));
end
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold'); ylabel('Torque \tau (mN\cdotm)', 'FontWeight', 'bold');
title('A. Torque vs. Duty Cycle', 'FontWeight', 'bold'); xlim([-5 105]); xticks(0:10:100); legend('Location', 'northwest');

% B. Angular Velocity vs. Duty Cycle (แยกเส้นตามความถี่ PWM)
ax2 = nexttile; hold on; grid on; box on;
for iF = 1:numel(tested_freqs)
    sub = sortrows(summary(summary.PWM_Freq_Hz == tested_freqs(iF), :), 'Duty_pct');
    plot(sub.Duty_pct, sub.Speed_rad_s, 's-', 'Color', cmap(iF,:), 'MarkerFaceColor', cmap(iF,:), ...
        'LineWidth', 1.6, 'DisplayName', sprintf('%d Hz', tested_freqs(iF)));
end
xlabel('PWM Duty Cycle (%)', 'FontWeight', 'bold'); ylabel('Angular Velocity \omega (rad/s)', 'FontWeight', 'bold');
title('B. Speed vs. Duty Cycle', 'FontWeight', 'bold'); xlim([-5 105]); xticks(0:10:100); legend('Location', 'northwest');

% C. Speed vs. Torque (แยกตามความถี่ PWM)
ax3 = nexttile; hold on; grid on; box on;
for iF = 1:numel(tested_freqs)
    sub = sortrows(summary(summary.PWM_Freq_Hz == tested_freqs(iF), :), 'Torque_mNm');
    plot(sub.Torque_mNm, sub.Speed_rad_s, '^-', 'Color', cmap(iF,:), 'MarkerFaceColor', cmap(iF,:), ...
        'LineWidth', 1.6, 'DisplayName', sprintf('%d Hz', tested_freqs(iF)));
end
xlabel('Torque \tau (mN\cdotm)', 'FontWeight', 'bold'); ylabel('Angular Velocity \omega (rad/s)', 'FontWeight', 'bold');
title('C. Speed vs. Torque', 'FontWeight', 'bold'); legend('Location', 'best');

% D. Torque vs. Current (Kt Calibration)
ax4 = nexttile; hold on; grid on; box on;
for iF = 1:numel(tested_freqs)
    sub = summary(summary.PWM_Freq_Hz == tested_freqs(iF), :);
    plot(sub.Current_A, sub.Torque_mNm, 'd', 'Color', cmap(iF,:), 'MarkerFaceColor', cmap(iF,:), ...
        'MarkerSize', 7, 'DisplayName', sprintf('%d Hz', tested_freqs(iF)));
end
i_fit = linspace(min(summary.Current_A), max(summary.Current_A), 100);
plot(i_fit, polyval(p_kt, i_fit)*1000, '--k', 'LineWidth', 1.5, ...
    'DisplayName', sprintf('Linear Fit (K_t = %.4f N\\cdotm/A)', Kt_est));
xlabel('Armature Current I (A)', 'FontWeight', 'bold'); ylabel('Torque \tau (mN\cdotm)', 'FontWeight', 'bold');
title('D. Torque vs. Current (K_t)', 'FontWeight', 'bold'); legend('Location', 'northwest');

exportgraphics(fig, fullfile(out_dir, [run_name '_Loaded_MultiFreq.png']), 'Resolution', 300);
savefig(fig,        fullfile(out_dir, [run_name '_Loaded_MultiFreq.fig']));

fprintf('\n=== บันทึกผลการทดลองเรียบร้อยที่ ===\n%s\n', out_dir);

function safeStopMotor(duty_blk, freq_blk, mdl)
    try
        set_param(duty_blk, 'Value', '0');
        set_param(freq_blk, 'Value', '2000');
        set_param(mdl, 'SimulationCommand', 'update');
        drawnow;
    catch
    end
end