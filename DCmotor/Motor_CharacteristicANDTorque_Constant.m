%% ========================================================================
%  DC MOTOR PARAMETERS (Kt, Ke, Ra) & CHARACTERISTIC CURVES (at 12V, 100% Duty)
%  รวมข้อมูลจากไฟล์ No-load (MasterSuite) และ Loaded (Stall)
% ========================================================================
clear; clc; close all;

base_dir = 'D:\work\RMXLAB2_Actuator\AI\DCmotor';
V_supply = 12.0;   % แรงดันแหล่งจ่าย (V)
target_freq = [];  % ใส่ความถี่ที่ต้องการ เช่น 2000 หรือปล่อยว่าง [] เพื่อใช้ค่าเฉลี่ยที่ 100% Duty

% 1. โหลดไฟล์ Loaded (Stall)
f_load = dir(fullfile(base_dir, '*Loaded*', '*_data.mat'));
if isempty(f_load)
    [fn, fp] = uigetfile(fullfile(base_dir, '*_data.mat'), 'เลือกไฟล์ *_data.mat ของชุด Loaded (Stall)');
    if isequal(fn, 0), error('ไม่ได้เลือกไฟล์ Loaded'); end
    mat_load = fullfile(fp, fn);
else
    [~, idx] = max([f_load.datenum]);
    mat_load = fullfile(f_load(idx).folder, f_load(idx).name);
end
D_load = load(mat_load);
T_load = D_load.summary;

% 2. โหลดไฟล์ No-load (เจาะจง MasterSuite เพื่อไม่ให้ชนกับไฟล์ LockedAntiPhase)
f_noload = dir(fullfile(base_dir, '*NoLoad_MasterSuite*', '*_data.mat'));
if isempty(f_noload)
    f_noload = dir(fullfile(base_dir, '*NoLoad*', '*_data.mat'));
    % กรองโฟลเดอร์ LockedAntiPhase ออก
    keep = ~contains(lower({f_noload.folder}), {'lockedantiphase', 'vs_signmag'});
    f_noload = f_noload(keep);
end

if isempty(f_noload)
    [fn, fp] = uigetfile(fullfile(base_dir, '*_data.mat'), 'เลือกไฟล์ *_data.mat ของชุด No-load (Sign-Magnitude)');
    if isequal(fn, 0), error('ไม่ได้เลือกไฟล์ No-load'); end
    mat_noload = fullfile(fp, fn);
else
    [~, idx] = max([f_noload.datenum]);
    mat_noload = fullfile(f_noload(idx).folder, f_noload(idx).name);
end

fprintf('ใช้ไฟล์ Loaded  : %s\n', mat_load);
fprintf('ใช้ไฟล์ No-load : %s\n', mat_noload);

D_noload = load(mat_noload);
if isfield(D_noload, 'summary')
    T_noload = D_noload.summary;
elseif isfield(D_noload, 'summary_comp')
    % กรณีเปิดไฟล์เปรียบเทียบ จะดึงคอลัมน์ของ Sign-Magnitude มาสร้างตารางแทนอัตโนมัติ
    sc = D_noload.summary_comp;
    T_noload = table(repmat(2000, height(sc), 1), sc.Duty_pct, sc.SM_Speed_rad_s, sc.SM_Curr_A, ...
        'VariableNames', {'PWM_Freq_Hz', 'Duty_pct', 'ang_vel_mean', 'Current_A'});
else
    error('ไม่พบตารางข้อมูลในไฟล์ No-load กรุณาเลือกไฟล์ *_NoLoad_MasterSuite_data.mat');
end

% ค้นหาชื่อคอลัมน์ความเร็วและกระแสในตาราง No-load อัตโนมัติ
vnames = T_noload.Properties.VariableNames;
spd_idx = find(contains(lower(vnames), {'speed', 'omega', 'vel'}) & ~contains(lower(vnames), {'rpm', 'std'}), 1);
if isempty(spd_idx)
    rpm_idx = find(contains(lower(vnames), 'rpm') & ~contains(lower(vnames), 'std'), 1);
    if isempty(rpm_idx), error('ไม่พบคอลัมน์ความเร็วในไฟล์ No-load'); end
    T_noload.Omega_rads = T_noload.(vnames{rpm_idx}) * (2*pi/60);
    spd_col = 'Omega_rads';
else
    spd_col = vnames{spd_idx};
end

cur_idx = find(contains(lower(vnames), 'curr') & ~contains(lower(vnames), {'std', 'raw', 'ripple'}), 1);
cur_col = vnames{cur_idx};

% 3. กรองข้อมูลที่ 100% Duty (12 V)
if ~isempty(target_freq) && ismember('PWM_Freq_Hz', vnames)
    sub_L100  = T_load(T_load.Duty_pct == 100 & T_load.PWM_Freq_Hz == target_freq, :);
    sub_NL100 = T_noload(T_noload.Duty_pct == 100 & T_noload.PWM_Freq_Hz == target_freq, :);
else
    sub_L100  = T_load(T_load.Duty_pct == 100, :);
    sub_NL100 = T_noload(T_noload.Duty_pct == 100, :);
end

tau_stall = mean(sub_L100.Torque_Nm);       % N*m
I_stall   = mean(sub_L100.Current_A);       % A
omega_0   = abs(mean(sub_NL100.(spd_col))); % rad/s
I_0       = abs(mean(sub_NL100.(cur_col))); % A

% 4. คำนวณค่าคงที่มอเตอร์ (Kt, Ke, Ra)
I_all   = [I_0; T_load.Current_A];
tau_all = [0;   T_load.Torque_Nm];
p_kt    = polyfit(I_all, tau_all, 1);
Kt      = p_kt(1);                          % N*m/A
R2_kt   = 1 - sum((tau_all - polyval(p_kt, I_all)).^2) / sum((tau_all - mean(tau_all)).^2);

Ra = V_supply / I_stall;                    % Ohm
Ke = (V_supply - I_0 * Ra) / omega_0;       % V/(rad/s)

% 5. สร้างเส้นโค้ง Motor Characteristic Curves (0 ถึง tau_stall)
tau_vec   = linspace(0, tau_stall, 200);                     % N*m
omega_vec = omega_0 * (1 - tau_vec / tau_stall);           % rad/s
I_vec     = I_0 + ((I_stall - I_0) / tau_stall) * tau_vec; % A
Pout_vec  = tau_vec .* omega_vec;                          % W
Pin_vec   = V_supply .* I_vec;                             % W
eff_vec   = (Pout_vec ./ Pin_vec) * 100;                   % %

[P_max, idx_pmax]   = max(Pout_vec);
[eff_max, idx_emax] = max(eff_vec);

fprintf('\n================ DC MOTOR PARAMETERS (12 V) ================\n');
fprintf('No-load Speed (omega_0)  : %.2f rad/s (%.1f RPM)\n', omega_0, omega_0*60/(2*pi));
fprintf('No-load Current (I_0)    : %.3f A\n', I_0);
fprintf('Stall Torque (tau_stall) : %.4f N*m (%.2f mN*m)\n', tau_stall, tau_stall*1000);
fprintf('Stall Current (I_stall)  : %.3f A\n', I_stall);
fprintf('------------------------------------------------------------\n');
fprintf('Torque Constant (Kt)     : %.4f N*m/A (R^2 = %.4f)\n', Kt, R2_kt);
fprintf('Back-EMF Constant (Ke)   : %.4f V/(rad/s)\n', Ke);
fprintf('Armature Resistance (Ra) : %.3f Ohm\n', Ra);
fprintf('Max Output Power (P_max) : %.2f W  @ tau = %.1f mN*m\n', P_max, tau_vec(idx_pmax)*1000);
fprintf('Max Efficiency (eta_max) : %.1f %%  @ tau = %.1f mN*m\n', eff_max, tau_vec(idx_emax)*1000);
fprintf('============================================================\n');

% 6. พล็อตกราฟ 2 ส่วน: (ซ้าย) หาค่า Kt และ (ขวา) Motor Characteristic Curves
set(0, 'DefaultAxesFontName', 'Arial', 'DefaultAxesFontSize', 11);
fig = figure('Name', 'DC Motor Characteristic Curves', 'Color', 'w', 'Position', [70, 70, 1300, 560]);
tlo = tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo, sprintf('DC Motor Characterization (V = %.0f V | K_t = %.4f N\\cdotm/A | K_e = %.4f V\\cdots/rad)', ...
    V_supply, Kt, Ke), 'FontSize', 14, 'FontWeight', 'bold');

ax1 = nexttile; hold on; grid on; box on;
plot(T_load.Current_A, T_load.Torque_mNm, 'o', 'Color', [0 0.45 0.74], ...
    'MarkerFaceColor', [0 0.45 0.74], 'DisplayName', 'Measured Stall Data');
plot(I_0, 0, 's', 'Color', [0.47 0.67 0.19], 'MarkerFaceColor', [0.47 0.67 0.19], ...
    'MarkerSize', 8, 'DisplayName', sprintf('No-load (I_0 = %.2f A)', I_0));
i_line = linspace(0, max(I_all)*1.05, 100);
plot(i_line, polyval(p_kt, i_line)*1000, '--k', 'LineWidth', 1.6, ...
    'DisplayName', sprintf('Linear Fit: K_t = %.4f N\\cdotm/A (R^2=%.4f)', Kt, R2_kt));
xlabel('Armature Current I (A)', 'FontWeight', 'bold');
ylabel('Torque \tau (mN\cdotm)', 'FontWeight', 'bold');
title('A. Torque Constant (K_t) Determination', 'FontWeight', 'bold');
legend('Location', 'northwest');

ax2 = nexttile; hold on; grid on; box on;
tau_mNm = tau_vec * 1000;

p1 = plot(tau_mNm, (omega_vec / omega_0)*100, '-', 'LineWidth', 2.0, 'Color', [0.00 0.45 0.74], ...
    'DisplayName', sprintf('Speed \\omega (Max: %.1f rad/s)', omega_0));
p2 = plot(tau_mNm, (I_vec / I_stall)*100, '-', 'LineWidth', 2.0, 'Color', [0.85 0.33 0.10], ...
    'DisplayName', sprintf('Current I (Stall: %.2f A)', I_stall));
p3 = plot(tau_mNm, (Pout_vec / P_max)*100, '-', 'LineWidth', 2.0, 'Color', [0.93 0.69 0.13], ...
    'DisplayName', sprintf('Output Power P_{out} (Max: %.2f W)', P_max));
p4 = plot(tau_mNm, eff_vec, '-', 'LineWidth', 2.0, 'Color', [0.47 0.67 0.19], ...
    'DisplayName', sprintf('Efficiency \\eta (Max: %.1f%%)', eff_max));

plot(tau_mNm(idx_pmax), 100, 'ko', 'MarkerFaceColor', [0.93 0.69 0.13], 'HandleVisibility', 'off');
plot(tau_mNm(idx_emax), eff_max, 'ko', 'MarkerFaceColor', [0.47 0.67 0.19], 'HandleVisibility', 'off');

xlabel('Torque \tau (mN\cdotm)', 'FontWeight', 'bold');
ylabel('Percentage of Maximum Value / Efficiency (%)', 'FontWeight', 'bold');
title('B. DC Motor Characteristic Curves (12 V, 100% Duty)', 'FontWeight', 'bold');
xlim([0 max(tau_mNm)*1.05]);
ylim([0 110]);
legend([p1 p2 p3 p4], 'Location', 'east');

out_dir = fileparts(mat_load);
exportgraphics(fig, fullfile(out_dir, 'DC_Motor_Characteristics.png'), 'Resolution', 300);
fprintf('บันทึกกราฟเรียบร้อยที่: %s\n', fullfile(out_dir, 'DC_Motor_Characteristics.png'));