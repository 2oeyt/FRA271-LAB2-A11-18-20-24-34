%% ========================================================================
%  SECTION 1: ตั้งค่าเริ่มต้น ระบบความปลอดภัย และเวลาพักมอเตอร์
% =========================================================================
clear; clc; close all;

warning('off', 'Simulink:blocks:ParameterPrecisionLoss');
warning('off', 'Simulink:Engine:ParameterPrecisionLoss');
warning('off', 'RTW:targetRegistry:hwDeviceRegistryRemoved');

% --- 1.1 พารามิเตอร์หลักและเวลาพัก ---
baseDir          = 'D:\work\RMXLAB2_Actuator\AI\StepperMotor';
modelName        = 'MotorXploer';     % ชื่อไฟล์ Simulink (ไม่ต้องมี .slx)
stepsPerRev      = 200;               % 200 steps/rev สำหรับ Step Angle 1.8 องศา
numTrials        = 3;                 % จำนวนรอบทำซ้ำต่อ 1 จุดทดลอง
resumeExp1       = true;              % true = ทำต่อจากข้อมูลเดิมที่เซฟไว้, false = เริ่มใหม่ทั้งหมด

restBetweenRuns  = 15.0;              % เวลาพักระหว่างรอบ/เปลี่ยนความถี่ (วินาที) [EN=1]
restBetweenModes = 45.0;              % เวลาพักระบายความร้อนเมื่อจบ 1 โหมด (วินาที) [EN=1]

% สร้างโฟลเดอร์ย่อยอัตโนมัติ
dirExp1 = fullfile(baseDir, 'Exp1_Microstep_Sweep');
dirExp2 = fullfile(baseDir, 'Exp2_Loss_Step');
dirExp3 = fullfile(baseDir, 'Exp3_Acceleration');
dirFig  = fullfile(baseDir, 'Figures');
cellfun(@(d) ~exist(d, 'dir') && mkdir(d), {baseDir, dirExp1, dirExp2, dirExp3, dirFig});

% --- 1.2 โหลดและตั้งค่า Simulink Model ---
if ~bdIsLoaded(modelName)
    load_system(modelName);
end

cleanupRateLimiter(modelName);

set_param(modelName, 'SolverType', 'Fixed-step', ...
                     'Solver', 'FixedStepDiscrete', ...
                     'FixedStep', '0.001', ...
                     'EnablePacing', 'on', ...
                     'PacingRate', 1, ...
                     'SignalLogging', 'on', ...
                     'SignalLoggingName', 'logsout', ...
                     'ReturnWorkspaceOutputs', 'on');

try
    set_param(modelName, 'ParameterPrecisionLossMsg', 'none');
catch
end

set_param([modelName '/EN'],  'Value', '1');
set_param([modelName '/DIR'], 'Value', '0');
set_param([modelName '/Stepper Frequency'], 'Value', '0');

cleanupObj = onCleanup(@() emergencyDisableStepper(modelName));

modes = {
    'Full_Step',  0, 0, 0,  1;
    'Half_Step',  1, 0, 0,  2;
    '1_4_Step',   0, 1, 0,  4;
    '1_8_Step',   1, 1, 0,  8;
    '1_16_Step',  0, 0, 1, 16;
    '1_32_Step',  1, 0, 1, 32
};

fprintf('>>> ตั้งค่าระบบเรียบร้อย (Safe Auto-Save + Auto-Resume)\n');
fprintf('>>> โฟลเดอร์ปลายทาง: %s\n\n', baseDir);

%% ========================================================================
%  SECTION 2: การทดลองที่ 1 - กวาดความถี่ในแต่ละโหมด Microstep (Auto-Sweep)
% =========================================================================
fprintf('================ เริ่มการทดลองที่ 1: Microstep & Frequency Sweep ================\n');

baseFreqs   = [50, 100, 200, 400, 600, 800];
runTimeExp1 = 4.5;

exp1MatFile = fullfile(dirExp1, 'Exp1_Data.mat');
exp1CsvFile = fullfile(dirExp1, 'Exp1_Summary.csv');

if resumeExp1 && exist(exp1MatFile, 'file')
    loadedData  = load(exp1MatFile);
    exp1Summary = loadedData.exp1Summary;
    exp1RawData = loadedData.exp1RawData;
    fprintf('>>> โหลดข้อมูลเดิมสำเร็จ (%d แถว) ระบบจะข้ามจุดที่รันไปแล้วอัตโนมัติ\n', height(exp1Summary));
else
    exp1Summary = [];
    exp1RawData = struct();
end

for m = 1:size(modes, 1)
    modeName = modes{m, 1};
    m0 = modes{m, 2}; m1 = modes{m, 3}; m2 = modes{m, 4};
    divisor = modes{m, 5};
    freqList = baseFreqs * divisor;
    
    set_param([modelName '/M0'], 'Value', num2str(m0));
    set_param([modelName '/M1'], 'Value', num2str(m1));
    set_param([modelName '/M2'], 'Value', num2str(m2));
    
    fprintf('\n--- โหมด: %s (M0=%d, M1=%d, M2=%d | 1/%d Step) ---\n', modeName, m0, m1, m2, divisor);
    didRunNewPoint = false;
    
    for fIdx = 1:length(freqList)
        freq = freqList(fIdx);
        
        if ~isempty(exp1Summary) && any(strcmp(exp1Summary.Mode, modeName) & exp1Summary.Frequency_Hz == freq)
            fprintf('  [%s] Freq = %5d Hz ... [ข้าม - มีข้อมูลบันทึกแล้ว]\n', modeName, freq);
            continue;
        end
        
        didRunNewPoint = true;
        rpmTheory = (freq * 60) / (stepsPerRev * divisor);
        rpmTrials = zeros(1, numTrials);
        
        for tr = 1:numTrials
            fprintf('  [%s] Freq = %5d Hz | รอบที่ %d/%d ... ', modeName, freq, tr, numTrials);
            
            set_param([modelName '/Stepper Frequency'], 'Value', num2str(freq));
            set_param([modelName '/EN'], 'Value', '0');
            simOut = runSimSafe(modelName, runTimeExp1);
            
            disableStepperPulse(modelName);
            
            [t, omega] = extractSpeedSignal(simOut);
            rpmVec = abs(omega) * (60 / (2*pi));
            steadyIdx = (t >= 2.0) & (t <= (runTimeExp1 - 0.2));
            if ~any(steadyIdx), steadyIdx = max(1, round(length(rpmVec)*0.5)):length(rpmVec); end
            rpmTrials(tr) = mean(rpmVec(steadyIdx));
            
            fieldKey = sprintf('M_%s_F%d_T%d', modeName, freq, tr);
            exp1RawData.(fieldKey).time  = t;
            exp1RawData.(fieldKey).rpm   = rpmVec;
            exp1RawData.(fieldKey).omega = omega;
            
            safeSaveMat(exp1MatFile, struct('exp1Summary', exp1Summary, 'exp1RawData', exp1RawData));
            
            fprintf('ได้ความเร็ว = %.2f RPM (ทฤษฎี = %.2f RPM) [Saved] | พัก %.0fs\n', ...
                rpmTrials(tr), rpmTheory, restBetweenRuns);
            pause(restBetweenRuns);
        end
        
        trialCols = nan(1, 3);
        trialCols(1:numTrials) = rpmTrials;
        row = table({modeName}, divisor, freq, rpmTheory, mean(rpmTrials), std(rpmTrials), ...
            trialCols(1), trialCols(2), trialCols(3), ...
            'VariableNames', {'Mode', 'Divisor', 'Frequency_Hz', 'RPM_Theory', ...
            'RPM_Mean', 'RPM_SD', 'Trial1_RPM', 'Trial2_RPM', 'Trial3_RPM'});
        exp1Summary = [exp1Summary; row]; %#ok<AGROW>
        
        safeWriteTable(exp1Summary, exp1CsvFile);
        safeSaveMat(exp1MatFile, struct('exp1Summary', exp1Summary, 'exp1RawData', exp1RawData));
    end
    
    if didRunNewPoint && m < size(modes, 1)
        fprintf('>>> พักระบายความร้อนมอเตอร์ %.0f วินาที ก่อนเปลี่ยนโหมดถัดไป...\n', restBetweenModes);
        pause(restBetweenModes);
    end
end

% --- พล็อตกราฟ Exp 1 ---
fig1 = figure('Color', 'w', 'Position', [80, 80, 900, 560]);
hold on;
colors = lines(size(modes, 1));
markers = {'o', 's', '^', 'd', 'v', 'p'};

for m = 1:size(modes, 1)
    modeName = modes{m, 1};
    subTbl = exp1Summary(strcmp(exp1Summary.Mode, modeName), :);
    if ~isempty(subTbl)
        plot(subTbl.Frequency_Hz, subTbl.RPM_Theory, '--', 'Color', colors(m,:), 'LineWidth', 1.2, 'HandleVisibility', 'off');
        errorbar(subTbl.Frequency_Hz, subTbl.RPM_Mean, subTbl.RPM_SD, ...
            ['-' markers{m}], 'Color', colors(m,:), 'MarkerFaceColor', colors(m,:), ...
            'LineWidth', 1.6, 'MarkerSize', 6, 'DisplayName', strrep(modeName, '_', ' '));
    end
end

xlabel('Stepper Pulse Frequency (Hz)', 'FontWeight', 'bold', 'FontSize', 11);
ylabel('Motor Speed (RPM)', 'FontWeight', 'bold', 'FontSize', 11);
title('Stepper Motor Speed vs. Pulse Frequency (Measured vs. Theory)', 'FontSize', 12);
legend('Location', 'northwest', 'Box', 'on');
grid on; grid minor; box on;
set(gca, 'Layer', 'top');
saveas(fig1, fullfile(dirFig, 'Fig1_Speed_vs_Frequency_AllModes.png'));
savefig(fig1, fullfile(dirFig, 'Fig1_Speed_vs_Frequency_AllModes.fig'));

%% ========================================================================
%  SECTION 3: การทดลองที่ 2 - หาจุดเกิด Loss Step (Pull-in Frequency)
% =========================================================================
fprintf('\n================ เริ่มการทดลองที่ 2: ค้นหาจุดเกิด Loss Step ================\n');

testModesExp2 = [1, 2, 3, 4];
runTimeExp2   = 3.5;

exp2Summary = [];
pullInTable = [];

for idx = 1:length(testModesExp2)
    m = testModesExp2(idx);
    modeName = modes{m, 1};
    m0 = modes{m, 2}; m1 = modes{m, 3}; m2 = modes{m, 4};
    divisor = modes{m, 5};
    
    set_param([modelName '/M0'], 'Value', num2str(m0));
    set_param([modelName '/M1'], 'Value', num2str(m1));
    set_param([modelName '/M2'], 'Value', num2str(m2));
    
    sweepFreqs = (400 : 200 : 2400) * divisor;
    maxValidFreq = 0;
    
    fprintf('\n--- ค้นหา Pull-in Frequency โหมด %s ---\n', modeName);
    for fIdx = 1:length(sweepFreqs)
        freq = sweepFreqs(fIdx);
        rpmTheory = (freq * 60) / (stepsPerRev * divisor);
        rpmTrials = zeros(1, numTrials);
        
        for tr = 1:numTrials
            set_param([modelName '/Stepper Frequency'], 'Value', num2str(freq));
            set_param([modelName '/EN'], 'Value', '0');
            simOut = runSimSafe(modelName, runTimeExp2);
            disableStepperPulse(modelName);
            
            [t, omega] = extractSpeedSignal(simOut);
            rpmVec = abs(omega) * (60 / (2*pi));
            steadyIdx = (t >= 1.8) & (t <= (runTimeExp2 - 0.2));
            if ~any(steadyIdx), steadyIdx = max(1, round(length(rpmVec)*0.5)):length(rpmVec); end
            rpmTrials(tr) = mean(rpmVec(steadyIdx));
            pause(restBetweenRuns);
        end
        
        rpmMean = mean(rpmTrials);
        isLost = rpmMean < (0.85 * rpmTheory);
        
        fprintf('  Freq = %5d Hz | Measured = %6.2f RPM | Theory = %6.2f RPM | Loss Step: %d [Saved]\n', ...
            freq, rpmMean, rpmTheory, isLost);
        
        row = table({modeName}, divisor, freq, rpmTheory, rpmMean, std(rpmTrials), isLost, ...
            'VariableNames', {'Mode', 'Divisor', 'Frequency_Hz', 'RPM_Theory', ...
            'RPM_Mean', 'RPM_SD', 'Is_Loss_Step'});
        exp2Summary = [exp2Summary; row]; %#ok<AGROW>
        
        safeWriteTable(exp2Summary, fullfile(dirExp2, 'Exp2_LossStep_Sweep.csv'));
        safeSaveMat(fullfile(dirExp2, 'Exp2_LossStep_Data.mat'), struct('exp2Summary', exp2Summary, 'pullInTable', pullInTable));
        
        if ~isLost
            maxValidFreq = freq;
        else
            fprintf('  >>> ตรวจพบ Loss Step! ความถี่ Pull-in สูงสุดของ %s คือ %d Hz\n', modeName, maxValidFreq);
            break;
        end
    end
    
    pullInTable = [pullInTable; table({modeName}, maxValidFreq, ...
        'VariableNames', {'Mode', 'Pull_In_Frequency_Hz'})]; %#ok<AGROW>
    safeWriteTable(pullInTable, fullfile(dirExp2, 'Exp2_PullIn_Summary.csv'));
    safeSaveMat(fullfile(dirExp2, 'Exp2_LossStep_Data.mat'), struct('exp2Summary', exp2Summary, 'pullInTable', pullInTable));
    
    if idx < length(testModesExp2)
        fprintf('>>> พักระบายความร้อนมอเตอร์ %.0f วินาที...\n', restBetweenModes);
        pause(restBetweenModes);
    end
end

% --- พล็อตกราฟ Exp 2 ---
fig2 = figure('Color', 'w', 'Position', [100, 100, 900, 520]);
hold on;
for idx = 1:length(testModesExp2)
    modeName = modes{testModesExp2(idx), 1};
    subTbl = exp2Summary(strcmp(exp2Summary.Mode, modeName), :);
    if ~isempty(subTbl)
        plot(subTbl.Frequency_Hz, subTbl.RPM_Theory, '--', 'Color', colors(idx,:), 'LineWidth', 1.1, 'HandleVisibility', 'off');
        errorbar(subTbl.Frequency_Hz, subTbl.RPM_Mean, subTbl.RPM_SD, '-o', ...
            'Color', colors(idx,:), 'MarkerFaceColor', colors(idx,:), ...
            'LineWidth', 1.6, 'DisplayName', strrep(modeName, '_', ' '));
    end
end
xlabel('Stepper Pulse Frequency (Hz)', 'FontWeight', 'bold', 'FontSize', 11);
ylabel('Motor Speed (RPM)', 'FontWeight', 'bold', 'FontSize', 11);
title('Loss Step Behavior: Sudden Drop in Speed Beyond Pull-in Frequency', 'FontSize', 12);
legend('Location', 'northwest');
grid on; grid minor; box on;
set(gca, 'Layer', 'top');
saveas(fig2, fullfile(dirFig, 'Fig2_Loss_Step_DropOff.png'));
savefig(fig2, fullfile(dirFig, 'Fig2_Loss_Step_DropOff.fig'));

%% ========================================================================
%  SECTION 4: การทดลองที่ 3 - ผลของ Linear Acceleration ต่อการลด Loss Step
% =========================================================================
fprintf('\n================ เริ่มการทดลองที่ 3: Acceleration vs. Loss Step ================\n');

set_param([modelName '/M0'], 'Value', '0');
set_param([modelName '/M1'], 'Value', '0');
set_param([modelName '/M2'], 'Value', '0');

if ~isempty(pullInTable) && pullInTable.Pull_In_Frequency_Hz(1) > 0
    targetHighFreq = round(pullInTable.Pull_In_Frequency_Hz(1) * 1.5);
else
    targetHighFreq = 1400;
end
fprintf('>>> ทดสอบเร่งความเร็วในโหมด Full Step ไปที่เป้าหมาย %d Hz\n', targetHighFreq);

accelCases = {
    'No_Accel_Step',    inf;
    'High_Accel_3000',  3000;
    'Med_Accel_1000',   1000;
    'Low_Accel_400',    400
};

runTimeExp3 = 7.0;
exp3Data    = struct();

limiterPath = [modelName '/Auto_Rate_Limiter'];
pc = get_param([modelName '/Stepper Frequency'], 'PortConnectivity');
dstBlkName = strrep(get_param(pc(1).DstBlock(1), 'Name'), '/', '//');
dstPortNum = pc(1).DstPort(1) + 1;

try
    delete_line(modelName, 'Stepper Frequency/1', [dstBlkName '/' num2str(dstPortNum)]);
    add_block('simulink/Discontinuities/Rate Limiter', limiterPath, ...
              'Position', [280, 295, 310, 325], 'FallingSlewLimit', '-1e6');
    add_line(modelName, 'Stepper Frequency/1', 'Auto_Rate_Limiter/1');
    add_line(modelName, 'Auto_Rate_Limiter/1', [dstBlkName '/' num2str(dstPortNum)]);

    for c = 1:size(accelCases, 1)
        caseName = accelCases{c, 1};
        slewRate = accelCases{c, 2};
        set_param(limiterPath, 'RisingSlewLimit', num2str(slewRate));
        
        for tr = 1:numTrials
            fprintf('  [%s | Slew = %g Hz/s] รอบที่ %d/%d ... ', caseName, slewRate, tr, numTrials);
            
            set_param([modelName '/Stepper Frequency'], 'Value', num2str(targetHighFreq));
            set_param([modelName '/EN'], 'Value', '0');
            simOut = runSimSafe(modelName, runTimeExp3);
            disableStepperPulse(modelName);
            
            [t, omega] = extractSpeedSignal(simOut);
            rpmVec = abs(omega) * (60 / (2*pi));
            
            exp3Data.(caseName)(tr).time = t;
            exp3Data.(caseName)(tr).rpm  = rpmVec;
            
            safeSaveMat(fullfile(dirExp3, 'Exp3_Acceleration_Data.mat'), ...
                struct('exp3Data', exp3Data, 'targetHighFreq', targetHighFreq, 'accelCases', {accelCases}));
            
            tailIdx = max(1, length(rpmVec)-200):length(rpmVec);
            fprintf('ความเร็วปลายทาง = %.2f RPM [Saved] | พัก %.0fs\n', ...
                mean(rpmVec(tailIdx)), restBetweenRuns);
            pause(restBetweenRuns);
        end
    end
catch ME
    warning('เกิดข้อผิดพลาดระหว่างรัน Exp 3: %s', ME.message);
end

cleanupRateLimiter(modelName);

% --- พล็อตกราฟ Exp 3 ---
fig3 = figure('Color', 'w', 'Position', [120, 120, 900, 520]);
hold on;
rpmTargetTheory = (targetHighFreq * 60) / stepsPerRev;
yline(rpmTargetTheory, 'k--', 'LineWidth', 1.4, 'DisplayName', sprintf('Target Speed (%.0f RPM)', rpmTargetTheory));

cMap3 = lines(size(accelCases, 1));
for c = 1:size(accelCases, 1)
    caseName = accelCases{c, 1};
    if isfield(exp3Data, caseName)
        tPlot   = exp3Data.(caseName)(1).time;
        rpmPlot = exp3Data.(caseName)(1).rpm;
        plot(tPlot, rpmPlot, 'Color', cMap3(c,:), 'LineWidth', 1.8, ...
             'DisplayName', strrep(caseName, '_', ' '));
    end
end

xlabel('Time (s)', 'FontWeight', 'bold', 'FontSize', 11);
ylabel('Motor Speed (RPM)', 'FontWeight', 'bold', 'FontSize', 11);
title(sprintf('Effect of Linear Acceleration on Loss Step (Target: %d Hz)', targetHighFreq), 'FontSize', 12);
legend('Location', 'southeast');
grid on; grid minor; box on;
set(gca, 'Layer', 'top');
saveas(fig3, fullfile(dirFig, 'Fig3_Acceleration_vs_LossStep.png'));
savefig(fig3, fullfile(dirFig, 'Fig3_Acceleration_vs_LossStep.fig'));

fprintf('\n>>> เสร็จสิ้นการทดลองทั้งหมด! ตรวจสอบไฟล์และกราฟได้ที่ %s\n', baseDir);

%% ========================================================================
%  LOCAL HELPER FUNCTIONS (ป้องกัน Error ไฟล์ล็อกและกู้คืนสายอัตโนมัติ)
% =========================================================================
function simOut = runSimSafe(modelName, stopTime)
    try
        simOut = sim(modelName, 'StopTime', num2str(stopTime));
    catch
        pause(1.0);
        simOut = sim(modelName, 'StopTime', num2str(stopTime));
    end
end

function safeWriteTable(tbl, filePath)
    % ลองเขียนไฟล์ซ้ำ 3 ครั้งหาก Windows/Antivirus ล็อกชั่วคราว และเซฟไฟล์สำรองแทนหากเปิดค้างใน Excel
    for attempt = 1:3
        try
            writetable(tbl, filePath);
            return;
        catch
            pause(0.5);
        end
    end
    [folder, name, ext] = fileparts(filePath);
    backupFile = fullfile(folder, sprintf('%s_backup_%s%s', name, datestr(now, 'HHMMSS'), ext));
    writetable(tbl, backupFile);
    fprintf('\n[Notice] ไฟล์หลักถูกเปิดใช้งานอยู่ บันทึกสำรองที่ %s แทนแล้ว\n', backupFile);
end

function safeSaveMat(filePath, dataStruct)
    % เซฟผ่านไฟล์ชั่วคราวแล้วค่อยย้ายทับ ป้องกันไฟล์เสียหายหรือชนกับการเปิดดูใน MATLAB
    [folder, name, ~] = fileparts(filePath);
    tmpFile = fullfile(folder, [name '_tmp.mat']);
    for attempt = 1:3
        try
            save(tmpFile, '-struct', 'dataStruct');
            movefile(tmpFile, filePath, 'f');
            return;
        catch
            pause(0.5);
        end
    end
    backupFile = fullfile(folder, sprintf('%s_backup_%s.mat', name, datestr(now, 'HHMMSS')));
    save(backupFile, '-struct', 'dataStruct');
end

function disableStepperPulse(modelName)
    set_param([modelName '/EN'], 'Value', '1');
    set_param([modelName '/Stepper Frequency'], 'Value', '0');
    try
        sim(modelName, 'StopTime', '0.15');
    catch
    end
end

function emergencyDisableStepper(modelName)
    try
        if bdIsLoaded(modelName)
            set_param(modelName, 'SimulationCommand', 'stop');
            cleanupRateLimiter(modelName);
            set_param([modelName '/EN'], 'Value', '1');
            set_param([modelName '/Stepper Frequency'], 'Value', '0');
            sim(modelName, 'StopTime', '0.15');
            fprintf('\n[Safety] สั่ง EN=1 ตัดกระแส Stepper Motor เรียบร้อยแล้ว\n');
        end
    catch
    end
end

function cleanupRateLimiter(modelName)
    limiterPath = [modelName '/Auto_Rate_Limiter'];
    if getSimulinkBlockHandle(limiterPath) ~= -1
        pcLim = get_param(limiterPath, 'PortConnectivity');
        if ~isempty(pcLim(2).DstBlock)
            dstName = strrep(get_param(pcLim(2).DstBlock(1), 'Name'), '/', '//');
            dstPort = pcLim(2).DstPort(1) + 1;
            delete_line(modelName, 'Auto_Rate_Limiter/1', [dstName '/' num2str(dstPort)]);
            delete_line(modelName, 'Stepper Frequency/1', 'Auto_Rate_Limiter/1');
            delete_block(limiterPath);
            add_line(modelName, 'Stepper Frequency/1', [dstName '/' num2str(dstPort)]);
        else
            delete_block(limiterPath);
        end
    end
end

function [t, omega] = extractSpeedSignal(simOut)
    rawObj = [];
    if (ismember('simout2', who(simOut)) || isprop(simOut, 'simout2')) && ~isempty(simOut.simout2)
        rawObj = simOut.simout2;
    elseif evalin('base', 'exist(''out'', ''var'') && isprop(out, ''simout2'')')
        rawObj = evalin('base', 'out.simout2');
    end

    if ~isempty(rawObj)
        if isa(rawObj, 'timeseries')
            t = rawObj.Time;
            omega = squeeze(rawObj.Data);
            return;
        elseif isstruct(rawObj) && isfield(rawObj, 'signals')
            t = rawObj.time;
            omega = squeeze(rawObj.signals.values);
            return;
        elseif isnumeric(rawObj)
            omega = squeeze(rawObj);
            t = (0:length(omega)-1)' * 0.001;
            return;
        end
    end

    if (ismember('logsout', who(simOut)) || isprop(simOut, 'logsout')) && ~isempty(simOut.logsout)
        logs = simOut.logsout;
        sig = logs.getElement(1).Values;
        t = sig.Time;
        omega = movmean(squeeze(sig.Data), 50);
    else
        error('ไม่พบข้อมูล simout2 หรือ logsout กรุณาตรวจสอบบล็อก To Workspace (out.simout2)');
    end
end