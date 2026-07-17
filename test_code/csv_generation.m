clc;

if exist('pmsm_vq', 'var') && ...
        exist('pmsm_iq', 'var') && ...
        exist('pmsm_speed', 'var')

    vqSignal = pmsm_vq;
    iqSignal = pmsm_iq;
    speedSignal = pmsm_speed;

elseif exist('out', 'var')

    try
        vqSignal = out.get('pmsm_vq');
        iqSignal = out.get('pmsm_iq');
        speedSignal = out.get('pmsm_speed');
    catch
        error(['无法从 out 中读取 pmsm_vq、pmsm_iq 和 ', ...
            'pmsm_speed，请检查三个"转到工作区"模块的变量名称']);
    end

else
    error('没有找到 PMSM 仿真输出，请先运行 Simulink 模型');
end

if ~isa(vqSignal, 'timeseries')
    error('pmsm_vq 不是 timeseries，请将保存格式设置为"时间序列"');
end

if ~isa(iqSignal, 'timeseries')
    error('pmsm_iq 不是 timeseries，请将保存格式设置为"时间序列"');
end

if ~isa(speedSignal, 'timeseries')
    error('pmsm_speed 不是 timeseries，请将保存格式设置为"时间序列"');
end

vqTime = vqSignal.Time(:);
vqData = squeeze(vqSignal.Data);
vqData = vqData(:);

iqTime = iqSignal.Time(:);
iqData = squeeze(iqSignal.Data);
iqData = iqData(:);

speedTime = speedSignal.Time(:);
speedData = squeeze(speedSignal.Data);
speedData = speedData(:);

[vqTime, vqIndex] = unique(vqTime, 'stable');
vqData = vqData(vqIndex);

[iqTime, iqIndex] = unique(iqTime, 'stable');
iqData = iqData(iqIndex);

[speedTime, speedIndex] = unique(speedTime, 'stable');
speedData = speedData(speedIndex);

time = unique([iqTime; speedTime]);
time = sort(time);

vq = interp1( ...
    vqTime, ...
    vqData, ...
    time, ...
    'previous', ...
    'extrap' ...
);

iq = interp1( ...
    iqTime, ...
    iqData, ...
    time, ...
    'linear', ...
    'extrap' ...
);

speed = interp1( ...
    speedTime, ...
    speedData, ...
    time, ...
    'linear', ...
    'extrap' ...
);

time = time(:);
vq = vq(:);
iq = iq(:);
speed = speed(:);

validRows = ...
    isfinite(time) & ...
    isfinite(vq) & ...
    isfinite(iq) & ...
    isfinite(speed);

time = time(validRows);
vq = vq(validRows);
iq = iq(validRows);
speed = speed(validRows);

resultTable = table( ...
    time, ...
    vq, ...
    iq, ...
    speed, ...
    'VariableNames', { ...
        'Time_s', ...
        'Vq_V', ...
        'Iq_A', ...
        'Speed_rad_s' ...
    } ...
);

outputFile = 'w2d5_pmsm_dq0_response.csv';

writetable(resultTable, outputFile);

disp(resultTable(1:min(10, height(resultTable)), :));

fprintf('\nCSV saved: %s\n', outputFile);
fprintf('Total samples: %d\n', height(resultTable));
fprintf('Start time: %.9f s\n', time(1));
fprintf('End time: %.9f s\n', time(end));
fprintf('Final Iq: %.9f A\n', iq(end));
fprintf('Final speed: %.9f rad/s\n', speed(end));