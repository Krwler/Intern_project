clear;
clc;
close all;

dataFolder = "D:\T\bin\intern\test_code";
summaryFile = fullfile(dataFolder, "week3_d2_pid_summary.csv");

if ~isfile(summaryFile)
    error("找不到CSV文件：%s", summaryFile);
end

data = readtable(summaryFile);

requiredColumns = [
    "kp"
    "ki"
    "overshoot_percent"
    "settling_time_s"
    "steady_state_error"
];

actualColumns = string(data.Properties.VariableNames);
missingColumns = setdiff(requiredColumns, actualColumns);

if ~isempty(missingColumns)
    error("CSV缺少以下列：%s", strjoin(missingColumns, ", "));
end

kpValues = sort(unique(data.kp));
kiValues = sort(unique(data.ki));

kpCount = length(kpValues);
kiCount = length(kiValues);

overshootMap = nan(kiCount, kpCount);
settlingTimeMap = nan(kiCount, kpCount);
steadyStateErrorMap = nan(kiCount, kpCount);

for row = 1:height(data)
    kpIndex = find(kpValues == data.kp(row), 1);
    kiIndex = find(kiValues == data.ki(row), 1);

    if isempty(kpIndex) || isempty(kiIndex)
        continue;
    end

    overshootMap(kiIndex, kpIndex) = data.overshoot_percent(row);
    settlingTimeMap(kiIndex, kpIndex) = data.settling_time_s(row);
    steadyStateErrorMap(kiIndex, kpIndex) = data.steady_state_error(row);
end

kpLabels = compose("%.3g", kpValues);
kiLabels = compose("%.3g", kiValues);

figure1 = figure;
heatmap1 = heatmap(kpLabels, kiLabels, overshootMap);
heatmap1.XLabel = "Kp";
heatmap1.YLabel = "Ki";
heatmap1.Title = "PID Overshoot (%)";
heatmap1.CellLabelFormat = "%.3f";

overshootImage = fullfile(dataFolder, "week3_d2_overshoot_heatmap_2.png");
exportgraphics(figure1, overshootImage, "Resolution", 300);

figure2 = figure;
heatmap2 = heatmap(kpLabels, kiLabels, settlingTimeMap);
heatmap2.XLabel = "Kp";
heatmap2.YLabel = "Ki";
heatmap2.Title = "PID Settling Time (s)";
heatmap2.CellLabelFormat = "%.3f";

settlingImage = fullfile(dataFolder, "week3_d2_settling_time_heatmap_2.png");
exportgraphics(figure2, settlingImage, "Resolution", 300);

figure3 = figure;
heatmap3 = heatmap(kpLabels, kiLabels, steadyStateErrorMap);
heatmap3.XLabel = "Kp";
heatmap3.YLabel = "Ki";
heatmap3.Title = "PID Steady-State Error (rad/s)";
heatmap3.CellLabelFormat = "%.4f";

errorImage = fullfile(dataFolder, "week3_d2_steady_state_error_heatmap_2.png");
exportgraphics(figure3, errorImage, "Resolution", 300);

validRows = ...
    isfinite(data.overshoot_percent) & ...
    isfinite(data.settling_time_s) & ...
    isfinite(data.steady_state_error);

validData = data(validRows, :);

if isempty(validData)
    error("CSV中没有完整有效的PID测试结果");
end

overshootScale = max(abs(validData.overshoot_percent));
settlingScale = max(abs(validData.settling_time_s));
errorScale = max(abs(validData.steady_state_error));

if overshootScale == 0
    overshootScale = 1;
end

if settlingScale == 0
    settlingScale = 1;
end

if errorScale == 0
    errorScale = 1;
end

score = ...
    abs(validData.overshoot_percent) ./ overshootScale + ...
    abs(validData.settling_time_s) ./ settlingScale + ...
    abs(validData.steady_state_error) ./ errorScale;

[bestScore, bestIndex] = min(score);

bestKp = validData.kp(bestIndex);
bestKi = validData.ki(bestIndex);

fprintf("\nW3D2 PID热力图生成完成\n");
fprintf("CSV文件：%s\n", summaryFile);
fprintf("有效参数组数：%d\n", height(validData));
fprintf("推荐参数：Kp = %.6f，Ki = %.6f\n", bestKp, bestKi);
fprintf("综合评分：%.6f\n", bestScore);
fprintf("超调量：%.6f %%\n", validData.overshoot_percent(bestIndex));
fprintf("调节时间：%.6f s\n", validData.settling_time_s(bestIndex));
fprintf("稳态误差：%.6f rad/s\n", validData.steady_state_error(bestIndex));

fprintf("\n图片已保存至：\n");
fprintf("%s\n", overshootImage);
fprintf("%s\n", settlingImage);
fprintf("%s\n", errorImage);