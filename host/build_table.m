%% Build the 9x31x26x26 co-state table that fits the STM32G474RE flash
% BUILD_TABLE samples the trained DA-PMP network on the 2%-rule grid and stores
% it in the 16-bit deployment format (one scale and offset), next to the paper's
% 13x48x34x34 table. The paper's table (1.44 MB) exceeds the 512 KB flash; this
% one is 377 kB. Both tables are then scored against the network on the same
% random off-grid points, with errors expressed as a fraction of the peak
% co-state magnitude over those points.
%
% Writes host/artifacts/lut_da_9x31x26x26.mat and results/phase1/table_error.txt.

clear; clc;
[params, paths] = setup_paths();
controller = load(fullfile(paths.artifacts, 'controller_da.mat'));
paper_table = load(fullfile(paths.artifacts, 'lut_da.mat'));

%% 1. Sample the network on the compact grid
g.SOC_LiB = linspace(0.1, 0.9, 9);
g.SOC_SC  = linspace(0.05, 1, 31);
g.T_LiB   = linspace(25, 60, 26);
g.f       = linspace(-5, 30, 26);    % Forecast axis [kW].
[lut, report] = build_costate_lut.build(controller.net, controller.norm_inputs, ...
    controller.norm_targets, g, 'int16');
grid = lut.grid; %#ok<NASGU>  Saved with the same fields as lut_da.mat.
LUT_lambda_SC = lut.LUT_lambda_SC; LUT_scale_SC = lut.LUT_scale_SC; %#ok<NASGU>
LUT_offset_SC = lut.LUT_offset_SC; %#ok<NASGU>
table_file = fullfile(paths.artifacts, 'lut_da_9x31x26x26.mat');
save(table_file, 'grid', 'LUT_lambda_SC', 'LUT_scale_SC', 'LUT_offset_SC');
fprintf('Saved %s: %d nodes, %d bytes, shape check %s.\n', table_file, ...
    report.n_points, report.bytes_SC, string(report.sc_pass));

%% 2. Score both tables against the network on the same off-grid points
rng(20261019);
n_points = 2e5;
lo = [0.1; 0.05; 25; -5];
hi = [0.9; 1; 60; 30];
points = lo + (hi - lo) .* rand(4, n_points);
lambda_net = build_costate_lut.predict(controller.net, controller.norm_inputs, ...
    controller.norm_targets, points);
peak = max(abs(lambda_net));
tables = {'13x48x34x34 (paper)', paper_table; '9x31x26x26 (board)', lut};
rows = zeros(size(tables, 1), 6);
for i = 1:size(tables, 1)
    t = tables{i, 2};
    a = {t.grid.SOC_LiB, t.grid.SOC_SC, t.grid.T_LiB, t.grid.f};
    F = griddedInterpolant(a, build_costate_lut.dequantize(t), 'linear', 'nearest');
    err = F(points(1,:), points(2,:), points(3,:), points(4,:)) - lambda_net;
    nodes = numel(t.LUT_lambda_SC);
    rows(i,:) = [nodes, 2*nodes, 100*sqrt(mean(err.^2))/peak, ...
        100*max(abs(err))/peak, 100*prctile(abs(err), 99.9)/peak, 100*t.LUT_scale_SC/peak];
end

%% 3. Report
out_dir = fullfile(paths.results, 'phase1');
if ~isfolder(out_dir), mkdir(out_dir); end
fid = fopen(fullfile(out_dir, 'table_error.txt'), 'w');
header = sprintf(['Table error against the network, %d uniform random points in the ' ...
    'deployment box (seed 20261019).\nPercentages are of the peak |lambda_SC| over ' ...
    'those points (%.4g).\n\n'], n_points, peak);
line_fmt = '%-22s %8d %9d  %8.4f  %8.4f  %10.4f  %8.5f\n';
titles = sprintf('%-22s %8s %9s  %8s  %8s  %10s  %8s\n', 'Table', 'Nodes', 'Bytes', ...
    'RMSE %', 'Max %', 'P99.9 %', 'Step %');
for target = [1, fid]
    fprintf(target, '%s%s', header, titles);
    for i = 1:size(tables, 1)
        fprintf(target, line_fmt, tables{i, 1}, rows(i,:));
    end
end
fclose(fid);
