classdef (Abstract) build_costate_lut
%BUILD_COSTATE_LUT Neural surrogate evaluation, inverse scaling, and grid look-up table generation.
%   BUILD_COSTATE_LUT generates the 4D deployment grid, discretizes neural
%   network surrogate predictions into multilinear look-up tables (LUTs),
%   evaluates normalized predictions with inverse hyperbolic-sine unscaling,
%   and constructs query function handles for simulation.
%
%   Static Methods:
%     grid            - Dense 4D grid [SoC_LiB, SoC_SC, T_LiB, f] for model selection
%                       and the ablation tables
%     deployment_grid - Compact 4D grid of the deployed DA-PMP table
%     build           - Discretize network surrogate across grid into look-up tables
%     dequantize      - Return the lambda_SC table in double precision
%     predict         - Evaluate network surrogate and return physical co-states
%     handle          - Construct clamped @(x, f, k) query handle for online simulation

    methods (Static)
        function g = grid()
            %GRID Dense grid shared by model selection and the ablation tables.
            %   G = GRID() returns the axes of the dense co-state look-up tables:
            %   battery SoC, supercapacitor SoC, battery temperature [degC], and
            %   f, the rolling mean net DC-link power over the next 120 s [kW].
            %   Training.m scores candidate networks on this grid, and the S-PMP
            %   and DAT-PMP ablation tables use it. The deployed DA-PMP table uses
            %   DEPLOYMENT_GRID instead.
            g.SOC_LiB = linspace(0.1, 0.9, 11);
            g.SOC_SC  = linspace(0.05, 1, 111);
            g.T_LiB   = linspace(25, 60, 51);    % Covers the thermal-ceiling transition.
            g.f       = linspace(-5, 30, 21);    % Forecast axis [kW].
        end

        function g = deployment_grid()
            %DEPLOYMENT_GRID Compact grid of the deployed DA-PMP table.
            %   G = DEPLOYMENT_GRID() returns the same four axes with 13 x 48 x 34 x 34
            %   uniformly spaced nodes. Node counts are the smallest of a sweep of
            %   about 3600 uniform grids whose interpolation RMSE against the
            %   network is at most 1% of the network's own RMSE against the DP
            %   labels (2.18% of peak, so 0.022%), with a maximum error below 0.6%.
            %   Accuracy is most sensitive to the battery-SoC and forecast axes.
            g.SOC_LiB = linspace(0.1, 0.9, 13);
            g.SOC_SC  = linspace(0.05, 1, 48);
            g.T_LiB   = linspace(25, 60, 34);
            g.f       = linspace(-5, 30, 34);    % Forecast axis [kW].
        end

        function L = dequantize(lut)
            %DEQUANTIZE Return the lambda_SC table of a LUT struct in double precision.
            %   L = DEQUANTIZE(LUT) undoes the affine 16-bit storage of BUILD
            %   (value = scale*q + offset) and passes floating-point tables through.
            q = lut.LUT_lambda_SC;
            if isinteger(q)
                L = double(q) .* lut.LUT_scale_SC + lut.LUT_offset_SC;
            else
                L = double(q);
            end
        end

        function lambda = predict(net, norm_inputs, norm_targets, inputs)
            %PREDICT Evaluate the co-state network and return physical units.
            %   LAMBDA = PREDICT(NET, NORM_INPUTS, NORM_TARGETS, INPUTS) takes
            %   a controller artifact and 4-by-N inputs [SoC_LiB; SoC_SC; T_LiB; f].
            %   It returns one row for lambda_SC and a second row for lambda_T when present.
            %
            %   The network predicts standardized asinh(lambda/scale). This method
            %   standardizes inputs, undoes the target transform, and clamps to the
            %   labelled range because sinh amplifies extrapolation.
            y = predict(net, ((inputs - norm_inputs.mu) ./ norm_inputs.sigma)');
            if isa(y, 'dlarray'), y = extractdata(y); end
            lambda = double(y)' .* norm_targets.sigma + norm_targets.mu;
            if isfield(norm_targets, 'scale')
                lambda = norm_targets.scale .* sinh(lambda);
                lambda = min(max(lambda, norm_targets.range(:,1)), norm_targets.range(:,2));
            end
        end

        function fn = handle(controller)
            %HANDLE Learned co-states queried from network instead of LUT.
            %   FN = HANDLE(CONTROLLER) takes the controller artifact struct
            %   (net, norm_inputs, norm_targets) and returns a handle
            %       LAM = FN(X, F, K)
            %   giving lambda_SC and, when trained, lambda_T at state X = [SoC_LiB; SoC_SC; T]
            %   and forecast F [kW]. Inputs are clamped to the deployment grid.
            g = build_costate_lut.grid();
            lo = [g.SOC_LiB(1); g.SOC_SC(1); g.T_LiB(1); g.f(1)];
            hi = [g.SOC_LiB(end); g.SOC_SC(end); g.T_LiB(end); g.f(end)];
            fn = @(x, f, k) query_network(controller, min(max([x(:); f], lo), hi));

            function lam = query_network(ctrl, input_vec)
                lam = build_costate_lut.predict(ctrl.net, ctrl.norm_inputs, ...
                    ctrl.norm_targets, input_vec)';
            end
        end

        function [lut, report] = build(net, norm_inputs, norm_targets, g, precision)
            %BUILD Discretize a co-state network into grid look-up tables.
            %   [LUT, REPORT] = BUILD(NET, NORM_INPUTS, NORM_TARGETS, G, PRECISION)
            %   evaluates the neural network on the tensor grid G and returns
            %   interpolable N-D arrays LUT_lambda_SC and (optionally) LUT_lambda_T.
            %   PRECISION is 'double', 'single' or 'int16'. The int16 table stores
            %   lambda_SC as value = LUT_scale_SC*q + LUT_offset_SC with one scale and
            %   offset for the whole table; read it back with DEQUANTIZE.
            if nargin < 5 || isempty(precision), precision = 'double'; end
            [X1, X2, X3, X4] = ndgrid(g.SOC_LiB, g.SOC_SC, g.T_LiB, g.f);
            grid_size = size(X1);
            inputs = [X1(:), X2(:), X3(:), X4(:)]';

            t_start = tic;
            outputs = build_costate_lut.predict(net, norm_inputs, norm_targets, inputs);
            eval_time = toc(t_start);

            lut.grid = g;
            L_sc = reshape(outputs(1,:), grid_size);
            if strcmpi(precision, 'int16')
                lo = min(L_sc(:));  hi = max(L_sc(:));
                scale = max((hi - lo) / 65534, realmin);
                offset = (hi + lo) / 2;
                lut.LUT_lambda_SC = int16(round((L_sc - offset) / scale));
                lut.LUT_scale_SC = scale;
                lut.LUT_offset_SC = offset;
                report.quant_step = scale;
            else
                lut.LUT_lambda_SC = cast(L_sc, precision);
            end
            if size(outputs, 1) > 1
                lut.LUT_lambda_T = cast(reshape(outputs(2,:), grid_size), precision);
            end

            report.precision = precision;
            report.n_points = numel(X1);
            report.eval_time_s = eval_time;
            report.bytes_SC = numel(lut.LUT_lambda_SC) * bytes_per_element(precision);
            if isfield(lut, 'LUT_lambda_T')
                report.bytes_T = numel(lut.LUT_lambda_T) * bytes_per_element(precision);
            else
                report.bytes_T = 0;
            end
            report.bytes_total = report.bytes_SC + report.bytes_T;

            % Shape checks: lambda_SC must rise with SC charge; lambda_T must be nonnegative and rise with T.
            L_SC = build_costate_lut.dequantize(lut);
            range_SC = max(L_SC(:)) - min(L_SC(:));
            d_SC = diff(L_SC, 1, 2);
            report.sc_violation_frac = mean(d_SC(:) < -0.02 * range_SC);
            report.sc_violation_worst = max(0, -min(d_SC(:))) / range_SC;
            report.sc_pass = report.sc_violation_frac < 0.01;
            if isfield(lut, 'LUT_lambda_T')
                L_T = double(lut.LUT_lambda_T);
                range_T = max(L_T(:)) - min(L_T(:));
                d_T = diff(L_T, 1, 3);
                report.t_violation_frac = mean(d_T(:) < -0.02 * range_T);
                report.t_negative_frac = mean(L_T(:) < 0);
                report.t_pass = report.t_violation_frac < 0.01 && report.t_negative_frac < 0.01;
            end

            function b = bytes_per_element(prec)
                switch lower(prec)
                    case 'int16',  b = 2;
                    case 'single', b = 4;
                    case 'double', b = 8;
                    otherwise, error('build_costate_lut:UnsupportedPrecision', ...
                        'Supported precisions are int16, single and double.');
                end
            end
        end
    end
end
