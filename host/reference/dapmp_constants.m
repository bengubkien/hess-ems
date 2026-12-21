function c = dapmp_constants(params, source, cls, stable_current)
%DAPMP_CONSTANTS Constants of one DA-PMP step in a chosen floating-point class.
%   C = DAPMP_CONSTANTS(PARAMS, SOURCE, CLS, STABLE_CURRENT) collects everything
%   DAPMP_STEP needs and casts it to CLS ('single' or 'double'). PARAMS.T_env
%   must be the run's ambient [degC]. SOURCE is either a 16-bit table struct
%   (grid, LUT_lambda_SC, LUT_scale_SC, LUT_offset_SC) or a controller struct
%   (net, norm_inputs, norm_targets). STABLE_CURRENT (default false) selects
%   I = 2P/(V + sqrt(disc)) instead of I = (V - sqrt(disc))/(2R); both are the
%   same root, but the first avoids cancellation at low power.
%
%   Derived quantities (reciprocals, products of parameters) are computed in
%   double and then cast, as the firmware generator will do. The firmware
%   computes everything else in the class of C.

if nargin < 3 || isempty(cls), cls = 'single'; end
if nargin < 4 || isempty(stable_current), stable_current = false; end
assert(any(strcmp(cls, {'single', 'double'})), 'dapmp_constants:class', ...
    'CLS must be ''single'' or ''double''.');
assert(params.k_deg == 3, 'dapmp_constants:k_deg', ...
    'The step hard-codes the cubic wear exponent; PARAMS.k_deg is %g.', params.k_deg);
k = @(v) cast(v, cls);
p = params;
c.cls = cls;
c.stable_current = stable_current;

% Candidate battery DC-link powers [W], as in simulate_controller.
c.u_W = k(linspace(-50, 100, 101) * 1000);

% Converters and Thevenin branches.
c.eta = k(p.eta_conv);
c.inv_eta = k(1 / p.eta_conv);
c.R_b = k(p.R_LiB);
c.four_R_b = k(4 * p.R_LiB);
c.inv_2R_b = k(1 / (2 * p.R_LiB));
c.two = k(2);
c.R_s = k(p.R_SC);
c.four_R_s = k(4 * p.R_SC);
c.inv_2R_s = k(1 / (2 * p.R_SC));

% Battery OCV: the pchip curve of storage_physics.ocv, as per-segment cubics
% v = ((a*dx + b)*dx + c)*dx + d with dx = soc - breakpoint.
soc_bp = [0, 0.02, 0.06, 0.12, 0.20, 0.40, 0.60, 0.80, 0.88, 0.94, 0.98, 1.00];
v_bp   = [2.45, 2.85, 3.10, 3.19, 3.23, 3.27, 3.30, 3.34, 3.38, 3.46, 3.56, 3.65];
pp = pchip(soc_bp, v_bp);
c.ocv_bp = k(soc_bp);
c.ocv_coef = k(pp.coefs);
c.N_series = k(p.N_series_LiB);

% Supercapacitor bank.
c.V_sc_max = k(p.V_SC_max);
c.V_sc_floor = k(0.1);
c.inv_E_sc = k(1 / p.E_SC_max);
c.sc_min = k(0.05);
c.sc_max = k(1);

% Lumped thermal model.
c.h_A = k(p.h_A);
c.T_env = k(p.T_env);
c.inv_C_th = k(1 / p.C_th);

% Running cost.
c.w_loss = k(p.w_loss);
c.inv_1000 = k(1e-3);
c.w_SC = k(p.w_SC);
c.SoC_ref = k(p.SoC_ref);
c.w_deg = k(p.w_deg);
c.beta_T = k(p.beta_T);
c.T_wear_ref = k(25);
c.inv_Q = k(1 / p.Q_LiB);
c.w_hi = k(p.w_SCbar_hi);
c.w_lo = k(p.w_SCbar_lo);
c.bar_hi = k(0.9);
c.bar_lo = k(0.15);
c.inv_bar_w = k(1 / 0.1);
c.w_Tbar = k(p.w_Tbar);
c.T_ceil = k(p.T_ceil);
c.inv_T_w = k(1 / p.T_w);
c.zero = k(0);

% Co-state source. Queries are clamped to the deployment-grid box, which is
% also the box build_costate_lut.handle clamps the network to.
c.in_lo = k([0.1; 0.05; 25; -5]);
c.in_hi = k([0.9; 1; 60; 30]);
if isfield(source, 'LUT_lambda_SC')
    assert(isa(source.LUT_lambda_SC, 'int16'), 'dapmp_constants:table', ...
        'The table must be the 16-bit deployment format.');
    g = source.grid;
    axes = {g.SOC_LiB, g.SOC_SC, g.T_LiB, g.f};
    n = cellfun(@numel, axes);
    lo = cellfun(@(a) a(1), axes);
    hi = cellfun(@(a) a(end), axes);
    for d = 1:4
        assert(max(abs(diff(axes{d}, 2))) < 1e-9 * (hi(d) - lo(d)), ...
            'dapmp_constants:grid', 'Axis %d is not uniform.', d);
    end
    assert(isequal(k(lo(:)), c.in_lo) && isequal(k(hi(:)), c.in_hi), ...
        'dapmp_constants:grid', 'Table box differs from the clamp box.');
    c.mode = 'lut';
    c.lut_n = n(:);
    c.lut_q = source.LUT_lambda_SC(:);        % Flat, MATLAB (column-major) order.
    c.lut_lo = k(lo(:));
    c.lut_inv_step = k((n(:) - 1) ./ (hi(:) - lo(:)));
    c.lut_scale = k(source.LUT_scale_SC);
    c.lut_offset = k(source.LUT_offset_SC);
else
    net = source.net;
    assert(strcmp(net.Layers(1).Normalization, 'none'), 'dapmp_constants:net', ...
        'The input layer must not normalize; the step normalizes explicitly.');
    L = net.Learnables;
    value = @(layer, name) k(extractdata(L.Value{L.Layer == layer & L.Parameter == name}));
    c.mode = 'nn';
    c.W1 = value("fc1", "Weights");    c.b1 = value("fc1", "Bias");
    c.W2 = value("fc2", "Weights");    c.b2 = value("fc2", "Bias");
    c.W3 = value("fc3", "Weights");    c.b3 = value("fc3", "Bias");
    c.W4 = value("output", "Weights"); c.b4 = value("output", "Bias");
    c.nn_mu = k(source.norm_inputs.mu(:));
    c.nn_inv_sigma = k(1 ./ source.norm_inputs.sigma(:));
    t = source.norm_targets;
    c.t_mu = k(t.mu);
    c.t_sigma = k(t.sigma);
    c.t_scale = k(t.scale);
    c.t_lo = k(t.range(1));
    c.t_hi = k(t.range(2));
end
end
