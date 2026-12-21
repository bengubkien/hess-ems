function sim = simulate_controller(profile, T_init, strategy, p, grid, L_SC, L_T)
%SIMULATE_CONTROLLER Simulate a 1 Hz power split with the shared storage model.
% PROFILE is accepted by build_driving_profile.load. T_INIT is battery/ambient [degC];
% P holds Master.m parameters. Positive DC-link power/current means discharge.
% Strategies: BEV, LPF, FF, A-ECMS, DA-PMP, DAT-PMP and S-PMP. DA learns SC
% co-state only; DAT adds a thermal co-state; S fixes wear temperature at
% P.T_deg_fixed (default 40 degC) and omits the thermal ceiling.
% GRID axes are SOC_LiB, SOC_SC, T_LiB [degC], and forecast f [kW]. L_SC/L_T
% hold the co-states; only DAT consumes L_T. Other baselines ignore the LUT.
% P.forecast_window defaults to 120 s; P.forecast_override supplies N values
% [kW]. P.costate_fn(X,F,K) replaces the LUT (SC first, optional thermal second).
% SIM contains t [s], x (rows: battery SoC, SC SoC, temperature), I_LiB [A],
% P_bat/P_load [W], lambda_T and terminal x_end. Samples are interval initial
% states. Battery SoC stays raw; SC SoC is clamped to [0,1]. t_exec times only
% strategy selection. PMP minimizes the Hamiltonian over 101 power candidates.

data = build_driving_profile.load(profile);
P_load_kW = reshape(data.Power, 1, []) / 1000;
time = reshape(data.Time, 1, []);
p.T_env = T_init;

if ~isfield(p, 'forecast_window'), p.forecast_window = 120; end
if ~isfield(p, 'T_deg_fixed'), p.T_deg_fixed = 40; end   % S-PMP wear temperature [degC].

N = length(time);
x = zeros(3, N+1);
x(:,1) = [p.initial_conditions(1); p.initial_conditions(2); T_init];
I_LiB_hist = zeros(1, N);
u_hist = zeros(1, N);
lambda_T_hist = zeros(1, N);
u_grid = linspace(-50, 100, 101);
u_W = u_grid * 1000;
alpha_LPF = 1 / 31;
u_lpf = 0;
if isfield(p, 'forecast_override')
    forecast = reshape(p.forecast_override, 1, []);
    assert(numel(forecast) == N, 'forecast_override must have one value per sample.');
else
    forecast = build_driving_profile.forecast(P_load_kW, p.forecast_window);
end

% Co-state interpolants are built once per run; queries are clamped to the
% grid, so 'nearest' extrapolation is never reached.
is_pmp = any(strcmp(strategy, {'S-PMP', 'DA-PMP', 'DAT-PMP'}));
is_dat = strcmp(strategy, 'DAT-PMP');
is_severity = strcmp(strategy, 'S-PMP');
is_aecms = strcmp(strategy, 'A-ECMS');
use_fn = isfield(p, 'costate_fn');
if is_pmp && ~use_fn
    axes_lut = {grid.SOC_LiB, grid.SOC_SC, grid.T_LiB, grid.f};
    F_SC = griddedInterpolant(axes_lut, L_SC, 'linear', 'nearest');
    if is_dat
        F_T = griddedInterpolant(axes_lut, L_T, 'linear', 'nearest');
    end
end
clamp = @(v, a) max(min(v, a(end)), a(1));
t_exec = zeros(1, N);

for k = 1:N
    tic;
    x_k = x(:,k);
    P_req = P_load_kW(k) * 1000;

    switch strategy
        case 'BEV'
            P_bat_cmd = P_req;
        case 'LPF'
            u_lpf = (1-alpha_LPF)*u_lpf + alpha_LPF*P_req;
            if x(2,k) <= 0.05 && P_req >= 0
                P_bat_cmd = P_req;
            else
                P_bat_cmd = u_lpf;
            end
            V_sc_now = max(p.V_SC_max * sqrt(x(2,k)), 0.1);
            P_sc_dc_cap = 0.999 * ((V_sc_now^2/(4*p.R_SC)) * p.eta_conv);
            P_bat_cmd = max(P_bat_cmd, P_req - P_sc_dc_cap);
        case 'FF'
            % Forecast following: the battery delivers the predicted mean demand
            % of the next two minutes and recharges the SC toward its reference;
            % the SC absorbs the rest. Same guards as LPF, plus a full-bank guard.
            P_bat_cmd = 1000*(forecast(k) - p.k_ff*(x_k(2) - p.SoC_ref));
            P_bat_cmd = min(max(P_bat_cmd, u_W(1)), u_W(end));
            if x_k(2) <= 0.05 && P_req >= P_bat_cmd, P_bat_cmd = P_req; end
            if x_k(2) >= 0.98 && P_req < P_bat_cmd, P_bat_cmd = P_req; end
            V_sc_now = max(p.V_SC_max * sqrt(x_k(2)), 0.1);
            P_sc_dc_cap = 0.999 * ((V_sc_now^2/(4*p.R_SC)) * p.eta_conv);
            P_bat_cmd = max(P_bat_cmd, P_req - P_sc_dc_cap);
        case {'S-PMP', 'DA-PMP', 'DAT-PMP', 'A-ECMS'}
            if is_aecms
                l_SC = 0;
            elseif use_fn
                lam = p.costate_fn(x_k, forecast(k), k);
                l_SC = double(lam(1));
            else
                q = {clamp(x_k(1), grid.SOC_LiB), clamp(x_k(2), grid.SOC_SC), ...
                    clamp(x_k(3), grid.T_LiB), clamp(forecast(k), grid.f)};
                l_SC = double(F_SC(q{:})); % Keep Hamiltonian arithmetic in plant precision.
            end
            lambda_T = 0;
            if is_dat
                if use_fn, lambda_T = max(0, lam(2)); else, lambda_T = max(0, F_T(q{:})); end
            end
            lambda_T_hist(k) = lambda_T;
            P_b_dc_try = u_W;
            P_s_dc_try = P_req - P_b_dc_try;
            [I_b, ~, x_3_next, loss_b, P_conv_b, valid_b, d_x_3] = ...
                storage_physics.battery_step(x_k(1), x_k(3), P_b_dc_try, p);
            [~, ~, loss_s, P_conv_s, valid_s, d_x_2] = ...
                storage_physics.sc_step(x_k(2), P_s_dc_try, p);
            P_loss = (loss_b + loss_s + P_conv_b + P_conv_s)/1000;
            J_ref = (x_k(2) + d_x_2 - p.SoC_ref).^2;
            T_wear = x_k(3);
            if is_severity, T_wear = p.T_deg_fixed; end
            J_deg = p.w_deg * exp(p.beta_T*(T_wear-25)) .* ((abs(I_b)/p.Q_LiB).^p.k_deg);
            x_2_next = x_k(2) + d_x_2;
            J_barrier = objective_cost.barrier(x_2_next, p);
            J_Tbar = p.w_Tbar * max(0, (x_3_next - p.T_ceil)/p.T_w).^2;
            if is_severity, J_Tbar = 0; end   % No temperature knowledge.
            if is_aecms
                lambda_sc_ecms = p.kp_ecms*(x_k(2) - p.SoC_ref);
                H = p.w_loss*P_loss + lambda_sc_ecms*d_x_2 + J_barrier;
            else
                H = p.w_loss*P_loss + p.w_SC*J_ref + J_deg + ...
                    J_barrier + J_Tbar + l_SC*d_x_2 + lambda_T*d_x_3;
            end
            H(~valid_b) = inf;
            valid_SC = valid_s & x_2_next >= 0.05 & x_2_next <= 1;
            H(~valid_SC) = inf;
            [min_H, idx] = min(H);
            if isinf(min_H) || isnan(min_H)
                [~, idx] = min(abs(P_b_dc_try - P_req));
            end
            P_bat_cmd = P_b_dc_try(idx);
    end
    t_exec(k) = toc;

    [I_act, soc_bat_next, T_next, ~, ~, valid_bat] = ...
        storage_physics.battery_step(x_k(1), x_k(3), P_bat_cmd, p);
    if ~valid_bat, error('Selected battery power is electrically infeasible.'); end
    P_sc_dc_act = P_req - P_bat_cmd;
    [~, soc_sc_next, ~, ~, valid_sc] = ...
        storage_physics.sc_step(x_k(2), P_sc_dc_act, p, true);
    if ~valid_sc, error('Selected SC power is electrically infeasible.'); end
    x(1, k+1) = soc_bat_next;
    x(2, k+1) = max(0, min(1, soc_sc_next));
    x(3, k+1) = T_next;
    I_LiB_hist(k) = I_act;
    u_hist(k) = P_bat_cmd;
end

fprintf('  - <strong>Average time per step: %.2f us</strong>\n', mean(t_exec)*1e6);
fprintf('  - <strong>Maximum time per step: %.2f us</strong>\n', max(t_exec)*1e6);
sim.t = time;
sim.x = x(:, 1:end-1);
sim.x_end = x(:, end);
sim.I_LiB = I_LiB_hist;
sim.P_bat = u_hist;
sim.P_load = P_load_kW * 1000;
sim.lambda_T = lambda_T_hist;
sim.t_exec = t_exec;
end
