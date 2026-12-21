function sim = run_closed_loop(profile, T_init, p, decide)
%RUN_CLOSED_LOOP Simulate the plant at 1 Hz with decisions from an external controller.
%   SIM = RUN_CLOSED_LOOP(PROFILE, T_INIT, P, DECIDE) runs the plant loop of
%   simulate_controller unchanged, but takes each battery power from
%       [P_BAT_W, IDX, LAMBDA_SC] = DECIDE(X_K, P_REQ_W, F_KW, K)
%   where X_K is the interval initial state [battery SoC; SC SoC; T degC],
%   P_REQ_W the DC-link demand and F_KW the 120-s preview. DECIDE can be a
%   MATLAB model (DAPMP_STEP) or the board over the serial link.
%   SIM has the fields of simulate_controller (t, x, x_end, I_LiB, P_bat, P_load)
%   plus idx and lambda_sc per step. P.T_env is set to T_INIT, as there.

data = build_driving_profile.load(profile);
P_load_kW = reshape(data.Power, 1, []) / 1000;
time = reshape(data.Time, 1, []);
p.T_env = T_init;
if ~isfield(p, 'forecast_window'), p.forecast_window = 120; end
forecast = build_driving_profile.forecast(P_load_kW, p.forecast_window);

N = numel(time);
x = zeros(3, N+1);
x(:,1) = [p.initial_conditions(1); p.initial_conditions(2); T_init];
[I_hist, u_hist, idx_hist, lambda_hist] = deal(zeros(1, N));
for k = 1:N
    x_k = x(:,k);
    P_req = P_load_kW(k) * 1000;
    [P_bat_cmd, idx_hist(k), lambda_hist(k)] = decide(x_k, P_req, forecast(k), k);

    % Plant update, as in simulate_controller.
    [I_act, soc_bat_next, T_next, ~, ~, valid_bat] = ...
        storage_physics.battery_step(x_k(1), x_k(3), P_bat_cmd, p);
    if ~valid_bat, error('Selected battery power is electrically infeasible.'); end
    [~, soc_sc_next, ~, ~, valid_sc] = ...
        storage_physics.sc_step(x_k(2), P_req - P_bat_cmd, p, true);
    if ~valid_sc, error('Selected SC power is electrically infeasible.'); end
    x(1, k+1) = soc_bat_next;
    x(2, k+1) = max(0, min(1, soc_sc_next));
    x(3, k+1) = T_next;
    I_hist(k) = I_act;
    u_hist(k) = P_bat_cmd;
end

sim.t = time;
sim.x = x(:, 1:end-1);
sim.x_end = x(:, end);
sim.I_LiB = I_hist;
sim.P_bat = u_hist;
sim.P_load = P_load_kW * 1000;
sim.forecast = forecast;
sim.idx = idx_hist;
sim.lambda_sc = lambda_hist;
end
