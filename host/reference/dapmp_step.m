function [idx, P_bat_W, lambda_sc, H] = dapmp_step(x, P_req_W, f_kW, c)
%DAPMP_STEP One DA-PMP decision, written the way the firmware computes it.
%   [IDX, P_BAT_W, LAMBDA_SC, H] = DAPMP_STEP(X, P_REQ_W, F_KW, C) returns the
%   chosen candidate index (1-based), its battery DC-link power [W, double],
%   the co-state used, and the Hamiltonian of all 101 candidates (Inf where
%   infeasible). X = [battery SoC; SC SoC; battery temperature degC], P_REQ_W
%   is the DC-link demand and F_KW the 120-s mean demand preview. C comes from
%   DAPMP_CONSTANTS; all arithmetic runs in its class, so a single C is a
%   32-bit model of the firmware and a double C reproduces simulate_controller.
%
%   The candidate loop is scalar on purpose: it mirrors the C loop line by
%   line, including the first-strict-minimum rule that MATLAB's MIN applies.

like = c.u_W;
soc_b = cast(x(1), 'like', like);
soc_s = cast(x(2), 'like', like);
T = cast(x(3), 'like', like);
P_req = cast(P_req_W, 'like', like);
f = cast(f_kW, 'like', like);

% Co-state at the query clamped to the table box.
q = min(max([soc_b; soc_s; T; f], c.in_lo), c.in_hi);
if strcmp(c.mode, 'lut')
    lambda_sc = costate_lut(q, c);
else
    lambda_sc = costate_nn(q, c);
end

% Quantities shared by all candidates.
V_b = c.N_series * ocv_cell(soc_b, c);
V_s = max(c.V_sc_max * sqrt(soc_s), c.V_sc_floor);
V_b2 = V_b * V_b;
V_s2 = V_s * V_s;
heat_out = c.h_A * (T - c.T_env);
wear_T = c.w_deg * exp(c.beta_T * (T - c.T_wear_ref));

n = numel(c.u_W);
H = inf(1, n, 'like', like);
best = inf('like', like);
idx = 0;
for j = 1:n
    P_b = c.u_W(j);
    P_s = P_req - P_b;

    % Battery branch: converter, Thevenin current, heat.
    if P_b >= 0, Pt_b = P_b * c.inv_eta; else, Pt_b = P_b * c.eta; end
    disc_b = V_b2 - c.four_R_b * Pt_b;
    if disc_b < 0, continue; end
    if c.stable_current
        I_b = c.two * Pt_b / (V_b + sqrt(disc_b));
    else
        I_b = (V_b - sqrt(disc_b)) * c.inv_2R_b;
    end
    ohm_b = I_b * I_b * c.R_b;
    T_next = T + (ohm_b - heat_out) * c.inv_C_th;

    % Supercapacitor branch: converter, Thevenin current, SoC change.
    if P_s >= 0, Pt_s = P_s * c.inv_eta; else, Pt_s = P_s * c.eta; end
    disc_s = V_s2 - c.four_R_s * Pt_s;
    if disc_s < 0, continue; end
    if c.stable_current
        I_s = c.two * Pt_s / (V_s + sqrt(disc_s));
    else
        I_s = (V_s - sqrt(disc_s)) * c.inv_2R_s;
    end
    ohm_s = I_s * I_s * c.R_s;
    d_s = -(V_s * I_s) * c.inv_E_sc;
    x2n = soc_s + d_s;
    if x2n < c.sc_min || x2n > c.sc_max, continue; end

    % Running cost plus the co-state term (objective_cost / simulate_controller order).
    loss = (ohm_b + ohm_s + (Pt_b - P_b) + (Pt_s - P_s)) * c.inv_1000;
    e = x2n - c.SoC_ref;
    a = abs(I_b) * c.inv_Q;
    J_deg = wear_T * (a * a * a);
    over = max(c.zero, (x2n - c.bar_hi) * c.inv_bar_w);
    under = max(c.zero, (c.bar_lo - x2n) * c.inv_bar_w);
    J_bar = c.w_hi * over * over + c.w_lo * under * under;
    hot = max(c.zero, (T_next - c.T_ceil) * c.inv_T_w);
    H(j) = c.w_loss * loss + c.w_SC * (e * e) + J_deg + J_bar + c.w_Tbar * (hot * hot) ...
        + lambda_sc * d_s;
    if H(j) < best
        best = H(j);
        idx = j;
    end
end

% No feasible candidate: take the one closest to the demand.
if idx == 0
    gap = inf('like', like);
    for j = 1:n
        d = abs(c.u_W(j) - P_req);
        if d < gap, gap = d; idx = j; end
    end
end
P_bat_W = double(c.u_W(idx));
end
