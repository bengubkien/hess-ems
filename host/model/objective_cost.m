classdef (Abstract) objective_cost
%OBJECTIVE_COST Shared supervisory control optimization objective function.
%   OBJECTIVE_COST centralizes the physical loss, battery wear degradation,
%   supercapacitor tracking, reserve window barrier, soft thermal ceiling,
%   and charge-sustaining terminal cost terms.
%
%   Static Methods:
%     evaluate    - Score a full state trajectory on the shared DP objective
%     barrier     - Quadratic penalty for leaving the SC SoC reserve window
%     terminal    - One-sided charge-sustaining penalty on final SC SoC
%     degradation - Arrhenius-weighted wear degradation metric

    methods (Static)
        function [J, parts] = evaluate(P_load_kW, x, P_bat_W, p)
            %EVALUATE Score a trajectory on the shared DP objective.
            %   [J, PARTS] = EVALUATE(P_LOAD_KW, X, P_BAT_W, P)
            %   X is 3-by-(N+1): [battery SoC; SC SoC; temperature (degC)], including
            %   the terminal state. P_LOAD_KW and P_BAT_W are 1-by-N DC-link powers.
            %   P.T_env must equal the run's ambient. PARTS separates the six cost terms.
            N = numel(P_load_kW);
            x1 = x(1, 1:N);
            x2 = x(2, 1:N);
            x3 = x(3, 1:N);
            P_bat_W = reshape(P_bat_W, 1, []);
            P_sc_W = reshape(P_load_kW, 1, []) * 1000 - P_bat_W;

            [I_bat, ~, x3_next, ohmic_bat, P_conv_bat] = storage_physics.battery_step(x1, x3, P_bat_W, p);
            [~, x2_next, ohmic_sc, P_conv_sc] = storage_physics.sc_step(x2, P_sc_W, p);

            loss = (ohmic_bat + ohmic_sc + P_conv_bat + P_conv_sc) / 1000;
            deg = objective_cost.degradation(I_bat, x3, p);
            track = (x2_next - p.SoC_ref).^2;
            barrier = objective_cost.barrier(x2_next, p);
            thermal = p.w_Tbar * max(0, (x3_next - p.T_ceil)/p.T_w).^2;

            parts.loss = p.w_loss * sum(loss);
            parts.degradation = p.w_deg * sum(deg);
            parts.tracking = p.w_SC * sum(track);
            parts.barrier = sum(barrier);
            parts.thermal = sum(thermal);
            parts.terminal = objective_cost.terminal(x(2, N+1), p);
            J = parts.loss + parts.degradation + parts.tracking + parts.barrier + ...
                parts.thermal + parts.terminal;
        end

        function J = barrier(x_2_next, p)
            %BARRIER Soft penalty on leaving the supercapacitor SoC window.
            %   J = BARRIER(X_2_NEXT, P) penalizes the reached supercapacitor
            %   SoC quadratically above 0.9 (weight P.w_SCbar_hi) and below 0.15
            %   (weight P.w_SCbar_lo). Hard limits remain 0.05 and 1.
            J = p.w_SCbar_hi * max(0, (x_2_next - 0.9)/0.1).^2 + ...
                p.w_SCbar_lo * max(0, (0.15 - x_2_next)/0.1).^2;
        end

        function J = terminal(x_2_end, p)
            %TERMINAL Charge-sustaining penalty on final supercapacitor SoC.
            %   J = TERMINAL(X_2_END, P) penalizes ending the trip below the
            %   reference P.SoC_ref with weight P.w_SC_t. Ending above it is free.
            J = p.w_SC_t * max(0, p.SoC_ref - x_2_end).^2;
        end

        function deg = degradation(I_bat, T, p)
            %DEGRADATION Instantaneous wear degradation metric.
            deg = exp(p.beta_T * (T - 25)) .* (abs(I_bat) / p.Q_LiB).^p.k_deg;
        end
    end
end
