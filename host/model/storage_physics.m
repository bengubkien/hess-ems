classdef (Abstract) storage_physics
%STORAGE_PHYSICS Lumped electrical, electrochemical, and thermal storage physics.
%   STORAGE_PHYSICS groups the constitutive relations for the LiFePO4
%   battery pack, supercapacitor bank, equivalent Thevenin circuits, and
%   bidirectional DC-DC power converters.
%
%   Static Methods:
%     ocv                  - Pack open-circuit voltage from monotone LFP curve [V]
%     thevenin_current     - Quadratic root current solver for Thevenin branch [A]
%     converter_efficiency - Bidirectional DC-DC converter losses and powers [W]
%     battery_step         - Discrete 1-second LiFePO4 state & thermal advance
%     sc_step              - Discrete 1-second supercapacitor energy advance

    methods (Static)
        function V_oc = ocv(soc, p)
            %OCV Pack open-circuit voltage from a monotone LFP OCV--SoC curve.
            %   V_OC = OCV(SOC, P) evaluates the cell-level lithium iron phosphate
            %   open-circuit-voltage curve and scales it to a series-connected pack.
            %   A persistent shape-preserving cubic interpolant represents the LFP
            %   voltage plateau and steep end regions without polynomial overshoot.
            persistent F_cell
            if isempty(F_cell)
                soc_bp = [0, 0.02, 0.06, 0.12, 0.20, 0.40, ...
                          0.60, 0.80, 0.88, 0.94, 0.98, 1.00];
                v_bp   = [2.45, 2.85, 3.10, 3.19, 3.23, 3.27, ...
                          3.30, 3.34, 3.38, 3.46, 3.56, 3.65];
                F_cell = griddedInterpolant(soc_bp, v_bp, 'pchip', 'nearest');
            end

            if ~isfield(p, 'N_series_LiB'), p.N_series_LiB = 100; end
            soc = max(0, min(1, soc));
            V_oc = p.N_series_LiB .* F_cell(soc);
        end

        function [I, valid] = thevenin_current(P_terminal, V_internal, R)
            %THEVENIN_CURRENT Current of a voltage source with series resistance.
            %   [I, VALID] = THEVENIN_CURRENT(P_TERMINAL, V_INTERNAL, R) solves
            %       P_terminal = (V_internal - I*R)*I
            %   element by element using the lower-magnitude quadratic root.
            %   Positive current denotes discharge.
            disc = V_internal.^2 - 4 .* R .* P_terminal;
            valid = disc >= 0;
            I = (V_internal - sqrt(max(0, disc))) ./ (2 .* R);
        end

        function [P_storage, P_loss] = converter_efficiency(P_dc, p)
            %CONVERTER_EFFICIENCY Bidirectional DC-DC converter losses.
            %   [P_STORAGE, P_LOSS] = CONVERTER_EFFICIENCY(P_DC, P) computes the
            %   terminal power required at the storage device and the power dissipated
            %   in the converter given net DC-link power request P_DC [W].
            if isfield(p, 'eta_conv')
                eta = p.eta_conv;
            else
                eta = 0.95;
            end
            discharge = P_dc >= 0;
            P_storage = zeros(size(P_dc), 'like', P_dc);
            P_loss    = zeros(size(P_dc), 'like', P_dc);
            P_storage(discharge)  = P_dc(discharge) / eta;
            P_loss(discharge)     = P_storage(discharge) - P_dc(discharge);
            P_storage(~discharge) = P_dc(~discharge) * eta;
            P_loss(~discharge)    = -P_dc(~discharge) + P_storage(~discharge);
        end

        function [I, soc_next, T_next, ohmic, converter, valid, d_T] = battery_step(soc, T, P_dc_W, p)
            %BATTERY_STEP Advance battery state and temperature for one second.
            %   [I, SOC_NEXT, T_NEXT, OHMIC, CONV, VALID, D_T] = BATTERY_STEP(SOC, T, P_DC_W, P)
            %   computes the 1-Hz state update for the pack with lumped thermal capacity.
            V_oc = storage_physics.ocv(soc, p);
            [P_terminal, converter] = storage_physics.converter_efficiency(P_dc_W, p);
            [I, valid] = storage_physics.thevenin_current(P_terminal, V_oc, p.R_LiB);
            ohmic = I.^2 * p.R_LiB;
            d_T = (ohmic - p.h_A * (T - p.T_env)) / p.C_th;
            T_next = T + d_T;
            soc_next = soc - (I / (p.Q_LiB * 3600));
        end

        function [I, soc_next, ohmic, converter, valid, d_soc] = sc_step(soc, P_dc_W, p, energy_floor)
            %SC_STEP Advance supercapacitor energy for one second.
            %   [I, SOC_NEXT, OHMIC, CONV, VALID, D_SOC] = SC_STEP(SOC, P_DC_W, P, ENERGY_FLOOR)
            %   computes the 1-Hz electrostatic energy update for the SC bank.
            if nargin < 4, energy_floor = false; end
            V_raw = p.V_SC_max * sqrt(soc);
            V_oc = max(V_raw, 0.1);
            [P_terminal, converter] = storage_physics.converter_efficiency(P_dc_W, p);
            [I, valid] = storage_physics.thevenin_current(P_terminal, V_oc, p.R_SC);
            ohmic = I.^2 * p.R_SC;
            if energy_floor
                E = 0.5*p.C_SC*V_oc.^2;
            else
                E = 0.5*p.C_SC*V_raw.^2;
            end
            soc_next = (E - V_oc.*I) / p.E_SC_max;
            if nargout > 5, d_soc = -(V_oc.*I) / p.E_SC_max; end
        end
    end
end
