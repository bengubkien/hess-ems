%% Phase 1: double-precision references and the 32-bit decision check
% PHASE1_CHECK establishes what the board must reproduce, before any C exists.
%
%   A. References. simulate_controller (the paper code, double precision) runs
%      DA-PMP on US06 and LA92 at 40 degC, as Validation.m does, with three
%      co-state sources: the paper's 13x48x34x34 table (checks the copied code
%      against the paper), the 9x31x26x26 board table, and the network.
%   B. Mirror. DAPMP_STEP in double, inside RUN_CLOSED_LOOP, must reproduce
%      reference A decision for decision. This validates the firmware-shaped
%      step and the closed-loop runner that phase 5 reuses with the board.
%   C. 32-bit, open loop. At every state of reference A, DAPMP_STEP in single
%      picks a candidate; mismatches are scored by how close the two candidates
%      are in the double-precision Hamiltonian (near-ties are harmless).
%   D. 32-bit, closed loop. The single-precision step drives the double plant,
%      as the board will; the running cost is compared with reference A.
%   C and D run for both forms of the Thevenin current (plain and stable).
%
% Writes results/phase1/summary.txt and results/phase1/phase1.mat.

clear; clc;
[params, paths] = setup_paths();
ambient = 40;
cycles = struct('name', {'US06', 'LA92'}, 'ic', {[0.6; 0.5; 40], [0.6; 0.3; 40]}, ...
    'paper_J', {10.82, 4.77});   % Paper J_run/1e3, 13x48x34x34 table (Tables of Sec. V).
paper_table = load(fullfile(paths.artifacts, 'lut_da.mat'));
board_table = load(fullfile(paths.artifacts, 'lut_da_9x31x26x26.mat'));
controller = load(fullfile(paths.artifacts, 'controller_da.mat'));
sources = struct('name', {'table', 'network'}, 'data', {board_table, controller});
forms = struct('name', {'plain', 'stable'}, 'stable', {false, true});

results = struct();
for ci = 1:numel(cycles)
    cyc = cycles(ci);
    p = params;
    p.initial_conditions = cyc.ic;
    pc = p;
    pc.T_env = ambient;    % Constants and cost use the run's ambient.
    fprintf('\n=== %s ===\n', cyc.name);

    % A. References with the paper code.
    ref.paper = simulate_controller(cyc.name, ambient, 'DA-PMP', p, ...
        paper_table.grid, build_costate_lut.dequantize(paper_table), []);
    ref.table = simulate_controller(cyc.name, ambient, 'DA-PMP', p, ...
        board_table.grid, build_costate_lut.dequantize(board_table), []);
    pn = p;
    pn.costate_fn = build_costate_lut.handle(controller);
    ref.network = simulate_controller(cyc.name, ambient, 'DA-PMP', pn, [], [], []);
    out.ref = ref;
    out.J_ref = structfun(@(s) running_cost(s, pc), ref);
    forecast = build_driving_profile.forecast(ref.table.P_load / 1000, 120);

    for si = 1:numel(sources)
        src = sources(si);
        r = ref.(src.name);
        idx_ref = round((r.P_bat / 1000 + 50) / 1.5) + 1;
        N = numel(idx_ref);
        c64 = dapmp_constants(pc, src.data, 'double');

        % B. Double mirror in closed loop.
        mirror = run_closed_loop(cyc.name, ambient, p, @(x, P, f, k) decide(x, P, f, c64));
        s.mirror_match = mean(mirror.idx == idx_ref);
        s.mirror_dx = max(abs([mirror.x, mirror.x_end] - [r.x, r.x_end]), [], 'all');

        for fi = 1:numel(forms)
            c32 = dapmp_constants(pc, src.data, 'single', forms(fi).stable);

            % C. 32-bit decisions along the reference trajectory.
            [idx32, lam32, lam64, gap, safety] = deal(zeros(1, N));
            [n_fallback, n_flip] = deal(0);
            for k = 1:N
                [idx32(k), ~, l32, H32] = dapmp_step(r.x(:,k), r.P_load(k), forecast(k), c32);
                [~, ~, l64, H64] = dapmp_step(r.x(:,k), r.P_load(k), forecast(k), c64);
                lam32(k) = double(l32);
                lam64(k) = l64;
                n_fallback = n_fallback + all(isinf(H32));
                if idx32(k) ~= idx_ref(k)
                    gap(k) = (H64(idx32(k)) - H64(idx_ref(k))) / abs(H64(idx_ref(k)));
                end
                % Headroom: for every competitor j of the double-precision winner b,
                % its margin H64(j) - H64(b) over the size of the 32-bit error in
                % that same difference. A competitor can overtake b only where the
                % ratio is below 1 (and the error points the wrong way), so the
                % smallest ratio says how much larger the rounding error would
                % have to be (e.g. on the board) to risk changing the choice.
                both = isfinite(H64) & isfinite(H32);
                n_flip = n_flip + nnz(isfinite(H64) ~= isfinite(H32));
                b = idx_ref(k);
                j = find(both);
                j(j == b) = [];
                if ~both(b)
                    safety(k) = 0;
                elseif isempty(j)
                    safety(k) = inf;
                else
                    margin = H64(j) - H64(b);
                    err = abs((double(H32(j)) - double(H32(b))) - margin);
                    safety(k) = min(margin ./ err);
                end
            end
            mism = idx32 ~= idx_ref;
            o.match = mean(~mism);
            o.n_mismatch = nnz(mism);
            o.max_gap = max([0, gap(mism)]);
            o.max_step_kW = max([0, abs(idx32(mism) - idx_ref(mism))]) * 1.5;
            o.lambda_rel = max(abs(lam32 - lam64)) / max(abs(lam64));
            o.n_fallback = n_fallback;
            o.n_valid_flip = n_flip;
            o.min_safety = min(safety);
            o.n_tight = nnz(safety < 10);
            o.safety = safety;

            % D. 32-bit step driving the double plant.
            sim32 = run_closed_loop(cyc.name, ambient, p, @(x, P, f, k) decide(x, P, f, c32));
            [J32, sc_end32] = running_cost(sim32, pc);
            [J64, sc_end64] = running_cost(r, pc);
            first = find(sim32.idx ~= idx_ref, 1);
            if isempty(first), first = NaN; end
            o.dJ_pct = 100 * (J32 / J64 - 1);
            o.first_divergence = first;
            o.max_dsoc_sc = max(abs(sim32.x(2,:) - r.x(2,:)));
            o.d_sc_end = sc_end32 - sc_end64;
            s.(forms(fi).name) = o;
            out.sim32.(src.name).(forms(fi).name) = sim32;
        end
        out.(src.name) = s;
    end
    results.(cyc.name) = out;
    clear ref out s o
end

%% Report
out_dir = fullfile(paths.results, 'phase1');
if ~isfolder(out_dir), mkdir(out_dir); end
save(fullfile(out_dir, 'phase1.mat'), 'results', 'cycles', 'ambient');
[status, commit] = system(sprintf('git -C "%s" rev-parse --short HEAD', paths.root));
if status ~= 0, commit = 'uncommitted'; end
fid = fopen(fullfile(out_dir, 'summary.txt'), 'w');
for target = [1, fid]
    fprintf(target, 'Phase 1 check, %s, MATLAB %s, commit %s\n', ...
        char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')), version, strtrim(commit));
    fprintf(target, 'DA-PMP at %d degC ambient. J_run = objective without the end term, /1e3.\n', ambient);
    fprintf(target, '\nA. References (simulate_controller, double)\n');
    fprintf(target, '%-6s %10s %10s %12s %10s %10s\n', 'Cycle', 'Paper', '13x48 tab', '9x31 tab', ...
        'Network', 'Tab vs 13x48');
    for ci = 1:numel(cycles)
        J = results.(cycles(ci).name).J_ref;
        fprintf(target, '%-6s %10.2f %10.3f %12.3f %10.3f %9.3f%%\n', cycles(ci).name, ...
            cycles(ci).paper_J, J(1)/1e3, J(2)/1e3, J(3)/1e3, 100*(J(2)/J(1) - 1));
    end
    fprintf(target, '\nB. Double mirror (dapmp_step + run_closed_loop) vs reference\n');
    for ci = 1:numel(cycles)
        for si = 1:numel(sources)
            s = results.(cycles(ci).name).(sources(si).name);
            fprintf(target, '%-6s %-8s decisions equal %6.2f%%, max |state diff| %.3g\n', ...
                cycles(ci).name, sources(si).name, 100*s.mirror_match, s.mirror_dx);
        end
    end
    fprintf(target, ['\nC/D. 32-bit step. Open loop: decisions along the reference trajectory. ' ...
        'Gap: H difference of the two\nchosen candidates relative to |H| (double), on ' ...
        'mismatches. Headroom: smallest ratio, over steps\nand competitors, of a ' ...
        'competitor''s H margin over the winner to the 32-bit error in that margin\n' ...
        '(below 1 the choice can flip). Tight: steps with headroom below 10. Flip: ' ...
        'candidates feasible in one\nprecision only. Fbk: steps with no feasible ' ...
        'candidate. Closed loop: the 32-bit step drives the double plant.\n']);
    fprintf(target, '%-6s %-8s %-7s %8s %5s %8s %6s %8s %8s %5s %4s %4s | %8s %6s %8s %8s\n', ...
        'Cycle', 'Source', 'Current', 'Match', 'Miss', 'Max gap', 'Max dP', 'lam rel', ...
        'Headroom', 'Tight', 'Flip', 'Fbk', 'dJ_run', 'First', 'max dSoC', 'dSoC end');
    for ci = 1:numel(cycles)
        for si = 1:numel(sources)
            for fi = 1:numel(forms)
                o = results.(cycles(ci).name).(sources(si).name).(forms(fi).name);
                fprintf(target, ['%-6s %-8s %-7s %7.2f%% %5d %8.2g %5.1fk %8.2g %8.3g %5d %4d %4d | ' ...
                    '%+7.4f%% %6g %8.2g %+8.2g\n'], cycles(ci).name, sources(si).name, ...
                    forms(fi).name, 100*o.match, o.n_mismatch, o.max_gap, o.max_step_kW, ...
                    o.lambda_rel, o.min_safety, o.n_tight, o.n_valid_flip, o.n_fallback, ...
                    o.dJ_pct, o.first_divergence, o.max_dsoc_sc, o.d_sc_end);
            end
        end
    end
end
fclose(fid);

%% Local functions
function [P_bat_W, idx, lambda_sc] = decide(x, P_req_W, f_kW, c)
%DECIDE Adapter from DAPMP_STEP to the RUN_CLOSED_LOOP interface.
[idx, P_bat_W, lambda_sc] = dapmp_step(x, P_req_W, f_kW, c);
lambda_sc = double(lambda_sc);
end

function [J_run, sc_end] = running_cost(sim, p)
%RUNNING_COST Objective without the end-of-trip term, as Validation.m cost_row.
[J, parts] = objective_cost.evaluate(sim.P_load / 1000, [sim.x, sim.x_end], sim.P_bat, p);
J_run = J - parts.terminal;
sc_end = sim.x_end(2);
end
