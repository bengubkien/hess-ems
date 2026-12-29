%% Phase 5: closed-loop processor-in-the-loop runs on US06 and LA92
% PHASE5_PIL simulates the plant in MATLAB (double precision, the loop of
% run_closed_loop) and takes every battery-power decision from the NUCLEO-G474RE over
% the binary link (pil_protocol.h). At each 1-s step the board receives the state,
% the ambient, the demand and the 120-s preview as floats, runs pmp_step, and returns
% the decision with the DWT cycle count of that call (interrupts off, h = NULL).
%
% Each run (2 cycles x 2 co-state sources) is compared with the phase 1 runs:
%   - the MATLAB double-precision reference (simulate_controller), and
%   - the MATLAB 32-bit closed loop (dapmp_step, stable current form),
% on decisions, state trajectories and J_run (the objective without the end term).
% Initial states and the 40 degC ambient are those of phase 1 (Validation.m).
%
% Needs the board on COM3 running the Variant 2 (RAM NN) firmware. Writes
% results/phase5/summary.txt and results/phase5/phase5.mat.

phase5_run();

function phase5_run()
t_start = tic;
[params, paths] = setup_paths();
if isempty(which('pil_link'))
    addpath(fullfile(paths.host, 'pil'));
end
ambient = 40;
cycles = struct('name', {'US06', 'LA92'}, 'ic', {[0.6; 0.5; 40], [0.6; 0.3; 40]});
sources = struct('name', {'table', 'network'}, 'src', {0, 1});
phase1 = load(fullfile(paths.results, 'phase1', 'phase1.mat'));

link = pil_link("COM3", 921600);
cleanup = onCleanup(@() delete(link));
info = link.info();
fprintf('%s', info);
clk = regexp(info, 'SystemCoreClock=(\d+)', 'tokens', 'once');
f_clk = str2double(clk{1});

runs = struct([]);
for ci = 1:numel(cycles)
    cyc = cycles(ci);
    p = params;
    p.initial_conditions = cyc.ic;
    pc = p;
    pc.T_env = ambient;              % cost uses the run's ambient, as in phase 1
    for si = 1:numel(sources)
        src = sources(si);
        [cyc_log, fb_log, rtt_log] = deal([]);
        t_run = tic;
        board = run_closed_loop(cyc.name, ambient, p, @decide_board);
        t_run = toc(t_run);

        ref = phase1.results.(cyc.name).ref.(src.name);
        s32 = phase1.results.(cyc.name).sim32.(src.name).stable;
        idx_ref = round((ref.P_bat / 1000 + 50) / 1.5) + 1;
        idx_board = board.idx + 1;              % the board's index is 0-based
        x_board = [board.x, board.x_end];

        r.cycle = cyc.name;
        r.source = src.name;
        r.n = numel(idx_board);
        r.match_ref = mean(idx_board == idx_ref);
        r.match_32 = mean(idx_board == s32.idx);
        r.first_diff_ref = first_or_nan(idx_board ~= idx_ref);
        r.dx_ref = max(abs(x_board - [ref.x, ref.x_end]), [], 'all');
        r.dx_32 = max(abs(x_board - [s32.x, s32.x_end]), [], 'all');
        r.lambda_rel_32 = max(abs(board.lambda_sc - s32.lambda_sc)) / max(abs(s32.lambda_sc));
        r.n_fallback = nnz(fb_log);
        [r.J_board, r.sc_end_board] = running_cost(board, pc);
        [r.J_ref, r.sc_end_ref] = running_cost(ref, pc);
        r.J_32 = running_cost(s32, pc);
        r.J_paper_table = running_cost(phase1.results.(cyc.name).ref.paper, pc);
        r.cycles = cyc_log;
        r.rtt_ms = rtt_log;
        r.wall_s = t_run;
        r.trajectory = board;
        runs = [runs, r]; %#ok<AGROW>
        fprintf('%s %s: %d steps, decisions equal to the reference %.2f%%, J_run %.3f (ref %.3f), %.1f s\n', ...
            cyc.name, src.name, r.n, 100 * r.match_ref, r.J_board / 1e3, r.J_ref / 1e3, t_run);
    end
end
delete(link);    % release COM3 before the analysis; onCleanup covers errors above

%% Summary
us = 1e6 / f_clk;
L = {'Phase 5: closed-loop processor-in-the-loop, plant in MATLAB, decisions from the board'};
L{end+1} = sprintf('Date: %s', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
L{end+1} = sprintf('MATLAB: %s', version);
L{end+1} = 'Link: COM3 at 921600 baud, binary PIL protocol (pil_protocol.h)';
L{end+1} = 'Board info:';
L{end+1} = strtrim(info);
L{end+1} = '';
L{end+1} = sprintf(['Closed loop at %d degC ambient. ref = MATLAB double reference (simulate_controller); ' ...
    '32 = MATLAB 32-bit closed loop; both from phase 1.'], ambient);
L{end+1} = sprintf('J_run = objective without the end term, /1e3. 13x48 = the paper''s table, for orientation.');
L{end+1} = sprintf('%-5s %-8s %5s %9s %9s %8s %9s %9s %9s %9s %9s %9s %4s', 'Cycle', 'Source', 'Steps', ...
    'eq ref', 'eq 32', 'max dx', 'lam rel', 'J board', 'J ref', 'J 32', 'J 13x48', 'SoC end', 'Fbk');
for r = runs
    L{end+1} = sprintf('%-5s %-8s %5d %8.2f%% %8.2f%% %8.2g %9.2g %9.4f %9.4f %9.4f %9.4f %9.4f %4d', ...
        r.cycle, r.source, r.n, 100 * r.match_ref, 100 * r.match_32, r.dx_ref, r.lambda_rel_32, ...
        r.J_board / 1e3, r.J_ref / 1e3, r.J_32 / 1e3, r.J_paper_table / 1e3, r.sc_end_board, r.n_fallback); %#ok<AGROW>
end
L{end+1} = '';
L{end+1} = sprintf(['Timed pmp_step call on the board, every closed-loop step (DWT cycles, h = NULL, ' ...
    'interrupts off), core clock %.0f MHz:'], f_clk / 1e6);
L{end+1} = sprintf('%-5s %-8s %5s %8s %10s %8s %9s %9s %9s %10s', 'Cycle', 'Source', 'n', 'min', 'mean', ...
    'max', 'min us', 'mean us', 'max us', 'max/1 s');
for s = ["table", "network"]
    pooled = [];
    for r = runs(strcmp({runs.source}, s))
        c = double(r.cycles);
        pooled = [pooled, c]; %#ok<AGROW>
        L{end+1} = cycle_row(r.cycle, s, c, us); %#ok<AGROW>
    end
    L{end+1} = cycle_row('both', s, pooled, us); %#ok<AGROW>
end
rtt = [runs.rtt_ms];
L{end+1} = '';
L{end+1} = sprintf(['PC round trip per step (serial link and MATLAB, not part of the controller): ' ...
    'median %.1f ms, max %.1f ms. Script wall time %.0f s.'], median(rtt), max(rtt), toc(t_start));
text = strjoin(L, newline);
fprintf('\n%s\n', text);

out_dir = fullfile(paths.results, 'phase5');
if ~isfolder(out_dir), mkdir(out_dir); end
fid = fopen(fullfile(out_dir, 'summary.txt'), 'w');
fwrite(fid, [text newline], 'char');
fclose(fid);
save(fullfile(out_dir, 'phase5.mat'), 'runs', 'info', 'ambient', 'cycles', 'f_clk');
fprintf('Wrote %s and phase5.mat\n', fullfile(out_dir, 'summary.txt'));

    function [P_bat_W, idx, lambda_sc] = decide_board(x, P_req_W, f_kW, ~)
        %DECIDE_BOARD One decision from the board; logs its cycles and the round trip.
        t_rtt = tic;
        out = link.step([x(1), x(2), x(3), ambient, P_req_W, f_kW], src.src, false);
        rtt_log(end+1) = 1e3 * toc(t_rtt);
        cyc_log(end+1) = out.cycles;
        fb_log(end+1) = out.fallback;
        P_bat_W = double(out.p_bat_w);
        idx = double(out.idx);
        lambda_sc = double(out.lambda);
    end
end

function [J_run, sc_end] = running_cost(sim, p)
%RUNNING_COST Objective without the end-of-trip term, as Validation.m cost_row.
[J, parts] = objective_cost.evaluate(sim.P_load / 1000, [sim.x, sim.x_end], sim.P_bat, p);
J_run = J - parts.terminal;
sc_end = sim.x_end(2);
end

function k = first_or_nan(mask)
k = find(mask, 1);
if isempty(k), k = NaN; end
end

function line = cycle_row(cycle, source, c, us)
line = sprintf('%-5s %-8s %5d %8d %10.1f %8d %9.2f %9.2f %9.2f %9.4f%%', cycle, source, numel(c), ...
    min(c), mean(c), max(c), min(c) * us, mean(c) * us, max(c) * us, 100 * max(c) * us / 1e6);
end
