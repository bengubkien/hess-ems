%% Phase 4: the C controller's unit-test vectors, run on the board
% PHASE4_CHECK sends every record of the PC unit-test vectors (test/data/*.bin) to the
% NUCLEO-G474RE over the binary link (host/pil/pil_link.m, pil_protocol.h) and applies
% the checks and tolerances of the PC tests (test/test_ocv.c, test_costate_lut.c,
% test_costate_nn.c, test_pmp.c), in single precision where those use float.
%
%   OCV   |c - m| <= 1e-6 * |m|
%   LUT   |c - m| <= 1e-6 * peak      (peak = max |m| in the file)
%   NN    |c - m| <= 1e-5 * peak
%   STEP  fallback equal; decision equal, or a near-tie in the MATLAB Hamiltonian;
%         p_bat_w == u_candidate(idx); lambda within tol * peak; Hamiltonian of every
%         candidate within 1e-5 * (1 + |m| + |lam| * ds_bound) + lam_err * ds_bound;
%         a candidate feasible on one side only is a mask mismatch, tolerated unless chosen.
%
% It also records the DWT cycles of the timed pmp_step call that the board returns with
% every STEP reply. Writes results/phase4/summary.txt and results/phase4/phase4.mat, and
% raises an error at the end (after writing) if there was a hard failure.
%
% Needs the board on COM3 with nothing else holding the port, and the vectors from
% host/export_test_vectors.m. Set the environment variable PHASE4_OUT to write the
% results somewhere other than results/phase4 (used for dry runs).
%
% The work happens in local functions, so running this leaves the caller's workspace alone.

phase4_run();

function phase4_run()
t_start = tic;
host_dir = fileparts(mfilename('fullpath'));
repo = fileparts(host_dir);
if isempty(which('pil_link'))
    addpath(fullfile(host_dir, 'pil'));
end
data_dir = fullfile(repo, 'test', 'data');
out_dir = getenv('PHASE4_OUT');
if isempty(out_dir)
    out_dir = fullfile(repo, 'results', 'phase4');
end
PORT = "COM3";
BAUD = 921600;
MAX_FAIL = 20;           % stop the run after this many failed requests
MAX_PRINT = 25;          % hard failures listed per file, as in the PC tests

%% Vectors
names = {'ocv', 'lut', 'nn', 'step_lut', 'step_nn'};
for k = 1:numel(names)
    f = fullfile(data_dir, [names{k} '.bin']);
    if ~isfile(f)
        error('phase4_check:missingVectors', ...
            'Test vector file %s is missing. Run host/export_test_vectors.m first.', f);
    end
end
v.ocv = read_ocv(fullfile(data_dir, 'ocv.bin'));
v.lut = read_costate(fullfile(data_dir, 'lut.bin'));
v.nn = read_costate(fullfile(data_dir, 'nn.bin'));
v.step_lut = read_step(fullfile(data_dir, 'step_lut.bin'));
v.step_nn = read_step(fullfile(data_dir, 'step_nn.bin'));

%% Board
link = pil_link(PORT, BAUD);
cleanup = onCleanup(@() delete(link));   % closes the port whatever happens
info = link.info();
fprintf('%s', info);
clk = regexp(info, 'SystemCoreClock=(\d+)', 'tokens', 'once');
if isempty(clk)
    f_clk = 170e6;
else
    f_clk = str2double(clk{1});
end

fails = {};              % messages of failed requests
b = struct();
t_link = tic;
b.ocv = run_ocv(link, v.ocv);
fails = [fails, b.ocv.errors];
[b.lut, fails] = run_costate(link, 'lut', v.lut, fails, MAX_FAIL);
[b.nn, fails] = run_costate(link, 'nn', v.nn, fails, MAX_FAIL);
[b.step_lut, fails] = run_step(link, 'step_lut', v.step_lut, 0, fails, MAX_FAIL);
[b.step_nn, fails] = run_step(link, 'step_nn', v.step_nn, 1, fails, MAX_FAIL);
t_link = toc(t_link);
aborted = numel(fails) >= MAX_FAIL;
delete(link);
clear link cleanup

%% Checks
r.ocv = check_ocv(v.ocv, b.ocv, MAX_PRINT);
r.lut = check_costate('lut', v.lut, b.lut, 1e-6, MAX_PRINT);
r.nn = check_costate('nn', v.nn, b.nn, 1e-5, MAX_PRINT);
r.step_lut = check_step('step_lut', v.step_lut, b.step_lut, 1e-6, MAX_PRINT);
r.step_nn = check_step('step_nn', v.step_nn, b.step_nn, 1e-5, MAX_PRINT);
hard = r.ocv.hard + r.lut.hard + r.nn.hard + r.step_lut.hard + r.step_nn.hard;

%% Summary
L = {};
L{end+1} = sprintf('Phase 4: C controller unit-test vectors on the board');
L{end+1} = sprintf('Date: %s', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
L{end+1} = sprintf('MATLAB: %s', version);
L{end+1} = sprintf('Link: %s at %d baud, binary PIL protocol (pil_protocol.h)', PORT, BAUD);
L{end+1} = sprintf('Board info:');
L{end+1} = strtrim(info);
L{end+1} = '';
L = [L, r.ocv.lines, r.lut.lines, r.nn.lines, r.step_lut.lines, r.step_nn.lines];
L{end+1} = '';
L = [L, cycle_table(b.step_lut, v.step_lut, b.step_nn, v.step_nn, f_clk)];
L{end+1} = '';
if ~isempty(fails)
    L{end+1} = sprintf('Failed requests (%d%s):', numel(fails), iff(aborted, ', run aborted', ''));
    L = [L, fails(1:min(end, MAX_PRINT))];
end
if hard == 0
    L{end+1} = sprintf('RESULT: PASS, 0 hard failures');
else
    L{end+1} = sprintf('RESULT: FAIL, %d hard failures (ocv %d, lut %d, nn %d, step_lut %d, step_nn %d)', ...
        hard, r.ocv.hard, r.lut.hard, r.nn.hard, r.step_lut.hard, r.step_nn.hard);
end
n_req = numel(v.ocv.soc) + size(v.lut.q, 2) + size(v.nn.q, 2) + size(v.step_lut.in, 2) + size(v.step_nn.in, 2);
L{end+1} = sprintf('Requests: %d in %.1f s on the link (%.2f ms each); script wall time %.1f s', ...
    n_req, t_link, 1e3 * t_link / n_req, toc(t_start));
text = strjoin(L, newline);
fprintf('\n%s\n', text);

%% Files
if ~isfolder(out_dir)
    mkdir(out_dir);
end
fid = fopen(fullfile(out_dir, 'summary.txt'), 'w');
fwrite(fid, [text newline], 'char');
fclose(fid);
phase4 = struct('date', char(datetime('now')), 'matlab_version', version, 'board_info', info, ...
    'port', char(PORT), 'baud', BAUD, 'core_clock_hz', f_clk, ...
    'ocv', struct('soc', v.ocv.soc, 'v_matlab', v.ocv.v, 'v_board', b.ocv.v, 'ok', b.ocv.ok), ...
    'lut', costate_out(v.lut, b.lut), 'nn', costate_out(v.nn, b.nn), ...
    'step_lut', step_out(v.step_lut, b.step_lut), 'step_nn', step_out(v.step_nn, b.step_nn), ...
    'hard_failures', hard, 'failed_requests', {fails}, 'aborted', aborted);
save(fullfile(out_dir, 'phase4.mat'), '-struct', 'phase4');
fprintf('Wrote %s and phase4.mat\n', fullfile(out_dir, 'summary.txt'));

if aborted
    error('phase4_check:aborted', 'Run aborted after %d failed requests; see %s.', numel(fails), fullfile(out_dir, 'summary.txt'));
end
if hard > 0
    error('phase4_check:hardFailures', '%d hard failures; see %s.', hard, fullfile(out_dir, 'summary.txt'));
end
end

%% Vector files (layouts of test/vectors.h: back-to-back little-endian 4-byte fields)
function raw = read_records(path, rec_bytes)
fid = fopen(path, 'r', 'ieee-le');
if fid < 0
    error('phase4_check:read', 'Cannot open %s.', path);
end
c = onCleanup(@() fclose(fid));
bytes = fread(fid, Inf, '*uint8');
clear c
if isempty(bytes) || mod(numel(bytes), rec_bytes) ~= 0
    error('phase4_check:read', '%s: %d bytes is not a whole number of %d-byte records.', path, numel(bytes), rec_bytes);
end
raw = reshape(bytes, rec_bytes, []);
end

function s = read_ocv(path)
f = reshape(typecast(reshape(read_records(path, 8), [], 1), 'single'), 2, []);
s.soc = f(1, :);
s.v = f(2, :);
end

function s = read_costate(path)
f = reshape(typecast(reshape(read_records(path, 20), [], 1), 'single'), 5, []);
s.q = f(1:4, :);
s.lambda = f(5, :);
end

function s = read_step(path)
raw = read_records(path, 448);     % 6 floats, 3 int32, 2 floats, 101 floats
n = size(raw, 2);
s.in = reshape(typecast(reshape(raw(1:24, :), [], 1), 'single'), 6, n);
iv = reshape(typecast(reshape(raw(25:36, :), [], 1), 'int32'), 3, n);
s.kind = iv(1, :);
s.idx = iv(2, :);
s.fallback = iv(3, :);
fv = reshape(typecast(reshape(raw(37:44, :), [], 1), 'single'), 2, n);
s.lambda = fv(1, :);
s.p_bat_w = fv(2, :);
s.h = reshape(typecast(reshape(raw(45:448, :), [], 1), 'single'), 101, n);
end

%% Runs on the board. A failed request is logged and its output stays NaN / -1.
function out = run_ocv(link, vec)
n = numel(vec.soc);
out.v = nan(1, n, 'single');
out.ok = false(1, n);
out.errors = {};
for i = 1:n
    try
        out.v(i) = link.ocv(vec.soc(i));
        out.ok(i) = true;
    catch err
        out.errors{end+1} = sprintf('ocv record %d: %s', i - 1, err.message);
        if numel(out.errors) >= 20, break, end
    end
    if mod(i, 1000) == 0, fprintf('ocv %d/%d\n', i, n); end
end
end

function [out, fails] = run_costate(link, kind, vec, fails, max_fail)
n = size(vec.q, 2);
out.lambda = nan(1, n, 'single');
out.ok = false(1, n);
for i = 1:n
    if numel(fails) >= max_fail, break, end
    try
        if kind(1) == 'l'
            out.lambda(i) = link.lut(vec.q(:, i));
        else
            out.lambda(i) = link.nn(vec.q(:, i));
        end
        out.ok(i) = true;
    catch err
        fails{end+1} = sprintf('%s record %d: %s', kind, i - 1, err.message); %#ok<AGROW>
    end
    if mod(i, 1000) == 0, fprintf('%s %d/%d\n', kind, i, n); end
end
end

function [out, fails] = run_step(link, name, vec, src, fails, max_fail)
n = size(vec.in, 2);
out.idx = -ones(1, n, 'int32');
out.fallback = -ones(1, n, 'int32');
out.lambda = nan(1, n, 'single');
out.p_bat_w = nan(1, n, 'single');
out.cycles = zeros(1, n, 'uint32');
out.h = nan(101, n, 'single');
out.ok = false(1, n);
for i = 1:n
    if numel(fails) >= max_fail, break, end
    try
        r = link.step(vec.in(:, i), src, true);
        out.idx(i) = r.idx;
        out.fallback(i) = r.fallback;
        out.lambda(i) = r.lambda;
        out.p_bat_w(i) = r.p_bat_w;
        out.cycles(i) = r.cycles;
        out.h(:, i) = r.h(:);
        out.ok(i) = true;
    catch err
        fails{end+1} = sprintf('%s record %d: %s', name, i - 1, err.message); %#ok<AGROW>
    end
    if mod(i, 1000) == 0, fprintf('%s %d/%d\n', name, i, n); end
end
end

%% Checks (the same as the C tests; single precision where they use float)
function e = bit_equal(a, b)
e = typecast(single(a(:)), 'uint32') == typecast(single(b(:)), 'uint32');
end

function r = check_ocv(vec, b, max_print)
% test_ocv.c: |c - m| <= 1e-6 * |m|.
n = numel(vec.soc);
c = b.v;
m = vec.v;
err = abs(c - m);
good = b.ok & (err <= single(1e-6) * abs(m));
exact = b.ok & reshape(bit_equal(c, m), 1, []);
r.hard = nnz(~good);
r.lines = {sprintf('ocv: %d records, %d bit-exact, max |error| %.3g V, %d hard failures', ...
    n, nnz(exact), max_nan(err(b.ok)), r.hard)};
r.lines = [r.lines, first_failures('ocv', find(~good), @(i) sprintf('soc %.9g: board %.9g, MATLAB %.9g', ...
    vec.soc(i), c(i), m(i)), max_print)];
end

function r = check_costate(name, vec, b, tol, max_print)
% test_costate_lut.c / test_costate_nn.c: |c - m| <= tol * peak.
n = size(vec.q, 2);
peak = max(abs(vec.lambda));
c = b.lambda;
m = vec.lambda;
err = abs(c - m);
good = b.ok & (err <= single(tol) * peak);
exact = b.ok & reshape(bit_equal(c, m), 1, []);
r.hard = nnz(~good);
r.lines = {sprintf('%s: %d records, %d bit-exact, max |error|/peak %.3g (peak %.6g), %d hard failures', ...
    name, n, nnz(exact), max_nan(err(b.ok) / peak), peak, r.hard)};
r.lines = [r.lines, first_failures(name, find(~good), @(i) sprintf('lambda board %.9g, MATLAB %.9g', ...
    c(i), m(i)), max_print)];
end

function r = check_step(name, vec, b, tol, max_print)
% Matches test/test_pmp.c, record by record.
kind_name = {'US06', 'LA92', 'random', 'edge'};
u_w = single(-50000 + 1500 * (0:100)).';          % u_candidate
inv_eta = single(1 / 0.95);                       % INV_ETA
inv_e = single(4.47915795e-07);                   % INV_E_SC
n = size(vec.in, 2);
peak = max(abs(vec.lambda));
st = struct('records', 0, 'exact', 0, 'near_tie', 0, 'fallback', 0, 'h_pairs', 0, 'h_exact', 0, ...
    'mask', 0, 'max_h_rel', single(0), 'max_lam', single(0));
st = repmat(st, 1, 4);
lg = struct('n', 0, 'msgs', {{}});     % hard failures counted and the first few described
near = {};

for i = 1:n
    if vec.kind(i) < 0 || vec.kind(i) > 3 || vec.idx(i) < 0 || vec.idx(i) > 100
        lg.n = lg.n + 1;
        if lg.n <= max_print
            lg.msgs{end+1} = sprintf('  HARD FAIL record %d: bad kind %d or idx %d in the vector file', ...
                i - 1, vec.kind(i), vec.idx(i));
        end
        continue
    end
    k = double(vec.kind(i)) + 1;
    if ~b.ok(i)
        st(k).records = st(k).records + 1;
        lg = hard_fail(lg, vec, i, max_print, 'no reply from the board');
        continue
    end
    s = st(k);
    p_req = vec.in(5, i);
    c_idx = double(b.idx(i));
    m_idx = double(vec.idx(i));
    s.records = s.records + 1;
    s.fallback = s.fallback + (b.fallback(i) ~= 0);

    % 1. Both sides must agree on whether anything was feasible.
    if b.fallback(i) ~= vec.fallback(i)
        lg = hard_fail(lg, vec, i, max_print, 'fallback is %d, MATLAB has %d', b.fallback(i), vec.fallback(i));
    end

    % 2. Decision: identical, or a near-tie in the MATLAB Hamiltonian.
    if c_idx < 0 || c_idx > 100
        lg = hard_fail(lg, vec, i, max_print, 'idx %d is out of range', c_idx);
        st(k) = s;
        continue
    end
    if c_idx == m_idx
        s.exact = s.exact + 1;
    else
        h_c = vec.h(c_idx + 1, i);      % MATLAB H at the board's choice
        h_m = vec.h(m_idx + 1, i);      % MATLAB H at the MATLAB choice
        if isfinite(h_c) && abs(h_c - h_m) <= single(1e-6) * max(single(1), abs(h_m))
            s.near_tie = s.near_tie + 1;
            near{end+1} = sprintf(['  near-tie, record %d (%s): in = [soc_bat %.6g, soc_sc %.6g, T %.6g, ' ...
                'T_env %.6g, p_req %.6g, f %.6g]\n    board idx %d, MATLAB idx %d; MATLAB H %.9g vs %.9g; ' ...
                'board H %.9g vs %.9g'], i - 1, kind_name{k}, vec.in(1, i), vec.in(2, i), vec.in(3, i), ...
                vec.in(4, i), vec.in(5, i), vec.in(6, i), c_idx, m_idx, h_c, h_m, ...
                b.h(c_idx + 1, i), b.h(m_idx + 1, i)); %#ok<AGROW>
        else
            lg = hard_fail(lg, vec, i, max_print, 'idx %d vs MATLAB %d, MATLAB H %.9g vs %.9g', c_idx, m_idx, h_c, h_m);
        end
    end

    % 3. Power follows the index.
    if typecast(b.p_bat_w(i), 'uint32') ~= typecast(u_w(c_idx + 1), 'uint32')
        lg = hard_fail(lg, vec, i, max_print, 'p_bat_w %.9g is not u_candidate[%d]', b.p_bat_w(i), c_idx);
    end
    if c_idx == m_idx && typecast(b.p_bat_w(i), 'uint32') ~= typecast(vec.p_bat_w(i), 'uint32')
        lg = hard_fail(lg, vec, i, max_print, 'p_bat_w %.9g vs MATLAB %.9g', b.p_bat_w(i), vec.p_bat_w(i));
    end

    % 4. Co-state.
    lam_err = abs(b.lambda(i) - vec.lambda(i));
    s.max_lam = max(s.max_lam, lam_err / peak);
    if ~(lam_err <= single(tol) * peak)
        lg = hard_fail(lg, vec, i, max_print, 'lambda %.9g vs MATLAB %.9g', b.lambda(i), vec.lambda(i));
    end

    % 5. Hamiltonian of every candidate. Forward error bound: H = L + lambda*d_s can
    % cancel when L and lambda*d_s are large with opposite signs, so 1 ULP of rounding
    % scales with |H| + |lambda*d_s|, not just the post-cancellation |H| (see test_pmp.c).
    c = b.h(:, i);
    mj = vec.h(:, i);
    nan_any = isnan(c) | isnan(mj);
    fin_c = isfinite(c);
    fin_m = isfinite(mj);
    for j = find(nan_any).'
        lg = hard_fail(lg, vec, i, max_print, 'H[%d] is NaN (board %.9g, MATLAB %.9g)', j - 1, c(j), mj(j));
    end
    both = ~nan_any & fin_c & fin_m;
    err = abs(c - mj);
    p_s = p_req - u_w;
    ds_bound = single(2) * abs(p_s) * inv_eta * inv_e;
    term_scale = single(1) + abs(mj) + abs(vec.lambda(i)) * ds_bound;
    h_tol = single(1e-5) * term_scale + lam_err * ds_bound;
    s.h_pairs = s.h_pairs + nnz(both);
    s.h_exact = s.h_exact + nnz(both & bit_equal(c, mj));
    if any(both)
        s.max_h_rel = max(s.max_h_rel, max(err(both) ./ (single(1) + abs(mj(both)))));
    end
    for j = find(both & ~(err <= h_tol)).'
        lg = hard_fail(lg, vec, i, max_print, 'H[%d] %.9g vs MATLAB %.9g', j - 1, c(j), mj(j));
    end
    mask = ~nan_any & (fin_c ~= fin_m);
    s.mask = s.mask + nnz(mask);
    for j = find(mask).'
        if j == c_idx + 1 || j == m_idx + 1
            lg = hard_fail(lg, vec, i, max_print, 'H[%d] feasibility differs on a chosen candidate (board %.9g, MATLAB %.9g)', ...
                j - 1, c(j), mj(j));
        end
    end
    st(k) = s;
end

r.hard = lg.n;
r.lines = near;
for k = 1:4
    s = st(k);
    pct = 100 * s.h_exact / max(s.h_pairs, 1);
    r.lines{end+1} = sprintf(['%s kind %d (%s): %d records, %d exact decisions, %d near-ties, %d fallback, ' ...
        'H %.2f%% bit-exact (%d of %d), max H rel err %.3g, %d mask mismatches, max lambda err/peak %.3g'], ...
        name, k - 1, kind_name{k}, s.records, s.exact, s.near_tie, s.fallback, pct, s.h_exact, ...
        s.h_pairs, double(s.max_h_rel), s.mask, double(s.max_lam));
end
r.lines = [r.lines, lg.msgs];
r.lines{end+1} = sprintf('%s: %d hard failures', name, lg.n);
r.stats = st;
end

function lg = hard_fail(lg, vec, i, max_print, fmt, varargin)
% Count one hard failure of STEP record i and keep the text of the first max_print.
lg.n = lg.n + 1;
if lg.n <= max_print
    kind_name = {'US06', 'LA92', 'random', 'edge'};
    lg.msgs{end+1} = sprintf('  HARD FAIL record %d (%s): %s', i - 1, kind_name{vec.kind(i) + 1}, sprintf(fmt, varargin{:}));
end
end

%% Cycle statistics of the timed STEP call
function lines = cycle_table(b1, v1, b2, v2, f_clk)
us = 1e6 / f_clk;
kind_name = {'US06', 'LA92', 'random', 'edge'};
lines = {sprintf('Timed pmp_step call (DWT cycles, h = NULL, interrupts off), core clock %.0f MHz:', f_clk / 1e6), ...
    sprintf('%-8s %-12s %6s %9s %11s %9s %9s %10s %9s', 'source', 'kind', 'n', 'min', 'mean', 'max', ...
    'min us', 'mean us', 'max us')};
srcs = {'table', 'network'};
bs = {b1, b2};
vs = {v1, v2};
for s = 1:2
    cyc_all = [];
    for k = 0:3
        sel = bs{s}.ok & (vs{s}.kind == k);
        cyc_all = [cyc_all, double(bs{s}.cycles(sel))]; %#ok<AGROW>
        lines{end+1} = cycle_row(srcs{s}, sprintf('%d %s', k, kind_name{k + 1}), double(bs{s}.cycles(sel)), us); %#ok<AGROW>
    end
    lines{end+1} = cycle_row(srcs{s}, 'all', cyc_all, us); %#ok<AGROW>
end
end

function line = cycle_row(src, label, c, us)
if isempty(c)
    line = sprintf('%-8s %-12s %6d', src, label, 0);
else
    line = sprintf('%-8s %-12s %6d %9d %11.1f %9d %9.2f %10.2f %9.2f', src, label, numel(c), ...
        min(c), mean(c), max(c), min(c) * us, mean(c) * us, max(c) * us);
end
end

%% Helpers
function lines = first_failures(name, idx, describe, max_print)
lines = {};
for q = 1:min(numel(idx), max_print)
    lines{end+1} = sprintf('  HARD FAIL %s record %d: %s', name, idx(q) - 1, describe(idx(q))); %#ok<AGROW>
end
end

function m = max_nan(x)
if isempty(x)
    m = 0;
else
    m = double(max(x));
end
end

function s = iff(cond, a, b)
if cond, s = a; else, s = b; end
end

function o = costate_out(vec, b)
o = struct('q', vec.q, 'lambda_matlab', vec.lambda, 'lambda_board', b.lambda, 'ok', b.ok);
end

function o = step_out(vec, b)
% The 101-candidate Hamiltonians are left out (7 MB per run): the summary holds their
% comparison, and a rerun reproduces them.
o = struct('in', vec.in, 'kind', vec.kind, 'idx_matlab', vec.idx, 'fallback_matlab', vec.fallback, ...
    'lambda_matlab', vec.lambda, 'p_bat_w_matlab', vec.p_bat_w, ...
    'idx_board', b.idx, 'fallback_board', b.fallback, 'lambda_board', b.lambda, ...
    'p_bat_w_board', b.p_bat_w, 'cycles', b.cycles, 'ok', b.ok);
end
