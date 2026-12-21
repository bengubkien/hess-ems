%% Write the MATLAB test vectors for the C unit tests
% EXPORT_TEST_VECTORS evaluates the 32-bit reference (host/reference/, stable
% current form) at float inputs and writes the records described in
% test/vectors.h to test/data/:
%
%   ocv.bin       cell OCV, SoC from -0.05 to 1.05 plus every breakpoint
%   lut.bin       table look-up at random points, grid nodes, cell faces, box corners
%   nn.bin        network at random points and box corners
%   step_lut.bin  full decisions with the table
%   step_nn.bin   full decisions with the network
%
% Step vectors: every state of the phase 1 reference trajectories (US06, LA92),
% random states, and edge cases (bounds, clamping, ceiling, regeneration past
% the candidate range, no feasible candidate). Inputs are rounded to float
% first, and the reference is evaluated at exactly those floats.

clear; clc;
[params, paths] = setup_paths();
table = load(fullfile(paths.artifacts, 'lut_da_9x31x26x26.mat'));
controller = load(fullfile(paths.artifacts, 'controller_da.mat'));
phase1 = load(fullfile(paths.results, 'phase1', 'phase1.mat'));
out_dir = fullfile(paths.root, 'test', 'data');
if ~isfolder(out_dir), mkdir(out_dir); end
rng(20261019);
p = params;
p.T_env = 40;
c_lut = dapmp_constants(p, table, 'single', true);
c_nn = dapmp_constants(p, controller, 'single', true);
lo = double(c_lut.in_lo);
hi = double(c_lut.in_hi);

%% OCV
soc = single([linspace(-0.05, 1.05, 2001), double(c_lut.ocv_bp)]);
v = arrayfun(@(s) ocv_cell(s, c_lut), soc);
write_records(fullfile(out_dir, 'ocv.bin'), {soc(:), v(:)});

%% Table look-up (queries already clamped)
g = table.grid;
axes = {g.SOC_LiB, g.SOC_SC, g.T_LiB, g.f};
random_q = lo + (hi - lo) .* rand(4, 5000);
[a1, a2, a3, a4] = ndgrid(axes{1}, axes{2}([1 2 16 30 31]), axes{3}([1 2 13 25 26]), ...
    axes{4}([1 2 25 26]));
node_q = [a1(:), a2(:), a3(:), a4(:)].';
face_q = random_q(:, 1:1000);                  % One coordinate pinned to a node.
for i = 1:size(face_q, 2)
    d = mod(i - 1, 4) + 1;
    face_q(d, i) = axes{d}(randi(numel(axes{d})));
end
corner_q = lo + (hi - lo) .* double(dec2bin(0:15, 4).' == '1');
q = single([random_q, node_q, face_q, corner_q]);
lam = zeros(1, size(q, 2), 'single');
for i = 1:size(q, 2)
    lam(i) = costate_lut(q(:, i), c_lut);
end
write_records(fullfile(out_dir, 'lut.bin'), {q.', lam(:)});

%% Network (queries already clamped)
q = single([lo + (hi - lo) .* rand(4, 3000), corner_q]);
lam = zeros(1, size(q, 2), 'single');
for i = 1:size(q, 2)
    lam(i) = costate_nn(q(:, i), c_nn);
end
write_records(fullfile(out_dir, 'nn.bin'), {q.', lam(:)});

%% Step inputs [soc_bat, soc_sc, temp_c, t_env_c, p_req_w, f_kw] and kinds
traj_in = {};
traj_kind = [];
cycle_names = {'US06', 'LA92'};
for ci = 1:2
    for src = ["table", "network"]
        r = phase1.results.(cycle_names{ci}).ref.(src);
        f = build_driving_profile.forecast(r.P_load / 1000, 120);
        N = numel(f);
        traj_in{end+1} = [r.x.', 40 * ones(N, 1), r.P_load(:), f(:)]; %#ok<SAGROW>
        traj_kind(end+1) = ci - 1; %#ok<SAGROW>
    end
end
n_random = 2000;
random_in = [lo(1) + (hi(1) - lo(1)) * rand(n_random, 1), ...
    lo(2) + (hi(2) - lo(2)) * rand(n_random, 1), ...
    lo(3) + (hi(3) - lo(3)) * rand(n_random, 1), ...
    25 + 15 * (rand(n_random, 1) > 0.5), ...
    -50e3 + 150e3 * rand(n_random, 1), ...
    lo(4) + (hi(4) - lo(4)) * rand(n_random, 1)];
soc_sc = [0.04, 0.05, 0.0501, 0.15, 0.5, 0.9, 0.99, 1.0];
temp = [20, 25, 40, 52, 56, 60, 65];
p_req = [-60e3, -20e3, 0, 13.5e3, 60e3, 120e3];
soc_bat = [0.05, 0.1, 0.5, 0.9, 0.95];
f_kw = [-8, -5, 0, 10, 30, 35];
[S, T, P] = ndgrid(soc_sc, temp, p_req);
n_edge = numel(S);
k = (0:n_edge - 1).';
edge_in = [soc_bat(mod(k, 5) + 1).', S(:), T(:), 25 + 15 * mod(k, 2), P(:), ...
    f_kw(mod(k, 6) + 1).'];
edge_in = [edge_in; 0.5, 0.05, 40, 40, 150e3, 30; 0.5, 1.0, 40, 40, -80e3, -5];   % No feasible candidate.

%% Step expectations, one file per co-state source
sources = struct('file', {'step_lut.bin', 'step_nn.bin'}, 'src', {"table", "network"}, ...
    'data', {table, controller});
for si = 1:2
    blocks_in = [traj_in(si:2:end), {random_in, edge_in}];
    kinds = [traj_kind(si:2:end), 2, 3];
    inputs = [];
    kind = [];
    for b = 1:numel(blocks_in)
        inputs = [inputs; blocks_in{b}]; %#ok<AGROW>
        kind = [kind; kinds(b) * ones(size(blocks_in{b}, 1), 1)]; %#ok<AGROW>
    end
    inputs = single(inputs);
    n = size(inputs, 1);
    [idx, fallback] = deal(zeros(n, 1, 'int32'));
    [lam, p_bat] = deal(zeros(n, 1, 'single'));
    H = zeros(n, 101, 'single');
    cache = containers.Map('KeyType', 'double', 'ValueType', 'any');
    for i = 1:n
        t_env = double(inputs(i, 4));
        if ~isKey(cache, t_env)
            pt = params;
            pt.T_env = t_env;
            cache(t_env) = dapmp_constants(pt, sources(si).data, 'single', true);
        end
        x = double(inputs(i, 1:3)).';
        [j, P, l, h] = dapmp_step(x, double(inputs(i, 5)), double(inputs(i, 6)), cache(t_env));
        idx(i) = j - 1;
        fallback(i) = all(isinf(h));
        lam(i) = l;
        p_bat(i) = P;
        H(i, :) = h;
    end
    write_records(fullfile(out_dir, sources(si).file), ...
        {inputs, int32(kind), idx, fallback, lam, p_bat, H});
    fprintf('%s: %d vectors (%d fallback)\n', sources(si).file, n, nnz(fallback));
end

%% Local functions
function write_records(file, blocks)
%WRITE_RECORDS Write N records; block b is an N-by-k array of single or int32.
n = size(blocks{1}, 1);
bytes = zeros(0, n, 'uint8');
for b = 1:numel(blocks)
    B = blocks{b};
    assert(size(B, 1) == n && (isa(B, 'single') || isa(B, 'int32')), ...
        'export_test_vectors:block', 'Block %d must be N-by-k single or int32.', b);
    raw = typecast(reshape(B.', [], 1), 'uint8');
    bytes = [bytes; reshape(raw, 4 * size(B, 2), n)]; %#ok<AGROW>
end
fid = fopen(file, 'w');
fwrite(fid, bytes, 'uint8');
fclose(fid);
fprintf('Wrote %s: %d records of %d bytes\n', file, n, size(bytes, 1));
end
