function lambda = costate_lut(q, c)
%COSTATE_LUT Multilinear look-up of lambda_SC in the 16-bit table, as in the firmware.
%   LAMBDA = COSTATE_LUT(Q, C) takes a query Q = [SoC_LiB; SoC_SC; T; f] already
%   clamped to the table box, and the table fields of DAPMP_CONSTANTS. The flat
%   table is in MATLAB (column-major) order, so the 0-based flat index of node
%   (i1, i2, i3, i4) is i1 + n1*(i2 + n2*(i3 + n3*i4)), which is exactly what
%   the C code uses. The 16 corner codes are interpolated first and scaled once:
%   lambda = scale*q_interp + offset, which equals interpolating the scaled
%   values because the scaling is affine.

n = c.lut_n;
t = (q - c.lut_lo) .* c.lut_inv_step;
i = floor(t);
i = min(max(i, 0), cast(n - 2, 'like', t));   % Upper face uses the last cell, weight 1.
w = t - i;
i = double(i);
stride = [1; n(1); n(1)*n(2); n(1)*n(2)*n(3)];
base = sum(i .* stride);

% Gather the 16 corners; bit d of the corner number selects the upper node on axis d.
v = zeros(16, 1, 'like', t);
for corner = 0:15
    bits = bitget(corner, 1:4).';
    v(corner + 1) = cast(c.lut_q(base + sum(bits .* stride) + 1), 'like', t);
end

% Collapse one axis at a time: 8 lerps on axis 1, 4 on axis 2, 2 on axis 3, 1 on axis 4.
for d = 1:4
    lower = v(1:2:end);
    upper = v(2:2:end);
    v = lower + w(d) * (upper - lower);
end
lambda = c.lut_scale * v + c.lut_offset;
end
