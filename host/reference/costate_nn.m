function lambda = costate_nn(q, c)
%COSTATE_NN Network forward pass for lambda_SC, as in the firmware.
%   LAMBDA = COSTATE_NN(Q, C) takes a query Q = [SoC_LiB; SoC_SC; T; f] already
%   clamped to the deployment box, and the network fields of DAPMP_CONSTANTS.
%   It standardizes the inputs, runs the 4-64-64-64-1 tanh network, undoes the
%   target standardization and the asinh compression, and clamps to the
%   labelled range, as build_costate_lut.predict does.

z = (q - c.nn_mu) .* c.nn_inv_sigma;
h = tanh(c.W1 * z + c.b1);
h = tanh(c.W2 * h + c.b2);
h = tanh(c.W3 * h + c.b3);
y = c.W4 * h + c.b4;
lambda = c.t_scale * sinh(y * c.t_sigma + c.t_mu);
lambda = min(max(lambda, c.t_lo), c.t_hi);
end
