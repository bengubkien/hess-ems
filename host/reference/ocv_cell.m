function v = ocv_cell(soc, c)
%OCV_CELL Cell open-circuit voltage from the per-segment pchip cubics, as in the firmware.
%   V = OCV_CELL(SOC, C) evaluates the LFP curve of storage_physics.ocv for one
%   cell. SOC is clamped to [0, 1]; the segment is the last breakpoint not above
%   SOC (the final segment also covers SOC = 1). Multiply by C.N_series for the pack.

bp = c.ocv_bp;
s = min(max(soc, bp(1)), bp(end));
i = 1;
while i < numel(bp) - 1 && s >= bp(i + 1)
    i = i + 1;
end
dx = s - bp(i);
k = c.ocv_coef(i, :);
v = ((k(1) * dx + k(2)) * dx + k(3)) * dx + k(4);
end
