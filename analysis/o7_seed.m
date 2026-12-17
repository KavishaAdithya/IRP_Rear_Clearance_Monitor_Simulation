function [s_run, s_flt] = o7_seed(p, set, group, j)
% o7_seed  Step 9d seeds (A8): the run's own draws and noise, and the fault
%   draw (sensor, size, onset). Never overlaps the O6 / 9c seeds (+8000 + i)
%   or the calibration seeds (+9000 + i).
s_run = p.runs.seed_base + p.o7.seed_offset + 10000 * (set - 1) + 1000 * group + j;
s_flt = s_run + 500000;
end
