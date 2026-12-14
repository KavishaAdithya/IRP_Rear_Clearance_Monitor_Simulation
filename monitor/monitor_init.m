function mon = monitor_init(p)
% monitor_init  Empty monitor memory at wake-up. Input: p. Output: struct mon.
%   The monitor is the CA2 design written as code. It sees ONLY sensor
%   readings (ranges, angles, valid flags, sample times), never the true gaps
%   or the container pose (Guide §4).
%   mon.rng_buf  N x 4 last N ranger frames [m], newest in the last row,
%                NaN = invalid frame. Starts all NaN (no frame yet).

mon.rng_buf = NaN(p.proc.rng_avg_N, p.rng.n);
end
