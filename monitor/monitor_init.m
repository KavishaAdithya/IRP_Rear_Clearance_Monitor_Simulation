function mon = monitor_init(p)
% monitor_init  Empty monitor memory at wake-up. Input: p. Output: struct mon.
%   The monitor is the CA2 design written as code. It sees ONLY sensor
%   readings (ranges, angles, valid flags, sample times), never the true gaps
%   or the container pose (Guide §4).
%   mon.rng_buf  N x 4 last N ranger frames [m], newest in the last row,
%                NaN = invalid frame. Starts all NaN (no frame yet).
%   mon.warn     memory of the warning logic (step 5b), see warning_logic.m.

mon.rng_buf = NaN(p.proc.rng_avg_N, p.rng.n);
mon.flt = fault_layers('init', p);                % step 9b fault layers (used with p.flt.layers_on)

% Warning logic memory (step 5b).
w.rng_on   = false(2, p.rng.n);   % ranger flags [caution; stop] per ranger, with hysteresis
w.lid_conf = NaN(1, 4);           % LiDAR confirmed flags [rear caution, rear stop,
                                  %   corner caution, corner stop]; NaN = not known yet
w.lid_pend = NaN(1, 4);           % value waiting for confirmation
w.lid_cnt  = zeros(1, 4);         % agreeing scans counted for that value
w.t_last_face = -Inf;             % time of the last scan that found the rear face [s]
w.started  = false;               % both gaps known once (lamp may leave OFF, A33)
w.t_trig   = -Inf(1, 4);          % last time each warning was triggered [rear stop, lateral
                                  %   stop, rear caution, lateral caution] (switch-off hold, A49)
% Delay lines (A32): one row per 10 ms step; the oldest row leaves first.
w.t_rng_on = NaN;                 % since when a ranger gap is available (start-up rule, A58)
w.su_deg   = false;               % start-up degraded, latched (D21, D22)
w.d_rng = round((p.lat.resid_ranger + p.lat.lamp) / p.sim.dt);   % 3 steps = 30 ms
w.d_lid = round((p.lat.resid_lidar  + p.lat.lamp) / p.sim.dt);   % 7 steps = 70 ms
w.d_av  = round(p.lat.lamp / p.sim.dt);                          % 2 steps = 20 ms
w.q_rng = zeros(w.d_rng, 2);      % [any lateral caution, any lateral stop] from rangers
w.q_lid = NaN(w.d_lid, 4);        % LiDAR confirmed flags
w.q_av  = zeros(w.d_av, 2);       % [any ranger gap available, LiDAR rear face fresh]
w.q_deg = zeros(w.d_av, 1);       % fault degraded (step 9b), same 20 ms lamp delay (Table 14)
mon.warn = w;
end
