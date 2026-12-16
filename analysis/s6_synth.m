function out = s6_synth(rear, lat, lamp, off, p)
% s6_synth  Made-up run log for the step 6 scoring hand tests (S6_scoring).
%   Inputs: true rear and lateral gap per step (K x 1) [m], lamp state per
%   step (p.lamp codes), off = [rear, lateral] offset of the LiDAR estimate
%   (estimate = truth + off; + reads high), p.
%   Output: out with the log fields score_run reads, and out.mon (the
%   monitor's readings): a face scan every 10th step (sampled at delivery,
%   t_meas = 0), no ranger flags. Nothing is simulated.
K = numel(rear);  t = (0:K-1)' * p.sim.dt;  z = zeros(K, 1);
lg = struct('t', t, 'x', rear(:), 'y', lat(:), 'psi', z, 'gamma', z, 'v', z, ...
            'rear_gap', rear(:), 'lat_gap', lat(:), 'lamp', lamp(:), 'corr', z);
sk = (p.sim.lid_every:p.sim.lid_every:K)';
mon = struct('t', t, 'lamp', lamp(:), 'w_rng_c', false(K, p.rng.n), 'w_rng_s', false(K, p.rng.n), ...
             'scan_t', t(sk), 'scan_k', sk, 'lid_ok', true(numel(sk), 1), ...
             'rear_gap', rear(sk) + off(1), 'corner_gap', lat(sk) + off(2), 't_meas', zeros(numel(sk), 1));
out = struct('log', lg, 'mon', mon, 'reason', 'stopped', 'off_target', false, 'n_corr', 0);
end
