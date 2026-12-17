function e = o6_errors(out, p)
% o6_errors  Reading errors of one closed-loop run against the truth (R3,
%   +-15 cm; O4 "Monte Carlo" column). Read after the run from the log, so
%   the monitor never sees the truth. Output e (largest |error| per run, m):
%     rear    LiDAR rear-gap estimate vs the true rear gap at the scan's
%             sample time (scan_t + t_meas; truth interpolated in time)
%     corner  LiDAR corner gap "a" vs the true y of the rear near corner
%             (reads up to 8 cm high by design near the wall: A28)
%     rng     ranger filtered gap (mean of the valid frames among the last
%             N = 4, A30, as the monitor uses) vs the true gap from that
%             ranger to the container NEAR SIDE, wherever the ranger is
%             beside the side and at least p.o6.err_end_band from either
%             end (A48). At an end the beam (2 deg) and the 40 ms window
%             straddle the end, and the true gap at x_i jumps along the
%             slanted rear face (up to 2.4 m): that is coverage (O5, S4e),
%             not reading error. The N frames after the heading is
%             straightened at rest (D16, A35) are also skipped.
%     n_over  estimates of all three kinds with |error| > 15 cm (R3)
%     n       number of estimates compared
lg = out.log;  M = out.mon;  t = lg.t(:);
ok = M.lid_ok(:);
ts = M.scan_t(ok) + M.t_meas(ok);
er = M.rear_gap(ok) - interp1(t, lg.rear_gap(:), ts);
ec = M.corner_gap(ok) - (interp1(t, lg.y(:), ts) - p.site.wall_y);
% Ranger filtered readings (A30): mean of the valid frames in the last N.
N = p.proc.rng_avg_N;  R = lg.rng_range;  V = lg.rng_valid;  K = size(R, 1);
R(~V) = 0;
cs = cumsum([zeros(1, size(R, 2)); R]);  cv = cumsum([zeros(1, size(R, 2)); double(V)]);
k = (1:K)';  k0 = max(k - N, 0);
sumR = cs(k + 1, :) - cs(k0 + 1, :);  nV = cv(k + 1, :) - cv(k0 + 1, :);
filt = sumR ./ nV;  filt(nV == 0) = NaN;
% Near-side truth at each ranger: y + (x_i - x_r) tan(psi), inside the
% side's x span less the end band (A48).
xi = p.rng.x(:)';  cps = cos(lg.psi(:));  b = p.o6.err_end_band;
side = lg.y(:) + (xi - lg.x(:)) .* tan(lg.psi(:)) - p.site.wall_y;
inside = (xi >= lg.x(:) + b) & (xi <= lg.x(:) + out.run.L * cps - b);
% Skip the N frames after the heading is straightened at rest (D16, A35):
% the side jumps up to (x_i - x_r) tan(psi) in one step, an idealisation,
% and the 40 ms window needs N frames to catch up (A48).
jump = [false; abs(diff(lg.psi(:))) > 1e-12];
after = conv(double(jump), ones(N, 1));  after = after(1:K) > 0;
side(~inside | repmat(after, 1, numel(xi))) = NaN;
eg = filt - side;
eg = eg(isfinite(eg));
e.rear = max([0; abs(er(isfinite(er)))]);
e.corner = max([0; abs(ec(isfinite(ec)))]);
e.rng = max([0; abs(eg(:))]);
tol = p.req.R3_tol;
e.n_over = sum(abs(er) > tol) + sum(abs(ec) > tol) + sum(abs(eg(:)) > tol);
e.n = sum(isfinite(er)) + sum(isfinite(ec)) + numel(eg);
end
