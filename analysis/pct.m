function v = pct(x, q)
% pct  q-th percentile (0-100) of the finite values of x, by linear
%   interpolation between sorted values (same rule as MATLAB's prctile, but
%   base MATLAB only: prctile needs the Statistics Toolbox). NaN if empty.
x = sort(x(isfinite(x(:))));
n = numel(x);
if n == 0, v = NaN; return; end
if n == 1, v = x; return; end
r = q / 100 * n + 0.5;                 % rank on the prctile grid
r = min(max(r, 1), n);
lo = floor(r);  hi = min(lo + 1, n);
v = x(lo) + (r - lo) * (x(hi) - x(lo));
end
