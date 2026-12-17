function varargout = preprocess(mode, varargin)
% preprocess  Monitor filtering, CA2 §6.9 (step 5a).
%   [mon, rf] = preprocess('rng', mon, range, valid, p)
%       One 10 ms ranger frame. range, valid: 1 x 4 as sent by L1-L4 [m].
%       rf.gap    1 x 4 filtered lateral gap [m] = mean of the valid frames
%                 among the last N = 4 (A30); NaN = unavailable
%       rf.n_used 1 x 4 number of frames in that mean (0-4)
%   lp = preprocess('lid', range, angle, t_offset, p)
%       One LiDAR scan. range, angle, t_offset: 1 x 3200 as sent by the S3
%       (range NaN = no return; angle [rad] anticlockwise from +x, sensor
%       reports it; t_offset [s] before delivery, known from the angle).
%       Steps: median filter (window 3, A6) -> points from the NOMINAL post
%       position -> mask wall (A28) and building/platform side (x < 0) ->
%       split into clusters (A29) -> keep the nearest cluster of >= 5 points
%       -> split it at its corners (A31); the longest piece running along y
%       gives the rear-face line; the face is grown from it through the
%       cluster, point by point, while points stay within 5 cm of the line
%       (3.5 cm point error + 1.5 cm for the fitted line's own error, A31, D20).
%       lp.ok        true if such a cluster exists
%       lp.xy        K x 2 cluster points in the bay frame [m]
%       lp.t_offset  K x 1 their sample times [s] (<= 0)
%       lp.n_kept    points left after masking;  lp.n_clusters clusters >= 5 pts

switch mode
    case 'rng'
        [varargout{1}, varargout{2}] = rng_frame(varargin{:});
    case 'lid'
        varargout{1} = lid_scan(varargin{:});
    otherwise
        error('preprocess: unknown mode %s', mode);
end
end


function [mon, rf] = rng_frame(mon, range, valid, p)
r = range(:)';
r(~valid) = NaN;                                    % invalid frame -> no value
mon.rng_buf = [mon.rng_buf(2:end, :); r];           % drop oldest, add newest
ok = ~isnan(mon.rng_buf);                           % N x 4
rf.n_used = sum(ok, 1);
s = mon.rng_buf;  s(~ok) = 0;
rf.gap = sum(s, 1) ./ rf.n_used;                    % 0/0 = NaN when none valid
rf.gap(rf.n_used == 0) = NaN;
% Ranger sits on the wall line and fires along +y, so range = lateral gap.
rf.gap = rf.gap + p.rng.y - p.site.wall_y;
end


function lp = lid_scan(range, angle, t_offset, p)
r = double(range(:)');
a = angle(:)';
r = median_nan(r, p.proc.lid_median_win);

ok = ~isnan(r);
x = p.lid.x + r .* cos(a);                          % nominal post position: the
y = p.lid.y + r .* sin(a);                          % monitor cannot know the mount error
keep = ok & (y > p.site.wall_y + p.proc.lid_wall_mask) & (x > p.site.platform_x);

% Order the samples as the sensor takes them: from its 0 deg direction (the
% building back face, D5) round the circle. The seam then falls on masked
% building points and never splits the container.
order = mod(p.lid.rot_dir * (a - deg2rad(p.lid.heading0_deg)), 2 * pi);
[~, srt] = sort(order);
idx = srt(keep(srt));
lp.n_kept = numel(idx);
lp.ok = false;  lp.xy = zeros(0, 2);  lp.t_offset = zeros(0, 1);  lp.n_clusters = 0;
if isempty(idx), return; end

P = [x(idx)', y(idx)'];
step = sqrt(sum(diff(P, 1, 1).^2, 2));              % distance to the next kept point
cut = [0; find(step > p.proc.lid_split); numel(idx)];
best = [];  best_r = Inf;
for c = 1:numel(cut) - 1
    m = cut(c) + 1 : cut(c + 1);
    if numel(m) < p.proc.lid_cluster_min, continue; end
    lp.n_clusters = lp.n_clusters + 1;
    rmin = min(r(idx(m)));
    if rmin < best_r, best_r = rmin; best = m; end  % nearest object wins
end
if isempty(best), return; end
% The cluster can hold the rear face and part of the near side (when the
% post is nearer the wall than the rear corner, yaw < 0). Split it at its
% corners and keep the rear face: the piece running more along y than x.
Q = P(best, :);
segs = split_corners(Q, 1, size(Q, 1), p.proc.lid_corner_tol);
along_y = false(size(segs, 1), 1);
for s = 1:size(segs, 1)
    d = Q(segs(s, 2), :) - Q(segs(s, 1), :);
    along_y(s) = abs(d(2)) > abs(d(1));
end
len = sqrt(sum((Q(segs(:, 2), :) - Q(segs(:, 1), :)).^2, 2));
len(~along_y) = -1;
[lmax, s0] = max(len);
if lmax <= 0, return; end
% The longest along-y piece fixes the rear-face line. Noise can put the
% split a little off the true corner, so the face is then grown from the
% middle of that piece through the cluster, in scan order, keeping points
% within lid_face_tol of the line. It stops at the second off-line point in
% a row (a single noisy point is skipped, not kept). The near side leaves
% the line at the corner, so it is never taken in.
i1 = segs(s0, 1);  i2 = segs(s0, 2);
cm = [ones(i2 - i1 + 1, 1), Q(i1:i2, 2)] \ Q(i1:i2, 1);            % x = c + m*y
dev = abs(Q(:, 1) - cm(1) - cm(2) * Q(:, 2)) / sqrt(1 + cm(2)^2);  % distance to the line
on = dev <= p.proc.lid_face_tol;
mid = round((i1 + i2) / 2);
keep_f = false(size(Q, 1), 1);
for dirn = [-1, 1]
    miss = 0;  j = mid;
    while j >= 1 && j <= size(Q, 1)
        if on(j), keep_f(j) = true; miss = 0; else, miss = miss + 1; end
        if miss >= 2, break; end
        j = j + dirn;
    end
end
face = find(keep_f)';
if numel(face) < p.proc.lid_cluster_min, return; end
lp.ok = true;
lp.xy = Q(face, :);
tb = t_offset(idx(best));
lp.t_offset = tb(face)';
end


function segs = split_corners(Q, i1, i2, tol)
% Split points i1..i2 at the point farthest from the chord i1-i2 while that
% distance exceeds tol (split-and-merge line extraction). Output: rows [i1 i2].
d = Q(i2, :) - Q(i1, :);  L = norm(d);
if i2 - i1 < 2 || L == 0, segs = [i1, i2]; return; end
nrm = [-d(2), d(1)] / L;
dist = abs((Q(i1:i2, :) - Q(i1, :)) * nrm');
[dmax, j] = max(dist);
if dmax <= tol
    segs = [i1, i2];
else
    c = i1 + j - 1;
    segs = [split_corners(Q, i1, c, tol); split_corners(Q, c, i2, tol)];
end
end


function out = median_nan(r, w)
% Running median over w neighbouring samples (circular: the scan is a circle),
% ignoring NaN. A sample with no return stays NaN (no return is invented).
% With an even number of valid values (an edge: a neighbour has no return)
% the sample keeps its own value: averaging two returns from different
% surfaces would invent a point between them.
h = (w - 1) / 2;
W = zeros(w, numel(r));
for j = -h:h
    W(j + h + 1, :) = circshift(r, [0, -j]);
end
S = sort(W, 1);                                     % NaN sorts to the bottom
cnt = sum(~isnan(W), 1);
lo = floor((cnt + 1) / 2);  hi = floor(cnt / 2) + 1;  % middle one (odd) or two (even)
lo = max(lo, 1);  hi = max(hi, 1);  n = numel(r);
out = 0.5 * (S(sub2ind(size(S), lo, 1:n)) + S(sub2ind(size(S), hi, 1:n)));
even = mod(cnt, 2) == 0;
out(even) = r(even);
out(isnan(r) | cnt == 0) = NaN;
end
