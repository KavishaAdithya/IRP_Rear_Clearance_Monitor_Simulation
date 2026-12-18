function [segs, refl] = env_worker_segs(p)
% env_worker_segs  Step 10 (O8): the worker in the gap as plan segments (A73).
%   p.env.worker = [x y size refl] (centre, side of the plan square, paint),
%   or [] for no worker. Outputs: segs 4x4 rows [x1 y1 x2 y2] (empty if no
%   worker) and refl 4x1. Used by ranger_model and lidar_model only.
segs = zeros(0, 4);  refl = zeros(0, 1);
if ~isfield(p, 'env') || isempty(p.env.worker), return; end
w = p.env.worker;  h = w(3) / 2;
c = [w(1) - h, w(2) - h; w(1) + h, w(2) - h; w(1) + h, w(2) + h; w(1) - h, w(2) + h; w(1) - h, w(2) - h];
segs = [c(1:4, :), c(2:5, :)];
refl = w(4) * ones(4, 1);
end
