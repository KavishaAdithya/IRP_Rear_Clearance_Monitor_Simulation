function J = o7_jobs(p, quick)
% o7_jobs  Step 9d: the list of fault runs (D21, A64, A65). One row each:
%   set (1 = main, 8 CA2 §7.6 types x 60; 2 = bias-size sweep, 4 sizes x 60;
%   3 = present at wake, 8 types x 20), group (type index in
%   p.flt.fault_types, or bias-size index), j (run number in the group).
%   quick = true: p.o7.quick_n runs per group instead.
nt = numel(p.flt.fault_types);  nb = numel(p.o7.bias_sizes);
n = [p.o7.n_per_type, p.o7.n_bias, p.o7.n_wake];
if quick, n = p.o7.quick_n; end
J = zeros(0, 3);
for g = 1:nt, J = [J; repmat([1, g], n(1), 1), (1:n(1))']; end %#ok<AGROW>
for g = 1:nb, J = [J; repmat([2, g], n(2), 1), (1:n(2))']; end %#ok<AGROW>
for g = 1:nt, J = [J; repmat([3, g], n(3), 1), (1:n(3))']; end %#ok<AGROW>
end
