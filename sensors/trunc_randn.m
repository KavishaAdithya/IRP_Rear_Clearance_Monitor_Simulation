function e = trunc_randn(n, sigma, bound)
% trunc_randn  n draws of N(0, sigma) truncated at +/-bound (1 x n).
%   Values outside the bound are redrawn (not clipped), so the shape inside
%   the bound is kept. Used for the datasheet accuracy term (Table 12):
%   sigma is the CA2 nominal (§7.2), bound is the datasheet accuracy limit.
e = sigma * randn(1, n);
out = abs(e) > bound;
while any(out)
    e(out) = sigma * randn(1, nnz(out));
    out = abs(e) > bound;
end
end
