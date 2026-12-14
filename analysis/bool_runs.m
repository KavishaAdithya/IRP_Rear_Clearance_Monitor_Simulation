function R = bool_runs(f)
% bool_runs  Start and end index of every run of true values in a vector.
%   Input: f (logical or 0/1 vector). Output: R, k x 2 [first, last] indices.
f = double(f(:)' == 1);
d = diff([0, f, 0]);
R = [find(d == 1)', find(d == -1)' - 1];
end
