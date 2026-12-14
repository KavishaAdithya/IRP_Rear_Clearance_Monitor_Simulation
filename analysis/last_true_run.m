function xl = last_true_run(X, seen)
% last_true_run  Largest X(k) such that seen is true at every grid point up to k.
%   Inputs: X (grid vector), seen (logical, same length). Output: xl, or NaN if
%   seen is false at the first point.
k = find(~seen(:)', 1);
if isempty(k)
    xl = X(end);
elseif k == 1
    xl = NaN;
else
    xl = X(k - 1);
end
end
