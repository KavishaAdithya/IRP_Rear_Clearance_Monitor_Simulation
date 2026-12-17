function s = o2b_thr_str(k, thrs)
% o2b_thr_str  Text for the O2b result: the threshold at index k, or a
%   statement that no swept value gave zero contacts (k empty).
if isempty(k)
    s = sprintf('none in %.2f-%.2f m (contacts at every value)', thrs(1), thrs(end));
else
    s = sprintf('%.2f m', thrs(k));
end
end
