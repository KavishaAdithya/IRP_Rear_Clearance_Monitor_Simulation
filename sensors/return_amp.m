function a = return_amp(refl, cos_inc, r, floor_sig, k_env)
% return_amp  Normalised return signal (>= 1 means a valid reading).
%   A = refl * cos(inc) / r^2 * k_env, divided by the floor (the signal of a
%   10 % target at the CA2 reach). Inputs may be vectors of equal size.
a = refl .* cos_inc ./ r.^2 .* k_env ./ floor_sig;
end
