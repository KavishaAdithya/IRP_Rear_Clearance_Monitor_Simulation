function r = rule_of_three(n, f, target)
% rule_of_three  Statistical claim from n runs with f failures against a
%   target failure rate (CA2 §6.10, Guide §6 and §9 decision 3).
%   Inputs: n runs, f failures, target rate (e.g. 0.005 for R8, 0.02 for R5).
%   Output r:
%     n_needed   runs needed: 3 / target (rule of three), rounded up
%     pass       true only if n >= n_needed AND f = 0 (CA2: zero failures
%                allowed; one failure means the requirement is not shown)
%     upper3     rule-of-three 95% upper bound on the true rate, 3 / n
%                (f = 0 only; NaN otherwise)
%     upper95    exact one-sided 95% upper bound (Clopper-Pearson): the rate
%                at which seeing f or fewer failures has 5% chance. f = 0 gives
%                1 - 0.05^(1/n), close to 3 / n. For f > 0 it says how far
%                the claim falls short (open item: what to do if a failure
%                appears, Guide §9). Base MATLAB only (gammaln), no toolbox.
%     text       one-line summary
r.n = n;  r.f = f;  r.target = target;
r.n_needed = ceil(3 / target - 1e-9);
r.pass = n >= r.n_needed && f == 0;
r.upper3 = NaN;  if f == 0, r.upper3 = 3 / n; end
if f >= n
    r.upper95 = 1;
elseif f == 0
    r.upper95 = 1 - 0.05^(1 / n);
else
    lo = 0;  hi = 1;                       % bisection on P(X <= f | n, q) = 0.05
    for it = 1:60
        q = 0.5 * (lo + hi);
        if binom_cdf(f, n, q) > 0.05, lo = q; else, hi = q; end
    end
    r.upper95 = 0.5 * (lo + hi);
end
verdict = 'NOT shown';  if r.pass, verdict = 'shown'; end
r.text = sprintf('%d failures in %d runs (need %d with 0 failures): rate < %.3g%% at 95%% -> target %.3g%% %s', ...
                 f, n, r.n_needed, 100 * r.upper95, 100 * target, verdict);
end


function c = binom_cdf(f, n, q)
% P(X <= f) for X ~ Binomial(n, q), summed in logs (no toolbox).
i = 0:f;
lp = gammaln(n + 1) - gammaln(i + 1) - gammaln(n - i + 1) + i * log(q) + (n - i) * log(1 - q);
c = sum(exp(lp));
end
