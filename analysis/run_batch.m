function rows = run_batch(fun, n, opts)
% run_batch  Run n simulations and collect one results row each (Guide §7).
%   Inputs: fun = handle, row = fun(i) for run i = 1..n (each run seeds
%   itself from i, so results do not depend on the order or on stopping and
%   restarting); n; opts (optional) with fields
%     file  : checkpoint .mat file ('' = none). Finished rows are saved every
%             opts.every runs and at the end; if the file exists, its rows
%             are loaded and only the missing runs are done (resume after
%             an interruption). Delete the file to start again.
%     every : save interval in runs (default 10)
%     label : text shown in the progress lines
%   Output rows: 1 x n struct array (fields as fun returns them).
if nargin < 3, opts = struct(); end
if ~isfield(opts, 'file'), opts.file = ''; end
if ~isfield(opts, 'every'), opts.every = 10; end
if ~isfield(opts, 'label'), opts.label = ''; end

done = {};
if ~isempty(opts.file) && exist(opts.file, 'file')
    S = load(opts.file);
    done = num2cell(S.rows);
    fprintf('   %s: resuming, %d of %d runs already in %s\n', opts.label, numel(done), n, opts.file);
end
k0 = numel(done);
assert(k0 <= n, 'run_batch: checkpoint has more runs (%d) than asked (%d).', k0, n);
t0 = tic;
for i = k0 + 1:n
    done{i} = fun(i);
    if mod(i, opts.every) == 0 || i == n
        rows = [done{:}];
        if ~isempty(opts.file), save(opts.file, 'rows', '-v7'); end
        el = toc(t0);  left = el / (i - k0) * (n - i);
        fprintf('   %s: %d / %d runs, %.0f s so far, about %.0f s left\n', opts.label, i, n, el, left);
    end
end
rows = [done{:}];
end
