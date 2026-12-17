function write_rows_csv(rows, f_csv)
% write_rows_csv  Write a struct array (one element per run, scalar or text
%   fields) to a CSV file with a header line. Base MATLAB / Octave only.
fid = fopen(f_csv, 'w');
assert(fid > 0, 'write_rows_csv: cannot open %s', f_csv);
fn = fieldnames(rows);
fprintf(fid, '%s\n', strjoin(fn', ','));
for k = 1:numel(rows)
    c = cell(1, numel(fn));
    for j = 1:numel(fn)
        x = rows(k).(fn{j});
        if ischar(x), c{j} = x; else, c{j} = sprintf('%.6g', x); end
    end
    fprintf(fid, '%s\n', strjoin(c, ','));
end
fclose(fid);
end
