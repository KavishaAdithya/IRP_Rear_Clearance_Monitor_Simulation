function R = read_rows_csv(f_csv)
% read_rows_csv  Read a CSV written by write_rows_csv back into a struct
%   array (one element per row). A column whose every value parses as a
%   number (NaN allowed) becomes numeric; any other column stays text.
%   Base MATLAB / Octave only (no readtable).
fid = fopen(f_csv, 'r');
assert(fid > 0, 'read_rows_csv: cannot open %s', f_csv);
hdr = strtrim(fgetl(fid));
fn = strsplit(hdr, ',');
lines = {};
while true
    s = fgetl(fid);
    if ~ischar(s), break; end
    s = strtrim(s);
    if ~isempty(s), lines{end+1} = s; end %#ok<AGROW>
end
fclose(fid);
n = numel(lines);  m = numel(fn);
C = cell(n, m);
for k = 1:n
    c = strsplit(lines{k}, ',');
    assert(numel(c) == m, 'read_rows_csv: row %d has %d fields, header has %d', k, numel(c), m);
    C(k, :) = c;
end
R = struct();
for j = 1:m
    v = str2double(C(:, j));
    isnum = all(~isnan(v) | strcmpi(strtrim(C(:, j)), 'NaN'));
    for k = 1:n
        if isnum, R(k).(fn{j}) = v(k); else, R(k).(fn{j}) = C{k, j}; end
    end
end
end
