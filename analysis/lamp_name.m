function s = lamp_name(code, LP)
% lamp_name  Short text for a lamp state code (p.lamp; CA2 Table 09).
names = {'OFF', 'dark'; 'CLEAR', 'clear'; 'LAT_CAUTION', 'lat caution'; ...
         'REAR_CAUTION', 'rear caution'; 'LAT_STOP', 'lat stop'; ...
         'REAR_STOP', 'rear stop'; 'DEGRADED', 'degraded'};
s = sprintf('%g', code);
for i = 1:size(names, 1)
    if isfield(LP, names{i, 1}) && LP.(names{i, 1}) == code, s = names{i, 2}; return; end
end
end
