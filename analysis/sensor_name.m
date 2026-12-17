function s = sensor_name(j)
% sensor_name  'L1'-'L4' for rangers 1-4, 'LiDAR' for 5 (fault logs).
if j == 5, s = 'LiDAR'; else, s = sprintf('L%d', j); end
end
