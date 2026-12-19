function C = lamp_covers(lamp, p)
% Lamp states that cover each warning: K x 4 [lat caution, rear caution,
% lat stop, rear stop]. A stop covers the cautions; rear caution covers the
% lateral caution (both mean crawl, R1.2); rear stop covers the lateral stop.
% Degraded covers all four: the driver treats it as stop (D12), and from D17
% it outranks the lateral stop on the lamp (step 6); from D24 also the rear stop.
LP = p.lamp;  D = LP.DEGRADED;
C = [ismember(lamp, [LP.LAT_CAUTION, LP.REAR_CAUTION, LP.LAT_STOP, LP.REAR_STOP, D]), ...
     ismember(lamp, [LP.REAR_CAUTION, LP.LAT_STOP, LP.REAR_STOP, D]), ...
     ismember(lamp, [LP.LAT_STOP, LP.REAR_STOP, D]), ...
     ismember(lamp, [LP.REAR_STOP, D])];
end
