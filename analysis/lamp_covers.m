function C = lamp_covers(lamp, p)
% Lamp states that cover each warning: K x 4 [lat caution, rear caution,
% lat stop, rear stop]. A stop covers the cautions; rear caution covers the
% lateral caution (both mean crawl, R1.2); rear stop covers the lateral stop.
LP = p.lamp;
C = [ismember(lamp, [LP.LAT_CAUTION, LP.REAR_CAUTION, LP.LAT_STOP, LP.REAR_STOP]), ...
     ismember(lamp, [LP.REAR_CAUTION, LP.LAT_STOP, LP.REAR_STOP]), ...
     ismember(lamp, [LP.LAT_STOP, LP.REAR_STOP]), ...
     lamp == LP.REAR_STOP];
end
