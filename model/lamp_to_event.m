function [name, lf] = lamp_to_event(lamp, lf, p)
% lamp_to_event  What the driver does on seeing the lamp (closed loop, 5c).
%   Inputs: lamp state shown now (p.lamp codes), lf = 1 x 2 logical [caution
%   already acted on, stop already acted on] (start [false false]), p.
%   Outputs: name = '' | 'caution' | 'stop' (driver_model event), updated lf.
%   Rules:
%   - first lateral or rear caution -> 'caution': slow to crawl (R1.2)
%   - first lateral stop, rear stop or degraded -> 'stop' (R2; degraded D12);
%     a stop also counts as the caution
%   - each is sent once; a lamp going back to clear changes nothing, the
%     driver never speeds up again (R1.2: crawl once any caution shows)
%   - lamp dark (OFF, start-up) changes nothing: the driver keeps the
%     approach speed (D15)
LP = p.lamp;  name = '';
if ~lf(2) && any(lamp == [LP.LAT_STOP, LP.REAR_STOP, LP.DEGRADED])
    name = 'stop';  lf(:) = true;
elseif ~lf(1) && any(lamp == [LP.LAT_CAUTION, LP.REAR_CAUTION])
    name = 'caution';  lf(1) = true;
end
end
