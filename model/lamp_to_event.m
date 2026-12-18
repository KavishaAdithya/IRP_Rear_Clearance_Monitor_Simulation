function [name, lf] = lamp_to_event(lamp, lf, p)
% lamp_to_event  What the driver does on seeing the lamp (closed loop, 5c/5d).
%   Inputs: lamp state shown now (p.lamp codes), lf = 1 x 3 logical [caution
%   acted on, lateral stop acted on, final stop sent] (start false(1, 3); a
%   1 x 2 start from older scripts is padded), p.
%   Outputs: name = '' | 'caution' | 'lat_stop' | 'stop' (driver_model
%   event), updated lf.
%   Rules (p.drv.lat_stop_rule):
%   - first lateral or rear caution -> 'caution': slow to crawl (R1.2)
%   - 'halt' (5c): first lateral stop, rear stop or degraded -> 'stop'
%     (R2; degraded D12); the run ends there
%   - 'correct' (5d, D16): first lateral stop -> 'lat_stop' (stop, straighten,
%     resume; A34). Later lateral stops are ignored (one correction per run).
%     Rear stop or degraded -> 'stop', the final one, also after a lateral stop
%   - any stop also counts as the caution; each event is sent once; a lamp
%     going back to clear changes nothing (R1.2)
%   - lamp dark (OFF, start-up) changes nothing: approach speed kept (D15)
%   - p.env.ignore_caution (O8 stress, A74): cautions are never acted on
if numel(lf) < 3, lf(3) = false; end
LP = p.lamp;  name = '';
if isfield(p, 'env') && p.env.ignore_caution, lf(1) = true; end   % O8 (A74): no slowing at caution
if lf(3), return; end                                    % final stop already sent
final = any(lamp == [LP.REAR_STOP, LP.DEGRADED]);
latst = lamp == LP.LAT_STOP;
if strcmp(p.drv.lat_stop_rule, 'halt')
    if final || latst
        name = 'stop';  lf(:) = true;
    elseif ~lf(1) && any(lamp == [LP.LAT_CAUTION, LP.REAR_CAUTION])
        name = 'caution';  lf(1) = true;
    end
    return;
end
if final
    name = 'stop';  lf(:) = true;
elseif latst && ~lf(2)
    name = 'lat_stop';  lf(1:2) = true;
elseif ~lf(1) && any(lamp == [LP.LAT_CAUTION, LP.REAR_CAUTION])
    name = 'caution';  lf(1) = true;
end
end
