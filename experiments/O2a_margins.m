% O2a_margins  Step 7a check (O2): warning margins at 1-4 km/h and overspeed.
%   R1, R2, R1.2; CA2 §6.1-§6.3, Tables 10-11. The rear caution sweep (with
%   random driver values, A39) is step 7b.
%   Parts:
%     A  open loop, CA2 numbers (0.5 s allowance, e = 15 cm): the model
%        reproduces the stopping distances, the Table 10 and 11 margins, the
%        §6.3 caution-to-crawl margins (rear +0.03 m, lateral +0.37 m) and
%        the CA2 speeds up to which each warning protects (14.4, 4.2, 5.6,
%        1.3 km/h)
%     B  closed loop, error-free sensors, CA2 driver, 1-4 km/h:
%        rear-led straight truck (D19, A41): the room left when crawl is
%        reached and the final rear gap equal the hand numbers from the
%        logged lamp; the rear stop comes at crawl; no contact, no failure.
%        Lateral-led worst truck started at 0.51 m (A42): the lateral stop
%        at speed; smallest lateral gap >= hand; no contact, no failure
%     C  overspeed 4.5 / 5.0 / 5.6 / 6.0 km/h (A40), same two cases:
%        reported (outside R1, approach <= 4 km/h); the smallest gaps must
%        not grow with speed
%     D  rear reading off by the R3 limit (15 cm), 4 km/h rear-led, applied
%        by moving the lines the monitor uses: both late, both early, and
%        the CA2 §6.3 worst case (caution late AND stop early). Room and
%        final gap = hand from the logged lamp; the rear stop comes at crawl;
%        no contact; in the §6.3 case crawl is reached before the early stop
%     E  normal bay geometry (D16, drawn starts, realistic sensors):
%        rear caution 4.0 m and 5.5 m give the same motion, because the
%        lateral caution always comes first (D19); rear stop at crawl
%   Helpers: analysis/o2_run, o2_margins, o2_ol_distance; model/set_rear_caution.
%   Output: printed tables, results/O2a_margins.png. Error if a check fails.

clear; clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root, fullfile(root, 'parameters'), fullfile(root, 'model'), ...
        fullfile(root, 'sensors'), fullfile(root, 'analysis'), fullfile(root, 'monitor'));
p = default_params();
dt = p.sim.dt;  a = p.drv.decel;  v_c = p.drv.crawl_speed;  e = p.req.R3_tol;
rows = {};
yes = @(c) double(logical(c));
p1 = p;  p1.sens.lid_perfect = false;  p1.sens.rng_perfect = false;   % realistic models
sr0 = sensor_realisation(p1, 'nominal');                             % error-free values
f_w = sin(p.veh.yaw_max) + (p.veh.L3 / p.veh.L2) * sin(p.veh.articulation_max);   % 0.1247
t_resp = p.drv.lamp_response;                                        % 1.8 s after the lamp (D11)

% Distance from the step speed v starts falling at a to the first logged row
% at or below v_end: (v^2 - v_end^2)/2a plus the part of that last step at
% v_end (the engine logs whole 10 ms steps).
tail = @(v, v_end) (v^2 - v_end^2) / (2 * a) + v_end * mod(dt - mod((v - v_end) / a, dt), dt);

%% A. Open loop, CA2 numbers
% Stopping distance d_truck(v): scripted stop at t = 0, default 0.5 s
% allowance + 1.2 s + 0.6 s, then 5 m/s^2 (CA2 §6.1).
d_truck = @(v) o2_ol_distance(p, v, 'stop');
kmh = [1, 2, 3, 4];
ca2_d    = [0.647, 1.309, 1.986, 2.679];        % Table 10
ca2_latc = [1.269, 1.187, 1.102, 1.016];        % Table 10, caution at 1.5 m
ca2_lats = [0.269, 0.187, 0.102, 0.016];        % Table 10, stop at 0.5 m
ca2_rc   = [3.203, 2.541, NaN, 1.171];          % Table 11, caution at 4.0 m (no 3 km/h row)
ca2_rs   = [0.203, -0.459, NaN, -1.829];        % Table 11, stop at 1.0 m
dA = zeros(1, 4);
for i = 1:4
    dA(i) = d_truck(kmh(i) / 3.6);
    rows(end+1, :) = {sprintf('A  d_truck at %d km/h (Table 10) [m]', kmh(i)), ca2_d(i), dA(i), 0.001}; %#ok<AGROW>
end
for i = 1:4
    rows(end+1, :) = {sprintf('A  lat caution margin %d km/h (Table 10) [m]', kmh(i)), ca2_latc(i), ...
                      p.thr.lat_caution - e - f_w * dA(i), 0.001}; %#ok<AGROW>
    rows(end+1, :) = {sprintf('A  lat stop margin %d km/h (Table 10) [m]', kmh(i)), ca2_lats(i), ...
                      p.thr.lat_stop - e - f_w * dA(i), 0.001}; %#ok<AGROW>
end
for i = [1, 2, 4]
    rows(end+1, :) = {sprintf('A  rear caution margin %d km/h (Table 11) [m]', kmh(i)), ca2_rc(i), ...
                      p.thr.rear_caution - e - dA(i), 0.001}; %#ok<AGROW>
    rows(end+1, :) = {sprintf('A  rear stop margin %d km/h (Table 11) [m]', kmh(i)), ca2_rs(i), ...
                      p.thr.rear_stop - e - dA(i), 0.001}; %#ok<AGROW>
end
% §6.3: scripted caution at t = 0 from 4 km/h; distance until crawl.
v_a = p.drv.approach_speed;
d_slow = o2_ol_distance(p, v_a, 'caution');
rows(end+1, :) = {'A  §6.3 slow-down distance 4 -> 1 km/h [m]', 2.67, d_slow, 0.005};
room63 = p.thr.rear_caution - p.thr.rear_stop - 2 * e - d_slow;
rows(end+1, :) = {'A  §6.3 rear caution-to-crawl margin [m]', 0.03, room63, 0.005};
rows(end+1, :) = {'A  §6.3 lateral closing f x 2.67 [m]', 0.333, f_w * d_slow, 0.002};
rows(end+1, :) = {'A  §6.3 lateral margin [m]', 0.37, p.thr.lat_caution - p.thr.lat_stop - 2 * e - f_w * d_slow, 0.005};
% Speeds up to which one warning alone (driver stops at it) protects.
be_names = {'lat caution alone', 'lat stop alone', 'rear caution', 'rear stop alone'};
be_ca2 = [14.4, 4.2, 5.6, 1.3];                                     % §6.1, §6.2
be_room = [(p.thr.lat_caution - e) / f_w, (p.thr.lat_stop - e) / f_w, ...
           p.thr.rear_caution - e, p.thr.rear_stop - e];            % allowed d_truck [m]
for i = 1:4
    v_be = fzero(@(v) d_truck(v) - be_room(i), [0.05, 6]);
    rows(end+1, :) = {sprintf('A  protects up to (%s) [km/h]', be_names{i}), be_ca2(i), 3.6 * v_be, 0.05}; %#ok<AGROW>
end

%% B. Closed loop, error-free sensors, 1-4 km/h
tic;
nB = numel(p.o2.speeds_kmh);
MB = cell(2, nB);  SB = cell(2, nB);  OB = cell(2, nB);
for i = 1:nB
    v = p.o2.speeds_kmh(i) / 3.6;
    OB{1, i} = simulate_run(p1, o2_run(p1, 'rear', p.o2.speeds_kmh(i), sr0, 0));
    OB{2, i} = simulate_run(p1, o2_run(p1, 'lat',  p.o2.speeds_kmh(i), sr0, 0));
    for c = 1:2
        MB{c, i} = o2_margins(OB{c, i}, p1);  SB{c, i} = score_run(OB{c, i}, p1);
    end
    m = MB{1, i};  tag = sprintf('B  %d km/h rear-led:', p.o2.speeds_kmh(i));
    % Hand: constant speed for 1.8 s after the caution lamp, then 5 m/s^2 to crawl.
    if v <= v_c + 1e-9
        room_h = m.caution.rear - p.thr.rear_stop;       % already at crawl: no slowing
    else
        room_h = m.caution.rear - v * t_resp - tail(v, v_c) - p.thr.rear_stop;
    end
    rows(end+1, :) = {[tag ' room at crawl = hand [m]'], room_h, m.room, 1e-6}; %#ok<AGROW>
    fin_h = m.stop.rear - v_c * t_resp - v_c^2 / (2 * a);
    rows(end+1, :) = {[tag ' final rear gap = hand [m]'], fin_h, m.final_rear, 1e-6}; %#ok<AGROW>
    rows(end+1, :) = {[tag ' at crawl at the 1.0 m line'], 1, yes(m.v_line <= v_c + 1e-9), 0}; %#ok<AGROW>
    rows(end+1, :) = {[tag ' contact + failures'], 0, SB{1, i}.contact + SB{1, i}.fail, 0}; %#ok<AGROW>
    m = MB{2, i};  tag = sprintf('B  %d km/h lat-led:', p.o2.speeds_kmh(i));
    lat_h = m.lat_stop.lat - f_w * (m.lat_stop.v * t_resp + m.lat_stop.v^2 / (2 * a));
    rows(end+1, :) = {[tag ' smallest lat gap >= hand'], 1, yes(m.min_lat >= lat_h - 1e-6), 0}; %#ok<AGROW>
    rows(end+1, :) = {[tag ' contact + failures'], 0, SB{2, i}.contact + SB{2, i}.fail, 0}; %#ok<AGROW>
end
tB = toc;

%% C. Overspeed (reported; outside R1)
tic;
spC = [p.o2.speeds_kmh(end), p.o2.overspeed_kmh];      % 4 km/h first, as the reference
nC = numel(spC);  MC = cell(2, nC);  SC = cell(2, nC);  OC = cell(2, nC);
for i = 1:nC
    if i == 1
        for c = 1:2, OC{c, 1} = OB{c, end}; MC{c, 1} = MB{c, end}; SC{c, 1} = SB{c, end}; end
        continue;
    end
    OC{1, i} = simulate_run(p1, o2_run(p1, 'rear', spC(i), sr0, 0));
    OC{2, i} = simulate_run(p1, o2_run(p1, 'lat',  spC(i), sr0, 0));
    for c = 1:2
        MC{c, i} = o2_margins(OC{c, i}, p1);  SC{c, i} = score_run(OC{c, i}, p1);
    end
end
% The final rear gap does not fall steadily while the rear stop still comes at
% crawl (it moves a few cm with the LiDAR timing phase), so the room is used.
mr = cellfun(@(m) m.room, MC(1, :));  ml = cellfun(@(m) m.min_lat, MC(2, :));
rows(end+1, :) = {'C  rear-led: caution-to-crawl room falls with speed', 1, yes(all(diff(mr) < 0)), 0};
rows(end+1, :) = {'C  lat-led: smallest lat gap falls with speed', 1, yes(all(diff(ml) <= 1e-9)), 0};
tC = toc;

%% D. R3-limit reading error, 4 km/h rear-led
% A rear reading e too high fires a line when the true gap is e below it;
% e too low fires it e early. So the reading error is applied by moving the
% lines the monitor uses (caution, stop and their switch-off values together);
% truth, room and contact are still judged against the design lines. (An
% offset on every LiDAR range is not an offset on the rear gap: the face is
% seen at an angle, so x moves by only 25-90 % of the offset.)
m0 = MB{1, end};  v = p.drv.approach_speed;
caseD = {'reads 15 cm far (both lines late)',         -e, -e;
         'CA2 §6.3 worst: caution late, stop early',  -e, +e;
         'reads 15 cm near (both lines early)',       +e, +e};
nD = size(caseD, 1);  MD = cell(1, nD);  SD = cell(1, nD);  roomD = zeros(1, nD);
for c = 1:nD
    pD = set_rear_caution(p1, p.thr.rear_caution + caseD{c, 2});
    pD.thr.rear_stop = p.thr.rear_stop + caseD{c, 3};
    pD.thr.rear_stop_off = pD.thr.rear_stop + p.thr.hysteresis;
    o = simulate_run(pD, o2_run(pD, 'rear', p.o2.speeds_kmh(end), sr0, 0));
    MD{c} = o2_margins(o, p1);  SD{c} = score_run(o, p1);       % judged on the design lines
    mD = o2_margins(o, pD);                                      % room to the line actually used
    roomD(c) = mD.room;
    tag = sprintf('D%d', c);
    room_h = mD.caution.rear - v * t_resp - tail(v, v_c) - pD.thr.rear_stop;
    rows(end+1, :) = {[tag ' room to the stop line used = hand [m]'], room_h, roomD(c), 1e-6}; %#ok<AGROW>
    rows(end+1, :) = {[tag ' final rear gap = hand [m]'], mD.stop.rear - v_c * t_resp - v_c^2 / (2 * a), ...
                      MD{c}.final_rear, 1e-6}; %#ok<AGROW>
    rows(end+1, :) = {[tag ' rear stop shown at crawl, no contact'], 1, yes(mD.stop.v <= v_c + 1e-9 && ~MD{c}.contact), 0}; %#ok<AGROW>
end
rows(end+1, :) = {'D2 §6.3 worst case: crawl before the early stop', 1, yes(roomD(2) > 0), 0};

%% E. Normal bay geometry (D16): rear caution 4.0 vs 5.5 m
tic;
caseE = {'typical', deg2rad(1.5), deg2rad(5);  'worst', p.veh.yaw_max, p.veh.articulation_max};
nE = 5;  pE = set_rear_caution(p1, p.thr.rear_caution_sweep(end));
dfin = zeros(2, nE);  dcau = zeros(2, nE);  vstop = zeros(2, nE, 2);  contE = zeros(2, nE, 2);  nshowE = zeros(2, nE, 2);
for c = 1:2
    for j = 1:nE
        seed = p.runs.seed_base + 700 + 10 * c + j;
        rng(seed, 'twister');
        L = p.veh.container_lengths(randi(2));
        r0 = struct('x0', p.veh.farthest_corner_x, 'psi', caseE{c, 2}, 'gamma', caseE{c, 3});
        [lo, hi] = start_y0_range(p1, r0);
        y0 = lo + rand * (hi - lo);  ph = randi(10) - 1;
        sr = sensor_realisation(p1, 'random');
        st = rng;                                   % same noise stream for both thresholds
        for k = 1:2
            rng(st);
            if k == 1, pk = p1; else, pk = pE; end
            rE = s5d_run(pk, caseE{c, 2}, caseE{c, 3}, L, ph, y0);  rE.sr = sr;
            o = simulate_run(pk, rE);
            mE = o2_margins(o, pk);
            ME{c, j, k} = mE; %#ok<SAGROW>
            vstop(c, j, k) = mE.stop.v;  contE(c, j, k) = mE.contact;
            nshowE(c, j, k) = sum(o.log.lamp == p.lamp.REAR_CAUTION);
        end
        dfin(c, j) = ME{c, j, 2}.final_rear - ME{c, j, 1}.final_rear;
        dcau(c, j) = ME{c, j, 2}.caution.t - ME{c, j, 1}.caution.t;
    end
end
rows(end+1, :) = {'E  4.0 vs 5.5 m: same final rear gap (max diff) [m]', 0, max(abs(dfin(:))), 1e-9};
rows(end+1, :) = {'E  4.0 vs 5.5 m: same caution time (max diff) [s]', 0, max(abs(dcau(:))), 1e-9};
rows(end+1, :) = {'E  rear stop reached at crawl (runs)', 4 * nE, sum(vstop(:) <= v_c + 1e-9), 0};
rows(end+1, :) = {'E  no contact', 0, sum(contE(:)), 0};
tE = toc;

%% Print
fprintf('\nStep 7a O2 margins   (%s)\n', p.version);
fprintf('%-56s %9s %9s %10s  %s\n', 'Check', 'Expected', 'Model', 'Diff', 'Result');
fprintf('%s\n', repmat('-', 1, 96));
n_fail = 0;
for i = 1:size(rows, 1)
    dv = rows{i, 3} - rows{i, 2};
    pass = abs(dv) <= rows{i, 4};
    n_fail = n_fail + ~pass;
    rs = 'PASS';  if ~pass, rs = 'FAIL'; end
    fprintf('%-56s %9.4f %9.4f %10.2e  %s\n', rows{i, 1}, rows{i, 2}, rows{i, 3}, dv, rs);
end
fprintf('%s\n', repmat('-', 1, 96));

hdr = @() fprintf('   %-8s %9s %9s %9s %9s %9s %9s %9s %9s %5s %8s\n', 'km/h', 'rc lamp', 'lat ms', ...
                  'crawl at', 'room', 'v @1.0m', 'rs lamp', 'v @rs', 'final', 'cont', 'end');
fprintf('\nB/C  rear-led straight truck, y0 = %.2f m, error-free sensors (gaps in m, speeds in km/h)\n', p.o2.rear_led_y0);
fprintf('   rc lamp = true rear gap when the driver gets the rear caution; lat ms = its latency from the TRUE crossing\n');
hdr();
for i = 1:nC
    m = MC{1, i};  s = SC{1, i};
    fprintf('   %-8.1f %9.3f %9.0f %9.3f %9.3f %9.2f %9.3f %9.2f %9.3f %5d %8s\n', spC(i), m.caution.rear, ...
            1000 * s.lat_true(2), m.rear_crawl, m.room, 3.6 * m.v_line, m.stop.rear, 3.6 * m.stop.v, ...
            m.min_rear, m.contact, m.reason);
end
for i = 1:nB - 1
    m = MB{1, i};  s = SB{1, i};
    fprintf('   %-8.1f %9.3f %9.0f %9.3f %9.3f %9.2f %9.3f %9.2f %9.3f %5d %8s\n', p.o2.speeds_kmh(i), m.caution.rear, ...
            1000 * s.lat_true(2), m.rear_crawl, m.room, 3.6 * m.v_line, m.stop.rear, 3.6 * m.stop.v, ...
            m.min_rear, m.contact, m.reason);
end
v4 = p.o2.speeds_kmh(end) / 3.6;  m4 = MB{1, end};
fprintf(['   At 4 km/h: model room %.3f m vs CA2 §6.3 %.3f m. Difference %.3f m = 2 x 15 cm (no R3 error at the\n' ...
         '   two lines, error-free sensors) + (0.5 s allowance - modelled delay) x v = %.3f m + %.3f m.\n'], ...
        m4.room, room63, m4.room - room63, 2 * e, m4.room - room63 - 2 * e);
fprintf('   Rear caution latency from the true crossing at 4 km/h: %.0f ms (%.3f m before the lamp).\n', ...
        1000 * SB{1, end}.lat_true(2), p.thr.rear_caution - m4.caution.rear);

fprintf('\nB/C  lateral-led worst truck (f = %.4f), y0 = %.2f m: lateral stop at speed\n', f_w, p.o2.lat_led_y0);
fprintf('   %-8s %9s %9s %9s %9s %12s %9s %9s %5s\n', 'km/h', 'ls lamp', 'v @ls', 'min lat', 'hand', ...
        'CA2 0.5-fd', 'final lat', 'final rr', 'cont');
allL = [MB(2, 1:nB - 1), MC(2, :)];  allS = [p.o2.speeds_kmh(1:nB - 1), spC];
for i = 1:numel(allS)
    m = allL{i};
    lat_h = m.lat_stop.lat - f_w * (m.lat_stop.v * t_resp + m.lat_stop.v^2 / (2 * a));
    fprintf('   %-8.1f %9.3f %9.2f %9.3f %9.3f %12.3f %9.3f %9.3f %5d\n', allS(i), m.lat_stop.lat, ...
            3.6 * m.lat_stop.v, m.min_lat, lat_h, p.thr.lat_stop - f_w * d_truck(allS(i) / 3.6), ...
            m.final_lat, m.final_rear, m.contact);
end
fprintf('   CA2 0.5-fd = gap left by CA2 Table 10 (0.5 s allowance, error-free); the model has the real delay.\n');

fprintf('\nD  rear reading error at the R3 limit (15 cm), 4 km/h rear-led, error-free sensors\n');
fprintf('   %-44s %8s %8s %9s %9s %5s\n', 'case', 'caution', 'stop', 'room*', 'final', 'cont');
fprintf('   %-44s %8.2f %8.2f %9.3f %9.3f %5d\n', 'no reading error (part B)', p.thr.rear_caution, p.thr.rear_stop, m0.room, m0.final_rear, m0.contact);
for c = 1:nD
    fprintf('   %-44s %8.2f %8.2f %9.3f %9.3f %5d\n', caseD{c, 1}, p.thr.rear_caution + caseD{c, 2}, ...
            p.thr.rear_stop + caseD{c, 3}, roomD(c), MD{c}.final_rear, MD{c}.contact);
end
fprintf('   room* = room left, when crawl is reached, before the stop line the monitor actually used.\n');
fprintf('   CA2 §6.3 gives %.3f m for the worst case; the model gives %.3f m (the extra is the shorter modelled delay).\n', room63, roomD(2));

fprintf('\nE  normal bay geometry (D16), rear caution 4.0 vs 5.5 m, %d typical + %d worst runs\n', nE, nE);
fprintf('   final rear gap diff max %.1e m; caution time diff max %.1e s; rear caution shown (steps) 4.0 m: %d, 5.5 m: %d\n', ...
        max(abs(dfin(:))), max(abs(dcau(:))), sum(sum(nshowE(:, :, 1))), sum(sum(nshowE(:, :, 2))));
fprintf('   The lateral caution always comes first (D19), so the rear caution distance does not change the motion.\n');
fprintf('Run times: B %.0f s, C %.0f s, E %.0f s\n', tB, tC, tE);

%% Figure
fig = figure('Visible', 'off', 'Position', [100 100 1100 800]);
subplot(2, 2, [1 2]);
cols = lines(nC + nB - 1);  hold on;  leg = {};
allO = [OB(1, 1:nB - 1), OC(1, :)];
for i = 1:numel(allO)
    lg = allO{i}.log;
    plot(lg.rear_gap, 3.6 * lg.v, '-', 'Color', cols(i, :), 'LineWidth', 1.3);
    leg{end+1} = sprintf('%.1f km/h', allS(i)); %#ok<SAGROW>
end
yl = [0, 6.5];
plot(p.thr.rear_caution * [1 1], yl, 'k:', p.thr.rear_stop * [1 1], yl, 'k--');
plot([0 6], p.drv.crawl_speed_kmh * [1 1], 'k-.');
hold off;  grid on;  box on;  set(gca, 'XDir', 'reverse');  xlim([0 6]);  ylim(yl);
xlabel('true rear gap (m)');  ylabel('speed (km/h)');
legend([leg, {'rear caution 4.0 m', 'rear stop 1.0 m', 'crawl 1 km/h'}], 'Location', 'eastoutside');
title('O2 rear-led truck: speed against rear gap (error-free sensors, CA2 driver)');
subplot(2, 2, 3);
roomS = [cellfun(@(m) m.room, MB(1, 1:nB - 1)), cellfun(@(m) m.room, MC(1, :))];
finS  = [cellfun(@(m) m.min_rear, MB(1, 1:nB - 1)), cellfun(@(m) m.min_rear, MC(1, :))];
plot(allS, roomS, 'o-', allS, finS, 's-', 'LineWidth', 1.3);  hold on;
plot([1 6], [0 0], 'k-');  plot(4, room63, 'kx', 'MarkerSize', 10, 'LineWidth', 2);  hold off;
grid on;  box on;  xlabel('approach speed (km/h)');  ylabel('m');
legend({'room when crawl reached', 'smallest rear gap', 'CA2 §6.3 (0.03 m)'}, 'Location', 'southwest');
title('rear: caution-to-crawl room and smallest gap');
subplot(2, 2, 4);
minL = cellfun(@(m) m.min_lat, allL);
ca2L = arrayfun(@(s) p.thr.lat_stop - f_w * d_truck(s / 3.6), allS);
plot(allS, minL, 'o-', allS, ca2L, 'x--', 'LineWidth', 1.3);  hold on;  plot([1 6], [0 0], 'k-');  hold off;
grid on;  box on;  xlabel('approach speed (km/h)');  ylabel('smallest lateral gap (m)');
legend({'model (lateral stop at speed)', 'CA2 Table 10 (0.5 s, no error)'}, 'Location', 'southwest');
title('lateral-led worst truck, start 0.51 m');
res_dir = fullfile(root, 'results');
if ~exist(res_dir, 'dir'), mkdir(res_dir); end
f_out = fullfile(res_dir, 'O2a_margins.png');
print(fig, f_out, '-dpng', '-r150');
fprintf('Saved %s\n', f_out);

if n_fail > 0
    error('Step 7a check: %d check(s) FAILED.', n_fail);
end
fprintf('All %d checks PASSED.\n', size(rows, 1));

