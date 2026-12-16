function lamp = s5b_feed(rngG, scanG, p)
% Run warning_logic over made-up inputs. Scan on every 10th step (k = 10, 20, ...).
mon = monitor_init(p);  K = size(rngG, 1);  lamp = NaN(K, 1);
for k = 1:K
    sc = [];
    if mod(k, p.sim.lid_every) == 0
        sc = struct('lid_ok', ~isnan(scanG(k, 1)), 'rear_gap', scanG(k, 1), 'corner_gap', scanG(k, 2));
    end
    [mon, wo] = warning_logic(mon, (k - 1) * p.sim.dt, rngG(k, :), sc, p);
    lamp(k) = wo.lamp;
end
end
