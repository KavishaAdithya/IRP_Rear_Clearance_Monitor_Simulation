function dr = o6_draw(p, i)
% o6_draw  Everything random about run i of the O6 main Monte Carlo (step 8).
%   Inputs: p (realistic sensor flags set), i = run index. Output dr: seed,
%   pd (p with the drawn driver), drv, L, psi, gamma, v0 [m/s], y0, phase, sr.
%   Seeds the global stream with p.runs.seed_base + p.o6.seed_offset + i and
%   draws in a fixed order (so a run repeats from its seed, and step 9 can
%   re-run the same 600 runs with the fault layers on):
%     driver (draw_driver, A39); container 20 / 40 ft (Guide §3A D); yaw and
%     articulation uniform from 0 to the CA2 limit (A47); approach speed
%     uniform 1-4 km/h (A45); start lateral gap uniform in start_y0_range
%     (A38, D16); LiDAR timing phase 0-9 (§3A C); sensor realisation
%     (A13-A18). The stream is left where it is for the run's own noise.
dr.seed = p.runs.seed_base + p.o6.seed_offset + i;
rng(dr.seed, 'twister');
U = @(r) r(1) + rand * (r(2) - r(1));
[dr.pd, dr.drv] = draw_driver(p, 1);
dr.L = p.veh.container_lengths(randi(2));
dr.psi = deg2rad(U(p.o6.yaw_deg));
dr.gamma = deg2rad(U(p.o6.gamma_deg));
dr.v0 = U(p.o6.speed_kmh) / 3.6;
[lo, hi] = start_y0_range(p, struct('x0', p.veh.farthest_corner_x, 'psi', dr.psi, 'gamma', dr.gamma));
dr.y0 = U([lo, hi]);
dr.phase = randi(p.sim.lid_every) - 1;
dr.sr = sensor_realisation(p, 'random');
end
