function dr = o2b_draw(p, i, factor)
% o2b_draw  Everything random about run i of the O2b sweep (step 7b).
%   Inputs: p (realistic sensor flags set), i = run index, factor = driver
%   sigma multiplier (1, or 2 for the sensitivity check). Output dr: pd
%   (p with the drawn driver), drv (draws), L, phase, sr, seed.
%   Seeds the global stream with p.runs.seed_base + p.o2.seed_offset + i and
%   draws in a fixed order: driver (draw_driver), container length, LiDAR
%   timing phase, sensor realisation. The stream is left where it is, so
%   the run's per-frame noise continues from it. Calling this for run i at
%   every threshold therefore replays the same draws and the same noise
%   stream (common random numbers, A43).
dr.seed = p.runs.seed_base + p.o2.seed_offset + i;
rng(dr.seed, 'twister');
[dr.pd, dr.drv] = draw_driver(p, factor);
dr.L = p.veh.container_lengths(randi(2));            % 20 or 40 ft (Guide §3A D)
dr.phase = randi(p.sim.lid_every) - 1;               % 0-9 steps (Guide §3A C)
dr.sr = sensor_realisation(p, 'random');             % paint, offsets, drift (A13-A18)
end
