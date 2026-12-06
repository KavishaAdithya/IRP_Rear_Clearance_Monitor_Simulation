function p = default_params()
%
%   p = default_params() returns the nominal CA2 values that every model,
%   monitor and experiment script reads. No other file should hard-code
%   a design or site number.

%   Coordinate frame (modeling convention):
%       x : along the wall, measured from the loading-platform face,
%           positive away from the platform (the truck reverses towards x = 0).
%       y : perpendicular to the wall, measured from the wall face,
%           positive into the bay.
%       z : height above ground.
%       Yaw angles are positive anticlockwise seen from above.

p = struct();
p.version = 'CA4-params-v1 (2026-11-21)';



%  1. SITE PARAMETERS

p.site.bay_length        = 20.4;     
p.site.platform_width    = 2.74;     % across the bay (y direction)
p.site.platform_height   = 1.22;
p.site.wall_y            = 0.0;      % frame convention
p.site.platform_x        = 0.0;      % frame convention
p.site.platform_y_near   = p.site.wall_y;   % platform near edge on wall line. ASSUMPTION A10
p.site.platform_y_range  = p.site.platform_y_near + [0, p.site.platform_width];
p.site.platform_y_centre = mean(p.site.platform_y_range);

% Building outline (site inspection, 2026-12-05). The wall is part of the
% building. It continues behind the platform face to x = -2.74 m, where a
% building face closes the back of the platform (y = 0 to 2.74 m).
p.site.building_x_back       = -2.74;   % site inspection
p.site.building_reflectivity = 0.10;    % CA2 worst datasheet point (10 %): conservative, no new number



%  2. VEHICLE AND CONTAINER PARAMETERS

p.veh.container_len_20ft = 6.058;    %  Standards
p.veh.container_len_40ft = 12.192;   %  Standards
p.veh.container_lengths  = [p.veh.container_len_20ft, p.veh.container_len_40ft];
p.veh.container_width    = 2.438;    %  Standards

% Width-wise docking: container centred on the platform width.
p.dock.clearance  = (p.site.platform_width - p.veh.container_width) / 2;  % 0.151 m each side
p.dock.y_target   = p.site.platform_y_centre - p.veh.container_width / 2; % aligned near-side rear corner y

p.veh.container_height_range = [2.591, 2.896];  
p.veh.deck_height_range      = [1.25, 1.50];    
p.veh.body_z_range           = [1.25, 4.40];    

p.veh.L2 = 6.0;                      %  kingpin to trailer rear axle
p.veh.L3 = 2.5;                      %  rear overhang (axle to rear face)

p.veh.yaw_max_deg          = 3;      % trailer yaw psi (limit)
p.veh.articulation_max_deg = 10;     %  articulation gamma (limit)

p.veh.yaw_max             = deg2rad(p.veh.yaw_max_deg);
p.veh.articulation_max   = deg2rad(p.veh.articulation_max_deg);

p.veh.farthest_corner_x  = 16.0;     %  x_r, farthest container corner

p.run.y0                 = 2.0;      %  start lateral gap, near-side rear corner. ASSUMPTION A9




%  3. DRIVER AND MOTION RELATED PARAMETERS

p.drv.approach_speed_kmh = 4.0;     
p.drv.crawl_speed_kmh    = 1.0;      %limit, after first caution
p.drv.approach_speed     = p.drv.approach_speed_kmh / 3.6;   % 1.111 m/s
p.drv.crawl_speed        = p.drv.crawl_speed_kmh    / 3.6;   % 0.278 m/s

p.drv.system_allowance   = 0.5;      
p.drv.reaction_time      = 1.2;     
p.drv.brake_lag          = 0.6;      
p.drv.total_response     = 2.3;      % 0.5 + 1.2 + 0.6
p.drv.decel              = 5.0;     


%  4. WARNING THRESHOLDS 

p.thr.hysteresis         = 0.05;     % +5 cm Warning switch-off margin

p.thr.lat_caution        = 1.5;      
p.thr.lat_stop           = 0.5;      
p.thr.lat_caution_off    = p.thr.lat_caution + p.thr.hysteresis;   % 1.55 m
p.thr.lat_stop_off       = p.thr.lat_stop    + p.thr.hysteresis;   % 0.55 m

p.thr.rear_caution       = 4.0;      %  to loading platform (swept 4.0-5.5 in O2)
p.thr.rear_stop          = 1.0;       
p.thr.rear_caution_off   = p.thr.rear_caution + p.thr.hysteresis;  % 4.05 m
p.thr.rear_stop_off      = p.thr.rear_stop    + p.thr.hysteresis;  % 1.05 m

p.thr.rear_caution_sweep = 4.0:0.25:5.5;  % m  Guide §9 decision 5 (step size: ASSUMPTION A1)


%  5. LAMP STATES 

%  Integer codes used by warning_logic.m and score_run.m to identify monitor state.

p.lamp.CLEAR        = 0;   % green
p.lamp.LAT_CAUTION  = 1;   % amber steady
p.lamp.REAR_CAUTION = 2;   % amber flashing 2 Hz
p.lamp.LAT_STOP     = 3;   % red steady
p.lamp.REAR_STOP    = 4;   % red flashing 2 Hz
p.lamp.DEGRADED     = 5;   % amber and red alternating 1 Hz
p.lamp.names = {'Clear (green)', 'Lateral caution (amber steady)', ...
                'Rear caution (amber 2 Hz)', 'Lateral stop (red steady)', ...
                'Rear stop (red 2 Hz)', 'Degraded (amber/red 1 Hz)'};
p.lamp.flash_hz_rear     = 2;        
p.lamp.flash_hz_degraded = 1;   

%p.lamp.diameter          = 0.200;    % m    §4 (200 mm lamp; used only in R6 check)




%  6. SENSORS

% 6a. Benewake TF-Luna rangers L1-L4 (wall-mounted) 

p.rng.n          = 4;
p.rng.x          = [1.0, 3.5, 6.0, 11.0];  
p.rng.z          = 2.0;              
p.rng.y          = p.site.wall_y;    % frame convention
p.rng.rate       = 100;              
p.rng.accuracy   = 0.06;             
p.rng.resolution_err = 0.005;        
p.rng.surface_var    = 0.025;        
p.rng.worst_case_err = 0.09;         
p.rng.sigma          = 0.030;       
p.rng.range_min      = 0.2;          % at 10 % Reflectivity
p.rng.range_max      = 2.5;          % at 10 % Reflectivity
p.rng.beam_deg       = 2;            % full beam angle
p.rng.beam           = deg2rad(p.rng.beam_deg);
p.rng.needed_reach   = 1.7;     

p.rng.range_max_90   = 8.0;          % datasheet point at 90 % (consistency check only)
p.rng.res_step       = 2 * p.rng.resolution_err;   % 1 cm output step (+/-0.5 cm, Table 12)
p.rng.n_beam_rays    = 5;            % rays across the 2 deg beam. ASSUMPTION A11 (numerical)
p.rng.clamp_min      = true;         % below range_min: report range_min, still valid
                                     %   (design decision 2026-12-05; lateral stop at 0.5 m is already on)

% Return-signal model (both sensors): A = rho * cos(inc) / r^2 * k_env. The floor is
% the signal of a 10 % target at the CA2 reach, so reach(rho) = r_ref * sqrt(rho / 0.10).
% Guide §9 decision 7 / A2: floor derived from the datasheet point; swept later.
p.rng.refl_ref       = 0.10;
p.rng.signal_floor   = p.rng.refl_ref / p.rng.range_max^2;     % 1/m^2

% 6b. Slamtec RPLIDAR S3 (platform post) 

p.lid.z              = 2.0;          % above ground (confirmed on site)
p.lid.x              = p.site.platform_x;  %    on platform face. ASSUMPTION A3
p.lid.y              = 0.30;               %    lateral post position, near the wall corner
                                           %     of the platform. ASSUMPTION A4 (approximate,
                                           %     read from CA2 Figure 02/03; confirm before O5)
p.lid.rate           = 10;           
p.lid.rate_tol       = 0.10;         
p.lid.accuracy       = 0.03;         
p.lid.resolution_err = 0.005;        
p.lid.surface_var    = 0.025;        
p.lid.worst_case_err = 0.06;        
p.lid.sigma          = 0.020;        
p.lid.range_at_10pct = 15.0;         % at 10 % Reflectivity
p.lid.needed_reach   = 16.3;         
p.lid.min_reflectivity = 0.12;       % paint >= 12 % for 16.3 m reach
p.lid.min_valid_points = 1000;      
p.lid.points_per_scan  = 3200;       
p.lid.ang_res_deg      = 360 / p.lid.points_per_scan; 
p.lid.sample_rate      = p.lid.points_per_scan * p.lid.rate;   % 32,000 samples/s
p.lid.res_step         = 2 * p.lid.resolution_err;             % 1 cm output step
p.lid.refl_ref         = 0.10;
p.lid.signal_floor     = p.lid.refl_ref / p.lid.range_at_10pct^2;  % 1/m^2 (A2, derived)

p.sens.reflectivity_range = [0.10, 0.90];
p.sens.perfect            = true;    % Build step 3: zero-noise sensors, no range limits.
                                     % Step 4 sets this false to add the error models.
p.sens.lidar_rotating     = true;    % realistic LiDAR: 360 deg swept over one scan period
                                     % (false = instant scan every lid_every steps)


%  7. PROCESSING 

p.proc.rng_avg_N         = 4;        
p.proc.lid_cluster_min   = 5;        
p.proc.lid_confirm_scans = 2;        
p.proc.lid_median_win    = 3;        


% Latency allowances 
p.lat.lidar_path   = 0.270;          
p.lat.ranger_path  = 0.080;          
p.lat.lamp         = 0.020;          
p.lat.proc_lidar   = 0.150;         
p.lat.proc_ranger  = 0.050;          
p.lat.warning_max  = 0.5;            
p.lat.fault_max    = 0.300;          


%  8. FAULT DETECTION LAYERS AND PARAMETERS

% Layer 1: self-checks
p.flt.rng_timeout        = 0.050;    
p.flt.lid_timeout        = 0.200;   
p.flt.bad_checksum_n     = 3;        
p.flt.bad_checksum_win   = 1.0;      

% Layer 2: plausibility
p.flt.rng_jump_max       = 0.17;     
p.flt.rng_jump_dt        = 0.010;    
p.flt.lid_jump_max       = 0.22;     
p.flt.lid_jump_dt        = 0.100;    

% Layer 3: cross-sensor
p.flt.cross_max          = 0.30;     
p.flt.cross_consec       = 2;        

% Layer 4: EKF
p.flt.ekf_dt             = 0.02;    

% Watchdog
p.flt.watchdog_reset     = 0.2;     

% Targets (R4, §7.6)
p.flt.detect_target      = 0.95;    
p.flt.isolate_target     = 0.90;     
p.flt.bias_min_detect    = 0.10;     
p.flt.fault_types = {'bias','stuck','loss','drift','outliers', ...
                     'lidar_point_loss','disconnect','simultaneous'};  


%  9. SIMULATION ENGINE 

p.sim.dt          = 0.01;            %   engine step = ranger frame (100 Hz)
p.sim.lid_every   = round((1/p.lid.rate) / p.sim.dt);   % 10 steps per scan
p.sim.ekf_every   = round(p.flt.ekf_dt / p.sim.dt);     % 2 steps per EKF update
p.sim.t_max       = 120;             %    ASSUMPTION A7: guard only. 



%  10. SCORING AND RUN COUNTS 


p.score.grey_zone        = 0.15;     
p.score.miss_allowance   = p.drv.system_allowance;  % s  0.5 s before "missed"
p.score.contact_gap      = 0.0;

p.req.R3_tol             = 0.15;     
p.req.R5_false_rate      = 0.02;     
p.req.R8_missed_rate     = 0.005;    
p.req.R7_standby_max     = 9.0;      
p.req.R7_standby_design  = 3.05;     

p.runs.fault_free        = 600;      
p.runs.per_fault_type    = 60;       
p.runs.seed_base         = 4301;    % Randomness



%  11. O1 VALIDATION TARGETS

p.val.f                 = 0.125;     
p.val.stop_dist_speeds_kmh = [1, 2, 4];          
p.val.stop_dist         = [0.647, 1.309, 2.679]; 
p.val.slowdown_dist     = 2.67;      
p.val.tol               = 0.002;    



%  11b. ENVIRONMENT HOOK (O8, not built yet)
%  The Table 12 terms use 9 cm (ranger) and 6 cm (LiDAR) of the 15 cm R3 limit.
%  The rest is kept in reserve for environment effects (rain, fog, night, multipath).
p.env.k_env       = 1.0;    % signal factor (1 = clear conditions)
p.env.sigma_rng   = 0.0;    % extra ranger noise (m)
p.env.sigma_lid   = 0.0;    % extra LiDAR noise (m)
p.env.reserve_rng = p.req.R3_tol - p.rng.worst_case_err;   % 6 cm
p.env.reserve_lid = p.req.R3_tol - p.lid.worst_case_err;   % 9 cm



%  12. ASSUMPTIONS LOG (values above that are not in CA2)

p.assumptions = {
 'A1', 'thr.rear_caution_sweep step',  '0.25 m',  'Step size for the 4.0-5.5 m sweep; not in CA2.';
 'A2', 'rng/lid.signal_floor',         'derived', 'Closed: floor = signal of a 10 % target at 2.5 m (TF-Luna) / 15 m (S3), A = rho cos(inc)/r^2. Swept later (Guide §9 #7).';
 'A3', 'lid.x',                        '0 m',     'LiDAR post taken at the platform face line.';
 'A4', 'lid.y',                        '0.30 m',  'LiDAR post near wall corner of platform (CA2 Fig. 02/03, value approximate).';
 'A6', 'proc.lid_median_win',          '3 pts',   '§6.9 names a median filter but gives no window.';
 'A7', 'sim.t_max',                    '120 s',   'Run-time guard only; does not affect results.';
 'A8', 'runs.seed_base',               '4301',    'Arbitrary fixed seed for reproducibility.';
 'A9', 'run.y0',                       '2.0 m',   'Start lateral gap for O1 validation runs (test input only). Typical run back-solves y0 for width-wise alignment.';
 'A10','site.platform_y_near',         '0 m',     'Platform (2.74 m wide) taken to start at the wall line, spanning y = 0-2.74 m.';
 'A11','rng.n_beam_rays',              '5',       'Rays across the 2 deg TF-Luna beam (numerical; 5 vs 9 checked in S4).';
};

% Site facts and design decisions (not assumptions). Record in the CA4 report.
p.decisions = {
 'D1', 'Platform and building exist; building wall continues to x = -2.74 m with a back face there (site inspection).';
 'D2', 'LiDAR height 2.0 m is above ground (site).';
 'D3', 'TF-Luna below 0.2 m: reading clamped at 0.2 m and kept valid, no degraded (lateral stop already on).';
 'D4', 'Sensor errors limited to CA2 Table 12 terms; no mounting tolerance or drift. R3 reserve (6 cm ranger, 9 cm LiDAR) kept for environment effects (O8).';
};


%  13. SELF-CHECK OF PARAMETERS

check_params(p);
end


function check_params(p)

% Fail early if a CA2 number has been miss-typed.
tr = p.drv.system_allowance + p.drv.reaction_time + p.drv.brake_lag;
assert(abs(tr - p.drv.total_response) < 1e-9, ...
    'Total response %.2f s does not equal 0.5 + 1.2 + 0.6 s.', p.drv.total_response);

v = p.val.stop_dist_speeds_kmh / 3.6;
d = v * p.drv.total_response + v.^2 / (2 * p.drv.decel);
assert(all(abs(d - p.val.stop_dist) < p.val.tol), ...
    'Stopping distances do not match CA2 (got %s m).', mat2str(d, 4));

v0 = p.drv.approach_speed;  v1 = p.drv.crawl_speed;
ds = v0 * p.drv.total_response + (v0^2 - v1^2) / (2 * p.drv.decel);
assert(abs(ds - p.val.slowdown_dist) < 0.01, ...
    'Slow-down distance %.3f m does not match CA2 2.67 m.', ds);

assert(abs(p.rng.sigma - p.rng.worst_case_err/3) < 1e-9, 'Ranger sigma ~= worst case / 3.');
assert(abs(p.lid.sigma - p.lid.worst_case_err/3) < 1e-9, 'LiDAR sigma ~= worst case / 3.');
assert(abs(p.rng.accuracy + p.rng.resolution_err + p.rng.surface_var - p.rng.worst_case_err) < 1e-9, ...
    'Ranger Table 12 terms do not add to 9 cm.');
assert(abs(p.lid.accuracy + p.lid.resolution_err + p.lid.surface_var - p.lid.worst_case_err) < 1e-9, ...
    'LiDAR Table 12 terms do not add to 6 cm.');
assert(p.proc.rng_avg_N / p.rng.rate <= 0.040 + 1e-9, 'Ranger averaging exceeds 40 ms.');
assert(all(diff(p.rng.x) > 0), 'Ranger x positions must increase.');
assert(p.dock.clearance > 0, 'Container is wider than the platform; width-wise docking impossible.');
% Step 4 sensor-model consistency.
assert(abs(p.rng.res_step - 2 * p.rng.resolution_err) < 1e-12 && abs(p.lid.res_step - 2 * p.lid.resolution_err) < 1e-12, ...
    'Output step is not twice the resolution error.');
assert(abs(p.lid.sample_rate / p.lid.rate - p.lid.points_per_scan) < 1e-9, 'LiDAR sample rate inconsistent.');
reach = @(rref, rho) rref * sqrt(rho / 0.10);
assert(p.rng.range_max >= p.rng.needed_reach, 'TF-Luna reach at 10 %% below needed reach.');
assert(reach(p.lid.range_at_10pct, p.lid.min_reflectivity) >= p.lid.needed_reach, ...
    'LiDAR reach at %.0f %% paint (%.2f m) below needed %.1f m.', 100 * p.lid.min_reflectivity, ...
    reach(p.lid.range_at_10pct, p.lid.min_reflectivity), p.lid.needed_reach);
assert(reach(p.rng.range_max, 0.90) <= p.rng.range_max_90, 'TF-Luna model reach at 90 %% exceeds the datasheet.');
assert(p.env.reserve_rng >= 0 && p.env.reserve_lid >= 0, 'Table 12 worst case exceeds the R3 tolerance.');
assert(p.lid.y >= p.site.platform_y_range(1) && p.lid.y <= p.site.platform_y_range(2), ...
    'LiDAR post y = %.2f m is not on the platform.', p.lid.y);
end