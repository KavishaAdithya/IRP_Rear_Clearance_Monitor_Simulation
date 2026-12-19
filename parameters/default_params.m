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
p.version = 'CA4-params-v10 (2026-12-19)';  % v10 (branch d24): degraded above rear stop (D24);   % v3: step 9.0 fixes (D20: A31, A33, A49); v4: A35 ramp (D21); v5: fault injection (A50-A56); v6: fault layers (A57-A63, D22); v7: O7 fault runs (A64-A67); v8: front-end band (A59); v9: O8 stress hooks (A68-A74, D23), all neutral by default
                                            % v2: step 7 (A39-A44, D19) before the batches



%  1. SITE PARAMETERS

p.site.bay_length        = 20.4;     
p.site.platform_width    = 2.74;     % across the bay (y direction)
p.site.platform_height   = 1.22;
p.site.wall_y            = 0.0;      % frame convention
p.site.platform_x        = 0.0;      % frame convention
p.site.platform_y_near   = p.site.wall_y;   % platform near edge on wall line. ASSUMPTION A10
p.site.platform_y_range  = p.site.platform_y_near + [0, p.site.platform_width];
p.site.platform_y_centre = mean(p.site.platform_y_range);

% Building (decision D1, site inspection). The bay wall is part of the building:
% it continues behind the platform face to x = -2.74 m, where a building face
% closes the back of the platform (y = 0 to 2.74 m). Both are full height, so the
% 2.0 m LiDAR plane meets them. The platform face itself (1.22 m high) is below
% that plane, so the LiDAR scans over it (H10).
p.site.building_x_back   = -2.74;    % site inspection (D1)
p.site.building_refl     = 0.10;     % ASSUMPTION A22: CA2's worst datasheet point



%  2. VEHICLE AND CONTAINER PARAMETERS

p.veh.container_len_20ft = 6.058;    %  Standards
p.veh.container_len_40ft = 12.192;   %  Standards
p.veh.container_lengths  = [p.veh.container_len_20ft, p.veh.container_len_40ft];
p.veh.container_width    = 2.438;    %  Standards

% Width-wise docking (decision D9). The container docks with its side 0.5 m from
% the wall, so its far rear corner hangs past the platform's far edge.
p.dock.clearance  = (p.site.platform_width - p.veh.container_width) / 2;  % 0.151 m: gap if centred.
                                     %   No longer the dock; kept as a test pose (S4e, S5a).
p.dock.lat_gap_target = 0.5;         % m  final lateral gap, container side to wall. D9
p.dock.y_target   = p.dock.lat_gap_target;   % near-side rear corner y at dock (yaw 0)
p.dock.overhang   = p.dock.y_target + p.veh.container_width - p.site.platform_y_range(2);  % 0.198 m
p.dock.overhang_max = 0.20;          % m  allowed overhang past the platform far edge. D9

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
% Start range for drawn starts (step 5d, D16): y0 from the lateral stop line up
% to the start that just ends at the overhang limit without a lateral stop
% (model/start_y0_range.m). End point of the drift taken at the top of the CA2
% §6.2 final-stop band (0.50 m from the platform): least drift, so the
% lowest, safe, upper limit. Drawn uniform (ASSUMPTION A38).
p.run.y0_x_end           = 0.50;     % m  rear corner x at the final stop, CA2 §6.2 band top




%  3. DRIVER AND MOTION RELATED PARAMETERS

p.drv.approach_speed_kmh = 4.0;     
p.drv.crawl_speed_kmh    = 1.0;      %limit, after first caution
p.drv.approach_speed     = p.drv.approach_speed_kmh / 3.6;   % 1.111 m/s
p.drv.crawl_speed        = p.drv.crawl_speed_kmh    / 3.6;   % 0.278 m/s

p.drv.system_allowance   = 0.5;      
p.drv.reaction_time      = 1.2;     
p.drv.brake_lag          = 0.6;      
p.drv.total_response     = 2.3;      % 0.5 + 1.2 + 0.6
% Closed loop (step 5c): the event is the lamp itself, so no system allowance;
% the monitor delay (80-400 ms) is simulated. DECISION D11
p.drv.lamp_allowance     = 0;
p.drv.lamp_response      = p.drv.reaction_time + p.drv.brake_lag;   % 1.8 s
p.drv.decel              = 5.0;     
% Lateral stop rule (step 5d). 'correct' (D16): on the lateral stop (red steady)
% the driver stops, straightens to f = 0 at rest (A35), waits, then reverses at
% crawl under the steady red (A34); only rear stop (red 2 Hz) or degraded ends
% the run. 'halt': the lateral stop ends the run (5c behaviour, kept for S5c).
p.drv.lat_stop_rule      = 'correct';
p.drv.resume_delay       = p.drv.reaction_time;  % s  standstill-straightened -> moving again. ASSUMPTION A36
p.drv.accel              = p.drv.decel;          % m/s^2 back up to crawl. ASSUMPTION A37
% Driver spreads for random runs (step 7b onwards, Guide §3A row A and §9 #5).
% Normal, centred on the CA2 value (a CA2 nominal is the mean), cut at
% +-trunc x sigma. Not in CA2; to be agreed with the supervisor. ASSUMPTION A39
p.drv.spread.reaction    = 0.20;     % s     sigma of the 1.2 s reaction time
p.drv.spread.brake_lag   = 0.10;     % s     sigma of the 0.6 s brake lag
p.drv.spread.decel       = 0.50;     % m/s^2 sigma of the 5.0 m/s^2 deceleration (lower is worse)
p.drv.spread.trunc       = 3;        % draws kept inside +-3 sigma (redrawn if outside)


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
p.lamp.OFF          = -1;  % lamp dark: after wake, until both gaps are first known. ASSUMPTION A33
% Which state the one lamp shows when several are active, highest first.
% DECISION D10, degraded moved above lateral stop by D17 (step 5d), and
% above rear stop by D24 (branch d24_degraded_over_rear_stop).
p.lamp.priority = [p.lamp.DEGRADED, p.lamp.REAR_STOP, p.lamp.LAT_STOP, ...
                   p.lamp.REAR_CAUTION, p.lamp.LAT_CAUTION, p.lamp.CLEAR];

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

p.rng.dist_limit_max = 8.0;          % operating range at 90 % (TF-Luna manual Table 1)

% Return signal (TF-Luna manual §3.3, §6.4, §6.8). The sensor reports a signal
% strength "Amp" with every frame; a distance is unreliable when Amp < 100, and
% the sensor then outputs a dummy distance. We model
%     Amp = amp_floor * (rho * cos(inc) / r^2) / sig_ref
% so a 10 % target at 2.5 m gives exactly Amp = 100 (the datasheet reach point).
% Reach then grows with sqrt(rho): 2.5 m at 10 %, 7.5 m at 90 % (datasheet: 8 m).
% Guide §9 decision 7 / ASSUMPTION A2 (closed, swept later).
p.rng.amp_floor      = 100;          % datasheet Amp threshold (manual §6.8)
p.rng.refl_ref       = 0.10;         % datasheet reach point: 10 % ...
p.rng.sig_ref        = p.rng.refl_ref / p.rng.range_max^2;   % ... at 2.5 m [1/m^2]
p.rng.n_beam_rays    = 5;            % rays across the 2 deg beam. ASSUMPTION A11
p.rng.clamp_min      = true;         % below 0.2 m: report 0.2 m, keep valid (decision D3)

% Step 4b: error terms. Each run draws the fixed terms once (sensor_realisation);
% the random error is drawn every frame. The sum must stay within R3 (15 cm).
p.rng.quant          = 0.01;         % output step: whole cm (manual Table 1, 9-byte/cm format)
                                     %   rounding error <= quant/2 = resolution_err (Table 12)
p.rng.noise_trunc    = p.rng.accuracy;  % random error N(0, sigma) cut at +-6 cm: the datasheet
                                     %   accuracy bounds it (Guide §3A C). ASSUMPTION A16
p.rng.mount_tol      = 0.010;        % sensor face vs wall line, uniform +-1 cm, per ranger. ASSUMPTION A13
p.rng.aim_tol_deg    = 2;            % beam aim in plan, uniform +-2 deg, per ranger.   ASSUMPTION A14
p.rng.drift_tol      = 0.010;        % temperature drift, uniform +-1 cm, per ranger.   ASSUMPTION A15
                                     %   (manual gives no drift figure; -10 to 60 C rated)
% Surface variation (Table 12, +-2.5 cm) is drawn once per ranger per run, i.e. it
% acts as a bias that averaging cannot remove. ASSUMPTION A17
p.rng.worst_case_err_ca4 = p.rng.accuracy + p.rng.resolution_err + p.rng.surface_var ...
                         + p.rng.mount_tol + p.rng.drift_tol;      % 11 cm (aim adds ~1 mm)

% 6b. Slamtec RPLIDAR S3 (platform post) 

p.lid.z              = 2.0;          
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
p.lid.ang_res_deg      = 360 / p.lid.points_per_scan;   % 0.1125 deg (datasheet, 10 Hz)

% Step 4c: reach, signal and scan timing (S3 datasheet, CA2 §6.5).
% Same signal model as the ranger: return ~ rho*cos(inc)/r^2, valid when it
% reaches the value of a 10 % target square-on at 15 m (datasheet point).
% Reach then grows with sqrt(rho): 16.4 m at 12 %, 39.7 m at 70 % (datasheet 40 m).
p.lid.range_min      = 0.05;         % datasheet minimum distance
p.lid.dist_limit_max = 40.0;         % datasheet maximum distance (white target)
p.lid.refl_ref       = 0.10;         % datasheet reach point: 10 % ...
p.lid.sig_ref        = p.lid.refl_ref / p.lid.range_at_10pct^2;   % ... at 15 m [1/m^2]
p.lid.scan_period    = 1 / p.lid.rate;  % 0.1 s, fixed (user decision: no rate jitter)
% Rotation timing. The core turns clockwise seen from above (datasheet p. 4),
% so in this frame (angles anticlockwise from +x) the beam angle DECREASES with
% time. Each scan starts at the sensor's 0 deg direction (start flag).
p.lid.rot_dir        = -1;           % -1 = clockwise in plan. ASSUMPTION A23
p.lid.heading0_deg   = 180;          % sensor 0 deg (scan start) points at the building
                                     % back face (-x), so the scan seam never falls on
                                     % the container. Decision D5.
p.lid.n_time_slots   = 10;           % the scan is built from 10 poses, one per 10 ms
                                     % step (mid-slot). ASSUMPTION A21

% Step 4d: error terms, with the same distributions and spreads as the rangers
% (step 4b) wherever the two sensors share a term.
p.lid.quant          = 0.01;         % output step 10 mm (datasheet); rounding <= quant/2 = resolution_err
p.lid.noise_trunc    = p.lid.accuracy;  % N(0, 2 cm) cut at the +-3 cm datasheet accuracy. ASSUMPTION A16 (shared)
p.lid.mount_tol      = p.rng.mount_tol; % +-1 cm range offset of the scanner core, per run. A13 (shared)
p.lid.drift_tol      = p.rng.drift_tol; % +-1 cm, per run.                                 A15 (shared)
p.lid.grid_offset    = true;         % random angle-grid offset in [0, 0.1125 deg) per scan. Sweep S8
% Surface variation (Table 12, +-2.5 cm) is drawn once per run and applied to
% container points only; the building is the fixed reference. A17 (shared)
% No heading (rotation) error: user decision, ASSUMPTION A25.
p.lid.worst_case_err_ca4 = p.lid.accuracy + p.lid.resolution_err + p.lid.surface_var ...
                         + p.lid.mount_tol + p.lid.drift_tol;      % 8 cm, container points

p.sens.reflectivity_range = [0.10, 0.90];
% Container paint for deterministic tests: the CA2 lower limit for normal runs
% (LiDAR needs >= 12 %), i.e. the worst paint the design must handle.
p.sens.paint_refl_nominal = p.lid.min_reflectivity;

% Perfect (step 3) or realistic (step 4) model, one flag per sensor so each
% sensor can be built and checked on its own.
p.sens.rng_perfect        = true;    % TF-Luna: false from step 4a
p.sens.lid_perfect        = true;    % RPLIDAR: false from step 4c


%  7. PROCESSING 

p.proc.rng_avg_N         = 4;        
p.proc.lid_cluster_min   = 5;        
p.proc.lid_confirm_scans = 2;        
p.proc.warn_off_hold    = 1.0;      % s: a warning stays on until its trigger has been
                                     %   absent this long; on is not delayed. ASSUMPTION A49
p.proc.lid_median_win    = 3;        
% Step 5a: monitor preprocessing choices that CA2 §6.9 names but does not size.
p.proc.lid_wall_mask     = p.lid.worst_case_err_ca4;  % m: points with y < wall + 8 cm are wall
                                     %   returns (no wall point can read further than the
                                     %   LiDAR CA4 worst case). ASSUMPTION A28
p.proc.lid_split         = 0.15;     % m: a new cluster starts where two neighbouring
                                     %   points are more than 15 cm apart. ASSUMPTION A29
p.proc.lid_corner_tol    = 0.10;     % m: a cluster is split at a corner where a point lies
                                     %   more than 10 cm off the chord. ASSUMPTION A31
p.proc.lid_face_margin   = 0.015;    % m: allowance for the fitted line's own error near the
                                     %   face ends (step 9.0, D20). ASSUMPTION A31
p.proc.lid_face_tol      = p.lid.noise_trunc + p.lid.quant / 2 + p.proc.lid_face_margin;
                                     % m: 5.0 cm = a point's largest error (3 cm random
                                     %   + 0.5 cm rounding) + 1.5 cm for the fitted line.
                                     %   ASSUMPTION A31 (was 3.5 cm, no line margin)
% Ranger averaging: mean of the VALID frames among the last N = 4 (§6.9); the gap
% is unavailable only when all 4 are invalid. ASSUMPTION A30


% Latency allowances 
p.lat.lidar_path   = 0.270;          
p.lat.ranger_path  = 0.080;          
p.lat.lamp         = 0.020;          
p.lat.proc_lidar   = 0.150;         
p.lat.proc_ranger  = 0.050;          
p.lat.warning_max  = 0.5;
p.lat.fault_max    = 0.300;
% Processing delay added in step 5b, on top of what the model already produces
% (the 2nd-scan wait and the 40 ms ranger averaging). ASSUMPTION A32
p.lat.resid_lidar  = p.lat.proc_lidar - 1 / p.lid.rate;                 % 0.150 - 0.100 = 0.050 s
p.lat.resid_ranger = p.lat.proc_ranger - p.proc.rng_avg_N / p.rng.rate; % 0.050 - 0.040 = 0.010 s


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

% Step 9b: how the layers are run. OFF by default so steps 5-8 (and O6, "warning
% logic only", D21) run exactly as before; the 9b-9e scripts switch them on.
p.flt.layers_on          = false;
p.flt.lid_points_scans   = 2;        % < 1,000 points in 2 scans in a row (CA2 §7 intro: confirm on the next scan)
p.flt.ref_x              = p.site.building_x_back;   % reference target: building back wall (D1)
p.flt.ref_band           = 0.50;     % m  points with x < ref_x + 0.5 are taken as the wall.   ASSUMPTION A57
p.flt.ref_min_pts        = 50;       %    fewer wall points = target not seen (counts as off). ASSUMPTION A57
p.flt.ref_tol            = p.lid.worst_case_err;     % 6 cm (Table 12).                      ASSUMPTION A57
p.flt.ref_scans          = 3;        % off for 3 scans (CA2 Table 16)
p.flt.startup_time       = 0.30;     % s  ranger sees container, lamp still dark -> degraded.  ASSUMPTION A58 (D21)
p.flt.rng_grace          = p.proc.rng_avg_N;  % valid frames in a row before Layer 2 checks.  ASSUMPTION A59
p.flt.cross_skip         = 0.30;     % m  rangers this close to the rear corner are skipped;
                                     %    coverage: a container seen this far past it disagrees. ASSUMPTION A60 (D22)
% Layer 4 EKF (CA2 §7.4). State [x_r, v, a, psi, f]; LiDAR updates only; rangers tested.
p.flt.ekf_q_acc          = 5.0;      % m/s^2   speed random walk (driver brake 5 m/s^2, App. C). ASSUMPTION A61
p.flt.ekf_q_psi          = deg2rad(3) / 1.2;   % rad/s  yaw change: 3 deg in the 1.2 s pause (A35). A61
p.flt.ekf_q_f            = 0.125 / 1.2;        % 1/s    drift factor: 0.125 in 1.2 s (A35).        A61
p.flt.ekf_r_x            = p.lid.sigma;        % m      LiDAR rear-gap sd (Table 12).             A61
p.flt.ekf_r_a            = p.lid.sigma;        % m      LiDAR corner-gap sd.                      A61
p.flt.ekf_r_psi          = deg2rad(0.2);       % rad    yaw sd (S5a: |yaw error| <= 0.2 deg).     A61
p.flt.ekf_win            = 0.10;     % s  ranger residual averaged over 10 frames.             ASSUMPTION A62
p.flt.ekf_sig_w          = 0.03;     % m  healthy windowed ranger error (2.5 surface + 1 mount
                                     %    + 1 drift, RSS 2.9 cm, Table 12 / A13 / A15).          ASSUMPTION A62
p.flt.ekf_nis_max        = 14;       % normalised squared residual limit; 2 windows in a row.
                                     %    Calibrated (C9b, D22): 1.5 x 9.03, rounded up.         ASSUMPTION A63
p.flt.calib_seed_offset  = 9000;     % calibration runs use seeds seed_base + 9000 + i (not the 600)

% Targets (R4, §7.6)
p.flt.detect_target      = 0.95;    
p.flt.isolate_target     = 0.90;     
p.flt.bias_min_detect    = 0.10;     
p.flt.fault_types = {'bias','stuck','loss','drift','outliers', ...
                     'point_loss','disconnect','simultaneous'};  

% Fault injection (step 9a, sensors/fault_inject + fault_draw). CA2 §7.6 names
% the 8 types; only the 10 cm bias is sized in CA2. The rest are ASSUMPTIONS.
p.fi.bias_mag         = [0.10, 0.30];  % m  |bias| uniform, random sign.            ASSUMPTION A50
p.fi.drift_rate       = [0.05, 0.10];  % m/s |rate| uniform, random sign.            ASSUMPTION A51
p.fi.loss_dur         = [0.3, 1.0];    % s  output stops this long, then returns.   ASSUMPTION A52
p.fi.rng_outlier_prob = 0.10;          %    share of ranger frames hit.             ASSUMPTION A53
p.fi.lid_outlier_prob = 0.05;          %    share of LiDAR target points hit.       ASSUMPTION A53
p.fi.outlier_mag      = [0.30, 1.50];  % m  outlier size uniform, random sign.      ASSUMPTION A53
p.fi.point_loss_frac  = [0.5, 1.0];    %    share of LiDAR returns lost, uniform.   ASSUMPTION A54
p.fi.simult_types     = {'bias','stuck','loss','drift','outliers','disconnect'};  % ASSUMPTION A55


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


%  10b. O2 MARGINS AND REAR CAUTION SWEEP (build step 7)
% CA2 Tables 10-11 speeds, plus overspeed cases that bracket the CA2 speeds
% where a warning stops protecting (lateral stop alone 4.2 km/h, rear caution
% 5.6 km/h, §6.1-6.2). ASSUMPTION A40
p.o2.speeds_kmh    = [1, 2, 3, 4];
p.o2.overspeed_kmh = [4.5, 5.0, 5.6, 6.0];
% Rear-led case (DECISION D19): a straight truck (psi = gamma = 0) whose
% lateral gap stays above the lateral caution + hysteresis + R3 error, so the
% rear caution is the first warning and alone must bring the truck to crawl
% (the CA2 §6.3 case). 1.8 m is inside the 2.5 m ranger reach. ASSUMPTION A41
p.o2.rear_led_y0   = 1.8;            % m
% Lateral-led worst case: worst truck started 1 cm above the lateral stop
% line, so the lateral stop shows at the approach speed (CA2 Table 10 stop
% column). ASSUMPTION A42 (test input)
p.o2.lat_led_y0    = p.thr.lat_stop + 0.01;   % m
% Rear caution sweep (7b): runs per threshold, same draws at every threshold
% (common random numbers). 150 = rule of three for < 2 % (R5 level). ASSUMPTION A43
p.o2.n_per_thr     = 150;
p.o2.spread_factor_sens = 2;         % sensitivity check: all driver sigmas x 2 (Guide §3)
p.o2.sens_thr      = [4.0, 4.5, 5.0, 5.5];   % m  thresholds re-run in the sensitivity check (run time)
p.o2.seed_offset   = 7000;           % run i of the sweep uses seed p.runs.seed_base + 7000 + i (A8)
p.o2.quick_n       = 10;             % runs per threshold in the 'quick' test mode
% Worst corner of the A39 draws (all three at their 3-sd edge on the bad
% side), one run per threshold, error-free sensors. ASSUMPTION A44
p.o2.worst_drv.reaction  = p.drv.reaction_time + p.drv.spread.trunc * p.drv.spread.reaction;   % 1.8 s
p.o2.worst_drv.brake_lag = p.drv.brake_lag     + p.drv.spread.trunc * p.drv.spread.brake_lag;  % 0.9 s
p.o2.worst_drv.decel     = p.drv.decel         - p.drv.spread.trunc * p.drv.spread.decel;      % 3.5 m/s^2



%  10c. O6 MAIN MONTE CARLO (build step 8)
% 600 fault-free runs in normal bay geometry (D16, rear caution 4.0 m).
% Each run draws (Guide §3A, §6): container 20/40 ft; yaw and articulation
% uniform from 0 to their CA2 limits (A47); start lateral gap uniform in
% start_y0_range (A38); approach speed uniform 1-4 km/h (A45); driver (A39);
% sensor realisation (A13-A18); LiDAR timing phase. Crawl speed stays at the
% 1 km/h limit (A46). Start: rear near corner at x = 16 m (App. A).
p.o6.n            = p.runs.fault_free;     % 600 (CA2 §6.10)
p.o6.quick_n      = 20;                    % runs in the 'quick' test mode
p.o6.seed_offset  = 8000;                  % run i uses seed p.runs.seed_base + 8000 + i (A8); step 9 re-runs the same seeds
p.o6.speed_kmh    = [1, 4];                % approach speed range, uniform. ASSUMPTION A45
p.o6.yaw_deg      = [0, p.veh.yaw_max_deg];           % uniform. ASSUMPTION A47
p.o6.gamma_deg    = [0, p.veh.articulation_max_deg];  % uniform. ASSUMPTION A47
p.o6.err_end_band = 0.10;                 % m  R3 ranger error read-out skips 10 cm at each container end. ASSUMPTION A48

% Step 9d (O7): fault runs, separate from the Monte Carlo (D21). Each run is an
% O6-style docking (o6_draw ranges) from its own seed block with one fault.
p.o7.n_per_type    = p.runs.per_fault_type;    % 60 per CA2 §7.6 type
p.o7.seed_offset   = 10000;               % run seed = seed_base + 10000 + 10000 (set-1) + 1000 group + j (o7_seed); fault draw +500000. A8
p.o7.bias_sizes    = [0.10, 0.15, 0.20, 0.30];   % m  bias-size sweep (A50 range).      ASSUMPTION A64
p.o7.n_bias        = 60;                  % runs per bias size (rule of three, 95 %).   ASSUMPTION A64
p.o7.n_wake        = 20;                  % runs per type with the fault present at wake. ASSUMPTION A65
p.o7.t_hold        = 2.0;                 % s  run goes on at standstill after the final stop. ASSUMPTION A66
p.o7.onset_margin  = 1.0;                 % s  onset at least this long before the healthy run ends. A66
p.o7.quick_n       = [2, 1, 1];           % quick test: runs per type / per bias size / per wake type

% ---------------------------------------------------------------------------
% Step 10 (O8): operating-condition stress hooks. All neutral by default, so
% every earlier result is unchanged; a stress run switches one on (D23).
% Draws happen only when a hook is on, so the healthy random stream is kept.
p.env.atten_db      = 0;            % dB two-way signal loss over the 16.3 m LiDAR reach, both sensors (rain/fog). ASSUMPTION A69
p.env.rng_foul      = ones(1, 4);   %    signal factor per ranger window (fouled window < 1).              ASSUMPTION A70
p.env.rng_mp_prob   = 0;            %    share of ranger frames moved by multipath (all rangers).         ASSUMPTION A71
p.env.rng_mp_mag    = [0.30, 1.50]; % m  multipath shift, uniform, random sign (as A53).                  ASSUMPTION A71
p.env.lid_side_loss = 0;            %    share of LiDAR returns lost on the container side (flat side).   ASSUMPTION A71
p.env.lid_yaw_deg   = 0;            % deg LiDAR heading error (knocked bracket; O8 only, overrides A25). ASSUMPTION A72
p.env.worker        = [];           % [x y size refl] person in the bay (plan square), [] = none.        ASSUMPTION A73
p.env.ignore_caution = false;       %    driver does not slow at caution, still stops at stop/degraded.  ASSUMPTION A74
% O8 batch (D23): one condition per cell, severities swept to the breaking
% point, 60 runs per cell on the first 60 O6 seeds (paired with 9c).
p.o8.n_runs      = 60;
p.o8.n_worker    = 20;
p.o8.paint       = [0.08, 0.05, 0.03];        % container paint reflectivity.            ASSUMPTION A68
p.o8.atten_db    = [1, 3, 6, 10];             % dB over 16.3 m.                           ASSUMPTION A69
p.o8.foul        = [0.5, 0.25, 0.1];          % ranger window signal factor.             ASSUMPTION A70
p.o8.rng_mp      = [0.01, 0.05, 0.20];        % ranger multipath frame share.            ASSUMPTION A71
p.o8.lid_side    = [0.25, 0.50, 0.90];        % LiDAR side-return loss.                   ASSUMPTION A71
p.o8.yaw_deg     = [0.25, 0.5, 1.0, 2.0];     % LiDAR heading error.                     ASSUMPTION A72
p.o8.worker      = [3.5, 0.25, 0.40, 0.50; ...  % in the lateral gap, in front of L2
                    0.6, 1.50, 0.40, 0.50];     % in the rear gap, between platform and container. A73
p.o8.speed_kmh   = [4.0, 6.0];                % overspeed approach, uniform.              ASSUMPTION A74
p.o8.quick_n     = 2;                         % quick test: runs per cell

%  11. O1 VALIDATION TARGETS

p.val.f                 = 0.125;     
p.val.stop_dist_speeds_kmh = [1, 2, 4];          
p.val.stop_dist         = [0.647, 1.309, 2.679]; 
p.val.slowdown_dist     = 2.67;      
p.val.tol               = 0.002;


%  11b. COVERAGE MAP (O5, build step 4e)
% A still container is placed at every pose of a grid and the realistic sensor
% models (nominal: no random error, paint 12 %) report what they see. Coverage
% is about which samples are valid, and errors never change validity (4b, 4d),
% so the nominal realisation is enough.
p.cov.x_r      = 0.05:0.05:p.veh.farthest_corner_x;  % rear near corner x [m], to x_r = 16 m (App. A). Grid: ASSUMPTION A27
p.cov.yaw_deg  = -p.veh.yaw_max_deg:1:p.veh.yaw_max_deg;  % both signs of psi <= 3 deg (App. C). A27
% Lateral gap of the container point nearest the wall: docked = stop (0.5, D9),
% 1.0 (filler, A27), caution (1.5) and the needed ranger reach (1.7, §6.5).
p.cov.lat      = unique([p.dock.lat_gap_target, p.thr.lat_stop, 1.0, p.thr.lat_caution, p.rng.needed_reach]);
% A point counts as "seen" if the sensor's sampling error at that point stays
% inside the R3 margin left after the LiDAR CA4 worst case: 15 - 8 = 7 cm.
p.cov.seen_tol = p.req.R3_tol - p.lid.worst_case_err_ca4;
% Fine scan around each container end passing a ranger (weak-return holes).
p.cov.fine_step = 0.01;            % m. A27
p.cov.fine_half = 0.25;            % m either side of the end. A27
% Sweeps. S5: signal-floor reference reach at 10 % (Guide §9 #7), +-10 %
% around the datasheet points (span: ASSUMPTION A26). S3: paint.
p.cov.s5_lid_R10 = p.lid.range_at_10pct * [0.9, 1.0, 1.1];   % 13.5 / 15 / 16.5 m
p.cov.s5_rng_R10 = p.rng.range_max      * [0.9, 1.0, 1.1];   % 2.25 / 2.5 / 2.75 m
p.cov.s3_paint   = [p.lid.min_reflectivity, 0.50, 0.90];



%  12. ASSUMPTIONS LOG (values above that are not in CA2)

p.assumptions = {
 'A1', 'thr.rear_caution_sweep step',  '0.25 m',  'Step size for the 4.0-5.5 m sweep; not in CA2.';
 'A2', 'rng.amp_floor / sig_ref',     'Amp 100 at 10 %, 2.5 m', 'Closed: floor = datasheet Amp threshold, placed at the datasheet reach point; signal ~ rho cos(inc)/r^2. Swept later (Guide §9 #7).';
 'A3', 'lid.x',                        '0 m',     'LiDAR post taken at the platform face line. Fixed by decision D6, not swept.';
 'A4', 'lid.y',                        '0.30 m',  'LiDAR post near wall corner of platform (CA2 Fig. 02/03, value approximate). Fixed by decision D6, not swept.';
 'A6', 'proc.lid_median_win',          '3 pts',   '§6.9 names a median filter but gives no window. Circular; samples without a return ignored; at an edge (2 valid of 3) the sample keeps its own value.';
 'A7', 'sim.t_max',                    '120 s',   'Run-time guard only; does not affect results.';
 'A8', 'runs.seed_base',               '4301',    'Arbitrary fixed seed for reproducibility.';
 'A9', 'run.y0',                       '2.0 m',   'Start lateral gap for O1 validation runs (test input only). Typical run back-solves y0 for width-wise alignment.';
 'A10','site.platform_y_near',         '0 m',     'Platform (2.74 m wide) taken to start at the wall line, spanning y = 0-2.74 m.';
 'A11','rng.n_beam_rays',              '5',       'Rays spread evenly across the 2 deg beam, equal weight (real spot is brighter in the centre). 5 vs 9 checked in S4a.';
 'A12','return signal model',          'Lambertian', 'Signal ~ rho cos(inc) / r^2 (diffuse paint). Not valid near the 0.2 m dead zone; overexposure (Amp = 65535) not modelled.';
 'A13','rng.mount_tol',                '+-1 cm',  'Ranger face vs wall line; uniform, per ranger, fixed per run. Tape-measure install. Not in CA2 (§6.4 "to be included").';
 'A14','rng.aim_tol_deg',              '+-2 deg', 'Bracket aim error in plan; uniform, per ranger, fixed per run. Adds ~1 mm at 1.7 m.';
 'A15','rng.drift_tol',                '+-1 cm',  'Temperature drift; uniform, per ranger, fixed per run. TF-Luna manual gives no figure. Not in CA2.';
 'A16','rng.noise_trunc',              '+-6 cm',  'Random error N(0, 3 cm) truncated at the datasheet accuracy (redrawn if outside). sigma kept at 3 cm at all Amp (manual Table 2: 3 cm at Amp 100, less above), so conservative.';
 'A17','surface variation model',      'per-run bias', 'Table 12 +-2.5 cm drawn once per ranger per run (uniform). No corrugation pitch data, so no position-dependent profile; a bias is the worse case for N = 4 averaging.';
 'A18','sr.paint_refl (random runs)', '12-90 %', 'Container paint uniform between the LiDAR minimum (12 %, §6.5) and the datasheet white point (90 %). Darker paint is an O8 stress case.';
 'A19','LiDAR return signal model',    'Lambertian', 'Same as A12: signal ~ rho cos(inc) / r^2, floor at 10 % square-on at 15 m. Gives 39.7 m at 70 % (datasheet 40 m) but 6.7 m at 2 % (datasheet 5 m): optimistic for very dark targets (O8 only).';
 'A20','LiDAR beam',                   '1 ray',   'One ray per sample, no beam divergence (datasheet gives no figure). Limitation, not swept.';
 'A21','lid.n_time_slots',             '10',      'Each sample is taken from the container pose at its own time in the 100 ms rotation, to the nearest 10 ms slot (mid-slot pose). Residual timing error <= 5 ms = 5.6 mm at 4 km/h.';
 'A22','site.building_refl',           '10 %',    'Building wall and back face reflectivity: CA2 worst datasheet point. Conservative (fewest valid points). Checked against 50 % in S4c.';
 'A23','lid.rot_dir, ray grid',        'clockwise, exact grid', 'Rotation clockwise seen from above (datasheet: left-handed frame, angle increases clockwise). Rays at exact multiples of 0.1125 deg from +x; a random grid offset is added in 4d.';
 'A24','bay contents',                 'empty',   'No pillars, doors, goods or people in the bay. A worker in the gap is an O8 case.';
 'A25','LiDAR heading error',          'none',    'Scanner heading assumed exact (user decision 2026-12-14). A 2 deg error would move a point at 16 m sideways by 56 cm; in practice it must be calibrated against the wall and back face at installation. Limitation to state.';
 'A26','cov.s5_lid_R10, cov.s5_rng_R10', '+-10 %', 'Span of the S5 signal-floor sweep: the reach at 10 % reflectivity moved +-10 % around the datasheet points (LiDAR 13.5/15/16.5 m, TF-Luna 2.25/2.5/2.75 m). CA2 sets no tolerance; Guide §9 #7 says sweep it and confirm on site.';
 'A28','proc.lid_wall_mask',           '8 cm',    'LiDAR points with y below the wall line + 8 cm are taken as wall returns and masked (§6.9 "mask behind the wall line", no width given). 8 cm = LiDAR CA4 worst case, so no wall point survives. A container point closer than 8 cm to the wall is also masked; the corner gap then reads up to 8 cm high (inside R3).';
 'A29','proc.lid_split',               '15 cm',   'Cluster split distance between neighbouring LiDAR points (§6.9 gives none). Rear-face spacing is <= 3.2 cm at 16.3 m plus <= 6 cm noise between neighbours, so one face stays one cluster.';
 'A30','ranger averaging rule',        'valid of last 4', 'Filtered gap = mean of the valid frames among the last N = 4; unavailable only if all 4 are invalid. Missing frames are a Layer 1 matter (50 ms timeout, step 9).';
 'A31','proc.lid_corner_tol, lid_face_tol', '10 cm, 5 cm',   'Split-and-merge tolerance. A cluster is split where a point is more than 10 cm off the straight line; the longest piece running along y sets the rear-face line; the face is then grown from it through the cluster while points lie within 5 cm of the line, stopping at the second off-line point in a row. 5 cm = a point''s largest error (+-3 cm random + 0.5 cm rounding = 3.5 cm) + 1.5 cm for the fitted line''s own error near the face ends (lid_face_margin). Step 9.0 (D20): the earlier 3.5 cm had no line margin; O6 (MATLAB) found 68 corner readings in 64 runs more than 15 cm high (up to 106 cm), because two neighbouring healthy points 3.5 cm off the true face sat 4.4 cm off the fitted line and growing stopped short of the corner. Replaying 12,644 Octave scans: largest corner error 15.3 cm -> 3.2 cm, lowest reading unchanged (-1.7 cm, no near-side points taken in), rear gap unchanged. A refit-and-regrow alternative did not help (refitting does not remove the line error). Noise can put the split off the true corner; growing fixes that, and the near side leaves the line at the corner.';
 'A32','lat.resid_lidar, resid_ranger', '50 ms, 10 ms', 'Processing delay added by warning_logic (user decision, 2026-12-16). Table 13 gives 150 ms (LiDAR) and 50 ms (ranger) for transfer + filtering + confirmation. The model already produces the 2nd-scan wait (100 ms) and the N = 4 averaging (40 ms, §6.9), so only the rest is added, plus the 20 ms lamp: no double counting. From the moment a scan SAMPLES the gap below the threshold the LiDAR path takes <= 75 ms (age at delivery, D5) + 100 + 50 + 20 = 245 ms, inside Table 13 (270 ms); the ranger path takes <= 80 ms. From the TRUE crossing, add the wait until the beam next passes that point (0-100 ms): up to about 345 ms with error-free sensors. Table 13 does not include that wait; it stays inside the 0.5 s R1/R2 limit (S5b). The "gap missing" signal takes only the 20 ms lamp delay (Table 14: detection + lamp).';
 'A33','lamp.OFF',                     'lamp dark at start', 'After wake the lamp stays dark until both gaps are first known: the first LiDAR scan that sees the rear face sets every LiDAR flag (about 0.1-0.2 s); later changes need 2 agreeing scans (D10). CA2 §5.3 gives the "ready" signal to the wake-button status LED; §9 allows green only when both gaps are available. If the face is never found the lamp stays dark (no green), not degraded (step 9 adds a start-up rule). Step 9.0 (D20): before, every flag needed 2 agreeing scans first, so a gap read right on a line (start 3 mm above the 0.5 m stop) kept the lamp dark for 0.75 s in O6 run 139 (a missed lateral caution, R8). The same first-scan rule applies after the face was lost and found again.';
 'A34','driver at lateral stop',      'stop, straighten, resume', 'After a lateral stop (red steady) the driver stops, straightens to f = 0 and reverses on at crawl although the lamp stays steady red (the gap, 0.42-0.50 m, stays below the 0.55 m switch-off, §6.9). CA2 §6.1/R2 say stop but not what follows. Only rear stop (red 2 Hz, Table 09) or degraded ends the run. One correction per run: a later lateral stop is ignored. To be cleared with S4 / supervisor (user decision, 2026-12-16).';
 'A35','heading correction',           'at rest, linear ramp over the 1.2 s pause, about near rear corner', 'At standstill psi and gamma ramp linearly to 0 over the A36 resume pause (1.2 s, 1/120 per 10 ms step), turning about the container near rear corner, so the lateral gap is unchanged (conservative). Was one step until step 9.0 (D21): a one-step turn moves the side up to 16 cm at L4 in 10 ms, which the Layer 2 jump check (CA2 7.2, 17 cm / 10 ms) would sit next to and which is not physical. A real articulated truck must roll to change heading; idealisation. Turning about the trailer axle instead would add L3 sin(psi) (up to 0.13 m) to the gap.';
 'A36','drv.resume_delay',             '1.2 s',   'Time from standstill (heading straightened) to moving again = CA2 driver reaction time (App. C). Changes run time only, not any distance.';
 'A37','drv.accel',                    '5.0 m/s^2', 'Speed-up to crawl after the resume delay at the CA2 deceleration (App. C) reused; CA2 gives no acceleration. A real pull-away is likely gentler: that only delays arrival and gives a shorter stop at the rear stop, so this is conservative. 0.056 s, 0.8 cm.';
 'A38','start y0 draw',                'uniform', 'Start lateral gap drawn uniform between the lateral stop line (0.5 m) and the start that just ends at the overhang limit without a lateral stop (start_y0_range). No evidence for a driver placement distribution, so uniform; none drawn above the limit (that case is tested in S5d part E).';
 'A39','drv.spread',                   'N, sd 0.2 s / 0.1 s / 0.5 m/s^2, cut +-3 sd', 'Driver reaction 1.2 s, brake lag 0.6 s and deceleration 5.0 m/s^2 drawn normal about the CA2 values (Guide §3A row A: a nominal is the mean; normal for human timing), cut at 3 sd (reaction 0.6-1.8 s, lag 0.3-0.9 s, decel 3.5-6.5 m/s^2). No source; to be agreed with the supervisor before the batches (Guide §3). Sensitivity: all sd x 2 (step 7b). Used from step 7b.';
 'A40','o2.overspeed_kmh',             '4.5, 5.0, 5.6, 6.0 km/h', 'Overspeed cases for O2. CA2 gives no overspeed value; these bracket the CA2 speeds where a single warning stops protecting (lateral stop alone 4.2 km/h, rear caution 5.6 km/h, §6.1-6.2). Above 4 km/h is outside R1 (approach <= 4 km/h), so results are reported, not judged.';
 'A41','o2.rear_led_y0',               '1.8 m, psi = gamma = 0', 'Rear-led O2 case: lateral gap above 1.5 + 0.05 + 0.15 m, so no lateral warning and the rear caution alone slows the truck (CA2 §6.3). Inside the 2.5 m ranger reach. The container overhangs the platform: a test pose, not a dock.';
 'A42','o2.lat_led_y0',                '0.51 m',  'Lateral-led O2 case: worst truck (3/10 deg) started 1 cm above the lateral stop, so the lateral stop shows at the approach speed (CA2 Table 10 stop column). Test input.';
 'A43','o2.n_per_thr',                 '150',     'Runs per rear caution threshold in the 7b sweep. Zero contacts in 150 shows a contact rate < 2 % at 95 % (rule of three, R5 level). The same 150 draws are used at every threshold (common random numbers).';
 'A44','o2.worst_drv',                 '1.8 s, 0.9 s, 3.5 m/s^2', 'Worst corner of the A39 draws: reaction, brake lag and deceleration all at their 3-sd edge on the bad side at once. A bound, not a likely driver (chance about 1e-9 if independent). One run per threshold in O2b part C. Drawn times act on whole 10 ms steps (driver_model rounds the delay), up to 5 ms of round-off.';
 'A45','o6.speed_kmh',                  'uniform 1-4 km/h', 'Approach speed in the O6 runs: uniform over the span CA2 Table 10 uses (Guide §3A row B: 1-4 km/h in normal runs). CA2 gives no distribution; uniform because it is a bounded range with no evidence of a preferred speed. Above 4 km/h is an O8 stress case.';
 'A46','crawl speed in O6',             '1.0 km/h (fixed)', 'Crawl speed held at the CA2 limit (App. C: 1 km/h) in every run. Guide §3A says "up to 1 km/h" but gives no lower bound; a slower crawl only shortens the stop, so the limit is the worst case.';
 'A47','o6.yaw_deg, o6.gamma_deg',      'uniform 0-3 deg, 0-10 deg', 'Yaw and articulation uniform from 0 to their CA2 limits (App. C), both >= 0: the truck drifts towards the wall (the CA2 §6.1 case; Guide §3A: uniform for bounded angles). Negative yaw puts the front corner nearest the wall, which no sensor measures (D7 limitation); start_y0_range is also written for psi >= 0.';
 'A48','o6.err_end_band',               '0.10 m',  'The O6 R3 error read-out compares each ranger''s filtered reading with the container near side, and skips readings with the ranger within 10 cm of either container end. There the 2 deg beam (6 cm wide at 1.7 m) and the 40 ms N = 4 window (4.4 cm at 4 km/h) straddle the end, and the true gap at the ranger jumps along the slanted rear face. That is coverage (O5, S4e), not reading error. Since step 9.0 the straightening at rest is a 1.2 s ramp (A35, D21), so no frames after it are skipped (the side moves at most about 1.3 mm per step at L4). The warnings are still scored against the full truth by score_run.';
 'A27','coverage grid',               '5 cm, 1 deg, 5 gaps', 'O5 map grid: rear x 0.05-16 m in 5 cm steps; yaw -3 to +3 deg in 1 deg steps (CA2 gives |psi| <= 3 deg, both signs taken); lateral gaps 0.151/0.5/1.0/1.5/1.7 m (1.0 m is a filler). End zones re-scanned in 1 cm steps, +-25 cm. "Seen" = sampling error <= 7 cm (R3 minus LiDAR CA4 worst case).';
 'A49','proc.warn_off_hold',             '1.0 s',   'Switch-off hold (step 9.0, D20): a warning that has shown stays on until its trigger (ranger flag or confirmed LiDAR flag, with the 5 cm hysteresis) has been absent for 1 s; switching on is not delayed, so R1/R2 latency is unchanged and the change is on the safe side. CA2 §6.9 sizes the 5 cm band for a gap that moves through it; under D16 a straightened truck creeps for up to about 40 s at a constant gap just above the 0.5 m line, and the filtered ranger noise (about 1.3 cm) carries the reading across both edges of the band now and then (O6: 333 chatter events in 75 runs, mostly near-straight trucks). 1 s = the chatter window used in scoring (lamp back to a state it left < 1 s before). Degraded is not held.';
 'A50','fi.bias_mag',                  '10-30 cm, random sign', 'Bias fault size, uniform. 10 cm = the CA2 §7.6 detection floor (>= 95 % of biases >= 10 cm); 30 cm = the Layer 3 cross-sensor limit (CA2 §7.3), above which the cross check must catch it. Smaller biases sit inside the R3 15 cm error budget and are not a fault. A bias-size sweep (10/15/20/30 cm) is run as a separate set (D21).';
 'A51','fi.drift_rate',                '5-10 cm/s, random sign', 'Drift fault: offset grows linearly from 0 at onset. A test signal, not a physical rate: temperature drift is far slower and is already in A15 (+-1 cm). The rate makes the drift reach the 10 cm detection floor 1-2 s after onset, inside the time a ranger sees the container (L1 sees it for only a few seconds at crawl). Detection is timed from the moment the offset reaches 10 cm.';
 'A52','fi.loss_dur',                  '0.3-1.0 s',  'Data loss: the sensor stops sending for this long, then sends again (a loose connector or bus burst). Longer than both Layer 1 timeouts (ranger 50 ms, LiDAR 0.2 s, CA2 Table 16) so every loss is detectable; a shorter gap is ridden through by design (N = 4 averaging, 2-scan confirmation). Disconnection is the same with no end.';
 'A53','fi.outlier_*',                 'ranger 10 % of frames, LiDAR 5 % of target points; 30-150 cm', 'Outliers: a hit frame (ranger) or point (LiDAR) is moved by a random 30-150 cm, either sign (multipath, a stray reflection). 30 cm is above the Layer 2 jump limits (17 cm ranger, 22 cm LiDAR, CA2 §7.2) and the cross limit; 1.5 m stays inside the bay. Rates chosen so a ranger sees about 10 hits a second.';
 'A54','fi.point_loss_frac',           '50-100 % of returns', 'LiDAR point loss: each return is lost with this probability, fixed per run (a dirty window, fog on the optics). A healthy scan has about 2,010-2,640 valid points (O6 runs), so 50 % leaves about 1,000-1,300 points (near the Layer 1 limit of 1,000, CA2 Table 16) and more loss falls below it.';
 'A55','fi.simult_types',              'two sensors, one fault each', 'Simultaneous faults: two different sensors (of the 5) fail at the same onset, each with a single-sensor fault drawn from bias, stuck, loss, drift, outliers, disconnect. CA2 §7.5 plans for one or two rangers failing; a LiDAR + ranger pair tests the isolation rule of §7.3.';
 'A56','fault set-up',                 'one sensor, uniform; permanent', 'The faulty sensor is drawn uniformly from the 5 (L1-L4, LiDAR; point loss: LiDAR only). A fault stays from onset to the end of the run (except data loss, A52). Stuck-at = the last frame (ranger) or scan (LiDAR) before onset, repeated (stuck from wake: the first frame or scan). Faulty readings stay on the 1 cm output grid and inside the sensor output window (ranger clamped at 0.2 m, D3). The injector draws no random number before onset, so a fault run equals the healthy run of the same seed until then.';
 'A57','flt.ref_*',                    'building wall, x < -2.24 m, >= 50 points, 6 cm, 3 scans', 'LiDAR reference target (CA2 Table 16 "target range off by a site-tested value for 3 scans"): the building back wall at x = -2.74 m (D1), always in view behind the post. Test value = median x of the points with x < -2.24 m (nominal post position, raw ranges). Healthy scans: about 470 points, median -2.719 to -2.743 m (9b probe; mount and drift A13/A15). Limit 6 cm = the LiDAR worst-case error (Table 12): a healthy LiDAR cannot exceed it, and the median of hundreds of points removes the random part. Fewer than 50 points = target not seen = off. Only the range is checked; the angle check is not modelled (no heading error, A25).';
 'A58','flt.startup_time',             '0.3 s',   'Start-up rule (D21): if a ranger has had a valid reading for 0.3 s and the lamp has not started (no rear face known), show degraded. Healthy start-up is 0.17-0.23 s (step 9.0). Closes the gap where a LiDAR that never finds the face keeps the lamp dark and the driver at approach speed (D15; Step 7 contact).';
 'A59','flt.rng_grace',                '4 frames; not within 0.3 m of the rear corner', 'Layer 2 checks a ranger only after 4 valid frames in a row (= N = 4, A30), and not while the ranger is within 0.3 m of the container''s rear end (the monitor''s own rear-corner estimate, LiDAR or EKF between scans) or of either possible front end (that corner + 6.06 m or + 12.19 m: the only container lengths, 20 ft and 40 ft, CA2 App. C; the A60 band). Layers 3 and 4 skip the same bands. CA2 §7.2 sizes the 17 cm limit for the container side, where the true change is tiny; at the rear end the beam slides along the rear face, which runs nearly along the beam, and the healthy reading falls 10-20 cm per frame for about 8 frames (C9b calibration: 9 of 60 healthy runs falsely excluded a ranger there before this band was added; first pick-up jump up to 20 cm). The front-end bands were added after the first MATLAB 9c run (600 healthy runs): 16 runs (2.7 %) falsely excluded L4 by Layer 2 as a 20 ft container''s front end passed it (rear about 4.9 m out): the beam slides along the front face and the healthy reading rises over a few frames (Octave probe: 0.47 -> 0.60 -> 0.67 -> 0.80 m, then gone; steps up to 13 cm there, over 17 cm in those MATLAB runs). A frame held out by Layer 2 does not reset the count; an invalid frame does.';
 'A60','flt.cross_skip',               '0.30 m',  'Layer 3 skips a ranger within 0.3 m of the LiDAR rear corner (its 2 deg beam and the 40 ms window straddle the container end; the true gap jumps there, A48). Coverage check (D22): a ranger with a valid reading more than 0.3 m past the rear corner (towards the platform), where the LiDAR says no container can be, disagrees. If its reading fits the container side line extended past the corner (within 30 cm), the LiDAR rear is wrong (LiDAR excluded); otherwise the ranger is (ranger excluded). 0.3 m = the 30 cm cross limit of §7.3 used as a distance.';
 'A61','flt.ekf_*',                    'q: 5 m/s^2, 3 deg/1.2 s, 0.125/1.2 s; r: 2 cm, 2 cm, 0.2 deg', 'Layer 4 EKF (CA2 §7.4) tuning, not in CA2. State [x_r, v, a, psi, f] every 0.02 s: x_r -= v dt, a -= f v dt, v / psi / f random walks sized so that over one LiDAR scan period (0.1 s) each can change by its largest real rate x 0.1 s (variance per 0.02 s step = q^2 x 0.1 s x 0.02 s): driver brake 5 m/s^2 (App. C), the D16 straightening 3 deg and f 0.125 in 1.2 s (A35). A first version used the 1.2 s straightening time instead of 0.1 s: the yaw uncertainty between scans then reached about 0.9 deg, which hides about 9 cm at a ranger 10 m along the container, and S9b part D (a 15 cm ranger bias) was missed; changed before any fault run, and Layer 4 recalibrated (A63). Measurement noise from the LiDAR (Table 12 sd 2 cm; yaw error <= 0.2 deg, S5a). Updated from the LiDAR only; rangers are tested against it, never fused, so a biased ranger cannot pull the estimate towards itself.';
 'A62','flt.ekf_win, ekf_sig_w',       '0.1 s, 3 cm', 'Layer 4 test: each ranger residual (filtered gap minus the EKF-predicted gap at the ranger) is averaged over 0.1 s (10 frames); q = mean^2 / (HPH^T + 3 cm^2) (normalised squared difference, CA2 §7.4: about 1 when healthy). 3 cm = the healthy systematic ranger error that averaging cannot remove (surface 2.5 cm, mount 1 cm, drift 1 cm, RSS 2.9 cm). Two windows in a row (0.2 s) leave room for the 300 ms indication limit (R4).';
 'A63','flt.ekf_nis_max',              '14',       'Layer 4 limit on q, two windows in a row. Calibrated (D22, experiments/C9b_ekf_calibration) on 60 healthy runs from their own seed block (seed_base + 9000 + i, never the 600 of O6 / 9c), Layer 4 measuring but not acting. Rule fixed before running: 1.5 x the largest healthy q, rounded up. Result (after the A61 change): largest healthy q = 9.03 (L4; per ranger 3.09 / 7.55 / 6.37 / 9.03; medians 0.6-2.1, near the about 1 of CA2 §7.4; largest at L4 because a small yaw error grows with the distance from the corner) -> limit 14. The first calibration (before the A61 change) gave 5.49 -> 9 and is superseded. Consequence: Layer 4 needs a ranger bias of about sqrt(14) = 3.7 x the healthy spread (about 11-12 cm) to trip, so 10 cm biases may be missed (reported per bias size in 9d). Same 60 runs, other layers: no false fault (after the A59 rear-end band); largest reference deviation 2.2 cm (limit 6), ranger jump 12 cm (17), LiDAR rear jump 12.2 cm (22), Layer 3 residual 16.9 cm (30). Fixed before any fault run.';
 'A64','o7.bias_sizes, n_bias',         '10, 15, 20, 30 cm x 60 runs', 'Bias-size sweep (D21, separate set): one bias of fixed size on a sensor drawn uniformly (L1-L4, LiDAR), random sign. 60 runs per size = the rule of three for >= 95 % detection (Guide §6), so the CA2 §7.6 target (>= 95 % of biases >= 10 cm) can be shown or not at each size. 10 cm = the floor, 30 cm = the Layer 3 limit (A50).';
 'A65','o7.n_wake',                    '20 per type', 'Faults present at wake (D21, separate set): the fault starts at t = 0, before the monitor has seen anything (sizes as A50-A56). 20 runs per type: reported, not judged (CA2 §7.6 targets are about faults in use).';
 'A66','o7.t_hold, onset window',      '2 s hold; onset in the healthy run''s seen window, >= 1 s before its end', 'Onset (D21): each fault run is first run healthy with the same seed (identical up to the onset, S9a). The onset is uniform over the steps where the faulty sensor sees the container in that healthy run (ranger: valid reading; LiDAR: rear face found), ending 1 s (drift: 1 s + time to reach 10 cm) before the healthy run ends. Both runs go on 2 s at standstill after the final stop, so a sensor that only sees the container at the end (L1) still has time. Simultaneous faults: both sensors must see it; the pair is redrawn (10 tries) otherwise. If no window exists the onset is uniform over the run and the run is flagged (onset_unseen).';
 'A67','O7 scoring',                   'detection, isolation, indication', 'Per fault run (9d/9e): reference time = onset (drift: when the offset reaches 10 cm; present at wake: when the faulty sensor first sees the container in the healthy run; a fault caught earlier counts 0, caught before it could matter). Detected = a sensor excluded or a disagreement not isolated after the reference time (onset; drift: when the offset reaches 10 cm). Correctly isolated = the excluded sensors are exactly the faulty ones (unisolated = detected, not isolated). Indication = first degraded on the lamp after the reference time (R4: <= 300 ms). Clear while degraded = green after the first degraded. Masked = detected while the rear stop (red 2 Hz) is already on and stays on, so degraded never shows (D17 puts the rear stop above it; the driver is already told to stop). A fault the monitor never catches is also scored for harm: contact, and missed warnings (score_run).';
 'A68','o8.paint',                     '8, 5, 3 %',  'Dark-paint stress (O8): container paint below the 12 % CA2 minimum (§6.5, A18). By the A12 signal model a ranger at its 1.7 m needed reach still sees 4.6 % paint square-on; the LiDAR needs 12 % for 16.3 m. The LiDAR model is optimistic below 10 % (A19), so these results are a sensitivity, not evidence (Guide §9 limitation).';
 'A69','env.atten_db, o8.atten_db',    '1, 3, 6, 10 dB over 16.3 m', 'Rain and fog (O8) as one knob: a two-way signal loss growing linearly in dB with range, k = dB / 16.3 m, applied to both sensors (factor 10^(-k r / 10)). No eligible evidence gives rain or fog loss for these sensors (CA2 risk register, Guide §9), so the two cannot be told apart and the values only bracket the break point. Swept until something fails (D23).';
 'A70','env.rng_foul, o8.foul',        '0.5, 0.25, 0.1', 'Fouled ranger window (O8): the return signal of one ranger is multiplied by this factor (dust, mud, film on the window). The ranger is chosen by run number (L1-L4 in turn), so no random draw is added.';
 'A71','env.rng_mp_*, env.lid_side_loss', 'ranger 1, 5, 20 % of frames; LiDAR side 25, 50, 90 %', 'Multipath off the wall and a flat container side (O8). Ranger: a share of frames is moved by 30-150 cm, either sign, on every ranger (same size as the A53 outlier fault, but on all rangers and as weather/site, not a sensor fault). LiDAR: a share of the returns from the container sides (all container edges except the rear face) is lost, as a flat, glossy side reflects the beam away.';
 'A72','env.lid_yaw_deg, o8.yaw_deg',  '0.25, 0.5, 1, 2 deg', 'Knocked LiDAR bracket (O8 only): the scanner turns by this angle, so every reported angle is off by it. Overrides A25 (no heading error) for this stress case only (D23). By hand 0.5 deg moves a point at 15 m by 13 cm, so R3 (15 cm) should fail near 0.5 deg at the far end.';
 'A73','env.worker, o8.worker',        '0.4 m square, 50 % reflectivity', 'Worker in the gap (O8): a person as a 0.4 m plan square (shoulder width), reflectivity 50 % (clothing; no CA2 value), standing still in the lateral gap in front of L2 or in the rear gap 0.6 m from the platform. Seen by both sensors. A behaviour check (D23): the lamp and the layers are reported, not scored for R5/R8 (A24); contact with the person is not modelled.';
 'A74','o8.speed_kmh, env.ignore_caution', '4-6 km/h; no slowing at caution', 'Driver stress (O8): (a) overspeed, approach speed uniform 4-6 km/h with the normal driver (A39); (b) no slowing, approach speed as O6 (A45) but the driver ignores every caution and still stops at stop or degraded. Above 4 km/h is outside R1, so (a) is reported, not judged (as A40).';
};

% Site facts and design decisions (not assumptions). Record in the CA4 report.
p.decisions = {
 'D1', 'Building wall continues behind the platform face to x = -2.74 m, closed by a back face (site inspection). Added to the scene in step 4c.';
 'D2', 'LiDAR height 2.0 m is above ground (site).';
 'D3', 'TF-Luna configured with distance limit min = 20 cm, silence = 0 (manual App. II #17), so a target closer than 0.2 m reads 0.2 m and stays valid. The lateral stop (0.5 m) is already on there.';
 'D4', 'Mounting tolerance and drift are modelled as logged new assumptions (step 4b), per Guide §3A and CA2 §6.4.';
 'D5', 'LiDAR mounted with its 0 deg (scan start) towards the building back face, so each scan sweeps the container in one pass (25-67 ms into the scan) and the scan seam never splits the container.';
 'D6', 'LiDAR post fixed at (x, y) = (0, 0.30) m and scan rate fixed at 10 Hz (user decision, 2026-12-08). Not swept.';
 'D7', 'Front-end lateral gap is not monitored (user decision, 2026-12-14). With yaw < 0 the front near corner is nearest the wall and no sensor measures it (S4e: up to 64 cm closer than any measured point, 40 ft at -3 deg). Stated as a limitation; the monitor and the scorer use the gaps at the ranger positions and the rear corner only (Guide §6 ground truth).';
 'D8', 'REPLACED BY D9 (2026-12-16) for the dock position. Was: at a correct dock (true lateral gap 0.151 m) L1 reads the clamped 0.2 m (D3) and the lateral stop is shown (user decision, 2026-12-14). Still holds: no suppression of the lateral stop at the platform.';
 'D9', 'Container docks with a 0.5 m lateral gap (p.dock.lat_gap_target) and may overhang the platform far edge by up to 0.2 m (0.198 m at yaw 0). Cleared with stakeholders: forklift 2.2 m wide (user decision, 2026-12-16). align_start_y0 back-solves the start y for this gap. A true 0.5 m gap sits on the lateral stop threshold, so a stop may still show at the dock (grey zone, Guide §6). PARTLY REPLACED BY D16 (2026-12-16): the 0.2 m overhang limit stays; the 0.5 m docked gap is no longer a target but an outcome of the lateral stop; the back-solve is kept for the 5c tests (O1, S5a, S5c).';
 'D10', 'Lamp priority when several states are active (CA2 Table 09 does not say): rear stop, lateral stop, degraded, rear caution, lateral caution, clear (user decision, 2026-12-16). Stops first: the clearest instruction while the other gap may still be valid. Rear before lateral: the rear margin is thinnest (3 cm, §6.3). CHANGED BY D17: degraded now ranks above lateral stop. LiDAR warnings need 2 agreeing scans to switch on AND off (§6.9); a scan with no rear face neither counts nor breaks the run of 2.';
 'D11', 'Driver reaction after the lamp is 1.2 s + 0.6 s brake lag = 1.8 s. The 0.5 s system allowance in CA2 §6.1-6.2 is replaced in closed loop (step 5c) by the modelled monitor delay (Table 13: 80 ms ranger path, 270 ms LiDAR path, incl. 20 ms lamp). Logged in 5b; used from 5c.';
 'D12', 'Closed loop: the driver treats "degraded" as stop (user decision, 2026-12-16). CA2 does not say; degraded means a gap has no valid sensor and §9 never shows clear then, so the safe act is to stop and hand over to the banksman. Matters from step 9 (faults).';
 'D13', 'Closed loop start position: align_start_y0 back-solves y0 on the error-free closed-loop run (nominal sensors, LiDAR phase 0), iterating until it ends at the 0.5 m docked gap within 1 mm (user decision, 2026-12-16). Noisy runs from that start end near, not exactly at, 0.5 m (a driver aims for a spot but does not hit it exactly); S5c reports the spread.';
 'D14', 'A truck with f < 0.0625 starts inside lateral caution (start gap 0.5 + 16 f < 1.5 m), so the lamp is amber from about 0.2 s and the driver crawls the whole way. Accepted as correct R1.2 behaviour and reported; usability point for S1/S4 (user decision, 2026-12-16).';
 'D15', 'During the dark lamp at start-up (about 0.2 s, A33) the driver keeps the approach speed; CA2 has no wait-for-green step (user decision, 2026-12-16).';
 'D16', 'Lateral stop = stop, straighten, resume (user decision, 2026-12-16; A34-A37). Start y0 is drawn (A38), not back-solved; the docked gap is an outcome: about 0.5 - f x (crawl stopping distance), 0.42-0.50 m, overhang <= 0.20 m. Fixes the near-straight case (f near 0 stopped 10.5 m short under 5c). p.drv.lat_stop_rule = ''correct''; S5c keeps ''halt'' (its 5c evidence stands).';
 'D17', 'Lamp priority: rear stop, degraded, lateral stop, rear caution, lateral caution, clear (user decision, 2026-12-16). Under D16 the truck reverses under a steady red, so a fault must not be hidden behind the lateral stop. CHANGED BY D24: degraded now ranks above rear stop too.';
 'D18', 'Scoring (step 6, score_run; user decision 2026-12-16). R1/R2 latency is counted from the MEASURED crossing, as CA2 words R2 ("when the measured gap falls below"): the sample time of the first of the 2 confirming LiDAR scans, or the first step a ranger''s N = 4 filtered reading is below the threshold, whichever is first; to the first step the lamp covers the warning; <= 0.5 s, checked separately from the grey zone (Guide §6). The latency from the TRUE crossing and the overshoot past the line are reported (CA2 §6.6 does not say which crossing). Degraded covers all four warnings (D12). Contact = true rear OR lateral gap reaches 0; the run also ends on side contact.';
 'D19', 'O2 rear caution sweep uses a rear-led truck (user decision, 2026-12-17; A41). Under D9/D16 the lateral caution always shows before the rear caution (f <= 0.125; the rear would need f > 0.27), so in normal bay geometry the driver is already at crawl when the rear caution shows and the threshold cannot change the outcome (checked in O2a part E). The sweep therefore uses a straight truck far enough from the wall that only the rear warnings show: the CA2 §6.3 caution-to-crawl case.';
 'D20', 'Step 9.0 fixes after the first O6 MATLAB run (user decision, 2026-12-17). (1) Start-up: the first LiDAR scan that sees the rear face sets every LiDAR flag; changes after that need 2 scans (A33; refines D10). Cause: O6 run 139, the only failure, a lamp dark for 0.75 s (missed lateral caution, R8). (2) Rear-face growing tolerance 3.5 -> 5 cm (A31). Cause: corner readings up to 106 cm high in 64 of 600 runs (R3 read-out); Layer 3 (step 9) predicts ranger gaps from this corner. (3) Switch-off hold 1 s for every warning, switching on undelayed (A49). Cause: 333 chatter events in 75 runs (D16 straightened trucks parked inside the 5 cm band). (4) Overhang above the D9 0.20 m limit in 66 of 600 runs (up to 0.236 m) is reported, not changed: overhang = docked gap - 0.302 m, so D9 leaves 2 mm above the 0.5 m target, and a lateral stop up to 3.8 cm early (inside R3) docks the straightened truck wide. A point for S1/S4 (forklift clearance), not a monitor fault. The first O6 result (1 missed in 600, R8 not shown) is reported as found, with these fixes and the re-run.';
 'D21', 'Step 9 set-up (user decision, 2026-12-17, recommended options). (1) The D16 straightening at rest is spread over the 1.2 s resume pause as a linear ramp (A35), so no one-step heading jump reaches the Layer 2/3 checks; S5d and O6 re-run. (2) Start-up degraded rule: degraded if a ranger has seen the container for a set time and the lamp has not started (Layer 1, CA2 §6.5/§7.1; time logged as an assumption when built). (3) Fault runs are separate from the Monte Carlo: the 600 O6 runs stay fault-free; a healthy re-run of the same 600 seeds with Layers 1-4 on counts false faults and gives the final R5/R8; O6 is reported as warning logic only. (4) Each of the 8 CA2 §7.6 fault types gets its own 60 runs, one fault injected per run, own seed block; onset at a random time while the faulty sensor sees the container; faults present at wake-up and the bias-size sweep are separate sets.';
 'D22', 'Step 9b set-up (user decision, 2026-12-17, recommended options). (1) A confirmed sensor fault latches until the next wake: degraded stays on for the rest of the manoeuvre, even if the sensor recovers (CA2 silent; a fault needs a person to look at it). (2) Layer 3 adds a coverage check (A60): a ranger reading a container more than 0.3 m past the LiDAR rear corner disagrees; this catches a frozen LiDAR, which caused rear contact in S9a. (3) The Layer 4 limit is calibrated on a separate block of healthy seeds (A63), fixed before any fault run.';
 'D23', 'Step 10 (O8) set-up (user decision, 2026-12-18, recommended options). (1) Each stress condition is swept in severity until a requirement breaks, since CA2 gives no weather or site values; the break point is the result. (2) 60 runs per severity on the first 60 O6 seeds, layers on, so every stress run is paired with its healthy 9c run. (3) The knocked-bracket case overrides A25 (no LiDAR heading error) for O8 only. (4) Worker in the gap is a behaviour check, not scored for R5/R8. (5) Night and low supply voltage at L4 are not simulated (user, 2026-12-18): night has no sensor effect in the datasheets (the ranges are given at 0 klux) and low supply is a design analysis (CA2 §6.8); both are stated in the report. Design not changed after O7 (user, 2026-12-18): O7 findings are reported, not fixed.';
 'D24', 'Lamp priority: degraded, rear stop, lateral stop, rear caution, lateral caution, clear (user decision, 2026-12-19; branch d24_degraded_over_rear_stop). Replaces the D17 order at the top only. Both degraded and rear stop mean stop to the driver (D12), so the truck moves the same; the lamp now always shows a confirmed fault. Cause (O7, MATLAB 2026-12-18): about 16 runs per fault type had degraded hidden behind the rear stop (masked, not scored for 300 ms), and in 10 runs the A49 1 s switch-off hold kept the rear stop on after CA2 §7.5 dropped the rear warning for an excluded LiDAR, so degraded showed 1.0-1.9 s after detection (finding L2). Cost: at the platform a fault replaces the red 2 Hz "you are at the dock" signal with amber/red 1 Hz; safe only if drivers treat degraded as stop (D12). To confirm with S1/S4 or the supervisor.';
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
assert(p.dock.overhang <= p.dock.overhang_max + 1e-9, 'Container overhang exceeds max limit.');
% A32: worst-case warning paths rebuild Table 13 exactly.
assert(abs(1/p.lid.rate + 1/p.lid.rate + p.lat.resid_lidar + p.lat.lamp - p.lat.lidar_path) < 1e-9, ...
       'LiDAR path (scan + 2nd scan + rest + lamp) ~= Table 13 270 ms.');
assert(abs(1/p.rng.rate + p.proc.rng_avg_N/p.rng.rate + p.lat.resid_ranger + p.lat.lamp ...
           - p.lat.ranger_path) < 1e-9, 'Ranger path (frame + avg + rest + lamp) ~= Table 13 80 ms.');
% Step 4a: the signal model must agree with both datasheet reach points.
reach = @(rho) p.rng.range_max * sqrt(rho / p.rng.refl_ref);
assert(reach(p.rng.refl_ref) >= p.rng.needed_reach, 'TF-Luna reach at 10 %% is below the needed 1.7 m.');
assert(reach(0.90) <= p.rng.dist_limit_max, 'TF-Luna model reach at 90 %% exceeds the datasheet 8 m.');
assert(p.rng.n_beam_rays >= 1 && mod(p.rng.n_beam_rays, 1) == 0, 'n_beam_rays must be a positive integer.');
% Step 4b: the 1 cm output step gives the Table 12 resolution error, and the
% CA4 worst case (Table 12 terms + mounting + drift) must stay within R3.
assert(abs(p.rng.quant / 2 - p.rng.resolution_err) < 1e-12, 'Ranger quant/2 ~= Table 12 resolution error.');
assert(p.rng.worst_case_err_ca4 <= p.req.R3_tol, 'Ranger CA4 worst-case error exceeds R3 (15 cm).');
% Step 4c: the LiDAR signal model must agree with the datasheet and CA2 §6.5.
reach_l = @(rho) p.lid.range_at_10pct * sqrt(rho / p.lid.refl_ref);
assert(reach_l(p.lid.min_reflectivity) >= p.lid.needed_reach, 'LiDAR reach at 12 %% is below the needed 16.3 m.');
assert(abs(reach_l(0.70) - p.lid.dist_limit_max) < 0.05 * p.lid.dist_limit_max, 'LiDAR model reach at 70 %% is not within 5 %% of the datasheet 40 m.');
assert(abs(p.lid.ang_res_deg - 0.1125) < 1e-12, 'LiDAR angular step is not the datasheet 0.1125 deg.');
assert(mod(p.lid.scan_period / p.sim.dt, p.lid.n_time_slots) == 0, 'Time slots must align with 10 ms steps.');
assert(abs(p.lid.quant / 2 - p.lid.resolution_err) < 1e-12, 'LiDAR quant/2 ~= Table 12 resolution error.');
assert(p.lid.worst_case_err_ca4 <= p.req.R3_tol, 'LiDAR CA4 worst-case error exceeds R3 (15 cm).');
% Step 4e: the coverage grid must reach the farthest corner, and a sampling
% tolerance must be left inside R3 after the LiDAR worst case.
assert(abs(p.cov.x_r(end) - p.veh.farthest_corner_x) < 1e-9, 'Coverage grid must end at x_r = 16 m.');
assert(p.cov.seen_tol > 0, 'No R3 margin left for the coverage sampling tolerance.');
assert(p.lid.y >= p.site.platform_y_range(1) && p.lid.y <= p.site.platform_y_range(2), ...
    'LiDAR post y = %.2f m is not on the platform.', p.lid.y);
% O2 (step 7): the rear-led start must stay clear of every lateral warning
% even with the full R3 error, and inside the ranger reach (A41).
assert(p.o2.rear_led_y0 > p.thr.lat_caution_off + p.req.R3_tol, 'O2 rear-led start is not clear of the lateral caution.');
assert(p.o2.rear_led_y0 < p.rng.range_max, 'O2 rear-led start is beyond the ranger reach.');
assert(all(p.thr.rear_caution_sweep >= p.thr.rear_caution - 1e-9), 'Rear caution sweep starts below the CA2 value.');
end