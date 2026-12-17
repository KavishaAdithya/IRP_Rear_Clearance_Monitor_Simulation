# CLAUDE.md: IRP Rear Clearance Monitor Simulation (CA4)

Read this file first. It carries the project state into a fresh session.

## 1. What this project is

Kaveesha's EE4301 IRP (University of Sri Jayewardenepura). The MATLAB simulation (CA4) verifies the CA2 design of an infrastructure-mounted rear-clearance monitor. The monitor helps container trucks reverse parallel to a building at L-shaped loading bays in Sri Lanka.

Concept F, from CA2:
- 1 x Slamtec RPLIDAR S3 on a platform post (2.0 m high, 10 Hz).
- 4 x Benewake TF-Luna rangers L1-L4 on the wall at x = 1.0, 3.5, 6.0, 11.0 m, 2.0 m high, 100 Hz.
- A Raspberry Pi controller with four fault-detection layers.
- A 3-colour lamp that tells the driver what to do.

Repo: `KavishaAdithya/IRP_Rear_Clearance_Monitor_Simulation` (private, push access available). Use branch `step4_realistic_sensors` (off `dev`). Ignore `Realistic_Sensors_v0.1` except as context. The remote prints a harmless "repository moved" notice.

## 2. Source documents (Project "IRP - Kaveesha")

- `CA4 Simulation Implementation Guide.pdf`: the brief (the "Guide"). Section 8 gives the build order. Section 9 gives the decisions.
- `Lankarathna-22ENG080.pdf`: the CA2 design review. It is the main source for every number.
- `SJ-PM-TF-Luna-A03-Product-Manual.pdf`, `Lidar_TFLUNA.pdf`: ranger datasheets.
- `SLAMTEC_rplidar_datasheet_S3_.pdf`: LiDAR datasheet.
- `docking Overhead.jpg`: schematic only. It is not to scale.

Project instruction: ignore any doc that is not a CA submission.

## 3. How to work with the user

- The user has little MATLAB, sensor-fusion and simulation experience. Explain in simple, clear English.
- Give the design justification for every choice. Cite by paper ID (CA2 section or table, datasheet, A##/D## entry).
- Use only what the sheet or paper shows. Say plainly when evidence is missing.
- Workflow is "I push, you run". Write code and test it in Octave. Push to the branch. The user pulls and runs it in MATLAB, then pastes the output.
- Decide the step size yourself. Ask only when a wrong guess would be costly.
- Ask before changing the eligibility rule, deleting rows, or rewriting existing content.
- Do not commit or push unless asked.

## 4. CA4 rules (binding)

1. Use only numbers from CA2 or Guide section 9 decisions. Do not invent parameters. Flag a missing one as an assumption (A##) and log it in `p.assumptions`.
2. Simulated rain, night and flat-wall behaviour are assumptions, not evidence.
3. The monitor must see only sensor readings, never the true gaps.
4. Every assumption goes in `p.assumptions` (A1-A4, A6-A67; there is no A5). Every decision goes in `p.decisions` (D1-D22). Both live in `parameters/default_params.m`.

## 5. Binding user decisions

- D1: building wall at x = -2.74 m.
- D3: clamp ranger readings below 0.2 m.
- A2: signal floor comes from the datasheet.
- D6: LiDAR post fixed at (0, 0.30) m, scan rate fixed at 10 Hz.
- A22: building reflectivity 10%.
- A25: no LiDAR heading error.
- D7: front-end lateral monitoring is a stated limitation.
- D8: replaced by D9 for the dock position (no suppression of the lateral stop still holds).
- D9: the container docks with a 0.5 m lateral gap (`p.dock.lat_gap_target`) and may overhang the platform far edge by up to 0.2 m (0.198 m at yaw 0). Cleared with stakeholders (2.2 m forklift). `align_start_y0` back-solves y0 for it; `container_geometry` reports `overhang` and `aligned` (overhang <= 0.20 m). **Partly replaced by D16**: the overhang limit stays; the 0.5 m docked gap is now an outcome, not a target. The back-solve is kept for O1, S5a, S5c.
- A10: the platform near edge starts at the wall (the docking sketch is not to scale).
- D10: lamp priority rear stop > lateral stop > degraded > rear caution > lateral caution > clear (changed by D17). LiDAR flags need 2 agreeing scans to switch on AND off; an unknown flag (start-up, face regained) takes the first face scan's value (D20).
- D11: driver reaction after the lamp is 1.8 s (1.2 + 0.6); the 0.5 s system allowance is replaced in 5c by the modelled monitor delay (Table 13).
- A32: warning_logic adds only the rest of Table 13: 50 ms LiDAR, 10 ms ranger, + 20 ms lamp (the model already makes the 2nd-scan wait and the 40 ms averaging). The "gap missing" signal gets only the 20 ms lamp delay.
- A33: lamp dark (p.lamp.OFF = -1) until both gaps are first known: the first face scan sets the LiDAR flags (about 0.1-0.2 s; D20, was 2 scans).
- D12: closed loop, the driver treats degraded as stop.
- D13: closed-loop start y0 is back-solved on the error-free closed-loop run (nominal sensors, phase 0) to end at 0.5 m within 1 mm; noisy runs from that start end within about +-2 mm (S5c).
- D14: trucks with f < 0.0625 start inside lateral caution and crawl the whole way; accepted (R1.2), reported, usability point for S1/S4.
- D15: during the dark lamp at start-up the driver keeps the approach speed.
- D16 (step 5d): lateral stop = stop, straighten, resume. On the first lateral stop (red steady) the driver stops; at standstill psi and gamma ramp linearly to 0 over the 1.2 s pause about the near rear corner, gap unchanged (A35, ramp since D21); after 1.2 s (A36) he reverses at crawl (speed-up 5 m/s^2, A37) under the steady red (A34, to clear with S4/supervisor). Only rear stop (red 2 Hz) or degraded ends the run. One correction per run. Start y0 drawn uniform from `start_y0_range` (A38): 0.5 m to 0.502 + about 15.5 f. Docked gap = outcome, about 0.5 - f x 0.647 (0.42-0.50 m). `p.drv.lat_stop_rule = 'correct'`; S5c sets `'halt'` (5c behaviour).
- D17: lamp priority rear stop > degraded > lateral stop > rear caution > lateral caution > clear (a fault must not hide behind the steady red the truck now reverses under).
- D18 (step 6): R1/R2 latency from the MEASURED crossing (first of the 2 confirming LiDAR scans, or the first ranger filtered reading below), to the first step the lamp covers; <= 0.5 s, separate from the grey zone. True-crossing latency and overshoot reported. Degraded covers all warnings in scoring. Contact = rear or lateral gap 0 (run ends on side contact too).
- Start-range lower limit stays 0.5 m (user, 2026-12-16): starts just above it reach the stop at approach speed (CA2 Table 10 4 km/h row); reported.
- CA2 Table 09: amber steady = lateral caution, amber 2 Hz = rear caution, red steady = lateral stop, red 2 Hz = rear stop, amber/red 1 Hz = degraded.
- Code-guide annotations: skip them (user, 2026-12-16).
- D19 (step 7): the O2 rear caution sweep uses a rear-led straight truck at y0 = 1.8 m (A41), because under D9/D16 the lateral caution always comes first. Driver spreads A39 (normal, sd 0.2 s / 0.1 s / 0.5 m/s^2, cut +-3 sd; supervisor to confirm), overspeed set 4.5/5.0/5.6/6.0 km/h (A40), lateral-led start 0.51 m (A42), 150 runs per threshold with common random numbers (A43). All chosen as recommended (user, 2026-12-17).
- D20 (step 9.0, user 2026-12-17): fixes after the first O6 MATLAB run. (1) First face scan sets each unknown LiDAR flag (A33). Cause: run 139, lamp dark 0.75 s, the only O6 failure (missed lateral caution, R8). (2) Face-growing tolerance 3.5 -> 5 cm (A31, `p.proc.lid_face_margin` 1.5 cm for the fitted line). Cause: corner readings up to 106 cm high in 64/600 runs. (3) Switch-off hold 1 s on every warning, switch-on undelayed (A49, `p.proc.warn_off_hold`). Cause: 333 chatter events in 75 runs (D16 straightened trucks parked inside the 5 cm band). (4) Overhang > 0.20 m in 66/600 runs (up to 0.236 m) reported only: overhang = docked gap - 0.302 m, D9 leaves 2 mm; a point for S1/S4. Report the first O6 result as found, then the fixes and the re-run.
- D21 (step 9 set-up, user 2026-12-17, recommended options): (1) A35 straightening is a linear ramp over the 1.2 s pause (no one-step heading jump for Layers 2/3). (2) Start-up degraded rule: degraded if a ranger has seen the container for a set time (proposed 0.3 s; healthy start-up 0.17-0.23 s) and the lamp has not started (Layer 1, CA2 §6.5/§7.1); the time becomes a new A## when built. (3) Fault runs are SEPARATE from the Monte Carlo (user): the 600 O6 runs stay fault-free; a healthy re-run of the same 600 seeds with Layers 1-4 on counts false faults and gives the final R5/R8; O6 = warning logic only. (4) Each of the 8 CA2 §7.6 fault types gets its own 60 runs, one fault per run, own seed block; onset at a random time while the faulty sensor sees the container; wake-up faults and the bias-size sweep are separate sets.

- D22 (step 9b set-up, user 2026-12-17, recommended options; in `p.decisions`): (1) a confirmed sensor fault LATCHES until the next wake (degraded stays on; CA2 silent). (2) Layer 3 adds a COVERAGE check: a ranger reading a container more than 0.3 m past the LiDAR's rear corner disagrees (reading of §7.3; catches a stuck LiDAR, which caused rear contact in S9a). (3) Layer 4 EKF test limit and window are CALIBRATED on a separate block of healthy seeds (not the 600): smallest limit with zero false faults plus a margin, fixed before any fault run, logged as an assumption.

## 6. Frames and key numbers

- Origin is the platform-face/wall corner. +x runs along the wall away from the platform. +y goes into the bay. Yaw psi is positive anticlockwise.
- Drift factor f = sin(psi) + (L3/L2) sin(gamma) = 0.1247 at 3 deg / 10 deg. The lateral gap falls linearly: y(x) = y0 - f(16 - x).
- Docked lateral gap is 0.5 m (D9); far rear corner overhangs the platform by 0.198 m. `p.dock.clearance` (0.151 m, centred gap) is kept only as a test pose in S5a.
- Signal model: rho cos(theta) / r^2 >= s_ref. s_ref is 0.016 m^-2 for the ranger and 4.444e-4 m^-2 for the LiDAR.
- Errors are truncated normal. Ranger: sigma 3 cm, cut at +/-6 cm (effective 2.64 cm). LiDAR: sigma 2 cm, cut at +/-3 cm (effective 1.49 cm).
- Monitor settings:
  - N = 4 ranger averaging (A30).
  - Median window 3 (A6).
  - Wall mask 8 cm (A28).
  - Cluster split 15 cm (A29).
  - At least 5 points per cluster.
  - Corner tolerance 10 cm.
  - Face tolerance 3.5 cm (A31).
  - 2-scan confirmation.
- Layer 3: y_pred,i = a + (x_i - x_r) tan(psi). Fault if the error is above 30 cm for 2 checks.
- "Seen" tolerance is 7 cm (R3 15 cm minus LiDAR 8 cm).
- CA2 facts: Layer 2 limits are 17 cm / 10 ms and 22 cm / 0.1 s. EKF period is 0.02 s. Watchdog is 0.2 s. Rule of three uses 150/600 runs.
- Typical truck is psi 1.5 deg / gamma 5 deg (f = 0.0625, O1); worst is 3 / 10 (f = 0.1247). Under D13 (back-solve) they start at 1.474 m and 2.443 m. Under D16 starts are drawn (typical 0.5-1.471 m).

## 7. Repo layout

- `parameters/default_params.m`: all parameters, assumptions, decisions.
- `model/`: `draw_driver` (A39 driver draws, z first so sd x 2 is paired), `bay_geometry`, `truck_kinematics`, `align_start_y0`, `container_geometry`, `driver_model`, `lamp_to_event`, `simulate_run` (`run.closed_loop` = lamp drives the driver; D16 correction state machine, `out.corr`, `out.n_corr`, `out.off_target`), `start_y0_range` (D16 start range), `set_rear_caution` (moves the caution and its switch-off value together).
- `sensors/`: `ray_cast`, `ranger_model`, `lidar_model`, `scene_segments`, `sensor_realisation`, `fault_inject` (step 9a: between sensors and monitor; modes init/rng/lid/truth; no rand before onset), `fault_draw` (sizes A50-A56, t_on left NaN).
- `monitor/`: `monitor_init`, `preprocess`, `estimate_gaps`, `warning_logic` (optional fault input `fi`, start-up rule A58), `monitor_step` (one step, used by replay and closed loop; optional `rng_rx`; runs `fault_layers` when `p.flt.layers_on`), `monitor_replay`, `fault_layers` (step 9b: Layers 1-4, EKF, isolation, latch; modes init/rng/scan/step).
- `analysis/`: `o6_draw`, `o6_one_run`, `o6_errors` (step 8; R3 errors vs the container near side, A48), `write_rows_csv`, `o2_run`, `o2_margins`, `o2_ol_distance`, `o2b_draw`, `o2b_one_run`, `o2b_print_sweep`, `o2b_thr_str` (step 7), `run_batch` (seeded batch with checkpoint/resume; reuse in step 8), `pct` (percentile without the Statistics Toolbox), `bool_runs`, `last_true_run`, `coverage_map`, `coverage_holes`, `coverage_pose`, `plot_run` (lamp-coloured path for closed loop), `score_run` (step 6 scorer, reads the log only; uses `out.mon`, the monitor readings logged in closed loop), `rule_of_three` (incl. exact Clopper-Pearson bound), `animate_run`, `lamp_colour`, `s6_synth` (made-up logs for S6), `s9a_run` (O6 run i with faults), `lamp_name`, `l3_run`, `l4_run`, `sensor_name` (S9b helpers), `o7_jobs`, `o7_seed`, `o7_one_run` (healthy run -> onset -> fault run -> score, A66/A67), `print_group`, `print_targets`, `ifelse_str` (step 9d).
- `experiments/`: check scripts (O1, S3, S4a-S4e, S5a-S5d, S6, O2a, O2b, O6). Batch scripts (O2b, O6) have a quick mode (`o2b_quick` / `o6_quick = true` before the call), checkpoint every 10 runs in `results/*_ckpt*/` (git-ignored; delete after a parameter change) and report results without PASS/FAIL (only code checks fail). Octave cannot call local functions defined at the end of a script, so helpers go in their own files. Each prints PASS/FAIL checks. Helpers in `analysis/` (`s5b_*`, `s5c_run`, `s5d_run`, `lamp_covers`).
- `results/`: figures written by experiments.
- `docs/code_guide.html`: interactive code guide (see section 9).
- `tools/`: guide build tooling.

## 8. Build status (Guide section 8 order)

1. Parameters: done.
2. Truck and driver (O1): done.
3. Perfect sensors: done.
4. Realistic sensors (O4, O5): done (4a-4e). MATLAB outputs for S4b, S4d and S4e were run earlier.
5. Monitor:
   - 5a estimates: done (commit 7ea49cd). `experiments/S5a_monitor_estimates.m` has 22 checks and takes about 40 s in Octave. **MATLAB 22/22 confirmed by the user (2026-12-16).**
   - 5b warning logic: done in Octave. `monitor/warning_logic.m`, lamp output from `monitor_replay` (E.lamp), `experiments/S5b_warning_logic.m` (49 checks, about 5 min in Octave; helpers `analysis/s5b_*.m`, `lamp_covers.m`). **MATLAB confirmed by the user (2026-12-16).**
   - 5c lamp feeds driver: done in Octave. `experiments/S5c_closed_loop.m` (40 checks, about 9 min in Octave). **MATLAB confirmed by the user (2026-12-16).**
   - 5d stop, straighten, resume (D16, D17): done in Octave. `experiments/S5d_correct_and_resume.m` (helper `analysis/s5d_run.m`; about 15 min in Octave). S5d 69 checks; S5b gained a D17 priority check (50 checks). **MATLAB confirmed by the user (2026-12-16).**
6. Scoring: done in Octave. `experiments/S6_scoring.m` (48 checks, about 2 min in Octave): forced false / miss / contact / grey / latency on made-up logs, rule of three, 4 real closed-loop runs, plot_run + animate_run figures. **MATLAB 48/48 confirmed by the user (2026-12-17).**
7. O2 margins and sweep:
   - 7a margins: done in Octave. `experiments/O2a_margins.m` (66 checks, about 8 min in Octave): A open-loop CA2 Tables 10-11, §6.3 and break-even speeds; B closed loop 1-4 km/h rear-led and lateral-led; C overspeed; D R3-limit reading error applied by moving the lines; E D16 geometry, rear caution 4.0 vs 5.5 m gives identical motion. **MATLAB output not yet confirmed.**
   - 7b rear caution sweep: built, quick mode passes in Octave (25 checks, 10 runs per threshold, about 13 min). `experiments/O2b_rear_caution_sweep.m`: A draw checks; B hand check with drawn drivers; C worst corner (A44); D main sweep 7 thresholds x 150 runs; E sd x 2 at 4.0/4.5/5.0/5.5 m. Full run about 3 h in Octave (about 6.4 s per run), checkpoints in `results/O2b_ckpt/` (resume by re-running; delete after a parameter change). Quick test: `o2b_quick = true; O2b_rear_caution_sweep`. Result rule fixed before running: smallest swept value with zero contacts there and at every larger value (main sweep). **Full run and MATLAB output not yet done.** `p.version` bumped to CA4-params-v2 (2026-12-17).
8. Main Monte Carlo (O6), rear caution 4.0 m (user, 2026-12-17): built, quick mode (20 runs) passes 24 code checks in Octave (about 7 min). `experiments/O6_main_monte_carlo.m`: A draw checks; B builder = s5d_run and S5d numbers; C batch code checks (all done, no timeout, no degraded, lamp dark only at start-up); D results (R5/R8 rule and strict with rule_of_three, grey, contact, latency per warning, chatter, dock outcome, R3 errors in motion, false faults deferred to step 9); E CSV + figures. Seeds `seed_base + 8000 + i`: step 9 re-runs the same 600. Full run about 3 h in Octave (16.5 s per run). Draws: A45 (approach uniform 1-4 km/h), A46 (crawl fixed 1 km/h), A47 (yaw 0-3, articulation 0-10 deg, both >= 0), A39 driver. **MATLAB full run done (2026-12-17, 2.0 s per run, 20 min): 24/24 code checks; R5 0 false (shown), R8 1 missed (run 139, NOT shown); strict 172 false / 330 missed; 704 grey episodes; 0 contact; latency max 721 ms (run 139) else <= 232 ms; chatter 333 in 75 runs; final rear 0.247-1.020 m (86 above the band); overhang max 0.236 m, 66 off-target; LiDAR corner max 105.7 cm (68 scans in 64 runs). Causes found and fixed in 9.0 (D20). **Re-run in MATLAB after 9.0.**
9. Fault injection (O7).
   - 9.0 fixes (D20): done, commit b8050f6 (pushed). `monitor/warning_logic.m` (first-scan flags, switch-off hold `w.t_trig`), `monitor/monitor_init.m`, `parameters/default_params.m` (A31 5 cm, A33, A49, D20, `p.version` CA4-params-v3), S5a yaw design check 0.1 -> 0.2 deg (only pose 40 ft x_r 0.5 m yaw -3 deg: 0.19 deg, 8 near-side points within 5 cm; yaw < 0 outside O6 draws), S5b three hand values changed (start-up 27 -> 17, clears 204 -> 303 and 217 -> 316, all = hand) plus checks A8 (corner on the line from start) and A9 (L4 inside the band: stop steady). Octave: S5a 22/22, S5b 53/53, S5c 40/40, S5d 69/69, S6 48/48, O6 quick 24/24 (corner max 3.2 cm, lateral caution median latency 122 ms, 0 chatter, 0 off-target). O2a/O2b quick: see open issues. Evidence: replay of 12,644 Octave scans, corner max 15.3 -> 3.2 cm, lowest reading unchanged; a refit-and-regrow variant did not help.
   - 9.0b A35 ramp (D21 item 1): done, commit d51b901 (pushed). `model/simulate_run.m` (psi/gamma ramp over the pause; reaches 0 in the resume step before the truck moves), `analysis/o6_errors.m` (A48 skip after the straightening removed: side moves at most about 1.3 mm per step at L4), `parameters/default_params.m` (A35, A48, D21, `p.version` CA4-params-v4), S5d (check 'psi, gamma = 0 once moving again' from row kr+1, new check yaw step = psi/120; 71 checks). Octave: S5c 40/40, S5d 71/71, S6 48/48, O6 quick 24/24 (same results as v3: 0 fail, 0 chatter, corner max 3.2 cm, ranger max 7.9 cm, 0 off-target).
   - 9a fault injector: done in Octave, committed with this file (pushed). `sensors/fault_inject.m`, `sensors/fault_draw.m`, `simulate_run` (`run.fault`; logs `out.log.flt` K x 5 truth for scoring only, `out.log.rng_rx` frame arrived; missing LiDAR scan = not stored), `p.fi` + A50 (bias 10-30 cm), A51 (drift 5-10 cm/s, test signal), A52 (loss 0.3-1.0 s), A53 (outliers ranger 10 % frames / LiDAR 5 % points, 30-150 cm), A54 (point loss 50-100 %), A55 (simultaneous = 2 sensors), A56 (sensor uniform, permanent, stuck = last frame); `p.version` CA4-params-v5; fault type renamed 'point_loss'. `experiments/S9a_fault_injector.m` 40/40 in Octave (about 4 min). Healthy scan has 2,010-2,640 valid LiDAR points. Part C (no layers yet, O6 run 1, onset 21.18 s): ranger faults on L4 change nothing (lamp already steady red from the D16 lateral stop); LiDAR disconnect -> degraded via "gap missing", truck stops 9 m out; L4 bias -20 cm + LiDAR stuck -> REAR CONTACT (frozen rear gap); LiDAR bias -15 cm from wake -> lamp dark 17 s, SIDE CONTACT (7a issue). 9b must catch the last two.
   - 9b plan (user 2026-12-17, D22): 9b-1 monitor gets ranger frame-arrival (rx) + new `monitor/fault_layers.m` (5 sensor fault states, logged). 9b-2 Layer 1: ranger no frame 50 ms; LiDAR no scan 0.2 s, < 1,000 valid points; reference target = building wall at x = -2.74 m (D1): median x of points behind the platform off by > 6 cm (Table 12 LiDAR worst case) for 3 scans (healthy probe: about 470 points/scan, median x -2.719..-2.743); start-up rule (D21): ranger sees container 0.3 s, lamp still dark -> degraded. Not modelled (stated): checksums, supply flag, signal-quality threshold (site test), scan rate (D6), watchdog. 9b-3 Layer 2: 17 cm/frame ranger, 22 cm/scan LiDAR rear; first jump = suspect, held out; persists next reading = fault (CA2 §7 intro); starts after 4 valid ranger frames in a row (healthy probe: max 13 cm, one 20 cm jump 1 frame after a ranger acquired the container's rear end; LiDAR rear max 8 cm/scan). 9b-4 Layer 3: 30 cm, 2 consecutive scans, isolation per §7.3, skip rangers within 0.3 m of the rear corner, + coverage check (D22). 9b-5 Layer 4: EKF 0.02 s, state [x_r, v, a, psi, f], LiDAR-only updates, ranger innovations tested (not fused), NIS over a window, limit calibrated (D22). 9b-6 response §7.5: excluded sensor ignored, degraded (20 ms lamp delay), LiDAR lost -> rear warning off, rangers keep lateral. 9b-7 `S9b_fault_layers.m`: hand checks per layer; S9a contact cases end safely; 20 healthy O6 runs with zero false faults (gate for 9c). Risk: healthy filtered ranger error up to about 8 cm vs 10 cm bias floor -> report detection per bias size.
   - 9b fault layers: done in Octave, committed and pushed. `monitor/fault_layers.m`; `p.flt.layers_on` (default false: S5-S8 and O6 unchanged; 9b-9e switch it on); `simulate_run` logs `out.log.excl` (K x 5), `out.log.unisol`, `out.flt`; A57 (reference target), A58 (start-up 0.3 s), A59 (Layer 2 grace 4 frames + no check within 0.3 m of the monitor's rear corner), A60 (Layer 3 skip band + coverage), A61 (EKF tuning: random walk per 0.1 s scan period), A62 (0.1 s window, 3 cm), A63 (limit 14), D22; `p.version` CA4-params-v6. Calibration `experiments/C9b_ekf_calibration.m` (60 healthy runs, seeds seed_base + 9000 + i, Layer 4 measuring only; `c9b_runs` option splits it): first pass found 9/60 false Layer 2 exclusions at the rear end (beam slides along the rear face, healthy 10-20 cm/frame) -> A59 band; then 0 false faults; first EKF tuning (1.2 s random walk) hid 9 cm at 10 m -> A61 fixed; final largest healthy q 9.03 (L4) -> limit 14. Healthy margins: reference 2.2/6 cm, ranger jump 12/17, LiDAR jump 12.2/22, Layer 3 16.9/30. `experiments/S9b_fault_layers.m` 45/45 (about 15 min): hand checks per layer, closed loop (O6 run 1: L4 loss 60 ms, L4 +20 cm 30 ms (L2), LiDAR disconnect 170 ms, point loss 80 % 170 ms, LiDAR +10 cm 270 ms (reference), LiDAR stuck 5.07 s (coverage), L4 -20 + LiDAR stuck unisolated 240 ms, LiDAR -15 cm from wake 370 ms; no contact; never clear once degraded), 20 healthy calibration-block runs 0 false faults. Layer 4 sensitivity: smallest bias caught 11.4 cm (1 m from the corner) to 13.8 cm (6 m): 10 cm ranger biases will often be missed (report per size in 9d). Known gaps: stuck ranger (true gap barely changes), LiDAR outliers (unisolated late in a probe). S5b 53/53 and S6 48/48 unchanged (layers off).
   - 9c healthy re-run with layers on: built, quick mode passes in Octave, committed and pushed. `experiments/O6_main_monte_carlo.m` with `o6_layers = true` (same 600 seeds, draws, scoring; outputs/checkpoint `*_layers*`, `results/O6_ckpt_layers/`); C check "degraded only where a layer / start-up rule acted"; D6 false faults (excluded / unisolated / start-up rule, rule of three, list of runs); part F compares run by run with the layers-off checkpoint `results/O6_ckpt/o6_runs.mat` (same machine). `analysis/o6_one_run` adds n_excl, unisol, flt_first, flt_layer, t_flt, su_deg. Octave quick (20 runs, 22 s/run): 24/24 code checks, 0 false faults, 20/20 runs identical to layers off, R5/R8 0/0, latency max 231 ms. Full 600: run in MATLAB AFTER the layers-off O6 re-run (delete `results/O6_ckpt` first, it is pre-9.0), then `o6_layers = true; O6_main_monte_carlo`. These R5/R8 are the final ones (D21).
   - 9c MATLAB full run (2026-12-17, 2.6 s/run, v6): 24/24 code checks; R5 0 false, R8 0 missed (both SHOWN, bound 0.50 %); strict 169 / 312; 0 contact; latency max 232 ms; chatter 27 events in 17 runs (f 0.003-0.068, to examine); overhang max 0.295 m, 66 off-target, docked lateral max 0.597 m (to examine; first O6 MATLAB run had 0.236 / 0.538); final rear max 4.481 m. FALSE FAULTS 16/600 (2.67 %), all L4 Layer 2 as a 20 ft container's FRONT end passed L4 (rear about 4.3-4.5 m at the end); part F: the 16 differing runs are exactly these. MATLAB S9b failed 4 checks for the same cause (O6 run 1 is one of them). FIX v8 (committed with 9d, pushed): A59 band also around both possible front ends (rear corner + 6.06 m / + 12.19 m, 20 ft / 40 ft, CA2 App. C), for Layers 2, 3 and 4 (`at_end` in fault_layers). Octave: C9b re-run 0 false faults, largest q still 9.03 -> limit stays 14; S9b 48/48 (new B2 checks: same 20 cm step at a 20 ft / 40 ft front end not checked, mid-side faulted; Layer 4 test container moved to x_r 4 m, since L4 at 6 m from the corner now sits in the 20 ft front band); O7 quick unchanged. NEXT in MATLAB: delete `results/O6_ckpt_layers`, re-run `o6_layers = true; O6_main_monte_carlo`; re-run S9b. Asked the user for the layers-off O6 re-run output and `O6_runs.csv` / `O6_runs_layers.csv` (chatter, overhang).
   - 9d fault runs: built, committed and pushed (with the v8 fix); full run in MATLAB pending. `experiments/O7_fault_injection.m` (options `o7_quick`, `o7_sets`; checkpoint `results/O7_ckpt/`): set 1 main 8 types x 60, set 2 bias sweep 10/15/20/30 cm x 60 (A64), set 3 present at wake 8 x 20 (A65); 880 runs, each run twice (healthy pass places the onset in the seen window, A66); `simulate_run` gains `run.t_hold` (2 s at standstill after the final stop, A66); scoring A67 (reference time, detected, isolated, unisolated, wrong, degraded <= 300 ms, masked by rear stop (D17), clear after degraded, contact, missed) and rule-of-three targets per type (print_targets). Seeds `seed_base + 10000 + 10000 (set-1) + 1000 group + j`, fault draw +500000. `p.version` CA4-params-v7. Quick test (Octave, 28 runs, 45 s per run incl. both passes, about 23 min): 8/8 code checks; main set (2 per type): all detected except 1 of 2 stuck (stuck ranger, known gap); deg <= 0.3 s missed in drift (722 ms) and simultaneous (1180 ms, one not isolated); bias/outliers 1 masked by the rear stop; bias sweep 10 cm missed (Layer 4 sensitivity), 15/20/30 cm caught; wake: bias/drift/outliers on a ranger caught 1.3 s after it first sees the container (Layer 2 sees no jump), loss/disconnect/point loss caught before it matters; no contact, no clear after degraded, 0 false faults before onset. Fixes during the quick test: stuck from wake holds the first frame/scan (A56; the LiDAR version passed healthy scans before), wake timing from first seen (A67), NaN-aware draw check. Probe (Octave): L1 bias 24 cm detected 10 ms, isolated, masked by the rear stop; L2 drift detected 0.88 s after 10 cm; L4 + LiDAR simultaneous isolated, degraded 30 ms; 10 cm bias on L2 missed (Layer 4 sensitivity); wake L2 bias 23 cm caught when L2 first sees the container.
   - 9a-9e (plan): fault injector `sensors/fault_inject.m`; Layers 1-4 (CA2 §7.1-7.5); healthy re-run of the 600 O6 seeds (false faults, final R5/R8); 8 fault types x 60 runs + bias sweep; scoring (detection >= 95 %, isolation >= 90 %, indication <= 300 ms, no green while degraded, no contact). Decisions settled as D21. 10. Stress (O8). 11. Reliability (O9). 12. Report.

## 9. Open issues

- **S5c results:** closed loop, 20 realistic runs: no contact, zero false/missed, latency <= 400 ms, final rear gap 0.39-0.43 m (CA2 §6.2: 0.20-0.50), final lateral 0.498-0.502 m. 1 of 10 typical runs was stopped by a grey-zone lateral stop near the dock. Typical run crawls about 47 s (D14).
- **For step 7/8 (D9 effects):** (1) the lateral caution always comes before the rear caution (needs f > 0.27 otherwise; max 0.125), so the §6.3 3 cm rear caution-to-crawl margin is never exercised. (2) Straight approaches (f near 0) sit on the 0.5 m lateral stop line: in S5c part D (f = 0) L4 lights the lateral stop at x = 11 m and the truck stops 10.5 m short of the platform. Any f < 0.0094 stays in the grey zone the whole run. RESOLVED by D16 (step 5d): the truck stops, straightens and resumes; S5d part D docks the f = 0 truck at the platform.
- **S5d results (D16):** error-free: typical docks at 0.458 m lateral, worst 0.408 m (both = hand), final rear 0.415 m, overhang 0.156 / 0.106 m. Starts 0.9-1.4 m dock at 0.446-0.463 m (reading bias varies along the bay). f = 0 truck now docks (rear 0.39-0.44 m). Start 0.10 m above the limit: off-target (overhang 0.299 m). 20 realistic runs with drawn starts: no contact, zero false/missed, overhang <= 0.198 m, no degraded from the heading jump.
- **MATLAB confirmation (2026-12-16):** S5a 22/22, S5b 50/50, S5c 40/40, S5d 69/69. Hand-number checks identical to Octave; random-draw parts differ (different generators) but pass. MATLAB S5d part G: worst truck smallest docked gap 0.186 m at start 0.506 m (stop reached at approach speed); consistent with CA2 Table 10 4 km/h row (closing 0.334 m, margin +0.016 m). Suggest keeping the start lower limit at 0.5 m and reporting these. Typical strict counts: 3 false, 6 missed lateral (grey zone, pass). `p.version` still reads 2026-11-21: bump before final runs.
- **Latency finding (S5d):** a mid-bay lateral stop at crawl is 600-810 ms after the TRUE crossing error-free, up to 1180 ms realistic, but 222-224 ms after the MEASURED crossing (R2 is worded on the measured gap). Cause: the corner reads 1-2 cm high and the lateral gap closes only f x 0.28 m/s. True gap when the stop shows is at most 6.2 cm below the line (R3 15 cm). S5d checks the measured latency and the R3 overshoot; step 6 scoring must settle which latency R1/R2 use.
- **Start range lower bound (S5d):** DECIDED keep 0.5 m. Starts just above 0.5 m reach the stop line before the truck is at crawl (MATLAB: start 0.506 m, worst truck, docked 0.186 m), as CA2 Table 10's 4 km/h row predicts. Report them.
- **O2a results (Octave, error-free sensors, CA2 driver):** rear-led room when crawl is reached at 4 km/h 0.583 m (CA2 §6.3: 0.028 m; difference = 2 x 15 cm of R3 error not present + (0.5 s - modelled 0.26 s) x v). CA2 worst case (caution 15 cm late, stop 15 cm early) still leaves 0.322 m. Overspeed rear-led: crawl reached before the line up to 4.5 km/h; 5.0 km/h stops at 0.41 m; 5.6 km/h stops at 0.076 m; 6.0 km/h contact (CA2 says the rear caution protects to 5.6 km/h). Lateral-led (stop at speed, start 0.51 m): smallest lateral gap 0.207 m at 4 km/h, 0.024 m at 6 km/h, no contact; always above CA2 Table 10. Contact in the sweep therefore needs roughly 0.5 s of extra driver delay or a weak brake: the A39 tail sets the 7b result.
- **O2b quick test (Octave, 10 runs, not a result):** main sweep 0 contacts at every threshold, smallest room 0.076 m at 4.0 m; final rear gap does not depend on the caution (stop at crawl). Worst corner (A44) contacts at 4.0 m only (4.25 m: 6 mm left). sd x 2: 1 contact in 10 at 4.0 m. User accepted A39 and the Step 9 note (2026-12-17).
- **O6 quick test (Octave, 20 runs, not a result):** 0 false / 0 missed under the grey-zone rule; strict 3 false / 13 missed (all grey zone, mostly the lateral stop at the dock, D16); 0 contact; measured latency max 231 ms; no chatter; final rear 0.34-0.98 m: 3 runs above the CA2 §6.2 band, all stopped short because the lateral stop came with the rear within about 1.5 m of the platform, so the truck rested inside the rear stop zone and the rear stop ended the run (safe, but short of the dock: report as a D16 usability point). 19 of 20 crawled the whole way (D14). R3 in motion: LiDAR rear max 3.3 cm, ranger max 7.7 cm, LiDAR corner max 15.3 cm (one scan in 518 in one run: the fitted face ends a few points short of the corner, A31; single scan, 2-scan confirmation keeps it off the lamp). Read-out artefacts found and removed (A48): rear face sweeping past a ranger, and the one-step heading straightening (A35).
- **Open issue for step 9 (found in 7a):** with every LiDAR range 15 cm short (a mount/bias fault beyond A13/A15), the monitor never finds the rear face, the lamp stays dark (A33) and the driver keeps the approach speed (D15) into the platform: contact. Layer 1 ("no corner" while rangers see a container, CA2 §6.5/§7.1) must turn this into degraded. Include a LiDAR range bias in the O7 fault set.
- **S6 notes:** S5b-S5d still use their light scorer (`s5b_score_lamp`); switching them to `score_run` is a later cleanup, ask first. In real runs the lateral stop is a strict-missed / grey event (true latency 0.54-0.81 s) but passes under D18.
- **Latency finding (S5b):** from the moment a scan samples the gap, the LiDAR path is 224-232 ms (inside Table 13's 270 ms). From the TRUE crossing it is 300-360 ms error-free and up to 400 ms realistic, because Table 13 omits the wait until the beam next passes (0-100 ms) and the corner reads about 2 cm high. Still inside R1/R2's 0.5 s; watch it in the 600-run batch.
- `align_start_y0`: open loop exact (one pass); closed loop iterates (D13, usually 2 passes).
- `driver_model` takes the allowance as input: 0.5 s scripted open loop (O1 keeps CA2's numbers), 0 in closed loop (D11).
- Phase 2 and 3 guide explanations were written from reading the code. Their numbers were not re-run in Octave.

## 10. Code guide (interactive HTML)

`docs/code_guide.html` is one self-contained page. It has a file tree, clickable links between files, shaded explanation units with plain English, equations, symbol tables and A##/D## reference cards. Phases 0-3 are done (22 files, 204 units, 159 equations). `experiments/` is not yet annotated (Phase 4). The user has not chosen between full units and one-line summaries. I recommend full units grouped by check.

Rebuild:
```
cd tools && npm install        # once, installs katex 0.16.11
python3 tools/build_guide.py            # needs PyYAML
python3 tools/build_guide.py --accept   # refresh docs/annotations/guide.lock.json
```

Annotations live in `docs/annotations/<folder>__<file>.yaml`. Format per file: `file:`, `summary:`, then `units:`. Each unit has `lines:[a,b]`, `title`, `plain` (one paragraph per source line), `eq: [{tex, note}]`, `symbols: [[code, tex, meaning]]`, `why: [A##/D##]` and `refs`.

Rules and gotchas:
- Every line of an annotated file must sit in exactly one contiguous unit, or the build fails.
- If a unit's code changes, the build warns and the page shows "code changed". Update the text, then run `--accept`.
- Quote any `title:` or `summary:` that contains ": ".
- Quote the symbol names `"on"` and `"off"`, because YAML reads them as booleans.
- Wrap long equations in `\begin{gathered} ... \\ ... \end{gathered}` so they do not overflow the 430 px panel.
- No worked examples (user decision).
- Each new build step should ship its guide annotations in the same commit.

## 11. Testing notes

- Run experiments in Octave before pushing. The user runs the same scripts in MATLAB.
- Keep code compatible with both. Avoid MATLAB-only toolboxes.
- When quoting numbers in explanations, re-run them in Octave first.
