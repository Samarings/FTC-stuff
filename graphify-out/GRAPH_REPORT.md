# Graph Report - FTCSDK  (2026-12-26)

## Corpus Check
- 18 files · ~85,898 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 947 nodes · 2193 edges · 67 communities (28 shown, 39 thin omitted)
- Extraction: 85% EXTRACTED · 15% INFERRED · 0% AMBIGUOUS · INFERRED: 325 edges (avg confidence: 0.84)
- Token cost: 248,771 input · 0 output

## Community Hubs (Navigation)
- Turret Control and Limits
- Yessing Auto and Poses
- Yessing TeleOp and Gamepad Controls
- Turret Tracker Simulator
- Tracker Status and Odometry Aim
- Constants and Chassis Aiming
- Localizer and Vision Gating
- Turret Tracker Core
- Yessing Auto States
- HIVE Look and Fault Probe
- OpMode Imports and Measurements
- Project Guide (CLAUDE.md)
- Feeder
- TIP Tracking and Up Cell
- Shooter Flywheel
- Limelight Vision
- PIDF Store
- Hardware Class Imports
- Shot Solver and Underhand Brief
- Field Frame and Conversion
- Old AUTO Engine Imports
- Game Rules and Scoring
- Old AUTO Steps
- Robot and Pose Storage
- Old AUTO Init Menu
- Turret Lock Check
- Pedro Follower and Pose Finder
- Ball Types and TIP Threshold
- Shooter PIDF Tuner
- Pedro Constants and Pod Offsets
- Old AUTO Step Builders
- Alliance and Tag IDs
- Aimer Interface and Design Briefs
- Odometry Aiming and Simulator Docs
- TeleOp Decisions
- Cheetah Upgrade Notes
- Cluster Center Aiming
- Baseline AUTO Plan
- HIVE and AprilTag IDs
- BIOBUZZ Game Overview
- G304 Robot Placement (motionless after INIT)
- Turret + Limelight 3A brief (older hooded des
- Limelight FOV check (±27° / ±20.5°)
- G304 starting rules (still after INIT)
- Underhand CAD is mid-build (wheel unplaced)
- G402 No AUTO Interference (own half)
- R105 Expansion Limit 18x24x29 in (mechanical)
- R503 Max 8 Motors + 8 Servos
- Hooded shooter hardware (Turret maybe CAD)
- Teleop re-seed pose button
- kV yaw-rate counter-rotation feedforward
- LL Mount Part 1 <4> at back of turret
- New Ramp (~25° slope toward +Y)
- Shooter 5203 motor on front side plates
- 2-3 tags: interpolate s=0 from farthest pair

## God Nodes (most connected - your core abstractions)
1. `TurretTracker` - 84 edges
2. `CLAUDE.md: BIOBUZZ 2026-27 FTC robot code instructions` - 53 edges
3. `BiobuzzAutoBase` - 49 edges
4. `Turret` - 47 edges
5. `YessingAuto` - 43 edges
6. `TurretTrackerSim` - 42 edges
7. `StartupTurretController` - 40 edges
8. `Localizer` - 37 edges
9. `MainTeleOp` - 31 edges
10. `Alliance` - 30 edges

## Surprising Connections (you probably didn't know these)
- `canShoot gate conditions` --conceptually_related_to--> `Feeder`  [INFERRED]
  docs/biobuzz/TURRET_LIMELIGHT_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Feeder.java
- `Turret encoder never reset (RUN_WITHOUT_ENCODER)` --conceptually_related_to--> `Turret`  [INFERRED]
  docs/biobuzz/UNDERHAND_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Turret.java
- `AUTO paths end facing the target` --conceptually_related_to--> `BiobuzzAutoBase`  [INFERRED]
  docs/biobuzz/TURRET_LIMELIGHT_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/auto/BiobuzzAutoBase.java
- `Limelight<->Pedro frame helper (position and heading)` --conceptually_related_to--> `Field`  [INFERRED]
  docs/biobuzz/TURRET_LIMELIGHT_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Field.java
- `During flip: canShoot false, FLIPPING` --conceptually_related_to--> `Feeder`  [INFERRED]
  docs/biobuzz/UNDERHAND_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Feeder.java

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **AUTO HIVE check and retry flow** — claude_yessingauto, claude_hive_check, claude_hive_retry, claude_limelight_auto_only [EXTRACTED 1.00]
- **Odometry-only aiming chain** — claude_mainteleop, claude_turrettracker, claude_odometry_only_aiming, claude_auto_rpm_table [EXTRACTED 1.00]
- **Teleop OpModes in SDK 12 project** — claude_mainteleop, readme_cheetah_upgrade_shooterpidftuner, readme_cheetah_upgrade_servocalibration [EXTRACTED 1.00]
- **Turret +-225 limit safety system** — docs_biobuzz_underhand_brief_rotation_range_225, docs_biobuzz_underhand_brief_flip_rule, docs_biobuzz_underhand_brief_flip_hysteresis, docs_biobuzz_underhand_brief_manual_mode_no_flip, docs_biobuzz_underhand_brief_motor_layer_enforcement, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_turret_turret [EXTRACTED 1.00]
- **Turret zero preservation across AUTO -> TeleOp** — docs_biobuzz_underhand_brief_save_pose_every_loop, docs_biobuzz_underhand_brief_pose_storage_is_fresh_600, docs_biobuzz_underhand_brief_clear_stale_home, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_posestorage_posestorage, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_turret_turret [EXTRACTED 1.00]
- **Operator firing flow** — docs_biobuzz_controls_controls_g2_operator_hold_to_shoot, docs_biobuzz_controls_controls_g2_operator_tap_fire, docs_biobuzz_controls_controls_g2_operator_feeder_reverse, docs_biobuzz_controls_controls_g2_operator_from_start [INFERRED 0.75]
- **Cluster-center fallback ladder (4 / 2-3 / 1 / 0 tags)** — docs_biobuzz_underhand_brief_cluster_center_four_tags, docs_biobuzz_underhand_brief_cluster_center_two_tag_interpolation, docs_biobuzz_underhand_brief_single_tag_fallback, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_shotsolver_shotsolver [INFERRED 0.85]
- **Gated MegaTag2 x/y pose correction flow** — docs_biobuzz_turret_limelight_brief_vision_gates, docs_biobuzz_turret_limelight_brief_latency_median_filter, docs_biobuzz_turret_limelight_brief_partial_correction, docs_biobuzz_turret_limelight_brief_megatag2_yaw_input, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_localizer_localizer [INFERRED 0.85]

## Communities (67 total, 39 thin omitted)

### Community 0 - "Turret Control and Limits"
Cohesion: 0.05
Nodes (21): Home mark zeroing in INIT, stored in PoseStorage, TURRET_MIN/MAX ±150° soft limits (superseded), Stall / encoder sanity TURRET_FAULT, AIM_OFFSET_DEG tunable offset, Aimed criterion: |error| < atan(6 in / distance), low speed, Flip hysteresis (+3 deg), Manual mode stops at +-225, never flips, Motor-layer limit enforcement (zero power, slow zone, stall cutoff) (+13 more)

### Community 1 - "Yessing Auto and Poses"
Cohesion: 0.07
Nodes (9): Start positions AUDIENCE / ALLIANCE_WALL / FAR, AutoPoses, Start, ALLIANCE_WALL, AUDIENCE, FAR, GARDEN, YessingAuto (+1 more)

### Community 2 - "Yessing TeleOp and Gamepad Controls"
Cohesion: 0.06
Nodes (27): Gamepad 1 (Driver) control diagram - Yessing teleop, PS5, G1 Square / Circle: aim trim left / right 0.5 deg per tap, G1 left stick: drive (forward = away from our alliance wall), G1 R2 tap: stick-forward becomes the robot's current facing, G1 INIT only: Square = blue, Circle = red, L1 = robot moved by hand (forget AUTO pose), G1 R1: re-locate from Limelight (rumble when it takes), G1 Cross held: lock position to shoot (robot brakes and holds), G1 L1: raise shovel 5 deg, only while down (+19 more)

### Community 3 - "Turret Tracker Simulator"
Cohesion: 0.14
Nodes (8): TurretTrackerSim, Cap, Cell, Eval, Result, Run, S, Tag3

### Community 5 - "Constants and Chassis Aiming"
Cohesion: 0.06
Nodes (23): Aimer interface with ChassisAimer/TurretAimer, AUTO paths end facing the target, Calibration test OpModes list, CELL y-position conflict (18.8 vs 30.8 in), Teleop chassis aim (rotation only, driver keeps translation), Turret.chooseSetpoint(desiredYaw) algorithm, DECODE shooter PIDF + idle ramp + ready band, Desired robot heading = robotHeading + desiredYaw (+15 more)

### Community 6 - "Localizer and Vision Gating"
Cohesion: 0.08
Nodes (7): Limelight<->Pedro frame helper (position and heading), Latency-compensated median offset window, Localization (odometry + Limelight), MegaTag2 yaw input = heading + turret angle, Pinpoint pod offsets disagree; measure, Vision correction gates (tags>=2, dist, staleness, speed, TIP), Localizer

### Community 8 - "Yessing Auto States"
Cohesion: 0.08
Nodes (26): Not-tipped retry route: second volley into first CELL, then continue, Step, AIM_1, AIM_2, AIM_3, AIM_RETRY, AT_FLOWER, AT_FLOWER_2 (+18 more)

### Community 9 - "HIVE Look and Fault Probe"
Cohesion: 0.16
Nodes (3): Frame, Tag, TrackerFaultProbe

### Community 10 - "OpMode Imports and Measurements"
Cohesion: 0.14
Nodes (11): docs/biobuzz/MEASUREMENTS.md: needed measurements, TURRET_AXIS_OFFSET_FWD_IN = -1.75 (measured), Vision: Limelight wrapper and camera pose, Measurements the code needs from the robot and field, Limelight on turret: lens offset, height, pitch (not yet measured), Reference point: Pinpoint-tracked robot centre, Robot outline 18x18 and start pose (31.3, 6.75, 90 deg), AUTO RPM numbers from the team's shot log (+3 more)

### Community 11 - "Project Guide (CLAUDE.md)"
Cohesion: 0.13
Nodes (23): CLAUDE.md: BIOBUZZ 2026-27 FTC robot code instructions, HIVE AprilTag clusters and up-facing CELL, AUTO RPM distance table MainTeleOp.RPM_POINTS, AUTO shoots exactly as TeleOp (teleopRpm, configureTracker), BIOBUZZ_RULES.md: game rules summary (TU07), BiobuzzAutoBase and AutoPoses (old AUTO engine, unused), Pedro field frame, 180° symmetric, Volley 1 from 4 in forward of START, slow drive, wheel nudge (+15 more)

### Community 12 - "Feeder"
Cohesion: 0.11
Nodes (8): Rules that constrain the code, Feeder, Mode, COLLECT, EJECT, FEED, HOLD, MANUAL

### Community 13 - "TIP Tracking and Up Cell"
Cohesion: 0.13
Nodes (4): CellSide, AUDIENCE, FAR, TipTracker

### Community 14 - "Shooter Flywheel"
Cohesion: 0.13
Nodes (5): Shooter, Mode, ACTIVE, IDLE, OFF

### Community 15 - "Limelight Vision"
Cohesion: 0.15
Nodes (3): Vision, ClusterView, PoseFix

### Community 18 - "Shot Solver and Underhand Brief"
Cohesion: 0.12
Nodes (16): Lost target: hold angle or odometry aim, Left stick press toggles AUTO aim / MANUAL, CAD findings: Onshape 'underhand maybe' Assembly 1 (mid-build), Calibration test OpModes to write, CAMERA_HEIGHT_M = 0.325 estimate, Limelight camera pose on LL Mount (0.094 m fwd, pitch +20), Sections carried over from TURRET_LIMELIGHT_BRIEF, Driver controls on gamepad 2 (assumed) (+8 more)

### Community 19 - "Field Frame and Conversion"
Cohesion: 0.18
Nodes (3): Absolute Pedro field coordinates, rotate180(pose) for blue, Field

### Community 21 - "Game Rules and Scoring"
Cohesion: 0.13
Nodes (17): Field AprilTags (36h11 clusters under CELLS), CELL (up-facing / down-facing), FLOWERS, G403/G404 No Powered Motion in Transition or After Match, G407 Max 4 Scoring Elements Controlled, G410 NECTAR into FLOWER Only Last 60 s, G417 Don't Meddle with the HIVE (shoot own up CELL only), GARDEN (+9 more)

### Community 22 - "Old AUTO Steps"
Cohesion: 0.18
Nodes (5): DriveStep, IntakeDwellStep, ShootStep, WaitStep, Solution

### Community 23 - "Robot and Pose Storage"
Cohesion: 0.16
Nodes (7): INIT selection menu (alliance, start, route, delay, up CELL), Turret encoder never reset (RUN_WITHOUT_ENCODER), PoseStorage.isFresh(600) gate for saved turret home, Re-zero test procedure (restart RC app, re-zero, MANUAL to +-225), Robot.savePose() every loop and in stop(), PoseStorage, Robot

### Community 26 - "Turret Lock Check"
Cohesion: 0.18
Nodes (5): ShotSolver: odometry feed-forward plus Limelight tx, Turret (rotation owner: chooseSetpoint, update), Turret rotation limits: unwrapped, ±225°, 360° flip, Turret lock off-robot check (run-turret-sim.sh), run-turret-sim.sh script

### Community 28 - "Ball Types and TIP Threshold"
Cohesion: 0.17
Nodes (10): BALLS_TO_TIP = 8, canShoot gate conditions, Is 3500 RPM enough? physics estimate, Distance->RPM tables (separate POLLEN/NECTAR), Shoot while moving (velocity lead, v2), Shoot from anywhere shot solver, TIP tracking (cluster ID change, shot count fallback), BallType (+2 more)

### Community 30 - "Pedro Constants and Pod Offsets"
Cohesion: 0.27
Nodes (3): Pinpoint odometry check: 96 in pushes and 10-turn spin, Pod offsets: forwardPodY -120.65 mm, strafePodX -101.6 mm, Constants

### Community 32 - "Alliance and Tag IDs"
Cohesion: 0.25
Nodes (3): Alliance, BLUE, RED

### Community 34 - "Aimer Interface and Design Briefs"
Cohesion: 0.20
Nodes (8): Aimer interface picked by TURRET_FIXED, ChassisAimer: aim by turning the robot while turret fixed, Temporary TURRET_FIXED mode (default until calibrated), TURRET_LIMELIGHT_BRIEF.md: older design, field coords, AUTO plan, TurretAimer (written, not yet run on robot), UNDERHAND_BRIEF.md: current design, Underhand robot design: rotating turret, Limelight 3A, one wheel, Superseded: old CAD/camera pose, +-150 limits, TEMPORARY fixed turret

### Community 36 - "Odometry Aiming and Simulator Docs"
Cohesion: 0.25
Nodes (7): AUTO's field frame: 141.5 in wall to wall, HIVES near 70.75, Odometry-only aiming (USE_LIMELIGHT=false, ODOMETRY_ONLY), Turret tracker simulator (run-tracker-sim.sh, TurretTrackerSim), TrackerFaultProbe: 12 fault checks from a teammate's review, TurretTracker: pure-Java turret aiming for the TeleOp and AUTO, HIVE position on the team's field (not yet measured), run-tracker-sim.sh script

### Community 37 - "TeleOp Decisions"
Cohesion: 0.29
Nodes (7): TeleOp aims at the CELL facing the robot; no TIP detection, Gamepad 2 firing: Cross hold fire, Circle tap fire, R1 feeder out, G1 right trigger: set heading to facing away from our alliance wall, Yessing teleop (MainTeleOp), the match TeleOp, No default aim trims and no shoot-on-the-move lead, Soft power ceiling near target RPM (volleys 2, 3, retry; TeleOp tiles 1 and 5), Re-locating by wall: G1 D-pad forced wall press sets x or y and heading quarter turn

### Community 38 - "Cheetah Upgrade Notes"
Cohesion: 0.29
Nodes (6): PidfStore: saved biobuzz_pidf.txt overrides RobotConstants, README_CHEETAH_UPGRADE.md (Cheetahs 25920 SDK 12.0.0), Dependencies (SDK 12.0.0, Pedro 2.1.2, Panels 1.0.18), pedroPathing Constants and Tuning, ServoCalibration, ShooterPidfTuner

### Community 39 - "Cluster Center Aiming"
Cohesion: 0.40
Nodes (6): Aim target: alliance up-facing CELL cluster center, Cluster center from 4 tags (average), Cluster center from 2-3 tags (s-interpolation), 1 or 0 tags: fall back to odometry aim, Tag IDs in strip order per CELL, Tag strip positions -6.5/-2.75/+2.75/+6.5 in (tagId -> s)

## Knowledge Gaps
- **104 isolated node(s):** `Calibration test OpModes list`, `Calibration test OpModes to write`, `G304 starting rules (still after INIT)`, `resetPosAndIMU in INIT + LOCALIZER READY`, `Start positions AUDIENCE / ALLIANCE_WALL / FAR` (+99 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 194 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **39 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `TurretTracker` connect `Turret Tracker Core` to `Turret Control and Limits`, `Yessing Auto and Poses`, `Yessing TeleOp and Gamepad Controls`, `Turret Tracker Simulator`, `Tracker Status and Odometry Aim`, `Odometry Aiming and Simulator Docs`, `HIVE Look and Fault Probe`, `OpMode Imports and Measurements`, `.isAudienceSide()`, `Turret Lock Check`?**
  _High betweenness centrality (0.153) - this node is a cross-community bridge._
- **Are the 5 inferred relationships involving `BiobuzzAutoBase` (e.g. with `AUTO paths end facing the target` and `Baseline 30 s AUTO plan`) actually correct?**
  _`BiobuzzAutoBase` has 5 INFERRED edges - model-reasoned connections that need verification._
- **What connects `Calibration test OpModes list`, `Calibration test OpModes to write`, `G304 starting rules (still after INIT)` to the rest of the system?**
  _104 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Turret Control and Limits` be split into smaller, more focused modules?**
  _Cohesion score 0.05258033106134372 - nodes in this community are weakly interconnected._
- **Why does `YessingAuto` connect `Yessing Auto and Poses` to `Yessing TeleOp and Gamepad Controls`, `Turret Tracker Core`, `Yessing Auto States`, `HIVE Look and Fault Probe`, `OpMode Imports and Measurements`, `Hardware Class Imports`, `Pedro Follower and Pose Finder`?**
  _High betweenness centrality (0.105) - this node is a cross-community bridge._
- **Are the 6 inferred relationships involving `Turret` (e.g. with `Turret rotation limits (cable wrap protection)` and `Turret encoder never reset (RUN_WITHOUT_ENCODER)`) actually correct?**
  _`Turret` has 6 INFERRED edges - model-reasoned connections that need verification._
- **Should `Yessing Auto and Poses` be split into smaller, more focused modules?**
  _Cohesion score 0.07019230769230769 - nodes in this community are weakly interconnected._