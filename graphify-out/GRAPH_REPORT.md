# Graph Report - FTCSDK  (2026-11-20)

## Corpus Check
- 17 files · ~56,236 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 903 nodes · 2019 edges · 65 communities (26 shown, 39 thin omitted)
- Extraction: 89% EXTRACTED · 11% INFERRED · 0% AMBIGUOUS · INFERRED: 217 edges (avg confidence: 0.84)
- Token cost: 82,356 input · 0 output

## Community Hubs (Navigation)
- OpMode and Telemetry Imports
- Pedro Constants and Config
- Turret Limits and Cable Safety
- Yessing TeleOp (MainTeleOp)
- AUTO Plan and Field Coordinates
- AUTO Engine and Garden Route
- Project Guide (CLAUDE.md)
- Localizer and Vision Gating
- AprilTag Clusters and Vision
- Cluster-Center Aim and Flip Rule
- AUTO Start and Cell Options
- TIP Tracking and Up Cell
- Pedro Velocity Tuners
- AUTO Routes and INIT Rules
- AUTO Poses
- Shooter Class
- AUTO Route Steps
- AUTO Step Builders
- BIOBUZZ Game Rules
- Field Geometry
- Pedro Drive and Circle Tuners
- Shot Solver and TIP Logic
- Pedro Forward/Lateral Tuners
- Turret Zero Across AUTO to TeleOp
- Pedro Tuning Menu
- Servo Calibration
- Temporary Fixed-Turret Mode
- Odometry + Limelight Localization
- Turret Manual/Auto Controls
- Pedro Drawing Helpers
- Turret Placeholders and Constants
- Underhand Brief and Camera Pose
- Turret Aimer
- Aimer Interface
- Turret Calibration
- Pedro Heading Tuner
- Pedro Line Test
- Localization Test
- Turret PIDF Design
- Pedro Lateral Velocity Tuner
- Turret Sim Script
- AUTO Engine vs Rules
- Game Overview and Manual
- Starting Rule and POLLEN
- Older Hooded Brief Goals
- Limelight FOV Check
- Underhand CAD Status
- Rule G402 Own Half
- Rule R105 Size Limit
- Rule R503 Motor/Servo Count
- Hooded Shooter Hardware
- TeleOp Re-seed Pose Button
- Yaw-Rate Feedforward
- Limelight Mount
- Ramp Geometry
- Shooter Motor Mount

## God Nodes (most connected - your core abstractions)
1. `Turret` - 50 edges
2. `BiobuzzAutoBase` - 50 edges
3. `Localizer` - 37 edges
4. `StartupTurretController` - 37 edges
5. `Robot` - 34 edges
6. `Alliance` - 33 edges
7. `Vision` - 29 edges
8. `Shooter` - 24 edges
9. `TipTracker` - 22 edges
10. `AutoPoses` - 22 edges

## Surprising Connections (you probably didn't know these)
- `Turret encoder never reset (RUN_WITHOUT_ENCODER)` --conceptually_related_to--> `Turret`  [INFERRED]
  docs/biobuzz/UNDERHAND_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Turret.java
- `Motor-layer limit enforcement (zero power, slow zone, stall cutoff)` --implements--> `Turret`  [INFERRED]
  docs/biobuzz/UNDERHAND_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Turret.java
- `AUTO paths end facing the target` --conceptually_related_to--> `BiobuzzAutoBase`  [INFERRED]
  docs/biobuzz/TURRET_LIMELIGHT_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/auto/BiobuzzAutoBase.java
- `Cluster center from 4 tags (average)` --implements--> `ClusterView`  [INFERRED]
  docs/biobuzz/UNDERHAND_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Vision.java
- `One pose, one owner (Pedro follower)` --implements--> `Localizer`  [INFERRED]
  docs/biobuzz/TURRET_LIMELIGHT_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Localizer.java

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Turret +-225 limit safety system** — docs_biobuzz_underhand_brief_rotation_range_225, docs_biobuzz_underhand_brief_flip_rule, docs_biobuzz_underhand_brief_flip_hysteresis, docs_biobuzz_underhand_brief_manual_mode_no_flip, docs_biobuzz_underhand_brief_motor_layer_enforcement, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_turret_turret [EXTRACTED 1.00]
- **Turret zero preservation across AUTO -> TeleOp** — docs_biobuzz_underhand_brief_save_pose_every_loop, docs_biobuzz_underhand_brief_pose_storage_is_fresh_600, docs_biobuzz_underhand_brief_clear_stale_home, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_posestorage_posestorage, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_turret_turret [EXTRACTED 1.00]
- **Cluster-center fallback ladder (4 / 2-3 / 1 / 0 tags)** — docs_biobuzz_underhand_brief_cluster_center_four_tags, docs_biobuzz_underhand_brief_cluster_center_two_tag_interpolation, docs_biobuzz_underhand_brief_single_tag_fallback, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_vision_clusterview, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_shotsolver_shotsolver [INFERRED 0.85]
- **Gated MegaTag2 x/y pose correction flow** — docs_biobuzz_turret_limelight_brief_vision_gates, docs_biobuzz_turret_limelight_brief_latency_median_filter, docs_biobuzz_turret_limelight_brief_partial_correction, docs_biobuzz_turret_limelight_brief_megatag2_yaw_input, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_vision_posefix, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_localizer_localizer [INFERRED 0.85]
- **Turret aiming stack** — claude_turretaimer, claude_turret, claude_shotsolver, claude_vision [INFERRED 0.85]
- **Aimer implementations** — claude_aimer, claude_chassisaimer, claude_turretaimer [EXTRACTED 1.00]
- **Teleop OpModes in SDK 12 project** — claude_mainteleop, readme_cheetah_upgrade_shooterpidftuner, readme_cheetah_upgrade_servocalibration [EXTRACTED 1.00]

## Communities (65 total, 39 thin omitted)

### Community 0 - "OpMode and Telemetry Imports"
Cohesion: 0.06
Nodes (22): Calibration test OpModes list, Calibration test OpModes to write, Distance -> RPM tables for POLLEN and NECTAR, clamped to RPM_CAP, Alliance, BLUE, RED, BallType, NECTAR (+14 more)

### Community 1 - "Pedro Constants and Config"
Cohesion: 0.05
Nodes (3): MotorTest, ShooterPidfTuner, Constants

### Community 2 - "Turret Limits and Cable Safety"
Cohesion: 0.06
Nodes (12): Home mark zeroing in INIT, stored in PoseStorage, TURRET_MIN/MAX ±150° soft limits (superseded), Rules that constrain the code, Stall / encoder sanity TURRET_FAULT, Feeder, Mode, COLLECT, EJECT (+4 more)

### Community 3 - "Yessing TeleOp (MainTeleOp)"
Cohesion: 0.09
Nodes (3): MainTeleOp, StartupTurretController, Sample

### Community 4 - "AUTO Plan and Field Coordinates"
Cohesion: 0.08
Nodes (14): AUTO scoring (LEAVE, PARK, TIP), Baseline 30 s AUTO plan, CELL y-position conflict (18.8 vs 30.8 in), Teleop chassis aim (rotation only, driver keeps translation), DECODE shooter PIDF + idle ramp + ready band, Absolute Pedro field coordinates, Key red field positions table, Must change for BIOBUZZ list (+6 more)

### Community 5 - "AUTO Engine and Garden Route"
Cohesion: 0.10
Nodes (5): AutoGardenFlower, Step, AutoPreloadFlower, AutoPreloadGarden, AutoPreloadPark

### Community 6 - "Project Guide (CLAUDE.md)"
Cohesion: 0.07
Nodes (28): CLAUDE.md (BIOBUZZ project instructions), Aimer interface, AprilTags on HIVE cells, biobuzz code package (shared classes, auto, teleop, calibration), BIOBUZZ_RULES.md, ChassisAimer, Field frame (180 deg rotational symmetry), Flywheel RPM policy (cap 3500, POLLEN/NECTAR tables) (+20 more)

### Community 8 - "AprilTag Clusters and Vision"
Cohesion: 0.11
Nodes (6): AprilTag IDs 30-45 per CELL, HIVE rocker with two CELLS; TIP swaps up CELL, 2-3 tags: interpolate s=0 from farthest pair, ClusterView, PoseFix, Vision

### Community 9 - "Cluster-Center Aim and Flip Rule"
Cohesion: 0.15
Nodes (11): AIM_OFFSET_DEG tunable offset, Aim target: alliance up-facing CELL cluster center, Cluster center from 4 tags (average), Cluster center from 2-3 tags (s-interpolation), Flip hysteresis (+3 deg), 1 or 0 tags: fall back to odometry aim, Tag IDs in strip order per CELL, Tag strip positions -6.5/-2.75/+2.75/+6.5 in (tagId -> s) (+3 more)

### Community 10 - "AUTO Start and Cell Options"
Cohesion: 0.14
Nodes (6): Start, ALLIANCE_WALL, AUDIENCE, FAR, GARDEN, BiobuzzAutoBase

### Community 11 - "TIP Tracking and Up Cell"
Cohesion: 0.12
Nodes (4): CellSide, AUDIENCE, FAR, TipTracker

### Community 12 - "Pedro Velocity Tuners"
Cohesion: 0.13
Nodes (5): CentripetalTuner, ForwardVelocityTuner, ForwardZeroPowerAccelerationTuner, LateralZeroPowerAccelerationTuner, TranslationalTuner

### Community 13 - "AUTO Routes and INIT Rules"
Cohesion: 0.16
Nodes (3): G304 starting rules (still after INIT), resetPosAndIMU in INIT + LOCALIZER READY, AutoHoldStill

### Community 15 - "Shooter Class"
Cohesion: 0.13
Nodes (5): Mode, ACTIVE, IDLE, OFF, Shooter

### Community 16 - "AUTO Route Steps"
Cohesion: 0.16
Nodes (3): IntakeDwellStep, ShootStep, WaitStep

### Community 18 - "BIOBUZZ Game Rules"
Cohesion: 0.13
Nodes (17): Field AprilTags (36h11 clusters under CELLS), CELL (up-facing / down-facing), FLOWERS, G403/G404 No Powered Motion in Transition or After Match, G407 Max 4 Scoring Elements Controlled, G410 NECTAR into FLOWER Only Last 60 s, G417 Don't Meddle with the HIVE (shoot own up CELL only), GARDEN (+9 more)

### Community 20 - "Pedro Drive and Circle Tuners"
Cohesion: 0.12
Nodes (3): Circle, DriveTuner, Triangle

### Community 22 - "Shot Solver and TIP Logic"
Cohesion: 0.18
Nodes (10): BALLS_TO_TIP = 8, canShoot gate conditions, Lost target: hold angle or odometry aim, Is 3500 RPM enough? physics estimate, Distance->RPM tables (separate POLLEN/NECTAR), Shoot while moving (velocity lead, v2), Shoot from anywhere shot solver, TIP tracking (cluster ID change, shot count fallback) (+2 more)

### Community 23 - "Pedro Forward/Lateral Tuners"
Cohesion: 0.19
Nodes (3): ForwardTuner, LateralTuner, TurnTuner

### Community 24 - "Turret Zero Across AUTO to TeleOp"
Cohesion: 0.23
Nodes (6): INIT selection menu (alliance, start, route, delay, up CELL), Turret encoder never reset (RUN_WITHOUT_ENCODER), PoseStorage.isFresh(600) gate for saved turret home, Re-zero test procedure (restart RC app, re-zero, MANUAL to +-225), Robot.savePose() every loop and in stop(), PoseStorage

### Community 27 - "Temporary Fixed-Turret Mode"
Cohesion: 0.27
Nodes (5): Aimer interface with ChassisAimer/TurretAimer, AUTO paths end facing the target, Turret.chooseSetpoint(desiredYaw) algorithm, Desired robot heading = robotHeading + desiredYaw, ChassisAimer

### Community 28 - "Odometry + Limelight Localization"
Cohesion: 0.20
Nodes (6): Limelight<->Pedro frame helper (position and heading), Latency-compensated median offset window, Localization (odometry + Limelight), MegaTag2 yaw input = heading + turret angle, Pinpoint pod offsets disagree; measure, Vision correction gates (tags>=2, dist, staleness, speed, TIP)

### Community 29 - "Turret Manual/Auto Controls"
Cohesion: 0.24
Nodes (9): Left stick press toggles AUTO aim / MANUAL, Driver controls on gamepad 2 (assumed), Manual mode stops at +-225, never flips, MANUAL: left_stick_x turns turret (deadband 0.05), Suppress left-stick AUTO/MANUAL toggle while G2 START held, Mode, AIM, MANUAL (+1 more)

### Community 31 - "Turret Placeholders and Constants"
Cohesion: 0.22
Nodes (9): Fixed-mode camera pose relative to robot center on floor, TURRET_AXIS_OFFSET (default 0,0), Unknown values: placeholders table, Motor-layer limit enforcement (zero power, slow zone, stall cutoff), Turret travel -225 to +225 deg, unwrapped from home mark, Turret motor goBILDA 312 RPM (537.7 counts/rev), TURRET_TICKS_PER_DEG = 537.7 x TURRET_GEAR_RATIO / 360, Unknowns table: placeholders, don't block (+1 more)

### Community 32 - "Underhand Brief and Camera Pose"
Cohesion: 0.28
Nodes (8): CAD findings: Onshape 'underhand maybe' Assembly 1 (mid-build), CAMERA_HEIGHT_M = 0.325 estimate, Limelight camera pose on LL Mount (0.094 m fwd, pitch +20), Sections carried over from TURRET_LIMELIGHT_BRIEF, Limelight distance (3D tag pose, ty fallback, EMA, odometry blend), Shooter motor goBILDA 5203 and unplaced 97.8 mm wheel, Turret ring bearing and vertical yaw axis (CAD X -23, Y 5), Underhand turret brief (current design)

### Community 40 - "Turret PIDF Design"
Cohesion: 0.50
Nodes (3): Aimed criterion: |error| < atan(6 in / distance), low speed, Turret PIDF on encoder angle (kF static friction, kV counter-rotate), TurretPIDFTuner OpMode (Panels configurable, step/tag/hold modes)

## Knowledge Gaps
- **79 isolated node(s):** `OFF`, `NECTAR`, `POLLEN`, `ALLIANCE_WALL`, `AUDIENCE` (+74 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 174 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **39 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `BiobuzzAutoBase` connect `AUTO Start and Cell Options` to `OpMode and Telemetry Imports`, `AUTO Plan and Field Coordinates`, `AUTO Engine and Garden Route`, `AUTO Routes and INIT Rules`, `AUTO Poses`, `AUTO Route Steps`, `AUTO Step Builders`, `Turret Zero Across AUTO to TeleOp`, `Temporary Fixed-Turret Mode`?**
  _High betweenness centrality (0.109) - this node is a cross-community bridge._
- **Are the 6 inferred relationships involving `Turret` (e.g. with `Turret rotation limits (cable wrap protection)` and `Turret encoder never reset (RUN_WITHOUT_ENCODER)`) actually correct?**
  _`Turret` has 6 INFERRED edges - model-reasoned connections that need verification._
- **What connects `OFF`, `NECTAR`, `POLLEN` to the rest of the system?**
  _79 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `OpMode and Telemetry Imports` be split into smaller, more focused modules?**
  _Cohesion score 0.06218487394957983 - nodes in this community are weakly interconnected._
- **Why does `Robot` connect `OpMode and Telemetry Imports` to `Pedro Constants and Config`, `Aimer Interface`, `Turret Limits and Cable Safety`, `Localizer and Vision Gating`, `AprilTag Clusters and Vision`, `TIP Tracking and Up Cell`, `Shooter Class`, `Shot Solver and TIP Logic`, `Turret Zero Across AUTO to TeleOp`?**
  _High betweenness centrality (0.107) - this node is a cross-community bridge._
- **Are the 5 inferred relationships involving `BiobuzzAutoBase` (e.g. with `AUTO paths end facing the target` and `Baseline 30 s AUTO plan`) actually correct?**
  _`BiobuzzAutoBase` has 5 INFERRED edges - model-reasoned connections that need verification._
- **Should `Pedro Constants and Config` be split into smaller, more focused modules?**
  _Cohesion score 0.05209274314965372 - nodes in this community are weakly interconnected._