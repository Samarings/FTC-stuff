# Graph Report - FTCSDK  (2026-11-16)

## Corpus Check
- 9 files · ~87,073 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 1330 nodes · 3212 edges · 83 communities (36 shown, 47 thin omitted)
- Extraction: 90% EXTRACTED · 10% INFERRED · 0% AMBIGUOUS · INFERRED: 312 edges (avg confidence: 0.84)
- Token cost: 117,735 input · 0 output

## Community Hubs (Navigation)
- SDK and Library Imports
- Turret Control and Tuner
- DECODE BlueFar Auto
- DECODE RedFar Auto
- StartupTurretController
- DECODE AutoTest
- DECODE BlueMain Auto
- DECODE RedMain Auto
- DECODE BlueMulti Auto
- DECODE RedMulti Auto
- Calibration File Imports
- BIOBUZZ AUTO Engine
- Limelight Tag Clusters
- DECODE Intake Auto Test
- TIP Tracking and Up Cell
- Localization and Vision Gating
- DECODE MainTeleop
- Localization Test
- Shooter, Feeder and RPM
- DECODE NewTestTeleop
- AUTO Poses
- Shooter, Feeder and RPM (2)
- BIOBUZZ TeleOp
- Pedro Tuners (Drive/Heading)
- Heading Hold and Saved PIDF
- AUTO Route Builders
- Shot Solver and AUTO Steps
- DECODE 2-Player Limelight TeleOp
- Robot Hub
- BIOBUZZ Game Rules
- Pedro Path Test Shapes
- DECODE Testing OpMode
- Aimer Interface
- Turret Briefs and Cable Limits
- AUTO Plan and Field Coordinates
- Pedro Forward/Lateral Tuners
- Temporary Fixed-Turret Mode
- Turret Aimer and Fixed Flag
- Shot Solver and AUTO Steps (2)
- Field Geometry
- Pedro Zero-Power Tuners
- Shooter Tuning
- Auto Hold Still
- Preload Routes and Red/Blue Rotation
- Project Guide (CLAUDE.md)
- Localization and Vision Gating (2)
- ShooterPidfTuner
- Panels Field Drawing
- AutoGardenFlower
- Turret Calibration
- Project Guide (CLAUDE.md) (2)
- Limelight Tag Clusters (2)
- Auto Preload Flower
- Turret Tuner Modes
- Pedro Tuners (Drive/Heading) (2)
- Pedro Line Test
- Pedro Localization Test
- Lateral Velocity Tuner
- run-turret-sim.sh
- BIOBUZZ Game Overview
- G304 Robot Placement (motion
- Turret Briefs and Cable Limits (2)
- Turret Briefs and Cable Limits (3)
- Underhand CAD is mid-build (
- G402 No AUTO Interference (o
- R105 Expansion Limit 18x24x2
- R503 Max 8 Motors + 8 Servos
- Hooded shooter hardware (Tur
- Robot Hub (2)
- Underhand Camera Pose (2)
- New Ramp (~25° slope toward 
- Shooter 5203 motor on front 

## God Nodes (most connected - your core abstractions)
1. `BiobuzzAutoBase` - 57 edges
2. `Turret` - 56 edges
3. `Robot` - 42 edges
4. `Localizer` - 39 edges
5. `RedMulti` - 38 edges
6. `Alliance` - 38 edges
7. `BlueMulti` - 38 edges
8. `StartupTurretController` - 36 edges
9. `Vision` - 35 edges
10. `IntakeAutoTest` - 35 edges

## Surprising Connections (you probably didn't know these)
- `Turret encoder never reset (RUN_WITHOUT_ENCODER)` --conceptually_related_to--> `Turret`  [INFERRED]
  docs/biobuzz/UNDERHAND_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Turret.java
- `Cluster center from 4 tags (average)` --implements--> `ClusterView`  [INFERRED]
  docs/biobuzz/UNDERHAND_BRIEF.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Vision.java
- `Underhand robot design summary` --conceptually_related_to--> `Vision`  [INFERRED]
  CLAUDE.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Vision.java
- `TIP threshold BALLS_TO_TIP = 8` --conceptually_related_to--> `TipTracker`  [INFERRED]
  CLAUDE.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/TipTracker.java
- `Pedro field frame, 180-degree symmetry (rotate180)` --implements--> `Field`  [INFERRED]
  CLAUDE.md → TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/Field.java

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Turret +-225 limit safety system** — docs_biobuzz_underhand_brief_rotation_range_225, docs_biobuzz_underhand_brief_flip_rule, docs_biobuzz_underhand_brief_flip_hysteresis, docs_biobuzz_underhand_brief_manual_mode_no_flip, docs_biobuzz_underhand_brief_motor_layer_enforcement, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_turret_turret [EXTRACTED 1.00]
- **Turret zero preservation across AUTO -> TeleOp** — docs_biobuzz_underhand_brief_save_pose_every_loop, docs_biobuzz_underhand_brief_pose_storage_is_fresh_600, claude_rezero_button, docs_biobuzz_underhand_brief_clear_stale_home, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_posestorage_posestorage, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_turret_turret [EXTRACTED 1.00]
- **Cluster-center fallback ladder (4 / 2-3 / 1 / 0 tags)** — docs_biobuzz_underhand_brief_cluster_center_four_tags, docs_biobuzz_underhand_brief_cluster_center_two_tag_interpolation, docs_biobuzz_underhand_brief_single_tag_fallback, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_vision_clusterview, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_shotsolver_shotsolver [INFERRED 0.85]
- **Gated MegaTag2 x/y pose correction flow** — docs_biobuzz_turret_limelight_brief_vision_gates, docs_biobuzz_turret_limelight_brief_latency_median_filter, docs_biobuzz_turret_limelight_brief_partial_correction, docs_biobuzz_turret_limelight_brief_megatag2_yaw_input, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_vision_posefix, teamcode_src_main_java_org_firstinspires_ftc_teamcode_biobuzz_localizer_localizer [INFERRED 0.85]

## Communities (83 total, 47 thin omitted)

### Community 0 - "SDK and Library Imports"
Cohesion: 0.07
Nodes (4): MotorMappingTest, OneMotorTesting, Constants, PoseTest

### Community 1 - "Turret Control and Tuner"
Cohesion: 0.05
Nodes (21): Off-robot turret sim check (run-turret-sim.sh), Home mark zeroing in INIT, stored in PoseStorage, TURRET_MIN/MAX ±150° soft limits (superseded), Stall / encoder sanity TURRET_FAULT, Left stick press toggles AUTO aim / MANUAL, Driver controls on gamepad 2 (assumed), Flip hysteresis (+3 deg), Manual mode stops at +-225, never flips (+13 more)

### Community 2 - "DECODE BlueFar Auto"
Cohesion: 0.07
Nodes (27): BlueFar, PathState, AT_BAR_INTAKE_WAIT, BAR_TO_SHOOT_FOLLOW, BRAKING_1, BRAKING_2, BRAKING_BAR, BRAKING_PRELOAD (+19 more)

### Community 3 - "DECODE RedFar Auto"
Cohesion: 0.07
Nodes (27): PathState, AT_BAR_INTAKE_WAIT, BAR_TO_SHOOT_FOLLOW, BRAKING_1, BRAKING_2, BRAKING_BAR, BRAKING_PRELOAD, DONE (+19 more)

### Community 4 - "StartupTurretController"
Cohesion: 0.09
Nodes (3): MainTeleOp, Sample, StartupTurretController

### Community 5 - "DECODE AutoTest"
Cohesion: 0.07
Nodes (26): AutoTest, PathState, AT_BAR_INTAKE_WAIT, BAR_TO_SHOOT_FOLLOW, BRAKING_1, BRAKING_2, BRAKING_3, BRAKING_BAR (+18 more)

### Community 6 - "DECODE BlueMain Auto"
Cohesion: 0.07
Nodes (26): BlueMain, PathState, AT_BAR_INTAKE_WAIT, BAR_TO_SHOOT_FOLLOW, BRAKING_1, BRAKING_2, BRAKING_3, BRAKING_BAR (+18 more)

### Community 7 - "DECODE RedMain Auto"
Cohesion: 0.07
Nodes (26): PathState, AT_BAR_INTAKE_WAIT, BAR_TO_SHOOT_FOLLOW, BRAKING_1, BRAKING_2, BRAKING_3, BRAKING_BAR, DONE (+18 more)

### Community 10 - "Calibration File Imports"
Cohesion: 0.15
Nodes (4): BallType, NECTAR, POLLEN, Buttons

### Community 11 - "BIOBUZZ AUTO Engine"
Cohesion: 0.11
Nodes (6): Start, ALLIANCE_WALL, AUDIENCE, FAR, GARDEN, BiobuzzAutoBase

### Community 12 - "Limelight Tag Clusters"
Cohesion: 0.10
Nodes (6): AprilTag IDs 30-45 per CELL, HIVE rocker with two CELLS; TIP swaps up CELL, 2-3 tags: interpolate s=0 from farthest pair, ClusterView, PoseFix, Vision

### Community 14 - "TIP Tracking and Up Cell"
Cohesion: 0.10
Nodes (6): BALLS_TO_TIP = 8, TIP tracking (cluster ID change, shot count fallback), CellSide, AUDIENCE, FAR, TipTracker

### Community 16 - "DECODE MainTeleop"
Cohesion: 0.15
Nodes (6): LedColor, GREEN, ORANGE, RED, YELLOW, MainTeleop

### Community 18 - "Shooter, Feeder and RPM"
Cohesion: 0.11
Nodes (5): Mode, ACTIVE, IDLE, OFF, Shooter

### Community 19 - "DECODE NewTestTeleop"
Cohesion: 0.15
Nodes (6): LedColor, GREEN, ORANGE, RED, YELLOW, NewTestTeleop

### Community 21 - "Shooter, Feeder and RPM (2)"
Cohesion: 0.10
Nodes (9): Hardware config names, Rules that constrain the code, Feeder, Mode, COLLECT, EJECT, FEED, HOLD (+1 more)

### Community 22 - "BIOBUZZ TeleOp"
Cohesion: 0.14
Nodes (10): PoseStorage.clear() must null turretHomeTicks, Driver re-zero button (G2 START + left stick press, 1 s), INIT selection menu (alliance, start, route, delay, up CELL), Teleop re-seed pose button, Turret encoder never reset (RUN_WITHOUT_ENCODER), PoseStorage.isFresh(600) gate for saved turret home, Re-zero test procedure (restart RC app, re-zero, MANUAL to +-225), Robot.savePose() every loop and in stop() (+2 more)

### Community 23 - "Pedro Tuners (Drive/Heading)"
Cohesion: 0.13
Nodes (5): CentripetalTuner, ForwardVelocityTuner, ForwardZeroPowerAccelerationTuner, LateralZeroPowerAccelerationTuner, TranslationalTuner

### Community 26 - "Shot Solver and AUTO Steps"
Cohesion: 0.15
Nodes (4): DriveStep, IntakeDwellStep, ShootStep, WaitStep

### Community 27 - "DECODE 2-Player Limelight TeleOp"
Cohesion: 0.21
Nodes (5): SnapMode, NONE, PRECISE, QUICK, Teleop2PlayerLimelight

### Community 28 - "Robot Hub"
Cohesion: 0.17
Nodes (9): BIOBUZZ package layout (teamcode/biobuzz), Lost target: hold angle or odometry aim, Calibration test OpModes to write, Alliance, BLUE, RED, TurretPidfTuner, Robot (+1 more)

### Community 29 - "BIOBUZZ Game Rules"
Cohesion: 0.13
Nodes (17): Field AprilTags (36h11 clusters under CELLS), CELL (up-facing / down-facing), FLOWERS, G403/G404 No Powered Motion in Transition or After Match, G407 Max 4 Scoring Elements Controlled, G410 NECTAR into FLOWER Only Last 60 s, G417 Don't Meddle with the HIVE (shoot own up CELL only), GARDEN (+9 more)

### Community 30 - "Pedro Path Test Shapes"
Cohesion: 0.12
Nodes (3): Circle, DriveTuner, Triangle

### Community 32 - "DECODE Testing OpMode"
Cohesion: 0.21
Nodes (6): GainSel, KD, KF, KI, KP, Testing

### Community 34 - "Turret Briefs and Cable Limits"
Cohesion: 0.18
Nodes (13): TURRET_LIMELIGHT_BRIEF.md (older hooded design), CAD findings: Onshape 'underhand maybe' Assembly 1 (mid-build), CAMERA_HEIGHT_M = 0.325 estimate, Limelight camera pose on LL Mount (0.094 m fwd, pitch +20), Sections carried over from TURRET_LIMELIGHT_BRIEF, Limelight distance (3D tag pose, ty fallback, EMA, odometry blend), Shooter motor goBILDA 5203 and unplaced 97.8 mm wheel, Shot leaves in camera direction (SHOT_YAW_OFFSET_DEG = 0) (+5 more)

### Community 35 - "AUTO Plan and Field Coordinates"
Cohesion: 0.14
Nodes (12): AUTO scoring (LEAVE, PARK, TIP), Baseline 30 s AUTO plan, CELL y-position conflict (18.8 vs 30.8 in), Teleop chassis aim (rotation only, driver keeps translation), DECODE shooter PIDF + idle ramp + ready band, Absolute Pedro field coordinates, Key red field positions table, Must change for BIOBUZZ list (+4 more)

### Community 36 - "Pedro Forward/Lateral Tuners"
Cohesion: 0.19
Nodes (3): ForwardTuner, LateralTuner, TurnTuner

### Community 37 - "Temporary Fixed-Turret Mode"
Cohesion: 0.20
Nodes (10): Flywheel RPM cap 3500 (hard max 6000), POLLEN/NECTAR tables, biobuzz_pidf.txt PIDF override file, Aimer interface with ChassisAimer/TurretAimer, AUTO paths end facing the target, Fixed-mode camera pose relative to robot center on floor, TURRET_AXIS_OFFSET (default 0,0), Unknown values: placeholders table, Distance -> RPM tables for POLLEN and NECTAR, clamped to RPM_CAP (+2 more)

### Community 38 - "Turret Aimer and Fixed Flag"
Cohesion: 0.20
Nodes (3): Turret aiming via shared ShotSolver (odometry FF + Limelight tx), AIM_OFFSET_DEG tunable offset, TurretAimer

### Community 39 - "Shot Solver and AUTO Steps (2)"
Cohesion: 0.18
Nodes (11): canShoot gate conditions, Turret.chooseSetpoint(desiredYaw) algorithm, Desired robot heading = robotHeading + desiredYaw, Is 3500 RPM enough? physics estimate, Distance->RPM tables (separate POLLEN/NECTAR), Shoot while moving (velocity lead, v2), Shoot from anywhere shot solver, Aimed criterion: |error| < atan(6 in / distance), low speed (+3 more)

### Community 42 - "Shooter Tuning"
Cohesion: 0.25
Nodes (3): Calibration test OpModes list, ShooterTuning, FieldDraw

### Community 43 - "Auto Hold Still"
Cohesion: 0.33
Nodes (3): G304 starting rules (still after INIT), resetPosAndIMU in INIT + LOCALIZER READY, AutoHoldStill

### Community 45 - "Project Guide (CLAUDE.md)"
Cohesion: 0.24
Nodes (8): AprilTag clusters under HIVE cells (red 30-37, blue 38-45), BIOBUZZ 2026-27 project guide (CLAUDE.md), BIOBUZZ_RULES.md rules summary, DECODE legacy code (reuse patterns, OLD files dead), Pedro field frame, 180-degree symmetry (rotate180), Game rules the code must enforce (G304.H, G403, G404, G407, G402, G417, G410), TIP threshold BALLS_TO_TIP = 8, Underhand robot design summary

### Community 46 - "Localization and Vision Gating (2)"
Cohesion: 0.20
Nodes (6): Limelight<->Pedro frame helper (position and heading), Latency-compensated median offset window, Localization (odometry + Limelight), MegaTag2 yaw input = heading + turret angle, Pinpoint pod offsets disagree; measure, Vision correction gates (tags>=2, dist, staleness, speed, TIP)

### Community 52 - "Limelight Tag Clusters (2)"
Cohesion: 0.40
Nodes (6): Aim target: alliance up-facing CELL cluster center, Cluster center from 4 tags (average), Cluster center from 2-3 tags (s-interpolation), 1 or 0 tags: fall back to odometry aim, Tag IDs in strip order per CELL, Tag strip positions -6.5/-2.75/+2.75/+6.5 in (tagId -> s)

### Community 55 - "Turret Tuner Modes"
Cohesion: 0.40
Nodes (5): Mode, MANUAL, OFF, STEP, TRACK

## Knowledge Gaps
- **204 isolated node(s):** `OFF`, `GREEN`, `ORANGE`, `RED`, `YELLOW` (+199 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 318 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **47 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `BiobuzzAutoBase` connect `BIOBUZZ AUTO Engine` to `AUTO Plan and Field Coordinates`, `Temporary Fixed-Turret Mode`, `Calibration File Imports`, `Preload Routes and Red/Blue Rotation`, `Project Guide (CLAUDE.md)`, `AutoGardenFlower`, `AUTO Poses`, `Auto Preload Flower`, `BIOBUZZ TeleOp`, `AUTO Route Builders`, `Shot Solver and AUTO Steps`, `Robot Hub`?**
  _High betweenness centrality (0.102) - this node is a cross-community bridge._
- **Are the 7 inferred relationships involving `BiobuzzAutoBase` (e.g. with `Code style: extract shared classes, one AUTO per route` and `One AUTO per route, red-built and rotate180() to blue`) actually correct?**
  _`BiobuzzAutoBase` has 7 INFERRED edges - model-reasoned connections that need verification._
- **What connects `OFF`, `GREEN`, `ORANGE` to the rest of the system?**
  _204 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `SDK and Library Imports` be split into smaller, more focused modules?**
  _Cohesion score 0.06726149622512011 - nodes in this community are weakly interconnected._
- **Why does `BlueFar` connect `DECODE BlueFar Auto` to `SDK and Library Imports`, `Calibration File Imports`, `AUTO Poses`?**
  _High betweenness centrality (0.101) - this node is a cross-community bridge._
- **Are the 6 inferred relationships involving `Turret` (e.g. with `Turret rotation limits (cable wrap protection)` and `Turret encoder never reset (RUN_WITHOUT_ENCODER)`) actually correct?**
  _`Turret` has 6 INFERRED edges - model-reasoned connections that need verification._
- **Should `Turret Control and Tuner` be split into smaller, more focused modules?**
  _Cohesion score 0.052393857271906055 - nodes in this community are weakly interconnected._