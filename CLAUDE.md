# FTC robot code: BIOBUZZ 2026-27 season

FtcRobotController project (SDK 12.0.0, Pedro Pathing 2.1.2, Panels 1.0.18). Last season's
DECODE code was deleted from `TeamCode/` (it is in git history up to commit 82fb8f7);
mentions of DECODE files in the briefs and comments refer to that history. The match
TeleOp is `biobuzz/teleop/MainTeleOp.java`, shown on the Driver Station as
"Yessing teleop".

## BIOBUZZ code location

New code lives in `TeamCode/.../teamcode/biobuzz/`: shared classes at the top level
(`RobotConstants`, `Robot`, `Localizer`, `Vision`, `ShotSolver`,
`Aimer`/`ChassisAimer`/`TurretAimer`, `Shooter`, `Feeder`, `Turret`, `TipTracker`,
`HeadingHold`, `PidfStore`, `Field`, `PoseStorage`), `auto/` (`YessingAuto`, the only
AUTO; `BiobuzzAutoBase` and `AutoPoses` are the old engine, now unused), `teleop/` (`MainTeleOp`, its turret aiming `TurretTracker`, `ShooterPidfTuner`).

**The only TeleOps are "Yessing teleop" (`MainTeleOp`), "BIOBUZZ Shooter PIDF Tuner"
(`ShooterPidfTuner`) and "Yessing pose finder" (`teleop/PoseFinder`, brought back 2026-11-30
at the team's request: drive by hand from the AUTO's start pose and read poses off the
screen).** Every other TeleOp was deleted on 2026-11-26 at the team's request:
the `calibration/` OpModes (Shooter Tuning, Localization Test, Vision Check, Turret
Calibration, Turret PIDF Tuner, Motor Test, PIDF Tuner) and Pedro's `pedroPathing/Tuning.java`
are in git history at commit 82fb8f7; `ServoCalibration` was never
committed. Comments and briefs that name them refer to that history. Don't add them back
unless asked.

**The only AUTO is "Yessing auto" (`auto/YessingAuto`).** The five others (Garden + Flower,
Hold Still, Preload + Flower, Preload + Garden, Preload + Park) were deleted on 2026-12-01
at the team's request; they are in git history at commit 30a3d34. Don't add them back
unless asked.

Off-robot check of the turret lock (limits, flip, tag fallbacks, latency) against a
simulated motor and camera: `bash TeamCode/src/test/run-turret-sim.sh`. Run it after
changing `Turret`, `Vision.centerOf` or `ShotSolver.aimDirectionDeg`.

The match TeleOp's aiming is `teleop/TurretTracker.java`: pure Java, no SDK imports, so it
runs against a simulated HIVE, turret and Limelight:
`bash TeamCode/src/test/run-tracker-sim.sh` (about 110 runs, a second or two; `--trace=S2-45-70+,+1,+1`
prints one run over time, `--geom` the HIVE coordinates). A full run starts with
`TrackerFaultProbe` (12 checks from a teammate's review: bad encoder values, a stuck turret,
manual mode, the travel limits). **Run it after any change to
`TurretTracker`, and keep it free of SDK imports.** The simulator was written independently
of the tracker from the manual's figures; don't "fix" a failing run by editing the simulator's
geometry.

**"Yessing teleop" aims by odometry alone** (team decision 2026-11-28: the Limelight was not
reliable). `MainTeleOp.USE_LIMELIGHT = false` sets `TurretTracker.ODOMETRY_ONLY`: the Pinpoint
pose is the robot's field pose, the openings are fixed field points (`HIVE_X_RED_IN`,
`OPENING_FROM_PIVOT_IN`); simulator runs S17, S18, S19.
- One field frame, the AUTO's: 141.5 in wall to wall (`YessingAuto.FIELD_SIZE_IN`, copied
  into `TurretTracker.FIELD_SIZE_IN`), so the HIVES sit about 70.75, not 72. `Field.java`'s
  144 is not used by the TeleOp.
- **The Limelight does ONE thing: the AUTO's HIVE check** (team, 2026-12-01: "ONLY for tip
  detection, no aim assist, no relocalizes ... and ONLY for auto"). In the TeleOp it does
  nothing (team, 2026-11-30: "just don't let limelight do anything", after the robot ran fine
  with it unplugged). `MainTeleOp.RELOCALIZE_SEC` = 0 and
  `LIMELIGHT_AIM_ASSIST` = false, so the TeleOp never looks it up or starts it, and G1 R1
  does nothing; the AUTO never used it for aiming. The two bullets marked (OFF) below describe
  code that is still there behind those switches. Don't turn them on unless asked.
- (OFF) The Limelight re-locates (`MainTeleOp.RELOCALIZE_SEC`, `TurretTracker.poseCorrection`):
  every few seconds, robot standing still and our up CELL in view, the pose's x/y moves part
  of the way to where the camera's own map puts the robot. Never heading. It uses the tags'
  camera-space positions, not MegaTag2, so the Limelight needs no field map. A missing or
  silent Limelight changes nothing.
- The TeleOp starts odometry from `YessingAuto`'s last pose and turret zero (`PoseStorage`,
  INIT within 60 s of the AUTO), else from the AUTO's start pose with the turret zeroed at INIT.
- Re-locating by hand, gamepad 1: R1 = the Limelight's word now, in full
  (`poseCorrectionNow`); a D-pad direction tapped = the robot is square against that
  WALL, in the drive sticks' frame (up = the wall the stick pushed up drives toward: the
  one opposite our alliance wall unless G1 R2 turned the sticks). One wall per press, a
  diagonal counts as nothing, and the Limelight's own corrections wait `WALL_TRUST_SEC`
  after it. The coordinate across that wall is set, to the wall plus half the
  robot (`ROBOT_LENGTH_IN` / `ROBOT_WIDTH_IN`, 18 in). FORCED since 2026-12-01 (team: the
  button "made no difference"; it is the corner button one wall at a time, because a corner
  is hard to reach this season): no limit on how far it moves the pose, never refused. The
  old 12 in limit (`WALL_MAX_JUMP_IN`) is gone; don't add a limit back unless asked.
  An accepted wall press also sets the HEADING to the nearest quarter turn (team, 2026-12-01).
  The Limelight still never sets heading.
  Other G1 moves that day: Create / Options = turn sensitivity, Square / Circle = aim trim.
- No aim corrections (team, 2026-11-29: "it's actually better with no trims"):
  `AIM_TRIM_RIGHT_DEG` = 0 and `AIM_DEEPER_IN` = 0; only the driver's G1 Square / Circle
  trims, and it resets at STOP. Every trim tried on 2026-11-28 (9.4 in deeper, 6.5° left,
  mirrored, past-the-HIVE, 10° right on the far side) was covering for wrong odometry pod
  offsets; once those, the turret pivot and the start pose were measured, the misses went.
  Don't add a default correction back unless asked.
- There is no shooting-on-the-move compensation: it was added and taken out again on
  2026-11-28 at the team's request (it was not trusted). Don't add a lead back unless asked.
- (OFF) The Limelight helps the aim (`MainTeleOp.LIMELIGHT_AIM_ASSIST`, `TurretTracker.CAMERA_AIM`):
  while the camera has our up CELL's opening placed, the turret points at the camera's spot
  for it; without tags it is plain odometry. Distance / RPM always come from odometry.
- AUTO RPM is the distance table `MainTeleOp.RPM_POINTS` and nothing else. The extra RPM
  with the turret turned backward was removed on 2026-11-29 at the team's request (it made
  shots worse). Don't add it back unless asked.
- G1 right trigger sets the pose's HEADING to "facing away from our alliance wall" (red 0,
  blue 180 deg) and puts the sticks back to that frame (team, 2026-12-03). x / y are never
  re-zeroed. (Until then it only turned the sticks' frame, `driveForward`.)
- `YessingAuto`'s HIVE check (added and removed 2026-11-30, brought back 2026-12-01, each at
  the team's request; moved on 2026-12-05: at the first FLOWER it "checks too early and it's
  not reliable"): while it aims for volley 2 at the shooting pose (`AIM_2`), turret on the
  HIVE, `TurretTracker.upCell` reads which CELL is up from the tag heights. From that spot
  a tipped HIVE shows all 8 tags and an UNTIPPED one shows NONE (the rocker's underside faces
  the audience wall; worked out with the simulator's HIVE after a held-up HIVE was not
  noticed). So "not tipped" = fresh pictures with none of our HIVE's tags for `HIVE_LOOK_SEC`,
  believed only if the camera saw the HIVE from the volley 1 spot in the same run (the mirror
  view); the other CELL seen up = tipped, at once. Looks are camera pictures (not loops),
  taken with the robot stopped and the turret settled; the verdict is made once.
  `HIVE_NO_TAGS_IS_NOT_TIPPED` = false switches the no-tags reading off (these three from a
  ChatGPT review the team brought on 2026-12-05; its orientation-based method was NOT added:
  it needs calibrating on the robot first). Not tipped = the first volley did not tip it:
  straight to the spot volley 1 was fired from, volley 2 into the first CELL from there, park
  (`TO_RETRY`, `AIM_RETRY`, `SHOOT_RETRY`; no second FLOWER). Don't move the check back to
  the FLOWER unless asked.
  No Limelight or no clear view = the normal route. The Limelight never aims and never
  re-locates in the AUTO, and it is stopped at the AUTO's STOP. Don't widen its use unless asked.
- `YessingAuto` was rebuilt from scratch on 2026-11-30 at the team's request (same route).
  Its shooting is the TeleOp's: RPM from `teleopRpm` (the TeleOp's own AUTO RPM lines, nothing
  added, no fixed RPMs), aim by `TurretTracker` in odometry mode with the TeleOp's settings
  (`configureTracker`), the TeleOp's flywheel loop and bulk caching. No switches, no boost:
  the team wants the AUTO to shoot exactly as the TeleOp does. Don't add either back unless
  asked. After each volley the driver screen keeps the asked RPM and what the wheel did.
  (A -25 RPM trim on volleys 2 and 3 was added and removed on 2026-12-01: the overs it was
  for came from a nearly dead battery. Check the battery before changing RPM for misses.)
  The feeder is off while it aims for volleys 2 and 3, as the TeleOp's is before Cross (team,
  2026-12-01: "make the auto and teleop shooting identical"); it still runs on the drives.
  Volley 1 is NOT fired against the wall: from START the robot drives
  `FIRST_VOLLEY_FORWARD_IN` (4 in; 6 until 2026-12-05, then 8, then 4) forward, slowly (`FIRST_VOLLEY_DRIVE_POWER`), the wheel
  spinning up on the way, and shoots from there (team, 2026-12-01: touching the wall the
  shot is not accurate, 6 in forward it is; 2026-12-03: no waiting at the wall, and slower). The HIVE-check retry
  shoots from `RETRY_FORWARD_IN` (6 in) forward of START: it stayed at 6 when volley 1 went
  to 8 and then 4 (team, 2026-12-05).
  All volleys take their RPM from the TeleOp's table. (Volley 1 was a fixed 2315 for part of
  2026-12-01; the team went back to the table the same day.)
  Every volley waits for the wheel to be steady: every reading within `RPM_TOLERANCE` and
  the quarter-second average within `RPM_AVG_TOLERANCE`, for `RPM_STABLE_SEC` (0.3 s) without
  a break (team, 2026-12-01); else it fires at `ARRIVED_READY_TIMEOUT_SEC` /
  `READY_TIMEOUT_SEC` and the Volley line says so. Volley 1's extra second of spin-up is gone
  (team, same day). While it waits for volley 1 the AUTO moves what the flywheel loop is
  ASKED for until the wheel's average reading sits on the AUTO RPM for that distance
  (`FIRST_VOLLEY_NUDGE`): the loop parks the wheel above its target (the team saw ~2400 for
  2315; the hub reads in 43 RPM steps). Volleys 2 and 3 are consistent as they are (team):
  don't change them unless asked.
  As the stoppers open for a volley the AUTO's feeder runs backward for
  `STOPPER_BACK_PULSE_SEC` (0.1 s; a trial the team asked for on 2026-12-01, AUTO only).
  (Taken out and put back on 2026-12-05, each at the team's request.)
  All three volleys are plain hold fire for `SHOOT_SEC` (team, 2026-12-01, after trying tap
  fire on the third, then on the first, and a feeder that waited for the wheel between
  balls). Don't add tap fire or the waiting back unless asked.
- The AUTO's flywheel loop, and only the AUTO's, has a power ceiling near the target:
  `YessingAuto.SHOOTER_SOFT_EXTRA` (0.10 since 2026-12-03, was 0.08) / `SHOOTER_SOFT_RPM` (team, 2026-12-01, for the
  third ball of a volley going over). NOT on volley 1 (team, 2026-12-05, after
  trying a stronger one there that day): volley 1 runs the TeleOp's loop exactly. It is on
  volleys 2 and 3 and on the HIVE-check retry volley. (History: taken off volley 1 and its
  retry on 2026-12-01, put back on 2026-12-03.) Don't put it back on volley 1 unless asked. It is the one difference between the AUTO's loop and
  the TeleOp's. The TeleOp and the tuner must NOT have it ("teleop it was perfect"): don't
  add it there unless asked. One exception (team, 2026-12-05, who call it the "recovery
  limit"): the TeleOp has it while the robot is on tile 1 or 5 (`MainTeleOp.SOFT_LIMIT_TILES`:
  audience-wall tiles counted from the red wall, and the same tiles along the far wall;
  turned 180 deg for blue), nowhere else. Its numbers came from a model, not the robot. The tuned gains
  were never changed.
- RGB lights in the TeleOp (team, 2026-12-03): goBILDA PWM RGB indicator lights on servo
  ports `ledLeft` / `ledRight` (last season's names and pulse widths, from git history at
  82fb8f7). RED = moving, YELLOW = still but not ready, GREEN = still and ready to shoot
  (turret on the opening and the wheel within `LED_RPM_TOLERANCE`). A missing light is
  skipped. In the AUTO they sweep through the colors and back (`YessingAuto.RGB_SWEEP_SEC`),
  like a gaming keyboard, at the team's request.
- Nothing detects a TIP in the TeleOp. The CELL aimed at is the one facing the robot (audience CELL from
  y < 72, far CELL from y > 72, `CELL_BY_SIDE_BAND_IN`). No button flips it (G2 Triangle did until 2026-11-29).
- Firing, gamepad 2: Cross held = stoppers open, then feeder + intake run; Circle held = tap
  fire (feeder pulses, `YessingAuto.TAP_ON_SEC` / `TAP_OFF_SEC`) until released; R1 held =
  feeder out, stoppers open first (half of `STOPPER_OPEN_SEC`).
- `TURRET_AXIS_OFFSET_FWD_IN` = -1.75: measured by the team on 2026-11-29 (pivot 1.75 in
  behind the centre of rotation = the tracked point; 4 in behind the middle of the frame, so
  the frame's middle is 2.25 in ahead of the tracked point, `FRAME_MIDDLE_AHEAD_IN`). Values inferred from misses the day before (+5.0, +5.5) were wrong.
  Never infer a measurement like this from reports of misses: ask for it.
- **`docs/biobuzz/MEASUREMENTS.md`** lists every measurement the code needs (where to measure
  from, which constant it feeds, what the team has given so far). Use it when the team asks
  what to measure, and update its "Measured" column when they report a value.
- The camera code is still there behind `USE_LIMELIGHT = true`; don't delete it unless asked.

Tuned PIDF gains saved by the (now deleted) PIDF Tuner live in `/sdcard/FIRST/biobuzz_pidf.txt` on the Control
Hub and OVERRIDE `RobotConstants` while that file exists.

## Read on demand (don't load unless the task needs it)

- **`docs/biobuzz/UNDERHAND_BRIEF.md`: the CURRENT design.** It covers the underhand
  turret, camera pose, ±225° + 360° flip, controls, 4/2-tag aiming, PIDF tuner and
  distance→RPM. It overrides the hardware and turret parts of the older brief.
- `docs/biobuzz/TURRET_LIMELIGHT_BRIEF.md`: older hooded design (geometry superseded);
  still the reference for field coordinates, localization, the shot solver, TIP
  tracking, the AUTO plan and rules. Original description: turret and Limelight
  geometry from CAD,
  the shot solver, the full **AUTO plan**, field coordinates, what to reuse or change
  from DECODE.
- `docs/biobuzz/BIOBUZZ_RULES.md`: full game rules summary (manual TU07).

## Turret: rotating design now specified

The team's underhand design has a **rotating turret** (`UNDERHAND_BRIEF.md`):
- goBILDA 312 RPM motor + goBILDA turret.
- ±225° travel with a 360° flip.
- G2 left-stick press toggles auto/manual; left stick x for manual.
- Limelight PIDF aim at the cluster center (4 tags, else 2).

`TurretAimer` implements that brief (written, not yet run on the robot). Keep
`TURRET_FIXED = true` until the turret ticks/deg is calibrated, then switch it to false,
re-enter the Limelight camera pose relative to the turret axis (`Vision.java` header)
and tune the gains with Turret PIDF Tuner.

### Previous temporary mode (still the default until calibrated)

`RobotConstants.TURRET_FIXED = true`. Treat the shooter + Limelight as bolted to the
chassis facing forward, and **aim by turning the whole robot** (DECODE-style chassis
aim, driver keeps translation).
- Turret motor optional and never powered.
- Turret limits and calibration are inactive.
- MegaTag2 yaw = robot heading (converted to the Limelight field frame).
- Limelight camera pose is set relative to the robot center on the floor (offset
  already included), so don't subtract `TURRET_AXIS_OFFSET` from MegaTag2 again.
- AUTO paths end facing the target.

Aiming sits behind the `Aimer` interface (`ChassisAimer` while fixed, `TurretAimer` when
rotating), picked by the flag. Don't delete either.
Details: brief, section "TEMPORARY: treat the turret as FIXED".

## Must-know facts

- **New robot: the underhand design** (Onshape "underhand maybe").
  - A turret on a ring bearing, one shooter wheel (Ø97.8 mm) on a goBILDA 5203; the
    wheel isn't placed in CAD yet.
  - The Limelight 3A sits on the **LL Mount (Part 1 <4>) at the back of the turret**,
    on the centerline, facing CAD +Y.
  - Camera numbers: **pitched +20°**, ≈ 0.094 m from the yaw axis, lens ≈ **0.325 m**
    above the floor (estimate). Robot + turret ≈ 16 in tall.
  - **The shot leaves in the camera's direction** (confirmed), so tx = 0 on the cluster
    center = aimed.
- **Flywheel.** Hard max 6000 RPM; clamp to `RPM_CAP = 3500` by default. Use separate
  RPM tables for POLLEN (2.8 in ball) and NECTAR (3.6 in). All RPM numbers are tunable
  constants; the team will edit them.
- **Turret rotation limits (wiring safety, non-negotiable).** No slip ring: the
  Limelight USB and the flywheel motor's cables cross the turret joint.
  - Track the turret angle **unwrapped** from a home mark, and never wrap it to ±180.
  - Limits are **±225°** from the start position (team spec). Past a limit while
    tracking, **flip 360°** to the equivalent angle (no shooting during the flip).
    Manual mode never flips. This replaces the old ±150° / < 360° rule.
  - All aiming goes through `Turret.chooseSetpoint()`. Out-of-range targets clamp and
    block shooting.
  - `Turret.update()` zeroes power past the limits in every mode, slows near them, and
    cuts power on a stall or encoder fault.
  - Teleop must not re-zero after AUTO (use `PoseStorage`). The only exception is the
    driver recovery button (G2 START + left stick press, held 1 s →
    `Turret.rezeroHere()`), which isn't wired yet. Also, `PoseStorage.clear()` must null
    `turretHomeTicks`. Brief: "Keeping the turret zero across AUTO → TeleOp".
  - Details: brief, section "Turret rotation limits".
- **Aiming.** DECODE aimed by rotating the chassis. BIOBUZZ aims with the turret, via
  one shared `ShotSolver`: odometry feed-forward plus Limelight tx correction. It
  must shoot from anywhere.
- **AprilTags** (36h11, 3.25 in, clusters of 4) sit on the **underside of HIVE cells,
  facing down**, and move when the HIVE tips:
  - red 30–33 (far cell), 34–37 (audience cell)
  - blue 38–41 (audience cell), 42–45 (far cell)

  Shoot only at our alliance's **up-facing** cell. **Both** of a HIVE's clusters face down
  (the rocker is rigid) and both are often in view at once, so "the visible cluster" does not
  tell you which cell is up: the up cell's tags are about 49.9 in above the tiles, the down
  cell's about 35 in. Within about 45 in of the opening the up cell's tags are above the
  camera's view and only the down cell's show. The opening (the aim point) is 4.3 in out from
  the up cell's tag cluster center, away from field center (manual TU10 Fig. 9-10, 9-15). At
  the start red's up cell is the audience cell and blue's is the far cell.
- **Localization.**
  - **Odometry (Pinpoint via Pedro's follower) is the main pose and heading source**,
    with one owner for the pose.
  - The Limelight MegaTag2 corrects **x/y only, every few seconds**, using gated,
    latency-compensated, median-filtered, partial corrections. It never corrects
    heading.
  - Reject vision while moving or turning fast, during HIVE tips, with < 2 tags, or
    from far away. Apply corrections in AUTO only between paths.
  - The camera is on the turret: MegaTag2 yaw input = robot heading + turret angle.
  - Pedro and the Limelight field frame may differ in heading zero. One helper
    converts position **and** heading, both directions.
  - The AprilTag pipeline keeps all 16 IDs (MegaTag2 uses them all). Filter to our
    alliance's IDs in code, for aiming and TIP detection only.
  - Pinpoint pod offsets were measured by the team on 2026-11-29 (`Constants.java`:
    forwardPodY -120.65 mm, strafePodX -101.6 mm). Until then the forward pod was 133 mm out,
    so every tuned position, trim and RPM point from before that date was taken with an
    odometry that drifted whenever the robot turned.
  - Details: brief, section "Localization (odometry + Limelight)".
- **Field frame.** Pedro inches, origin at the red-wall/audience corner, +x toward the
  blue wall, +y toward the far wall. The field is **180° rotationally symmetric**:
  `blue = (144−x, 144−y, h+π)`. Never mirror just one axis.
- **Rules the code must enforce:**
  - Nothing moves after INIT until START (G304.H).
  - No powered motion in the 8 s AUTO→TELEOP transition (G403) or after the match
    ends (G404).
  - Hold at most 4 balls (G407).
  - Stay on our half in AUTO (G402; red x < 72).
  - Launch only into our up cell (G417).
  - No NECTAR into FLOWERS before 1:00 left (G410).
  - The size limit 18×24×29 in must be mechanical, not software (R105).
- **Hardware names:** `frontLeft`, `frontRight`, `backLeft`, `backRight`, `intake`,
  `feeder`, `shooter`, `turret`, `pinpoint`, `limelight`. **No servos on this robot**
  (no stoppers, no servo-driven LEDs): the feeder motor gates balls into the flywheel,
  so it must stay off while intaking.
- **TIP threshold:** **8 POLLEN** tips a HIVE (`BALLS_TO_TIP = 8`). Both robots'
  4 pre-loads = an AUTO TIP.
- **Unknown values:** don't block on them, and don't invent numbers.
  - Use named placeholders in `RobotConstants`: turret ticks/deg (auto-aim disabled
    until set; 312 RPM motor = 537.7 counts per output rev × unknown turret ratio),
    turret limits ±225°, `TURRET_AXIS_OFFSET` (0, 0), camera height 0.325 m, Pinpoint offsets from `Constants.java`, CELL field positions (the
    brief's CELL y values conflict with its 18.8 in spacing; confirm from field CAD).
  - Write calibration OpModes to measure them (brief: "Unknown values").
  - RPM is always motor-encoder RPM, so the flywheel gear ratio isn't needed.

## Code style

- Extract shared classes (`Shooter`, `Turret`, `Vision`, `ShotSolver`, `PoseStorage`)
  instead of copy-pasting 1000-line OpModes like DECODE did.
- One AUTO per route, built for red and converted to blue with `rotate180()`.
