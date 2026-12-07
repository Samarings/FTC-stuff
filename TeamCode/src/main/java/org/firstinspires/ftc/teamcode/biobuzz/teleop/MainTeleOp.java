package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.biobuzz.Alliance;
import org.firstinspires.ftc.teamcode.biobuzz.PoseStorage;
import org.firstinspires.ftc.teamcode.biobuzz.auto.YessingAuto;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import java.util.List;

/**
 * Cheetahs 25920 BIOBUZZ single-file TeleOp.
 * Uses Pedro Constants/Tuning unmodified.
 * THE TURRET AIMS BY ODOMETRY ALONE (USE_LIMELIGHT = false): the Pinpoint pose is the robot's
 * field pose, the HIVE openings are fixed field points, and the turret is turned to face ours.
 * The Limelight helps in two ways while it can see our up CELL, and changes nothing when it
 * cannot: the turret points at where the camera puts the opening (LIMELIGHT_AIM_ASSIST), and
 * every few seconds (RELOCALIZE_SEC), with the robot standing still, the pose's x/y is moved
 * part of the way to where the camera says the robot is. Never the heading.
 * So the pose must be right from the start: straight after "Yessing auto" it carries on from
 * the AUTO's pose and turret zero; otherwise the robot must be placed on the AUTO's start pose
 * (shown at INIT) with the turret facing straight ahead. The CELL aimed at is the one facing
 * the robot's half of the field (no button flips it any more). Nothing sees a TIP.
 * G1 A held: SHOOT/HOLD active chassis pose lock. Released: DRIVE with gentle heading hold.
 * Turret auto-aim and the flywheel are both ON from START. G2 left stick button: tap = auto-aim
 * on / retry after a fault, hold 0.5 s = MANUAL (then left stick x turns the turret).
 * INIT: G1 X = BLUE, B = RED. The turret aiming is in TurretTracker (tested off-robot:
 * TeamCode/src/test/run-tracker-sim.sh). It aims at the up CELL's opening. With USE_LIMELIGHT
 * it works as before: aim points learned from our tags, CELL switched by itself after a TIP.
 * Turret home = encoder count at OpMode INIT; allowed range +/-190 degrees.
 * WARNING: software-only limits cannot protect wiring if startup physical orientation is unsafe.
 * DO NOT run first tests with balls loaded. Confirm the drive gear ratio and sign on your machine.
 */
@Configurable
@TeleOp(name="Yessing teleop", group="BIOBUZZ")
public class MainTeleOp extends OpMode {
    // Hardware configuration names
    public static String TURRET_NAME="turret", LIMELIGHT_NAME="limelight";
    // false = aim by odometry (the Limelight only helps, see below). true = the old camera aiming. Read at INIT.
    public static boolean USE_LIMELIGHT=false;
    // Aiming by odometry: let the Limelight correct the pose (x/y only) at most this often,
    // seconds. 0 = never, and then the Limelight is not even looked up. A Limelight that is
    // missing or sends nothing changes nothing: the robot carries on by odometry.
    // LIMELIGHT OFF, team 2026-11-30 ("just don't let limelight do anything"; the robot ran fine
    // with it unplugged): 0 here and false for LIMELIGHT_AIM_ASSIST below, so the Limelight is
    // not even looked up or started, and G1 R1 does nothing. Don't turn them on unless asked.
    public static double RELOCALIZE_SEC=0; // (was 1.5, and 3 before that)
    // Aiming by odometry, with the Limelight helping: while it has our up CELL's opening in its
    // picture, the turret points at where the CAMERA puts the opening, not where odometry does
    // (they differ when the pose has wandered, which is what put balls into the side of the
    // HIVE from the far half of the field). When the tags go out of the picture it goes back to
    // plain odometry over about 3 s. No Limelight, or it sees nothing: plain odometry.
    public static boolean LIMELIGHT_AIM_ASSIST=false; // (was true until 2026-11-30, see RELOCALIZE_SEC)
    // INIT this soon after "Yessing auto" stopped = carry on from its pose and turret zero.
    public static double AUTO_POSE_MAX_AGE_SEC=60.0;
    public static String SHOOTER_NAME="shooter", FEEDER_NAME="feeder", INTAKE_NAME="intake";
    public static String SHOVEL_RIGHT_NAME="shovelRight", SHOVEL_LEFT_NAME="shovelLeft";
    public static String STOP_RIGHT_NAME="rightStop", STOP_LEFT_NAME="leftStop";
    // Calibrated raw servo commands. All servos use FORWARD direction.
    // These values were measured with the goBILDA servos in positional mode.
    public static double SHOVEL_RIGHT_ZERO = 0.0;
    public static double SHOVEL_RIGHT_DEPLOY = 0.66;
    public static double SHOVEL_LEFT_ZERO = 1.0;
    public static double SHOVEL_LEFT_DEPLOY = 0.34;
    public static double LEFT_STOP_CLOSED = 0.34;
    public static double LEFT_STOP_OPEN = 0.0;
    public static double RIGHT_STOP_CLOSED = 0.675;
    public static double RIGHT_STOP_OPEN = 1.0;
    // Shooting (G2 A, and the AUTO's volleys): the stoppers open first, and the feeder and intake
    // only start pushing this long after, once the stoppers have swung clear. 0 = together.
    // (0.2 was not enough: the balls reached the stoppers before they were out of the way, 2026-11-28)
    public static double STOPPER_OPEN_SEC = 0.4;
    // TAP FIRE, G2 Circle, while it is held: stoppers open, then the feeder gives short pushes
    // (on / off for YessingAuto.TAP_ON_SEC / TAP_OFF_SEC, the taps the AUTO's last volley
    // used until 2026-12-01, so the flywheel can catch up between balls) with the intake running, until the
    // button is let go; then the stoppers close. G2 Cross (plain firing) wins if both are held.
    // ---- Re-locating by hand (gamepad 1), for when the aim has wandered:
    // R1 = take the Limelight's word now, all of it (our up CELL must be in its picture).
    // D-PAD, one tap = the robot is pushed square against a WALL. Only the coordinate across
    // that wall is set (x at the red / blue walls, y at the audience / far walls), to the wall
    // plus half the robot; the other coordinate and the heading are left alone. So one wall
    // fixes x, another fixes y, and nobody has to get into a corner.
    // Which wall: the same frame as the drive sticks. UP = the wall the robot drives toward
    // with the stick pushed up, DOWN / LEFT / RIGHT likewise. From our alliance wall that is
    // UP = the wall opposite us, DOWN = our own; after G1 R2 it turns with the sticks (to the
    // nearest quarter turn), so it also works for a driver standing at another wall.
    // (Until 2026-11-29 it was fixed to the alliance wall, whatever the sticks were doing.)
    // One wall per press: all four directions must be let go before the next press counts,
    // and a diagonal counts as nothing. (A thumb rolling from one direction onto the next
    // used to set a second, wrong wall.)
    // "Half the robot" is the tracked point's distance from the face that is on the wall: the
    // front, the back or a side (the heading, to the nearest quarter turn, says which).
    // FORCED (team, 2026-12-01): a press always takes, however far it moves the pose, as the
    // corner button did, one wall at a time (a corner is hard to get into this season). Until
    // then it was refused beyond 12 in (WALL_MAX_JUMP_IN), and in practice it never took.
    // So the direction pressed IS the wall: a wrong one throws the pose, a second press fixes it.
    // The HEADING is set too, to the nearest quarter turn (team, 2026-12-01: square on a wall
    // it can be nothing else, and it cannot drift far in a match). So only press when square.
    public static double ROBOT_LENGTH_IN = 18.0, ROBOT_WIDTH_IN = 18.0;
    // The middle of the frame is this far AHEAD of the centre of rotation (the tracked point).
    // 2.25 = 4 - 1.75, the team's two turret measurements (2026-11-29): the pivot is 4 in
    // behind the middle of the frame and 1.75 in behind the centre of rotation. So the tracked
    // point is 11.25 in from the robot's front face and 6.75 in from its back face.
    public static double FRAME_MIDDLE_AHEAD_IN = 2.25;
    // After a wall re-locate the Limelight's own corrections wait this long. A wall is exact;
    // the camera is not, and with the robot standing still at the wall it would pull the pose
    // half-way back to its own opinion every RELOCALIZE_SEC. G1 R1 still takes the camera at once.
    public static double WALL_TRUST_SEC = 20.0;
    // Assumed physical travel of full shovel movement for 5-degree raise steps.
    public static double SHOVEL_DEPLOY_DEG = 170.0;
    public static double SHOVEL_RAISE_STEP_DEG = 5.0;
    // Deployed (TeleOp G1 LT and the AUTO) = this many degrees short of fully down, so the shovel
    // rides just above the mats: fully down it drags on them (stuck on the carpet, 2026-11-21),
    // and the goBILDA speed servos now on it have under half the torque servos' push. Raise it if
    // it still drags; 0 = fully down. (Same travel per command as the torque servos: 300 deg.)
    public static double SHOVEL_CLEARANCE_DEG = 7.0; // team, 2026-12-06: never on the ground, TeleOp and AUTO (5, then 2 more; 3 got stuck; 1 scraped)
    public static boolean INTAKE_REVERSED=true, FEEDER_REVERSED=false, SHOOTER_REVERSED=false; // feeder flipped 2026-11-28 (team changed its direction on the robot)
    // Turret pivot from the robot's centre (the point the Pinpoint tracks), inches forward and
    // left; negative = back / right. Everything is aimed and ranged from the pivot.
    // FWD -1.75: MEASURED by the team, 2026-11-29: the pivot is 1.75 in behind the robot's
    // centre of ROTATION (the point the Pinpoint tracks: where the diagonals between the four
    // wheels cross). Their first figure, 4 in, was from the middle of the frame. LEFT was not
    // given: 0. (Two values worked out from misses the day before, +5.0 and +5.5, were wrong.)
    // docs/biobuzz/MEASUREMENTS.md has the list.
    public static double TURRET_AXIS_OFFSET_FWD_IN=-1.75;
    public static double TURRET_AXIS_OFFSET_LEFT_IN=0.0;
    public static double SLOW_SCALE=0.4, TURN_SCALE=0.8;
    // DRIVE: gentle heading hold. Gains use heading error in radians.
    public static double DRIVE_HEADING_KP=0.16, DRIVE_HEADING_KD=0.012;
    public static double DRIVE_HEADING_MAX_TURN=0.40;
    // SHOOT/HOLD: active X/Y/heading position lock using Pinpoint position feedback.
    // Translation errors are in inches, velocity in inches/sec; start conservatively.
    public static double HOLD_TRANSLATION_KP=0.065, HOLD_TRANSLATION_KD=0.010;
    public static double HOLD_MAX_TRANSLATION=0.42;
    public static double HOLD_HEADING_KP=2.1, HOLD_HEADING_KD=0.065;
    public static double HOLD_MAX_TURN=0.65;
    public static double HOLD_POSITION_DEADBAND_IN=0.12;
    public static double HOLD_HEADING_DEADBAND_DEG=0.7;
    public static double TURN_SENSITIVITY_STEP=0.1, TURN_SENSITIVITY_MIN=0.2, TURN_SENSITIVITY_MAX=1.0;
    public static double FEEDER_MAX_POWER=1.0, INTAKE_MAX_POWER=1.0;
    public static double EJECT_POWER=0.7;
    public static double SHOOTER_TICKS_PER_REV=28.0; // keep original SHOOTER motor (not REV turret)
    public static double SHOOTER_MAX_RPM=3500.0, SHOOTER_IDLE_RPM=1200.0;
    public static double SHOOTER_RAMP_PER_SEC=3.0, SHOOTER_KICK_SEC=0.15;
    public static double SHOOTER_P=0.025, SHOOTER_I=0.0, SHOOTER_D=0.0001, SHOOTER_F=0.00042214;
    // (This loop has no power ceiling near the target, at the team's request, 2026-12-01: the
    // TeleOp shoots perfectly without one. YessingAuto has one, SHOOTER_SOFT_EXTRA, also at
    // the team's request. Don't put it in here unless asked.)
    // ONE EXCEPTION (team, 2026-12-05: "add recovery limit to shots but only if they're on
    // tile 5", then "tile 1 as well. And the mirroring side too ... it's the same on the
    // other side"): while the robot is on one of these tiles the loop has the AUTO's ceiling,
    // with the AUTO's numbers (YessingAuto.SHOOTER_SOFT_EXTRA / SHOOTER_SOFT_RPM). Tiles as
    // in the 2026-11-29 test log: along the audience wall, counted from the red wall (tile 1
    // is x under 23.6, tile 5 is x 94.3 to 117.9; y under 23.6). The mirror: the same tiles
    // along the FAR wall (the same shot into the other CELL). For blue, all of it turned
    // 180 deg, so counted from the blue wall. Empty = nowhere.
    public static int[] SOFT_LIMIT_TILES={1,5};
    public static double TURRET_P=0.018, TURRET_I=0.0, TURRET_D=0.0008, TURRET_F=0.0;
    // Shooter RPM distance model: RPM(d) = RPM_REFERENCE * sqrt(d / DISTANCE_REFERENCE_IN).
    // One known calibration shot, NOT two near/far calibration points.
    // Floor distance, turret axis to the opening. 59 = the old tuned "72" converted: the old
    // reading ran along the tilted camera's axis to the tags. Re-check it with a real shot.
    // 2026-11-20, Limelight working: 2300 RPM scores from a screen Distance of 50 in
    // (this replaced an earlier 57 in -> 2400). Used when RPM_POINTS is empty or range is lost.
    public static double DISTANCE_REFERENCE_IN = 50.0;
    public static double RPM_REFERENCE = 2275.0; // (all shot RPMs lowered by 25, 2026-11-28: shots were going high)
    public static double MANUAL_RPM_START=2375.0, MANUAL_RPM_STEP=25.0; // (step was 50)
    // ---- AUTO RPM from shots the team measured: distance (the "Distance" on the driver screen,
    // inches), then the RPM that scores from there; pairs, nearest first. Between two points the
    // RPM is read off the straight line joining them, and past either end that line carries on.
    // Add a pair every time you find a good shot at a new distance. Empty = use the formula below.
    // (75 -> 2350 and 83 -> 2450 were taken while the Limelight was not working: dropped.)
    // 50 -> 2300 is the reference shot; 65 -> 2400 is the field-corner shot that scored (the
    // team wrote "5400", read as 2400: the cap is 3500 and the screen was asking for 2418 there).
    // 2026-11-28, aiming by odometry: the team's two shots, given as where the robot stood:
    // (31.6, 9.9) -> 2250 and (10.2, 14.3) -> 2300. Red's audience opening is at (59.25, 54.63),
    // so those are 52.6 in and 63.5 in. (They replace 50 -> 2300 and 65 -> 2400, which were
    // distances read off the camera.)
    // (Until 2026-11-29 AUTO RPM added up to 25 RPM as the turret turned away from the robot's
    // front, RPM_FACING_AWAY_EXTRA. The team had it taken out: it was making the shots worse.
    // AUTO RPM now depends on the distance alone. Don't add it back unless asked.)
    // RETUNED 2026-11-28 from four shots the team gave as where the robot stood -> the RPM that
    // scored. Distance = robot to the opening as this code measures it:
    //   (55.7, 14.3) 39.1 in -> 2200      (41.3, 13.3) 43.4 in -> 2225
    //   (102.2, 17.6) 56.9 in -> 2300     (14.3, 12.0) 60.2 in -> 2275
    // The two far ones disagree (the nearer wants MORE: it is the one from the opponents' side
    // of the HIVE), so the table is the straight line that fits all four best, 4.18 RPM per
    // inch: within 5 RPM of the two near shots and about 20 between the two far ones.
    // (That table, {39.1, 2205, 60.2, 2293}, was taken before the pod offsets were measured.)
    // RETUNED 2026-11-29 from the team's test log (92 volleys of 4 from six tiles along the
    // audience wall, MANUAL RPM, red). Distance = turret pivot to the opening (58.0, 53.38),
    // taking the robot as facing the far wall (back on the audience wall; heading not logged).
    // Second pass the same day (the first, {47.8, 2200, 54.4, 2300, 64.9, 2350, 82.5, 2575},
    // was "not accurate"): two independent fits of every ball marked under / over, not of the
    // hit rate. Both found one straight line, about 10 RPM per inch, through all six tiles:
    //   tile 3 (59.1, 7.3)  47.8 in -> 2210     tile 4 (82.0, 7.3)  53.5 in -> 2260
    //   tile 2 (31.3, 6.7)  55.3 in -> 2290     tile 5 (102.9, 9.0) 64.4 in -> 2365
    //   tile 1 (13.7, 7.0)  65.4 in -> 2395 or more (still under at 2350, never once over)
    //   tile 6 (125.2, 5..9) 81.5-83.8 in -> 2555..2600 (pose had drifted there: +/- 30)
    // The first pass was 30-40 low around 65 in: it took 2350 because that scored best, but
    // every miss there was an under. Tiles on opposite sides of the HIVE at the same distance
    // agree, so distance alone is enough. The same ball-to-ball spread is about +/- 25-50 RPM:
    // a volley at one RPM often has an under and an over, and the table cannot fix that.
    // 30 -> 2210 is NOT a shot: nothing nearer than 47.8 in was tested, and it stops the line
    // from carrying on downward (a close shot at a high opening does not need less speed).
    // Replace it when a close shot is measured. Past 83 in the line carries on (untested).
    // THIRD PASS, 2026-11-30: with the line above ({30, 2210, 47.8, 2210, 65, 2385, 83, 2580})
    // the team found shots going SHORT, in the TeleOp and in the AUTO (which shoots from 51 and
    // 55 in). The line sat where misses change from under to over, and at 53-55 in that is the
    // edge where unders start: tile 2 at 2275 lost 3 of 12 under, at 2300-2325 none under.
    // Now fitted to the RPM that scored most, using every row of the same log (367 balls):
    //   47.8 in: 2200 12/12, 2225 11/12          -> 2230 (the top of what scored)
    //   52.5-53.5 in: 2300 19/20                 -> 2295
    //   55.3 in: 2300 11/12, 2325 25/28          -> 2315
    //   64.4 in: 2350 8/8;  65.4 in: 2350 19/20, never over -> 2390 at 65.4
    //   81-85 in (tap fire, half in at best)     -> 2575, unchanged
    // If shots are still short after this, the robot no longer shoots as it did for that log
    // (it notes a "suspected mechanical issue, shots going under"): take new points.
    public static double[] RPM_POINTS = {30.0, 2230, 47.8, 2230, 53.2, 2295, 55.3, 2315, 65.4, 2390, 83.0, 2575};
    // The turret aims straight at the opening: no aim corrections by default (team, 2026-11-28:
    // "the angle trims are actually messing it up"). What was tried and taken out: aiming 9.4 in
    // behind the opening; a fixed 6.5 deg left, then mirrored at the other CELL, then a
    // separate value past our HIVE. Don't put a default correction back unless the team asks.
    // AIM_DEEPER_IN: aim this far behind the opening point, into the CELL (inches).
    public static double AIM_DEEPER_IN = 0.0;
    // Aim trim, degrees to the RIGHT seen from behind the shot; negative = left. The same from
    // every position. 0 unless the driver moves it with G1 Square / Circle (0.5 deg a tap);
    // it goes back to this at STOP.
    public static double AIM_TRIM_RIGHT_DEG = 0.0, AIM_TRIM_STEP_DEG = 0.5;
    // (A separate far-side trim, 6 then 10 deg right, was in use until 2026-11-29. It was
    // covering for the odometry pod offsets being wrong; with those, the turret pivot and the
    // start pose measured, the team found it better with no trim, so it is gone.)
    // Added to the distance before it is looked up, for when the screen reads consistently more
    // or less than your tape.
    public static double DISTANCE_TRIM_IN = 0.0;
    // ---- HIVE geometry, Competition Manual TU10 section 9.6 / 9.9 (Figures 9-10, 9-11, 9-15).
    // The up CELL's opening is its outer end: 20 in wide, facing away from field center and
    // tilted 30 deg up, lower lip 53.5 in above the tiles. The tag cluster is on the CELL's
    // underside, 9.938 - 2.75 = 7.19 in back from that lip along the 30 deg face: 49.9 in up.
    // The whole HIVE tilts as one piece, so the DOWN CELL's tags face down too (about 35 in up)
    // and are often in view at the same time. Which CELL is up is read from the tag height.
    public static double TAG_HEIGHT_UP_IN=49.9, TAG_HEIGHT_DOWN_IN=35.0;
    // Where the ball should cross the opening: middle of its full-width lower part
    // (7.61 in tall): 53.5 + 3.8*cos(30) = 56.8 in up, 1.9 in back from the lip.
    public static double ENTRY_HEIGHT_IN=56.8;
    // That point is 7.19*cos(30) - 1.9 = 4.3 in OUT from the tag cluster center, square to
    // the tag row. Aiming at the tags instead misses sideways by 4.3*tan(angle) on a diagonal.
    public static double ENTRY_OFFSET_IN=4.3;
    // Limelight lens: height above the tiles and upward tilt (CAD: 0.325 m, 20 deg). These are
    // starting values: the tracker measures the real tilt from the HIVE (the two CELLS are a
    // known 15 in apart in height) and shows it as "Camera" on the driver screen. If that
    // keeps reading something else, put the measured value here.
    public static double CAMERA_HEIGHT_IN=12.9, CAMERA_PITCH_DEG=20.0; // lens measured 32.765 cm up
    // Lens ahead (+) or behind (-) the turret's yaw axis, inches. MEASURE IT: a wrong value
    // does not spoil the aim, but shifts every distance by the same amount.
    public static double CAMERA_FWD_IN=3.70;
    // ---- Shot arc for auto RPM (team: ball leaves 35 deg from vertical, 16 in up). At 0 the old
    // square-root curve is used. Angle the ball leaves at (deg above level) and its height.
    public static double SHOT_ANGLE_DEG=55.0;
    public static double SHOT_EXIT_HEIGHT_IN=16.0;
    public static int AUTO_AIM_DIRECTION=-1, TURRET_ENCODER_SIGN=1;
    // REV UltraPlanetary HD Hex with 5:1 + 3:1 cartridges, 2.75:1 goBILDA turret drive.
    public static final double TURRET_TICKS_PER_DEGREE = (28.0 * (68.0 / 13.0) * (84.0 / 29.0) * 2.75) / 360.0;
    // +1 if the turret angle counts counter-clockwise (like the robot's heading), -1 if clockwise,
    // 0 = start from AUTO_AIM_DIRECTION (what an upright camera implies).
    // The tracker checks this against the camera and corrects it (AUTO_SIGNS), and
    // does the same for AUTO_AIM_DIRECTION; "Signs" on the driver screen says what it found.
    public static int TURRET_ODOM_SIGN=1; // seen on the robot 2026-11-20: positive turret angle = counter-clockwise
    // Odometry travel correction, forward and sideways: 1 = right, -1 = that pod counts backwards.
    // The tracker measures this against the camera and corrects itself; "Odometry" on the driver
    // screen says what it found. If it reports a pod backwards, fix the encoder direction in
    // pedroPathing/Constants.java (Pedro's own driving needs it too), or set it here meanwhile.
    public static double ODOMETRY_FIX_FWD=1.0, ODOMETRY_FIX_SIDE=1.0;
    public static boolean AUTO_SIGNS=true;
    // HIVE tipped: switch CELL once the tag heights have said so for this long.
    public static boolean AUTO_CELL_SWITCH=true;
    // Aiming by odometry: aim at the CELL whose opening faces the robot. A CELL can only be shot
    // into from its own side of the HIVE (audience CELL from the audience half of the field,
    // y < 72; far CELL from the far half), and aiming at the other one from behind read as a
    // long shot and sent the balls right over the HIVE. The CELL changes when the robot is this
    // far past the middle of the field, so it cannot flicker there. (G2 Triangle used to flip
    // it by hand; the team had no use for it, removed 2026-11-29.) 0 or less = off: the CELL
    // then stays the one chosen at INIT.
    public static double CELL_BY_SIDE_BAND_IN=6.0;
    /**
     * Wall to wall, inches: the AUTO's (141.5, a real field). Its poses are measured from the
     * real walls, so TeleOp's must be too: the blue start pose, the middle of the field, the
     * corners, and where the HIVES are (they sit about the field's real centre, 70.75, not 72).
     */
    private static double fieldIn(){return YessingAuto.FIELD_SIZE_IN;}
    public static double CELL_SWITCH_SEC=0.5;
    // Turret feedforward: power per deg/s the aim point moves (robot turning or driving past).
    // ~1/864 from the turret's ~144 RPM no-load speed. 0 = off.
    public static double TURRET_KV=0.001;
    // Turret stopped short of the target (friction): add power at this rate until it moves.
    public static double TURRET_STALL_BOOST_PER_SEC=0.5, TURRET_STALL_BOOST_MAX=0.30;
    // AUTO with no target known yet: sweep at this speed to find the tags.
    public static boolean AUTO_SCAN=true;
    public static double SCAN_DEG_PER_SEC=90.0;
    // Match-specific tag cluster: red audience 34-37, red opposite 30-33;
    // blue audience 38-41, blue opposite 42-45.
    // shooterOn: the flywheel runs from START until the OpMode is stopped (team, 2026-11-21).
    private boolean blue=false, audience=true, slow=false, shooterOn=true, idleOn=true;
    private boolean softLimit=false; // the recovery limit is on this loop (robot on one of SOFT_LIMIT_TILES)
    private boolean autoRpm=true, shovelDeployed=false;
    private int prevAimNudge=0;
    private double g2StickSince=Double.NaN;
    private boolean prevG2Stick=false, prevG2Back=false, prevG2X=false;
    private boolean prevG2L=false, prevG2R=false, prevG1Y=false;
    private double shootSince=Double.NaN; // when G2 A went down
    private double tapSince=Double.NaN;   // when G2 Circle went down
    private double limelightAskedUntil=-1;
    private int wallHeld=0; // the D-pad last loop: 0 nothing, 1 up, 2 down, 3 left, 4 right, -1 two at once
    private double ejectSince=Double.NaN; // when G2 R1 (feeder out) went down
    private boolean prevG1Rb=false;
    private String relocateNote="";
    private boolean prevG1Lb=false, prevG1Back=false, prevG1Start=false, prevG1ShovelTrigger=false, prevG1ZeroHeading=false;
    private double lastSec=0, lastShooterError=0, shooterIntegral=0, shooterPower=0;
    private double kickUntil=-1, headingTarget=0, headingPrevErr=0;
    private boolean shootHold=false;
    private double holdX=0, holdY=0, holdHeading=0;
    private double previousPoseX=Double.NaN, previousPoseY=Double.NaN;
    private double previousHeading=Double.NaN;
    private double filteredVx=0, filteredVy=0, filteredOmega=0;
    // Where odometry starts (field pose), whether that came from the AUTO, and the field heading
    // that "stick forward" drives toward (away from our wall; G1 RT = the way the robot faces now).
    private Pose startPose;
    private boolean fromAuto=false;
    private double driveForward=0;
    private boolean robotOnAudienceSide=true;
    private double trimAtInit=AIM_TRIM_RIGHT_DEG; // G1 Square / Circle move the statics; put them back at STOP
    private double shooterTarget=0, shooterMeasured=0;
    private double manualRpm=MANUAL_RPM_START, turnSensitivity=TURN_SCALE, shovelAngleDeg=0.0;
    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor feeder, intake;
    private Servo shovelRight, shovelLeft, rightStop, leftStop;
    // ---- RGB lights (team, 2026-12-03). goBILDA PWM RGB indicator lights on servo ports, as on
    // last season's robot: the same names and the same pulse widths (red 1101, yellow 1200,
    // green 1500 us on a 500-2500 us range). A light that is not in the configuration is
    // skipped and the driver screen says so.
    //   RED    = the robot is moving (ready or not)
    //   YELLOW = standing still, not ready to shoot
    //   GREEN  = standing still and ready: turret on the opening and the wheel at speed
    public static String LED_LEFT_NAME="ledLeft", LED_RIGHT_NAME="ledRight";
    public static double LED_RED=0.3005, LED_YELLOW=0.35, LED_GREEN=0.5;
    // "Moving": faster than this, or turning faster than this.
    public static double LED_MOVING_IN_PER_SEC=3.0, LED_MOVING_DEG_PER_SEC=10.0;
    // "Wheel at speed": the reading within this of the asked RPM. (100, not 60: the hub reads
    // in steps of 43 RPM and a wheel holding its speed shows up to two steps off.)
    public static double LED_RPM_TOLERANCE=100.0;
    private Servo ledLeft, ledRight;
    private StartupTurretController turretControl;

    @Override public void init() {
        // One read per hub per loop for the encoders, not one per call: a shorter loop, so the
        // turret is less behind the robot when it is moving. (AUTO: nothing to clear by hand.)
        for(LynxModule hub:hardwareMap.getAll(LynxModule.class))hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        follower=Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(0,0,0));
        shooter=hardwareMap.get(DcMotorEx.class,SHOOTER_NAME);
        feeder=hardwareMap.get(DcMotor.class,FEEDER_NAME);
        intake=hardwareMap.get(DcMotor.class,INTAKE_NAME);
        ledLeft=led(hardwareMap,LED_LEFT_NAME); ledRight=led(hardwareMap,LED_RIGHT_NAME); // (not driven until START)
        shovelRight=hardwareMap.get(Servo.class,SHOVEL_RIGHT_NAME);
        shovelLeft=hardwareMap.get(Servo.class,SHOVEL_LEFT_NAME);
        rightStop=hardwareMap.get(Servo.class,STOP_RIGHT_NAME);
        leftStop=hardwareMap.get(Servo.class,STOP_LEFT_NAME);
        // Never reverse these in software: calibration values already encode the
        // mirrored physical directions of the two shovel and stopper servos.
        shovelRight.setDirection(Servo.Direction.FORWARD);
        shovelLeft.setDirection(Servo.Direction.FORWARD);
        rightStop.setDirection(Servo.Direction.FORWARD);
        leftStop.setDirection(Servo.Direction.FORWARD);
        // Zero-power braking provides additional passive resistance during SHOOT/HOLD.
        // Active position holding is implemented in the drivetrain loop below.
        for (String name : new String[]{"frontLeft", "frontRight", "backLeft", "backRight"}) {
            hardwareMap.get(DcMotorEx.class, name).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // Both shovel servos are driven as a single mechanical mechanism.
        // (the shovel is not moved at INIT: it is raised at START)
        setStopperOpen(false);
        manualRpm=Range.clip(MANUAL_RPM_START,0,SHOOTER_MAX_RPM);
        autoRpm=true; // distance-based RPM from START (team, 2026-11-28: RPM_POINTS are theirs now); G2 X switches to the fixed manual RPM and back
        shooter.setDirection(SHOOTER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        feeder.setDirection(FEEDER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intake.setDirection(INTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setPower(0); feeder.setPower(0); intake.setPower(0);
        turretControl=new StartupTurretController(hardwareMap);
        turretControl.setDirectionSign(TURRET_ENCODER_SIGN);
        trimAtInit=AIM_TRIM_RIGHT_DEG;
        fromAuto=PoseStorage.isFresh(AUTO_POSE_MAX_AGE_SEC);
        if(fromAuto){blue=PoseStorage.alliance==Alliance.BLUE;audience=!blue;}
        chooseStartPose();
        turretControl.selectCluster(blue,audience);
        telemetry.addLine("INIT: keep the turret straight ahead, cables untwisted.");telemetry.update();
    }
    @Override public void init_loop() {
        if(gamepad1.x){blue=true;audience=false;}
        if(gamepad1.b){blue=false;audience=true;}
        if(gamepad1.dpad_up)audience=true;
        if(gamepad1.dpad_down)audience=false;
        if(gamepad1.left_bumper)fromAuto=false; // the robot was carried back to the start pose
        chooseStartPose();
        turretControl.selectCluster(blue,audience);
        follower.updatePose();
        telemetry.addData("Alliance",blue?"BLUE":"RED");
        telemetry.addData("CELL",audience?"AUDIENCE":"OPPOSITE");
        telemetry.addData("START POSE",String.format("x %.1f  y %.1f  heading %.0f deg - %s",startPose.getX(),startPose.getY(),
                Math.toDegrees(startPose.getHeading()),fromAuto?"where the AUTO ended (robot moved by hand since? G1 LB)"
                        :"the AUTO's start pose: THE ROBOT MUST BE THERE, turret straight ahead"));
        telemetry.addData("Turret zero",fromAuto?"the AUTO's":"here, at INIT: keep it straight ahead");
        telemetry.addLine("G1 Square = BLUE, Circle = RED"+(fromAuto?"; L1 = robot was moved by hand":""));
        telemetry.update();
    }
    /** Odometry's starting field pose: where the AUTO left the robot, else the AUTO's start pose. */
    private void chooseStartPose(){
        Pose red=new Pose(YessingAuto.START_X,YessingAuto.START_Y,Math.toRadians(YessingAuto.START_HEADING_DEG));
        startPose=fromAuto?PoseStorage.pose:!blue?red // (blue: turned half a turn about the centre, as the AUTO does)
                :new Pose(fieldIn()-red.getX(),fieldIn()-red.getY(),red.getHeading()+Math.PI);
        // The CELL to start on is the one facing the robot (after the AUTO that is the far
        // half for red: without this it aimed at the audience CELL from behind the HIVE).
        if(CELL_BY_SIDE_BAND_IN>0&&!USE_LIMELIGHT)audience=startPose.getY()<fieldIn()/2;
    }
    @Override public void start(){
        follower.setPose(startPose); // "the robot is here now" (the Pinpoint was reset at INIT)
        if(fromAuto&&PoseStorage.turretHomeTicks!=null)turretControl.setZeroTicks(PoseStorage.turretHomeTicks);
        PoseStorage.clear(); // used once: a later INIT starts from the start pose again
        driveForward=blue?Math.PI:0;
        robotOnAudienceSide=startPose.getY()<fieldIn()/2;
        follower.startTeleopDrive();
        turretControl.autoOn(); // auto-aim from START (team, 2026-11-21): nobody has to remember to switch it on
        setShovelAngle(0.0); // raised at START (no effect if it already is); not at INIT
        lastSec=getRuntime();
        Pose p=startPose;
        headingTarget=p.getHeading();
        previousPoseX=p.getX(); previousPoseY=p.getY(); previousHeading=p.getHeading();
        shootHold=false;
    }
    @Override public void loop() {
        double now=getRuntime(), dt=Range.clip(now-lastSec,0.005,0.1); lastSec=now;
        // Update follower once per loop: current Pedro/Pinpoint pose is used by turret tracking.
        follower.update();
        Pose pose=follower.getPose();
        if(edge(gamepad1.back,prevG1Back)) // Create = less, Options = more
            turnSensitivity=Range.clip(turnSensitivity-TURN_SENSITIVITY_STEP,TURN_SENSITIVITY_MIN,TURN_SENSITIVITY_MAX);
        prevG1Back=gamepad1.back;
        if(edge(gamepad1.start,prevG1Start))
            turnSensitivity=Range.clip(turnSensitivity+TURN_SENSITIVITY_STEP,TURN_SENSITIVITY_MIN,TURN_SENSITIVITY_MAX);
        prevG1Start=gamepad1.start;
        // G1 right trigger (team, 2026-12-03): "the robot is facing straight AWAY from our
        // alliance wall now". The pose's HEADING is set to that (red 0, blue 180 deg; x / y are
        // not touched) and the sticks go back to their START frame, forward = away from our
        // wall. Point the robot that way first: whatever it faces when pressed becomes "away".
        // (Until then it only turned the sticks' frame to the robot's heading, and never the pose.)
        boolean zeroHeading=gamepad1.right_trigger>0.5;
        boolean headingReset=edge(zeroHeading,prevG1ZeroHeading);
        if(headingReset)driveForward=blue?Math.PI:0;
        prevG1ZeroHeading=zeroHeading;
        // G1 left trigger toggles the shovel.
        boolean shovelTrigger=gamepad1.left_trigger>0.5;
        if(edge(shovelTrigger,prevG1ShovelTrigger)){
            shovelDeployed=!shovelDeployed;
            setShovelAngle(shovelDeployed ? SHOVEL_DEPLOY_DEG - SHOVEL_CLEARANCE_DEG : 0.0);
        }
        prevG1ShovelTrigger=shovelTrigger;
        // Raising a deployed shovel means moving both servos 5 degrees toward home.
        if(edge(gamepad1.left_bumper,prevG1Lb) && shovelDeployed)
            setShovelAngle(Math.max(0.0,shovelAngleDeg-SHOVEL_RAISE_STEP_DEG));
        prevG1Lb=gamepad1.left_bumper;
        if(edge(gamepad1.y,prevG1Y))slow=!slow; prevG1Y=gamepad1.y;

        // Estimate field-relative velocities from consecutive Pinpoint/Pedro poses.
        // Filter noisy one-frame derivatives and ignore unreasonable pose jumps.
        double dxSample=pose.getX()-previousPoseX;
        double dySample=pose.getY()-previousPoseY;
        double dHeading=wrapRadians(pose.getHeading()-previousHeading);
        if(Double.isFinite(dxSample) && Double.isFinite(dySample)
                && Math.hypot(dxSample,dySample)<8.0 && Math.abs(dHeading)<1.0){
            double alpha=0.25;
            filteredVx += alpha*(dxSample/dt-filteredVx);
            filteredVy += alpha*(dySample/dt-filteredVy);
            filteredOmega += alpha*(dHeading/dt-filteredOmega);
        }else{
            filteredVx=0;filteredVy=0;filteredOmega=0;
        }
        previousPoseX=pose.getX();previousPoseY=pose.getY();previousHeading=pose.getHeading();

        // G1 A: DRIVE while released, active SHOOT/HOLD while held.
        // Capture the actual robot position on the rising edge to avoid any sudden jump.
        boolean requestedHold=gamepad1.a;
        if(requestedHold && !shootHold){
            holdX=pose.getX();holdY=pose.getY();holdHeading=pose.getHeading();
            headingTarget=holdHeading;
            headingPrevErr=0.0;
        }else if(!requestedHold && shootHold){
            headingTarget=pose.getHeading();
            headingPrevErr=0.0;
        }
        shootHold=requestedHold;

        double fwd,strafe,turn;
        if(shootHold){
            // Position error in the field coordinate frame.
            double ex=holdX-pose.getX(),ey=holdY-pose.getY();
            if(Math.abs(ex)<HOLD_POSITION_DEADBAND_IN)ex=0;
            if(Math.abs(ey)<HOLD_POSITION_DEADBAND_IN)ey=0;
            double fieldCmdX=HOLD_TRANSLATION_KP*ex-HOLD_TRANSLATION_KD*filteredVx;
            double fieldCmdY=HOLD_TRANSLATION_KP*ey-HOLD_TRANSLATION_KD*filteredVy;
            // Rotate field-relative correction into robot-relative forward / left.
            double cos=Math.cos(pose.getHeading()),sin=Math.sin(pose.getHeading());
            fwd=Range.clip(cos*fieldCmdX+sin*fieldCmdY,-HOLD_MAX_TRANSLATION,HOLD_MAX_TRANSLATION);
            strafe=Range.clip(-sin*fieldCmdX+cos*fieldCmdY,-HOLD_MAX_TRANSLATION,HOLD_MAX_TRANSLATION);
            double eHeading=wrapRadians(holdHeading-pose.getHeading());
            if(Math.abs(Math.toDegrees(eHeading))<HOLD_HEADING_DEADBAND_DEG)eHeading=0;
            turn=Range.clip(HOLD_HEADING_KP*eHeading-HOLD_HEADING_KD*filteredOmega,
                    -HOLD_MAX_TURN,HOLD_MAX_TURN);
        }else{
            double scale=slow?SLOW_SCALE:1.0;
            fwd=-gamepad1.left_stick_y*scale;
            strafe=-gamepad1.left_stick_x*scale;
            double driverTurn=-gamepad1.right_stick_x*turnSensitivity*scale;
            if(Math.abs(gamepad1.right_stick_x)<0.04){
                double headingError=wrapRadians(headingTarget-pose.getHeading());
                double derivative=wrapRadians(headingError-headingPrevErr)/dt;
                turn=Range.clip(DRIVE_HEADING_KP*headingError+DRIVE_HEADING_KD*derivative,
                        -DRIVE_HEADING_MAX_TURN,DRIVE_HEADING_MAX_TURN);
                headingPrevErr=headingError;
            }else{
                turn=driverTurn;
                headingTarget=pose.getHeading();headingPrevErr=0.0;
            }
        }
        // The sticks are field-centric, forward = driveForward. HOLD's correction is already
        // robot-relative (it used to be sent as field-centric too, which only held near heading 0).
        if(shootHold)follower.setTeleOpDrive(fwd,strafe,turn,true);
        else follower.setTeleOpDrive(fwd,strafe,turn,false,driveForward);
        // G2 left stick button: a tap can only switch auto-aim ON (and retries after a turret
        // fault); leaving it for MANUAL takes a 0.5 s hold, so a stray click cannot drop the aim.
        boolean g2Stick=gamepad2.left_stick_button;
        if(edge(g2Stick,prevG2Stick)){turretControl.autoOn();g2StickSince=now;}
        else if(g2Stick&&now-g2StickSince>0.5){turretControl.setAuto(false);g2StickSince=Double.NaN;}
        prevG2Stick=g2Stick;
        // The CELL that faces the robot (see CELL_BY_SIDE_BAND_IN).
        if(CELL_BY_SIDE_BAND_IN>0&&!USE_LIMELIGHT){
            double mid=fieldIn()/2;
            boolean side=pose.getY()<mid-CELL_BY_SIDE_BAND_IN||(pose.getY()<=mid+CELL_BY_SIDE_BAND_IN&&robotOnAudienceSide);
            if(side!=robotOnAudienceSide){
                robotOnAudienceSide=side;
                audience=side;turretControl.selectCluster(blue,audience);
            }
        }
        if(edge(gamepad2.x,prevG2X))autoRpm=!autoRpm;
        prevG2X=gamepad2.x;
        // (G2 B used to switch the flywheel off / on. It sits next to A, which is held to shoot,
        // and a stray press dropped the wheel to idle between shots. No button turns it off now.)
        if(edge(gamepad2.back,prevG2Back))idleOn=!idleOn;prevG2Back=gamepad2.back;
        // D-pad left/right adjusts MANUAL RPM ONLY, even while auto mode is selected.
        int nudge=gamepad1.b?1:gamepad1.x?-1:0; // G1 Circle = aim right, Square = aim left (was the G2 right stick)
        if(nudge!=0&&prevAimNudge==0)AIM_TRIM_RIGHT_DEG=Range.clip(AIM_TRIM_RIGHT_DEG+nudge*AIM_TRIM_STEP_DEG,-15,15);
        prevAimNudge=nudge;
        if(edge(gamepad2.dpad_left,prevG2L))manualRpm=Range.clip(manualRpm-MANUAL_RPM_STEP,0,SHOOTER_MAX_RPM);
        prevG2L=gamepad2.dpad_left;
        if(edge(gamepad2.dpad_right,prevG2R))manualRpm=Range.clip(manualRpm+MANUAL_RPM_STEP,0,SHOOTER_MAX_RPM);
        prevG2R=gamepad2.dpad_right;
        turretControl.setDirectionSign(TURRET_ENCODER_SIGN);
        turretControl.update(gamepad2.left_stick_x,pose,now,AIM_TRIM_RIGHT_DEG);
        // The Limelight's occasional word on where the robot is (see RELOCALIZE_SEC).
        double[] fix=turretControl.poseCorrection(now);
        // G1 R1: the Limelight's word now, in full. Asked for 3 s, taken as soon as it can see.
        if(edge(gamepad1.right_bumper,prevG1Rb))limelightAskedUntil=now+3.0;
        prevG1Rb=gamepad1.right_bumper;
        if(fix==null&&now<limelightAskedUntil){
            fix=turretControl.poseCorrectionNow(now);
            if(fix!=null){limelightAskedUntil=-1;gamepad1.rumble(250);relocateNote=String.format("Limelight button: moved %.1f in",Math.hypot(fix[0],fix[1]));}
        }
        // G1 D-pad tapped: the robot is square against that wall (see ROBOT_LENGTH_IN).
        // The gamepad rumbles when it takes, which is every time.
        int wallDown=(gamepad1.dpad_up?1:0)+(gamepad1.dpad_down?1:0)+(gamepad1.dpad_left?1:0)+(gamepad1.dpad_right?1:0);
        int wallNow=wallDown>1?-1:gamepad1.dpad_up?1:gamepad1.dpad_down?2:gamepad1.dpad_left?3:gamepad1.dpad_right?4:0;
        boolean wallTapped=wallNow>0&&wallHeld==0; // one direction, pressed from nothing
        wallHeld=wallNow;
        double newHeading=pose.getHeading(); // only the right trigger or a wall changes it
        if(headingReset){
            newHeading=driveForward;
            if(fix==null)fix=new double[]{0,0}; // (applied with the pose below; the position stays)
            gamepad1.rumble(250);
            relocateNote=String.format("Right trigger: heading set to %.0f (turned %+.1f deg)",
                    Math.toDegrees(newHeading),Math.toDegrees(wrapRadians(newHeading-pose.getHeading())));
        }
        if(wallTapped){
            // (on top of a Limelight correction made in this same loop, if there was one)
            double hereX=pose.getX()+(fix==null?0:fix[0]),hereY=pose.getY()+(fix==null?0:fix[1]);
            // The button as a direction on the field, in the sticks' frame: UP is the way the
            // robot drives with the stick pushed up (driveForward: away from our alliance
            // wall unless G1 R2 turned it), to the nearest wall; LEFT is a quarter turn left.
            double up=Math.round(driveForward/(Math.PI/2))*(Math.PI/2);
            double toward=up+(wallNow==1?0:wallNow==2?Math.PI:wallNow==3?Math.PI/2:-Math.PI/2);
            int ax=(int)Math.round(Math.cos(toward)),ay=(int)Math.round(Math.sin(toward)); // one of them is +/-1
            double jump=wallJump(ax,ay,pose.getHeading(),hereX,hereY);
            double dx=ax!=0?jump:0,dy=ay!=0?jump:0,at=(ax!=0?hereX:hereY)+jump;
            String wall=ax>0?"blue wall":ax<0?"red wall":ay>0?"far wall":"audience wall";
            // forced: no limit on how far it moves the pose
            fix=new double[]{(fix==null?0:fix[0])+dx,(fix==null?0:fix[1])+dy};
            turretControl.poseShifted(dx,dy);
            turretControl.relocalizeNotBefore(now+WALL_TRUST_SEC);
            gamepad1.rumble(400);
            newHeading=Math.round(pose.getHeading()/(Math.PI/2))*(Math.PI/2); // square on the wall
            relocateNote=String.format("%s: %s set to %.1f (moved %+.1f in), heading to %.0f (turned %+.1f deg)",wall,ax!=0?"x":"y",at,dx+dy,
                    Math.toDegrees(newHeading),Math.toDegrees(wrapRadians(newHeading-pose.getHeading())));
        }
        if(fix!=null){
            follower.setPose(new Pose(pose.getX()+fix[0],pose.getY()+fix[1],newHeading));
            // not a movement: no speed spike, and SHOOT/HOLD keeps the robot where it stands
            previousPoseX+=fix[0];previousPoseY+=fix[1];holdX+=fix[0];holdY+=fix[1];
            // nor a turn: the heading hold must not turn the robot by what the heading was corrected
            double turned=wrapRadians(newHeading-pose.getHeading());
            previousHeading+=turned;headingTarget+=turned;holdHeading+=turned;
        }
        audience=turretControl.isAudienceSide(); // may have switched itself after a TIP
        // Dedicated flywheel PIDF. Shooter motor gearing remains UNCHANGED.
        double dist=turretControl.getDistanceIn()+DISTANCE_TRIM_IN;
        // AUTO uses square-root distance model. MANUAL uses the D-pad-controlled setpoint.
        // When range is lost in AUTO, use the reference RPM as a predictable fallback.
        double rpm=autoRpm
                ? (Double.isFinite(dist) && dist>0 ? calculateAutoRpm(dist) : RPM_REFERENCE)
                : manualRpm;
        if(!Double.isFinite(rpm))rpm=RPM_REFERENCE;
        shooterTarget=shooterOn?Range.clip(rpm,0,SHOOTER_MAX_RPM):0;
        // The recovery limit, on one tile only (see SOFT_LIMIT_TILE).
        // (the audience-wall row and the far-wall row are each other's mirror, so the row needs no alliance)
        double tileIn=fieldIn()/6, redX=blue?fieldIn()-pose.getX():pose.getX();
        softLimit=false;
        if(pose.getY()<tileIn||pose.getY()>fieldIn()-tileIn)
            for(int t:SOFT_LIMIT_TILES)softLimit|=(int)Math.floor(redX/tileIn)==t-1;
        updateShooter(now,dt);
        double feederP=gamepad2.right_trigger>0.05?gamepad2.right_trigger*FEEDER_MAX_POWER:0;
        double intakeP=gamepad2.left_trigger>0.05?INTAKE_MAX_POWER:0;
        // Bumpers independently reverse only their named mechanism.
        // Feeder out (G2 R1): the stoppers open, and the feeder backs out once they have had
        // half the firing pause to swing clear (team, 2026-11-29). Firing (Cross / Circle) wins.
        boolean feederOut=gamepad2.right_bumper&&!gamepad2.a&&!gamepad2.b;
        if(!feederOut)ejectSince=Double.NaN;else if(Double.isNaN(ejectSince))ejectSince=now;
        if(feederOut)feederP=now-ejectSince>=STOPPER_OPEN_SEC/2?-EJECT_POWER:0;
        if(gamepad2.left_bumper)intakeP=-EJECT_POWER;
        // A has priority over bumpers and triggers only while held.
        if(gamepad2.a){
            tapSince=Double.NaN;
            if(Double.isNaN(shootSince))shootSince=now;
            setStopperOpen(true);
            // stoppers first: nothing pushes the balls until they have had time to swing clear
            double feed=now-shootSince>=STOPPER_OPEN_SEC?1.0:0.0;
            feederP=feed;
            intakeP=feed;
        }else if(gamepad2.b){ // tap fire: pushes for as long as Circle is held
            shootSince=Double.NaN;
            if(Double.isNaN(tapSince))tapSince=now;
            setStopperOpen(true);
            double on=YessingAuto.TAP_ON_SEC,cycle=Math.max(0.02,on+YessingAuto.TAP_OFF_SEC);
            double fed=now-tapSince-STOPPER_OPEN_SEC; // how long since the stoppers were clear
            feederP=fed>=0&&fed%cycle<on?1.0:0.0;
            intakeP=fed>=0?1.0:0.0;
        }else{
            shootSince=Double.NaN;tapSince=Double.NaN;
            setStopperOpen(feederOut);
        }
        feeder.setPower(Range.clip(feederP,-1,1));
        intake.setPower(Range.clip(intakeP,-1,1));
        // Driver screen: only what changes and what a driver or tuner reads. (Fixed numbers,
        // the PIDF gains and the button list were taken off 2026-11-28; the buttons are on the
        // controls map in docs/biobuzz/controls.)
        telemetry.addData("AIM",turretControl.isAimed(now)?"READY - on the opening":"not ready");
        telemetry.addData("Turret",String.format("%s %.1f deg; %s",turretControl.isAuto()?"AUTO":"MANUAL",turretControl.lastAngleDeg(),turretControl.status()));
        telemetry.addData("Alliance / CELL",String.format("%s / %s",blue?"BLUE":"RED",audience?"AUDIENCE":"OPPOSITE"));
        telemetry.addData("RPM target / actual",String.format("%.0f / %.0f  (%s, manual %.0f)",shooterTarget,shooterMeasured,autoRpm?"AUTO":"MANUAL",manualRpm));
        if(softLimit)telemetry.addData("Recovery limit","ON (this tile)");
        telemetry.addData("Distance",String.format("%.1f in",dist));
        telemetry.addData("Aim trim",AIM_TRIM_RIGHT_DEG==0?"none":String.format("%.1f deg %s",
                Math.abs(AIM_TRIM_RIGHT_DEG),AIM_TRIM_RIGHT_DEG<0?"LEFT":"RIGHT"));
        double shotAngle=turretControl.getShotAngleDeg();
        if(Double.isFinite(shotAngle)&&shotAngle>60)telemetry.addData("Shot angle",shotAngle>90
                ?String.format("%.0f deg - BEHIND the opening",shotAngle):String.format("%.0f deg - TOO FAR TO THE SIDE",shotAngle));
        telemetry.addData("Field pose",String.format("x %.1f  y %.1f  heading %.0f deg",pose.getX(),pose.getY(),Math.toDegrees(pose.getHeading())));
        telemetry.addData("Limelight",USE_LIMELIGHT?"aiming":String.format("aim assist %s | re-locate: %s",
                !LIMELIGHT_AIM_ASSIST?"off":turretControl.getCameraAimIn()>0?String.format("ON (%.1f in)",turretControl.getCameraAimIn()):"waiting",
                turretControl.getRelocalizeNote(now)));
        if(!relocateNote.isEmpty())telemetry.addData("Last re-locate button",relocateNote);
        // odometry's travel against the camera's: well off 1.00 = the pods read long or short
        if(!USE_LIMELIGHT)telemetry.addData("Odometry",turretControl.getOdometryNote());
        if(USE_LIMELIGHT){
        telemetry.addData("Tag height",String.format("%.0f in (up CELL = %.0f, down = %.0f)%s",turretControl.getTagHeightIn(),
                TAG_HEIGHT_UP_IN,TAG_HEIGHT_DOWN_IN,turretControl.isOfficialGeometry()?"":" - HIVE not confirmed yet"));
        telemetry.addData("Camera",turretControl.getCameraNote());
        telemetry.addData("Signs",turretControl.getSignNote());
        telemetry.addData("Odometry",turretControl.getOdometryNote());
        telemetry.addData("AprilTags",String.format("raw %d, selected %d, ID %d, fresh %s",turretControl.getRawTagCount(),turretControl.getTagCount(),turretControl.getAcceptedTagId(),turretControl.isFrameFresh()));
        telemetry.addData("Center/error",String.format("%.1f in / %.2f deg",turretControl.getCenterXIn(),turretControl.getVisionErrorDeg()));
        }
        telemetry.addData("Drive",String.format("%s%s, turn sensitivity %.1f",shootHold?"SHOOT/HOLD":"DRIVE",slow?" (SLOW)":"",turnSensitivity));
        telemetry.addData("Shovel",String.format("%s %.0f deg",shovelDeployed?"DEPLOYED":"RETRACTED",shovelAngleDeg));
        // RGB lights: red = moving, yellow = still but not ready, green = still and ready to shoot.
        boolean moving=Math.hypot(filteredVx,filteredVy)>LED_MOVING_IN_PER_SEC
                ||Math.abs(Math.toDegrees(filteredOmega))>LED_MOVING_DEG_PER_SEC;
        boolean ready=turretControl.isAimed(now)&&shooterTarget>0&&Math.abs(shooterMeasured-shooterTarget)<=LED_RPM_TOLERANCE;
        double light=moving?LED_RED:ready?LED_GREEN:LED_YELLOW;
        if(ledLeft!=null)ledLeft.setPosition(light);
        if(ledRight!=null)ledRight.setPosition(light);
        telemetry.addData("Lights",String.format("%s%s",moving?"RED (moving)":ready?"GREEN (ready)":"YELLOW (not ready)",
                ledLeft==null&&ledRight==null?" - NO LIGHTS FOUND ("+LED_LEFT_NAME+" / "+LED_RIGHT_NAME+")"
                        :ledLeft==null?" - "+LED_LEFT_NAME+" not found":ledRight==null?" - "+LED_RIGHT_NAME+" not found":""));
        telemetry.update();
    }
    /**
     * How far the tracked point's x (or y) has to move for the robot to be square against the
     * wall in direction (ax, ay), one of them +/-1: the wall's side of the field, less the
     * tracked point's distance from the face that is on it.
     */
    private double wallJump(int ax,int ay,double headingRad,double x,double y){
        double quarter=Math.round(headingRad/(Math.PI/2))*(Math.PI/2);
        // Which face is on the wall: +1 the front, -1 the back, 0 a side. The tracked point is
        // not in the middle of the frame front-to-back (FRAME_MIDDLE_AHEAD_IN).
        long face=Math.round(Math.cos(quarter)*ax+Math.sin(quarter)*ay);
        double half=face==0?ROBOT_WIDTH_IN/2:ROBOT_LENGTH_IN/2+face*FRAME_MIDDLE_AHEAD_IN;
        return (ax+ay>0?fieldIn()-half:half)-(ax!=0?x:y);
    }
    /** An RGB light by its configuration name, on the 500-2500 us range its colors are given in; null if it is not there. The AUTO uses it too. */
    public static Servo led(HardwareMap hardwareMap,String name){
        try{
            Servo s=hardwareMap.get(Servo.class,name);
            if(s instanceof ServoImplEx)((ServoImplEx)s).setPwmRange(new PwmControl.PwmRange(500,2500));
            return s;
        }catch(RuntimeException e){
            return null; // not in the configuration: the robot runs the same without it
        }
    }
    private void updateShooter(double now,double dt){
        double ticksPerSec=shooter.getVelocity(); // read once: a second read is a second trip to the hub
        shooterMeasured=ticksPerSec*60.0/SHOOTER_TICKS_PER_REV;
        if(shooterOn&&shooterTarget>0){
            if(kickUntil<0){kickUntil=now+SHOOTER_KICK_SEC;shooterIntegral=0;lastShooterError=0;}
            double ticksTarget=shooterTarget*SHOOTER_TICKS_PER_REV/60.0;
            double err=ticksTarget-ticksPerSec;
            if(now<kickUntil)shooterPower=1.0;
            else {
                double p=SHOOTER_F*ticksTarget+SHOOTER_P*err+SHOOTER_D*(err-lastShooterError)/dt;
                shooterIntegral=Range.clip(shooterIntegral+err*dt,-5000,5000);
                double max=!softLimit?1:Range.clip(SHOOTER_F*ticksTarget+YessingAuto.SHOOTER_SOFT_EXTRA
                        +Math.max(0.0,shooterTarget-shooterMeasured)/Math.max(1.0,YessingAuto.SHOOTER_SOFT_RPM),0,1);
                shooterPower=Range.clip(p+SHOOTER_I*shooterIntegral,0,max);
            }
            lastShooterError=err;
            // No speed reading (dead encoder, or a ball stalled the wheel): no blind full-power
            // loop, but not off either. Off never came back until G2 B was pressed twice, which
            // looked like the shooter switching itself off after a shot. Feedforward alone runs
            // the wheel near the target until the reading returns.
            if(now>=kickUntil && shooterPower>0.6 && shooterMeasured<150){ shooterPower=Range.clip(SHOOTER_F*ticksTarget,0,1); }
        }else{
            kickUntil=-1; shooterIntegral=0;lastShooterError=0;
            double idle=idleOn?Range.clip(SHOOTER_F*SHOOTER_IDLE_RPM*SHOOTER_TICKS_PER_REV/60.0,0,1):0;
            double step=SHOOTER_RAMP_PER_SEC*dt;
            shooterPower+=Range.clip(idle-shooterPower,-step,step);
        }
        shooter.setPower(shooterPower);
    }
    public static double calculateAutoRpm(double distanceIn){
        double[] pts=RPM_POINTS;
        if(Double.isFinite(distanceIn) && pts!=null && pts.length>=4 && pts.length%2==0){
            // the two measured shots either side of this distance (or the two nearest an end)
            int i=0;
            while(i+4<pts.length && distanceIn>pts[i+2])i+=2;
            double d0=pts[i],r0=pts[i+1],d1=pts[i+2],r1=pts[i+3];
            if(Double.isFinite(d0+r0+d1+r1) && d1>d0){
                return Range.clip(r0+(r1-r0)*(distanceIn-d0)/(d1-d0),0,SHOOTER_MAX_RPM);
            }
        }
        if(!Double.isFinite(distanceIn) || distanceIn<=0 ||
                !Double.isFinite(DISTANCE_REFERENCE_IN) || DISTANCE_REFERENCE_IN<=0 ||
                !Double.isFinite(RPM_REFERENCE) || RPM_REFERENCE<0){
            return Double.NaN;
        }
        if(SHOT_ANGLE_DEG>0){
            // Ball speed needed to pass through the opening, scaled from the one tuned shot.
            double rise=ENTRY_HEIGHT_IN-SHOT_EXIT_HEIGHT_IN;
            double need=shotSpeed(distanceIn,SHOT_ANGLE_DEG,rise);
            double ref=shotSpeed(DISTANCE_REFERENCE_IN,SHOT_ANGLE_DEG,rise);
            if(!Double.isFinite(need)||!Double.isFinite(ref)||ref<=0)return Double.NaN; // too close for this arc
            return Range.clip(RPM_REFERENCE*need/ref,0,SHOOTER_MAX_RPM);
        }
        // Fixed-launch-angle first approximation; tune using measured shots.
        return Range.clip(RPM_REFERENCE*Math.sqrt(distanceIn/DISTANCE_REFERENCE_IN),0,SHOOTER_MAX_RPM);
    }
    /**
     * Speed (in/s) a ball must leave at, angleDeg above level, to be riseIn higher after
     * distanceIn along the floor. NaN when that arc cannot get there (too close / too flat).
     */
    public static double shotSpeed(double distanceIn,double angleDeg,double riseIn){
        double a=Math.toRadians(angleDeg),c=Math.cos(a);
        double drop=distanceIn*Math.tan(a)-riseIn; // how far gravity must pull it down by then
        if(!(drop>0)||!(c>0))return Double.NaN;
        return Math.sqrt(386.09*distanceIn*distanceIn/(2*c*c*drop));
    }
    private static double wrapRadians(double radians){
        return Math.atan2(Math.sin(radians),Math.cos(radians));
    }
    private static boolean edge(boolean current,boolean previous){return current&&!previous;}
    // The entire shovel is one mechanism driven by two calibrated servos.
    // A 5-degree raise is an interpolation within its calibrated 170-degree path.
    private void setShovelAngle(double angleDeg) {
        shovelAngleDeg = Range.clip(angleDeg, 0.0, SHOVEL_DEPLOY_DEG);
        double fraction = shovelAngleDeg / Math.max(1.0, SHOVEL_DEPLOY_DEG);
        double right = SHOVEL_RIGHT_ZERO
                + fraction * (SHOVEL_RIGHT_DEPLOY - SHOVEL_RIGHT_ZERO);
        double left = SHOVEL_LEFT_ZERO
                + fraction * (SHOVEL_LEFT_DEPLOY - SHOVEL_LEFT_ZERO);
        shovelRight.setPosition(Range.clip(right, 0.0, 1.0));
        shovelLeft.setPosition(Range.clip(left, 0.0, 1.0));
    }
    private void setStopperOpen(boolean open) {
        leftStop.setPosition(Range.clip(open ? LEFT_STOP_OPEN : LEFT_STOP_CLOSED, 0.0, 1.0));
        rightStop.setPosition(Range.clip(open ? RIGHT_STOP_OPEN : RIGHT_STOP_CLOSED, 0.0, 1.0));
    }
    @Override public void stop(){
        if(turretControl!=null)turretControl.stop();
        AIM_TRIM_RIGHT_DEG=trimAtInit;
        if(shooter!=null)shooter.setPower(0);
        if(feeder!=null)feeder.setPower(0);
        if(intake!=null)intake.setPower(0);
        if(rightStop!=null && leftStop!=null)setStopperOpen(false);
        if(follower!=null){follower.setTeleOpDrive(0,0,0,false);}
    }

    /** A Limelight result's AprilTags as plain numbers (camera space, inches); null if it has no tag list. */
    public static TurretTracker.Tag[] tagsOf(LLResult result) {
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null) return null;
        java.util.ArrayList<TurretTracker.Tag> out = new java.util.ArrayList<>();
        for (LLResultTypes.FiducialResult tag : tags) {
            try {
                Position p = tag.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.INCH);
                TurretTracker.Tag t = new TurretTracker.Tag();
                t.id = tag.getFiducialId();
                t.txDeg = tag.getTargetXDegrees();
                t.x = p.x;
                t.y = p.y;
                t.z = p.z;
                t.area = tag.getTargetArea();
                out.add(t);
            } catch (RuntimeException ignored) {
                // Skip malformed tag pose
            }
        }
        return out.toArray(new TurretTracker.Tag[0]);
    }

    /** The turret motor and (with USE_LIMELIGHT) the Limelight. All the aiming logic is in {@link TurretTracker}. */
    private static final class StartupTurretController {

        // REV UltraPlanetary HD Hex 6000 RPM with 5:1 + 3:1 cartridges
        // ~396 RPM gearbox output; 2.75:1 goBILDA turret drive (~144 turret RPM no load).
        public static final double TICKS_PER_DEGREE = TURRET_TICKS_PER_DEGREE;

        private static final double MAX_FRAME_AGE_MS = 350.0;

        private final DcMotorEx motor;
        private final Limelight3A limelight;
        private final TurretTracker tracker = new TurretTracker();
        private int zeroTicks;
        private int directionSign = 1;
        private double lastAngle = 0.0;
        private double lastTs = Double.NaN, lastTsChange = Double.NEGATIVE_INFINITY;
        // Flight recorder: everything the tracker was given and what it decided, so a run can be
        // looked at (and replayed) afterwards. /sdcard/FIRST/yessing_turret_log.csv, last run only
        // (the one before is kept as ..._prev.csv). Pull with: adb pull /sdcard/FIRST/yessing_turret_log.csv
        private java.io.PrintWriter log;
        private double logStatusAt = 0, logFrameTs = Double.NaN;

        StartupTurretController(HardwareMap hw) {
            motor = hw.get(DcMotorEx.class, TURRET_NAME);
            Limelight3A found = null;
            if (USE_LIMELIGHT || RELOCALIZE_SEC > 0 || LIMELIGHT_AIM_ASSIST) {
                try {
                    found = hw.get(Limelight3A.class, LIMELIGHT_NAME);
                } catch (RuntimeException e) {
                    found = null; // not in the configuration: odometry alone
                }
            }
            limelight = found;
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            // Current encoder position becomes home
            zeroTicks = motor.getCurrentPosition();
            if (limelight != null) {
                limelight.pipelineSwitch(0);
                limelight.start();
            }
            try {
                java.io.File file = new java.io.File("/sdcard/FIRST/yessing_turret_log.csv");
                if (file.exists()) file.renameTo(new java.io.File("/sdcard/FIRST/yessing_turret_log_prev.csv"));
                log = new java.io.PrintWriter(new java.io.BufferedWriter(new java.io.FileWriter(file), 1 << 16));
                log.println("# P,t,angle,x,y,headingRad,stick,power | F,t,frameTs,latencyMs,n,(id,tx,x,y,z,area)* | S,t,key=value...");
            } catch (Exception e) {
                log = null; // no recording, the robot runs the same
            }
        }

        private void record(double now, double angle, Pose pose, double stick, TurretTracker.Frame frame, double power) {
            if (log == null) return;
            java.util.Locale us = java.util.Locale.US;
            log.println(String.format(us, "P,%.3f,%.2f,%.2f,%.2f,%.4f,%.2f,%.3f", now, angle,
                    pose == null ? Double.NaN : pose.getX(), pose == null ? Double.NaN : pose.getY(),
                    pose == null ? Double.NaN : pose.getHeading(), stick, power));
            if (frame != null && frame.timestampMs != logFrameTs) {
                logFrameTs = frame.timestampMs;
                StringBuilder b = new StringBuilder(String.format(us, "F,%.3f,%.1f,%.1f,%d", now, frame.timestampMs,
                        frame.latencyMs, frame.tags.length));
                for (TurretTracker.Tag t : frame.tags)
                    b.append(String.format(us, ",%d,%.2f,%.2f,%.2f,%.2f,%.3f", t.id, t.txDeg, t.x, t.y, t.z, t.area));
                log.println(b);
            }
            if (now >= logStatusAt) {
                logStatusAt = now + 0.25;
                double[] odo = tracker.getOdometryCheck();
                log.println(String.format(us,
                        "S,%.3f,auto=%b,cell=%d,state=%s,target=%.2f,dist=%.1f,tags=%d,raw=%d,visErr=%.2f,tagH=%.1f,official=%b,"
                                + "pitch=%.0f,calibrated=%b,upright=%b,scale=%.2f,odoSign=%d,aim=%d,odoF=%.2f,odoS=%.2f,shotAngle=%.0f,camAim=%.1f,rate=%.1f,signs=%s",
                        now, tracker.isAuto(), tracker.getFirstTag(), tracker.status().replace(',', ';'), tracker.getTargetDeg(),
                        tracker.getDistanceIn(), tracker.getTagCount(), tracker.getRawTagCount(), tracker.getVisionErrorDeg(),
                        tracker.getTagHeightIn(), tracker.isOfficialGeometry(), tracker.getCameraPitchDeg(),
                        tracker.isCameraCalibrated(), tracker.isCameraUpright(), tracker.getLimelightScale(),
                        tracker.getOdomSign(), tracker.getAimDirection(), odo[0], odo[1], tracker.getShotAngleDeg(),
                        tracker.getCameraAimIn(), tracker.getTargetRateDegS(),
                        tracker.getSignNote().replace(',', ';')));
                log.flush();
            }
        }

        public void setDirectionSign(int sign) { directionSign = sign >= 0 ? 1 : -1; }
        /** Keep the AUTO's turret zero instead of the encoder count at this INIT. */
        public void setZeroTicks(int ticks) { zeroTicks = ticks; }
        public void setAuto(boolean on) { tracker.setAuto(on); }
        /** Auto-aim on; if it already was, clear a turret fault and try again. */
        public void autoOn() { tracker.setAuto(true); tracker.clearFault(); }
        public void selectCluster(boolean blue, boolean audience) { tracker.selectCluster(blue, audience); }
        public boolean isAuto() { return tracker.isAuto(); }
        public boolean isAudienceSide() { return tracker.isAudienceSide(); }
        public int getFirstTag() { return tracker.getFirstTag(); }
        public double getDistanceIn() { return tracker.getDistanceIn(); }
        public double getShotAngleDeg() { return tracker.getShotAngleDeg(); }
        public double getVisionErrorDeg() { return tracker.getVisionErrorDeg(); }
        public double getCenterXIn() { return tracker.getCenterXIn(); }
        public int getTagCount() { return tracker.getTagCount(); }
        public int getRawTagCount() { return tracker.getRawTagCount(); }
        public int getAcceptedTagId() { return tracker.getAcceptedTagId(); }
        public boolean isFrameFresh() { return tracker.isFrameFresh(); }
        public double getTagHeightIn() { return tracker.getTagHeightIn(); }
        public boolean isOfficialGeometry() { return tracker.isOfficialGeometry(); }
        public String getSignNote() { return tracker.getSignNote(); }
        /** How odometry's travel compares with what the camera saw, in words. */
        public String getOdometryNote() {
            double[] seen = tracker.getOdometryCheck(), fix = tracker.getOdometryFix();
            if (Double.isNaN(seen[0]) && Double.isNaN(seen[1])) return "not checked yet (drive a little with tags in view)";
            StringBuilder note = new StringBuilder();
            String[] names = {"forward", "sideways"};
            boolean bad = false;
            for (int i = 0; i < 2; i++) {
                if (i > 0) note.append(", ");
                if (Double.isNaN(seen[i])) { note.append(names[i]).append(" ?"); continue; }
                note.append(String.format("%s x%.2f", names[i], seen[i]));
                if (Math.abs(seen[i] - 1.0) > 0.2) bad = true;
            }
            if (!bad) return "matches the camera (" + note + ")";
            return String.format("DOES NOT MATCH THE CAMERA (%s). -1 = pod counting backwards. Using x%.1f / x%.1f",
                    note, fix[0], fix[1]);
        }

        public String getCameraNote() {
            double scale = tracker.getLimelightScale();
            return String.format("tilt %.0f deg%s, %s, 3D scale %s", tracker.getCameraPitchDeg(),
                    tracker.isCameraCalibrated() ? " (measured)" : " (configured, not measured yet)",
                    tracker.isCameraUpright() ? "upright" : "UPSIDE DOWN",
                    Double.isNaN(scale) ? "not checked yet"
                            : Math.abs(scale - 1.0) > 0.12 ? String.format("x%.2f - CHECK TAG SIZE IN THE LIMELIGHT (82.55 mm); corrected", scale)
                            : String.format("x%.2f ok", scale));
        }
        public boolean isAimed(double now) { return tracker.isAimed(now, lastAngle); }
        public String status() { return tracker.status(); }
        public double[] poseCorrection(double now) { return tracker.poseCorrection(now); }
        public double[] poseCorrectionNow(double now) { return limelight == null ? null : tracker.poseCorrectionNow(now); }
        public void poseShifted(double dx, double dy) { tracker.poseShifted(dx, dy); }
        public void relocalizeNotBefore(double t) { tracker.relocalizeNotBefore(t); }
        public double getCameraAimIn() { return tracker.getCameraAimIn(); }
        public String getRelocalizeNote(double now) {
            return USE_LIMELIGHT ? "off (the camera is aiming)" : !(RELOCALIZE_SEC > 0) ? "off (RELOCALIZE_SEC = 0)"
                    : limelight == null ? "NO LIMELIGHT FOUND - odometry alone" : tracker.getRelocalizeNote(now);
        }

        /** The angle update() read this loop (asking the encoder again is another trip to the hub). */
        public double lastAngleDeg() { return lastAngle; }

        public double angleDeg() {
            return directionSign * (motor.getCurrentPosition() - zeroTicks) / TICKS_PER_DEGREE;
        }

        /** The Limelight's latest result as plain numbers, or null if there is none / it is stale. */
        private TurretTracker.Frame readFrame(double now) {
            if (limelight == null) return null;
            LLResult result = limelight.getLatestResult();
            if (result == null || result.getStaleness() > MAX_FRAME_AGE_MS) return null;
            TurretTracker.Frame frame = new TurretTracker.Frame();
            // "ts" changes only on a new camera frame; the hub re-polls the same frame every 10 ms.
            // If this firmware does not send it (0, or never changing), fall back to when the hub
            // received the result.
            double ts = result.getTimestamp();
            if (ts != lastTs) {
                lastTs = ts;
                lastTsChange = now;
            }
            boolean ownTimestamp = ts != 0.0 && now - lastTsChange < 1.0;
            frame.timestampMs = ownTimestamp ? ts : result.getControlHubTimeStamp();
            frame.latencyMs = Math.max(0.0, result.getStaleness())
                    + Math.max(0.0, result.getCaptureLatency())
                    + Math.max(0.0, result.getTargetingLatency());
            TurretTracker.Tag[] seen = tagsOf(result);
            if (seen == null) return frame;
            frame.tags = seen;
            if (!ownTimestamp) {
                // No frame timestamp from the Limelight: the hub's own changes on every poll, so
                // one picture would be counted as many independent sightings (and re-locating
                // waits for 25 of them). Use the picture's contents to tell a new one from a repeat.
                double same = 0;
                for (TurretTracker.Tag t : frame.tags) same = 31 * same + 1000 * t.id + t.txDeg + t.x + t.y + t.z;
                frame.timestampMs = same;
            }
            return frame;
        }

        public void update(double manualStickX, Pose pose, double now, double trimRightDeg) {
            TurretTracker.ODOMETRY_ONLY = limelight == null || !USE_LIMELIGHT;
            TurretTracker.RELOCALIZE_SEC = RELOCALIZE_SEC;
            TurretTracker.CAMERA_AIM = LIMELIGHT_AIM_ASSIST;
            TurretTracker.FIELD_SIZE_IN = YessingAuto.FIELD_SIZE_IN;
            TurretTracker.AIM_DIRECTION = AUTO_AIM_DIRECTION;
            // the tracker's trim is in the camera picture's sense; ours is in the driver's
            TurretTracker.AIM_TRIM_DEG = tracker.getOdomSign() * tracker.getAimDirection() * trimRightDeg;
            TurretTracker.ODOM_SIGN = TURRET_ODOM_SIGN;
            TurretTracker.AUTO_SIGNS = AUTO_SIGNS;
            TurretTracker.ODO_FIX_FWD = ODOMETRY_FIX_FWD;
            TurretTracker.ODO_FIX_SIDE = ODOMETRY_FIX_SIDE;
            TurretTracker.KP = TURRET_P;
            TurretTracker.KI = TURRET_I;
            TurretTracker.KD = TURRET_D;
            TurretTracker.KF = TURRET_F;
            TurretTracker.KV = TURRET_KV;
            TurretTracker.STALL_BOOST_PER_SEC = TURRET_STALL_BOOST_PER_SEC;
            TurretTracker.STALL_BOOST_MAX = TURRET_STALL_BOOST_MAX;
            TurretTracker.AXIS_FWD_IN = TURRET_AXIS_OFFSET_FWD_IN;
            TurretTracker.AXIS_LEFT_IN = TURRET_AXIS_OFFSET_LEFT_IN;
            TurretTracker.CAMERA_FWD_IN = CAMERA_FWD_IN;
            TurretTracker.CAMERA_HEIGHT_IN = CAMERA_HEIGHT_IN;
            TurretTracker.CAMERA_PITCH_DEG = CAMERA_PITCH_DEG;
            TurretTracker.TAG_HEIGHT_UP_IN = TAG_HEIGHT_UP_IN;
            TurretTracker.TAG_HEIGHT_DOWN_IN = TAG_HEIGHT_DOWN_IN;
            TurretTracker.ENTRY_OFFSET_IN = ENTRY_OFFSET_IN;
            TurretTracker.AIM_DEEPER_IN = AIM_DEEPER_IN;
            TurretTracker.AUTO_CELL_SWITCH = AUTO_CELL_SWITCH;
            TurretTracker.CELL_SWITCH_SEC = CELL_SWITCH_SEC;
            TurretTracker.AUTO_SCAN = AUTO_SCAN;
            TurretTracker.SCAN_DEG_PER_SEC = SCAN_DEG_PER_SEC;

            lastAngle = angleDeg();
            boolean poseOk = pose != null;
            TurretTracker.Frame frame = readFrame(now);
            double power = tracker.update(now, lastAngle,
                    poseOk ? pose.getX() : Double.NaN,
                    poseOk ? pose.getY() : Double.NaN,
                    poseOk ? pose.getHeading() : Double.NaN,
                    manualStickX, frame);
            try {
                record(now, lastAngle, pose, manualStickX, frame, power);
            } catch (RuntimeException e) {
                log = null; // recording must never stop the robot
            }
            // The tracker's power is in the angle's sense; the motor's may be reversed.
            motor.setPower(Range.clip(power * directionSign, -1.0, 1.0));
        }

        public void stop() {
            motor.setPower(0.0);
            if (log != null) {
                log.close();
                log = null;
            }
        }
    }
}
