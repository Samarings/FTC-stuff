package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathBuilder;
import com.pedropathing.paths.PathChain;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.biobuzz.Alliance;
import org.firstinspires.ftc.teamcode.biobuzz.PoseStorage;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.TurretTracker;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Preload volley, first FLOWER, second volley, second FLOWER, third volley, park.
 * REBUILT FROM SCRATCH on 2026-11-30 at the team's request: the same points, arcs and L
 * shapes and the same step-by-step route logic, with the shooting rewritten around the
 * TeleOp's own code (the version before had fixed RPMs and switches, and its RPM was not trusted).
 *
 * <ol>
 *   <li>From START the robot drives {@link #FIRST_VOLLEY_FORWARD_IN} forward, off the wall,
 *       slowly, the wheel spinning up on the way, and fires the pre-load from there (team, 2026-12-01: against
 *       the wall the shot is not accurate, 6 in forward it is).</li>
 *   <li>First FLOWER, an L: straight ahead until level with it, spin, straight in at full
 *       power. Wait {@link #FLOWER_SEC} there, intaking.</li>
 *   <li>Straight back out of the FLOWER, then an arc to the shooting pose. Second volley.</li>
 *   <li>Second FLOWER (far wall): straight forward away from the wall, a U-turn on the spot,
 *       then across and straight into it. Wait {@link #FLOWER_2_SEC}, the shovel bobbing.</li>
 *   <li>Back to the shooting pose the way it came, in reverse (team, 2026-12-01): backward out
 *       along the run in, the U-turn back, then backward up the lane, stopping at the shooting
 *       pose as it does coming from the first FLOWER. The intake runs the whole way: backing up
 *       and stopping lets a last ball that has not gone in drop in. Third volley.</li>
 *   <li>An arc to the park pose, backing into the wall; turret back to 0 for the TeleOp.</li>
 * </ol>
 *
 * SHOOTING IS "YESSING TELEOP"'S, NOT A COPY WITH ITS OWN NUMBERS:
 * <ul>
 *   <li>RPM: {@link #teleopRpm}, the TeleOp's own lines, from the odometry distance to the
 *       opening, for all three volleys. No fixed RPMs and nothing added. (The first volley
 *       was a fixed 2315 for part of 2026-12-01; back to the table at the team's request.)</li>
 *   <li>Aim: the same {@link TurretTracker}, given the same settings the TeleOp gives it
 *       ({@link #configureTracker}), aiming by odometry alone. No Limelight.</li>
 *   <li>Flywheel loop: {@link #updateShooter}, MainTeleOp.updateShooter line for line, with
 *       the hubs read the same way (bulk caching, see init). One addition the TeleOp does not
 *       have: the power ceiling near the target, {@link #SHOOTER_SOFT_EXTRA}.</li>
 *   <li>Volley: stoppers open, then feeder + intake, as the TeleOp's Cross.</li>
 * </ul>
 * All three volleys are plain hold fire (team, 2026-12-01; the first was tap fire again for
 * a run that day). The feeder does not wait for the wheel between balls (it did for a few
 * runs that day; taken out again).
 * After each volley the driver screen keeps what the wheel was asked for and what it did.
 *
 * HIVE CHECK (team, 2026-12-01; the only thing the Limelight does, and only in this AUTO): the
 * second and third volleys go into the far CELL, which is only up once the HIVE has tipped.
 * If the first volley did not tip it, those balls are wasted. So the look is taken where the
 * second volley is fired from, while it aims (team, 2026-12-05: at the first FLOWER it was too
 * early and not reliable): the turret is on the HIVE there anyway. If the CELL the first volley
 * went into is still up, the robot goes back to the spot the first volley was fired from,
 * shoots its second volley into that CELL from there and parks (no second FLOWER). No
 * Limelight, or no clear view: the normal route.
 * WHAT THE CAMERA CAN SEE FROM THERE: the tags are under the rocker, which leans 30 deg. From
 * the second volley's spot a TIPPED HIVE shows all eight of its tags; one that has NOT tipped
 * shows none (its underside faces the audience wall, and the camera is above that plane). So
 * "not tipped" is read from the tags being gone, see {@link #HIVE_LOOK_SEC}.
 * The Limelight is never used to aim or to re-locate.
 *
 * Poses are written for RED and turned 180 deg for BLUE (INIT: gamepad 1 X = BLUE, B = RED).
 * Servo positions, motor directions, flywheel and turret gains all come from
 * {@link MainTeleOp}, so tuning them there tunes this too.
 */
@Configurable
@Autonomous(name = "Yessing auto", group = "BIOBUZZ", preselectTeleOp = "Yessing teleop")
public class YessingAuto extends OpMode {

    // ------------------------------------------------------------------ poses (RED)
    // Pedro field inches, origin at the red-wall / audience corner, +x toward the blue wall,
    // +y toward the far wall; heading in degrees, 0 = facing +x, counter-clockwise positive.
    // G402: in AUTO the robot must stay on its own half (red: x < 72).
    // Every position is where the robot's centre of ROTATION is (the point the Pinpoint
    // tracks: 6.75 in from the back face, 11.25 from the front), measured by the team with the
    // pose finder on 2026-11-30, after the pod offsets were corrected on 2026-11-29.
    /** false = this OpMode shoots where it stands but does not drive. */
    public static boolean POSES_SET = true;

    /** Start = first volley: back on the audience wall, facing the far wall. Also the TeleOp's start. */
    public static double START_X = 31.3, START_Y = 6.75, START_HEADING_DEG = 90;
    /**
     * The first volley is fired this far FORWARD of the start pose, not against the wall
     * (team, 2026-12-01). The robot sets off at START, the wheel spinning up on the way for the
     * RPM of that spot (it waited at the wall for the wheel first until 2026-12-03: the team
     * saw no reason to).
     */
    public static double FIRST_VOLLEY_FORWARD_IN = 4; // 6 until 2026-12-05; that day 8, then 4 (team)
    /** The same for the volley after a failed HIVE check. Left at 6 when the first volley went to 8, then 4 (team, 2026-12-05). */
    public static double RETRY_FORWARD_IN = 6;
    /** That first short drive is made at this fraction of full power (team, 2026-12-03: it was way too fast). The rest of the route is not slowed. */
    public static double FIRST_VOLLEY_DRIVE_POWER = 0.3;
    /** First FLOWER (red wall): straight ahead from the start until level with it, spin to this heading, straight in. */
    public static double FLOWER_X = 15.2, FLOWER_Y = 45.6, FLOWER_HEADING_DEG = 180;
    /** Full power on the last leg into a FLOWER (no slowing for the end), to knock the POLLEN out. */
    public static boolean FLOWER_FULL_SPEED = true;
    /**
     * The last leg aims this far PAST the FLOWER pose, so the robot is still at full power when
     * it makes contact. It stops when it hits. (6 was not enough for the second FLOWER: the end
     * point was still inside the field and the robot stopped there without touching it.)
     */
    public static double FLOWER_RAM_PAST_IN = 12;
    /**
     * Coming to a stop only counts as having hit a FLOWER within this distance of its pose
     * (a robot held up at the start of the run was once taken to have arrived) ...
     */
    public static double RAM_NEAR_IN = 14;
    /** ... or once it has driven this far on the run in (for when odometry has drifted). */
    public static double RAM_MIN_RUN_IN = 10;
    /**
     * Leaving the first FLOWER the robot first backs straight out this far, shovel still square
     * to it. (Setting off sideways with the shovel inside the FLOWER jammed it, 2026-11-21.)
     */
    public static double FLOWER_BACK_OUT_IN = 8;
    /** The shooting pose for volleys two and three, facing the audience wall ... */
    public static double SHOOT_X = 32.3, SHOOT_Y = 130.8, SHOOT_HEADING_DEG = -90;
    /** ... and the point the arc from the first FLOWER bends toward. */
    public static double TO_SHOOT_CONTROL_X = 14, TO_SHOOT_CONTROL_Y = 100;
    /** Park: backed against the red wall (this pose is not moved off the wall: it backs in until it touches). */
    public static double PARK_X = 6.2, PARK_Y = 114.1, PARK_HEADING_DEG = 0;
    /** The point the arc from the shooting pose to the park pose bends toward. */
    public static double TO_PARK_CONTROL_X = 20, TO_PARK_CONTROL_Y = 118;
    /**
     * Second FLOWER, on the far wall. From the shooting pose the robot drives straight FORWARD
     * (away from the far wall, no turning: the wall and this FLOWER are right behind it there)
     * to y = FLOWER_2_RUNUP_Y, makes a U-turn on the spot to this heading, then runs at the
     * FLOWER in one curve: across to this x and straight in. (91, not 90, so the U-turn goes
     * round by the red wall and the lowered shovel never points at the HIVE frame.)
     */
    public static double FLOWER_2_X = 45.8, FLOWER_2_Y = 125.8, FLOWER_2_HEADING_DEG = 91;
    /**
     * Where the U-turn is made and the run at the second FLOWER starts. The HIVE frame starts
     * at x = 46 and reaches y = 90.25; the U-turn is in the shooting pose's lane, clear of it,
     * and on the run in the robot's back (6.75 in behind the tracked point) clears the frame's
     * foot by 8 in at 105. Do not go below 100.
     */
    public static double FLOWER_2_RUNUP_Y = 105;

    // ------------------------------------------------------------------ field and robot size
    /** Wall to wall, inches (a real field: 141.5, not 144). The TeleOp and the tracker use this one. */
    public static double FIELD_SIZE_IN = 141.5;
    /** Used only to keep a pose off the walls (see reachable). */
    public static double ROBOT_HALF_LENGTH_IN = 8.0, ROBOT_HALF_WIDTH_IN = 8.0;
    /** A pose that would put part of the robot in a wall is moved in until this much is clear. */
    public static double WALL_CLEARANCE_IN = 0.5;

    // ------------------------------------------------------------------ timing
    /** How long the feeder + intake run for each volley, after the stoppers have opened (team: 2 s on 2026-11-30, 1.5 on 2026-12-01; all three). */
    public static double SHOOT_SEC = 1.5;
    // (The first volley's extra second of spin-up, FIRST_VOLLEY_SPIN_EXTRA_SEC, was taken out on
    // 2026-12-01 at the team's request: the wheel sat ABOVE the asked RPM however long it was
    // given. See FIRST_VOLLEY_NUDGE.)
    /**
     * First volley only. The TeleOp's flywheel loop holds the wheel a little ABOVE what it is
     * asked for (the team saw about 2400 on the screen for 2315): the hub reports speed in
     * steps of 43 RPM, the loop is at feedforward power on the step at the target and only
     * cuts power one step up, so the wheel parks between those two steps. Waiting does not
     * change that. So while it waits for the first volley, what the loop is ASKED for is moved,
     * this many RPM per RPM of error per second, until the wheel's AVERAGE reading sits on
     * the AUTO RPM for that distance; then it is held there for the volley. The loop itself and its gains
     * are the TeleOp's, untouched. At most FIRST_VOLLEY_NUDGE_MAX RPM either way.
     * From a model of the loop, not from the robot. 0 = no nudge.
     */
    public static double FIRST_VOLLEY_NUDGE = 2.0, FIRST_VOLLEY_NUDGE_MAX = 80;
    /**
     * Tap fire: the feeder runs this long, then rests this long, and so on, so the flywheel
     * gets back up to speed between balls. The TeleOp's G2 Circle. (No volley here uses it
     * since 2026-12-01.)
     */
    public static double TAP_ON_SEC = 0.1, TAP_OFF_SEC = 0.1;
    /**
     * As the stoppers start to open for a volley the feeder runs BACKWARD for this long (at the
     * TeleOp's feeder-out power), to take the balls' weight off them; then it is off for the
     * rest of STOPPER_OPEN_SEC, as before. AUTO only; a trial (team, 2026-12-01). 0 = no pulse.
     */
    public static double STOPPER_BACK_PULSE_SEC = 0.1;
    /** The third volley lasts this much longer than the others (was 0.5 until every volley became 2 s). */
    public static double SHOOT_3_EXTRA_SEC = 0;
    /** How long to sit at the first / second FLOWER intaking after the hit (team: 0.5, then 1.5 on 2026-11-30; 1.0 on 2026-12-01). */
    public static double FLOWER_SEC = 1.0, FLOWER_2_SEC = 1.25; // (second: +0.25 the same day)
    /**
     * Second FLOWER only: while it sits there the shovel bobs, up by this many degrees and down
     * again, each for the stroke time, for the shake time in all; then it stays down.
     * 0 degrees = no bobbing. (Taken out and brought back on 2026-11-30, both at the team's request.)
     */
    public static double SHOVEL_SHAKE_DEG = 5, SHOVEL_SHAKE_STROKE_SEC = 0.12, SHOVEL_SHAKE_SEC = 1.0;
    /** For the first FLOWER only, the shovel is held this many degrees higher than at the second. */
    public static double FLOWER_1_SHOVEL_UP_DEG = 2;
    /**
     * On a drive the intake keeps going only this long after setting off: left running with
     * balls on board it tosses the bottom one out upwards. The feeder is not affected.
     * (Not on the way back from the second FLOWER: there it runs until the shooting pose.)
     */
    public static double INTAKE_AFTER_MOVING_SEC = 0.9;
    /** Keep intake + feeder running on the way back from the first FLOWER (stoppers closed). */
    public static boolean INTAKE_ON_RETURN = true;
    /** A spin is finished within this many degrees: the run that follows straightens it out. */
    public static double TURN_TOLERANCE_DEG = 4.0;
    /** "Ready to shoot": the wheel within this many RPM of what was asked, the turret within this many degrees. */
    public static double RPM_TOLERANCE = 60, TURRET_TOLERANCE_DEG = 2.0;
    /**
     * ... and the wheel's AVERAGE speed over the last quarter second or so within this many
     * RPM. (The hub reports speed in steps of 43 RPM, so single readings hop about even on a
     * steady wheel; the average says whether it is really sitting on the asked RPM.)
     */
    public static double RPM_AVG_TOLERANCE = 25;
    /** Give up waiting and carry on after this long (seconds): the first volley's spin-up + aim, and each drive. */
    public static double READY_TIMEOUT_SEC = 4.0, DRIVE_TIMEOUT_SEC = 7.0;
    /**
     * No pauses between motions (team, 2026-11-30: "it pauses way too much").
     * A drive counts as finished this close to its end point (and facing the right way): the
     * next motion starts without waiting for the robot to settle exactly on the point.
     */
    public static double ARRIVE_IN = 2.0;
    /**
     * Every volley waits for the wheel to be STEADY (team, 2026-12-01: "wait for RPM to
     * stabilize before shots"): within RPM_TOLERANCE of the asked RPM for this long without a
     * break, with the turret on target and, after a drive, the robot stopped. One reading out
     * of tolerance starts the count again.
     */
    public static double RPM_STABLE_SEC = 0.3;
    /**
     * Volleys two and three: the wheel and turret were set for the shooting pose on the way,
     * so they are usually steady soon after the robot stops. If they never are, the volley
     * starts anyway after this long. (0.75 while a single in-tolerance reading was enough.)
     */
    public static double ARRIVED_READY_TIMEOUT_SEC = 1.5;

    /**
     * AUTO ONLY, AND ONLY VOLLEYS TWO AND THREE (team, 2026-12-01: taken out and asked for
     * again the same day, for the AUTO alone; then taken off the first volley, and put back
     * on it, and on its retry after a failed HIVE check, on 2026-12-03; off the first volley
     * again on 2026-12-05, after a day with a stronger one there). The most power the flywheel loop may ask
     * for is the feedforward + SHOOTER_SOFT_EXTRA + 1.0 for every SHOOTER_SOFT_RPM the wheel
     * is below the target. A ball's dip still gets a hard push, but the push eases off as the
     * wheel nears the target, where the TeleOp's loop is at full power until the reading
     * (about 50 ms old) says "there". From rest it is full power until about 190 RPM short.
     * The numbers come from a model of the loop, NOT from the robot.
     * SHOOTER_SOFT_EXTRA = 1 takes the limit away: the TeleOp's loop exactly.
     */
    public static double SHOOTER_SOFT_EXTRA = 0.10, SHOOTER_SOFT_RPM = 400.0;

    /**
     * HIVE check, made while aiming for the second volley, which waits for it at most this long.
     * TIPPED (normal route, at once): the other CELL is seen up in HIVE_LOOKS_MIN looks.
     * NOT TIPPED (back to the first spot): the first CELL is seen up in that many looks, or,
     * when the time is up, the camera is delivering pictures with none of our HIVE's tags in
     * them, which is what an untipped HIVE looks like from there. That second reading is only
     * believed if the same camera saw the HIVE from the first volley's spot in this run (the
     * mirror image of this view, same distance), so a camera that cannot see tags at all is
     * never taken for a HIVE that did not tip. Anything else: no clear view, normal route.
     * (2026-12-05: a HIVE held up was not noticed. Until then only "first CELL seen up"
     * counted, which cannot be seen from the second volley's spot.)
     * From a review the team brought the same day: a look is one camera PICTURE (not one
     * loop: the loop reads the same picture several times); only pictures taken with the robot
     * stopped and the turret on the HIVE count, and the time to look runs from then (never
     * settled: no check after HIVE_LOOK_SEC + ARRIVED_READY_TIMEOUT_SEC); the verdict is
     * made once and kept while the wheel comes up to speed.
     */
    public static double HIVE_LOOK_SEC = 1.0;
    public static int HIVE_LOOKS_MIN = 5;
    /**
     * false = pictures without tags never mean "not tipped" (then, from the second volley's
     * spot, nothing does: the check can only confirm a tip). The switch for the day the
     * no-tags reading sends the robot back when the HIVE had tipped.
     */
    public static boolean HIVE_NO_TAGS_IS_NOT_TIPPED = true;

    /**
     * RGB lights in the AUTO (team, 2026-12-03): they run through the colors like a gaming
     * keyboard, red to violet and back, one way in this many seconds. The two ends are servo
     * positions on the lights' 500-2500 us range (red 1100 us, violet 1900 us). The lights
     * are the TeleOp's (MainTeleOp.LED_LEFT_NAME / LED_RIGHT_NAME); a missing one is skipped.
     */
    public static double RGB_SWEEP_SEC = 2.0, RGB_FROM = 0.30, RGB_TO = 0.70;

    private enum Step { TO_SHOOT_1, AIM_1, SHOOT_1, TO_FLOWER, TURN_FLOWER, INTO_FLOWER, AT_FLOWER, TO_SHOOT, AIM_2, SHOOT_2,
        TO_FLOWER_2, TURN_FLOWER_2, INTO_FLOWER_2, AT_FLOWER_2, BACK_OUT_2, TURN_SHOOT_3, TO_SHOOT_3, AIM_3, SHOOT_3, TO_PARK, DONE,
        TO_RETRY, AIM_RETRY, SHOOT_RETRY } // the first volley again, when the HIVE did not tip

    private Follower follower;
    private DcMotorEx shooter, turret;
    private DcMotor feeder, intake;
    private Servo shovelRight, shovelLeft, rightStop, leftStop, ledLeft, ledRight;
    private final TurretTracker turretControl = new TurretTracker();
    private int turretZeroTicks, turretSign = 1;

    private boolean blue = false;
    private Step step = Step.TO_SHOOT_1;
    private double fullDrivePower = 1.0; // the follower's power limit, put back after the slow first drive
    private double stepStart = 0, lastSec = 0, readySince = Double.NaN, stillSince = Double.NaN;
    private double stepX = 0, stepY = 0; // where the robot was when the step began
    private Pose start, shoot1, flower, shoot, flower2, park, corner, uTurn, retry;
    private Limelight3A limelight; // only for the HIVE check; null = not found, the normal route
    private final int[] hiveLooks = new int[4]; // HIVE check, loops since AIM_2 began, by what hiveLook() said
    private int hiveSeenAtStart = 0; // pictures at the first volley's spot in which the camera saw the first CELL up
    private int hiveVerdict = 0;     // AIM_2, made once: 0 still looking, 1 tipped, 2 not tipped, 3 no clear view
    private double hiveLookStart = Double.NaN; // AIM_2: when the robot and turret were first settled
    private LLResult lastHiveResult; // the picture hiveLook() counted last, and its own timestamp
    private double lastHiveTs = 0;
    private boolean retried = false;
    private String tipNote = "not looked yet";
    private Pose driveTarget; // where the drive in progress ends; null = no early finish (turns, the FLOWER runs, park)
    private PathChain toFlower, intoFlower, toShoot, toFlower2, intoFlower2, outOfFlower2, backToShoot, toPark, toRetry, toParkRetry, toShoot1;
    /** Notes on poses that had to be moved off a wall, for the driver screen. */
    private final StringBuilder moved = new StringBuilder();

    // ---- shooting: what is being aimed at
    private boolean shooterOn = false;   // the flywheel runs from START until the last volley is done
    private boolean firstCell = true;    // the first volley's CELL (red: audience, blue: far), or the other one
    private boolean following = false;   // true: the turret follows the opening and the RPM the real distance
    private double plannedDistIn = Double.NaN; // not following: the distance from the pose it is driving to

    // ---- flywheel loop state (MainTeleOp.updateShooter)
    private double shooterTarget = 0, shooterMeasured = 0, shooterPower = 0, shooterAvg = 0; // (Avg: for "steady" and the nudge, not the loop)
    private double shooterWanted = 0, rpmNudge = 0; // what the wheel should do; shooterTarget = what the loop is asked for (first volley: + rpmNudge)
    private double shooterIntegral = 0, lastShooterError = 0, kickUntil = -1;

    // ---- what each volley did, kept on the driver screen
    private final double[] askedRpm = {Double.NaN, Double.NaN, Double.NaN}, rpmAtFeed = {Double.NaN, Double.NaN, Double.NaN},
            lowestRpm = {Double.NaN, Double.NaN, Double.NaN}, volleyDistIn = {Double.NaN, Double.NaN, Double.NaN},
            highestRpm = {Double.NaN, Double.NaN, Double.NaN}, aimSec = {Double.NaN, Double.NaN, Double.NaN};
    private final boolean[] firedSteady = new boolean[3];

    // ================================================================== INIT

    @Override
    public void init() {
        // As the TeleOp: one read per hub per loop for the encoders, not one per call.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        follower = Constants.createFollower(hardwareMap);
        shooter = hardwareMap.get(DcMotorEx.class, MainTeleOp.SHOOTER_NAME);
        feeder = hardwareMap.get(DcMotor.class, MainTeleOp.FEEDER_NAME);
        intake = hardwareMap.get(DcMotor.class, MainTeleOp.INTAKE_NAME);
        turret = hardwareMap.get(DcMotorEx.class, MainTeleOp.TURRET_NAME);
        ledLeft = MainTeleOp.led(hardwareMap, MainTeleOp.LED_LEFT_NAME); // (not driven until START)
        ledRight = MainTeleOp.led(hardwareMap, MainTeleOp.LED_RIGHT_NAME);
        shovelRight = hardwareMap.get(Servo.class, MainTeleOp.SHOVEL_RIGHT_NAME);
        shovelLeft = hardwareMap.get(Servo.class, MainTeleOp.SHOVEL_LEFT_NAME);
        rightStop = hardwareMap.get(Servo.class, MainTeleOp.STOP_RIGHT_NAME);
        leftStop = hardwareMap.get(Servo.class, MainTeleOp.STOP_LEFT_NAME);
        // As in the TeleOp: never reversed in software, the calibrated positions carry the mirroring.
        shovelRight.setDirection(Servo.Direction.FORWARD);
        shovelLeft.setDirection(Servo.Direction.FORWARD);
        rightStop.setDirection(Servo.Direction.FORWARD);
        leftStop.setDirection(Servo.Direction.FORWARD);

        shooter.setDirection(MainTeleOp.SHOOTER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        feeder.setDirection(MainTeleOp.FEEDER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intake.setDirection(MainTeleOp.INTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // Wherever the turret sits now is 0: start it in the forward, cables-untwisted position.
        turretZeroTicks = turret.getCurrentPosition();
        turretSign = MainTeleOp.TURRET_ENCODER_SIGN >= 0 ? 1 : -1;

        // Same starting positions as the TeleOp's INIT: shovel raised, stoppers closed. Nothing moves (G304.H).
        setShovel(0.0);
        setStoppersOpen(false);
        shooter.setPower(0);
        feeder.setPower(0);
        intake.setPower(0);
        turret.setPower(0);
        try {
            limelight = hardwareMap.get(Limelight3A.class, MainTeleOp.LIMELIGHT_NAME);
            limelight.pipelineSwitch(0);
            limelight.start();
        } catch (RuntimeException e) {
            limelight = null; // not in the configuration, or not answering: no HIVE check
        }
        telemetry.addLine("INIT: G1 X = BLUE, B = RED. Turret must be at its forward home now.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) blue = true;
        if (gamepad1.b) blue = false;
        telemetry.addData("Alliance", blue ? "BLUE" : "RED");
        telemetry.addData("HIVE check", limelight == null ? "NO LIMELIGHT FOUND: normal route, no check" : "on (Limelight)");
        // Before START: the RPM each volley will ask for, worked out exactly as it will be in the run.
        double d1 = toOpening(firstVolleyPose(), true)[1];
        double d2 = toOpening(forAlliance(SHOOT_X, SHOOT_Y, SHOOT_HEADING_DEG), false)[1];
        telemetry.addData("AUTO RPM (the TeleOp's)", "volley 1: %.0f at %.1f in   volleys 2, 3: %.0f at %.1f in",
                teleopRpm(d1), d1, teleopRpm(d2), d2);
        if (!POSES_SET) telemetry.addLine("POSES_SET is false: this AUTO will not drive.");
        else if (Math.max(Math.max(START_X, FLOWER_X), Math.max(Math.max(SHOOT_X, PARK_X), FLOWER_2_X)) > 72)
            telemetry.addLine("WARNING: a RED pose has x > 72 (other half of the field, G402)");
        telemetry.update();
    }

    // ================================================================== poses and paths

    /** A pose on our alliance's side: red as written, blue turned 180 deg about the field center. */
    private Pose forAlliance(double x, double y, double headingDeg) {
        return blue ? new Pose(FIELD_SIZE_IN - x, FIELD_SIZE_IN - y, Math.toRadians(headingDeg + 180))
                : new Pose(x, y, Math.toRadians(headingDeg));
    }

    /** The same, kept far enough from the walls for the whole robot to fit at that heading. */
    private Pose reachable(String name, double x, double y, double headingDeg) {
        double h = Math.toRadians(headingDeg), c = Math.abs(Math.cos(h)), s = Math.abs(Math.sin(h));
        double needX = c * ROBOT_HALF_LENGTH_IN + s * ROBOT_HALF_WIDTH_IN + WALL_CLEARANCE_IN;
        double needY = s * ROBOT_HALF_LENGTH_IN + c * ROBOT_HALF_WIDTH_IN + WALL_CLEARANCE_IN;
        double fx = Range.clip(x, needX, FIELD_SIZE_IN - needX), fy = Range.clip(y, needY, FIELD_SIZE_IN - needY);
        if (Math.abs(fx - x) > 0.05 || Math.abs(fy - y) > 0.05)
            moved.append(String.format("%s (%.1f, %.1f) is in a wall -> (%.1f, %.1f). ", name, x, y, fx, fy));
        return forAlliance(fx, fy, headingDeg);
    }

    /** A pose's x / y as it would be written for red. */
    private double redX(Pose p) { return blue ? FIELD_SIZE_IN - p.getX() : p.getX(); }
    private double redY(Pose p) { return blue ? FIELD_SIZE_IN - p.getY() : p.getY(); }

    /** Where the first volley is fired from: FIRST_VOLLEY_FORWARD_IN ahead of the start pose, the way the robot faces. */
    private Pose firstVolleyPose() {
        return aheadOfStart(FIRST_VOLLEY_FORWARD_IN);
    }

    private Pose aheadOfStart(double in) {
        double h = Math.toRadians(START_HEADING_DEG);
        return forAlliance(START_X + in * Math.cos(h), START_Y + in * Math.sin(h), START_HEADING_DEG);
    }

    private void buildPaths() {
        double ram = FLOWER_FULL_SPEED ? FLOWER_RAM_PAST_IN : 0;

        // ---- first FLOWER, an L: straight ahead until level with it, (spin,) straight in.
        corner = forAlliance(START_X, redY(flower), START_HEADING_DEG);
        toShoot1 = follower.pathBuilder()
                .addPath(new BezierLine(start, shoot1))
                .setConstantHeadingInterpolation(start.getHeading())
                .build();
        toFlower = follower.pathBuilder()
                .addPath(new BezierLine(shoot1, corner))
                .setConstantHeadingInterpolation(start.getHeading())
                .build();
        double legX = redX(flower) - START_X; // which way the run in goes along x (red)
        Pose ramEnd = forAlliance(redX(flower) + Math.signum(legX) * ram, redY(flower), FLOWER_HEADING_DEG);
        PathBuilder in = follower.pathBuilder()
                .addPath(new BezierLine(corner, ramEnd))
                .setConstantHeadingInterpolation(flower.getHeading());
        if (FLOWER_FULL_SPEED) in.setNoDeceleration();
        intoFlower = in.build();

        // ---- to the shooting pose: straight back out of the FLOWER, then an arc, turning on the way.
        Pose backOut = forAlliance(redX(flower) - Math.signum(legX) * FLOWER_BACK_OUT_IN, redY(flower), FLOWER_HEADING_DEG);
        toShoot = follower.pathBuilder()
                .addPath(new BezierLine(flower, backOut))
                .setConstantHeadingInterpolation(flower.getHeading())
                .addPath(new BezierCurve(backOut, forAlliance(TO_SHOOT_CONTROL_X, TO_SHOOT_CONTROL_Y, 0), shoot))
                .setLinearHeadingInterpolation(flower.getHeading(), shoot.getHeading())
                .build();

        // ---- only when the HIVE check says the first volley did not tip it: from the shooting
        // pose straight to the spot the first volley was fired from, turning on the way ...
        // The half turn is made in two quarters, by way of facing the red wall: -90 to 90 is
        // exactly half a turn, and the other way round the front corner (14.4 in from the
        // tracked point) would swing into the HIVE frame at x = 46. First quarter before the frame.
        Pose turn = forAlliance(redX(shoot), FLOWER_2_RUNUP_Y, 180);
        toRetry = follower.pathBuilder()
                .addPath(new BezierLine(shoot, turn))
                .setLinearHeadingInterpolation(shoot.getHeading(), turn.getHeading())
                .addPath(new BezierLine(turn, retry))
                .setLinearHeadingInterpolation(turn.getHeading(), retry.getHeading(), 0.8)
                .build();
        // ... and from there to the park pose: up the same lane, then in to the wall.
        toParkRetry = follower.pathBuilder()
                .addPath(new BezierCurve(retry, forAlliance(START_X, PARK_Y, 0), park))
                .setLinearHeadingInterpolation(retry.getHeading(), park.getHeading(), 0.8)
                .build();

        // ---- second FLOWER: forward down the shooting pose's lane, (U-turn,) one curve across and in.
        uTurn = forAlliance(redX(shoot), FLOWER_2_RUNUP_Y, SHOOT_HEADING_DEG);
        toFlower2 = follower.pathBuilder()
                .addPath(new BezierLine(shoot, uTurn))
                .setConstantHeadingInterpolation(shoot.getHeading())
                .build();
        Pose ramEnd2 = forAlliance(redX(flower2), redY(flower2) + Math.signum(redY(flower2) - FLOWER_2_RUNUP_Y) * ram, FLOWER_2_HEADING_DEG);
        PathBuilder in2 = follower.pathBuilder()
                .addPath(new BezierCurve(uTurn, forAlliance(redX(flower2), FLOWER_2_RUNUP_Y, 0), ramEnd2))
                .setConstantHeadingInterpolation(flower2.getHeading());
        if (FLOWER_FULL_SPEED) in2.setNoDeceleration();
        intoFlower2 = in2.build();

        // ---- back to the shooting pose: the way it came, in reverse. Backward along the run in
        // to the U-turn point, (the U-turn back,) backward up the lane, slowing for the end as
        // the drive from the first FLOWER does.
        outOfFlower2 = follower.pathBuilder()
                .addPath(new BezierCurve(flower2, forAlliance(redX(flower2), FLOWER_2_RUNUP_Y, 0), uTurn))
                .setConstantHeadingInterpolation(flower2.getHeading())
                .build();
        backToShoot = follower.pathBuilder()
                .addPath(new BezierLine(uTurn, shoot))
                .setConstantHeadingInterpolation(shoot.getHeading())
                .build();

        // ---- park: an arc, turned before the wall is in a corner's reach.
        toPark = follower.pathBuilder()
                .addPath(new BezierCurve(shoot, forAlliance(TO_PARK_CONTROL_X, TO_PARK_CONTROL_Y, 0), park))
                .setLinearHeadingInterpolation(shoot.getHeading(), park.getHeading(), 0.8)
                .build();
    }

    // ================================================================== START

    @Override
    public void start() {
        moved.setLength(0);
        start = forAlliance(START_X, START_Y, START_HEADING_DEG); // where the robot really is: never moved
        flower = reachable("FLOWER", FLOWER_X, FLOWER_Y, FLOWER_HEADING_DEG);
        shoot = reachable("SHOOT", SHOOT_X, SHOOT_Y, SHOOT_HEADING_DEG);
        flower2 = reachable("FLOWER 2", FLOWER_2_X, FLOWER_2_Y, FLOWER_2_HEADING_DEG);
        park = forAlliance(PARK_X, PARK_Y, PARK_HEADING_DEG); // meant to end against the wall
        shoot1 = firstVolleyPose();
        retry = aheadOfStart(RETRY_FORWARD_IN); // HIVE check: back near the first volley's spot
        follower.setStartingPose(start);
        if (POSES_SET) buildPaths();
        configureTracker();
        turretControl.setAuto(true);
        shooterOn = true;
        lastSec = getRuntime();
        enter(Step.TO_SHOOT_1);
    }

    // ================================================================== shooting, the TeleOp's way

    /**
     * Everything "Yessing teleop" gives the tracker each loop (MainTeleOp's turret update), for
     * aiming by odometry alone: no Limelight, so no re-locating and no camera aim.
     */
    private void configureTracker() {
        TurretTracker.ODOMETRY_ONLY = true;
        TurretTracker.RELOCALIZE_SEC = 0;
        TurretTracker.CAMERA_AIM = false;
        TurretTracker.FIELD_SIZE_IN = FIELD_SIZE_IN;
        TurretTracker.AIM_DIRECTION = MainTeleOp.AUTO_AIM_DIRECTION;
        // the tracker's trim is in the camera picture's sense; the TeleOp's is in the driver's
        TurretTracker.AIM_TRIM_DEG = turretControl.getOdomSign() * turretControl.getAimDirection() * MainTeleOp.AIM_TRIM_RIGHT_DEG;
        TurretTracker.ODOM_SIGN = MainTeleOp.TURRET_ODOM_SIGN;
        TurretTracker.AUTO_SIGNS = MainTeleOp.AUTO_SIGNS;
        TurretTracker.ODO_FIX_FWD = MainTeleOp.ODOMETRY_FIX_FWD;
        TurretTracker.ODO_FIX_SIDE = MainTeleOp.ODOMETRY_FIX_SIDE;
        TurretTracker.KP = MainTeleOp.TURRET_P;
        TurretTracker.KI = MainTeleOp.TURRET_I;
        TurretTracker.KD = MainTeleOp.TURRET_D;
        TurretTracker.KF = MainTeleOp.TURRET_F;
        TurretTracker.KV = MainTeleOp.TURRET_KV;
        TurretTracker.STALL_BOOST_PER_SEC = MainTeleOp.TURRET_STALL_BOOST_PER_SEC;
        TurretTracker.STALL_BOOST_MAX = MainTeleOp.TURRET_STALL_BOOST_MAX;
        TurretTracker.AXIS_FWD_IN = MainTeleOp.TURRET_AXIS_OFFSET_FWD_IN;
        TurretTracker.AXIS_LEFT_IN = MainTeleOp.TURRET_AXIS_OFFSET_LEFT_IN;
        TurretTracker.AIM_DEEPER_IN = MainTeleOp.AIM_DEEPER_IN;
        // The camera's place and the tag heights, for the HIVE check only (TurretTracker.upCell).
        TurretTracker.CAMERA_HEIGHT_IN = MainTeleOp.CAMERA_HEIGHT_IN;
        TurretTracker.CAMERA_PITCH_DEG = MainTeleOp.CAMERA_PITCH_DEG;
        TurretTracker.TAG_HEIGHT_UP_IN = MainTeleOp.TAG_HEIGHT_UP_IN;
        TurretTracker.TAG_HEIGHT_DOWN_IN = MainTeleOp.TAG_HEIGHT_DOWN_IN;
    }

    /**
     * The flywheel RPM "Yessing teleop" asks for at this distance to the opening: its own
     * lines (MainTeleOp.loop, AUTO RPM), with nothing added and nothing fixed.
     */
    private static double teleopRpm(double distanceIn) {
        double dist = distanceIn + MainTeleOp.DISTANCE_TRIM_IN;
        double rpm = Double.isFinite(dist) && dist > 0 ? MainTeleOp.calculateAutoRpm(dist) : MainTeleOp.RPM_REFERENCE;
        if (!Double.isFinite(rpm)) rpm = MainTeleOp.RPM_REFERENCE;
        return Range.clip(rpm, 0, MainTeleOp.SHOOTER_MAX_RPM);
    }

    /** MainTeleOp.updateShooter, line for line, plus SHOOTER_SOFT_EXTRA (the TeleOp's idle is off here: the wheel is on or stopped). */
    private void updateShooter(double now, double dt) {
        double ticksPerSec = shooter.getVelocity(); // read once: a second read is a second trip to the hub
        shooterMeasured = ticksPerSec * 60.0 / MainTeleOp.SHOOTER_TICKS_PER_REV;
        shooterAvg += Range.clip(dt / 0.25, 0, 1) * (shooterMeasured - shooterAvg);
        if (shooterOn && shooterTarget > 0) {
            if (kickUntil < 0) {
                kickUntil = now + MainTeleOp.SHOOTER_KICK_SEC;
                shooterIntegral = 0;
                lastShooterError = 0;
            }
            double ticksTarget = shooterTarget * MainTeleOp.SHOOTER_TICKS_PER_REV / 60.0;
            double err = ticksTarget - ticksPerSec;
            if (now < kickUntil) shooterPower = 1.0;
            else {
                double p = MainTeleOp.SHOOTER_F * ticksTarget + MainTeleOp.SHOOTER_P * err
                        + MainTeleOp.SHOOTER_D * (err - lastShooterError) / dt;
                shooterIntegral = Range.clip(shooterIntegral + err * dt, -5000, 5000);
                // The AUTO's power ceiling. NOT on the first volley: the TeleOp's loop exactly there
                // (team, 2026-12-05; it has been on and off that volley before, see SHOOTER_SOFT_EXTRA).
                double max = firstCell && !retried ? 1 : Range.clip(MainTeleOp.SHOOTER_F * ticksTarget + SHOOTER_SOFT_EXTRA
                        + Math.max(0.0, shooterTarget - shooterMeasured) / Math.max(1.0, SHOOTER_SOFT_RPM), 0, 1);
                shooterPower = Range.clip(p + MainTeleOp.SHOOTER_I * shooterIntegral, 0, max);
            }
            lastShooterError = err;
            // No speed reading (dead encoder, or a ball holding the wheel): no blind full-power
            // loop, but not off either: feedforward alone runs the wheel near the target until
            // the reading returns. (Off never came back, in the TeleOp and in this AUTO.)
            if (now >= kickUntil && shooterPower > 0.6 && shooterMeasured < 150)
                shooterPower = Range.clip(MainTeleOp.SHOOTER_F * ticksTarget, 0, 1);
        } else {
            kickUntil = -1;
            shooterIntegral = 0;
            lastShooterError = 0;
            shooterPower = 0;
        }
        shooter.setPower(shooterPower);
    }

    /** Encoder degrees for "this many degrees counter-clockwise, seen from above": the tracker's own sign rule. */
    private double turretCcw(double ccwDeg) {
        int ccwIsPositive = MainTeleOp.TURRET_ODOM_SIGN != 0 ? MainTeleOp.TURRET_ODOM_SIGN : MainTeleOp.AUTO_AIM_DIRECTION;
        return (ccwIsPositive >= 0 ? 1 : -1) * ccwDeg;
    }

    /**
     * From the turret pivot of a robot at this pose to the opening of the first volley's CELL
     * (red: audience, blue: far) or the other one: {turret angle, degrees counter-clockwise
     * from the robot's front; distance, inches}. The tracker's own geometry (HIVE_X_RED_IN and
     * OPENING_FROM_PIVOT_IN on this field), so both give the same numbers standing on the pose.
     */
    private double[] toOpening(Pose from, boolean first) {
        Pose to = forAlliance(TurretTracker.HIVE_X_RED_IN + 0.5 * (FIELD_SIZE_IN - 144.0),
                0.5 * FIELD_SIZE_IN + (first ? -1 : 1) * TurretTracker.OPENING_FROM_PIVOT_IN, 0);
        double h = from.getHeading(), back = MainTeleOp.TURRET_AXIS_OFFSET_FWD_IN;
        double dx = to.getX() - (from.getX() + back * Math.cos(h)), dy = to.getY() - (from.getY() + back * Math.sin(h));
        double rad = Math.atan2(dy, dx) - h;
        return new double[]{Math.toDegrees(Math.atan2(Math.sin(rad), Math.cos(rad))), Math.hypot(dx, dy)};
    }

    /**
     * Aim for a volley from this pose. There already (follow = true): the turret follows the
     * opening by odometry and the RPM follows the real distance, exactly as in the TeleOp.
     * On the way there: the turret is held at the angle that pose will need and the wheel at
     * its RPM, so both are ready on arrival.
     */
    private void aim(boolean first, Pose from, boolean follow) {
        firstCell = first;
        following = follow;
        double[] to = toOpening(from, first);
        plannedDistIn = to[1];
        turretControl.selectCluster(blue, first != blue);
        turretControl.holdAngle(follow ? Double.NaN : turretCcw(to[0]));
    }

    // ================================================================== the steps

    private static boolean intakeOn(Step s, double inStep) {
        switch (s) {
            case SHOOT_1: case SHOOT_2: case SHOOT_3: case SHOOT_RETRY:
            case INTO_FLOWER: case AT_FLOWER: case INTO_FLOWER_2: case AT_FLOWER_2:
            case BACK_OUT_2: case TURN_SHOOT_3: case TO_SHOOT_3: // all the way back from the second FLOWER
                return true;
            case TO_FLOWER: case TO_SHOOT: case TO_FLOWER_2: case TO_PARK: case TO_RETRY:
                return inStep < INTAKE_AFTER_MOVING_SEC;
            default:
                return false; // aiming, spinning, parked
        }
    }

    private static boolean facing(Pose now, Pose want) {
        double off = Math.toDegrees(Math.atan2(Math.sin(now.getHeading() - want.getHeading()),
                Math.cos(now.getHeading() - want.getHeading())));
        return Math.abs(off) < TURN_TOLERANCE_DEG;
    }

    /**
     * One look at our HIVE: 0 = the first volley's CELL is up, 1 = the other CELL is up (tipped),
     * 2 = a fresh picture with none of our HIVE's tags in it, 3 = its tags, but no clear word,
     * -1 = no fresh picture (or no Limelight), or a picture that has already had its say.
     */
    private int hiveLook() {
        if (limelight == null) return -1;
        try {
            LLResult result = limelight.getLatestResult();
            if (result == null || result.getStaleness() > 350) return -1; // an old picture
            // One picture, one look. "ts" changes only on a new camera frame; a firmware that
            // does not send it (0) is counted by the hub's polls instead.
            double ts = result.getTimestamp();
            if (ts != 0 ? ts == lastHiveTs : result == lastHiveResult) return -1;
            lastHiveTs = ts;
            lastHiveResult = result;
            TurretTracker.Tag[] tags = MainTeleOp.tagsOf(result);
            if (tags == null) return -1;
            // Counted from the raw list: a tag whose pose could not be read is still a tag in view.
            int ours = 0;
            for (com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult f : result.getFiducialResults())
                if (f.getFiducialId() >= (blue ? 38 : 30) && f.getFiducialId() <= (blue ? 45 : 37)) ours++;
            if (ours == 0) return 2;
            // Which way up the camera is: the tracker's own rule (TurretTracker.syncConfig).
            boolean upright = MainTeleOp.TURRET_ODOM_SIGN == 0 || MainTeleOp.AUTO_AIM_DIRECTION * MainTeleOp.TURRET_ODOM_SIGN > 0;
            int up = TurretTracker.upCell(tags, blue, upright);
            return up < 0 ? 3 : up == (blue ? 1 : 0) ? 0 : 1;
        } catch (RuntimeException e) {
            return -1; // the camera must never stop the AUTO
        }
    }

    private void enter(Step next) {
        step = next;
        stepStart = getRuntime();
        stepX = follower.getPose().getX();
        stepY = follower.getPose().getY();
        readySince = Double.NaN;
        stillSince = Double.NaN;
        driveTarget = next == Step.TO_FLOWER ? corner : next == Step.TO_SHOOT || next == Step.TO_SHOOT_3 ? shoot
                : next == Step.TO_FLOWER_2 ? uTurn : next == Step.TO_RETRY ? retry : next == Step.TO_SHOOT_1 ? shoot1
                : next == Step.BACK_OUT_2 ? new Pose(uTurn.getX(), uTurn.getY(), flower2.getHeading()) : null;
        switch (next) {
            case TO_SHOOT_1:
                aim(true, shoot1, false); // wheel and turret set for the spot it will shoot from, on the way there
                setFeed(0, 0, false);
                if (POSES_SET) {
                    fullDrivePower = follower.getMaxPowerScaling();
                    follower.followPath(toShoot1, FIRST_VOLLEY_DRIVE_POWER, true); // slowly (this limit stays until it is put back)
                }
                break;
            case AIM_1:
                aim(true, shoot1, true);
                setFeed(0, 0, false);
                break;
            case SHOOT_1:
            case SHOOT_2:
            case SHOOT_3:
            case SHOOT_RETRY:
                setFeed(0, 0, true); // the TeleOp's Cross: stoppers first, loop() starts the feed STOPPER_OPEN_SEC later
                break;
            case TO_FLOWER:
                follower.setMaxPowerScaling(fullDrivePower); // the slow first drive is over
                aim(true, shoot1, false); // stop following: the turret stays where the volley was aimed
                setShovel(shovelDown() - FLOWER_1_SHOVEL_UP_DEG);
                setFeed(1.0, 1.0, false);
                if (POSES_SET) follower.followPath(toFlower, true);
                break;
            case TURN_FLOWER:
                if (POSES_SET) follower.turnTo(flower.getHeading());
                break;
            case INTO_FLOWER:
                if (POSES_SET) follower.followPath(intoFlower, true);
                break;
            case TO_RETRY:
                retried = true;
                aim(true, retry, false); // the first volley's CELL again, turret and wheel set on the way
                setFeed(INTAKE_ON_RETURN ? 1.0 : 0.0, INTAKE_ON_RETURN ? 1.0 : 0.0, false);
                if (POSES_SET) follower.followPath(toRetry, true);
                break;
            case AIM_RETRY:
                aim(true, retry, true);
                setFeed(0, 0, false);
                break;
            case AT_FLOWER:
                setFeed(1.0, 1.0, false);
                break;
            case TO_SHOOT:
                aim(false, shoot, false); // turned and up to speed by the time it arrives
                setFeed(INTAKE_ON_RETURN ? 1.0 : 0.0, INTAKE_ON_RETURN ? 1.0 : 0.0, false);
                if (POSES_SET) follower.followPath(toShoot, true);
                break;
            case AIM_2:
                java.util.Arrays.fill(hiveLooks, 0); // HIVE check: the tally starts here, the turret (and the camera on it) on the HIVE
                hiveVerdict = 0;
                hiveLookStart = Double.NaN;
                // falls through
            case AIM_3:
                aim(false, shoot, true);
                // Feeder off before the volley, as in the TeleOp before Cross is pressed and as
                // before the first volley here (team, 2026-12-01: "make the auto and teleop
                // shooting identical"). It used to keep pushing the balls against the stoppers.
                setFeed(0, 0, false);
                break;
            case TO_FLOWER_2:
                aim(false, shoot, false); // stop following: it comes back to this pose for the third volley
                setShovel(shovelDown());
                setFeed(1.0, 1.0, false);
                if (POSES_SET) follower.followPath(toFlower2, true);
                break;
            case TURN_FLOWER_2:
                if (POSES_SET) follower.turnTo(flower2.getHeading());
                break;
            case INTO_FLOWER_2:
                if (POSES_SET) follower.followPath(intoFlower2, true);
                break;
            case AT_FLOWER_2:
                setFeed(1.0, 1.0, false); // intake only: all shooting is from the shooting pose
                break;
            case BACK_OUT_2:
                // (turret and flywheel are still set for the shooting pose)
                setShovel(shovelDown()); // wherever the bobbing left it
                if (POSES_SET) follower.followPath(outOfFlower2, true);
                break;
            case TURN_SHOOT_3:
                if (POSES_SET) follower.turnTo(shoot.getHeading());
                break;
            case TO_SHOOT_3:
                if (POSES_SET) follower.followPath(backToShoot, true);
                break;
            case TO_PARK:
                setFeed(1.0, 1.0, false); // intake + feeder never stop once the first volley has started
                shooterOn = false;
                following = false;
                turretControl.holdAngle(0); // the TeleOp takes its turret zero wherever it finds it
                // From the start pose there is no FLOWER to lift into, and lowered the shovel would swing toward the HIVE on the turn.
                if (retried) setShovel(0.0);
                if (POSES_SET) follower.followPath(retried ? toParkRetry : toPark, true);
                break;
            case DONE:
                setShovel(0.0); // only once parked: any earlier it lifts into the FLOWER
                setFeed(0, 0, false); // parked and finished: nothing runs
                shooterOn = false;
                break;
        }
    }

    @Override
    public void loop() {
        double now = getRuntime(), dt = Range.clip(now - lastSec, 0.005, 0.1);
        lastSec = now;
        follower.update();
        Pose pose = follower.getPose();
        // The TeleOp carries on from this pose and this turret zero.
        PoseStorage.save(pose, blue ? Alliance.BLUE : Alliance.RED, null, 0);
        PoseStorage.turretHomeTicks = turretZeroTicks;

        // ---- turret: the TeleOp's tracker, with the TeleOp's settings
        configureTracker();
        double angle = turretSign * (turret.getCurrentPosition() - turretZeroTicks) / MainTeleOp.TURRET_TICKS_PER_DEGREE;
        double turretPower = turretControl.update(now, angle, pose.getX(), pose.getY(), pose.getHeading(), 0, null);
        turret.setPower(Range.clip(turretPower * turretSign, -1, 1));

        // ---- flywheel: the TeleOp's AUTO RPM for the distance to the opening. Following: the
        // tracker's own distance from where the robot really is (what the TeleOp's "Distance"
        // line shows). Driving to a shooting pose: the distance from that pose.
        double dist = following ? turretControl.getDistanceIn() : plannedDistIn;
        boolean firstVolley = firstCell && !retried;
        shooterWanted = shooterOn ? teleopRpm(dist) : 0;
        // First volley, while it waits (see FIRST_VOLLEY_NUDGE): once up to speed, move what the
        // loop is asked for until the average sits on the wanted RPM. Held from then on.
        if (firstVolley && step.compareTo(Step.AIM_1) <= 0 && kickUntil > 0 && now >= kickUntil && Math.abs(shooterWanted - shooterAvg) < 150)
            rpmNudge = Range.clip(rpmNudge + FIRST_VOLLEY_NUDGE * (shooterWanted - shooterAvg) * dt, -FIRST_VOLLEY_NUDGE_MAX, FIRST_VOLLEY_NUDGE_MAX);
        shooterTarget = !shooterOn ? 0 : shooterWanted + (firstVolley ? rpmNudge : 0);
        updateShooter(now, dt);

        double inStep = now - stepStart;
        // Stopped moving = arrived (or as close as it will get). Pedro alone waits for an exact end
        // point and heading, and a robot that stalled a degree short sat out the whole timeout.
        boolean moving = follower.getVelocity().getMagnitude() > 2.5
                || Math.abs(Math.toDegrees(follower.getAngularVelocity())) > 8.0;
        if (moving) stillSince = Double.NaN;
        else if (Double.isNaN(stillSince)) stillSince = now;
        boolean settled = inStep > 0.4 && !Double.isNaN(stillSince) && now - stillSince > 0.15;
        boolean arrived = driveTarget != null && facing(pose, driveTarget)
                && Math.hypot(pose.getX() - driveTarget.getX(), pose.getY() - driveTarget.getY()) < ARRIVE_IN;
        boolean driveDone = !POSES_SET || !follower.isBusy() || settled || arrived || inStep > DRIVE_TIMEOUT_SEC;

        // ---- volleys: the stoppers open on entering the step, the feed starts once they are clear
        boolean shooting = step == Step.SHOOT_1 || step == Step.SHOOT_2 || step == Step.SHOOT_3 || step == Step.SHOOT_RETRY;
        double feedFor = inStep - MainTeleOp.STOPPER_OPEN_SEC; // how long the feed has been on
        intake.setPower(intakeOn(step, inStep) && !(shooting && feedFor < 0) ? 1.0 : 0.0);
        if (shooting) {
            int v = step == Step.SHOOT_1 ? 0 : step == Step.SHOOT_2 || step == Step.SHOOT_RETRY ? 1 : 2; // (the retry is the second volley fired)
            // stoppers opening: a short pull back, then off; once they are clear, hold fire (no taps, no waiting for the wheel)
            feeder.setPower(feedFor >= 0 ? 1.0 : inStep < STOPPER_BACK_PULSE_SEC ? -MainTeleOp.EJECT_POWER : 0.0);
            if (feedFor >= 0) { // for the driver screen: what the wheel was asked for and what it did
                if (Double.isNaN(rpmAtFeed[v])) {
                    askedRpm[v] = shooterWanted;
                    volleyDistIn[v] = dist;
                    rpmAtFeed[v] = shooterMeasured;
                    lowestRpm[v] = shooterMeasured;
                    highestRpm[v] = shooterMeasured;
                }
                lowestRpm[v] = Math.min(lowestRpm[v], shooterMeasured);
                highestRpm[v] = Math.max(highestRpm[v], shooterMeasured);
            }
        }

        switch (step) {
            case TO_SHOOT_1:
                if (hiveLook() == 0) hiveSeenAtStart++;
                if (driveDone) enter(Step.AIM_1);
                break;
            case AIM_1:
            case AIM_2:
            case AIM_3:
            case AIM_RETRY: {
                // (after a drive: not until the robot has come to a complete stop)
                boolean stopped = follower.getVelocity().getMagnitude() < 1.0
                        && Math.abs(Math.toDegrees(follower.getAngularVelocity())) < 3.0;
                boolean ready = Math.abs(shooterMeasured - shooterWanted) <= RPM_TOLERANCE
                        && Math.abs(shooterAvg - shooterWanted) <= RPM_AVG_TOLERANCE
                        && Math.abs(turretControl.getTargetErrorDeg(angle)) <= TURRET_TOLERANCE_DEG
                        && stopped;
                if (!ready) readySince = Double.NaN;
                else if (Double.isNaN(readySince)) readySince = now;
                // Every volley: the wheel steady, without a break, for RPM_STABLE_SEC, or out of patience.
                boolean first = step == Step.AIM_1;
                boolean steady = ready && now - readySince >= RPM_STABLE_SEC;
                if (first && hiveLook() == 0) hiveSeenAtStart++; // the camera can see this HIVE (see HIVE_LOOK_SEC)
                // HIVE check, before the second volley (see HIVE_LOOK_SEC)
                if (step == Step.AIM_2 && POSES_SET && limelight != null && hiveVerdict == 0) {
                    boolean camSteady = stopped && Math.abs(turretControl.getTargetErrorDeg(angle)) <= TURRET_TOLERANCE_DEG;
                    if (camSteady && Double.isNaN(hiveLookStart)) hiveLookStart = now;
                    int look = hiveLook(); // (asked every loop, so a picture from before it settled is used up)
                    if (camSteady && look >= 0) hiveLooks[look]++;
                    boolean tipped = hiveLooks[1] >= HIVE_LOOKS_MIN && hiveLooks[1] > hiveLooks[0];
                    boolean seenUp = hiveLooks[0] >= HIVE_LOOKS_MIN && hiveLooks[0] > hiveLooks[1];
                    boolean over = now - hiveLookStart >= HIVE_LOOK_SEC, cameraProven = hiveSeenAtStart >= HIVE_LOOKS_MIN;
                    boolean hidden = over && !tipped && HIVE_NO_TAGS_IS_NOT_TIPPED && cameraProven && hiveLooks[2] >= HIVE_LOOKS_MIN
                            && (hiveLooks[0] + hiveLooks[1] + hiveLooks[3]) * 10 <= hiveLooks[2];
                    hiveVerdict = seenUp || hidden ? 2 : tipped ? 1
                            : over || inStep >= HIVE_LOOK_SEC + ARRIVED_READY_TIMEOUT_SEC ? 3 : 0;
                    tipNote = (seenUp ? "NOT TIPPED (first CELL seen up): volley 2 from the first spot, park"
                            : hidden ? "NOT TIPPED (no tags, as an untipped HIVE from here): volley 2 from the first spot, park"
                            : tipped ? "tipped: normal route" : hiveVerdict == 0 ? "looking"
                            : Double.isNaN(hiveLookStart) ? "robot or turret never settled: no check, normal route"
                            : !cameraProven ? "camera did not see the HIVE at volley 1: no check, normal route"
                            : "no clear view: normal route")
                            + String.format(" | pictures: %d first up, %d tipped, %d no tags, %d unclear | at volley 1: %d",
                            hiveLooks[0], hiveLooks[1], hiveLooks[2], hiveLooks[3], hiveSeenAtStart);
                    if (hiveVerdict == 2) {
                        enter(Step.TO_RETRY);
                        break;
                    }
                    if (hiveVerdict == 0) break; // still looking: the volley waits
                }
                if (steady || inStep > (first ? READY_TIMEOUT_SEC : ARRIVED_READY_TIMEOUT_SEC)) {
                    int v = first ? 0 : step == Step.AIM_3 ? 2 : 1; // for the driver screen
                    aimSec[v] = inStep;
                    firedSteady[v] = steady;
                    enter(step == Step.AIM_1 ? Step.SHOOT_1 : step == Step.AIM_2 ? Step.SHOOT_2
                            : step == Step.AIM_3 ? Step.SHOOT_3 : Step.SHOOT_RETRY);
                }
                break;
            }
            case SHOOT_1:
                if (feedFor >= SHOOT_SEC) enter(Step.TO_FLOWER);
                break;
            case TO_FLOWER:
                if (driveDone) enter(Step.TURN_FLOWER);
                break;
            case TURN_FLOWER:
                if (driveDone || facing(pose, flower)) enter(Step.INTO_FLOWER);
                break;
            case INTO_FLOWER:
            case INTO_FLOWER_2: {
                Step at = step == Step.INTO_FLOWER ? Step.AT_FLOWER : Step.AT_FLOWER_2;
                Pose target = step == Step.INTO_FLOWER ? flower : flower2;
                boolean near = Math.hypot(pose.getX() - target.getX(), pose.getY() - target.getY()) < RAM_NEAR_IN
                        || Math.hypot(pose.getX() - stepX, pose.getY() - stepY) > RAM_MIN_RUN_IN;
                // Stopped against the FLOWER or the wall: stop pushing and hold there.
                if (POSES_SET && near && inStep > 0.4 && follower.getVelocity().getMagnitude() < 3.0) {
                    follower.holdPoint(follower.getPose());
                    enter(at);
                } else if (!POSES_SET || !follower.isBusy() || inStep > DRIVE_TIMEOUT_SEC) enter(at);
                break;
            }
            case AT_FLOWER:
                if (inStep >= FLOWER_SEC) enter(Step.TO_SHOOT);
                break;
            case TO_RETRY:
                if (driveDone) enter(Step.AIM_RETRY);
                break;
            case SHOOT_RETRY:
                if (feedFor >= SHOOT_SEC) enter(Step.TO_PARK);
                break;
            case TO_SHOOT:
                if (driveDone) enter(Step.AIM_2);
                break;
            case SHOOT_2:
                if (feedFor >= SHOOT_SEC) enter(Step.TO_FLOWER_2);
                break;
            case TO_FLOWER_2:
                if (driveDone) enter(Step.TURN_FLOWER_2);
                break;
            case TURN_FLOWER_2:
                if (driveDone || facing(pose, flower2)) enter(Step.INTO_FLOWER_2);
                break;
            case AT_FLOWER_2:
                // up, down, up, down ... then left down
                setShovel(shovelDown() - (inStep < SHOVEL_SHAKE_SEC
                        && (int) (inStep / Math.max(0.05, SHOVEL_SHAKE_STROKE_SEC)) % 2 == 0 ? SHOVEL_SHAKE_DEG : 0));
                if (inStep >= FLOWER_2_SEC) enter(Step.BACK_OUT_2);
                break;
            case BACK_OUT_2:
                if (driveDone) enter(Step.TURN_SHOOT_3);
                break;
            case TURN_SHOOT_3:
                if (driveDone || facing(pose, shoot)) enter(Step.TO_SHOOT_3);
                break;
            case TO_SHOOT_3:
                if (driveDone) enter(Step.AIM_3);
                break;
            case SHOOT_3:
                if (feedFor >= SHOOT_SEC + SHOOT_3_EXTRA_SEC) enter(Step.TO_PARK);
                break;
            case TO_PARK:
                // Backed into the wall: stop pushing and hold there.
                if (POSES_SET && inStep > 1.0 && follower.getVelocity().getMagnitude() < 3.0) {
                    follower.holdPoint(follower.getPose());
                    enter(Step.DONE);
                } else if (driveDone) enter(Step.DONE);
                break;
            case DONE:
                break;
        }

        // RGB lights: through the colors and back, like a gaming keyboard
        double sweep = now / Math.max(0.2, RGB_SWEEP_SEC) % 2.0;
        double light = RGB_FROM + (RGB_TO - RGB_FROM) * (sweep < 1 ? sweep : 2 - sweep);
        if (ledLeft != null) ledLeft.setPosition(light);
        if (ledRight != null) ledRight.setPosition(light);
        telemetry.addData("Step", "%s (%.1f s)", step, inStep);
        telemetry.addData("HIVE check", limelight == null ? "no Limelight: normal route" : tipNote);
        if (moved.length() > 0) telemetry.addData("Moved off walls", moved.toString());
        if (!POSES_SET) telemetry.addLine("POSES_SET is false: not driving");
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        // the same two lines as the TeleOp's driver screen
        // (the hub's reading comes in steps of 43 RPM: the average is the one to compare with the target)
        telemetry.addData("RPM target / actual / average", "%.0f / %.0f / %.0f  (%s)", shooterWanted, shooterMeasured, shooterAvg,
                firstVolley ? String.format("AUTO RPM, the TeleOp's; loop asked for %.0f", shooterTarget) : "AUTO RPM, the TeleOp's");
        telemetry.addData("Distance", "%.1f in%s", dist, following ? "" : "  (from the pose it is driving to)");
        telemetry.addData("Turret", "%.1f deg, %s", angle, turretControl.status());
        for (int v = 0; v < 3; v++)
            if (!Double.isNaN(rpmAtFeed[v]))
                telemetry.addData("Volley " + (v + 1), "%.1f in, asked %.0f RPM; wheel at %.0f when the feed began, then %.0f to %.0f; %s",
                        volleyDistIn[v], askedRpm[v], rpmAtFeed[v], lowestRpm[v], highestRpm[v],
                        firedSteady[v] ? String.format("steady after %.1f s", aimSec[v])
                                : String.format("NEVER STEADY: fired on the %.1f s limit", aimSec[v]));
        telemetry.update();
    }

    // ================================================================== mechanisms

    private void setFeed(double intakePower, double feederPower, boolean stoppersOpen) {
        setStoppersOpen(stoppersOpen);
        intake.setPower(Range.clip(intakePower, -1, 1));
        feeder.setPower(Range.clip(feederPower, -1, 1));
    }

    /** Shovel angle for driving and picking up: just clear of the tiles (the TeleOp's clearance). */
    private static double shovelDown() { return MainTeleOp.SHOVEL_DEPLOY_DEG - MainTeleOp.SHOVEL_CLEARANCE_DEG; }

    /** 0 = raised, SHOVEL_DEPLOY_DEG = down: both servos together, the TeleOp's calibration. */
    private void setShovel(double angleDeg) {
        double fraction = Range.clip(angleDeg, 0.0, MainTeleOp.SHOVEL_DEPLOY_DEG) / Math.max(1.0, MainTeleOp.SHOVEL_DEPLOY_DEG);
        shovelRight.setPosition(Range.clip(MainTeleOp.SHOVEL_RIGHT_ZERO
                + fraction * (MainTeleOp.SHOVEL_RIGHT_DEPLOY - MainTeleOp.SHOVEL_RIGHT_ZERO), 0.0, 1.0));
        shovelLeft.setPosition(Range.clip(MainTeleOp.SHOVEL_LEFT_ZERO
                + fraction * (MainTeleOp.SHOVEL_LEFT_DEPLOY - MainTeleOp.SHOVEL_LEFT_ZERO), 0.0, 1.0));
    }

    private void setStoppersOpen(boolean open) {
        leftStop.setPosition(Range.clip(open ? MainTeleOp.LEFT_STOP_OPEN : MainTeleOp.LEFT_STOP_CLOSED, 0.0, 1.0));
        rightStop.setPosition(Range.clip(open ? MainTeleOp.RIGHT_STOP_OPEN : MainTeleOp.RIGHT_STOP_CLOSED, 0.0, 1.0));
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop(); // it is for this AUTO's HIVE check only: nothing runs on into the TeleOp
        if (turret != null) turret.setPower(0);
        if (shooter != null) shooter.setPower(0);
        if (feeder != null) feeder.setPower(0);
        if (intake != null) intake.setPower(0);
        if (rightStop != null && leftStop != null) setStoppersOpen(false);
    }
}
