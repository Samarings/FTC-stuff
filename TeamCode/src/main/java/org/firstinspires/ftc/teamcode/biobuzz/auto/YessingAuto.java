package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathBuilder;
import com.pedropathing.paths.PathChain;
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
 *   <li>At the start pose: volley of the pre-load.</li>
 *   <li>First FLOWER, an L: straight ahead until level with it, spin, straight in at full
 *       power. Wait {@link #FLOWER_SEC} there, intaking.</li>
 *   <li>Straight back out of the FLOWER, then an arc to the shooting pose. Second volley.</li>
 *   <li>Second FLOWER (far wall): straight forward away from the wall, a U-turn on the spot,
 *       then across and straight into it. Wait {@link #FLOWER_2_SEC}, the shovel bobbing.</li>
 *   <li>An arc back to the shooting pose. Third volley (tap fire).</li>
 *   <li>An arc to the park pose, backing into the wall; turret back to 0 for the TeleOp.</li>
 * </ol>
 *
 * SHOOTING IS "YESSING TELEOP"'S, NOT A COPY WITH ITS OWN NUMBERS:
 * <ul>
 *   <li>RPM: {@link #teleopRpm}, the TeleOp's own lines, from the odometry distance to the
 *       opening. No fixed RPMs and nothing added.</li>
 *   <li>Aim: the same {@link TurretTracker}, given the same settings the TeleOp gives it
 *       ({@link #configureTracker}), aiming by odometry alone. No Limelight.</li>
 *   <li>Flywheel loop: {@link #updateShooter}, MainTeleOp.updateShooter line for line, with
 *       the hubs read the same way (bulk caching, see init).</li>
 *   <li>Volley: stoppers open, then feeder + intake, as the TeleOp's Cross (third: Circle).</li>
 * </ul>
 * After each volley the driver screen keeps what the wheel was asked for and what it did.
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
     * The point the arc from the second FLOWER back to the shooting pose bends toward: away from
     * the far wall, so the robot (shovel down) has room to turn round on the way.
     */
    public static double BACK_TO_SHOOT_CONTROL_X = 29.5, BACK_TO_SHOOT_CONTROL_Y = 105;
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
    /** How long the feeder + intake run for each volley, after the stoppers have opened (team, 2026-11-30: 2 s, all three). */
    public static double SHOOT_SEC = 2.0;
    /**
     * First volley only: once the wheel is up to speed it is given this much longer before the
     * stoppers open (team, 2026-11-30). It has only just been started from rest.
     */
    public static double FIRST_VOLLEY_SPIN_EXTRA_SEC = 1.0;
    /**
     * Tap fire: the feeder runs this long, then rests this long, and so on, so the flywheel
     * gets back up to speed between balls. Used by the third volley here and by the TeleOp's
     * G2 Circle. Rest of 0 = feed without stopping.
     */
    public static double TAP_ON_SEC = 0.1, TAP_OFF_SEC = 0.1;
    /** The third volley lasts this much longer than the others (was 0.5 until every volley became 2 s). */
    public static double SHOOT_3_EXTRA_SEC = 0;
    /** How long to sit at the first / second FLOWER intaking after the hit (team, 2026-11-30: 0.5, then 1.5 the same day). */
    public static double FLOWER_SEC = 1.5, FLOWER_2_SEC = 1.5;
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
     */
    public static double INTAKE_AFTER_MOVING_SEC = 0.9;
    /** Keep intake + feeder running on the way back from the first FLOWER (stoppers closed). */
    public static boolean INTAKE_ON_RETURN = true;
    /** A spin is finished within this many degrees: the run that follows straightens it out. */
    public static double TURN_TOLERANCE_DEG = 4.0;
    /** "Ready to shoot": the wheel within this many RPM of what was asked, the turret within this many degrees. */
    public static double RPM_TOLERANCE = 60, TURRET_TOLERANCE_DEG = 2.0;
    /** Give up waiting and carry on after this long (seconds): the first volley's spin-up + aim, and each drive. */
    public static double READY_TIMEOUT_SEC = 3.0, DRIVE_TIMEOUT_SEC = 7.0;
    /**
     * No pauses between motions (team, 2026-11-30: "it pauses way too much").
     * A drive counts as finished this close to its end point (and facing the right way): the
     * next motion starts without waiting for the robot to settle exactly on the point.
     */
    public static double ARRIVE_IN = 2.0;
    /**
     * Volleys two and three: the wheel and turret were set for the shooting pose on the way,
     * so the volley starts as soon as the robot has stopped with both in tolerance, and after
     * this long at the latest. (It used to need them steady for a moment, up to READY_TIMEOUT_SEC.)
     */
    public static double ARRIVED_READY_TIMEOUT_SEC = 0.75;

    private enum Step { AIM_1, SHOOT_1, TO_FLOWER, TURN_FLOWER, INTO_FLOWER, AT_FLOWER, TO_SHOOT, AIM_2, SHOOT_2,
        TO_FLOWER_2, TURN_FLOWER_2, INTO_FLOWER_2, AT_FLOWER_2, TO_SHOOT_3, AIM_3, SHOOT_3, TO_PARK, DONE }

    private Follower follower;
    private DcMotorEx shooter, turret;
    private DcMotor feeder, intake;
    private Servo shovelRight, shovelLeft, rightStop, leftStop;
    private final TurretTracker turretControl = new TurretTracker();
    private int turretZeroTicks, turretSign = 1;

    private boolean blue = false;
    private Step step = Step.AIM_1;
    private double stepStart = 0, lastSec = 0, readySince = Double.NaN, readyAt = Double.NaN, stillSince = Double.NaN;
    private double stepX = 0, stepY = 0; // where the robot was when the step began
    private Pose start, flower, shoot, flower2, park, corner, uTurn;
    private Pose driveTarget; // where the drive in progress ends; null = no early finish (turns, the FLOWER runs, park)
    private PathChain toFlower, intoFlower, toShoot, toFlower2, intoFlower2, backToShoot, toPark;
    /** Notes on poses that had to be moved off a wall, for the driver screen. */
    private final StringBuilder moved = new StringBuilder();

    // ---- shooting: what is being aimed at
    private boolean shooterOn = false;   // the flywheel runs from START until the last volley is done
    private boolean firstCell = true;    // the first volley's CELL (red: audience, blue: far), or the other one
    private boolean following = false;   // true: the turret follows the opening and the RPM the real distance
    private double plannedDistIn = Double.NaN; // not following: the distance from the pose it is driving to

    // ---- flywheel loop state (MainTeleOp.updateShooter)
    private double shooterTarget = 0, shooterMeasured = 0, shooterPower = 0;
    private double shooterIntegral = 0, lastShooterError = 0, kickUntil = -1;

    // ---- what each volley did, kept on the driver screen
    private final double[] askedRpm = {Double.NaN, Double.NaN, Double.NaN}, rpmAtFeed = {Double.NaN, Double.NaN, Double.NaN},
            lowestRpm = {Double.NaN, Double.NaN, Double.NaN}, volleyDistIn = {Double.NaN, Double.NaN, Double.NaN};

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
        telemetry.addLine("INIT: G1 X = BLUE, B = RED. Turret must be at its forward home now.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) blue = true;
        if (gamepad1.b) blue = false;
        telemetry.addData("Alliance", blue ? "BLUE" : "RED");
        // Before START: the RPM each volley will ask for, worked out exactly as it will be in the run.
        double d1 = toOpening(forAlliance(START_X, START_Y, START_HEADING_DEG), true)[1];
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

    private void buildPaths() {
        double ram = FLOWER_FULL_SPEED ? FLOWER_RAM_PAST_IN : 0;

        // ---- first FLOWER, an L: straight ahead until level with it, (spin,) straight in.
        corner = forAlliance(START_X, redY(flower), START_HEADING_DEG);
        toFlower = follower.pathBuilder()
                .addPath(new BezierLine(start, corner))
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

        // ---- back to the shooting pose: an arc away from the far wall, turning round on the way.
        backToShoot = follower.pathBuilder()
                .addPath(new BezierCurve(flower2, forAlliance(BACK_TO_SHOOT_CONTROL_X, BACK_TO_SHOOT_CONTROL_Y, 0), shoot))
                .setLinearHeadingInterpolation(flower2.getHeading(), shoot.getHeading())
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
        follower.setStartingPose(start);
        if (POSES_SET) buildPaths();
        configureTracker();
        turretControl.setAuto(true);
        shooterOn = true;
        lastSec = getRuntime();
        enter(Step.AIM_1);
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

    /** MainTeleOp.updateShooter, line for line (the TeleOp's idle is off here: the wheel is on or stopped). */
    private void updateShooter(double now, double dt) {
        double ticksPerSec = shooter.getVelocity(); // read once: a second read is a second trip to the hub
        shooterMeasured = ticksPerSec * 60.0 / MainTeleOp.SHOOTER_TICKS_PER_REV;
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
                shooterPower = Range.clip(p + MainTeleOp.SHOOTER_I * shooterIntegral, 0, 1);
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
            case SHOOT_1: case SHOOT_2: case SHOOT_3:
            case INTO_FLOWER: case AT_FLOWER: case INTO_FLOWER_2: case AT_FLOWER_2:
                return true;
            case TO_FLOWER: case TO_SHOOT: case TO_FLOWER_2: case TO_SHOOT_3: case TO_PARK:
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

    private void enter(Step next) {
        step = next;
        stepStart = getRuntime();
        stepX = follower.getPose().getX();
        stepY = follower.getPose().getY();
        readySince = Double.NaN;
        readyAt = Double.NaN;
        stillSince = Double.NaN;
        driveTarget = next == Step.TO_FLOWER ? corner : next == Step.TO_SHOOT || next == Step.TO_SHOOT_3 ? shoot
                : next == Step.TO_FLOWER_2 ? uTurn : null;
        switch (next) {
            case AIM_1:
                aim(true, start, true);
                setFeed(0, 0, false);
                break;
            case SHOOT_1:
            case SHOOT_2:
            case SHOOT_3:
                setFeed(0, 0, true); // the TeleOp's Cross: stoppers first, loop() starts the feed STOPPER_OPEN_SEC later
                break;
            case TO_FLOWER:
                aim(true, start, false); // stop following: the turret stays where the volley was aimed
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
            case AT_FLOWER:
                setFeed(1.0, 1.0, false);
                break;
            case TO_SHOOT:
                aim(false, shoot, false); // turned and up to speed by the time it arrives
                setFeed(INTAKE_ON_RETURN ? 1.0 : 0.0, INTAKE_ON_RETURN ? 1.0 : 0.0, false);
                if (POSES_SET) follower.followPath(toShoot, true);
                break;
            case AIM_2:
            case AIM_3:
                aim(false, shoot, true);
                setFeed(1.0, 1.0, false);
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
            case TO_SHOOT_3:
                // (turret and flywheel are still set for the shooting pose)
                setShovel(shovelDown()); // wherever the bobbing left it
                if (POSES_SET) follower.followPath(backToShoot, true);
                break;
            case TO_PARK:
                setFeed(1.0, 1.0, false); // intake + feeder never stop once the first volley has started
                shooterOn = false;
                following = false;
                turretControl.holdAngle(0); // the TeleOp takes its turret zero wherever it finds it
                if (POSES_SET) follower.followPath(toPark, true);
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
        shooterTarget = shooterOn ? teleopRpm(dist) : 0;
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
        boolean shooting = step == Step.SHOOT_1 || step == Step.SHOOT_2 || step == Step.SHOOT_3;
        double feedFor = inStep - MainTeleOp.STOPPER_OPEN_SEC; // how long the feed has been on
        intake.setPower(intakeOn(step, inStep) && !(shooting && feedFor < 0) ? 1.0 : 0.0);
        if (shooting) {
            boolean tap = step == Step.SHOOT_3 && TAP_OFF_SEC > 0; // third volley: the TeleOp's Circle
            feeder.setPower(feedFor < 0 ? 0.0 : !tap || feedFor % (TAP_ON_SEC + TAP_OFF_SEC) < TAP_ON_SEC ? 1.0 : 0.0);
            int v = step == Step.SHOOT_1 ? 0 : step == Step.SHOOT_2 ? 1 : 2;
            if (feedFor >= 0) { // for the driver screen: what the wheel was asked for and what it did
                if (Double.isNaN(rpmAtFeed[v])) {
                    askedRpm[v] = shooterTarget;
                    volleyDistIn[v] = dist;
                    rpmAtFeed[v] = shooterMeasured;
                    lowestRpm[v] = shooterMeasured;
                }
                lowestRpm[v] = Math.min(lowestRpm[v], shooterMeasured);
            }
        }

        switch (step) {
            case AIM_1:
            case AIM_2:
            case AIM_3: {
                // (after a drive: not until the robot has come to a complete stop)
                boolean stopped = follower.getVelocity().getMagnitude() < 1.0
                        && Math.abs(Math.toDegrees(follower.getAngularVelocity())) < 3.0;
                boolean ready = Math.abs(shooterMeasured - shooterTarget) <= RPM_TOLERANCE
                        && Math.abs(turretControl.getTargetErrorDeg(angle)) <= TURRET_TOLERANCE_DEG
                        && (step == Step.AIM_1 || stopped);
                if (!ready) readySince = Double.NaN;
                else if (Double.isNaN(readySince)) readySince = now;
                // First volley (the wheel starts from rest): steady for a moment, or out of patience.
                // The others: at once, or after ARRIVED_READY_TIMEOUT_SEC at the latest ...
                boolean first = step == Step.AIM_1;
                if (Double.isNaN(readyAt) && ((ready && now - readySince >= (first ? 0.15 : 0))
                        || inStep > (first ? READY_TIMEOUT_SEC : ARRIVED_READY_TIMEOUT_SEC))) readyAt = now;
                // ... and for the first volley, the extra time at speed
                if (!Double.isNaN(readyAt) && now - readyAt >= (step == Step.AIM_1 ? FIRST_VOLLEY_SPIN_EXTRA_SEC : 0))
                    enter(step == Step.AIM_1 ? Step.SHOOT_1 : step == Step.AIM_2 ? Step.SHOOT_2 : Step.SHOOT_3);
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
                if (inStep >= FLOWER_2_SEC) enter(Step.TO_SHOOT_3);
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

        telemetry.addData("Step", "%s (%.1f s)", step, inStep);
        if (moved.length() > 0) telemetry.addData("Moved off walls", moved.toString());
        if (!POSES_SET) telemetry.addLine("POSES_SET is false: not driving");
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        // the same two lines as the TeleOp's driver screen
        telemetry.addData("RPM target / actual", "%.0f / %.0f  (AUTO RPM, the TeleOp's)", shooterTarget, shooterMeasured);
        telemetry.addData("Distance", "%.1f in%s", dist, following ? "" : "  (from the pose it is driving to)");
        telemetry.addData("Turret", "%.1f deg, %s", angle, turretControl.status());
        for (int v = 0; v < 3; v++)
            if (!Double.isNaN(rpmAtFeed[v]))
                telemetry.addData("Volley " + (v + 1), "%.1f in, asked %.0f RPM; wheel at %.0f when the feed began, lowest %.0f",
                        volleyDistIn[v], askedRpm[v], rpmAtFeed[v], lowestRpm[v]);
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
        if (turret != null) turret.setPower(0);
        if (shooter != null) shooter.setPower(0);
        if (feeder != null) feeder.setPower(0);
        if (intake != null) intake.setPower(0);
        if (rightStop != null && leftStop != null) setStoppersOpen(false);
    }
}
