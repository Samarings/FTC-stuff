package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathBuilder;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.biobuzz.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.biobuzz.Alliance;
import org.firstinspires.ftc.teamcode.biobuzz.PoseStorage;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.TurretTracker;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Preload volley, FLOWER pick-up, second volley, park.
 *
 * <ol>
 *   <li>At the start pose: turret 15 deg clockwise, flywheel to 2350 RPM (the TeleOp's PIDF).
 *       Once up to speed: stoppers open, intake + feeder full for 3 s (TeleOp's G2 A).</li>
 *   <li>Straight ahead until level with the FLOWER, spin, straight in: shovel deployed, intake + feeder running.</li>
 *   <li>Wait at the FLOWER, still intaking, for {@link #FLOWER_SEC}.</li>
 *   <li>Arc to the shooting pose. On arrival: turret 15 deg counter-clockwise, raise the shovel
 *       and shoot the same way.</li>
 *   <li>Second FLOWER (far wall): across to a run-up point, turning to face the wall on the way, ram it the
 *       same way; intake there (no shooting); back to the shooting pose for another volley,
 *       shot like the second. The shovel stays down until the robot has parked.</li>
 *   <li>Arc to the park pose (shovel raised once parked), turret back to 0 so TeleOp starts from its home.</li>
 * </ol>
 *
 * Poses are written for RED and turned 180 deg for BLUE (INIT: gamepad 1 X = BLUE, B = RED).
 * THE POSES BELOW ARE PLACEHOLDERS: fill them in, then set {@link #POSES_SET} to true. Until
 * then this OpMode will not drive (it only says so on the driver screen).
 *
 * Servo positions, motor directions, flywheel and turret gains all come from
 * {@link MainTeleOp}, so tuning them there tunes this too.
 */
@Configurable
@Autonomous(name = "Yessing auto", group = "BIOBUZZ", preselectTeleOp = "Yessing teleop")
public class YessingAuto extends OpMode {

    // ------------------------------------------------------------------ PLUG IN: poses (RED)
    // Pedro field inches, origin at the red-wall / audience corner, +x toward the blue wall,
    // +y toward the far wall; heading in degrees, 0 = facing +x, counter-clockwise positive.
    // G402: in AUTO the robot must stay on its own half (red: x < 72).
    /** Set to true once every pose below is real. */
    public static boolean POSES_SET = true;

    // HEADINGS: every heading below was first entered 180 deg out (the robot drove the route
    // backwards). What fixes them is the two shots: the turret's 0 is the robot's front, so
    //   start (31.5, 8): the HIVE is up-field at about 60-67 deg; "turret 15 deg clockwise" of a
    //     robot facing the far wall (90) points at 75 deg. Facing the audience wall it would
    //     shoot at the wall.
    //   shoot (14.7, 133): the HIVE is at about -50 deg; "turret 15 deg counter-clockwise" of a
    //     robot facing the audience wall (-90) points at -75 deg. Facing the far wall it would
    //     shoot at the wall.
    // FLOWER 180 (front to the red wall) and PARK 0 are the team's, set 2026-11-20.
    public static double START_X = 31.5, START_Y = 8, START_HEADING_DEG = 90;
    /**
     * The FLOWER pick-up pose. The robot drives straight ahead from the start until it is level
     * with it (start x, this y), spins to this heading, then drives straight in.
     */
    public static double FLOWER_X = 8.3, FLOWER_Y = 54, FLOWER_HEADING_DEG = 180;
    /** Full power on the last leg into the FLOWER (no slowing for the end), to knock the POLLEN out. */
    public static boolean FLOWER_FULL_SPEED = true;
    /**
     * The last leg aims this far PAST the FLOWER pose, so the robot is still at full power when
     * it makes contact instead of easing off to stop on the pose. It stops when it hits. 0 = stop on the pose.
     */
    // (was 6: for the second FLOWER that end point, y = 132, is still inside the field, so with
    // odometry a little off the robot got there and stopped without touching the FLOWER. 12 puts
    // it past the wall for both FLOWERS: the robot keeps driving until something stops it.)
    public static double FLOWER_RAM_PAST_IN = 12;
    /**
     * Coming to a stop only counts as having hit a FLOWER within this distance of its pose.
     * (A robot held up at the start of the run was taken to have arrived: it skipped the second
     * FLOWER, 2026-11-21.)
     */
    public static double RAM_NEAR_IN = 14;
    /** ... or once it has driven this far on the run in (for when odometry has drifted). */
    public static double RAM_MIN_RUN_IN = 10;
    /**
     * Leaving the first FLOWER the robot first backs straight out this far, shovel still square
     * to it. (It used to set off sideways along the wall, turning at once, with the shovel still
     * inside the FLOWER: that jammed it, 2026-11-21.)
     */
    public static double FLOWER_BACK_OUT_IN = 8;
    /** The second shooting pose, and the point the arc from the FLOWER bends toward. */
    public static double SHOOT_X = 14.7, SHOOT_Y = 136.2, SHOOT_HEADING_DEG = -90;
    // (was 7: that bent the path to 10 in from the red wall while the robot turns, corners in the wall)
    public static double TO_SHOOT_CONTROL_X = 14, TO_SHOOT_CONTROL_Y = 100;
    // (x was 5: an 8 in half-width robot cannot get its center closer than 8.5 in to the wall, and at
    // 8.5 a corner still clips the wall while it turns from 90 to 0 on the way in. 10 clears it and
    // still leaves the robot partly inside the LOADING ZONE, x 0-11.7.)
    // (x was 7 and it still stopped about 6 in short: now 1. It backs in until the wall stops it.)
    // (x was 9: it did not always back all the way in. 7 is past where the wall stops the robot
    // (center 8 in out), so it backs in until it touches. This pose is not moved off the wall.)
    public static double PARK_X = 2.1, PARK_Y = 109.9, PARK_HEADING_DEG = 0;
    /** The point the arc from the shooting pose to the park pose bends toward. */
    public static double TO_PARK_CONTROL_X = 20, TO_PARK_CONTROL_Y = 118;
    /**
     * The point the arc from the second FLOWER back to the shooting pose bends toward: away from
     * the far wall, so the robot (shovel down) has room to turn round on the way.
     */
    public static double BACK_TO_SHOOT_CONTROL_X = 29.5, BACK_TO_SHOOT_CONTROL_Y = 105;

    /**
     * The second FLOWER, on the far wall: x and heading from the team (44.3, facing 91); y is the
     * robot's front on the wall. From the second shot the robot drives straight to the run-up
     * point (this x, FLOWER_2_RUNUP_Y), turning to this heading on the way, then rams straight in.
     */
    public static double FLOWER_2_X = 46.2, FLOWER_2_Y = 126, FLOWER_2_HEADING_DEG = 91;
    /**
     * Where the run at the second FLOWER starts. Further from the wall = a longer run and a
     * harder hit, but the HIVE frame's foot is at about (46, 90): at 105 the robot's back clears
     * it by about 7 in. The lowered shovel does NOT clear it, so it must never face the HIVE here.
     * (A single curve without the stop was tried 2026-11-21: its turning point was 12 in from
     * the FLOWER, the robot all but stopped there, and it never reached the FLOWER.)
     */
    public static double FLOWER_2_RUNUP_Y = 105;

    // ------------------------------------------------------------------ field and robot size
    /** Wall to wall, inches: what the Pedro visualizer uses (a real field is about 141.5, not 144). */
    public static double FIELD_SIZE_IN = 141.5;
    /** Center of the robot to its front / to its side, inches (start pose y = 8 against the wall). */
    public static double ROBOT_HALF_LENGTH_IN = 8.0, ROBOT_HALF_WIDTH_IN = 8.0;
    /**
     * A pose that would put part of the robot in a wall is moved in until this much is clear.
     * Driving at a spot it cannot reach, the robot just pushes on the wall until the timeout.
     */
    public static double WALL_CLEARANCE_IN = 0.5;

    // ------------------------------------------------------------------ tunables
    /** First volley (start pose) and second volley (2350 went over the HIVE from the second pose). */
    public static double SHOOT_RPM = 2375, SHOOT_2_RPM = 2400; // (25 lower, 2026-11-28) (1400 / 1425 were tried 2026-11-21: far too slow, the volleys failed)
    /** Turret pre-aim at the start pose (clockwise) and at the second shooting pose (counter-clockwise). */
    public static double START_TURRET_CW_DEG = 25, SHOOT_TURRET_CCW_DEG = 27;
    /** How long the stoppers stay open with intake + feeder at full for each volley. */
    public static double SHOOT_SEC = 1.5;
    /**
     * Tap shooting, third volley only (the last one, back at the shooting pose): the feeder runs
     * this long, then rests this long, and so on, so the flywheel gets back up to speed between
     * balls. (Stoppers stay open and the intake keeps running.) Rest of 0 = feed without stopping.
     */
    public static double TAP_ON_SEC = 0.1, TAP_OFF_SEC = 0.1;
    /** The third volley lasts this much longer than the others. */
    public static double SHOOT_3_EXTRA_SEC = 0.5;
    /** How long to sit at the first FLOWER intaking after the hit. */
    public static double FLOWER_SEC = 2.25;
    /** For the first FLOWER only, the shovel is held this many degrees higher than at the second. */
    public static double FLOWER_1_SHOVEL_UP_DEG = 2;
    /** How long to sit at the second FLOWER intaking after the hit. No shooting there. */
    /**
     * The intake runs at the FLOWERS (and on the run in to them) and during the volleys. On a
     * drive it keeps going only this long after setting off: left running with balls on board it
     * tosses the bottom one out upwards. The feeder is not affected.
     */
    public static double INTAKE_AFTER_MOVING_SEC = 0.9;
    public static double FLOWER_2_SEC = 1.7;
    /**
     * While it sits there the shovel bobs: up by this many degrees (about a centimeter at the
     * tip), down again, each for the stroke time, for the shake time in all. 0 degrees = no bobbing.
     */
    public static double SHOVEL_SHAKE_DEG = 5, SHOVEL_SHAKE_STROKE_SEC = 0.12, SHOVEL_SHAKE_SEC = 1.0;
    /** A spin is finished within this many degrees: the run that follows straightens it out. */
    public static double TURN_TOLERANCE_DEG = 4.0;
    /** Keep intake + feeder running on the way back from the FLOWER (stoppers closed). */
    public static boolean INTAKE_ON_RETURN = true;
    /** "Up to speed": within this many RPM, and the turret within this many degrees. */
    public static double RPM_TOLERANCE = 60, TURRET_TOLERANCE_DEG = 2.0;
    /** Give up waiting and carry on after this long (seconds): spin-up + aim, and each drive. */
    public static double READY_TIMEOUT_SEC = 3.0, DRIVE_TIMEOUT_SEC = 7.0;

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
    private double stepStart = 0, lastSec = 0, readySince = Double.NaN, stillSince = Double.NaN;
    private double stepX = 0, stepY = 0; // where the robot was when the step began
    private Pose start, flower, shoot, flower2, park;
    private PathChain toFlower, intoFlower, toShoot, toFlower2, intoFlower2, backToShoot, toPark;

    // flywheel loop state (the same loop as MainTeleOp.updateShooter)
    private double shooterTarget = 0, shooterMeasured = 0, shooterPower = 0;
    private double shooterIntegral = 0, lastShooterError = 0, kickUntil = -1;

    @Override
    public void init() {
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

        // Same starting positions as the TeleOp's INIT: shovel raised, stoppers closed.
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
        if (!POSES_SET) telemetry.addLine("POSES NOT SET: this AUTO will not drive. Fill them in, then POSES_SET = true.");
        else if (Math.max(Math.max(START_X, FLOWER_X), Math.max(SHOOT_X, PARK_X)) > 72)
            telemetry.addLine("WARNING: a RED pose has x > 72 (other half of the field, G402)");
        telemetry.update();
    }

    /** Notes on poses that had to be moved off a wall, for the driver screen. */
    private final StringBuilder moved = new StringBuilder();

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

    @Override
    public void start() {
        moved.setLength(0);
        start = forAlliance(START_X, START_Y, START_HEADING_DEG); // where the robot really is: never moved
        flower = reachable("FLOWER", FLOWER_X, FLOWER_Y, FLOWER_HEADING_DEG);
        double flowerRedX = blue ? FIELD_SIZE_IN - flower.getX() : flower.getX();
        double flowerRedY = blue ? FIELD_SIZE_IN - flower.getY() : flower.getY();
        shoot = reachable("SHOOT", SHOOT_X, SHOOT_Y, SHOOT_HEADING_DEG);
        park = forAlliance(PARK_X, PARK_Y, PARK_HEADING_DEG); // meant to end against the wall
        flower2 = reachable("FLOWER 2", FLOWER_2_X, FLOWER_2_Y, FLOWER_2_HEADING_DEG);
        Pose bendToShoot = forAlliance(TO_SHOOT_CONTROL_X, TO_SHOOT_CONTROL_Y, 0);
        follower.setStartingPose(start);
        if (POSES_SET) {
            // Straight ahead until level with the FLOWER, spin there, then straight in.
            Pose corner = forAlliance(START_X, flowerRedY, START_HEADING_DEG);
            toFlower = follower.pathBuilder()
                    .addPath(new BezierLine(start, corner))
                    .setConstantHeadingInterpolation(start.getHeading())
                    .build();
            double legX = flowerRedX - START_X, ram = FLOWER_FULL_SPEED ? FLOWER_RAM_PAST_IN : 0;
            Pose ramEnd = forAlliance(flowerRedX + Math.signum(legX) * ram, flowerRedY, FLOWER_HEADING_DEG);
            PathBuilder in = follower.pathBuilder()
                    .addPath(new BezierLine(corner, ramEnd))
                    .setConstantHeadingInterpolation(flower.getHeading());
            if (FLOWER_FULL_SPEED) in.setNoDeceleration();
            intoFlower = in.build();
            Pose backOut = forAlliance(flowerRedX - Math.signum(legX) * FLOWER_BACK_OUT_IN, flowerRedY, FLOWER_HEADING_DEG);
            toShoot = follower.pathBuilder()
                    .addPath(new BezierLine(flower, backOut))
                    .setConstantHeadingInterpolation(flower.getHeading())
                    .addPath(new BezierCurve(backOut, bendToShoot, shoot))
                    .setLinearHeadingInterpolation(flower.getHeading(), shoot.getHeading())
                    .build();
            // Second FLOWER: across to the run-up point, turning on the way, then straight in.
            // (It used to arrive still facing the audience and spin there: the lowered shovel
            // pointed at the HIVE frame and hit it, 2026-11-21. Now the shovel arrives facing the wall.)
            double f2X = blue ? FIELD_SIZE_IN - flower2.getX() : flower2.getX();
            double f2Y = blue ? FIELD_SIZE_IN - flower2.getY() : flower2.getY();
            Pose corner2 = forAlliance(f2X, FLOWER_2_RUNUP_Y, SHOOT_HEADING_DEG);
            toFlower2 = follower.pathBuilder()
                    .addPath(new BezierLine(shoot, corner2))
                    .setLinearHeadingInterpolation(shoot.getHeading(), flower2.getHeading(), 0.8) // turned before it is near the HIVE
                    .build();
            Pose ramEnd2 = forAlliance(f2X, f2Y + Math.signum(f2Y - FLOWER_2_RUNUP_Y) * ram, FLOWER_2_HEADING_DEG);
            PathBuilder in2 = follower.pathBuilder()
                    .addPath(new BezierLine(corner2, ramEnd2))
                    .setConstantHeadingInterpolation(flower2.getHeading());
            if (FLOWER_FULL_SPEED) in2.setNoDeceleration();
            intoFlower2 = in2.build();
            backToShoot = follower.pathBuilder()
                    .addPath(new BezierCurve(flower2, forAlliance(BACK_TO_SHOOT_CONTROL_X, BACK_TO_SHOOT_CONTROL_Y, 0), shoot))
                    .setLinearHeadingInterpolation(flower2.getHeading(), shoot.getHeading())
                    .build();
            toPark = follower.pathBuilder()
                    .addPath(new BezierCurve(shoot, forAlliance(TO_PARK_CONTROL_X, TO_PARK_CONTROL_Y, 0), park))
                    .setLinearHeadingInterpolation(shoot.getHeading(), park.getHeading(), 0.8) // turned before the wall is in a corner's reach
                    .build();
        }
        // Turret gains and limits from the TeleOp.
        TurretTracker.KP = MainTeleOp.TURRET_P;
        TurretTracker.KI = MainTeleOp.TURRET_I;
        TurretTracker.KD = MainTeleOp.TURRET_D;
        TurretTracker.KF = MainTeleOp.TURRET_F;
        TurretTracker.STALL_BOOST_PER_SEC = MainTeleOp.TURRET_STALL_BOOST_PER_SEC;
        TurretTracker.STALL_BOOST_MAX = MainTeleOp.TURRET_STALL_BOOST_MAX;
        turretControl.setAuto(true);
        lastSec = getRuntime();
        enter(Step.AIM_1);
    }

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

    /** Encoder degrees for "this many degrees counter-clockwise, seen from above". */
    private double turretCcw(double ccwDeg) {
        // Which way the encoder counts is the same question the TeleOp settles: TURRET_ODOM_SIGN
        // if it has been set, else what an upright camera implies (AUTO_AIM_DIRECTION).
        // If the turret pre-aims the wrong way, set MainTeleOp.TURRET_ODOM_SIGN (+1 or -1).
        int ccwIsPositive = MainTeleOp.TURRET_ODOM_SIGN != 0 ? MainTeleOp.TURRET_ODOM_SIGN : MainTeleOp.AUTO_AIM_DIRECTION;
        return (ccwIsPositive >= 0 ? 1 : -1) * ccwDeg;
    }

    private void enter(Step next) {
        step = next;
        stepStart = getRuntime();
        stepX = follower.getPose().getX();
        stepY = follower.getPose().getY();
        readySince = Double.NaN;
        stillSince = Double.NaN;
        switch (next) {
            case AIM_1:
                shooterTarget = SHOOT_RPM;
                turretControl.holdAngle(turretCcw(-START_TURRET_CW_DEG));
                setFeed(0, 0, false);
                break;
            case SHOOT_1:
            case SHOOT_2:
            case SHOOT_3:
                setFeed(0, 0, true); // TeleOp G2 A: stoppers first, loop() starts the feed STOPPER_OPEN_SEC later
                break;
            case TO_FLOWER:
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
                shooterTarget = SHOOT_2_RPM;
                turretControl.holdAngle(turretCcw(SHOOT_TURRET_CCW_DEG)); // turned by the time it arrives
                setFeed(INTAKE_ON_RETURN ? 1.0 : 0.0, INTAKE_ON_RETURN ? 1.0 : 0.0, false);
                if (POSES_SET) follower.followPath(toShoot, true);
                break;
            case AIM_2:
                turretControl.holdAngle(turretCcw(SHOOT_TURRET_CCW_DEG));
                setFeed(1.0, 1.0, false);
                break;
            case TO_FLOWER_2:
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
                if (POSES_SET) follower.followPath(backToShoot, true);
                break;
            case AIM_3:
                setFeed(1.0, 1.0, false);
                break;
            case TO_PARK:
                setFeed(1.0, 1.0, false); // intake + feeder never stop once the first volley has started
                shooterTarget = 0;
                turretControl.holdAngle(0); // TeleOp takes its turret zero wherever it finds it
                if (POSES_SET) follower.followPath(toPark, true);
                break;
            case DONE:
                setShovel(0.0); // only once parked: any earlier it lifts into the FLOWER
                setFeed(1.0, 1.0, false);
                shooterTarget = 0;
                break;
        }
    }

    @Override
    public void loop() {
        double now = getRuntime(), dt = Range.clip(now - lastSec, 0.005, 0.1);
        lastSec = now;
        follower.update();
        Pose pose = follower.getPose();
        // The TeleOp aims by odometry: it carries on from this pose and this turret zero.
        PoseStorage.save(pose, blue ? Alliance.BLUE : Alliance.RED, null, 0);
        PoseStorage.turretHomeTicks = turretZeroTicks;

        double angle = turretSign * (turret.getCurrentPosition() - turretZeroTicks) / MainTeleOp.TURRET_TICKS_PER_DEGREE;
        double turretPower = turretControl.update(now, angle, pose.getX(), pose.getY(), pose.getHeading(), 0, null);
        turret.setPower(Range.clip(turretPower * turretSign, -1, 1));
        updateShooter(now, dt);

        double inStep = now - stepStart;
        // Stopped moving = arrived (or as close as it will get). Pedro alone waits for an exact end
        // point and heading, and a robot that stalled a degree short sat out the whole timeout.
        boolean moving = follower.getVelocity().getMagnitude() > 2.5
                || Math.abs(Math.toDegrees(follower.getAngularVelocity())) > 8.0;
        if (moving) stillSince = Double.NaN;
        else if (Double.isNaN(stillSince)) stillSince = now;
        boolean settled = inStep > 0.4 && !Double.isNaN(stillSince) && now - stillSince > 0.15;
        boolean driveDone = !POSES_SET || !follower.isBusy() || settled || inStep > DRIVE_TIMEOUT_SEC;
        // Volleys: the stoppers open on entering the step, the feed starts once they are clear.
        boolean shooting = step == Step.SHOOT_1 || step == Step.SHOOT_2 || step == Step.SHOOT_3;
        double feedFor = inStep - MainTeleOp.STOPPER_OPEN_SEC; // how long the feed has been on
        intake.setPower(intakeOn(step, inStep) && !(shooting && feedFor < 0) ? 1.0 : 0.0);
        if (shooting)
            feeder.setPower(feedFor < 0 ? 0.0 : step != Step.SHOOT_3 || TAP_OFF_SEC <= 0
                    || feedFor % (TAP_ON_SEC + TAP_OFF_SEC) < TAP_ON_SEC ? 1.0 : 0.0);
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
                // steady for a moment, or out of patience
                if ((ready && now - readySince > 0.15) || inStep > READY_TIMEOUT_SEC)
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
                // up, down, up, down ... and left down when the time is up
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
        if (!POSES_SET) telemetry.addLine("POSES NOT SET: not driving");
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f", pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading()));
        telemetry.addData("Shooter RPM target/actual", "%.0f / %.0f", shooterTarget, shooterMeasured);
        telemetry.addData("Turret", "%.1f deg, %s", angle, turretControl.status());
        telemetry.update();
    }

    /** The TeleOp's flywheel PIDF (MainTeleOp.updateShooter), with its gains. */
    private void updateShooter(double now, double dt) {
        double ticksPerRev = MainTeleOp.SHOOTER_TICKS_PER_REV;
        shooterMeasured = shooter.getVelocity() * 60.0 / ticksPerRev;
        if (shooterTarget > 0) {
            if (kickUntil < 0) {
                kickUntil = now + MainTeleOp.SHOOTER_KICK_SEC;
                shooterIntegral = 0;
                lastShooterError = 0;
            }
            double ticksTarget = Math.min(shooterTarget, MainTeleOp.SHOOTER_MAX_RPM) * ticksPerRev / 60.0;
            double err = ticksTarget - shooter.getVelocity();
            if (now < kickUntil) shooterPower = 1.0;
            else {
                double p = MainTeleOp.SHOOTER_F * ticksTarget + MainTeleOp.SHOOTER_P * err
                        + MainTeleOp.SHOOTER_D * (err - lastShooterError) / dt;
                shooterIntegral = Range.clip(shooterIntegral + err * dt, -5000, 5000);
                shooterPower = Range.clip(p + MainTeleOp.SHOOTER_I * shooterIntegral, 0, 1);
            }
            lastShooterError = err;
            // Invalid/negative encoder speed means we must not run a blind full-power loop.
            if (now >= kickUntil && shooterPower > 0.6 && shooterMeasured < 150) shooterPower = 0;
        } else {
            kickUntil = -1;
            shooterIntegral = 0;
            lastShooterError = 0;
            shooterPower = 0;
        }
        shooter.setPower(shooterPower);
    }

    private void setFeed(double intakePower, double feederPower, boolean stoppersOpen) {
        setStoppersOpen(stoppersOpen);
        intake.setPower(Range.clip(intakePower, -1, 1));
        feeder.setPower(Range.clip(feederPower, -1, 1));
    }

    /** Shovel angle for driving and picking up: just clear of the tiles. */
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
