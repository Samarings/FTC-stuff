package org.firstinspires.ftc.teamcode.biobuzz;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Every tunable number for the BIOBUZZ robot, in one place.
 *
 * Values marked PLACEHOLDER are unknown and must be measured. Telemetry shows a warning
 * for each placeholder that is still at its default (see {@link #placeholderWarnings()}).
 *
 * Units: field positions in Pedro inches (origin = red-wall/audience corner, +x toward the
 * blue wall, +y toward the far wall, heading 0 = +x, CCW positive). RPM is always
 * motor-encoder RPM.
 *
 * Fields are public static (not final) so Panels can edit them live.
 */
@Configurable
public class RobotConstants {

    // =====================================================================================
    // TURRET MODE
    // =====================================================================================
    /**
     * true  = turret locked facing forward: aim by turning the whole robot (ChassisAimer); the
     *         turret motor is NEVER powered.
     * false = rotating turret (TurretAimer): tracks our up CELL's tag cluster, ±225° with a
     *         360° flip (docs/biobuzz/UNDERHAND_BRIEF.md).
     * Keep true until TURRET_TICKS_PER_DEG is measured (Turret Calibration), then set false.
     * Also change the Limelight's camera pose in its web UI when you switch (see Vision.java).
     */
    public static boolean TURRET_FIXED = true;

    // =====================================================================================
    // HARDWARE NAMES (same as DECODE)
    // =====================================================================================
    public static String INTAKE_NAME = "intake";
    public static String FEEDER_NAME = "feeder";
    public static String SHOOTER_NAME = "shooter";
    public static String LIMELIGHT_NAME = "limelight";
    /** Turret rotation motor. Optional while TURRET_FIXED (missing hardware is fine). */
    public static String TURRET_NAME = "turret";

    // =====================================================================================
    // TURRET ROTATION (never powered while TURRET_FIXED). Cable-wrap safety: no slip ring.
    // Angles: unwrapped degrees from the home mark, + = counter-clockwise seen from above,
    // 0 = camera/shot direction facing robot-forward.
    // =====================================================================================
    /** Flip if turning the turret counter-clockwise (seen from above) makes the angle go DOWN. */
    public static boolean TURRET_REVERSED = false;
    /**
     * Encoder ticks per turret degree. PLACEHOLDER 0 = NOT CALIBRATED: the turret is never
     * powered (limits can't be enforced without it). Measure with Turret Calibration; it
     * should come out near 537.7 (312 RPM motor) x turret gear ratio / 360.
     */
    public static double TURRET_TICKS_PER_DEG = 0.0;
    /** Travel limits from home (team spec ±225°). Hand-check the cables at both ends. */
    public static double TURRET_MIN_DEG = -225.0;
    public static double TURRET_MAX_DEG = 225.0;
    /** A target this far past a limit triggers the 360° flip (stops chatter at the boundary). */
    public static double TURRET_FLIP_HYSTERESIS_DEG = 3.0;
    /** Power tapers linearly to 0 over this distance before a limit. */
    public static double TURRET_SLOW_ZONE_DEG = 20.0;
    /** The limits also apply to where the turret will be this much later at its current speed. */
    public static double TURRET_LIMIT_LOOKAHEAD_S = 0.1;
    /** Angle outside [MIN - this, MAX + this] = encoder fault (stop until re-zeroed). */
    public static double TURRET_FAULT_BEYOND_DEG = 20.0;
    /** Max turret power in every mode (the manual stick is scaled to this). */
    public static double TURRET_MAX_POWER = 0.5;
    // PIDF on the turret encoder angle. PLACEHOLDER gains: tune with "Turret PIDF Tuner".
    public static double TURRET_KP = 0.02;   // power per degree of error
    public static double TURRET_KI = 0.0;    // power per degree-second
    public static double TURRET_KD = 0.0005; // power per degree/second of turret speed (damping)
    /** Static friction: added as sign(error) * KF outside the deadband. */
    public static double TURRET_KF = 0.0;
    /**
     * Counter-rotation while the chassis turns: feeds forward -(robot turn rate). 1.0 = the
     * power that spins the unloaded motor at exactly that speed (free speed below); 0 = off.
     */
    public static double TURRET_KV = 1.0;
    /** goBILDA 312 RPM motor free speed in encoder ticks/s (537.7 ticks per output rev). */
    public static final double TURRET_MOTOR_FREE_TICKS_S = 312.0 / 60.0 * 537.7;
    public static double TURRET_INTEGRAL_CLAMP = 30.0; // degree-seconds
    public static double TURRET_DEADBAND_DEG = 0.5;
    /** "Aimed" also needs the turret slower than this. */
    public static double TURRET_AIMED_MAX_RATE_DEG_S = 30.0;
    /** Stall: |power| above this but the turret moved less than STALL_MIN_DEG for STALL_TIME_S. */
    public static double TURRET_STALL_POWER = 0.3;
    public static double TURRET_STALL_MIN_DEG = 1.0;
    public static double TURRET_STALL_TIME_S = 0.3;
    /** Current fault (amps); 0 = disabled. PLACEHOLDER: set after measuring normal current. */
    public static double TURRET_STALL_CURRENT_A = 0.0;
    /** Faster than this between two loops = impossible encoder jump (fault). PLACEHOLDER. */
    public static double TURRET_MAX_PLAUSIBLE_DEG_S = 1000.0;
    /** Margin subtracted from the hand-measured cable limits when suggesting soft limits. */
    public static double TURRET_CAL_SAFETY_MARGIN_DEG = 15.0;

    // =====================================================================================
    // ROBOT SIZE (PLACEHOLDER: 18 in starting cube; measure the real frame)
    // =====================================================================================
    public static double ROBOT_HALF_LENGTH_IN = 9.0;
    public static double ROBOT_HALF_WIDTH_IN = 9.0;

    // =====================================================================================
    // FLYWHEEL (one goBILDA 5203 on the turret)
    // =====================================================================================
    public static double SHOOTER_TICKS_PER_REV = 28.0;
    /** Motor's physical top speed. RPM_CAP may never exceed this. */
    public static final double RPM_HARD_MAX = 6000.0;
    /** Normal operating cap. Raise (never above 6000) only if far shots fall short. */
    public static double RPM_CAP = 3500.0;
    public static boolean SHOOTER_REVERSED = false;

    // Custom PIDF in power units (from DECODE MainTeleop). Re-tune kF for the new wheels/hood.
    public static double SHOOTER_KP = 0.015;
    public static double SHOOTER_KI = 0.0;
    public static double SHOOTER_KD = 0.0001;
    public static double SHOOTER_KF = 0.000422143;
    public static double SHOOTER_INTEGRAL_CLAMP = 5000.0;

    /** Open-loop idle (TeleOp only), ramped to avoid brownouts. */
    public static double IDLE_RPM = 1200.0;
    public static double SHOOTER_RAMP_PER_SEC = 3.0;

    /** Kick at full power for this long when spinning up from stopped. */
    public static double SHOOTER_KICK_SEC = 0.15;

    /** "Ready" band: measured RPM within this many RPM of the target... */
    public static double SHOOTER_READY_TOL_RPM = 120.0;
    /** ...for this many consecutive loops. */
    public static int SHOOTER_READY_LOOPS = 4;

    /** Shooter cuts off if it's at >= 60% power but reads < 150 RPM for this long. */
    public static double SHOOTER_FAULT_TIME_S = 1.0;

    /** Shot detection: a drop this far below target while feeding counts as one launched ball. */
    public static double SHOT_DIP_RPM = 250.0;
    /** The detector re-arms once RPM is back within this band. */
    public static double SHOT_REARM_RPM = 120.0;

    // RPM tables: distance (in, turret axis to CELL opening, horizontal) -> motor RPM.
    // PLACEHOLDER: straight line ~2000 RPM at 1 ft to 3500 at max range. Fill these from
    // ShooterTuning. Distances must increase.
    public static double[] POLLEN_DIST_IN = {12, 36, 60, 84, 108, 132};
    public static double[] POLLEN_RPM = {2000, 2250, 2500, 2750, 3000, 3250};
    public static double[] NECTAR_DIST_IN = {12, 36, 60, 84, 108, 132};
    public static double[] NECTAR_RPM = {2000, 2250, 2500, 2750, 3000, 3250};

    // =====================================================================================
    // INTAKE / FEEDER (no servos: the feeder motor gates balls into the flywheel)
    // =====================================================================================
    public static boolean INTAKE_REVERSED = true;   // DECODE: REVERSE
    public static boolean FEEDER_REVERSED = false;  // flipped again 2026-11-28 (team changed the feeder's direction on the robot): + pushes balls IN toward the flywheel

    public static double INTAKE_COLLECT_POWER = 1.0;
    /**
     * Feeder power while intaking. No stopper servos: the feeder motor is the only thing
     * keeping balls out of the flywheel, so keep this 0 (or slightly negative to hold balls
     * back) unless the mechanism can stage balls without reaching the flywheel.
     */
    public static double FEEDER_COLLECT_POWER = 0.0;
    public static double INTAKE_EJECT_POWER = 1.0;
    public static double FEEDER_EJECT_POWER = 1.0;

    // Pulsed feed while shooting (DECODE AUTO values)
    public static double FEED_INTAKE_POWER = 1.0;
    public static double FEED_FEEDER_POWER = 1.0;
    public static double FEED_PULSE_ON_SEC = 0.11;
    public static double FEED_PULSE_OFF_SEC = 0.08;


    /** G407: never control more than this many scoring elements. */
    public static int MAX_BALLS = 4;
    /** Balls held at the start of AUTO (G304: exactly 4 pre-loads). */
    public static int PRELOAD_BALLS = 4;

    /**
     * Which way the intake faces, relative to robot forward (the shooter/camera side).
     * 0 = intake at the front, 180 = intake at the back. 180 comes from the GARDEN start
     * (heading 90° with the intake facing the GARDEN); confirm on the robot.
     */
    public static double INTAKE_HEADING_OFFSET_DEG = 180.0;


    // =====================================================================================
    // CAMERA (Limelight 3A on the LL Mount at the back of the turret, on the centerline; the
    // shot leaves in the camera's direction). Numbers from the "underhand maybe" CAD.
    // =====================================================================================
    /** Lens height above the tiles. PLACEHOLDER estimate; measure on the built robot. */
    public static double CAMERA_HEIGHT_M = 0.325;
    /** Camera pitch above horizontal (the LL Mount plate is 20° off vertical). */
    public static double CAMERA_PITCH_DEG = 20.0;
    /** Lens forward of the turret yaw axis. PLACEHOLDER (hole-pattern center): tape-measure the lens. */
    public static double CAMERA_FORWARD_OF_TURRET_M = 0.094;

    /**
     * Turret yaw axis relative to the robot rotation center, inches (forward, left).
     * PLACEHOLDER (0, 0): tape-measure it.
     */
    public static double TURRET_AXIS_OFFSET_FWD_IN = 0.0;
    public static double TURRET_AXIS_OFFSET_LEFT_IN = 0.0;

    public static int APRILTAG_PIPELINE = 0;

    /**
     * Limelight field frame -> Pedro frame. Pedro = rotate(LL meters * 39.37, this angle)
     * + the field centre (Field.CENTER_IN); Pedro heading = LL yaw + this angle. 0 means the BIOBUZZ field map was
     * built with origin at field center, +x toward the blue wall, +y toward the far wall.
     * VERIFY with LocalizationTest (park facing +x at a known spot).
     */
    public static double LL_TO_PEDRO_ROTATION_DEG = 0.0;

    // =====================================================================================
    // FIELD (red-side values; blue = rotate180). Confirm everything from field CAD.
    // =====================================================================================
    // Checked 2026-11-28 against the manual's HIVE model and the Pedro visualizer's field
    // image, on the real 141.5 in field: the HIVES are 25.5 in apart about the centre (70.75),
    // and an up CELL's opening point is 17.37 in from the pivot line. The same numbers as
    // TurretTracker (HIVE_X_RED_IN, OPENING_FROM_PIVOT_IN, FIELD_SIZE_IN). Were 59.3 / 56.6 / 87.4.
    public static double RED_HIVE_PIVOT_X = 58.0;
    public static double RED_AUDIENCE_CELL_X = 58.0;
    public static double RED_AUDIENCE_CELL_Y = 53.4;
    public static double RED_FAR_CELL_X = 58.0;
    public static double RED_FAR_CELL_Y = 88.1;

    /** Up CELL opening: bottom lip ~54 in (team), top ~65.6 in (manual). */
    public static double CELL_OPENING_BOTTOM_IN = 54.0;
    public static double CELL_OPENING_TOP_IN = 65.6;
    /** Half-width used for the aim tolerance (opening is ~20 in wide; keep a margin). */
    public static double CELL_AIM_HALF_WIDTH_IN = 6.0;
    /** Height of the downward-facing tag cluster. PLACEHOLDER estimate (brief: ~45 in). */
    public static double TAG_CLUSTER_HEIGHT_IN = 45.0;

    /** HIVE frame footprint (obstacle), centered on the field's centre. */
    public static double HIVE_FRAME_SIZE_X_IN = 49.5;
    public static double HIVE_FRAME_SIZE_Y_IN = 39.0;
    /** Extra clearance around the HIVE frame for path checks. */
    public static double HIVE_CLEARANCE_IN = 2.0;

    // =====================================================================================
    // AIMING (AIM_KP..AIM_DEADBAND_DEG: chassis aim, only used while TURRET_FIXED)
    // =====================================================================================
    public static double AIM_KP = 0.025;          // turn power per degree (retune: new robot)
    public static double AIM_KD = 0.0015;
    public static double AIM_MAX_POWER = 0.7;
    public static double AIM_FINE_MAX_POWER = 0.30;
    public static double AIM_FINE_ZONE_DEG = 4.0;
    public static double AIM_DEADBAND_DEG = 0.5;
    /** Aimed = cluster center this many degrees RIGHT of the crosshair (cluster vs opening center). */
    public static double AIM_TX_OFFSET_DEG = 0.0;
    /** EMA filter on the Limelight aim correction (DECODE 0.35). */
    public static double TX_EMA_ALPHA = 0.35;
    /** The aim error must stay inside the tolerance this many loops in a row. */
    public static int AIMED_LOOPS = 3;
    /** Max robot turn rate allowed while launching. */
    public static double SHOOT_MAX_TURN_RATE_DEG_S = 30.0;
    /** Max robot speed while launching (stationary shots first; raise with shoot-while-moving). */
    public static double SHOOT_MAX_SPEED_IN_S = 10.0;
    /** Don't shoot closer than this (target leaves the camera frame; steep shot). PLACEHOLDER. */
    public static double MIN_SHOT_DIST_IN = 24.0;
    /** Optional: fuse Limelight-measured distance into the solver (0 = odometry only). */
    public static double VISION_DISTANCE_WEIGHT = 0.0;

    // Shoot-while-moving (v2). Off until stationary shots work.
    public static boolean SHOOT_WHILE_MOVING = false;
    public static double TIME_OF_FLIGHT_S = 0.6; // PLACEHOLDER

    // =====================================================================================
    // TIP TRACKING
    // =====================================================================================
    public static int BALLS_TO_TIP = 8;
    /** Pause shooting this long after a TIP while the HIVE swings. */
    public static double TIP_SETTLE_S = 1.25;
    /** Frames the new cluster must be seen before a TIP is confirmed. */
    public static int TIP_CONFIRM_FRAMES = 4;

    // =====================================================================================
    // LOCALIZATION: Limelight MegaTag2 corrections (x/y only)
    // =====================================================================================
    public static boolean VISION_CORRECTIONS_ENABLED = true;
    public static int VISION_MIN_TAGS = 2;
    public static double VISION_MAX_AVG_DIST_M = 2.2;
    public static double VISION_MAX_STALENESS_MS = 100.0;
    public static double VISION_MAX_SPEED_IN_S = 15.0;
    public static double VISION_MAX_TURN_RATE_DEG_S = 45.0;
    /** The camera rides on the turret: no pose fixes while the turret turns faster than this. */
    public static double VISION_MAX_TURRET_RATE_DEG_S = 60.0;
    /** Reject vision within this long of any HIVE motion (ours or the opponent's). */
    public static double VISION_TIP_BLACKOUT_S = 2.0;
    public static double ODOM_HISTORY_S = 0.5;
    public static int VISION_WINDOW_MIN_FRAMES = 5;
    public static int VISION_WINDOW_MAX_FRAMES = 10;
    public static double VISION_WINDOW_MAX_AGE_S = 1.0;
    public static double VISION_CORRECTION_PERIOD_S = 2.5;
    public static double VISION_MIN_OFFSET_IN = 0.5;
    public static double VISION_PARTIAL_MAX_IN = 12.0;
    public static double VISION_ALPHA = 0.6;
    public static int VISION_BIG_AGREE_WINDOWS = 3;
    public static double VISION_BIG_AGREE_IN = 2.0;

    // =====================================================================================
    // AUTO
    // =====================================================================================
    /** Start the drive to the LOADING ZONE no later than this (measure drive times!). */
    public static double AUTO_PARK_DEADLINE_S = 25.0;
    /** Stop shooter/intake/feeder at this time. */
    public static double AUTO_MECH_STOP_S = 29.5;
    public static double AUTO_SHOOT_STEP_TIMEOUT_S = 4.5;
    public static double AUTO_INTAKE_DWELL_S = 1.2;
    public static double AUTO_DRIVE_STEP_TIMEOUT_S = 5.0;
    /** Slow speed for creeping into POLLEN sources. */
    public static double AUTO_INTAKE_DRIVE_POWER = 0.45;
    /** Re-issue the hold-point when the aim heading moves more than this. */
    public static double AUTO_REHOLD_DEG = 0.75;
    /** Rate limit for Limelight tx fine-correction of the hold heading (deg per second). */
    public static double AUTO_TX_CORRECT_DEG_S = 20.0;

    // =====================================================================================
    // TELEOP
    // =====================================================================================
    public static double TELEOP_SLOW_SCALE = 0.4;
    public static double TELEOP_TURN_SCALE = 0.8;
    /** RPM change per button press everywhere (TeleOp trim, Shooter Tuning, PIDF Tuner). */
    public static double RPM_ADJUST_STEP = 50.0;
    public static double TELEOP_LENGTH_S = 120.0;

    // =====================================================================================
    // HEADING HOLD (TeleOp): PIDF on the Pinpoint heading while the driver isn't turning.
    // Output is a turn command (+ = counter-clockwise). PLACEHOLDER gains: tune with "PIDF Tuner".
    // =====================================================================================
    public static boolean HEADING_HOLD_ENABLED = true;
    public static double HOLD_KP = 0.02;            // turn power per degree of error
    public static double HOLD_KI = 0.0;             // per degree-second
    public static double HOLD_KD = 0.001;           // per degree/second
    /** Static-friction feedforward: added as sign(error) * HOLD_KF outside the deadband. */
    public static double HOLD_KF = 0.0;
    public static double HOLD_INTEGRAL_CLAMP = 20.0; // degree-seconds
    public static double HOLD_DEADBAND_DEG = 0.75;
    public static double HOLD_MAX_POWER = 0.5;
    /** Driver turn stick below this counts as "not turning". */
    public static double HOLD_STICK_DEADBAND = 0.05;
    /** After the stick is released, lock the heading once turning slows below this... */
    public static double HOLD_CAPTURE_RATE_DEG_S = 30.0;
    /** ...or after this long, whichever comes first. */
    public static double HOLD_CAPTURE_DELAY_S = 0.3;

    // =====================================================================================

    /** Hard-clamped flywheel cap: RPM_CAP, but never above the motor's 6000. */
    public static double rpmCap() {
        return Math.max(0.0, Math.min(RPM_CAP, RPM_HARD_MAX));
    }

    /** One line per placeholder still at its default, for telemetry. */
    public static java.util.List<String> placeholderWarnings() {
        java.util.List<String> w = new java.util.ArrayList<>();
        if (TURRET_AXIS_OFFSET_FWD_IN == 0.0 && TURRET_AXIS_OFFSET_LEFT_IN == 0.0)
            w.add("TURRET_AXIS_OFFSET is (0,0): tape-measure it");
        if (CAMERA_HEIGHT_M == 0.325) w.add("CAMERA_HEIGHT_M is the 0.325 m estimate");
        if (TAG_CLUSTER_HEIGHT_IN == 45.0) w.add("TAG_CLUSTER_HEIGHT_IN is the 45 in estimate");
        if (RED_AUDIENCE_CELL_Y == 56.6 && RED_FAR_CELL_Y == 87.4)
            w.add("CELL positions unverified (conflict with 18.8 in spacing)");
        if (POLLEN_RPM[0] == 2000 && POLLEN_RPM[POLLEN_RPM.length - 1] == 3250)
            w.add("POLLEN RPM table is the placeholder line");
        if (ROBOT_HALF_LENGTH_IN == 9.0 && ROBOT_HALF_WIDTH_IN == 9.0)
            w.add("Robot size is the 18 in cube placeholder");
        if (org.firstinspires.ftc.teamcode.pedroPathing.Constants.localizerConstants.forwardPodY == 0.0
                && org.firstinspires.ftc.teamcode.pedroPathing.Constants.localizerConstants.strafePodX == 0.0)
            w.add("Pinpoint pod offsets are (0,0): measure them (pedroPathing/Constants.java)");
        if (TURRET_FIXED) w.add("TURRET_FIXED: turret unpowered, aiming with the chassis (run Turret Calibration)");
        else if (TURRET_TICKS_PER_DEG == 0.0) w.add("TURRET_TICKS_PER_DEG not set: turret stays unpowered");
        return w;
    }
}
