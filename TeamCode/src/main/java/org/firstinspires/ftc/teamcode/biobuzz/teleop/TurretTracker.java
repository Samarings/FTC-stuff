package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import java.util.ArrayDeque;

/**
 * Turret aiming for the BIOBUZZ HIVE, with no hardware in it so it can be run against a
 * simulated robot (TeamCode/src/test/run-tracker-sim.sh). MainTeleOp feeds it the turret
 * angle, the odometry pose and the Limelight's tags, and applies the power it returns.
 *
 * How it aims:
 *  - Every camera frame is used once. Each tag is placed on the floor from where the robot and
 *    turret were when the picture was taken (odometry + turret history).
 *  - The tags give the cluster center; the aim point is the CELL's opening, a little way out
 *    from the tags (manual TU10 Fig. 9-10 / 9-15). That point is remembered on the field for
 *    each CELL, averaged over many frames, and the turret aims at it by odometry. So the aim
 *    stays put between frames, while turning, and when the tags drop out.
 *  - Which CELL is up comes from how high its tags are, not from which tags are visible: both
 *    CELLS' tags face down and both can be in view at once.
 *
 * It also checks, from what the camera sees while things move, the two signs nobody can read
 * off the code: which way the turret encoder counts relative to the robot's heading, and
 * which way the camera's tx runs. A wrong one makes odometry fight the camera.
 *
 * With {@link #ODOMETRY_ONLY} the pose handed in is the robot's field pose, the openings are
 * fixed field points, and the turret is turned to face them. Camera frames, if any are given,
 * still build the map above. It is used to check the pose now and then
 * ({@link #poseCorrection}) and, with {@link #CAMERA_AIM}, as the spot to point at while the
 * camera has the opening in its picture. No frames: plain odometry.
 */
public final class TurretTracker {

    // ------------------------------------------------------------------ tunables
    // (MainTeleOp copies its Panels values into these every loop.)

    /** Team-confirmed: the turret angle that centers a tag is angle - AIM_DIRECTION * tx. */
    public static int AIM_DIRECTION = -1;
    /**
     * +1: turret angle counts counter-clockwise like the heading. -1: clockwise. 0: start from
     * AIM_DIRECTION, which is what an upright camera implies. Only the starting guess when
     * AUTO_SIGNS is on.
     */
    public static int ODOM_SIGN = 0;
    /** Correct AIM_DIRECTION / ODOM_SIGN by themselves when the camera proves them wrong. */
    public static boolean AUTO_SIGNS = true;

    public static double KP = 0.018, KI = 0.0, KD = 0.0008, KF = 0.0;
    /** Power per deg/s the aim point moves (robot turning or driving past). */
    public static double KV = 0.001;
    /** Turret stopped short of the target: add power at this rate until it moves. 0 = off. */
    public static double STALL_BOOST_PER_SEC = 0.5, STALL_BOOST_MAX = 0.30;
    public static double AIM_TRIM_DEG = 0.0;

    public static double LIMIT_DEG = 190.0, SOFT_ZONE_DEG = 25.0, LIMIT_LOOKAHEAD_S = 0.12;
    public static double MANUAL_POWER = 0.35, DEADBAND_DEG = 0.8;
    /**
     * Once on target, stay put until the error is this many times the deadband. Without it every
     * small wobble in what the camera sees restarts the turret and it twitches.
     */
    public static double HOLD_BAND = 1.6;

    /** Turret yaw axis relative to the odometry point, robot frame, inches. */
    public static double AXIS_FWD_IN = 0.0, AXIS_LEFT_IN = 0.0;
    /** Limelight lens: ahead of the yaw axis, above the tiles, pitched up. */
    public static double CAMERA_FWD_IN = 3.70, CAMERA_HEIGHT_IN = 12.8, CAMERA_PITCH_DEG = 20.0;

    /** Tag cluster center above the tiles on the up / down CELL (manual TU10, 30 deg rocker). */
    public static double TAG_HEIGHT_UP_IN = 49.9, TAG_HEIGHT_DOWN_IN = 35.0;
    /** Opening (aim point) out from the tag cluster center, square to the tag row. */
    public static double ENTRY_OFFSET_IN = 4.3;
    /** Up CELL's opening to the DOWN CELL's tag cluster center, along the floor, through the HIVE. */
    public static double CELL_SPAN_IN = 29.05;
    /**
     * Point the turret at a spot this far behind the opening point (toward field center, into
     * the CELL). Aim only: the distance is still measured to the opening point, so RPM tuning
     * does not move. Nothing square-on, a growing turn toward the HIVE on a diagonal.
     */
    public static double AIM_DEEPER_IN = 0.0;

    /**
     * Aim at the selected CELL from the OTHER CELL's tags when its own are out of the picture
     * (which is the normal case close in and from the front) without first having seen both CELLS
     * together. Turn off only for practice with a lone tag cluster that is not on a HIVE.
     */
    public static boolean AIM_FROM_OTHER_CELL = true;
    /**
     * Let the Limelight-scale and odometry-travel checks change what the tracker uses. Off: they
     * only report. (Each change wipes the remembered aim points, so a check that keeps changing
     * its mind would make the turret drop its lock.)
     */
    public static boolean APPLY_SCALE_CHECK = false, APPLY_ODOMETRY_CHECK = false;
    public static boolean AUTO_CELL_SWITCH = true;
    public static double CELL_SWITCH_SEC = 0.5;
    public static boolean AUTO_SCAN = true;
    public static double SCAN_DEG_PER_SEC = 90.0;
    /**
     * Aimed where the tags should be, close enough to read them, frames arriving, and no tags
     * for this long: the remembered point is wrong, look again. Long, because a blocked view is
     * far more common than a wrong point and odometry holds the aim through it.
     */
    public static double LOST_SEC = 10.0;
    /**
     * Odometry travel correction to start with, forward and sideways: 1 = trust it, -1 = that
     * direction counts backwards. The tracker works this out itself from the camera once the
     * robot has driven a little with tags in view; set it here to have it right from the start.
     */
    public static double ODO_FIX_FWD = 1.0, ODO_FIX_SIDE = 1.0;
    /** How fast the remembered aim point may wander against odometry (drift), in^2 per second. */
    public static double TARGET_DRIFT_IN2_PER_SEC = 0.3;

    /**
     * Aim by odometry alone. The pose given to update() must then be the robot's real field pose
     * (Pedro frame: inches, origin at the red-wall / audience corner, +x toward the blue wall,
     * +y toward the far wall, heading 0 = +x), and ODOM_SIGN must be set: there is no camera to
     * work it out from. The camera never switches the CELL; frames are optional and are used
     * by poseCorrection() and, with CAMERA_AIM, to point at the camera's spot for the opening.
     */
    public static boolean ODOMETRY_ONLY = false;
    /**
     * ODOMETRY_ONLY, re-locating from the camera: at most one pose correction every this many
     * seconds (0 = never), each a fraction of what the camera says (GAIN across the line of
     * sight, where the camera is exact and the aim is decided; RANGE_GAIN along it, where the
     * camera's distance is its weak side: tilt, tag size), and only when
     *  - the robot is standing or only creeping (under RELOCALIZE_STILL_IN of travel and
     *    RELOCALIZE_STILL_DEG of turning, robot or turret, in the last half second),
     *  - the camera has placed our up CELL's opening at least MIN_FIXES times, and is seeing it
     *    now, from no more than MAX_DIST_IN away,
     *  - the two disagree by more than MIN_IN (less is noise) and less than MAX_IN (more is a
     *    camera gone wrong, or the wrong CELL selected: left for the driver).
     */
    public static double RELOCALIZE_SEC = 3.0, RELOCALIZE_GAIN = 0.5, RELOCALIZE_RANGE_GAIN = 0.15;
    public static int RELOCALIZE_MIN_FIXES = 25;
    // Opened up on 2026-11-28 so the camera gets its say on the far half of the field too
    // (it was 110 in away at most, 24 in of disagreement at most, 2 tags, and dead still:
    // 1.5 in / 3 deg): one tag is enough, from anywhere on the field, while creeping.
    public static double RELOCALIZE_MAX_DIST_IN = 170.0, RELOCALIZE_MIN_IN = 0.75, RELOCALIZE_MAX_IN = 36.0;
    public static double RELOCALIZE_STILL_IN = 4.0, RELOCALIZE_STILL_DEG = 10.0;
    public static int RELOCALIZE_MIN_TAGS = 1;
    /**
     * Where the HIVE is, for ODOMETRY_ONLY (manual TU10 Fig. 9-10): the red HIVE's centerline x
     * (blue = 144 - this), and how far the up CELL's opening point is from the pivot at y = 72
     * (the lip is 19.27 in out, the entry point 1.9 in back from it).
     */
    public static double HIVE_X_RED_IN = 59.25, OPENING_FROM_PIVOT_IN = 17.37;
    /**
     * Wall to wall, in the same inches as the pose. The numbers above are the manual's, on its
     * nominal 144 in field with the HIVES about the centre at 72; a pose measured from the real
     * walls (the AUTO's are, on 141.5 in) has the centre at half of THIS, and the HIVES move
     * with it. 144 = the manual's field as it stands.
     */
    public static double FIELD_SIZE_IN = 144.0;

    /**
     * ODOMETRY_ONLY, the camera helping the aim: while the camera has our up CELL's opening
     * placed (the same conditions as for re-locating, and within RELOCALIZE_MAX_IN of where
     * odometry puts it), the turret points at the camera's spot, not odometry's. It comes in
     * over CAMERA_AIM_IN_S when the tags appear and goes back to plain odometry over
     * CAMERA_AIM_OUT_S once they are gone (the spot is remembered meanwhile). No tags, or a
     * camera that sees nothing: plain odometry, as before. The distance (RPM) always comes
     * from odometry: the camera's range is its weak side.
     */
    public static boolean CAMERA_AIM = true;
    public static double CAMERA_AIM_IN_S = 0.3, CAMERA_AIM_OUT_S = 3.0;

    // ------------------------------------------------------------------ inputs

    /** One AprilTag as the Limelight reports it. */
    public static final class Tag {
        public int id;
        /** Limelight tx, degrees. */
        public double txDeg;
        /** Tag center in camera space, inches: X right, Y down, Z out of the lens. */
        public double x, y, z;
        public double area;
    }

    /** One Limelight result. The same frame may be handed in on many loops. */
    public static final class Frame {
        /** The Limelight's own frame timestamp; changes only on a new camera frame. */
        public double timestampMs;
        /** Age of the frame now: staleness + capture + targeting latency. */
        public double latencyMs;
        public Tag[] tags = new Tag[0];
    }

    // ------------------------------------------------------------------ fixed numbers

    /** Tag centers along the row, by (ID - first ID of the cluster). Manual Fig. 9-15. */
    private static final double[] STRIP_IN = {-6.5, -2.75, 2.75, 6.5};
    private static final double FRAME_TIMEOUT_S = 0.35, TAG_FRESH_S = 0.30;
    /** Row direction is only learned from tags spread at least this wide (sum of squares). */
    private static final double STRIP_FIT_MIN_SS = 30.0;
    private static final double SIGN_MARGIN = 60.0;
    /** Camera pitches tried when measuring it from the HIVE: 8..36 deg. */
    private static final int PITCH_MIN = 8, PITCH_N = 29;
    private static final double[] PITCH_SIN = new double[PITCH_N], PITCH_COS = new double[PITCH_N];

    static {
        for (int j = 0; j < PITCH_N; j++) {
            PITCH_SIN[j] = Math.sin(Math.toRadians(PITCH_MIN + j));
            PITCH_COS[j] = Math.cos(Math.toRadians(PITCH_MIN + j));
        }
    }

    // ------------------------------------------------------------------ state

    private boolean auto = false, blue = false, audience = true;

    private int aim = -1, sigma = 1, cfgAim = 0, cfgSigma = 0;
    private boolean sigmaProven = false;
    /** How sigma was settled: 0 not yet, 1 from the camera being upright, 2 from watching motion. */
    private int sigmaSource = 0;
    /** +1 camera upright (Y down), -1 upside down. */
    private int camUp = 1;
    private double costUpright = 0, costInverted = 0;
    private int heightSamples = 0;
    /**
     * The camera's real pitch, measured: the two CELLS of a HIVE are a known height apart, and
     * only the right pitch (and the right way up) reproduces that step at every distance.
     * [0] = upright, [1] = upside down; one entry per candidate pitch.
     */
    private final double[][] pitchCost = new double[2][PITCH_N];
    private int pitchSamples = 0;
    private boolean calibrated = false;
    private double pitchUse = Double.NaN, cfgPitch = Double.NaN;
    /** Correction to measured tag heights for a camera height that is not what the config says. */
    private double heightBias = 0;
    /**
     * How much too big (or small) the Limelight's 3D distances are. The outer tags of a row are
     * 13 in apart whatever the camera thinks; if it reports them 26 in apart, every distance it
     * gives is doubled (usually the tag size typed into the pipeline is wrong). Measured from
     * rows seen roughly square-on, then divided out of every tag position.
     */
    private double scaleEstimate = 1.0, scaleUse = 1.0;
    private int scaleSamples = 0;
    /**
     * Latched once both CELLS of a HIVE have been seen in one picture about 15 in apart in
     * height and 25 in apart on the floor. Until then tag heights are not trusted for anything:
     * a practice tag on a wall can sit at a HIVE-like height.
     */
    private boolean official = false;
    private int hiveHits = 0;

    private static final class Sample {
        double t, x, y, h, turret;
        /** Odometry exactly as reported (x, y above are after the travel correction). */
        double rawX, rawY;
    }

    private final ArrayDeque<Sample> history = new ArrayDeque<>();

    // remembered aim point per CELL (0 audience, 1 far), odometry frame
    private final double[] px = {Double.NaN, Double.NaN}, py = {Double.NaN, Double.NaN};
    private final int[] fixes = {0, 0}, outliers = {0, 0};
    // how well that point is known: covariance (in^2), and when it was last updated
    private final double[] cxx = {0, 0}, cxy = {0, 0}, cyy = {0, 0}, lastFix = {0, 0};
    private final double[] lastSeen = {Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY};
    private final double[] tagHeight = {Double.NaN, Double.NaN};
    /** Last time the selected CELL was placed from the OTHER CELL's tags. */
    private double derivedSeen = Double.NEGATIVE_INFINITY;
    /**
     * What the camera says on top of the map, in turret degrees: where this frame saw the
     * opening minus where the remembered point says it is. The encoder cannot see gear backlash
     * or a turret that is not exactly over the odometry point; the camera, riding on the turret,
     * can. So the aim follows the camera frame by frame and the map fills in between frames and
     * when the tags are hidden.
     */
    private double aimBias = 0;
    private double biasX = 0, biasY = 0, biasH = 0;
    /** The same for distance, inches: what the camera measures minus what the map says. */
    private double distBias = 0;

    // Odometry check: how far the camera says the robot moved (the HIVE stands still) against
    // how far odometry says, along the robot's forward and sideways. 1 = agree, -1 = that
    // direction counts backwards, far from 1 = wrong pod size or offsets.
    private Sample odoRef = null;
    private double odoRefVx, odoRefVy;
    private final double[] odoNum = new double[2], odoDen = new double[2];
    /**
     * Travel correction in use, {forward, sideways}: the tracker keeps its own position by
     * adding up odometry's steps times these. 1, 1 unless the camera has shown odometry to be
     * counting a direction backwards or at the wrong size.
     */
    private final double[] odoFix = {1.0, 1.0};
    private double ownX = Double.NaN, ownY = Double.NaN, lastRawX, lastRawY, lastRawH;
    private double cfgFixF = Double.NaN, cfgFixS = Double.NaN;
    // field +x direction (along the tag rows) in the odometry frame
    private double fieldXx = Double.NaN, fieldXy = Double.NaN;
    // running sum of every clue to that direction, and how much evidence is in it
    private double fieldSumX = 0, fieldSumY = 0, fieldWeight = 0;

    // TIP evidence
    private int evidenceCell = -1;
    private double evidenceSince = 0, evidenceLast = Double.NEGATIVE_INFINITY;

    // sign check
    private final double[] prevTx = new double[16], prevRho = new double[16];
    private final boolean[] prevSeen = new boolean[16];
    private Sample prevCapture = null;
    /** Misfit of each sign pair (camera k, turret g): ++, +-, -+, --. */
    private final double[] signErr = new double[4];
    private String signNote = "not checked yet (turn the robot with tags in view)";

    // frames
    private double lastFrameTs = Double.NaN, lastFrameS = Double.NEGATIVE_INFINITY;
    private boolean frameFresh = false;
    private int tagCount = 0, rawTagCount = 0, bestTagId = -1;
    private double visionErrorDeg = Double.NaN, centerXIn = Double.NaN;

    // control
    private double targetDeg = 0, integral = 0, lastError = 0;
    private double lastS = Double.NaN, lastAngle = Double.NaN, rateDegS = 0;
    private double targetRate = 0;
    private boolean tracking = false, frameThisLoop = false, settled = false;
    private double stallBoost = 0, stallRefAngle = Double.NaN, stallRefS = 0;
    private double lostSince = Double.NaN;
    private boolean scanning = false, parked = false;
    private double scanTarget = 0, parkX, parkY, parkH;
    private int scanDir = 0, scanTurns = 0;

    private double distanceIn = Double.NaN, shotAngleDeg = Double.NaN;
    /** 0..1: how much of the aim is the camera's spot (ODOMETRY_ONLY with CAMERA_AIM). */
    private double camWeight = 0, camShiftIn = 0;
    private String state = "MANUAL";
    private double fixedDeg = Double.NaN;

    // Cable safety: real power with no movement means a jam or a dead encoder.
    private boolean faulted = false;
    private double guardAngle = Double.NaN, guardSince = Double.NaN;
    /** After a cut-out in auto, try again by itself this long later (only with the camera's word, see guard). */
    private static final double RETRY_REST_S = 1.0;
    private double faultSince = Double.NaN;

    // re-locating from the camera (ODOMETRY_ONLY)
    private double relocNotBefore = 0, relocLastS = Double.NaN, relocDx = 0, relocDy = 0;
    private int relocCount = 0;
    private String relocWhy = "no camera frames";
    private boolean guardInView = true, retryOk = false;

    // ------------------------------------------------------------------ small API

    public void setAuto(boolean on) {
        if (on != auto) toggleAuto();
    }

    public void toggleAuto() {
        auto = !auto;
        resetPid();
        scanning = false;
        tracking = false;
        lostSince = Double.NaN;
        clearFault();
    }

    /** The driver asks again after a fault: clears it and keeps the mode. */
    public void clearFault() {
        faulted = false;
        // (not guardSince = NaN: that left the stall check switched off until the turret moved)
        guardAngle = Double.NaN;
    }

    public boolean isAuto() { return auto; }

    /**
     * Hold a fixed turret angle (encoder degrees, 0 = where it sat at INIT) instead of tracking
     * tags: for autonomous steps that pre-aim. Needs auto on. NaN goes back to tracking. The
     * travel limits, friction push and stall cutoff all still apply.
     */
    public void holdAngle(double deg) {
        boolean same = deg == fixedDeg || Double.isNaN(deg) && Double.isNaN(fixedDeg);
        if (same) return;
        fixedDeg = deg;
        tracking = false;
        scanning = false;
        resetPid();
    }

    /** How far the turret is from the angle being held or tracked, degrees. */
    public double getTargetErrorDeg(double angleDeg) { return targetDeg - angleDeg; }
    /** Power was cut because the turret did not move under power. Cleared by toggling auto. */
    public boolean isFaulted() { return faulted; }
    public boolean isAudienceSide() { return audience; }
    public int getFirstTag() { return blue ? (audience ? 38 : 42) : (audience ? 34 : 30); }
    public double getDistanceIn() { return distanceIn; }
    public double getShotAngleDeg() { return shotAngleDeg; }
    /** How far the camera is moving the aim point from where odometry puts it, inches (0 = plain odometry). */
    public double getCameraAimIn() { return camShiftIn; }
    /** How fast the turret's target is moving, deg/s: what the KV feedforward works from. */
    public double getTargetRateDegS() { return targetRate; }
    public double getVisionErrorDeg() { return visionErrorDeg; }
    public double getCenterXIn() { return centerXIn; }
    public int getTagCount() { return tagCount; }
    public int getRawTagCount() { return rawTagCount; }
    public int getAcceptedTagId() { return bestTagId; }
    public boolean isFrameFresh() { return frameFresh; }
    public double getTargetDeg() { return targetDeg; }
    public String status() { return state; }
    /** Measured height of the selected CELL's tags above the tiles (about 50 in when it is up). */
    public double getTagHeightIn() { return tagHeight[cell()]; }
    /**
     * Camera travel per inch of odometry travel, {forward, sideways}; NaN until the robot has
     * driven about a foot each way with our tags in view.
     */
    public double[] getOdometryFix() { return new double[]{odoFix[0], odoFix[1]}; }

    public double[] getOdometryCheck() {
        return new double[]{odoDen[0] >= 60 ? odoNum[0] / odoDen[0] : Double.NaN,
                odoDen[1] >= 60 ? odoNum[1] / odoDen[1] : Double.NaN};
    }

    /** Limelight 3D distances are this many times too long (1.0 = right); already corrected for. */
    public double getLimelightScale() { return scaleSamples >= 40 ? scaleEstimate : Double.NaN; }
    /** Camera pitch in use: the configured one until it has been measured from the HIVE. */
    public double getCameraPitchDeg() { return pitchUse; }
    public boolean isCameraUpright() { return camUp > 0; }
    public boolean isCameraCalibrated() { return calibrated; }
    /** True once a real HIVE has been recognised (TIP detection and close-in aiming need this). */
    public boolean isOfficialGeometry() { return official; }
    public String getSignNote() { return signNote; }
    public int getOdomSign() { return sigma; }
    public int getAimDirection() { return aim; }

    /** The opening of CELL c (0 audience, 1 far) on the field, for ODOMETRY_ONLY. */
    private double openingX() { return (blue ? 144.0 - HIVE_X_RED_IN : HIVE_X_RED_IN) + 0.5 * (FIELD_SIZE_IN - 144.0); }

    private static double openingY(int c) { return 0.5 * FIELD_SIZE_IN + (c == 0 ? -OPENING_FROM_PIVOT_IN : OPENING_FROM_PIVOT_IN); }

    /**
     * ODOMETRY_ONLY with camera frames coming in: the camera's occasional word on where the robot
     * is. Call after update(). Nearly always null; otherwise {dx, dy}, inches to ADD to the
     * odometry position (never the heading) before the next update(). The tracker takes it as
     * done. See RELOCALIZE_SEC for when it speaks.
     */
    public double[] poseCorrection(double now) {
        return RELOCALIZE_SEC > 0 ? correction(now, false) : null;
    }

    /**
     * The driver's button: take the camera's word now, all of it. No waiting for the period or
     * for the robot to stand still, and no limit on how far it moves the pose (that is what the
     * button is for). It still needs our up CELL in the picture and placed RELOCALIZE_MIN_FIXES
     * times; until then it returns null and getRelocalizeNote() says what is missing.
     */
    public double[] poseCorrectionNow(double now) { return correction(now, true); }

    /**
     * The pose was moved by (dx, dy) from outside (a corner reset): everything remembered was
     * placed from the old position and moves with it. Call before the next update().
     */
    public void poseShifted(double dx, double dy) {
        for (Sample s : history) {
            s.x += dx;
            s.y += dy;
            s.rawX += dx;
            s.rawY += dy;
        }
        for (int k = 0; k < 2; k++) {
            px[k] += dx;
            py[k] += dy;
        }
        biasX += dx;
        biasY += dy;
        odoRef = null;
    }

    /** No automatic camera correction before this time (a wall just set the pose exactly). The button still works. */
    public void relocalizeNotBefore(double t) { relocNotBefore = Math.max(relocNotBefore, t); }

    /**
     * ODOMETRY_ONLY: does the camera have our up CELL's opening placed right now? Then
     * {ex, ey}: where the opening is on the field minus where the camera's map has it (so the
     * camera's spot is the field's opening minus this). Else null, and relocWhy says why.
     */
    private double[] cameraSees(double now) {
        int c = cell();
        if (!ODOMETRY_ONLY) return null;
        if (!frameFresh) { relocWhy = "no camera frames"; return null; }
        // Our own tags at the up CELL's height, or the down CELL's tags behind an up CELL too
        // close to see (processFrame only places it that way when the other CELL is down).
        boolean own = tagCount >= RELOCALIZE_MIN_TAGS && now - lastSeen[c] < TAG_FRESH_S
                && Math.abs(tagHeight[c] - TAG_HEIGHT_UP_IN) < 5.0;
        boolean viaOther = tagCount == 0 && now - derivedSeen < TAG_FRESH_S;
        if (!own && !viaOther) {
            relocWhy = tagCount >= RELOCALIZE_MIN_TAGS ? "tags at the wrong height for an up CELL (TIP? G2 Y)" : "our up CELL not in view";
            return null;
        }
        if (!finite(px[c]) || !finite(py[c]) || fixes[c] < RELOCALIZE_MIN_FIXES) { relocWhy = "still looking"; return null; }
        return new double[]{openingX() - px[c], openingY(c) - py[c]};
    }

    private double[] correction(double now, boolean force) {
        int c = cell();
        double[] seen = cameraSees(now);
        if (seen == null) return null;
        double ex = seen[0], ey = seen[1], off = Math.hypot(ex, ey);
        Sample is = history.peekLast();
        if (is == null) return null;
        double dx = ex, dy = ey; // the driver's button: all of it
        if (!force) {
            if (off > RELOCALIZE_MAX_IN) { relocWhy = String.format("camera %.0f in off: not believed (G1 dpad up to take it anyway)", off); return null; }
            if (now < relocNotBefore) return null;
            if (!(distanceIn < RELOCALIZE_MAX_DIST_IN)) { relocWhy = "too far away"; return null; }
            Sample was = interpolated(now - 0.5);
            if (was == null || is.t - was.t < 0.4 || Math.hypot(is.x - was.x, is.y - was.y) > RELOCALIZE_STILL_IN
                    || Math.abs(wrapRad(is.h - was.h)) > Math.toRadians(RELOCALIZE_STILL_DEG)
                    || Math.abs(is.turret - was.turret) > RELOCALIZE_STILL_DEG) {
                relocWhy = "waiting for the robot to stand still";
                return null;
            }
            relocWhy = String.format("camera agrees to %.1f in", off);
            if (off < RELOCALIZE_MIN_IN) return null;
            double[] axis = axisXY(is.x, is.y, is.h);
            double lx = px[c] - axis[0], ly = py[c] - axis[1], rho = Math.hypot(lx, ly);
            if (!(rho > 1.0)) return null;
            lx /= rho;
            ly /= rho;
            double range = ex * lx + ey * ly; // the part of the disagreement that is along the line of sight
            dx = RELOCALIZE_GAIN * (ex - range * lx) + RELOCALIZE_RANGE_GAIN * range * lx;
            dy = RELOCALIZE_GAIN * (ey - range * ly) + RELOCALIZE_RANGE_GAIN * range * ly;
        } else {
            relocWhy = String.format("taken from the camera on the button (%.1f in)", off);
        }
        poseShifted(dx, dy);
        relocNotBefore = now + RELOCALIZE_SEC;
        relocLastS = now;
        relocDx = dx;
        relocDy = dy;
        relocCount++;
        return new double[]{dx, dy};
    }

    /** What re-locating from the camera is doing, for the driver screen. */
    public String getRelocalizeNote(double now) {
        return relocCount == 0 ? relocWhy
                : String.format("%s; %d so far, last %.1f s ago (%+.1f, %+.1f in)", relocWhy, relocCount, now - relocLastS, relocDx, relocDy);
    }

    /** Turret on the aim point, from tags seen within the last 2 s. */
    public boolean isAimed(double now, double angleDeg) {
        // (not with the turret cut out on a fault, nor on an angle that is not a number: NaN
        // compares false with everything and used to slip through as "aimed")
        if (faulted || !finite(angleDeg)) return false;
        if (!auto || !tracking || !signsTrusted() || Math.abs(targetDeg - angleDeg) >= 1.5) return false;
        if (ODOMETRY_ONLY) return true;
        if (now - lastSeen[cell()] >= 2.0) return false;
        // With our own tags in the picture, believe the picture.
        return !finite(visionErrorDeg) || Math.abs(visionErrorDeg) < 1.5;
    }

    /** Pick our alliance and CELL. The tracker may change the CELL itself after a TIP. */
    public void selectCluster(boolean blue, boolean audience) {
        if (blue != this.blue) {
            this.blue = blue;
            this.audience = audience;
            official = false;
            hiveHits = 0;
            resetMap();
            resetPid();
            return;
        }
        if (audience != this.audience) switchCell(audience ? 0 : 1);
    }

    private int cell() { return audience ? 0 : 1; }

    /** Something changed that makes the remembered points less sure: let new frames move them. */
    private void soften() {
        for (int c = 0; c < 2; c++) {
            cxx[c] += 16.0;
            cyy[c] += 16.0;
        }
    }

    /**
     * Until the camera has confirmed which way the turret counts, anything that leans on the
     * direction of the field (the opening's offset, the turn feedforward) would be applied
     * backwards if the guess is wrong. So those wait; aiming at the tags does not.
     */
    private boolean signsTrusted() { return sigmaProven || !AUTO_SIGNS || ODOMETRY_ONLY; }

    private void switchCell(int c) {
        audience = c == 0;
        // The CELL moved when the HIVE tipped: let fresh frames re-settle it quickly.
        soften();
        relocNotBefore = (Double.isNaN(lastS) ? 0 : lastS) + 3.0; // the HIVE is still swinging
        camWeight = 0; // what was remembered for this CELL was seen with it down
        evidenceCell = -1;
        lostSince = Double.NaN;
        tracking = false;
        scanning = false;
        aimBias = 0;
        distBias = 0;
        odoRef = null;
        tagCount = 0;
        resetPid();
    }

    /**
     * The pose was set to something else (heading re-zeroed): everything remembered is in the old
     * frame, so forget it and find the tags again.
     */
    public void poseJumped() {
        history.clear();
        ownX = Double.NaN;
        ownY = Double.NaN;
        resetMap();
        resetPid();
    }

    private void resetMap() {
        for (int c = 0; c < 2; c++) {
            px[c] = Double.NaN;
            py[c] = Double.NaN;
            fixes[c] = 0;
            outliers[c] = 0;
            lastSeen[c] = Double.NEGATIVE_INFINITY;
            tagHeight[c] = Double.NaN;
        }
        fieldXx = Double.NaN;
        fieldXy = Double.NaN;
        fieldSumX = 0;
        fieldSumY = 0;
        fieldWeight = 0;
        evidenceCell = -1;
        tracking = false;
        scanning = false;
        aimBias = 0;
        distBias = 0;
        odoRef = null;
        distanceIn = Double.NaN;
        shotAngleDeg = Double.NaN;
    }

    private void resetPid() {
        settled = false;
        integral = 0;
        lastError = Double.NaN;
        stallBoost = 0;
        stallRefAngle = Double.NaN;
        targetRate = 0;
    }

    private void syncConfig() {
        int a = AIM_DIRECTION >= 0 ? 1 : -1;
        if (a != cfgAim) {
            cfgAim = a;
            aim = a;
            cfgSigma = 99; // re-derive the turret sign below
            resetMap();
        }
        if (ODO_FIX_FWD != cfgFixF || ODO_FIX_SIDE != cfgFixS) {
            cfgFixF = ODO_FIX_FWD;
            cfgFixS = ODO_FIX_SIDE;
            odoFix[0] = ODO_FIX_FWD;
            odoFix[1] = ODO_FIX_SIDE;
            resetMap();
        }
        if (CAMERA_PITCH_DEG != cfgPitch) {
            cfgPitch = CAMERA_PITCH_DEG;
            pitchUse = CAMERA_PITCH_DEG;
            soften();
            calibrated = false;
            pitchSamples = 0;
            for (double[] row : pitchCost) java.util.Arrays.fill(row, 0);
        }
        int s = ODOM_SIGN > 0 ? 1 : ODOM_SIGN < 0 ? -1 : 0;
        if (s != cfgSigma) {
            cfgSigma = s;
            sigma = s != 0 ? s : aim;
            // Set by the team from what the robot does: take it as fact (source 3), and with it
            // which way up the camera must be (tx running backwards = camera upside down).
            sigmaProven = s != 0;
            sigmaSource = s != 0 ? 3 : 0;
            if (s != 0) camUp = aim * s;
            resetMap();
        }
    }

    // ------------------------------------------------------------------ geometry helpers

    private static boolean finite(double v) { return !Double.isNaN(v) && !Double.isInfinite(v); }

    private static double clip(double x, double lo, double hi) { return Math.max(lo, Math.min(hi, x)); }

    private static double wrapDeg(double d) { return ((d + 180.0) % 360.0 + 360.0) % 360.0 - 180.0; }

    private static double wrapRad(double r) { return Math.atan2(Math.sin(r), Math.cos(r)); }

    private static double[] axisXY(double x, double y, double h) {
        return new double[]{
                x + AXIS_FWD_IN * Math.cos(h) - AXIS_LEFT_IN * Math.sin(h),
                y + AXIS_FWD_IN * Math.sin(h) + AXIS_LEFT_IN * Math.cos(h)};
    }

    /**
     * Cluster center from the floor positions of the tags seen: the point at row position 0 on
     * the line through them. Right from any viewing angle. With one tag (or a nonsense fit) the
     * given row direction is used instead; with none, the plain average.
     *
     * @return {centerX, centerY, slopeX, slopeY, spread}: slope is this frame's own fitted row
     *         direction (floor inches per inch of row, so length 1 without noise), NaN with fewer
     *         than two tags; spread is the sum of squares of the row positions used.
     */
    public static double[] clusterCenter(double[] s, double[] x, double[] y, int n, double dirX, double dirY) {
        double sM = 0, xM = 0, yM = 0;
        for (int i = 0; i < n; i++) {
            sM += s[i] / n;
            xM += x[i] / n;
            yM += y[i] / n;
        }
        if (n >= 2) {
            double ss = 0, sx = 0, sy = 0;
            for (int i = 0; i < n; i++) {
                double d = s[i] - sM;
                ss += d * d;
                sx += d * (x[i] - xM);
                sy += d * (y[i] - yM);
            }
            double len = Math.hypot(sx, sy) / ss; // 1.0 for perfect measurements
            if (len > 0.5 && len < 2.0) {
                // Tag depth is the noisy part, and it only moves this center along the line of
                // sight, so the direction to it stays right.
                return new double[]{xM - sM * sx / ss, yM - sM * sy / ss, sx / ss, sy / ss, ss};
            }
            if (!finite(dirX) || !finite(dirY)) return new double[]{xM, yM, sx / ss, sy / ss, ss};
            return new double[]{xM - sM * dirX, yM - sM * dirY, sx / ss, sy / ss, ss};
        }
        if (!finite(dirX) || !finite(dirY)) return new double[]{xM, yM, Double.NaN, Double.NaN, 0};
        return new double[]{xM - sM * dirX, yM - sM * dirY, Double.NaN, Double.NaN, 0};
    }

    /**
     * The opening: offsetIn out from the tag cluster center, away from field center. Tag IDs
     * count up along field +x on audience CELLS and along -x on far CELLS (manual Fig. 9-17);
     * audience CELLS open toward the audience (-y), far CELLS toward the far wall (+y).
     */
    public static double[] entryPoint(double cx, double cy, double fieldXx, double fieldXy,
                                      boolean audienceCell, double offsetIn) {
        if (!finite(fieldXx) || !finite(fieldXy)) return new double[]{cx, cy};
        double k = audienceCell ? offsetIn : -offsetIn;
        return new double[]{cx + k * fieldXy, cy - k * fieldXx};
    }

    /**
     * Turret angle that points at the spot to shoot at, given the vector from the turret axis to
     * a CELL opening point: AIM_DEEPER_IN behind it, plus the trim.
     */
    private double aimDeg(double dx, double dy, double headingRad, int c) {
        if (finite(fieldXx) && AIM_DEEPER_IN != 0) { // (out of the CELL is +k * (fieldXy, -fieldXx))
            double k = (c == 0 ? 1 : -1) * AIM_DEEPER_IN;
            dx -= k * fieldXy;
            dy += k * fieldXx;
        }
        return sigma * Math.toDegrees(wrapRad(Math.atan2(dy, dx) - headingRad)) - aim * AIM_TRIM_DEG;
    }

    private Sample interpolated(double time) {
        Sample prev = null;
        for (Sample s : history) {
            if (s.t >= time) {
                if (prev == null) return s;
                double f = clip((time - prev.t) / Math.max(1e-6, s.t - prev.t), 0, 1);
                Sample r = new Sample();
                r.t = time;
                r.x = prev.x + f * (s.x - prev.x);
                r.y = prev.y + f * (s.y - prev.y);
                r.h = prev.h + f * wrapRad(s.h - prev.h);
                r.turret = prev.turret + f * (s.turret - prev.turret);
                r.rawX = prev.rawX + f * (s.rawX - prev.rawX);
                r.rawY = prev.rawY + f * (s.rawY - prev.rawY);
                return r;
            }
            prev = s;
        }
        return history.peekLast();
    }

    private static double heightCost(double aboveTiles) {
        return Math.min(Math.abs(aboveTiles - TAG_HEIGHT_UP_IN), Math.abs(aboveTiles - TAG_HEIGHT_DOWN_IN));
    }

    /**
     * Which of our HIVE's CELLS is up, from one camera picture alone: 0 audience, 1 far, -1 cannot
     * tell. The CELL with the higher tags is up; one CELL alone is judged against the known
     * heights. The configured camera tilt, no memory. For the AUTO's "did the HIVE tip?" look
     * (brought back 2026-12-01; the TeleOp does not use it).
     */
    public static int upCell(Tag[] tags, boolean blue, boolean cameraUpright) {
        double pitch = Math.toRadians(CAMERA_PITCH_DEG), cp = Math.cos(pitch), sp = Math.sin(pitch);
        int firstAud = blue ? 38 : 34, firstFar = blue ? 42 : 30;
        double[] h = new double[2], zs = new double[2];
        int[] n = new int[2];
        for (Tag t : tags) {
            if (t == null || !finite(t.y) || !finite(t.z)) continue;
            int c = t.id >= firstAud && t.id < firstAud + 4 ? 0 : t.id >= firstFar && t.id < firstFar + 4 ? 1 : -1;
            double z = Math.abs(t.z);
            if (c < 0 || z < 10.0 || z > 350.0) continue;
            h[c] += CAMERA_HEIGHT_IN + z * sp - (cameraUpright ? t.y : -t.y) * cp;
            zs[c] += z;
            n[c]++;
        }
        if (n[0] > 0 && n[1] > 0) {
            double d = h[0] / n[0] - h[1] / n[1];
            return d > 6.0 ? 0 : d < -6.0 ? 1 : -1;
        }
        int c = n[0] > 0 ? 0 : n[1] > 0 ? 1 : -1;
        if (c < 0 || zs[c] / n[c] > 100.0) return -1;
        double off = h[c] / n[c] - 0.5 * (TAG_HEIGHT_UP_IN + TAG_HEIGHT_DOWN_IN);
        return off > 5.5 ? c : off < -5.5 ? 1 - c : -1;
    }

    // ------------------------------------------------------------------ one camera frame

    private void processFrame(Frame f, double now) {
        rawTagCount = f.tags == null ? 0 : f.tags.length;
        // Older than the history: the pose it was taken at is gone.
        if (f.tags == null || !(f.latencyMs < 500.0)) return;
        Sample s = interpolated(now - Math.max(0.0, f.latencyMs) / 1000.0);
        if (s == null) return;

        double[] axis = axisXY(s.x, s.y, s.h);
        double pitch = Math.toRadians(pitchUse), cp = Math.cos(pitch), sp = Math.sin(pitch);
        double[][] calZ = new double[2][2], calY = new double[2][2]; // [red, blue][audience, far]
        int[][] calN = new int[2][2];
        double turretRad = Math.toRadians(s.turret);
        int firstAud = blue ? 38 : 34, firstFar = blue ? 42 : 30;

        int[] n = new int[2];
        double[][] ts = new double[2][4], tx = new double[2][4], ty = new double[2][4];
        double[] hSum = new double[2], zSum = new double[2];
        double[] txNow = new double[16], rhoNow = new double[16];
        boolean[] seenNow = new boolean[16];
        double costUp = 0, costInv = 0;
        double[] best = {-1, -1};
        int[] bestId = {-1, -1};
        int nCost = 0;

        double[][][] cam = new double[2][4][]; // each tag as the camera gave it, per CELL
        for (Tag t : f.tags) {
            if (t == null || t.id < 30 || t.id > 45) continue;
            if (!finite(t.x) || !finite(t.y) || !finite(t.z) || !finite(t.txDeg)) continue;
            double z = Math.abs(t.z) / scaleUse, yCam = t.y / scaleUse;
            if (z < 10.0 || z > 350.0) continue;
            double lat = z * Math.tan(Math.toRadians(t.txDeg));
            if (!finite(lat)) continue;

            // The camera looks up at tags far above it, so its depth slopes upward. Split it
            // into floor distance and height with the camera's pitch. Unlike using the known
            // tag height, this stays sane when the tags are somewhere else (practice setups).
            double fUp = z * cp + yCam * sp, hUp = z * sp - yCam * cp;   // camera upright
            double fInv = z * cp - yCam * sp, hInv = z * sp + yCam * cp; // camera upside down
            costUp += heightCost(CAMERA_HEIGHT_IN + hUp);
            costInv += heightCost(CAMERA_HEIGHT_IN + hInv);
            nCost++;
            int hv = t.id <= 37 ? 0 : 1, hc = t.id >= 34 && t.id <= 41 ? 0 : 1;
            calZ[hv][hc] += z;
            calY[hv][hc] += yCam;
            calN[hv][hc]++;
            double fwd = camUp > 0 ? fUp : fInv, rise = camUp > 0 ? hUp : hInv;
            if (!(fwd > 6.0)) continue;

            double txAxis = Math.atan2(lat, fwd + CAMERA_FWD_IN); // angle seen from the yaw axis
            double rho = Math.hypot(lat, fwd + CAMERA_FWD_IN);
            txNow[t.id - 30] = Math.toDegrees(txAxis);
            rhoNow[t.id - 30] = rho;
            seenNow[t.id - 30] = true;

            int c, slot;
            if (t.id >= firstAud && t.id < firstAud + 4) {
                c = 0;
                slot = t.id - firstAud;
            } else if (t.id >= firstFar && t.id < firstFar + 4) {
                c = 1;
                slot = t.id - firstFar;
            } else continue; // the other alliance's tags only help the sign check
            if (n[c] >= 4) continue;

            // Field direction to this tag: heading + turret angle (in the heading's sense) +
            // where it sits in the picture.
            double bearing = s.h + sigma * (turretRad - aim * txAxis);
            cam[c][n[c]] = new double[]{t.x, t.y, t.z, fwd, rho};
            ts[c][n[c]] = STRIP_IN[slot];
            tx[c][n[c]] = axis[0] + rho * Math.cos(bearing);
            ty[c][n[c]] = axis[1] + rho * Math.sin(bearing);
            hSum[c] += CAMERA_HEIGHT_IN + rise;
            zSum[c] += z;
            n[c]++;
            if (t.area > best[c]) {
                best[c] = t.area;
                bestId[c] = t.id;
            }
        }

        // A sign just changed: this frame's tags were placed with the old one. Skip it.
        if (checkSigns(s, txNow, rhoNow, seenNow)) return;

        // Measure the camera's pitch and which way up it is, from any HIVE with both CELLS in
        // the picture (ours or theirs).
        double step = TAG_HEIGHT_UP_IN - TAG_HEIGHT_DOWN_IN;
        for (int hv = 0; hv < 2; hv++) {
            if (calN[hv][0] == 0 || calN[hv][1] == 0) continue;
            double dz = calZ[hv][0] / calN[hv][0] - calZ[hv][1] / calN[hv][1];
            double dyc = calY[hv][0] / calN[hv][0] - calY[hv][1] / calN[hv][1];
            double g = Math.max(1.0 / (pitchSamples + 1), 0.03);
            for (int j = 0; j < PITCH_N; j++) {
                double a = dz * PITCH_SIN[j], b = dyc * PITCH_COS[j];
                pitchCost[0][j] += g * (Math.abs(Math.abs(a - b) - step) - pitchCost[0][j]);
                pitchCost[1][j] += g * (Math.abs(Math.abs(a + b) - step) - pitchCost[1][j]);
            }
            pitchSamples++;
        }
        // Which way up the camera is expected to be: upright, unless the team's signs say its
        // picture runs backwards. The other way has to be clearly better to win.
        int expected = sigmaSource == 3 && aim * sigma < 0 ? 1 : 0;
        if (pitchSamples >= 12) {
            // Lean slightly toward the configured pitch, so a single viewpoint (which several
            // pitches can explain) does not pull it away.
            int bo = 0, bj = 0;
            double bestTotal = Double.POSITIVE_INFINITY;
            for (int o = 0; o < 2; o++) {
                for (int j = 0; j < PITCH_N; j++) {
                    // (an upside-down camera is the unusual case: it has to be clearly better)
                    double total = pitchCost[o][j] + 0.10 * Math.abs(PITCH_MIN + j - CAMERA_PITCH_DEG) + (o == expected ? 0.0 : 1.0);
                    if (total < bestTotal) {
                        bestTotal = total;
                        bo = o;
                        bj = j;
                    }
                }
            }
            if (pitchCost[bo][bj] < 3.0) {
                int cj = (int) clip(Math.round(pitchUse) - PITCH_MIN, 0, PITCH_N - 1);
                double current = pitchCost[camUp > 0 ? 0 : 1][cj] + 0.10 * Math.abs(PITCH_MIN + cj - CAMERA_PITCH_DEG)
                        + ((camUp > 0 ? 0 : 1) == expected ? 0.0 : 1.0);
                boolean was = calibrated;
                calibrated = true;
                int wantUp = bo == 0 ? 1 : -1;
                // Turning the camera over in software needs a bigger margin than nudging the pitch.
                double margin = wantUp != camUp ? 1.5 : 0.4;
                if (current - bestTotal > margin && (wantUp != camUp || PITCH_MIN + bj != Math.round(pitchUse))) {
                    camUp = wantUp;
                    pitchUse = PITCH_MIN + bj;
                    soften();
                    return; // this frame was split with the old values
                }
                if (!was) return; // heights judged before this were not trustworthy
            }
        }
        // Before any HIVE has shown both CELLS: a rough check of which way up the camera is,
        // from whether the tag heights look like a HIVE at all.
        if (!calibrated && nCost > 0 && sigmaSource != 3) {
            double g = Math.max(1.0 / (heightSamples + 1), 0.05);
            costUpright += g * (costUp / nCost - costUpright);
            costInverted += g * (costInv / nCost - costInverted);
            heightSamples++;
            if (heightSamples >= 8 && Math.abs(costUpright - costInverted) > 2.5) {
                int want = costInverted < costUpright ? -1 : 1;
                if (want != camUp) {
                    camUp = want;
                    soften();
                    return;
                }
            }
        }
        // An upright camera has tx positive to the right, an upside-down one to the left. With
        // the team's AIM_DIRECTION that settles which way the turret counts before anything has
        // moved. Watching motion (checkSigns) overrules it.
        if (calibrated && official && AUTO_SIGNS && sigmaSource < 2) {
            int sig = aim * camUp;
            sigmaProven = true;
            sigmaSource = 1;
            if (sig != sigma) {
                sigma = sig;
                signNote = "turret counts " + (sig > 0 ? "with" : "against") + " the heading (from camera)";
                resetMap();
                resetPid();
                return;
            }
            if (signNote.startsWith("not checked")) signNote = "OK (camera " + (camUp > 0 ? "upright" : "upside down") + ")";
        }

        // Cluster centers
        double facing = s.h + sigma * turretRad;
        double[][] center = new double[2][];
        double[] height = {Double.NaN, Double.NaN};
        for (int c = 0; c < 2; c++) {
            if (n[c] == 0) continue;
            double sgn = c == 0 ? 1 : -1;
            // Row direction of increasing ID. Not known yet: assume we look square at the
            // selected CELL's opening, where its IDs rise to the camera's right (and the other
            // CELL's, seen from its back, to the left).
            double guess = audience ? 1 : -1;
            double dX = sgn * (finite(fieldXx) ? fieldXx : guess * Math.sin(facing));
            double dY = sgn * (finite(fieldXy) ? fieldXy : -guess * Math.cos(facing));
            center[c] = clusterCenter(ts[c], tx[c], ty[c], n[c], dX, dY);
            height[c] = hSum[c] / n[c] + heightBias;
            tagHeight[c] = height[c];
        }
        if (official && calibrated) {
            // Whatever is left over is the camera sitting higher or lower than configured.
            for (int c = 0; c < 2; c++) {
                if (n[c] == 0) continue;
                double want = Math.abs(height[c] - TAG_HEIGHT_UP_IN) < Math.abs(height[c] - TAG_HEIGHT_DOWN_IN)
                        ? TAG_HEIGHT_UP_IN : TAG_HEIGHT_DOWN_IN;
                heightBias = clip(heightBias + 0.02 * (want - height[c]), -6.0, 6.0);
            }
        }
        // Check the Limelight's sense of scale against the known tag spacing.
        if (finite(fieldXx)) {
            for (int c = 0; c < 2; c++) {
                if (n[c] < 2 || center[c] == null) continue;
                int a = 0, b = 0;
                for (int i = 0; i < n[c]; i++) {
                    if (ts[c][i] < ts[c][a]) a = i;
                    if (ts[c][i] > ts[c][b]) b = i;
                }
                double apart = ts[c][b] - ts[c][a];
                if (apart < 5.0) continue;
                double[] pa = cam[c][a], pb = cam[c][b];
                double ux = pa[0] + pb[0], uy = pa[1] + pb[1], uz = pa[2] + pb[2], um = Math.sqrt(ux * ux + uy * uy + uz * uz);
                if (!(um > 1e-6)) continue;
                ux /= um;
                uy /= um;
                uz /= um;
                double dx = pb[0] - pa[0], dy = pb[1] - pa[1], dz = pb[2] - pa[2], along = dx * ux + dy * uy + dz * uz;
                // the part of the gap that lies across the line of sight: the camera sees that well
                double across = Math.sqrt(Math.max(0.0, dx * dx + dy * dy + dz * dz - along * along));
                // how square-on the row is: it is level, and the line of sight climbs to it
                double lx = center[c][0] - axis[0], ly = center[c][1] - axis[1], lm = Math.hypot(lx, ly);
                double range = 0.5 * (Math.sqrt(pa[0] * pa[0] + pa[1] * pa[1] + pa[2] * pa[2])
                        + Math.sqrt(pb[0] * pb[0] + pb[1] * pb[1] + pb[2] * pb[2])) / scaleUse;
                if (!(lm > 1e-6) || !(range > 1.0)) continue;
                double level = clip(0.5 * (pa[3] + pb[3]) / range, 0.0, 1.0); // cos of the climb
                double cosRow = level * (fieldXx * lx + fieldXy * ly) / lm;
                double sinRow = Math.sqrt(Math.max(0.0, 1.0 - cosRow * cosRow));
                if (sinRow < 0.6) continue; // not rows seen nearly end-on
                double k = across / (apart * sinRow);
                if (!(k > 0.2 && k < 5.0)) continue;
                scaleEstimate += Math.max(1.0 / (scaleSamples + 1), 0.02) * (k - scaleEstimate);
                if (scaleSamples < 100000) scaleSamples++;
            }
            // Only a gross error is corrected (a wrong tag size is a factor like 2, not 5 %):
            // small ones are within this check's own noise and the RPM points absorb them.
            if (APPLY_SCALE_CHECK && scaleSamples >= 40 && Math.abs(scaleEstimate / scaleUse - 1.0) > 0.12) {
                // Everything placed so far was the wrong size.
                scaleUse = clip(scaleEstimate, 0.3, 3.0);
                double kx = fieldXx, ky = fieldXy;
                resetMap();
                fieldXx = kx; // the direction of the rows does not depend on scale
                fieldXy = ky;
                official = false;
                hiveHits = 0;
                calibrated = false;
                pitchSamples = 0;
                heightSamples = 0;
                heightBias = 0;
                for (double[] row : pitchCost) java.util.Arrays.fill(row, 0);
                return;
            }
        }

        // Which way the field's x axis runs on the odometry map. Two clues: the tag rows run
        // along x, and the two CELLS of a HIVE sit one behind the other along y. Each frame's
        // clue is noisy in depth, but the noise averages to nothing over many frames.
        for (int c = 0; c < 2; c++) {
            if (center[c] == null || !finite(center[c][2]) || center[c][4] < STRIP_FIT_MIN_SS) continue;
            double sgn = c == 0 ? 1 : -1;
            if (Math.hypot(center[c][2], center[c][3]) < 3.0) {
                learnFieldX(sgn * center[c][2], sgn * center[c][3], center[c][4] / 169.0);
            }
        }
        if (official && center[0] != null && center[1] != null) {
            // audience CELL minus far CELL points along -y; turned 90 deg that is +x. The two tag
            // clusters are about 24.7 in apart on the floor.
            double vx = (center[0][0] - center[1][0]) / 24.7, vy = (center[0][1] - center[1][1]) / 24.7;
            if (Math.hypot(vx, vy) < 2.0) learnFieldX(-vy, vx, 2.0);
        }

        if (!official && center[0] != null && center[1] != null) {
            double rise01 = Math.abs(height[0] - height[1]);
            double apart = Math.hypot(center[0][0] - center[1][0], center[0][1] - center[1][1]);
            hiveHits = rise01 > 9.0 && rise01 < 21.0 && apart > 17.0 && apart < 33.0 ? hiveHits + 1 : 0;
            if (hiveHits >= 3) official = true;
        }

        // Which CELL is up: the one whose tags are higher. Two CELLS in one picture compare
        // directly. One CELL alone is judged against the known heights, with a wider margin until
        // the camera's tilt has been measured.
        {
            int up = -1;
            double mid = 0.5 * (TAG_HEIGHT_UP_IN + TAG_HEIGHT_DOWN_IN);
            double margin = official && calibrated ? 4.0 : 5.5;
            if (n[0] > 0 && n[1] > 0) {
                if (height[0] - height[1] > 6.0) up = 0;
                else if (height[1] - height[0] > 6.0) up = 1;
            } else {
                int c = n[0] > 0 ? 0 : (n[1] > 0 ? 1 : -1);
                if (c >= 0 && zSum[c] / n[c] < (official ? 100.0 : 80.0)) {
                    if (height[c] > mid + margin) up = c;
                    else if (height[c] < mid - margin) up = 1 - c;
                }
            }
            if (up >= 0) {
                if (up == cell()) {
                    evidenceCell = -1;
                } else {
                    if (evidenceCell != up || now - evidenceLast > 0.4) {
                        evidenceCell = up;
                        evidenceSince = now;
                    }
                    evidenceLast = now;
                    if (AUTO_CELL_SWITCH && !ODOMETRY_ONLY && now - evidenceSince >= CELL_SWITCH_SEC) switchCell(up);
                }
            }
        }

        // While the robot or turret is swinging fast, a few milliseconds of timing error put
        // the tags noticeably off to one side: trust such frames less.
        double swing = 0;
        Sample before = interpolated(s.t - 0.015), after = interpolated(s.t + 0.015);
        if (before != null && after != null && after.t > before.t) {
            swing = Math.abs(Math.toDegrees(wrapRad(after.h - before.h)) + sigma * (after.turret - before.turret))
                    / (after.t - before.t); // deg/s the camera was turning on the field
        }
        double smearRad = Math.toRadians(swing * 0.012);

        // Remember where each CELL's opening is (both CELLS, so a TIP can aim at once).
        int sel = cell();
        // Closer than about 5 ft the up CELL's tags are above the picture, but the down CELL's
        // still show, and the HIVE is one rigid piece: our opening is CELL_SPAN_IN from the down
        // cluster, straight out through the HIVE.
        int other = 1 - sel;
        boolean otherIsDown = height[other] < 0.5 * (TAG_HEIGHT_UP_IN + TAG_HEIGHT_DOWN_IN)
                - (official && calibrated ? 4.0 : 0.0);
        if ((official || AIM_FROM_OTHER_CELL) && center[sel] == null && center[other] != null && finite(fieldXx)
                && otherIsDown) {
            double k = sel == 0 ? CELL_SPAN_IN : -CELL_SPAN_IN;
            // A long reach from the other CELL's tags, so less exact sideways than its own tags.
            double dex = center[other][0] + k * fieldXy, dey = center[other][1] - k * fieldXx;
            learnCell(sel, dex, dey, axis, now,
                    2.5 + smearRad * Math.hypot(dex - axis[0], dey - axis[1]));
            if (finite(px[sel])) {
                // Follow the camera here too, a little more gently than with our own tags.
                double want = sigma * Math.toDegrees(wrapRad(Math.atan2(dey - axis[1], dex - axis[0]) - s.h));
                double map = sigma * Math.toDegrees(wrapRad(Math.atan2(py[sel] - axis[1], px[sel] - axis[0]) - s.h));
                double seen = wrapDeg(want - map);
                if (Math.abs(seen) < 60.0) aimBias += 0.15 / (1.0 + swing / 60.0) * (seen - aimBias);
                double off = Math.hypot(dex - axis[0], dey - axis[1]) - Math.hypot(px[sel] - axis[0], py[sel] - axis[1]);
                if (Math.abs(off) < 80.0) distBias += 0.04 * (clip(off, distBias - 8.0, distBias + 8.0) - distBias);
                biasX = s.x;
                biasY = s.y;
                biasH = s.h;
            }
            derivedSeen = now;
        }
        for (int c = 0; c < 2; c++) {
            if (center[c] == null) continue;
            double[] e = entryPoint(center[c][0], center[c][1], fieldXx, fieldXy, c == 0,
                    signsTrusted() ? ENTRY_OFFSET_IN : 0.0);
            if (!finite(e[0]) || !finite(e[1])) continue;
            learnCell(c, e[0], e[1], axis, now, 0.8 + smearRad * Math.hypot(e[0] - axis[0], e[1] - axis[1]));
            if (c == sel) {
                tagCount = n[c];
                bestTagId = bestId[c];
                // How far the turret was off the opening when the picture was taken.
                double want = sigma * Math.toDegrees(wrapRad(Math.atan2(e[1] - axis[1], e[0] - axis[0]) - s.h));
                visionErrorDeg = wrapDeg(aimDeg(e[0] - axis[0], e[1] - axis[1], s.h, c) - s.turret);
                // The camera's word against the map's, from where the picture was taken.
                if (finite(px[c]) && finite(py[c])) {
                    double map = sigma * Math.toDegrees(wrapRad(Math.atan2(py[c] - axis[1], px[c] - axis[0]) - s.h));
                    double seen = wrapDeg(want - map);
                    if (Math.abs(seen) < 60.0) {
                        // quick when the camera was steady, gentle when it was swinging
                        double g = 0.3 / (1.0 + swing / 60.0);
                        aimBias += g * (seen - aimBias);
                        biasX = s.x;
                        biasY = s.y;
                        biasH = s.h;
                    }
                    // The distance the camera measures against the map's (depth is noisy, so
                    // this one is blended in slowly).
                    double off = Math.hypot(e[0] - axis[0], e[1] - axis[1]) - Math.hypot(px[c] - axis[0], py[c] - axis[1]);
                    // (one wild frame may only nudge it)
                    if (Math.abs(off) < 80.0) distBias += 0.04 * (clip(off, distBias - 8.0, distBias + 8.0) - distBias);
                    if (signsTrusted()) checkOdometry(s, center[c][0] - axis[0], center[c][1] - axis[1]);
                }
                centerXIn = Math.hypot(e[0] - axis[0], e[1] - axis[1]) * Math.sin(Math.toRadians(visionErrorDeg));
            }
        }
        if (center[sel] == null) {
            tagCount = 0;
            bestTagId = -1;
            visionErrorDeg = Double.NaN;
            centerXIn = Double.NaN;
        }
    }

    /**
     * The HIVE does not move, so when the robot drives, the camera's vector to the tags changes by
     * exactly minus the robot's travel. Compare that with odometry's travel, split into the
     * robot's forward and sideways (where a pod that counts backwards or has the wrong offset
     * shows up).
     */
    private void checkOdometry(Sample s, double vx, double vy) {
        Sample r = odoRef;
        if (r == null || s.t - r.t > 1.5 || Math.abs(wrapRad(s.h - r.h)) > Math.toRadians(20)) {
            odoRef = s;
            odoRefVx = vx;
            odoRefVy = vy;
            return;
        }
        double ox = s.rawX - r.rawX, oy = s.rawY - r.rawY;
        if (Math.hypot(ox, oy) < 4.0) return; // wait for real travel
        double cx = -(vx - odoRefVx), cy = -(vy - odoRefVy); // travel as the camera saw it
        double h = r.h + 0.5 * wrapRad(s.h - r.h), ch = Math.cos(h), sh = Math.sin(h);
        double oF = ox * ch + oy * sh, oS = -ox * sh + oy * ch;
        double cF = cx * ch + cy * sh, cS = -cx * sh + cy * ch;
        odoNum[0] = 0.98 * odoNum[0] + cF * oF;
        odoDen[0] = 0.98 * odoDen[0] + oF * oF;
        odoNum[1] = 0.98 * odoNum[1] + cS * oS;
        odoDen[1] = 0.98 * odoDen[1] + oS * oS;
        odoRef = s;
        odoRefVx = vx;
        odoRefVy = vy;

        // Odometry clearly wrong along one direction: use the camera's figure for it from now on.
        boolean changed = false;
        for (int i = 0; i < 2 && APPLY_ODOMETRY_CHECK; i++) {
            if (odoDen[i] < 60) continue;
            double k = odoNum[i] / odoDen[i];
            // Backwards is unmistakable after a few inches; a wrong size needs more travel to
            // be sure of.
            double want = Math.abs(k + 1.0) < 0.3 ? -1.0          // counts backwards
                    : Math.abs(k - 1.0) < 0.2 ? 1.0               // fine
                    : odoDen[i] >= 150 && k > 0.4 && k < 2.5 ? k   // wrong size
                    : odoFix[i];                                   // not sure yet
            if (Math.abs(want - odoFix[i]) > 0.15) {
                odoFix[i] = want;
                changed = true;
            }
        }
        if (changed) {
            double kx = fieldXx, ky = fieldXy; // (resetMap forgets these; the rows have not turned)
            resetMap();
            fieldXx = kx;
            fieldXy = ky;
        }
    }

    private void learnFieldX(double vx, double vy, double weight) {
        if (!(weight > 0) || !finite(vx) || !finite(vy)) return;
        // The field does not turn, so this is a very long average (slowly forgetting).
        fieldSumX = 0.9995 * fieldSumX + weight * vx;
        fieldSumY = 0.9995 * fieldSumY + weight * vy;
        fieldWeight = 0.9995 * fieldWeight + weight;
        double m = Math.hypot(fieldSumX, fieldSumY);
        // Enough evidence, and it agrees with itself.
        if (fieldWeight >= 1.5 && m >= 0.5 * fieldWeight) {
            fieldXx = fieldSumX / m;
            fieldXy = fieldSumY / m;
        }
    }

    /**
     * Blend one sighting into the remembered point. A sighting is exact across the line of sight
     * and vague along it (tag depth is noisy and can be biased), so each one mostly corrects the
     * point sideways as seen from where the robot was. Sightings from different places then pin
     * it down both ways, which is what keeps the aim right after driving round the HIVE.
     *
     * @param sideSd how exact the sighting is across the line of sight, inches
     */
    private void learnCell(int c, double ex, double ey, double[] axis, double now, double sideSd) {
        lastSeen[c] = now;
        double lx = ex - axis[0], ly = ey - axis[1], rho = Math.hypot(lx, ly);
        if (!(rho > 1e-6)) return;
        lx /= rho;
        ly /= rho;
        double sl = sideSd + 0.006 * rho, sd = 1.0 + 0.0008 * rho * rho;
        double vl = sl * sl, vd = sd * sd;
        double rxx = vd * lx * lx + vl * ly * ly, rxy = (vd - vl) * lx * ly, ryy = vd * ly * ly + vl * lx * lx;
        if (!finite(px[c]) || fixes[c] == 0) {
            px[c] = ex;
            py[c] = ey;
            cxx[c] = rxx;
            cxy[c] = rxy;
            cyy[c] = ryy;
            fixes[c] = 1;
            outliers[c] = 0;
            lastFix[c] = now;
            return;
        }
        double q = TARGET_DRIFT_IN2_PER_SEC * clip(now - lastFix[c], 0.0, 5.0);
        cxx[c] += q;
        cyy[c] += q;
        lastFix[c] = now;

        double dx = ex - px[c], dy = ey - py[c];
        double sxx = cxx[c] + rxx, sxy = cxy[c] + rxy, syy = cyy[c] + ryy, det = sxx * syy - sxy * sxy;
        if (!(det > 1e-9)) return;
        double ixx = syy / det, ixy = -sxy / det, iyy = sxx / det;
        // One wild frame is ignored; several in a row mean the old point was wrong.
        double wild = dx * (ixx * dx + ixy * dy) + dy * (ixy * dx + iyy * dy);
        if (fixes[c] >= 5 && wild > 25.0) {
            if (++outliers[c] < 4) return;
            px[c] = ex;
            py[c] = ey;
            cxx[c] = rxx;
            cxy[c] = rxy;
            cyy[c] = ryy;
            fixes[c] = 1;
            outliers[c] = 0;
            return;
        }
        outliers[c] = 0;
        double kxx = cxx[c] * ixx + cxy[c] * ixy, kxy = cxx[c] * ixy + cxy[c] * iyy;
        double kyx = cxy[c] * ixx + cyy[c] * ixy, kyy = cxy[c] * ixy + cyy[c] * iyy;
        px[c] += kxx * dx + kxy * dy;
        py[c] += kyx * dx + kyy * dy;
        double nxx = (1 - kxx) * cxx[c] - kxy * cxy[c];
        double nxy = 0.5 * ((1 - kxx) * cxy[c] - kxy * cyy[c] - kyx * cxx[c] + (1 - kyy) * cxy[c]);
        double nyy = -kyx * cxy[c] + (1 - kyy) * cyy[c];
        cxx[c] = Math.max(nxx, 1e-4);
        cxy[c] = nxy;
        cyy[c] = Math.max(nyy, 1e-4);
        if (fixes[c] < 1000) fixes[c]++;
    }

    /**
     * A tag that is not moving has a fixed direction on the field:
     * heading + g * turret angle - k * tx, with k = camera sign and g = turret sign. So from one
     * frame to the next tx must change by k * (d(heading) + g * d(turret) - d(direction from
     * the robot's own driving)). Try all four sign pairs against what the camera actually saw
     * and keep the pair that fits.
     *
     * @return true if a sign was changed
     */
    private boolean checkSigns(Sample s, double[] txNow, double[] rhoNow, boolean[] seenNow) {
        boolean changed = false;
        Sample p = prevCapture;
        if (p != null && s.t > p.t && s.t - p.t < 0.2) {
            double dTx = 0, txMid = 0, rho = 0;
            int m = 0;
            for (int i = 0; i < 16; i++) {
                if (seenNow[i] && prevSeen[i]) {
                    dTx += txNow[i] - prevTx[i];
                    txMid += 0.5 * (txNow[i] + prevTx[i]);
                    rho += 0.5 * (rhoNow[i] + prevRho[i]);
                    m++;
                }
            }
            double dH = Math.toDegrees(wrapRad(s.h - p.h)), dA = s.turret - p.turret;
            double dx = s.x - p.x, dy = s.y - p.y, moved = Math.hypot(dx, dy);
            if (m > 0) {
                dTx /= m;
                txMid /= m;
                rho /= m;
            }
            if (m > 0 && rho > 12.0 && moved < 3.0 && Math.abs(dTx) < 8.0
                    && (Math.abs(dH) > 0.2 || Math.abs(dA) > 0.2 || Math.toDegrees(moved / rho) > 0.2)) {
                double hMid = p.h + 0.5 * wrapRad(s.h - p.h), aMid = Math.toRadians(0.5 * (p.turret + s.turret));
                for (int i = 0; i < 4; i++) {
                    int k = i < 2 ? 1 : -1, g = i % 2 == 0 ? 1 : -1;
                    double b = hMid + g * aMid - k * Math.toRadians(txMid);
                    double dDrive = Math.toDegrees(-(-Math.sin(b) * dx + Math.cos(b) * dy) / rho);
                    double r = dTx - k * (dH + g * dA - dDrive);
                    signErr[i] = 0.998 * signErr[i] + r * r;
                }
                double e11 = signErr[0], e1m = signErr[1], em1 = signErr[2], emm = signErr[3];
                int sig = decide(Math.min(e11, em1), Math.min(e1m, emm), SIGN_MARGIN);
                int aimNow = decide(Math.min(e11, emm), Math.min(e1m, em1), 4 * SIGN_MARGIN);
                if (aimNow != 0 && aimNow != aim) {
                    signNote = "AUTO_AIM_DIRECTION looks reversed (camera says " + aimNow + ")";
                    if (AUTO_SIGNS) {
                        aim = aimNow;
                        changed = true;
                        resetMap();
                        resetPid();
                        signNote += ", using it";
                    }
                }
                if (sig != 0) {
                    if (sig == sigma) {
                        sigmaProven = true;
                        if (sigmaSource != 3) sigmaSource = 2;
                        if (!signNote.startsWith("AUTO_AIM")) signNote = "checked OK (turret counts "
                                + (sigma > 0 ? "with" : "against") + " the heading)";
                    } else {
                        signNote = "turret counts " + (sig > 0 ? "with" : "against")
                                + " the heading: TURRET_ODOM_SIGN should be " + sig;
                        if (AUTO_SIGNS && sigmaSource != 3) {
                            sigma = sig;
                            sigmaProven = true;
                            sigmaSource = 2;
                            changed = true;
                            resetMap();
                            resetPid();
                            signNote += " (using it)";
                        }
                    }
                }
            }
        }
        System.arraycopy(txNow, 0, prevTx, 0, 16);
        System.arraycopy(rhoNow, 0, prevRho, 0, 16);
        System.arraycopy(seenNow, 0, prevSeen, 0, 16);
        prevCapture = s;
        return changed;
    }

    private static int decide(double plus, double minus, double margin) {
        if (plus + margin < minus && plus < 0.4 * minus) return 1;
        if (minus + margin < plus && minus < 0.4 * plus) return -1;
        return 0;
    }

    // ------------------------------------------------------------------ control step

    /**
     * @param nowSec       OpMode clock, seconds
     * @param angleDeg     turret angle from its encoder, degrees, 0 = where it sat at INIT
     * @param poseX        odometry x, inches
     * @param poseY        odometry y, inches
     * @param headingRad   odometry heading, radians, counter-clockwise positive
     * @param manualStickX gamepad stick, used in manual mode
     * @param frame        latest Limelight result, or null when there is none or it is stale
     * @return motor power, -1..1; positive power makes angleDeg increase
     */
    public double update(double nowSec, double angleDeg, double poseX, double poseY, double headingRad,
                         double manualStickX, Frame frame) {
        double power = step(nowSec, angleDeg, poseX, poseY, headingRad, manualStickX, frame);
        return guard(power, nowSec, angleDeg, manualStickX);
    }

    /**
     * Every limit here trusts the encoder. If the turret is jammed (on its cables, say) or the
     * encoder has stopped counting, the angle stands still while the power stays on, and
     * nothing else would ever stop it. So: more than 0.3 power for a second with under 1 deg of
     * movement cuts the power until the driver asks again (or lets go of the stick in manual),
     * or, in auto, until the camera vouches that the turret stood still (see below).
     */
    private double guard(double power, double now, double angle, double stick) {
        if (!auto && Math.abs(stick) < 0.06) faulted = false;
        boolean tagsInView = now - lastSeen[cell()] < TAG_FRESH_S;
        // The camera had our tags in view through the whole stalled second and has them now: the
        // turret really stood still (held by a ball, say); on a dead encoder it would have swung
        // them out of the picture. So it is safe to try again without the driver. Without the
        // camera's word it stays off until the driver asks (clearFault / toggleAuto).
        if (faulted && auto && retryOk && tagsInView && now - faultSince > RETRY_REST_S) clearFault();
        if (faulted) {
            state = "TURRET FAULT: no movement under power (" + (auto && retryOk ? "retrying" : "tap G2 left stick to retry") + ")";
            stallBoost = 0;
            integral = 0;
            return 0;
        }
        if (!finite(power) || !finite(angle)) return 0;
        if (Math.abs(power) <= 0.3 || Double.isNaN(guardAngle) || Math.abs(angle - guardAngle) >= 1.0) {
            guardAngle = angle;
            guardSince = now;
            guardInView = true;
            return power;
        }
        if (!tagsInView) guardInView = false;
        if (now - guardSince > 1.0) {
            faulted = true;
            faultSince = now;
            retryOk = guardInView;
            stallBoost = 0;
            integral = 0;
            return 0;
        }
        return power;
    }

    private double step(double nowSec, double angleDeg, double poseX, double poseY, double headingRad,
                        double manualStickX, Frame frame) {
        syncConfig();
        if (ODOMETRY_ONLY) { // the pose is the field pose, so the field's x axis is known
            fieldXx = 1;
            fieldXy = 0;
        }
        final double now = nowSec, angle = angleDeg;
        double dt = Double.isNaN(lastS) ? 0.02 : clip(now - lastS, 0.005, 0.1);
        rateDegS = Double.isNaN(lastAngle) ? 0.0 : (angle - lastAngle) / dt;
        lastS = now;
        lastAngle = angle;

        boolean poseOk = finite(poseX) && finite(poseY) && finite(headingRad);
        double rawX = poseX, rawY = poseY;
        if (poseOk) {
            // Our own position: odometry's steps, each split into the robot's forward and sideways
            // and corrected. With the correction at 1, 1 this is odometry itself.
            if (!finite(ownX) || ODOMETRY_ONLY) { // (field pose as given: it may be re-set at any time)
                ownX = rawX;
                ownY = rawY;
            } else {
                double dx = rawX - lastRawX, dy = rawY - lastRawY;
                double h = lastRawH + 0.5 * wrapRad(headingRad - lastRawH), ch = Math.cos(h), sh = Math.sin(h);
                double fw = odoFix[0] * (dx * ch + dy * sh), sd = odoFix[1] * (-dx * sh + dy * ch);
                ownX += fw * ch - sd * sh;
                ownY += fw * sh + sd * ch;
            }
            lastRawX = rawX;
            lastRawY = rawY;
            lastRawH = headingRad;
            poseX = ownX;
            poseY = ownY;
        }
        if (poseOk && finite(angle)) {
            Sample s = new Sample();
            s.t = now;
            s.x = poseX;
            s.y = poseY;
            s.rawX = rawX;
            s.rawY = rawY;
            s.h = headingRad;
            s.turret = angle;
            history.addLast(s);
            while (now - history.peekFirst().t > 1.0) history.removeFirst();
        }

        frameThisLoop = false;
        if (frame != null) {
            lastFrameS = now;
            if (frame.timestampMs != lastFrameTs) { // each camera frame once
                lastFrameTs = frame.timestampMs;
                frameThisLoop = true;
                processFrame(frame, now);
            }
        }
        frameFresh = now - lastFrameS < FRAME_TIMEOUT_S;
        if (!frameFresh) rawTagCount = 0;

        int c = cell();
        boolean tagsFresh = now - lastSeen[c] < TAG_FRESH_S;
        if (!tagsFresh || now - derivedSeen < TAG_FRESH_S && tagCount == 0) {
            tagCount = 0;
            bestTagId = -1;
            visionErrorDeg = Double.NaN;
            centerXIn = Double.NaN;
        }

        // Distance and direction to the opening, in every mode: the remembered one, or with
        // ODOMETRY_ONLY its place on the field (px, py are then the camera's map, used by
        // poseCorrection and CAMERA_AIM; the camera's frame-by-frame word is not followed).
        if (ODOMETRY_ONLY) {
            aimBias = 0;
            distBias = 0;
        }
        double aimX = ODOMETRY_ONLY ? openingX() : px[c], aimY = ODOMETRY_ONLY ? openingY(c) : py[c];
        boolean have = poseOk && finite(aimX) && finite(aimY);
        double desired = Double.NaN;
        if (have) {
            double[] axis = axisXY(poseX, poseY, headingRad);
            double dx = aimX - axis[0], dy = aimY - axis[1];
            distanceIn = Math.hypot(dx, dy);
            // The camera helping (see CAMERA_AIM): point at its spot for the opening.
            double sx = dx, sy = dy;
            camShiftIn = 0;
            if (ODOMETRY_ONLY) {
                double[] seen = CAMERA_AIM ? cameraSees(now) : null;
                boolean believed = seen != null && Math.hypot(seen[0], seen[1]) <= RELOCALIZE_MAX_IN;
                camWeight = !CAMERA_AIM || !finite(px[c]) || !finite(py[c]) ? 0.0
                        : clip(camWeight + (believed ? dt / Math.max(0.02, CAMERA_AIM_IN_S) : -dt / Math.max(0.02, CAMERA_AIM_OUT_S)), 0.0, 1.0);
                if (camWeight > 0) {
                    double mx = camWeight * (px[c] - aimX), my = camWeight * (py[c] - aimY);
                    sx += mx;
                    sy += my;
                    camShiftIn = Math.hypot(mx, my);
                }
            }
            desired = aimDeg(sx, sy, headingRad, c);
            // The camera's correction belongs to where the robot stood and faced when it was
            // seen; let go of it as the robot drives or turns away from there.
            double away = Math.hypot(poseX - biasX, poseY - biasY) / 36.0
                    + Math.abs(Math.toDegrees(wrapRad(headingRad - biasH))) / 90.0;
            double hold = clip(1.0 - away, 0.0, 1.0);
            desired += aimBias * hold;
            // A couple of inches either way is just the camera's depth noise, and the map's
            // long average is the better figure then. A real disagreement (odometry off) is
            // many inches, and then the camera's distance wins.
            double real = Math.signum(distBias) * Math.max(0.0, Math.abs(distBias) - 2.5);
            distanceIn = Math.max(1.0, distanceIn + real * hold);
            if (finite(fieldXx) && distanceIn > 1.0) {
                // 0 = straight into the opening, 90 = edge-on, more = from behind
                double k = (c == 0 ? 1 : -1) * Math.signum(ENTRY_OFFSET_IN);
                double cos = k * (-dx * fieldXy + dy * fieldXx) / Math.max(1.0, Math.hypot(dx, dy));
                shotAngleDeg = Math.toDegrees(Math.acos(clip(cos, -1, 1)));
            } else {
                shotAngleDeg = Double.NaN;
            }
        } else {
            distanceIn = Double.NaN;
            shotAngleDeg = Double.NaN;
        }

        if (!auto) {
            targetDeg = angle;
            tracking = false;
            scanning = false;
            lostSince = Double.NaN;
            resetPid();
            state = "MANUAL";
            double power = Math.abs(manualStickX) < 0.06 ? 0.0 : -manualStickX * MANUAL_POWER;
            return limited(power, angle);
        }

        if (finite(fixedDeg)) {
            targetDeg = clip(fixedDeg, -(LIMIT_DEG - 5.0), LIMIT_DEG - 5.0);
            targetRate = 0;
            tracking = false;
            scanning = false;
            lostSince = Double.NaN;
            state = String.format("HOLD %.0f deg", targetDeg);
        } else if (have) {
            double previous = targetDeg;
            targetDeg = chooseEquivalent(angle, desired, previous, tracking);
            // How fast the aim point moves from the robot's own motion. A jump (first lock,
            // flip, CELL switch) is not motion, and neither is a camera frame nudging the point.
            // (With ODOMETRY_ONLY a single frame does not nudge the aim, so every loop counts. Skipping
            // frame loops there left the rate at 0 whenever the camera had a new picture for
            // each loop, as it does on the real hub: no feedforward, and the turret trailed
            // several degrees behind while the robot drove.)
            double step = targetDeg - previous;
            if (!tracking || Math.abs(step) >= 20.0) targetRate = 0;
            else if (ODOMETRY_ONLY || !frameThisLoop) targetRate += 0.3 * (step / dt - targetRate);
            tracking = true;
            scanning = false;
            state = ODOMETRY_ONLY ? (camWeight > 0.5 ? "ODOMETRY + LIMELIGHT" : "ODOMETRY")
                    : !tagsFresh ? String.format("ODOM HOLD %.1fs", now - lastSeen[c])
                    : tagCount > 0 ? "VISION LOCK " + tagCount + " TAG(S)"
                    : "VISION LOCK (other CELL's tags)";

            // Pointed where the tags should be, the camera is working, and still no tags:
            // the remembered point is wrong. Forget it and look again.
            boolean shouldSee = !ODOMETRY_ONLY && frameFresh && Math.abs(targetDeg - angle) < 6.0
                    && distanceIn > 60.0 && distanceIn < 95.0
                    && (!finite(shotAngleDeg) || shotAngleDeg < 60.0);
            if (shouldSee && !tagsFresh) {
                if (Double.isNaN(lostSince)) lostSince = now;
                else if (now - lostSince > LOST_SEC) {
                    px[c] = Double.NaN;
                    py[c] = Double.NaN;
                    fixes[c] = 0;
                    lostSince = Double.NaN;
                    tracking = false;
                }
            } else {
                lostSince = Double.NaN;
            }
        } else if (AUTO_SCAN && !ODOMETRY_ONLY && !finite(px[c])) {
            targetRate = 0;
            tracking = false;
            lostSince = Double.NaN;
            double turnAt = LIMIT_DEG - SOFT_ZONE_DEG - 5.0;
            if (!scanning) {
                scanning = true;
                parked = false;
                scanTarget = angle;
                scanDir = angle > 0 ? -1 : 1;
                scanTurns = 0;
            }
            if (parked) {
                // Swept twice and found nothing: wait facing forward until the robot has moved.
                targetDeg = 0;
                state = "NO TAGS FOUND - WAITING";
                if (poseOk && (Math.hypot(poseX - parkX, poseY - parkY) > 24.0
                        || Math.abs(wrapRad(headingRad - parkH)) > Math.toRadians(45))) {
                    scanning = false;
                }
            } else {
                // A moving setpoint the position loop follows: slow enough to read tags, and if
                // the turret sticks the error grows until it moves.
                scanTarget = clip(scanTarget + scanDir * SCAN_DEG_PER_SEC * dt, angle - 30.0, angle + 30.0);
                if (scanTarget >= turnAt) {
                    scanTarget = turnAt;
                    if (scanDir > 0) scanTurns++;
                    scanDir = -1;
                } else if (scanTarget <= -turnAt) {
                    scanTarget = -turnAt;
                    if (scanDir < 0) scanTurns++;
                    scanDir = 1;
                }
                targetDeg = scanTarget;
                state = "SCANNING FOR TAGS";
                if (scanTurns >= 3) {
                    parked = true;
                    parkX = poseX;
                    parkY = poseY;
                    parkH = headingRad;
                }
            }
        } else {
            targetDeg = angle;
            targetRate = 0;
            tracking = false;
            scanning = false;
            lostSince = Double.NaN;
            integral = 0;
            state = finite(px[c]) ? "NO POSE - HOLD" : "WAIT FOR TARGET";
        }

        double error = targetDeg - angle;
        // Counter-rotate with the robot instead of waiting for an error to build.
        double feed = signsTrusted() && Math.abs(targetRate) > 5.0 ? KV * targetRate : 0.0;

        boolean targetMoving = Math.abs(targetRate) > 3.0;
        // Arriving needs the tight band; having arrived, a wider one (unless the aim point is
        // really moving, which the turret should follow closely).
        double band = settled && !targetMoving ? DEADBAND_DEG * Math.max(1.0, HOLD_BAND) : DEADBAND_DEG;
        settled = Math.abs(error) < band;
        if (settled) {
            lastError = error;
            integral = 0;
            stallRefAngle = Double.NaN;
            // On target. Standing still: power off. Following a moving aim point: keep the
            // friction push that got us here, or the turret drops behind again at once.
            if (targetMoving && stallBoost * targetRate > 0) stallBoost *= Math.exp(-dt / 1.0);
            else stallBoost = 0;
            return limited(clip(feed + stallBoost, -1, 1), angle);
        }

        integral = clip(integral + error * dt, -40.0, 40.0);
        double derivative = Double.isNaN(lastError) ? 0.0 : (error - lastError) / dt; // no kick after a reset
        lastError = error;

        // Outside the deadband and the proportional push is too weak for the friction: either
        // the turret is not moving at all, or it is trailing a few degrees behind a moving aim
        // point. Add power until the error closes. Not during a big slew, which needs none.
        if (STALL_BOOST_PER_SEC > 0) {
            if (stallBoost * error < 0) stallBoost = 0;
            boolean stalled = false;
            if (Double.isNaN(stallRefAngle) || Math.abs(angle - stallRefAngle) > 0.35) {
                // It moved (one encoder count is enough). For a target that is standing still,
                // drop the extra push at once: carrying it on is what makes the turret lurch
                // past and hunt. It then creeps the last bit in small steps.
                stallRefAngle = angle;
                stallRefS = now;
                if (!targetMoving) stallBoost = 0;
            } else if (now - stallRefS > 0.15) {
                stalled = true;
            }
            // (not when the travel-limit cap is what is holding it back)
            boolean atLimit = error > 0 ? angle > LIMIT_DEG - SOFT_ZONE_DEG : angle < -(LIMIT_DEG - SOFT_ZONE_DEG);
            if (atLimit) {
                stallBoost = 0;
            } else if (stalled || Math.abs(error) < 8.0 && targetMoving) {
                stallBoost = clip(stallBoost + Math.signum(error) * STALL_BOOST_PER_SEC * dt,
                        -STALL_BOOST_MAX, STALL_BOOST_MAX);
            }
        } else {
            stallBoost = 0;
        }

        double power = KP * error + KI * integral + KD * derivative + KF * Math.signum(error) + feed + stallBoost;
        return limited(clip(power, -1, 1), angle);
    }

    /**
     * Travel limits: no power outward at or past the limit, and the closer the turret is (or is
     * about to be), the less outward power is allowed. A cap, not a scale, so small corrections
     * still work right next to a limit.
     */
    private double limited(double power, double angle) {
        if (!finite(power)) return 0;
        double forecast = angle + rateDegS * LIMIT_LOOKAHEAD_S;
        if (power > 0) {
            if (angle >= LIMIT_DEG) return 0;
            power = Math.min(power, clip((LIMIT_DEG - Math.max(angle, forecast)) / SOFT_ZONE_DEG, 0, 1));
        } else if (power < 0) {
            if (angle <= -LIMIT_DEG) return 0;
            power = Math.max(power, -clip((LIMIT_DEG + Math.min(angle, forecast)) / SOFT_ZONE_DEG, 0, 1));
        }
        return clip(power, -1, 1);
    }

    /**
     * The same direction inside the travel limits. Stay on the turn the turret is already on for
     * as long as that stays 5 deg clear of a limit; only then go the long way round to the
     * nearest other one. Without that, a target sitting right at a limit flips back and forth.
     */
    private static double chooseEquivalent(double current, double desired, double previous, boolean keep) {
        double hold = LIMIT_DEG - 5.0;
        if (keep && finite(previous)) {
            double same = desired + 360.0 * Math.round((previous - desired) / 360.0);
            if (Math.abs(same) <= hold) return same;
        }
        double best = clip(desired, -hold, hold), cost = Double.POSITIVE_INFINITY;
        for (int k = -2; k <= 2; k++) {
            double candidate = desired + 360.0 * k;
            if (Math.abs(candidate) > hold) continue;
            double d = Math.abs(candidate - current);
            if (d < cost) {
                cost = d;
                best = candidate;
            }
        }
        return best;
    }

}
