package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import java.util.function.DoubleFunction;
import java.util.function.Predicate;
import java.util.function.ToDoubleFunction;

/**
 * Off-robot simulator for {@link TurretTracker}, driven as a black box through its public API.
 *
 * World model is derived independently from the BIOBUZZ manual (section 9.6 HIVE/CELL, 9.9
 * AprilTags): rigid 30 deg rocker HIVEs, CELL entry point, downward-facing tag clusters; a turret
 * motor with lag and friction; a Limelight with FOV, obliqueness, noise, dropout and latency; and
 * odometry relative to the start pose. Scores the pointing error at the alliance's up CELL.
 *
 * Run: bash TeamCode/src/test/run-tracker-sim.sh [S1 S3 ...] [--seed=N] [--combo=+1,-1]
 *      [--trace=ID,+1,-1] [--geom]
 */
public final class TurretTrackerSim {

    // ---------------- PASS thresholds (deg, in, s) ----------------
    static final double JITTER_MAX = 0.35;        // std of the turret angle over the last 2 s of a still-robot run
    static final double SS_MAX = 1.5;             // S0 S1 S2 S7 S9 S11 S14 steady-state |pointing error|
    static final double S12_SS_MAX = 2.5;
    static final double DIST_MAX = 3.0;           // S2 S9 S14 |getDistanceIn() error|, last 2 s
    static final double S12_DIST_STD_MAX = 2.0;
    static final double S3_SPIN_MAX = 8, S3_AFTER_MAX = 2;
    static final double S4_DURING_MAX = 5, S4_AFTER_MAX = 2;
    static final double S5_BLACKOUT_MAX = 6, S5_AFTER_MAX = 2;
    static final double S6_SIDE_MAX_S = 2.5, S6_ARRIVAL_MAX = 2.0, S6_WRONG_FRAC_MAX = 0.10; // = the ~0.5 s it takes to be sure of a TIP, over this window
    static final double S7_SIDE_MAX_S = 6.0;
    static final double S8_ERR_MAX = 6, S8_STD_MAX = 1;
    static final double LIMIT_DEG = 190;          // every run: |reported angle| must stay inside
    static final double S10_RECOVER_S = 4, S10_RECOVER_ERR = 2;
    static final double S13_DURING_MAX = 8, S13_AFTER_MAX = 2.5;
    static final double STILL_S = 10.0;           // still-robot runs that begin with a search (worst-case sweep ~5 s)
    static final double SETTLE_S = 1.0;           // "after X" windows start this long after X
    static final double FLIP_GRACE_S = 0.8;       // S3: skip error this long after a forced-flip band

    // ---------------- Field (manual 9.6, 9.9), inches ----------------
    static final double PIVOT_Y = 72, PIVOT_Z = 43.95, HIVE_HALF = 25.5 / 2;
    static final double TILT = Math.toRadians(30);
    static final double CELL_INNER = 18.84 / 2, CELL_LEN = 12.04, CELL_OUTER = CELL_INNER + CELL_LEN;
    static final double OPEN_BOTTOM_Z = 53.5;     // up CELL lower lip above tiles (Fig 9-10)
    /** Bottom face offset from the pivot axis along the rocker's "up" normal (negative = below). */
    static final double BOTTOM_OFF = (OPEN_BOTTOM_Z - PIVOT_Z - CELL_OUTER * Math.sin(TILT)) / Math.cos(TILT);
    static final double ENTRY_UP = 3.8;           // entry point: up the opening plane from the lip
    static final double TAG_BACK = 9.938 - 2.75;  // tag row behind the front edge, along the bottom face
    static final double[] TAG_DX = {-6.5, -2.75, 2.75, 6.5};
    static final double TAG_SIZE = 3.25;

    // ---------------- Turret, camera, timing ----------------
    static final double DT = 0.001, NO_LOAD_DPS = 864, MOTOR_TAU = 0.08, KINETIC = 0.04;
    static final double BREAKAWAY = 0.06, STICKY_BREAKAWAY = 0.12;
    // Real-hardware imperfections the controller is not told about (command line: --lash=1.5 --axis=3,2).
    // Gear backlash: the turret (and the camera on it) lags the motor's encoder by up to half of this
    // either way. Turret yaw axis offset from the odometry point, robot frame (forward, left), inches.
    static double LASH_DEG = 0, AXIS_FWD = 0, AXIS_LEFT = 0;
    // S19, shooting on the move. The shot as the team gave it: the ball leaves 55 deg above level, 16 in
    // up, with whatever speed scores from the distance the tracker reports (that sets the RPM), plus the
    // robot's own velocity. --lead=0 shows the same runs without the tracker leading its aim.
    static final double SHOT_ANGLE = Math.toRadians(55), SHOT_EXIT_Z = 16, GRAVITY = 386.09;
    static double LEAD = 1;
    // --llscale=2: the Limelight reports every 3D position this many times too far (wrong tag size set).
    static double LL_SCALE = 1;
    // Odometry faults (--odo=1,-1 --pod=4,3): what odometry reports per inch really travelled along the
    // robot's forward and sideways (-1 = that pod counts backwards), and how far the point odometry
    // tracks is from the robot's true turning center (wrong pod offsets), forward and left, inches.
    static double ODO_FWD = 1, ODO_SIDE = 1, POD_FWD = 0, POD_LEFT = 0, FIX_FWD = 1, FIX_SIDE = 1;
    // The controller only sees whole encoder counts: REV HD Hex 28 cpr x (68/13) x (84/29) x 2.75 turret drive.
    static final double ENC_TICKS_PER_DEG = 28.0 * (68.0 / 13.0) * (84.0 / 29.0) * 2.75 / 360.0;
    static final double CAM_FWD = 3.70, CAM_Z = 12.8, CAM_PITCH = Math.toRadians(20), HFOV = 27.25, VFOV = 21;
    static final double MIN_GRAZE_DEG = 12, MIN_WIDTH_DEG = 0.55, DIR_NOISE_DEG = 0.1, RANGE_NOISE = 0.02;
    static final double DROPOUT = 0.10;
    static final int FRAME_MS = 25, POLL_MS = 10;
    static final double LATENCY = 0.035, STALE = 0.35, LOOP = 0.012, JITTER = 0.004, TS_OFFSET_MS = 987654;
    static final double DRIFT_IN_PER_MIN = 0.5, DRIFT_DEG_PER_MIN = 0.3;

    // ======================= geometry =======================
    static final class Tag3 {
        final int id; final double[] p, n;
        Tag3(int id, double[] p, double[] n) { this.id = id; this.p = p; this.n = n; }
    }

    static final class Cell {
        double[] lip, entry, cluster, normal, out; // out: floor unit vector the opening faces
        final Tag3[] tags = new Tag3[4];
    }

    static double hiveX(boolean blue) { return 72 + (blue ? HIVE_HALF : -HIVE_HALF); }

    /** One CELL of a HIVE, in the rocker state where this CELL is up or down. */
    static Cell cell(boolean blue, boolean audience, boolean up) {
        double s = audience ? -1 : 1, e = up ? TILT : -TILT;
        double[] u = {0, s * Math.cos(e), Math.sin(e)};   // pivot -> this CELL, along the rocker
        double[] n = {0, -s * Math.sin(e), Math.cos(e)};  // rocker "up" (bottom face -> apex)
        double[] piv = {hiveX(blue), PIVOT_Y, PIVOT_Z};
        Cell c = new Cell();
        c.lip = add(piv, add(scale(u, CELL_OUTER), scale(n, BOTTOM_OFF)));
        c.entry = add(c.lip, scale(n, ENTRY_UP));
        c.cluster = add(c.lip, scale(u, -TAG_BACK));
        c.normal = scale(n, -1);
        c.out = new double[]{0, s};
        int[] ids = blue ? (audience ? new int[]{38, 39, 40, 41} : new int[]{45, 44, 43, 42})
                         : (audience ? new int[]{34, 35, 36, 37} : new int[]{33, 32, 31, 30});
        for (int i = 0; i < 4; i++) c.tags[i] = new Tag3(ids[i], add(c.cluster, new double[]{TAG_DX[i], 0, 0}), c.normal);
        return c;
    }

    /** Tag center in camera space (X right, Y down, Z out), camera mounted as on the robot. */
    static double[] toCam(double rx, double ry, double psi, double[] p) {
        double c = Math.cos(psi), s = Math.sin(psi);
        double dx = p[0] - (rx + CAM_FWD * c), dy = p[1] - (ry + CAM_FWD * s), dz = p[2] - CAM_Z;
        double fwd = dx * c + dy * s;
        return new double[]{dx * s - dy * c,
                fwd * Math.sin(CAM_PITCH) - dz * Math.cos(CAM_PITCH),
                fwd * Math.cos(CAM_PITCH) + dz * Math.sin(CAM_PITCH)};
    }

    /** Cosine of obliqueness if the tag is detectable (noise and dropout aside), else NaN. */
    static double detect(double rx, double ry, double psi, Tag3 g, double[] v) {
        if (v[2] <= 0) return Double.NaN;
        if (Math.abs(Math.toDegrees(Math.atan2(v[0], v[2]))) > HFOV) return Double.NaN;
        if (Math.abs(Math.toDegrees(Math.atan2(v[1], v[2]))) > VFOV) return Double.NaN;
        double[] cam = {rx + CAM_FWD * Math.cos(psi), ry + CAM_FWD * Math.sin(psi), CAM_Z};
        double[] d = sub(cam, g.p);
        double r = norm(d), cosOb = dot(d, g.n) / r;
        if (cosOb < Math.sin(Math.toRadians(MIN_GRAZE_DEG))) return Double.NaN;
        if (Math.toDegrees(TAG_SIZE * cosOb / r) < MIN_WIDTH_DEG) return Double.NaN;
        return cosOb;
    }

    static boolean anyDetectable(double rx, double ry, double psi, Tag3[] tags) {
        for (Tag3 g : tags) if (!Double.isNaN(detect(rx, ry, psi, g, toCam(rx, ry, psi, g.p)))) return true;
        return false;
    }

    // ======================= runs =======================
    interface Eval { String apply(Run r, List<S> s, boolean[] ok); }

    static final class Run {
        String label, base; int enc, flip; long seed;
        boolean blue = false, toldAudience = true;      // what the controller is told
        boolean redAudUp = true, blueAudUp = false;     // truth at t = 0
        double tipAt = Double.NaN;                      // alliance HIVE tips (instantaneous)
        DoubleFunction<double[]> motion; double dur;    // true pose (x, y, heading rad) vs time
        double breakaway = BREAKAWAY, dropout = DROPOUT, noiseMul = 1; boolean drift;
        double hideFrom = Double.NaN, hideTo = Double.NaN, unplugFrom = Double.NaN, unplugTo = Double.NaN;
        Tag3[] wall; double[] wallTarget;               // S8 practice board
        boolean odomOnly;                               // S17 S18 S19: odometry reports the field pose, the camera only re-locates
        boolean lead;                                   // S19: the tracker leads its aim for the robot's motion
        double odoNoise;                                // S19: jitter on the reported position, inches (std)
        int frameMs = FRAME_MS, loopMs = 0;             // S19: camera faster than a slow OpMode loop, as on the robot
        double buttonAt = Double.NaN;                   // S18: the driver holds the re-locate button from then until it takes
        double startErrX, startErrY;                    // S18: odometry was started this far from where the robot really is
        Eval eval;

        boolean audUp(boolean b, double t) { return (b ? blueAudUp : redAudUp) ^ (b == blue && t >= tipAt); }

        Tag3[] worldTags(double t) {
            if (wall != null) return wall;
            List<Tag3> all = new ArrayList<>();
            for (boolean b : new boolean[]{false, true})
                for (boolean aud : new boolean[]{true, false})
                    all.addAll(Arrays.asList(cell(b, aud, aud == audUp(b, t)).tags));
            return all.toArray(new Tag3[0]);
        }
    }

    /** One OpMode-loop sample. */
    static final class S {
        double t, x, y, err, errDown, dist, distErr, rep, needRep, power, poseErr, miss, lead; int nTags; String status;
        boolean aud, audTruth, upVis;
    }

    static final class Cap { double tc; TurretTracker.Tag[] tags; }

    static final class Result { List<S> s = new ArrayList<>(); String fault; double minRep, maxRep; }

    static Result simulate(Run r, boolean trace) {
        Random rnd = new Random(r.seed);
        TurretTracker.AIM_DIRECTION = r.enc * r.flip;
        // S8 is practice with a lone tag cluster that is not on a HIVE: the team turns these two off for that.
        TurretTracker.AIM_FROM_OTHER_CELL = r.wall == null;
        TurretTracker.AUTO_CELL_SWITCH = r.wall == null;
        TurretTracker.ODO_FIX_FWD = FIX_FWD;
        TurretTracker.ODO_FIX_SIDE = FIX_SIDE;
        TurretTracker.ODOMETRY_ONLY = r.odomOnly;
        TurretTracker.LEAD_SCALE = r.lead ? LEAD : 0;
        int cfgOdomSign = TurretTracker.ODOM_SIGN;
        if (r.odomOnly) TurretTracker.ODOM_SIGN = r.enc; // no camera to learn it from: the team sets it
        TurretTracker tr = new TurretTracker();
        tr.selectCluster(r.blue, r.toldAudience);
        tr.setAuto(true);
        Result res = new Result();
        double ang = 0, w = 0, power = 0, heldArrival = -1, lastPoll = 0, nextLoop = 0, nextTrace = 0;
        double trueAng = 0; // where the turret really points (reported units); ang is the encoder
        double odoX = 0, odoY = 0, prevQx = Double.NaN, prevQy = 0;
        double fixX = r.startErrX, fixY = r.startErrY; // odometry's position error: start error + the tracker's corrections
        double buttonFrom = Double.isNaN(r.buttonAt) ? Double.POSITIVE_INFINITY : r.buttonAt;
        double[] p0 = r.motion.apply(0);
        ArrayDeque<Cap> queue = new ArrayDeque<>();
        Cap held = null;
        if (trace) System.out.println("     t  needRep      rep     err   power  tags   dist  status");
        int steps = (int) Math.round(r.dur * 1000);
        for (int k = 0; k <= steps; k++) {
            double t = k / 1000.0;
            double[] robot = r.motion.apply(t);
            {   // odometry integrates what its pods see, in the robot's own forward / sideways
                double ch = Math.cos(robot[2]), sh = Math.sin(robot[2]);
                double qx = robot[0] + POD_FWD * ch - POD_LEFT * sh, qy = robot[1] + POD_FWD * sh + POD_LEFT * ch;
                if (!Double.isNaN(prevQx)) {
                    double dxw = qx - prevQx, dyw = qy - prevQy;
                    double fw = ODO_FWD * (dxw * ch + dyw * sh), sd = ODO_SIDE * (-dxw * sh + dyw * ch);
                    double oh0 = robot[2] - p0[2];
                    odoX += fw * Math.cos(oh0) - sd * Math.sin(oh0);
                    odoY += fw * Math.sin(oh0) + sd * Math.cos(oh0);
                }
                prevQx = qx;
                prevQy = qy;
            }
            if (ang - trueAng > LASH_DEG / 2) trueAng = ang - LASH_DEG / 2;
            else if (ang - trueAng < -LASH_DEG / 2) trueAng = ang + LASH_DEG / 2;
            // everything physical happens at the turret axis; odometry reports the robot point
            double[] pose = {robot[0] + AXIS_FWD * Math.cos(robot[2]) - AXIS_LEFT * Math.sin(robot[2]),
                    robot[1] + AXIS_FWD * Math.sin(robot[2]) + AXIS_LEFT * Math.cos(robot[2]), robot[2]};
            double psi = pose[2] + r.enc * Math.toRadians(trueAng);
            if (k % r.frameMs == 0 && !(t >= r.unplugFrom && t < r.unplugTo)) queue.add(capture(r, t, pose, psi, rnd));
            if (k % POLL_MS == 0) {
                lastPoll = t;
                while (!queue.isEmpty() && queue.peek().tc + LATENCY <= t + 1e-9) { held = queue.poll(); heldArrival = t; }
            }
            if (t >= nextLoop - 1e-9) {
                nextLoop = t + (r.loopMs > 0 ? r.loopMs / 1000.0 : LOOP) + (2 * rnd.nextDouble() - 1) * JITTER;
                TurretTracker.Frame f = null;
                if (held != null && t - heldArrival <= STALE) {
                    f = new TurretTracker.Frame();
                    f.timestampMs = held.tc * 1000 + TS_OFFSET_MS;
                    f.latencyMs = (t - lastPoll) * 1000 + LATENCY * 1000;
                    f.tags = new TurretTracker.Tag[held.tags.length];
                    for (int i = 0; i < f.tags.length; i++) f.tags[i] = copy(held.tags[i]);
                }
                double ox = odoX, oy = odoY, oh = pose[2] - p0[2];
                if (r.drift) {
                    ox += DRIFT_IN_PER_MIN * t / 60 * Math.sqrt(0.5);
                    oy += DRIFT_IN_PER_MIN * t / 60 * Math.sqrt(0.5);
                    oh += Math.toRadians(DRIFT_DEG_PER_MIN) * t / 60;
                }
                if (r.odomOnly) { // odometry was started at the robot's real field pose
                    double c0 = Math.cos(p0[2]), s0 = Math.sin(p0[2]), fx = p0[0] + ox * c0 - oy * s0;
                    oy = p0[1] + ox * s0 + oy * c0 + fixY;
                    ox = fx + fixX;
                    oh += p0[2];
                }
                if (r.odoNoise > 0) {
                    ox += r.odoNoise * rnd.nextGaussian();
                    oy += r.odoNoise * rnd.nextGaussian();
                }
                oh = Math.atan2(Math.sin(oh), Math.cos(oh)); // odometry reports a wrapped heading
                double out;
                try {
                    out = tr.update(t, Math.rint(ang * ENC_TICKS_PER_DEG) / ENC_TICKS_PER_DEG, ox, oy, oh, 0, f);
                } catch (Throwable e) {
                    res.fault = "update() threw " + e;
                    break;
                }
                if (Double.isNaN(out) || Math.abs(out) > 1) { res.fault = "bad power " + out; break; }
                power = out;
                double[] fix = tr.poseCorrection(t); // the OpMode adds it to the Pinpoint's position
                if (fix == null && t >= buttonFrom) {
                    fix = tr.poseCorrectionNow(t);
                    if (fix != null) buttonFrom = Double.POSITIVE_INFINITY;
                }
                if (fix != null) { fixX += fix[0]; fixY += fix[1]; }

                S x = new S();
                x.t = t; x.x = pose[0]; x.y = pose[1]; x.rep = trueAng; x.power = power; x.poseErr = Math.hypot(fixX, fixY); x.lead = tr.getLeadIn();
                {   // A ball fired now: thrown along the turret hard enough to score from the distance the
                    // tracker reports, and carried along by the robot. Where is it when it is level with the entry?
                    double[] e = cell(r.blue, r.audUp(r.blue, t), true).entry, b = r.motion.apply(t - 0.001);
                    double vx = (robot[0] - b[0]) / 0.001, vy = (robot[1] - b[1]) / 0.001, d = tr.getDistanceIn();
                    double air = Math.sqrt(2 * Math.max(0, d * Math.tan(SHOT_ANGLE) - (e[2] - SHOT_EXIT_Z)) / GRAVITY);
                    x.miss = Math.hypot(pose[0] + vx * air + d * Math.cos(psi) - e[0], pose[1] + vy * air + d * Math.sin(psi) - e[1]);
                }
                double[] tgt, down = null; Tag3[] upTags = null;
                boolean audUp = r.audUp(r.blue, t);
                if (r.wall != null) tgt = r.wallTarget;
                else {
                    Cell up = cell(r.blue, audUp, true);
                    tgt = up.entry; upTags = up.tags;
                    down = cell(r.blue, !audUp, false).cluster;
                }
                double bearing = Math.atan2(tgt[1] - pose[1], tgt[0] - pose[0]);
                x.err = wrapDeg(Math.toDegrees(psi - bearing));
                x.errDown = down == null ? Double.NaN
                        : wrapDeg(Math.toDegrees(psi - Math.atan2(down[1] - pose[1], down[0] - pose[0])));
                x.dist = Math.hypot(tgt[0] - pose[0], tgt[1] - pose[1]);
                x.distErr = tr.getDistanceIn() - x.dist;
                x.needRep = r.enc * wrapDeg(Math.toDegrees(bearing - pose[2]));
                x.nTags = f == null ? -1 : f.tags.length;
                x.status = tr.status();
                x.aud = tr.isAudienceSide();
                x.audTruth = audUp;
                x.upVis = upTags != null && anyDetectable(pose[0], pose[1], bearing, upTags);
                res.s.add(x);
                if (trace && t >= nextTrace - 1e-9) {
                    nextTrace += 0.05;
                    System.out.printf(Locale.US, "%6.3f %8.2f %8.2f %7.2f %7.3f %5s %6.1f  %s%n", t,
                            ang + wrapDeg(x.needRep - ang), ang, x.err, power,
                            f == null ? "null" : String.valueOf(f.tags.length), tr.getDistanceIn(), x.status);
                }
            }
            // turret motor: first-order lag to no-load speed, kinetic friction, static breakaway
            if (w == 0) {
                if (Math.abs(power) > r.breakaway)
                    w = NO_LOAD_DPS * (power - Math.signum(power) * KINETIC) / MOTOR_TAU * DT;
            } else {
                double nw = w + (NO_LOAD_DPS * (power - Math.signum(w) * KINETIC) - w) / MOTOR_TAU * DT;
                if (Math.signum(nw) != Math.signum(w) && Math.abs(power) <= r.breakaway) nw = 0;
                w = nw;
            }
            ang += w * DT;
            res.minRep = Math.min(res.minRep, ang);
            res.maxRep = Math.max(res.maxRep, ang);
        }
        TurretTracker.ODOM_SIGN = cfgOdomSign;
        return res;
    }

    static Cap capture(Run r, double t, double[] pose, double psi, Random rnd) {
        Cap c = new Cap();
        c.tc = t;
        List<TurretTracker.Tag> out = new ArrayList<>();
        if (!(t >= r.hideFrom && t < r.hideTo)) {
            for (Tag3 g : r.worldTags(t)) {
                double[] v = toCam(pose[0], pose[1], psi, g.p);
                double cosOb = detect(pose[0], pose[1], psi, g, v);
                if (Double.isNaN(cosOb) || rnd.nextDouble() < r.dropout) continue;
                double rng = norm(v);
                double az = Math.atan2(v[0], v[2]) + Math.toRadians(DIR_NOISE_DEG) * rnd.nextGaussian();
                double el = Math.atan2(v[1], Math.hypot(v[0], v[2])) + Math.toRadians(DIR_NOISE_DEG) * rnd.nextGaussian();
                double rn = rng + r.noiseMul * RANGE_NOISE * rng * (rng / 60) * rnd.nextGaussian();
                TurretTracker.Tag tag = new TurretTracker.Tag();
                tag.id = g.id;
                tag.x = r.flip * rn * Math.cos(el) * Math.sin(az);
                tag.y = r.flip * rn * Math.sin(el);
                tag.z = rn * Math.cos(el) * Math.cos(az);
                tag.x *= LL_SCALE; tag.y *= LL_SCALE; tag.z *= LL_SCALE;
                tag.txDeg = Math.toDegrees(Math.atan2(tag.x, tag.z));
                double wDeg = Math.toDegrees(TAG_SIZE * cosOb / rng);
                tag.area = 100 * wDeg * wDeg / (4 * HFOV * VFOV);
                out.add(tag);
            }
        }
        c.tags = out.toArray(new TurretTracker.Tag[0]);
        return c;
    }

    static TurretTracker.Tag copy(TurretTracker.Tag a) {
        TurretTracker.Tag b = new TurretTracker.Tag();
        b.id = a.id; b.txDeg = a.txDeg; b.x = a.x; b.y = a.y; b.z = a.z; b.area = a.area;
        return b;
    }

    // ======================= scenarios =======================
    static final String[] ALL = {"S0", "S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8", "S9", "S10", "S11", "S12", "S13", "S14", "S15", "S16", "S17", "S18", "S19"};

    static Run make(String base, String label, int enc, int flip, long seed) {
        Run r = new Run();
        r.base = base; r.label = label; r.enc = enc; r.flip = flip;
        r.seed = seed * 1000003L + label.hashCode() * 31L + enc * 7 + flip * 3;
        return r;
    }

    /** Floor point d inches from tgt along the opening's outward direction rotated by theta; plus bearing back. */
    static double[] standoff(double[] tgt, double[] out, double d, double thetaDeg) {
        double a = Math.atan2(out[1], out[0]) + Math.toRadians(thetaDeg);
        double x = tgt[0] + d * Math.cos(a), y = tgt[1] + d * Math.sin(a);
        return new double[]{x, y, Math.atan2(tgt[1] - y, tgt[0] - x)};
    }

    /** Random-signed initial pointing offset (turret reads 0 at start, so the chassis carries it). */
    static double offsetSign(Run r) { return new Random(r.seed ^ 0x9E3779B97F4A7C15L).nextBoolean() ? 1 : -1; }

    /** Still robot in front of the alliance's up CELL (truth at t = 0). */
    static Run still(Run r, double d, double theta, double offsetDeg, double dur, Eval ev) {
        Cell c = cell(r.blue, r.audUp(r.blue, 0), true);
        double[] p = standoff(c.entry, c.out, d, theta);
        double h = p[2] + offsetSign(r) * Math.toRadians(offsetDeg);
        r.motion = t -> new double[]{p[0], p[1], h};
        r.dur = dur; r.eval = ev;
        return r;
    }

    static double ramp(double t, double a, double b) { return Math.max(0, Math.min(1, (t - a) / (b - a))); }

    /** 0..1 like ramp, but as a robot drives it: speeding up evenly for the first ta seconds and slowing down for the last. */
    static double drive(double t, double a, double b, double ta) {
        double x = t - a, T = b - a, v = 1 / (T - ta);
        return x <= 0 ? 0 : x < ta ? 0.5 * v * x * x / ta : x < T - ta ? v * (x - ta / 2) : x < T ? 1 - 0.5 * v * (T - x) * (T - x) / ta : 1;
    }

    static List<Run> build(String base, int e, int f, long seed) {
        List<Run> L = new ArrayList<>();
        switch (base) {
            case "S0": L.add(still(make(base, "S0", e, f, seed), 60, 0, 15, 6, steady(SS_MAX, false))); break;
            case "S1": L.add(still(make(base, "S1", e, f, seed), 60, 0, 100, STILL_S, steady(SS_MAX, false))); break;
            case "S2":
                for (int th : new int[]{30, 45, 60}) for (int d : new int[]{70, 110}) for (int sd : new int[]{1, -1})
                    L.add(still(make(base, "S2-" + th + "-" + d + (sd > 0 ? "+" : "-"), e, f, seed), d, sd * th, 100, STILL_S,
                            steady(SS_MAX, true)));
                break;
            case "S3": {
                Run r = still(make(base, "S3", e, f, seed), 70, 0, 20, 19.5, TurretTrackerSim::evalS3);
                DoubleFunction<double[]> m = r.motion;
                r.motion = t -> { double[] p = m.apply(t); p[2] += Math.toRadians(90) * Math.max(0, Math.min(12, t - 4)); return p; };
                L.add(r); break;
            }
            case "S4": {
                Run r = make(base, "S4", e, f, seed);
                Cell c = cell(false, true, true);
                double T = 80 * Math.toRadians(55) / 30, a0 = Math.atan2(c.out[1], c.out[0]);
                double h0 = standoff(c.entry, c.out, 80, 0)[2] + offsetSign(r) * Math.toRadians(20);
                r.motion = t -> {
                    double k = ramp(t, 4, 4 + T), a = a0 + k * Math.toRadians(55);
                    return new double[]{c.entry[0] + 80 * Math.cos(a), c.entry[1] + 80 * Math.sin(a), h0 - k * T * Math.toRadians(40)};
                };
                r.dur = 4 + T + SETTLE_S + 2.5;
                r.eval = (rr, s, ok) -> {
                    double during = maxAbs(s, 4, 4 + T, x -> x.err), after = maxAbs(s, 4 + T + SETTLE_S, 4 + T + SETTLE_S + 2, x -> x.err);
                    ok[0] = during <= S4_DURING_MAX && after <= S4_AFTER_MAX;
                    return fmt("move=%.2f after=%.2f", during, after);
                };
                L.add(r); break;
            }
            case "S5": {
                Run r = still(make(base, "S5", e, f, seed), 80, 0, 20, 15.5, null);
                DoubleFunction<double[]> m = r.motion;
                double[] side = {1, 0}; // perpendicular to the opening's outward normal (0,-1)
                r.motion = t -> {
                    double[] p = m.apply(t);
                    p[2] += Math.toRadians(60) * (ramp(t, 4, 5) - ramp(t, 5, 6)) + Math.toRadians(90) * ramp(t, 6, 10);
                    p[0] += 30 * ramp(t, 6, 10) * side[0];
                    p[1] += 30 * ramp(t, 6, 10) * side[1];
                    return p;
                };
                r.hideFrom = 6; r.hideTo = 12; r.drift = true;
                r.eval = (rr, s, ok) -> {
                    double bo = maxAbs(s, 10, 12, x -> x.err), after = maxAbs(s, 12 + SETTLE_S, 14 + SETTLE_S, x -> x.err);
                    ok[0] = bo <= S5_BLACKOUT_MAX && after <= S5_AFTER_MAX;
                    return fmt("blackout=%.2f after=%.2f", bo, after);
                };
                L.add(r); break;
            }
            case "S6": L.add(buildS6(make(base, "S6", e, f, seed))); break;
            case "S17":
                // Aim by odometry, pose right from the start (the camera may re-locate but has
                // nothing to add): each alliance's up CELL, a quick turn there and back, then
                // 30 in sideways while turning 90 deg.
                for (boolean blue : new boolean[]{false, true}) {
                    Run r = make(base, blue ? "S17-blue" : "S17-red", e, f, seed);
                    r.blue = blue; r.toldAudience = !blue; r.odomOnly = true; r.drift = true;
                    still(r, 80, 25, 20, 13, null);
                    DoubleFunction<double[]> m = r.motion;
                    r.motion = t -> {
                        double[] p = m.apply(t);
                        p[2] += Math.toRadians(60) * (ramp(t, 4, 5) - ramp(t, 5, 6)) + Math.toRadians(90) * ramp(t, 6, 10);
                        p[0] += 30 * ramp(t, 6, 10);
                        return p;
                    };
                    r.eval = (rr, s, ok) -> {
                        double first = firstWithin(s, 2), turn = maxAbs(s, 4, 6 + SETTLE_S, x -> x.err);
                        double move = maxAbs(s, 6 + SETTLE_S, 10, x -> x.err);
                        double after = maxAbs(s, 10 + SETTLE_S, 13, x -> x.err), de = maxAbs(s, 2, 13, x -> x.distErr);
                        double pe = maxAbs(s, 0, 13, x -> x.poseErr); // re-locating must not spoil a good pose
                        ok[0] = first <= 2 && turn <= S3_SPIN_MAX && move <= S4_DURING_MAX && after <= SS_MAX && de <= DIST_MAX && pe <= 1.5;
                        return fmt("t<2=%s turn=%.2f move=%.2f after=%.2f dErr=%.2f pose=%.2f", fmtT(first), turn, move, after, de, pe);
                    };
                    L.add(r);
                }
                break;
            case "S19":
                // Shooting on the move, each alliance: 4 s standing, then 90 in at 30 in/s (across the
                // front of the opening, straight at it, or across while turning) with half a second
                // to get up to speed and half a second to stop, then standing again.
                for (boolean blue : new boolean[]{false, true}) for (String kind : new String[]{"across", "toward", "turning"}) {
                    Run r = make(base, "S19-" + (blue ? "blue-" : "red-") + kind, e, f, seed);
                    r.blue = blue; r.toldAudience = !blue; r.odomOnly = true; r.lead = true; r.drift = true;
                    r.odoNoise = 0.02; // a standing robot's position still flickers
                    // The real hub: a loop of about 30 ms and a camera that has a new picture for every
                    // one of them (the other runs have a 12 ms loop and a picture every 25 ms).
                    r.loopMs = 30; r.frameMs = 11;
                    Cell c = cell(blue, !blue, true);
                    boolean toward = kind.equals("toward");
                    double[] p = standoff(c.entry, c.out, toward ? 130 : 75, toward ? 15 : -35);
                    double h = p[2] + offsetSign(r) * Math.toRadians(20);
                    // (across = along the tag row; blue's field is red's turned half a turn)
                    double ux = toward ? (c.entry[0] - p[0]) / 130 : blue ? -1 : 1, uy = toward ? (c.entry[1] - p[1]) / 130 : 0;
                    r.motion = t -> {
                        double k = drive(t, 4, 7.5, 0.5);
                        return new double[]{p[0] + 90 * k * ux, p[1] + 90 * k * uy,
                                h + (kind.equals("turning") ? Math.toRadians(120) * k : 0)};
                    };
                    r.dur = 10;
                    r.eval = (rr, s, ok) -> {
                        double still = maxAbs(s, 2, 4, x -> x.miss), move = maxAbs(s, 4.7, 7, x -> x.miss);
                        // speeding up and braking (and the 0.2 s after each): the hard part. Measured 4 to 6.1 in over five seeds; the limit is what still goes in square-on (20 in opening, 2.8 in ball: 8.6 in either side)
                        double change = Math.max(maxAbs(s, 4, 4.7, x -> x.miss), maxAbs(s, 7, 7.7, x -> x.miss));
                        double after = maxAbs(s, 7.5 + SETTLE_S, 10, x -> x.miss);
                        // standing still (before, and from 0.5 s after stopping) the aim must not be led at all
                        double led = Math.max(maxAbs(s, 0, 4, x -> x.lead), maxAbs(s, 8, 10, x -> x.lead));
                        ok[0] = still <= 2 && move <= 4 && change <= 7 && after <= 2 && led == 0;
                        return fmt("miss: still=%.1f steady=%.1f speeding/braking=%.1f after=%.1f in; lead standing=%.2f", still, move, change, after, led);
                    };
                    L.add(r);
                }
                break;
            case "S18":
                // Odometry started in the wrong place (robot set down off its mark, or knocked):
                // aimed by odometry all the same, the camera must bring the pose back once the
                // robot stands still, and leave it alone while the tags are hidden.
                // "-btn": 40 in out, far more than it will correct by itself; the driver's button takes it.
                for (boolean blue : new boolean[]{false, true}) for (String kind : new String[]{"", "-hid", "-btn"}) {
                    boolean hidden = kind.equals("-hid"), button = kind.equals("-btn");
                    Run r = make(base, "S18-" + (blue ? "blue" : "red") + kind, e, f, seed);
                    r.blue = blue; r.toldAudience = !blue; r.odomOnly = true; r.drift = true;
                    r.startErrX = button ? 30 : 6; r.startErrY = button ? -26 : -5;
                    if (hidden) { r.hideFrom = 0; r.hideTo = 1e9; }
                    if (button) { r.hideFrom = 0; r.hideTo = 3; r.buttonAt = 7; } // (tags in view from 3 s; nothing may happen until the button at 7 s)
                    still(r, 80, 25, 20, 24, null);
                    DoubleFunction<double[]> m = r.motion;
                    r.motion = t -> {
                        double[] p = m.apply(t);
                        p[2] += Math.toRadians(90) * ramp(t, 12, 16);
                        p[0] += 30 * ramp(t, 12, 16);
                        return p;
                    };
                    r.eval = (rr, s, ok) -> {
                        double before = maxAbs(s, 9, 12, x -> x.err), after = maxAbs(s, 21, 24, x -> x.err);
                        double pe = maxAbs(s, 21, 24, x -> x.poseErr), start = Math.hypot(rr.startErrX, rr.startErrY);
                        // (the part of the error along the line of sight comes back slowly: half by now is enough)
                        ok[0] = hidden ? Math.abs(pe - start) < 1e-9 : before <= SS_MAX && after <= SS_MAX && pe <= 0.5 * start;
                        if (button) { // untouched until the button, then right at once
                            double untouched = maxAbs(s, 0, 6.9, x -> x.poseErr - start), took = maxAbs(s, 7.5, 12, x -> x.poseErr);
                            ok[0] = untouched < 1e-9 && took <= 3.0 && before <= SS_MAX && after <= SS_MAX;
                            return fmt("pose %.1f in: untouched before the button, %.2f in after; err before move=%.2f after=%.2f", start, took, before, after);
                        }
                        return fmt("err before move=%.2f after=%.2f pose %.1f -> %.2f in", before, after, start, pe);
                    };
                    L.add(r);
                }
                break;
            case "S16":
                // The edge of where the up CELL's tags can be seen (they come and go at the top of
                // the picture), so the aim keeps changing between its own tags and the down CELL's.
                for (int d : new int[]{46, 50, 55}) for (int th : new int[]{0, 25})
                    L.add(still(make(base, "S16-" + d + "-" + th, e, f, seed), d, th, 100, STILL_S, steady(2.0, false)));
                break;
            case "S15": {
                // Drive in close: from 75 in / 30 deg off (both clusters in view) straight to 30 in
                // in front of the opening, where the up CELL's tags are above the picture and
                // only the down CELL's show. The aim must hold on the up CELL's opening.
                Run r = still(make(base, "S15", e, f, seed), 75, 30, 20, 14, (rr, s, ok) -> {
                    double ss = maxAbs(s, 12, 14, x -> x.err), dist = maxAbs(s, 12, 14, x -> x.distErr);
                    double during = maxAbs(s, 5, 9, x -> x.err);
                    ok[0] = ss <= 2.0 && dist <= DIST_MAX && during <= 5.0;
                    return fmt("drive=%.2f close=%.2f dErr=%.2f", during, ss, dist);
                });
                Cell c = cell(r.blue, r.audUp(r.blue, 0), true);
                double[] a = standoff(c.entry, c.out, 75, 30), b = standoff(c.entry, c.out, 30, 0);
                DoubleFunction<double[]> m = r.motion;
                r.motion = t -> {
                    double[] p0 = m.apply(t);
                    double k = ramp(t, 5, 9);
                    return new double[]{a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1]), p0[2]};
                };
                L.add(r); break;
            }
            case "S7": {
                Run r = make(base, "S7", e, f, seed);
                r.redAudUp = false; r.toldAudience = true;
                still(r, 70, 0, 100, STILL_S, (rr, s, ok) -> {
                    double ss = maxAbs(s, STILL_S - 2, STILL_S, x -> x.err), dist = maxAbs(s, STILL_S - 2, STILL_S, x -> x.distErr);
                    double side = settledAfter(s, 0, x -> x.aud == x.audTruth);
                    ok[0] = ss <= SS_MAX && side <= S7_SIDE_MAX_S;
                    return fmt("ss=%.2f t<2=%s dErr=%.1f sideOK@%s", ss, fmtT(firstWithin(s, 2)), dist, fmtT(side));
                });
                L.add(r); break;
            }
            case "S8":
                for (int th : new int[]{0, 30}) {
                    Run r = make(base, "S8-" + th, e, f, seed);
                    r.wallTarget = new double[]{72, 10, 30};
                    double[] nrm = {0, 1, 0};
                    r.wall = new Tag3[4];
                    for (int i = 0; i < 4; i++) r.wall[i] = new Tag3(34 + i, add(r.wallTarget, new double[]{TAG_DX[i], 0, 0}), nrm);
                    double[] p = standoff(r.wallTarget, new double[]{0, 1}, 60, th);
                    double h = p[2] + offsetSign(r) * Math.toRadians(100);
                    r.motion = t -> new double[]{p[0], p[1], h};
                    r.dur = STILL_S;
                    r.eval = (rr, s, ok) -> {
                        double er = maxAbs(s, STILL_S - 2, STILL_S, x -> x.err), sd = std(s, STILL_S - 2, STILL_S, x -> x.rep);
                        ok[0] = er < S8_ERR_MAX && sd < S8_STD_MAX;
                        return fmt("err=%.2f angStd=%.2f", er, sd);
                    };
                    L.add(r);
                }
                break;
            case "S9": {
                Run r = still(make(base, "S9", e, f, seed), 70, 45, 100, STILL_S, steady(SS_MAX, true));
                r.breakaway = STICKY_BREAKAWAY; L.add(r); break;
            }
            case "S10": {
                Run r = make(base, "S10", e, f, seed);
                Cell c = cell(false, true, true);
                double[] p = standoff(c.entry, c.out, 70, 0);
                double h0 = p[2] - e * Math.toRadians(150); // needed reported angle starts at +150
                r.motion = t -> new double[]{p[0], p[1], h0 - e * Math.toRadians(20) * Math.max(0, Math.min(8, t - 4))};
                r.dur = 18;
                r.eval = (rr, s, ok) -> {
                    double rec = settledAfter(s, 12, x -> Math.abs(x.err) < S10_RECOVER_ERR) - 12;
                    ok[0] = rec <= S10_RECOVER_S;
                    return fmt("recover=%ss", fmtT(rec));
                };
                L.add(r); break;
            }
            case "S11": {
                Run r = still(make(base, "S11", e, f, seed), 70, 45, 100, STILL_S, steady(SS_MAX, false));
                r.dropout = 0.7; L.add(r); break;
            }
            case "S12": {
                Run r = still(make(base, "S12", e, f, seed), 110, 30, 100, STILL_S, (rr, s, ok) -> {
                    double ss = maxAbs(s, STILL_S - 2, STILL_S, x -> x.err), sd = std(s, STILL_S - 3, STILL_S, x -> x.distErr), mx = maxAbs(s, STILL_S - 3, STILL_S, x -> x.distErr);
                    ok[0] = ss <= S12_SS_MAX && sd <= S12_DIST_STD_MAX;
                    return fmt("ss=%.2f dStd=%.2f dMax=%.2f", ss, sd, mx);
                });
                r.noiseMul = 2; L.add(r); break;
            }
            case "S13": {
                Run r = still(make(base, "S13", e, f, seed), 70, 0, 20, 15, (rr, s, ok) -> {
                    double during = maxAbs(s, 6, 9, x -> x.err), after = maxAbs(s, 9 + SETTLE_S, 15, x -> x.err);
                    ok[0] = during <= S13_DURING_MAX && after <= S13_AFTER_MAX;
                    return fmt("unplugged=%.2f after=%.2f", during, after);
                });
                DoubleFunction<double[]> m = r.motion;
                r.motion = t -> { double[] p = m.apply(t); p[2] += Math.toRadians(10) * Math.max(0, t - 3); return p; };
                r.unplugFrom = 6; r.unplugTo = 9; r.drift = true;
                L.add(r); break;
            }
            case "S14": {
                Run r = make(base, "S14", e, f, seed);
                r.blue = true; r.toldAudience = false;
                L.add(still(r, 70, 45, 100, STILL_S, steady(SS_MAX, true))); break;
            }
            default: throw new IllegalArgumentException("unknown scenario " + base);
        }
        return L;
    }

    /** S6: locked at 75 in / 20 deg off, HIVE tips at 6 s, robot drives round to the new up CELL (7..13 s). */
    static Run buildS6(Run r) {
        Cell c0 = cell(false, true, true), c1 = cell(false, false, true);
        double[] a = standoff(c0.entry, c0.out, 75, 20), b = standoff(c1.entry, c1.out, 75, 0);
        double px = hiveX(false), py = PIVOT_Y;
        double r0 = Math.hypot(a[0] - px, a[1] - py), r1 = Math.hypot(b[0] - px, b[1] - py);
        double g0 = Math.atan2(a[1] - py, a[0] - px), g1 = Math.atan2(b[1] - py, b[0] - px);
        double sweep = Math.toRadians(wrapDeg(Math.toDegrees(g1 - g0)));
        double h0 = a[2] + offsetSign(r) * Math.toRadians(20);
        r.motion = t -> {
            double k = ramp(t, 7, 13), g = g0 + k * sweep, rad = r0 + k * (r1 - r0);
            return new double[]{px + rad * Math.cos(g), py + rad * Math.sin(g), h0 + k * sweep};
        };
        r.tipAt = 6; r.drift = true; r.dur = 16.5;
        r.eval = (rr, s, ok) -> {
            S tip = null;
            for (S x : s) if (x.t >= 6) { tip = x; break; }
            boolean facing = tip != null && (tip.x - c1.entry[0]) * c1.out[0] + (tip.y - c1.entry[1]) * c1.out[1] > 0;
            double tVis = Double.NaN;
            for (S x : s) if (x.t >= 6 && x.upVis) { tVis = x.t; break; }
            double tSide = settledAfter(s, 6, x -> x.aud == x.audTruth);
            double arrival = maxAbs(s, 16, 16.5, x -> x.err);
            int n = 0, wrong = 0;
            for (S x : s) if (x.t >= 9 && x.upVis) { n++; if (Math.abs(x.errDown) < 5 && Math.abs(x.err) > 5) wrong++; }
            double frac = n == 0 ? 0 : (double) wrong / n;
            double lag = tSide - tVis;
            ok[0] = lag <= S6_SIDE_MAX_S && arrival <= S6_ARRIVAL_MAX && frac <= S6_WRONG_FRAC_MAX;
            return fmt("atTip:tags=%s,opening=%s upSeen@%s sideOK@%s arr=%.2f wrong=%.2f",
                    tip != null && tip.upVis ? "vis" : "no", facing ? "faces" : "away", fmtT(tVis), fmtT(tSide), arrival, frac);
        };
        return r;
    }

    static Eval steady(double ssMax, boolean dist) {
        return (r, s, ok) -> {
            double ss = maxAbs(s, r.dur - 2, r.dur, x -> x.err);
            // a still robot's turret should sit still once aimed, not twitch
            double jit = std(s, r.dur - 2, r.dur, x -> x.rep);
            ok[0] = ss <= ssMax && jit <= JITTER_MAX;
            String m = fmt("ss=%.2f jit=%.2f t<2=%s", ss, jit, fmtT(firstWithin(s, 2)));
            if (dist) {
                double de = maxAbs(s, r.dur - 2, r.dur, x -> x.distErr);
                ok[0] &= de <= DIST_MAX;
                m += fmt(" dErr=%.2f", de);
            }
            return m;
        };
    }

    static String evalS3(Run r, List<S> s, boolean[] ok) {
        double lastBand = -1e9, spin = 0, raw = 0;
        for (S x : s) {
            if (Math.abs(x.needRep) >= LIMIT_DEG - 20) lastBand = x.t; // both +-360 branches reachable: flip zone
            if (x.t < 5.5 || x.t > 16) continue;
            raw = Math.max(raw, Math.abs(x.err));
            if (x.t - lastBand > FLIP_GRACE_S) spin = Math.max(spin, Math.abs(x.err));
        }
        double after = maxAbs(s, 16 + SETTLE_S, 18 + SETTLE_S, x -> x.err);
        ok[0] = spin <= S3_SPIN_MAX && after <= S3_AFTER_MAX;
        return fmt("spin=%.2f(raw %.1f) after=%.2f", spin, raw, after);
    }

    // ======================= metrics =======================
    static double maxAbs(List<S> s, double t0, double t1, ToDoubleFunction<S> f) {
        double m = 0;
        for (S x : s) if (x.t >= t0 && x.t <= t1) {
            double v = f.applyAsDouble(x);
            if (Double.isNaN(v)) return Double.NaN;
            m = Math.max(m, Math.abs(v));
        }
        return m;
    }

    static double std(List<S> s, double t0, double t1, ToDoubleFunction<S> f) {
        double sum = 0, sq = 0; int n = 0;
        for (S x : s) if (x.t >= t0 && x.t <= t1) { double v = f.applyAsDouble(x); sum += v; sq += v * v; n++; }
        return n == 0 ? Double.NaN : Math.sqrt(Math.max(0, sq / n - (sum / n) * (sum / n)));
    }

    static double firstWithin(List<S> s, double thr) {
        for (S x : s) if (Math.abs(x.err) < thr) return x.t;
        return Double.NaN;
    }

    /** Earliest time >= t0 from which p holds to the end of the run; NaN if it fails on the last sample. */
    static double settledAfter(List<S> s, double t0, Predicate<S> p) {
        double since = t0;
        for (int i = s.size() - 1; i >= 0; i--) {
            S x = s.get(i);
            if (x.t < t0) break;
            if (!p.test(x)) return i == s.size() - 1 ? Double.NaN : s.get(i + 1).t;
        }
        return since;
    }

    // ======================= main =======================
    public static void main(String[] args) {
        long seed = 1;
        List<String> bases = new ArrayList<>();
        int[][] combos = {{1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
        String trace = null;
        boolean geom = false;
        for (String a : args) {
            if (a.startsWith("--seed=")) seed = Long.parseLong(a.substring(7));
            else if (a.startsWith("--lash=")) LASH_DEG = Double.parseDouble(a.substring(7));
            else if (a.startsWith("--lead=")) LEAD = Double.parseDouble(a.substring(7));
            else if (a.startsWith("--deeper=")) TurretTracker.AIM_DEEPER_IN = Double.parseDouble(a.substring(9)); // aims off the opening on purpose
            else if (a.startsWith("--offset=")) TurretTracker.ENTRY_OFFSET_IN = Double.parseDouble(a.substring(9));
            else if (a.startsWith("--odomsign=")) TurretTracker.ODOM_SIGN = Integer.parseInt(a.substring(11)); // the team set it
            else if (a.startsWith("--llscale=")) LL_SCALE = Double.parseDouble(a.substring(10));
            else if (a.startsWith("--fix=")) { // start the tracker already knowing the odometry correction
                String[] q = a.substring(6).split(",");
                FIX_FWD = Double.parseDouble(q[0]);
                FIX_SIDE = Double.parseDouble(q[1]);
            } else if (a.startsWith("--odo=")) {
                String[] q = a.substring(6).split(",");
                ODO_FWD = Double.parseDouble(q[0]);
                ODO_SIDE = Double.parseDouble(q[1]);
            } else if (a.startsWith("--pod=")) {
                String[] q = a.substring(6).split(",");
                POD_FWD = Double.parseDouble(q[0]);
                POD_LEFT = Double.parseDouble(q[1]);
            }
            else if (a.startsWith("--axis=")) {
                String[] q = a.substring(7).split(",");
                AXIS_FWD = Double.parseDouble(q[0]);
                AXIS_LEFT = Double.parseDouble(q[1]);
            }
            else if (a.startsWith("--combo=")) combos = new int[][]{parseCombo(a.substring(8))};
            else if (a.startsWith("--trace=")) trace = a.substring(8);
            else if (a.equals("--geom")) geom = true;
            else bases.add(a.toUpperCase(Locale.US));
        }
        if (geom) { printGeometry(); return; }
        if (trace != null) {
            String[] p = trace.split(",", 2);
            int[] c = p.length > 1 ? parseCombo(p[1]) : new int[]{1, 1};
            String base = p[0].toUpperCase(Locale.US).split("-")[0];
            for (Run r : build(base, c[0], c[1], seed))
                if (r.label.equalsIgnoreCase(p[0]) || p[0].equalsIgnoreCase(base)) {
                    System.out.println("TRACE " + r.label + " enc=" + c[0] + " cam=" + c[1] + " seed=" + seed);
                    boolean ok = report(r, simulate(r, true));
                    System.exit(ok ? 0 : 1);
                }
            System.err.println("no run matches " + trace);
            System.exit(2);
        }
        if (bases.isEmpty()) bases.addAll(Arrays.asList(ALL));
        long t0 = System.nanoTime();
        int pass = 0, fail = 0;
        System.out.printf("%-10s %-6s %-70s %s%n", "run", "enc,cam", "metrics", "result");
        for (String b : bases)
            for (int[] c : combos)
                for (Run r : build(b, c[0], c[1], seed)) { if (report(r, simulate(r, false))) pass++; else fail++; }
        System.out.printf("%n%d PASS, %d FAIL (seed %d, %.1f s)%n", pass, fail, seed, (System.nanoTime() - t0) / 1e9);
        System.exit(fail == 0 ? 0 : 1);
    }

    static boolean report(Run r, Result res) {
        boolean[] ok = {true};
        String m = res.fault != null ? res.fault : r.eval.apply(r, res.s, ok);
        if (res.fault != null) ok[0] = false;
        boolean inLimits = Math.max(-res.minRep, res.maxRep) <= LIMIT_DEG;
        m += fmt(" ang[%.0f,%.0f]", res.minRep, res.maxRep) + (inLimits ? "" : " LIMIT!");
        ok[0] &= inLimits;
        System.out.printf("%-10s %+d,%+d  %-70s %s%n", r.label, r.enc, r.flip, m, ok[0] ? "PASS" : "FAIL");
        return ok[0];
    }

    static int[] parseCombo(String s) {
        String[] p = s.split(",");
        return new int[]{Integer.parseInt(p[0].trim()), Integer.parseInt(p[1].trim())};
    }

    /** --geom: derived coordinates plus a map of where each red cluster is detectable (start state). */
    static void printGeometry() {
        System.out.printf("bottom face offset from pivot axis along rocker normal: %.3f in%n", BOTTOM_OFF);
        for (boolean blue : new boolean[]{false, true}) {
            boolean audUp = !blue;
            Cell up = cell(blue, audUp, true), dn = cell(blue, !audUp, false);
            String h = blue ? "BLUE" : "RED";
            System.out.printf("%s up CELL (%s): lip %s entry %s cluster %s normal %s out %s%n", h, audUp ? "audience" : "far",
                    v3(up.lip), v3(up.entry), v3(up.cluster), v3(up.normal), v3(up.out));
            System.out.printf("%s down CELL (%s): cluster %s normal %s lip %s entry %s%n", h, audUp ? "far" : "audience",
                    v3(dn.cluster), v3(dn.normal), v3(dn.lip), v3(dn.entry));
            Cell dl = cell(blue, audUp, false);
            System.out.printf("%s lowest point of a down CELL (outer bottom corner): z=%.2f%n", h, dl.lip[2]);
        }
        Cell up = cell(false, true, true), dn = cell(false, false, false);
        System.out.println("\nRED HIVE, audience CELL up. Robot (turret axis) position grid, turret aimed at each cluster:");
        System.out.println("U = only up cluster detectable, D = only down, b = each when aimed at it, B = both in one frame, . = none, H = pivot");
        for (int y = 200; y >= -64; y -= 8) {
            StringBuilder sb = new StringBuilder(String.format("y=%4d ", y));
            for (int x = 0; x <= 144; x += 6) {
                if (Math.abs(x - hiveX(false)) < 3 && Math.abs(y - PIVOT_Y) < 4) { sb.append('H'); continue; }
                double bu = Math.atan2(up.cluster[1] - y, up.cluster[0] - x), bd = Math.atan2(dn.cluster[1] - y, dn.cluster[0] - x);
                boolean u = anyDetectable(x, y, bu, up.tags), d = anyDetectable(x, y, bd, dn.tags);
                boolean both = (u && anyDetectable(x, y, bu, dn.tags)) || (d && anyDetectable(x, y, bd, up.tags));
                sb.append(both ? 'B' : u && d ? 'b' : u ? 'U' : d ? 'D' : '.');
            }
            System.out.println(sb);
        }
        System.out.println("       x = 0 .. 144 step 6; field is y 0..144");
    }

    // ======================= small helpers =======================
    static double[] add(double[] a, double[] b) { double[] c = new double[a.length]; for (int i = 0; i < a.length; i++) c[i] = a[i] + b[i]; return c; }
    static double[] sub(double[] a, double[] b) { double[] c = new double[a.length]; for (int i = 0; i < a.length; i++) c[i] = a[i] - b[i]; return c; }
    static double[] scale(double[] a, double k) { double[] c = new double[a.length]; for (int i = 0; i < a.length; i++) c[i] = a[i] * k; return c; }
    static double dot(double[] a, double[] b) { double s = 0; for (int i = 0; i < a.length; i++) s += a[i] * b[i]; return s; }
    static double norm(double[] a) { return Math.sqrt(dot(a, a)); }
    static double wrapDeg(double a) { a = (a + 180) % 360; if (a < 0) a += 360; return a - 180; }
    static String fmt(String f, Object... a) { return String.format(Locale.US, f, a); }
    static String fmtT(double t) { return Double.isNaN(t) ? "never" : fmt("%.2f", t); }
    static String v3(double[] v) {
        return v.length == 2 ? fmt("(%.2f, %.2f)", v[0], v[1]) : fmt("(%.2f, %.2f, %.2f)", v[0], v[1], v[2]);
    }
}
