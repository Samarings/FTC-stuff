package org.firstinspires.ftc.teamcode.biobuzz.teleop;

/**
 * Off-robot contract tests against the production tracker, not a simulated replacement.
 * From a teammate's review pack (Cheetahs FTC verification V2.0, 2026-11-29): NaN / infinite
 * encoder, a stuck encoder, manual mode and the travel limits. It found isAimed() saying
 * "aimed" on a NaN angle and on a faulted turret; fixed the same day.
 * Plus what the tracker gives YessingAuto at its shooting poses.
 * Run with the simulator: bash TeamCode/src/test/run-tracker-sim.sh
 */
public final class TrackerFaultProbe {
    private static int pass, fail;
    private static void check(String id, boolean ok) {
        System.out.println((ok ? "PASS " : "FAIL ") + id);
        if (ok) pass++; else fail++;
    }
    private static TurretTracker tracker() {
        TurretTracker.ODOMETRY_ONLY = true;
        TurretTracker.CAMERA_AIM = false;
        TurretTracker.ODOM_SIGN = 1;
        TurretTracker tr = new TurretTracker();
        tr.selectCluster(false, true);
        tr.setAuto(true);
        tr.update(0.02, 0, 20, 20, 0, 0, null);
        return tr;
    }
    /** The tracker as YessingAuto sets it (2026-11-30): {turret target deg, distance in} standing at a pose. */
    private static double[] autoAim(boolean blue, boolean audience, double x, double y, double headingDeg) {
        TurretTracker.ODOMETRY_ONLY = true;
        TurretTracker.CAMERA_AIM = false;
        TurretTracker.ODOM_SIGN = 1;
        TurretTracker.FIELD_SIZE_IN = 141.5;
        TurretTracker.AXIS_FWD_IN = -1.75;
        TurretTracker tr = new TurretTracker();
        tr.selectCluster(blue, audience);
        tr.setAuto(true);
        tr.holdAngle(-150); // as after the look at the HIVE: following must pick the nearest equivalent angle
        tr.update(0.02, 0, x, y, Math.toRadians(headingDeg), 0, null);
        tr.holdAngle(Double.NaN);
        tr.update(0.04, 0, x, y, Math.toRadians(headingDeg), 0, null);
        double[] out = {tr.getTargetDeg(), tr.getDistanceIn()};
        TurretTracker.FIELD_SIZE_IN = 144.0;
        TurretTracker.AXIS_FWD_IN = 0.0;
        return out;
    }
    private static boolean near(double[] got, double deg, double in) { return Math.abs(got[0] - deg) < 0.3 && Math.abs(got[1] - in) < 0.3; }
    private static void autoAimChecks() {
        check("AUTO red start (31.3, 6.75, 90): 28.9 deg right, 55.3 in", near(autoAim(false, true, 31.3, 6.75, 90), -28.9, 55.3));
        check("AUTO red far pose (32.3, 130.8, -90): 30.0 deg left, 51.3 in", near(autoAim(false, false, 32.3, 130.8, -90), 30.0, 51.3));
        check("AUTO blue start is the same shot turned round", near(autoAim(true, false, 141.5 - 31.3, 141.5 - 6.75, 270), -28.9, 55.3));
    }
    public static void main(String[] args) {
        autoAimChecks();
        TurretTracker tr = tracker();
        double target = tr.getTargetDeg();
        check("FTC-003 aligned finite baseline", Double.isFinite(target) && tr.isAimed(0.02, target));
        check("FTC-003 rejects NaN encoder in readiness", !tr.isAimed(0.02, Double.NaN));
        check("FTC-003 rejects infinite encoder in readiness", !tr.isAimed(0.02, Double.POSITIVE_INFINITY));
        check("FTC-003 rejects excessive aim error", !tr.isAimed(0.02, target + 10));
        check("FTC-015 NaN encoder motor output zero", tr.update(0.04, Double.NaN, 20, 20, 0, 0, null) == 0.0);
        check("FTC-015 infinite encoder motor output zero", tr.update(0.06, Double.POSITIVE_INFINITY, 20, 20, 0, 0, null) == 0.0);
        tr = tracker();
        double power = 0;
        for (int i=2; i<=125; i++) power = tr.update(i*0.02, 0, 20, 20, 0, 0, null);
        boolean fault = tr.isFaulted();
        check("FTC-015 stuck encoder triggers fault and zero output", fault && power == 0.0);
        check("FTC-003 faulted tracker cannot report ready at target", fault && !tr.isAimed(2.5, tr.getTargetDeg()));
        tr = tracker(); tr.setAuto(false);
        check("FTC-003 manual mode not auto-ready", !tr.isAimed(0.02, target));
        check("FTC-015 manual zero stick yields zero output", tr.update(0.04, 0, 20, 20, 0, 0, null) == 0.0);
        double pos = TurretTracker.LIMIT_DEG;
        check("FTC-015 positive limit blocks outward power", tr.update(0.06, pos, 20, 20, 0, -1, null) <= 0.0);
        tr = tracker(); tr.setAuto(false);
        check("FTC-015 negative limit blocks outward power", tr.update(0.04, -pos, 20, 20, 0, 1, null) >= 0.0);
        System.out.printf("PROBE SUMMARY: %d PASS, %d FAIL%n", pass, fail);
        System.exit(fail == 0 ? 0 : 1);
    }
}
