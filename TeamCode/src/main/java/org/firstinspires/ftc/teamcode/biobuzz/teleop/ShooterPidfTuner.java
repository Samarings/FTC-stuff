package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import java.util.List;

/**
 * BIOBUZZ isolated shooter PIDF tuner, with feeder, intake and Limelight-only auto RPM.
 * All controls are on Gamepad 1. Does not initialize turret or Pedro drivetrain.
 *
 * A: shooter on/off; B: toggle MANUAL/AUTO RPM (starts MANUAL)
 * D-pad up/down: manual RPM +/- 25; LB/RB: choose P/I/D/F
 * X/Y: decrease/increase selected gain; D-pad left/right: change gain step.
 * Left stick up/down (one step per deflection): reference RPM +/- 25
 * Right stick up/down (one step per deflection): reference distance +/- 1 inch
 * LT: intake; RT: feeder; right-stick click (hold): reverse both
 * BACK: emergency stop; START: clear after releasing triggers/stick click
 *
 * AUTO mode requires a fresh selected CELL AprilTag from the Limelight.
 * If no valid distance exists, shooter is commanded OFF (no invented fallback).
 * Reference calibration and gains are @Configurable and not saved automatically.
 */
@Configurable
@TeleOp(name = "BIOBUZZ Shooter PIDF Tuner", group = "BIOBUZZ Calibration")
public class ShooterPidfTuner extends OpMode {
    public static String SHOOTER_NAME = "shooter";
    public static String FEEDER_NAME = "feeder";
    public static String INTAKE_NAME = "intake";
    // Same directions as the current simplified MainTeleOp.
    public static boolean FEEDER_REVERSED = false; // flipped 2026-11-28, as in MainTeleOp
    public static boolean INTAKE_REVERSED = true;
    public static double FEEDER_MAX_POWER = 1.0;
    public static double INTAKE_MAX_POWER = 1.0;
    public static double EJECT_POWER = 0.5;
    // Match your MainTeleOp exactly. This is motor encoder ticks/revolution,
    // NOT turret encoder ticks/revolution.
    public static double TICKS_PER_REV = 28.0;
    public static boolean SHOOTER_REVERSED = false;
    public static double MAX_RPM = 3500.0;
    public static double TARGET_RPM = 2300.0;
    public static double RPM_INCREMENT = 25.0;

    // Limelight-only AUTO RPM, same square-root model as MainTeleOp.
    public static String LIMELIGHT_NAME = "limelight";
    public static int LIMELIGHT_PIPELINE = 0;
    // Default RED audience CELL tags 34-37. RED opposite=30, BLUE audience=38, BLUE opposite=42.
    public static int FIRST_TAG_ID = 34;
    public static double TAG_ORDER_SIGN = 1.0;
    public static double CAMERA_FWD_IN = 0.094 * 39.3700787;
    public static double MAX_FRAME_AGE_MS = 350.0;
    public static double MIN_TAG_DISTANCE_IN = 10.0;
    public static double MAX_TAG_DISTANCE_IN = 350.0;
    public static double RPM_REFERENCE = 2300.0;
    public static double DISTANCE_REFERENCE_IN = 72.0;
    public static double RPM_REF_STEP = 25.0;
    public static double DIST_REF_STEP_IN = 1.0;
    public static double STICK_DEADBAND = 0.65;
    private static final double[] MEMBER_X_IN = {-6.5, -2.75, 2.75, 6.5};

    // Same units as MainTeleOp: errors are in ENCODER TICKS/SECOND.
    // Copy your successful tuned values back into MainTeleOp.SHOOTER_P/I/D/F.
    public static double KP = 0.02;
    public static double KI = 0.0;
    public static double KD = 0.0001;
    public static double KF = 0.00042214;

    // Keep these aligned with MainTeleOp while comparing behavior.
    public static double KICK_SEC = 0.15;
    public static double OUTPUT_RAMP_PER_SEC = 3.0;
    public static double INTEGRAL_LIMIT = 5000.0;
    public static double MIN_RPM_ENCODER_CHECK = 150.0;

    private static final String[] NAMES = {"P", "I", "D", "F"};
    private static final double[] BASE_STEPS = {0.0001, 0.00001, 0.00001, 0.00001};
    private DcMotorEx motor;
    private Limelight3A limelight;
    private boolean autoRpm = false;
    private double measuredDistanceIn = Double.NaN;
    private double autoTargetRpm = Double.NaN;
    private double appliedTargetRpm = 0.0;
    private int seenTagCount = 0;
    private int rawTagCount = 0;
    private int representativeTagId = -1;
    private String rangeStatus = "NO FRAME";
    private boolean leftStickLatched = false, rightStickLatched = false;
    private DcMotor feeder, intake;
    private boolean emergencyStopped = false;
    private boolean lastBack = false, lastStart = false;
    private double feederPower = 0.0, intakePower = 0.0;
    private boolean enabled = false;
    private boolean pa, pb, px, py, plb, prb, pup, pdown, pleft, pright;
    private int selected = 0;
    private double stepScale = 1.0;
    private double lastTime, startedAt = -1.0, integral = 0.0, lastError = 0.0;
    private double output = 0.0, measuredRpm = 0.0, errorRpm = 0.0;
    private String status = "OFF";

    @Override public void init() {
        motor = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        motor.setDirection(SHOOTER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0.0);
        feeder = hardwareMap.get(DcMotor.class, FEEDER_NAME);
        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        feeder.setDirection(FEEDER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intake.setDirection(INTAKE_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        feeder.setPower(0.0);
        intake.setPower(0.0);
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start();
        autoRpm = false;
        telemetry.addLine("Only shooter, feeder and intake are controlled.");
        telemetry.addLine("Verify TICKS_PER_REV and motor direction BEFORE enabling.");
        telemetry.addLine("MANUAL RPM at startup. G1 B toggles AUTO/MANUAL.");
        telemetry.addLine("AUTO needs Limelight pipeline 0 and valid selected CELL tags.");
        telemetry.addLine("Press START, then G1 A to spin. Keep balls removed.");
        telemetry.update();
    }

    @Override public void start() { lastTime = getRuntime(); }

    private static boolean edge(boolean now, boolean before) { return now && !before; }

    @Override public void loop() {
        double now = getRuntime();
        double dt = Range.clip(now - lastTime, 0.005, 0.1);
        lastTime = now;

        // G1 BACK latches an emergency stop; no motor auto-restarts after reset.
        if (edge(gamepad1.back, lastBack)) {
            emergencyStopped = true;
            enabled = false;
            resetPid();
            motor.setPower(0.0);
        }
        if (edge(gamepad1.start, lastStart)
                && gamepad1.right_trigger < 0.05
                && gamepad1.left_trigger < 0.05
                && !gamepad1.right_stick_button) {
            emergencyStopped = false;
        }
        lastBack = gamepad1.back;
        lastStart = gamepad1.start;

        if (!emergencyStopped && edge(gamepad1.a, pa)) {
            enabled = !enabled;
            resetPid();
            if (!enabled) { output = 0.0; motor.setPower(0.0); }
        }
        if (edge(gamepad1.b, pb)) {
            autoRpm = !autoRpm;
            resetPid();
            output = 0.0;
            motor.setPower(0.0);
        }
        if (edge(gamepad1.dpad_up, pup)) TARGET_RPM = Range.clip(TARGET_RPM + RPM_INCREMENT, 0, MAX_RPM);
        if (edge(gamepad1.dpad_down, pdown)) TARGET_RPM = Range.clip(TARGET_RPM - RPM_INCREMENT, 0, MAX_RPM);
        if (edge(gamepad1.left_bumper, plb)) selected = (selected + 3) % 4;
        if (edge(gamepad1.right_bumper, prb)) selected = (selected + 1) % 4;
        if (edge(gamepad1.dpad_left, pleft)) stepScale = Math.max(0.01, stepScale / 10.0);
        if (edge(gamepad1.dpad_right, pright)) stepScale = Math.min(100.0, stepScale * 10.0);
        double change = (edge(gamepad1.y, py) ? 1.0 : 0.0) - (edge(gamepad1.x, px) ? 1.0 : 0.0);
        if (change != 0.0) {
            double next = Math.max(0.0, getGain(selected) + change * BASE_STEPS[selected] * stepScale);
            setGain(selected, next);
            resetPid();
        }
        // One increment per full stick deflection, not every control loop.
        double ls = -gamepad1.left_stick_y;
        if (Math.abs(ls) < 0.3) leftStickLatched = false;
        else if (!leftStickLatched && Math.abs(ls) >= STICK_DEADBAND) {
            RPM_REFERENCE = Range.clip(RPM_REFERENCE + Math.signum(ls) * RPM_REF_STEP, 0.0, MAX_RPM);
            leftStickLatched = true;
        }
        double rs = -gamepad1.right_stick_y;
        if (Math.abs(rs) < 0.3) rightStickLatched = false;
        else if (!rightStickLatched && Math.abs(rs) >= STICK_DEADBAND) {
            DISTANCE_REFERENCE_IN = Math.max(1.0,
                    DISTANCE_REFERENCE_IN + Math.signum(rs) * DIST_REF_STEP_IN);
            rightStickLatched = true;
        }

        pa=gamepad1.a; pb=gamepad1.b; px=gamepad1.x; py=gamepad1.y;
        plb=gamepad1.left_bumper; prb=gamepad1.right_bumper;
        pup=gamepad1.dpad_up; pdown=gamepad1.dpad_down;
        pleft=gamepad1.dpad_left; pright=gamepad1.dpad_right;

        double velocityTicksS = motor.getVelocity();
        measuredRpm = TICKS_PER_REV > 0.0 ? velocityTicksS * 60.0 / TICKS_PER_REV : Double.NaN;
        updateLimelightDistance();
        autoTargetRpm = calculateAutoRpm(measuredDistanceIn);
        appliedTargetRpm = autoRpm ? autoTargetRpm : TARGET_RPM;
        boolean validTarget = Double.isFinite(appliedTargetRpm) && appliedTargetRpm > 0.0;
        errorRpm = validTarget ? appliedTargetRpm - measuredRpm : Double.NaN;

        if (emergencyStopped || !enabled || !validTarget || !Double.isFinite(measuredRpm) || TICKS_PER_REV <= 0.0) {
            output = 0.0;
            motor.setPower(0.0);
            startedAt = -1.0;
            integral = 0.0;
            lastError = 0.0;
            status = emergencyStopped ? "EMERGENCY STOP"
                    : !enabled ? "OFF"
                    : autoRpm && !validTarget ? "AUTO: NO VALID LIMELIGHT RANGE"
                    : "INVALID INPUT / ZERO TARGET";
        } else {
            if (startedAt < 0.0) {
                startedAt = now;
                integral = 0.0;
                lastError = 0.0;
            }
            double targetTicksS = appliedTargetRpm * TICKS_PER_REV / 60.0;
            double errorTicksS = targetTicksS - velocityTicksS;
            if (now - startedAt < KICK_SEC) {
                output = 1.0;
                status = "STARTUP KICK";
            } else {
                // Mirrors MainTeleOp: custom tick/s PIDF, NOT REV's built-in PIDF.
                integral = Range.clip(integral + errorTicksS * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
                double p = KF * targetTicksS + KP * errorTicksS
                        + KD * (errorTicksS - lastError) / dt + KI * integral;
                double desiredPower = Range.clip(p, 0.0, 1.0);
                // Original MainTeleOp does not ramp while enabled, so preserve behavior.
                output = desiredPower;
                status = "PIDF";
                if (output > 0.6 && measuredRpm < MIN_RPM_ENCODER_CHECK) {
                    output = 0.0;
                    status = "ENCODER / STALL CHECK";
                }
            }
            lastError = errorTicksS;
            motor.setPower(output);
        }

        if (emergencyStopped) {
            feederPower = 0.0;
            intakePower = 0.0;
            motor.setPower(0.0);
            output = 0.0;
        } else if (gamepad1.right_stick_button) {
            feederPower = -Math.abs(Range.clip(EJECT_POWER, 0.0, 1.0));
            intakePower = feederPower;
        } else {
            feederPower = gamepad1.right_trigger > 0.05
                    ? Range.clip(gamepad1.right_trigger * FEEDER_MAX_POWER, 0.0, 1.0) : 0.0;
            intakePower = gamepad1.left_trigger > 0.05
                    ? Range.clip(INTAKE_MAX_POWER, 0.0, 1.0) : 0.0;
        }
        feeder.setPower(feederPower);
        intake.setPower(intakePower);

        telemetry.addData("E-STOP", emergencyStopped ? "LATCHED - G1 START to clear" : "clear");
        telemetry.addData("Feeder / Intake", "%.2f / %.2f", feederPower, intakePower);
        telemetry.addData("Shooter", "%s (%s)", enabled ? "ON" : "OFF", status);
        telemetry.addData("RPM mode", autoRpm ? "AUTO (Limelight only)" : "MANUAL");
        telemetry.addData("Manual target", "%.0f RPM (D-pad +/-25)", TARGET_RPM);
        telemetry.addData("Auto model", "%.0f * sqrt(distance / %.1f)", RPM_REFERENCE, DISTANCE_REFERENCE_IN);
        telemetry.addData("Limelight", "%s | tags %d/%d | ID %d", rangeStatus,
                seenTagCount, rawTagCount, representativeTagId);
        telemetry.addData("Distance", Double.isFinite(measuredDistanceIn)
                ? String.format("%.1f in", measuredDistanceIn) : "INVALID");
        telemetry.addData("AUTO RPM", Double.isFinite(autoTargetRpm)
                ? String.format("%.0f", autoTargetRpm) : "INVALID");
        telemetry.addData("Target / Actual", "%.0f / %.0f RPM",
                validTarget ? appliedTargetRpm : 0.0, measuredRpm);
        telemetry.addData("RPM Error", "%+.1f", errorRpm);
        telemetry.addData("Motor power", "%.3f", output);
        telemetry.addData("Velocity", "%.1f ticks/s", velocityTicksS);
        telemetry.addData("PIDF", "P=%.8f I=%.8f D=%.8f F=%.8f", KP, KI, KD, KF);
        telemetry.addData("Selected", "%s: step %.8f", NAMES[selected], BASE_STEPS[selected]*stepScale);
        telemetry.addLine("A shooter | B MANUAL/AUTO | Dpad U/D manual +/-25");
        telemetry.addLine("LB/RB gain select | X/Y -/+ gain | Dpad L/R gain step");
        telemetry.addLine("Left stick U/D reference RPM +/-25; right stick U/D reference distance +/-1in");
        telemetry.addLine("G1 RT feed | LT intake | RS click eject | BACK E-STOP | START reset");
        telemetry.addLine("AUTO without a fresh selected CELL tag: shooter OFF. No fallback.");
        telemetry.addLine("Copy gains + RPM reference values to MainTeleOp manually.");
        telemetry.update();
    }

    public static double calculateAutoRpm(double distanceIn) {
        if (!Double.isFinite(distanceIn) || distanceIn <= 0.0
                || !Double.isFinite(DISTANCE_REFERENCE_IN) || DISTANCE_REFERENCE_IN <= 0.0
                || !Double.isFinite(RPM_REFERENCE) || RPM_REFERENCE < 0.0) {
            return Double.NaN;
        }
        return Range.clip(RPM_REFERENCE * Math.sqrt(distanceIn / DISTANCE_REFERENCE_IN),
                0.0, MAX_RPM);
    }

    /**
     * Estimate selected 4-tag CELL center, using MainTeleOp's camera-based geometry.
     * This is an approximate CAMERA-to-CELL horizontal distance, not a calibrated
     * shooter muzzle distance. Only live Limelight data is accepted.
     */
    private void updateLimelightDistance() {
        measuredDistanceIn = Double.NaN;
        seenTagCount = 0;
        rawTagCount = 0;
        representativeTagId = -1;
        rangeStatus = "NO FRAME";
        LLResult result = limelight.getLatestResult();
        if (result == null) return;
        double age = result.getStaleness();
        if (!Double.isFinite(age) || age < 0.0 || age > MAX_FRAME_AGE_MS) {
            rangeStatus = "STALE";
            return;
        }
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) {
            rangeStatus = "NO TAGS";
            return;
        }
        rawTagCount = tags.size();
        double weightedX = 0.0, weightedZ = 0.0, weightTotal = 0.0;
        for (LLResultTypes.FiducialResult tag : tags) {
            int slot = tag.getFiducialId() - FIRST_TAG_ID;
            if (slot < 0 || slot >= MEMBER_X_IN.length) continue;
            try {
                Position pos = tag.getTargetPoseCameraSpace().getPosition()
                        .toUnit(DistanceUnit.INCH);
                double z = Math.abs(pos.z);
                double tx = tag.getTargetXDegrees();
                if (!Double.isFinite(z) || z < MIN_TAG_DISTANCE_IN
                        || z > MAX_TAG_DISTANCE_IN || !Double.isFinite(tx)) continue;
                double x = z * Math.tan(Math.toRadians(tx));
                double centerX = x - TAG_ORDER_SIGN * MEMBER_X_IN[slot];
                double w = Math.max(0.05, tag.getTargetArea());
                if (!Double.isFinite(centerX) || !Double.isFinite(w)) continue;
                weightedX += centerX * w;
                weightedZ += z * w;
                weightTotal += w;
                seenTagCount++;
                representativeTagId = tag.getFiducialId();
            } catch (RuntimeException ignored) {
                // Skip invalid camera pose.
            }
        }
        if (weightTotal <= 0.0) {
            rangeStatus = "NO SELECTED CELL TAG";
            return;
        }
        double centerX = weightedX / weightTotal;
        double centerZ = weightedZ / weightTotal;
        double range = Math.hypot(centerX, centerZ + CAMERA_FWD_IN);
        if (Double.isFinite(range) && range > 0.0) {
            measuredDistanceIn = range;
            rangeStatus = "VALID";
        } else {
            rangeStatus = "INVALID GEOMETRY";
        }
    }

    private void resetPid() { integral = 0.0; lastError = 0.0; startedAt = -1.0; }
    private static double getGain(int which) {
        switch(which) { case 0: return KP; case 1: return KI; case 2: return KD; default: return KF; }
    }
    private static void setGain(int which, double value) {
        switch(which) { case 0: KP=value; break; case 1: KI=value; break; case 2: KD=value; break; default: KF=value; }
    }
    @Override public void stop() {
        if (motor != null) motor.setPower(0.0);
        if (feeder != null) feeder.setPower(0.0);
        if (intake != null) intake.setPower(0.0);
        if (limelight != null) limelight.stop();
    }
}
