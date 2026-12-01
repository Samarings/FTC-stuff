package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.biobuzz.auto.YessingAuto;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayList;
import java.util.List;

/**
 * Drive the robot to a spot and read its pose off the driver screen, for filling in AUTO poses.
 * Put the robot on the AUTO's start spot before INIT (red: back on the audience wall, as for
 * "Yessing auto"): that spot is taken to be YessingAuto's START_X, START_Y, START_HEADING_DEG,
 * so the poses read here are the ones that AUTO drives to. Left stick drives, right stick
 * turns (slow, robot-centric). Gamepad 1 A saves the current pose in a list on the screen.
 * (Brought back 2026-11-30. It had its own start pose, (31.5, 8): now always the AUTO's.)
 */
@Configurable
@TeleOp(name = "Yessing pose finder", group = "BIOBUZZ")
public class PoseFinder extends OpMode {
    public static double DRIVE_SCALE = 0.4;

    private Follower follower;
    private final List<String> saved = new ArrayList<>();
    private boolean prevA = false;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(YessingAuto.START_X, YessingAuto.START_Y, Math.toRadians(YessingAuto.START_HEADING_DEG)));
        telemetry.addData("Start pose (the AUTO's, red)", "x %.1f  y %.1f  heading %.0f",
                YessingAuto.START_X, YessingAuto.START_Y, YessingAuto.START_HEADING_DEG);
        telemetry.update();
    }

    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    @Override
    public void loop() {
        follower.setTeleOpDrive(-gamepad1.left_stick_y * DRIVE_SCALE, -gamepad1.left_stick_x * DRIVE_SCALE,
                -gamepad1.right_stick_x * DRIVE_SCALE, true);
        follower.update();
        Pose pose = follower.getPose();
        String now = String.format("x %.1f   y %.1f   heading %.0f", pose.getX(), pose.getY(),
                Math.toDegrees(pose.getHeading()));
        if (gamepad1.a && !prevA) saved.add(now);
        prevA = gamepad1.a;

        telemetry.addData("POSE", now);
        telemetry.addLine("G1 A = save this pose");
        for (int i = 0; i < saved.size(); i++) telemetry.addData("saved " + (i + 1), saved.get(i));
        telemetry.update();
    }
}
