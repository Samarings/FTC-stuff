package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(10.3)
            .forwardZeroPowerAcceleration(-31.80711353333309)
            .lateralZeroPowerAcceleration(-49.44524383534722)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.22,0,0.03,0.015))
            .headingPIDFCoefficients(new PIDFCoefficients(1,0,0.0007,0.025));

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("frontRight")
            .rightRearMotorName("backRight")
            .leftRearMotorName("backLeft")
            .leftFrontMotorName("frontLeft")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .xVelocity(67.57040237066315)
            .yVelocity(57.18275463674951);
    public static PinpointConstants localizerConstants = new PinpointConstants()
            // MEASURED by the team with a ruler, 2026-11-29, from the centre of rotation (where
            // the diagonals between the four wheels cross) to the middle of each pod's wheel:
            //   forward/back pod: 4 3/4 in to the RIGHT  -> forwardPodY = -120.65 mm (left is +)
            //   left/right pod:   4 in BEHIND            -> strafePodX  = -101.6 mm  (forward is +)
            // Before this the file had 12 and -90: the forward pod was out by 133 mm, which adds
            // about 5 in of false travel for every quarter turn the robot makes.
            // Check with a 10-turn spin on the spot: x and y should come back within about an inch.
            .forwardPodY(-120.65)
            .strafePodX(-101.6)
            .distanceUnit(DistanceUnit.MM)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);
    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1.056, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}
