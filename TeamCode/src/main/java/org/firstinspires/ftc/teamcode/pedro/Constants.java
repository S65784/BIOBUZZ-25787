package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;

public class Constants {
    // Hardware names/directions are shared with the new TeleOp through RobotConstants.
    // Do not set them independently here, otherwise manual and auto drift apart.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.backLeftName.set("lb");
        c.frontRightName.set("rf");
        c.backRightName.set("rb");
        c.frontLeftDirection.set(RobotConstants.LEFT_FRONT_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(RobotConstants.LEFT_BACK_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(RobotConstants.RIGHT_FRONT_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(RobotConstants.RIGHT_BACK_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);   // as in the team app on the hub (2026-11-11)
    });

    // Same Pinpoint name/offsets/directions as the new TeleOp. Keep them in RobotConstants so
    // TeleOp and auto cannot drift apart.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(RobotConstants.PINPOINT_NAME);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(RobotConstants.PINPOINT_X_OFFSET_MM / 25.4);
        c.yPodOffset.set(RobotConstants.PINPOINT_Y_OFFSET_MM / 25.4);
        c.xPodDirection.set(RobotConstants.PINPOINT_X_ENCODER_REVERSED
                ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(RobotConstants.PINPOINT_Y_ENCODER_REVERSED
                ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.32213176803715315);
                Controller secondaryTranslationalForward = Controller.proportional(0.1190190807703592);
                Controller primaryTranslationalLateral = Controller.proportional(0.4692178704207955);
                Controller secondaryTranslationalLateral = Controller.proportional(0.17336346538807557);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.012035659716702863));
                c.brake.set(Controller.proportionalFeedforward(0.010230310759197433));

                c.headingFeedback.set(Controller.proportional(5.126492850089603));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06532816609245251, 0.004446799018035255));

                c.linearBrakeCoefficients.set(Matrix.diag(0.14344295022222164, 0.046246784222091435));
                c.quadraticBrakeCoefficients.set(Matrix.diag(3.740584170309156E-4, 0.002238776453904796));

                c.maxAchievableForwardVelocity.set(81.07448107289915);
                c.maxAchievableStrafeVelocity.set(65.26661915745882);
                c.naturalForwardDeceleration.set(27.57857056559688);
                c.naturalStrafeDeceleration.set(59.43433549700184);
            }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
    // Foresight tuning of the team app that was on the hub on 2026-11-11 (its tested Pedro autos use it; read from the
    // installed APK). The 2026-11-05 tuner values that were here before are in git history.

}
