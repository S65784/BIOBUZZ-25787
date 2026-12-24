package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * 蠕动: one short straight leg, no mechanisms. Start (130, 10, 180) and drive to (130, 20, 180).
 *
 * ivy is not used (it targets Pedro 2.x); the path is followed directly until its parametric end.
 */
@Autonomous(name = "蠕动", group = "Autonomous")
public class AutoCreep extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(132, 10, 180);
    private final Pose path1 = poseFactory.of(131, 21, 180);

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addLine("蠕动 ready");
        telemetry.update();

        waitForStart();

        follower.follow(path1());
        follower.update();
        while (opModeIsActive() && !follower.atParametricEnd()) {
            follower.update();
            showTelemetry();
        }

        while (opModeIsActive()) {
            follower.update();
            showTelemetry();
        }
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", Math.toDegrees(pose.heading()));

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }

        telemetry.update();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }
}
