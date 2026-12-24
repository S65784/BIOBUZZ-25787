package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.BigShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GimbalSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShovelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SmallShooterSubsystem;

/**
 * Seven-path autonomous route with both launchers and the new ball path.
 *
 * ivy is not used: ivy 1.0.0 targets Pedro 2.x (PathChain / com.pedropathing.geometry.Pose), while
 * this project runs Pedro 3.0.2. Paths are followed in sequence until the parametric end.
 *
 * Routine:
 *   1. spin the big flywheel to AUTO_TARGET_RPM and the small flywheel to its default; first shot
 *   2. path1 with intake on, 3 s dwell at the end
 *   3. path2 with intake on, second shot, shovel open
 *   4. path3 with intake on, 3 s dwell; 5 s deadline: if the path has not finished, continue
 *   5. path4, third shot, shovel closed
 *   6. path5: 1.5 s after the start shovel open; 3 s dwell at the end, same 5 s deadline
 *   7. path6 with intake on, fourth shot (shovel stays open)
 *   8. path7, the last leg
 *
 * The new robot has no transit motor or ball sensors, so the old "four balls collected" early
 * exit and separate feed-power tuning are gone. Every shot fires both launchers: both blockers
 * open and both Shooter speed loops keep running during the whole routine.
 */
@Autonomous(name = "稳2", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private enum PathMode { OFF, INTAKE, FIRE }

    private static final double AUTO_TARGET_RPM = 3375.0;
    private static final double FIRE_SECONDS = 1.5;
    private static final double SPIN_UP_TIMEOUT_SEC = 4.0;
    private static final double DWELL_SEC = 3.0;
    private static final double PATH_DEADLINE_SEC = 5.0;
    private static final double WALL_BRAKE_DISTANCE_SCALE = 0.90;
    private static final double FOURTH_RPM = AUTO_TARGET_RPM - 25.0;
    private static final double FIRST_RPM = AUTO_TARGET_RPM - 20.0;

    // Fixed turret directions, degrees CCW from the robot nose (0 = ahead).
    // The turret is physically mirrored left/right, so the two side commands are swapped.
    private static final double AIM_BACK = 179.0;    // behind, 1 deg to the right
    private static final double AIM_BACK_LEFT = 135.0; // third shot: another 5 deg to the right
    private static final double AIM_RIGHT = 85;    // second shot: another 5 deg to the right
    private static final double AIM_LEFT = 85.0;     // fourth shot, 1 deg to the right

    private Follower follower;
    private BigShooterSubsystem shooter;
    private SmallShooterSubsystem smallShooter;
    private IntakeSubsystem intake;
    private ShovelSubsystem shovel;
    private GimbalSubsystem gimbal;

    /** What the intake and blockers are doing right now. */
    private PathMode pathMode = PathMode.OFF;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(89.4, 131.7, 90);
    private final Pose path1 = poseFactory.of(135.6826, 130.3333, 90);
    private final Pose path1Control1 = poseFactory.of(109.198, 100.7824, 0);
    private final Pose point2 = poseFactory.of(83.3472, 11.3878, 6.1162);
    private final Pose point2Control1 = poseFactory.of(107.838, 104.0103, 0);
    private final Pose point2Control2 = poseFactory.of(124.4761, 17.795, 0);
    private final Pose point3Start = poseFactory.of(83.3472, 11.3878, 0);
    private final Pose point3 = poseFactory.of(96.8777, 15.1882, 270);
    private final Pose point3Control1 = poseFactory.of(point3Start.x(), 32.0, 0);
    private final Pose point3Control2 = poseFactory.of(point3.x(), 34.0, 0);
    private final Pose point3Approach = poseFactory.of(point3.x(), point3.y() + 8.0, 270);
    private final Pose point4 = poseFactory.of(94.5511, 16.9771, -85.6457);
    private final Pose point5 = poseFactory.of(128.1349, 91.1789, -11.2417);
    private final Pose point5Control1 = poseFactory.of(119.8212, 20.9603, 0);
    private final Pose point5Control2 = poseFactory.of(99.0, point5.y(), 0);
    private final Pose point5Approach = poseFactory.of(point5.x() - 6.0, point5.y(), 0);
    private final Pose point6 = poseFactory.of(94.4563, 19.1362, 22.3605);//x_94
    private final Pose point6Control1 = poseFactory.of(103.0956, 100.77, 0);
    private final Pose point6Control2 = poseFactory.of(117.2525, 28.5137, 0);
    private final Pose point7Start = poseFactory.of(94.4563, 19.1362, 45);
    private final Pose point7 = poseFactory.of(128.9734, 51.0957, 180);
    private final Pose point7Control1 = poseFactory.of(122.0926, 17.1871, 0);
    private final Pose point7Control2 = poseFactory.of(99.5102, 63.7631, 0);

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        shooter = new BigShooterSubsystem(hardwareMap);
        smallShooter = new SmallShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        shovel = new ShovelSubsystem(hardwareMap);
        gimbal = new GimbalSubsystem(hardwareMap);

        follower.setPose(start);
        follower.update();
        shooter.setTargetRpm(AUTO_TARGET_RPM);

        telemetry.addLine("AutoPath ready");
        telemetry.update();

        waitForStart();

        try {
            runRoutine();
        } finally {
            follower.stop(); // Release any active path modifiers if the OpMode is interrupted.
        }
    }

    private void runRoutine() {
        intake.startPosition();     // both blockers closed
        shovel.startPosition();     // closed
        shooter.start();            // clear the big-shooter speed filter
        gimbal.startPosition();
        gimbal.setFixedFacingDeg(AIM_BACK);   // pre-aim the first shot
        tick();

        // First shot, 20 RPM below the normal target.
        shooter.setTargetRpm(FIRST_RPM);
        tick();
        waitForShooter();
        fire();
        shooter.setTargetRpm(AUTO_TARGET_RPM);   // back to normal for the rest of the route

        // Pre-aim the second shot (right) before path 1, so the turret is there long before path 2 ends.
        gimbal.setFixedFacingDeg(AIM_RIGHT);
        pathMode = PathMode.INTAKE;
        runPath(path1());
        hold(DWELL_SEC);
        runPath(path2());
        pathMode = PathMode.OFF;          // stop the intake during the wait
        shovel.setOpen(true);
        hold(1.0);                        // 1 s after reaching the endpoint, then fire
        waitForShooter();
        fire();

        // Pre-aim the third shot (back, a little to the left) before path 3.
        gimbal.setFixedFacingDeg(AIM_BACK_LEFT);
        pathMode = PathMode.INTAKE;
        if (runPath(path3(), PATH_DEADLINE_SEC)) hold(DWELL_SEC);
        pathMode = PathMode.OFF;
        runPath(path4());
        shovel.setOpen(false);
        // Third shot: this one used to fire while the turret was still turning. Re-issue the aim,
        // let the servo reach it, and wait a further second before opening the gate.
        gimbal.setFixedFacingDeg(AIM_BACK_LEFT);
        waitForShooter();
        hold(1.0);
        fire();

        // Pre-aim the fourth shot (left) before path 5. The shovel opens 1 s into path 5.
        gimbal.setFixedFacingDeg(AIM_LEFT);
        pathMode = PathMode.INTAKE;
        if (runPath(path5(), PATH_DEADLINE_SEC, 1.0, () -> shovel.setOpen(true))) {
            hold(DWELL_SEC);
        }
        runPath(path6());
        shovel.setOpen(false);   // close together with the last shot
        shooter.setTargetRpm(FOURTH_RPM);            // fourth shot 25 RPM slower
        waitForShooter();
        fire();

        // Path 7: the remaining leg.
        pathMode = PathMode.OFF;
        runPath(path7());

        while (opModeIsActive()) {
            tick();
        }
    }

    /* ==================== one loop ==================== */

    private void tick() {
        follower.update();
        shooter.update();
        smallShooter.update();

        boolean firing = pathMode == PathMode.FIRE;
        intake.update(
                pathMode == PathMode.INTAKE,
                0.0,
                firing,
                firing);
        showTelemetry();
    }

    /** Follows a path until it finishes. */
    private boolean runPath(Path path) {
        return runPath(path, 0.0, -1.0, null);
    }

    /** Follows a path until it finishes or the deadline passes; false when the deadline hit. */
    private boolean runPath(Path path, double deadlineSec) {
        return runPath(path, deadlineSec, -1.0, null);
    }

    /**
     * Follows a path until it finishes or the deadline passes. Optionally runs one action once,
     * actionAtSec after the start of the path.
     */
    private boolean runPath(Path path, double deadlineSec, double actionAtSec, Runnable action) {
        follower.follow(path);
        double t0 = getRuntime();
        boolean actionDone = false;

        tick();
        while (opModeIsActive() && !follower.atParametricEnd()) {
            double elapsed = getRuntime() - t0;
            if (deadlineSec > 0.0 && elapsed >= deadlineSec) return false;
            if (!actionDone && action != null && elapsed >= actionAtSec) {
                action.run();
                actionDone = true;
            }
            tick();
        }

        if (!actionDone && action != null) action.run();
        return true;
    }

    /** Waits in place while the mechanisms keep running. */
    private void hold(double seconds) {
        double t0 = getRuntime();
        tick();
        while (opModeIsActive() && getRuntime() - t0 < seconds) {
            tick();
        }
    }

    /** Waits for the flywheel to reach the target, but never longer than SPIN_UP_TIMEOUT_SEC. */
    private void waitForShooter() {
        double t0 = getRuntime();
        tick();
        while (opModeIsActive()
                && (!shooter.isReady() || !smallShooter.isReady())
                && getRuntime() - t0 < SPIN_UP_TIMEOUT_SEC) {
            tick();
        }
    }

    /** Runs the ball path in fire mode for FIRE_SECONDS, then closes the blocker again. */
    private void fire() {
        pathMode = PathMode.FIRE;
        double t0 = getRuntime();
        tick();
        while (opModeIsActive() && getRuntime() - t0 < FIRE_SECONDS) tick();
        pathMode = PathMode.OFF;
        tick();
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", Math.toDegrees(pose.heading()));
        telemetry.addData("大炮台可达", gimbal.isBigReachable() ? "是" : "否");

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }

        telemetry.addData("大球 RPM 目标/实际", "%.0f / %.0f",
                shooter.getTargetRpm(), shooter.getFilteredRpm());
        telemetry.addData("小球 RPM 目标/实际", "%.0f / %.0f",
                smallShooter.getTargetRpm(), smallShooter.getActualRpm());
        telemetry.addData("大/小炮台角度", "%.0f° / %.0f°",
                gimbal.getBigGimbalDeg(), gimbal.getSmallGimbalDeg());
        telemetry.addData("炮台相对车头/云台", "%.0f° / %.0f°",
                gimbal.getTargetRelativeDeg(), gimbal.getRelativeToMountDeg());
        telemetry.addData("Mode", pathMode);
        telemetry.update();
    }

    /* ==================== paths ==================== */

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2Control2, point2).reverseTangent();
    }

    public Path path3() {
        return Paths.path(
                Paths.curve(point3Start, point3Control1, point3Control2, point3Approach)
                        .linear(point3Start, point3Approach),
                wallApproach(point3Approach, point3));
    }

    public Path path4() {
        Pose clearWall = point3.withY(point3.y() + 0.6);
        Pose control = point3.withY(point4.y());
        // Keep the original reverse-line heading for the third shot.
        double shotHeading = Math.atan2(point3.y() - point4.y(), point3.x() - point4.x());
        return Paths.path(
                Paths.line(point3, clearWall).constant(point3),
                Paths.curve(clearWall, control, point4).linear(point3.heading(), shotHeading));
    }

    public Path path5() {
        return Paths.path(
                Paths.curve(point4, point5Control1, point5Control2, point5Approach).tangent(),
                wallApproach(point5Approach, point5));
    }

    // Brake later on the straight approach, keeping lateral correction and endpoint braking.
    private Path wallApproach(Pose from, Pose to) {
        ForesightConfig config = Constants.foresightConfig;
        Matrix scale = Matrix.diag(WALL_BRAKE_DISTANCE_SCALE, 1.0);
        return Paths.line(from, to).tangent().with(
                config.linearBrakeCoefficients.at(scale.times(config.linearBrakeCoefficients.get())),
                config.quadraticBrakeCoefficients.at(scale.times(config.quadraticBrakeCoefficients.get())));
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6Control2, point6).reverseTangent();
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7Control2, point7).linear(point7Start, point7);
    }
}
