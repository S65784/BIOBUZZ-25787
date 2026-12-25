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

/** 稳2：保留原路线；每段到点或超时即前进，优先在 30 秒内到终点。 */
@Autonomous(name = "稳2", group = "Autonomous")
public class AutoPath_改 extends LinearOpMode {

    private enum PathMode { OFF, INTAKE, FIRE }

    private static final double AUTO_TARGET_RPM = 3375.0;
    private static final long MATCH_MS = 30_000;
    // Path 1–6：从开始跟随该段算起。Path 7：固定在整个自动第 30 秒截止。
    private static final long[] PATH_LIMIT_MS = {0, 2_500, 4_500, 2_500, 1_500, 3_500, 3_500};
    private static final long FINAL_RESERVE_MS = 8_000, LOOP_MARGIN_MS = 300;
    private static final long FIRE_MS = 1_500, SPIN_UP_MS = 4_000, DWELL_MS = 3_000;
    private static final double END_ERROR_IN = 2.0, END_HEADING_ERROR_DEG = 8.0;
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

    private PathMode pathMode = PathMode.OFF;
    private long startNs;
    private boolean driveOnly;
    private int pathNumber;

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
        try {
            follower = Constants.create(hardwareMap);
            // 机构缺失/故障时也允许启动底盘，不让机构初始化挡住自动路线。
            try {
                shooter = new BigShooterSubsystem(hardwareMap);
                smallShooter = new SmallShooterSubsystem(hardwareMap);
                intake = new IntakeSubsystem(hardwareMap);
                shovel = new ShovelSubsystem(hardwareMap);
                gimbal = new GimbalSubsystem(hardwareMap);
            } catch (RuntimeException mechanismFault) {
                useDriveOnly();
            }
            telemetry.addLine(driveOnly ? "稳2 ready（仅底盘）" : "稳2 ready");
            telemetry.update();
            waitForStart();
            startNs = System.nanoTime();
            if (!activeUntil(MATCH_MS)) return;
            follower.setPose(start);

            runRoutine();
        } finally {
            try { stopDrive(); }
            finally { useDriveOnly(); }
        }
    }

    private void runRoutine() {
        mechanism(() -> {
            intake.startPosition();
            shovel.startPosition();
            shooter.start();
            gimbal.startPosition();
            gimbal.setFixedFacingDeg(AIM_BACK);
            shooter.setTargetRpm(FIRST_RPM);
        });
        shoot(1);

        mechanism(() -> {
            shooter.setTargetRpm(AUTO_TARGET_RPM);
            gimbal.setFixedFacingDeg(AIM_RIGHT);
            pathMode = PathMode.INTAKE;
        });
        runPath(1, path1(), null);
        hold(DWELL_MS, 2);
        runPath(2, path2(), null);
        mechanism(() -> { pathMode = PathMode.OFF; shovel.setOpen(true); });
        hold(1_000, 3);
        shoot(3);

        mechanism(() -> { gimbal.setFixedFacingDeg(AIM_BACK_LEFT); pathMode = PathMode.INTAKE; });
        runPath(3, path3(), null);
        hold(DWELL_MS, 4);
        pathMode = PathMode.OFF;
        runPath(4, path4(), null);
        mechanism(() -> { shovel.setOpen(false); gimbal.setFixedFacingDeg(AIM_BACK_LEFT); });
        hold(1_000, 5);
        shoot(5);

        mechanism(() -> { gimbal.setFixedFacingDeg(AIM_LEFT); pathMode = PathMode.INTAKE; });
        runPath(5, path5(), () -> shovel.setOpen(true));
        hold(DWELL_MS, 6);
        runPath(6, path6(), null);
        mechanism(() -> { shovel.setOpen(false); shooter.setTargetRpm(FOURTH_RPM); });
        shoot(7);

        useDriveOnly();
        runPath(7, path7(), null);
    }

    private long nowMs() { return (System.nanoTime() - startNs) / 1_000_000; }

    private boolean activeUntil(long deadline) {
        return !isStopRequested() && opModeIsActive() && nowMs() < deadline;
    }

    static long pathDeadlineMs(int number, long enteredMs) {
        return number == 7 ? MATCH_MS : Math.min(MATCH_MS, enteredMs + PATH_LIMIT_MS[number]);
    }

    // 各后续路段按最坏耗时预留；只有剩余的时间可用于射球、吸球等待等动作。
    static long mechanismDeadlineMs(int nextPath) {
        long reserve = FINAL_RESERVE_MS + LOOP_MARGIN_MS;
        for (int i = nextPath; i < PATH_LIMIT_MS.length; i++) reserve += PATH_LIMIT_MS[i];
        return MATCH_MS - reserve;
    }

    private void runPath(int number, Path path, Runnable afterOneSecond) {
        if (!activeUntil(MATCH_MS)) return;
        pathNumber = number;
        long entered = nowMs();
        long deadline = pathDeadlineMs(number, entered);
        Pose endpoint = path.endPose();
        follower.follow(path); // 超时后也直接跟随下一段，继续使用当前实测位姿；不重置位置。
        boolean actionDone = false;

        while (activeUntil(deadline)) {
            follower.update();
            long now = nowMs();
            if (now >= deadline || isStopRequested()) break;
            boolean arrived = reachedEndpoint(endpoint);
            if (arrived || now - entered >= 1_000) {
                if (!actionDone && afterOneSecond != null) mechanism(afterOneSecond);
                actionDone = true;
            }
            if (arrived) return;
            updateMechanisms();
            showProgress();
        }
        // 普通段超时只结束当前跟踪，不结束 OpMode；下一段照常启动。
        stopDrive();
        useDriveOnly();
    }

    private boolean reachedEndpoint(Pose endpoint) {
        Pose pose = follower.pose();
        double headingError = Math.IEEEremainder(Math.toDegrees(endpoint.heading() - pose.heading()), 360.0);
        return follower.atParametricEnd() && pose.distance(endpoint) <= END_ERROR_IN
                && Math.abs(headingError) <= END_HEADING_ERROR_DEG;
    }

    private void hold(long ms, int nextPath) {
        long deadline = Math.min(nowMs() + ms, mechanismDeadlineMs(nextPath));
        while (!driveOnly && activeUntil(deadline)) tick(deadline);
    }

    private void shoot(int nextPath) {
        // 先留出整次喂球窗口；转速等不到就跳过本次，不拖后续路线。
        long readyUntil = Math.min(nowMs() + SPIN_UP_MS, mechanismDeadlineMs(nextPath) - FIRE_MS);
        while (!driveOnly && activeUntil(readyUntil)) {
            tick(readyUntil);
            if (driveOnly || !activeUntil(readyUntil)) return;
            if (!readyToFire()) continue;
            pathMode = PathMode.FIRE;
            hold(FIRE_MS, nextPath);
            pathMode = PathMode.OFF;
            mechanism(() -> intake.update(false, 0.0, false, false));
            return;
        }
    }

    private boolean readyToFire() {
        try { return shooter.isReady() && smallShooter.isReady(); }
        catch (RuntimeException mechanismFault) { useDriveOnly(); return false; }
    }

    private void updateMechanisms() {
        mechanism(() -> {
            shooter.update();
            smallShooter.update();
            boolean firing = pathMode == PathMode.FIRE;
            intake.update(pathMode == PathMode.INTAKE, 0.0, firing, firing);
        });
    }

    private void tick(long deadline) {
        follower.update();
        if (nowMs() >= deadline || isStopRequested()) return;
        updateMechanisms();
        showProgress();
    }

    private void mechanism(Runnable action) {
        if (driveOnly || isStopRequested() || nowMs() >= MATCH_MS) return;
        try { action.run(); }
        catch (RuntimeException mechanismFault) { useDriveOnly(); }
    }

    private void useDriveOnly() {
        if (driveOnly) return;
        driveOnly = true;
        pathMode = PathMode.OFF;
        // 分开收尾：一个机构断开，也不要挡住其他机构停止或下一段底盘启动。
        if (intake != null) {
            bestEffort(() -> intake.update(false, 0.0, false, false));
            bestEffort(intake::startPosition);
        }
        if (shooter != null) bestEffort(shooter::stop);
        if (smallShooter != null) bestEffort(smallShooter::stop);
        if (shovel != null && shovel.isOpen()) bestEffort(() -> shovel.setOpen(false));
    }

    private void stopDrive() {
        if (follower == null) return;
        try { follower.stop(); }
        finally { follower.drivetrain.stop(); }
    }

    private static void bestEffort(Runnable action) {
        try { action.run(); }
        catch (RuntimeException ignored) { /* An unavailable mechanism must not block the drivetrain. */ }
    }

    private void showProgress() {
        Pose pose = follower.pose();
        telemetry.addData("段", "%d / 7", pathNumber);
        telemetry.addData("余时（秒）", "%.1f", Math.max(0, MATCH_MS - nowMs()) / 1_000.0);
        telemetry.addData("模式", driveOnly ? "仅底盘" : pathMode);
        telemetry.addData("位置", "%.2f / %.2f / %.0f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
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
