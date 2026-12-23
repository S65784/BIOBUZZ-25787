package org.firstinspires.ftc.teamcode.pedro.procedures.BIOBUZZ_Pedro_Auto_Base.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Shared short-route OpMode; never initializes the shooter, gimbal, shovel or intake. */
abstract class RudongLineAuto extends PedroAutoBase {
    private static final double END_TOLERANCE_IN = 0.75;
    private final Pose start;
    private final Path path;
    private final long waitMs;
    private long arrivalMs = -1;
    private double bestError;
    private long lastProgressMs;

    RudongLineAuto(double x0, double y0, double x1, double y1,
                   double startDeg, boolean reverseTangent, long waitMs) {
        PoseFactory degrees = PoseFactory.degrees();
        start = degrees.of(x0, y0, startDeg);
        Path line = Paths.line(start, degrees.of(x1, y1, startDeg));
        path = reverseTangent ? line.reverseTangent() : line.constant(start);
        this.waitMs = waitMs;
    }

    @Override protected final Pose routeStart() { return start; }
    final Path routePath() { return path; }
    final long waitAfterMs() { return waitMs; }

    @Override protected final void onAutoStart() {
        bestError = follower.pose().distance(path.endPose());
        lastProgressMs = elapsedMs();
        follower.follow(path);
    }
    @Override protected final void tick(long nowMs) {
        if (arrivalMs < 0) {
            if (atEndpoint(path, END_TOLERANCE_IN)) {
                stopDriveNow();
                arrivalMs = nowMs;
            } else {
                double error = follower.pose().distance(path.endPose());
                if (error < bestError - 0.15) { bestError = error; lastProgressMs = nowMs; }
                if (nowMs - lastProgressMs >= 1500) abort("No progress; no handoff");
                else telemetry.addData("Remaining (in)", "%.2f", error);
                return;
            }
        }
        if (nowMs - arrivalMs >= waitMs) pollPark(path, END_TOLERANCE_IN);
        else telemetry.addData("End wait remaining (ms)", waitMs - (nowMs - arrivalMs));
    }
}
