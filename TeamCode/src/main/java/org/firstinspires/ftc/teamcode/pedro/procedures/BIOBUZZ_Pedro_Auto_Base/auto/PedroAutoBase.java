package org.firstinspires.ftc.teamcode.pedro.procedures.BIOBUZZ_Pedro_Auto_Base.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** The uploaded team's Pedro configuration is the sole owner of drive tuning and localization. */
abstract class PedroAutoBase extends OpMode {
    protected Follower follower;
    private GoBildaPinpointDriver odo;
    private long startNs;
    private boolean started;
    private boolean stopped;
    private final ParkRecorder parkRecorder = new ParkRecorder();

    protected abstract Pose routeStart();
    protected void initMechanisms() {}
    protected abstract void onAutoStart();
    protected abstract void tick(long nowMs);
    protected void stopMechanisms() {}

    @Override public final void init() {
        ParkPose.clear();
        if (!AutoCommissioning.ROUTES_AND_HARDWARE_VERIFIED || !AutoCommissioning.PARK_FIELD_VERIFIED) {
            throw new IllegalStateException("Verify the three route starts, robot and Pinpoint field frame before enabling");
        }
        odo = hardwareMap.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT_NAME);
        follower = Constants.create(hardwareMap);
        if (follower == null) throw new IllegalStateException("Install the team's configured pedro/Constants.java, not the public template");
        stopDriveNow();
        initMechanisms();
    }

    @Override public final void init_loop() {
        odo.update();
        telemetry.addData("Pinpoint", odo.getDeviceStatus());
        Pose start = routeStart();
        telemetry.addData("Place robot at route start (in / deg)", "%.2f / %.2f / %.1f",
                start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.update();
    }

    @Override public final void start() {
        try {
            startNs = System.nanoTime();
            odo.update();
            if (!validDeviceSample()) throw new IllegalStateException("Pinpoint is not ready or pose is invalid");
            // Each route supplies its own measured/design field start, not TeleOp's default start.
            follower.setPose(routeStart());
            follower.update();
            requireValidPose();
            started = true;
            onAutoStart();
        } catch (RuntimeException failure) {
            stop();
            throw failure;
        }
    }

    @Override public final void loop() {
        if (!started || stopped) return;
        try {
            if (elapsedMs() >= AutoLogic.MATCH_MS) { stop(); return; }
            // Read status before allowing Pedro to apply the next drive command.
            odo.update();
            if (!validDeviceSample()) { abort("Pinpoint lost; no handoff"); return; }
            if (elapsedMs() >= AutoLogic.MATCH_MS) { stop(); return; }
            follower.update();
            requireValidPose();
            long now = elapsedMs();
            if (now >= AutoLogic.MATCH_MS) { stop(); return; }
            tick(now);
            Pose p = follower.pose();
            telemetry.addData("Pinpoint X/Y (in), heading (deg)", "%.2f / %.2f / %.1f",
                    p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.update();
        } catch (RuntimeException failure) {
            stop();
            throw failure;
        }
    }

    protected final long elapsedMs() { return (System.nanoTime() - startNs) / 1000000L; }

    private boolean validDeviceSample() {
        return odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                && Double.isFinite(odo.getPosX(DistanceUnit.INCH))
                && Double.isFinite(odo.getPosY(DistanceUnit.INCH))
                && Double.isFinite(odo.getHeading(AngleUnit.RADIANS))
                && Double.isFinite(odo.getVelX(DistanceUnit.INCH))
                && Double.isFinite(odo.getVelY(DistanceUnit.INCH))
                && Double.isFinite(odo.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
    }

    private void requireValidPose() {
        Pose p = follower.pose();
        Velocity v = follower.velocity();
        if (!validDeviceSample() || !Double.isFinite(p.x()) || !Double.isFinite(p.y())
                || !Double.isFinite(p.heading()) || !Double.isFinite(v.vx)
                || !Double.isFinite(v.vy) || !Double.isFinite(v.omega)) {
            throw new IllegalStateException("Invalid Pinpoint localization; no handoff");
        }
    }

    protected final boolean atEndpoint(Path path, double toleranceIn) {
        return follower.atParametricEnd() && nearEndpoint(path, toleranceIn);
    }

    protected final boolean nearEndpoint(Path path, double toleranceIn) {
        Pose p = follower.pose(), end = path.endPose();
        double angleError = Math.IEEEremainder(end.heading() - p.heading(), 2.0 * Math.PI);
        // Keep the legacy route acceptance rule separate from Pedro drive tuning.
        return p.distance(end) <= toleranceIn && Math.abs(angleError) <= Math.toRadians(8.0);
    }

    protected final void pollPark(Path path, double toleranceIn) {
        if (nearEndpoint(path, toleranceIn)) {
            parkRecorder.poll(follower.pose(), follower.velocity(), elapsedMs());
        } else {
            parkRecorder.resetSample();
        }
        telemetry.addData("Parking record", parkRecorder.status());
    }

    protected final void stopDriveNow() {
        if (follower != null) {
            try { follower.stop(); }
            finally { follower.drivetrain.stop(); }
        }
    }

    protected final void abort(String message) {
        stop();
        telemetry.addLine(message);
        telemetry.update();
    }

    @Override public final void stop() {
        stopped = true;
        try { stopDriveNow(); }
        finally { stopMechanisms(); }
    }
}
