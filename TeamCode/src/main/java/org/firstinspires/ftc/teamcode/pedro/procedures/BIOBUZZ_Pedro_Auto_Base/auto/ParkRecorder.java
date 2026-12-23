package org.firstinspires.ftc.teamcode.pedro.procedures.BIOBUZZ_Pedro_Auto_Base.auto;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import java.io.IOException;
import java.util.Locale;

/** Uses Pedro's live Pinpoint samples; never writes a planned endpoint as a measurement. */
final class ParkRecorder {
    private ParkPose anchor;
    private long since, last;
    private boolean finished;
    private String status = "Waiting for standstill";

    String status() { return status; }

    void resetSample() {
        if (finished) return;
        anchor = null;
        status = "Not at endpoint";
    }

    void poll(Pose pose, Velocity velocity, long nowMs) {
        if (finished || nowMs >= AutoLogic.MATCH_MS) return;
        ParkPose p = new ParkPose(pose.x(), pose.y(),
                Math.IEEEremainder(Math.toDegrees(pose.heading()), 360.0), System.currentTimeMillis());
        if (!p.valid() || !(velocity.linSpeed() <= 1.0)
                || !(Math.abs(Math.toDegrees(velocity.omega)) <= 5.0)) {
            anchor = null;
            status = "Not ready or still moving";
            return;
        }
        if (anchor == null || nowMs-last > 100 || Math.hypot(p.xIn-anchor.xIn, p.yIn-anchor.yIn) > 0.25
                || Math.abs(Math.IEEEremainder(p.headingDeg-anchor.headingDeg, 360.0)) > 1.0) {
            anchor = p;
            since = nowMs;
        }
        last = nowMs;
        status = "Checking standstill";
        if (nowMs-since < 200) return;
        try {
            ParkPose.save(p);
            status = String.format(Locale.US, "Saved X %.2f Y %.2f in H %.1f deg", p.xIn, p.yIn, p.headingDeg);
        } catch (IOException | RuntimeException failure) {
            status = "No handoff: " + failure.getMessage();
        }
        finished = true;
    }
}
