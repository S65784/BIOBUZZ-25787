package org.firstinspires.ftc.teamcode.pedro.procedures.Auto.FTC_YunTai_Auto;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import java.io.IOException;

/** Read-only: never reset the externally established field frame. */
final class ParkRecorder {
    private final GoBildaPinpointDriver device;
    private ParkPose anchor;
    private long since,last;
    private boolean finished;
    String status="Waiting for Path 6";
    ParkRecorder(GoBildaPinpointDriver device) { this.device=device; }
    ParkPose read() {
        device.update();
        if (device.getDeviceStatus()!=GoBildaPinpointDriver.DeviceStatus.READY) return null;
        ParkPose p=new ParkPose(device.getPosX(DistanceUnit.INCH),device.getPosY(DistanceUnit.INCH),
                device.getHeading(AngleUnit.DEGREES),System.currentTimeMillis());
        return p.valid() ? p : null;
    }
    void poll(long startNs) {
        if (finished) return;
        try {
            ParkPose p=read();
            long ms=(System.nanoTime()-startNs)/1000000L;
            if (ms>=AutoLogic.MATCH_MS) return;
            if (p==null || !(Math.hypot(device.getVelX(DistanceUnit.INCH),device.getVelY(DistanceUnit.INCH))<=1.0)
                    || !(Math.abs(device.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES))<=5.0)) {
                anchor=null; status="Not ready or still moving"; return;
            }
            if (anchor==null || ms-last>100 || Math.hypot(p.xIn-anchor.xIn,p.yIn-anchor.yIn)>0.25
                    || Math.abs(Math.IEEEremainder(p.headingDeg-anchor.headingDeg,360))>1.0) {
                anchor=p; since=ms;
            }
            last=ms; status="Checking standstill";
            if (ms-since<200) return;
            ParkPose.save(p); finished=true;
            status=String.format(java.util.Locale.US,"Saved X %.2f Y %.2f in H %.1f deg",p.xIn,p.yIn,p.headingDeg);
        } catch (IOException | RuntimeException failure) {
            finished=true; status="No handoff: "+failure.getMessage();
        }
    }
}
