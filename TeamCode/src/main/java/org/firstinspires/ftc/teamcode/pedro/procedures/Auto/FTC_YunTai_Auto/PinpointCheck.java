package org.firstinspires.ftc.teamcode.pedro.procedures.Auto.FTC_YunTai_Auto;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** No drive commands, no pose reset and no file access. */
@TeleOp(name="BioBuzz Pinpoint Check - read only", group="BioBuzz Diagnostics")
public final class PinpointCheck extends OpMode {
    private ParkRecorder reader;
    @Override public void init() {
        reader=new ParkRecorder(hardwareMap.get(GoBildaPinpointDriver.class,RobotConfig.PINPOINT));
    }
    @Override public void init_loop() { loop(); }
    @Override public void loop() {
        ParkPose p=reader.read();
        if (p==null) telemetry.addLine("Pinpoint NOT READY or invalid reading");
        else telemetry.addData("Field X Y in / deg", "%.2f %.2f %.1f",p.xIn,p.yIn,p.headingDeg);
        telemetry.update();
    }
}
