package org.firstinspires.ftc.teamcode.pedro.procedures.Auto.FTC_YunTai_Auto;


import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Read-only check of the eight assigned motor channels. No lift or IMU required. */
@Autonomous(name="BioBuzz Auto Port Check - NO MOTION", group="BioBuzz")
public final class AutoPortCheck extends OpMode {
    private static final String[] NAMES={RobotConfig.LEFT_FRONT,RobotConfig.LEFT_REAR,
        RobotConfig.RIGHT_FRONT,RobotConfig.RIGHT_REAR,RobotConfig.SMALL_SHOOTER,
        RobotConfig.LARGE_SHOOTER_A,RobotConfig.LARGE_SHOOTER_B,RobotConfig.INTAKE};
    private final String[] lines=new String[8];
    private String result;

    static void verify(HardwareMap map) {
        DcMotor[] motors=new DcMotor[8];
        for(int i=0;i<8;i++) {
            DcMotor m=map.get(DcMotor.class,NAMES[i]);
            motors[i]=m;
            if(m.getPortNumber()!=i%4)
                throw new IllegalStateException(NAMES[i]+": expected port "+(i%4)+", got "+m.getPortNumber());
            if(m.getController()!=motors[i<4?0:4].getController())
                throw new IllegalStateException(NAMES[i]+": split controller group");
            if(i>=4 && m.getController()==motors[0].getController())
                throw new IllegalStateException("Drive and shooter/intake must use separate hubs");
        }
    }
    @Override public void init() {
        for(int i=0;i<8;i++) {
            try { lines[i]=hardwareMap.get(DcMotor.class,NAMES[i]).getConnectionInfo(); }
            catch(RuntimeException ex) { lines[i]="MISSING"; }
        }
        try { verify(hardwareMap); result="Groups OK. Confirm actual hub IDs and wiring manually."; }
        catch(RuntimeException ex) { result="FAIL: "+ex.getMessage(); }
        loop();
    }
    @Override public void init_loop() { loop(); }
    @Override public void loop() {
        telemetry.addLine(result);
        for(int i=0;i<8;i++) telemetry.addData((i<4?"CH ":"EH ")+NAMES[i],lines[i]);
        telemetry.update();
    }
}
