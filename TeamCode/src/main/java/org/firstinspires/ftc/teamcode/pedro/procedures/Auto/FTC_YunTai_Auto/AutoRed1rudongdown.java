package org.firstinspires.ftc.teamcode.pedro.procedures.Auto.FTC_YunTai_Auto;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** AutoRed1rudongdown.pp.json / Path 1. Import both Java files together. */

@Autonomous(name="Auto Short", group="BioBuzz")
public final class AutoRed1rudongdown extends RudongLineAuto {
    public AutoRed1rudongdown() {
        super(9.127473766568489, 133.31440710143593,
              9.12096143225332, 91.38333314156847,
              90, false, 0L);
    }
}

// 两个如东 OpMode 共用；保留底盘编码器 + IMU 定位，Pinpoint 仅作检查和停车记录。
abstract class RudongLineAuto extends OpMode {
    private final double x0,y0,x1,y1,startHeading,targetHeading;
    private final long waitMs;
    private DcMotor lf,lr,rf,rr;
    private IMU imu;
    private ParkRecorder recorder;
    private double px,py,heading,lastHeading,bestError;
    private int oldLf,oldLr,oldRf,oldRr;
    private long startNs,lastProgressNs,arrivalNs;
    private enum Stage { IDLE, DRIVE, PARK, STOPPED }
    private Stage stage=Stage.IDLE;

    RudongLineAuto(double x0,double y0,double x1,double y1,double startDeg,
                   boolean reverseTangent,long waitMs) {
        this.x0=x0; this.y0=y0; this.x1=x1; this.y1=y1; this.waitMs=waitMs;
        startHeading=Math.toRadians(startDeg);
        targetHeading=reverseTangent ? wrap(Math.atan2(y1-y0,x1-x0)+Math.PI) : startHeading;
    }
    private static double clip(double v,double max) { return Math.max(-max,Math.min(max,v)); }
    private static double wrap(double a) { return Math.atan2(Math.sin(a),Math.cos(a)); }
    private long timeMs() { return (System.nanoTime()-startNs)/1000000L; }
    private static void configureDrive(DcMotor m,boolean reversed) {
        m.setPower(0);
        m.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override public void init() {
        ParkPose.clear();
        if (!RobotConfig.CONFIG_VERIFIED || !RobotConfig.PINPOINT_FIELD_VERIFIED ||
                !(RobotConfig.TICKS_PER_INCH>0 && RobotConfig.LATERAL_MULTIPLIER>0) ||
                !Double.isFinite(RobotConfig.TICKS_PER_INCH) || !Double.isFinite(RobotConfig.LATERAL_MULTIPLIER))
            throw new IllegalStateException("Verify drive calibration and Pinpoint field frame first");
        recorder=new ParkRecorder(hardwareMap.get(GoBildaPinpointDriver.class,RobotConfig.PINPOINT));
        lf=hardwareMap.get(DcMotor.class,RobotConfig.LEFT_FRONT);
        lr=hardwareMap.get(DcMotor.class,RobotConfig.LEFT_REAR);
        rf=hardwareMap.get(DcMotor.class,RobotConfig.RIGHT_FRONT);
        rr=hardwareMap.get(DcMotor.class,RobotConfig.RIGHT_REAR);
        DcMotor[] drive={lf,lr,rf,rr};
        for(int i=0;i<4;i++) for(int j=0;j<i;j++) {
            if(drive[i].getController()==drive[j].getController() && drive[i].getPortNumber()==drive[j].getPortNumber())
                throw new IllegalStateException("Duplicate drive port");
        }
        configureDrive(lf,RobotConfig.REVERSE_LF); configureDrive(lr,RobotConfig.REVERSE_LR);
        configureDrive(rf,RobotConfig.REVERSE_RF); configureDrive(rr,RobotConfig.REVERSE_RR);
        imu=hardwareMap.get(IMU.class,RobotConfig.IMU);
        // IMPORTANT: replace these with actual Control Hub mounting orientation.
        if (!imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)))) throw new IllegalStateException("IMU init failed");
        stage=Stage.IDLE;
    }
    @Override public void init_loop() {
        telemetry.addData("Start X/Y in, deg","%.2f %.2f %.1f",x0,y0,Math.toDegrees(startHeading));
        ParkPose p=recorder.read();
        if(p==null) telemetry.addLine("Pinpoint NOT READY");
        else telemetry.addData("Pinpoint in, deg","%.2f %.2f %.1f",p.xIn,p.yIn,p.headingDeg);
        telemetry.update();
    }
    @Override public void start() {
        if(recorder.read()==null) { stop(); throw new IllegalStateException("Pinpoint not ready"); }
        px=x0; py=y0; imu.resetYaw(); lastHeading=heading=startHeading;
        oldLf=lf.getCurrentPosition(); oldLr=lr.getCurrentPosition();
        oldRf=rf.getCurrentPosition(); oldRr=rr.getCurrentPosition();
        bestError=Math.hypot(x1-x0,y1-y0);
        startNs=lastProgressNs=System.nanoTime(); stage=Stage.DRIVE;
    }
    private void updateLocalization() {
        int a=lf.getCurrentPosition(),b=lr.getCurrentPosition(),c=rf.getCurrentPosition(),d=rr.getCurrentPosition();
        double da=(a-oldLf)/RobotConfig.TICKS_PER_INCH, db=(b-oldLr)/RobotConfig.TICKS_PER_INCH;
        double dc=(c-oldRf)/RobotConfig.TICKS_PER_INCH, dd=(d-oldRr)/RobotConfig.TICKS_PER_INCH;
        oldLf=a;oldLr=b;oldRf=c;oldRr=d;
        heading=wrap(startHeading+imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
        if (!Double.isFinite(heading)) { stop(); throw new IllegalStateException("Invalid IMU yaw"); }
        double mid=lastHeading+wrap(heading-lastHeading)/2.0; lastHeading=heading;
        double forward=(da+db+dc+dd)/4.0;
        double left=(-da+db+dc-dd)/4.0*RobotConfig.LATERAL_MULTIPLIER;
        px+=forward*Math.cos(mid)-left*Math.sin(mid);
        py+=forward*Math.sin(mid)+left*Math.cos(mid);
    }
    private void wheels(double forward,double left,double ccw) {
        double a=forward-left-ccw,b=forward+left-ccw,c=forward+left+ccw,d=forward-left+ccw;
        double scale=Math.max(1,Math.max(Math.max(Math.abs(a),Math.abs(b)),Math.max(Math.abs(c),Math.abs(d))));
        lf.setPower(a/scale); lr.setPower(b/scale); rf.setPower(c/scale); rr.setPower(d/scale);
    }

    @Override public void loop() {
        if(stage==Stage.STOPPED || stage==Stage.IDLE) return;
        try {
            if(timeMs()>=AutoLogic.MATCH_MS) { stop(); return; }
            if(stage==Stage.DRIVE) {
                updateLocalization();
                double dx=x1-px, dy=y1-py, error=Math.hypot(dx,dy);
                double turn=wrap(targetHeading-heading);
                long now=System.nanoTime();
                if(error<=Math.min(0.75,RobotConfig.POSITION_TOLERANCE_IN) &&
                        Math.abs(turn)<=RobotConfig.HEADING_TOLERANCE_RAD) {
                    wheels(0,0,0); arrivalNs=System.nanoTime(); stage=Stage.PARK;
                } else {
                    if(error<bestError-0.15) { bestError=error; lastProgressNs=now; }
                    if(now-lastProgressNs>=1500000000L || timeMs()>=AutoLogic.MATCH_MS) {
                        stop(); telemetry.addLine("No progress or timeout; no handoff"); telemetry.update(); return;
                    }
                    double c=Math.cos(heading), s=Math.sin(heading);
                    double gain=Math.min(RobotConfig.POSITION_KP,RobotConfig.DRIVE_MAX/Math.max(error,1e-6));
                    wheels((dx*c+dy*s)*gain,(-dx*s+dy*c)*gain,clip(turn*RobotConfig.HEADING_KP,RobotConfig.TURN_MAX));
                    telemetry.addData("Remaining (in)","%.2f",error);
                }
            }
            if(stage==Stage.PARK) {
                if((System.nanoTime()-arrivalNs)/1000000L>=waitMs) {
                    recorder.poll(startNs);
                    telemetry.addData("Pinpoint",recorder.status);
                } else telemetry.addLine("Path 1: waiting 500 ms");
            }
            telemetry.update();
        } catch(RuntimeException e) { stop(); throw e; }
    }
    @Override public void stop() {
        stage=Stage.STOPPED;
        if(lf!=null) lf.setPower(0);
        if(lr!=null) lr.setPower(0);
        if(rf!=null) rf.setPower(0);
        if(rr!=null) rr.setPower(0);
    }
}
