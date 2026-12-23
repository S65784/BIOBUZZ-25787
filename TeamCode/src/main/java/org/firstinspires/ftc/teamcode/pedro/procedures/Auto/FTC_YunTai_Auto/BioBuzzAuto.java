package org.firstinspires.ftc.teamcode.pedro.procedures.Auto.FTC_YunTai_Auto;


import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/** Reference autonomous. Disabled until the configuration and route are validated. */

@Autonomous(name="Auto Solo", group="BioBuzz")
public final class BioBuzzAuto extends OpMode implements AutoLogic.IO {
    private DcMotor lf,lr,rf,rr,shooter,largeA,largeB,shovelA,shovelB;
    private DcMotorEx intake;
    private ShooterSubsystem flywheel;
    private IMU imu;
    private AutoLogic logic;
    private ParkRecorder recorder;
    private boolean parked;
    private long startNs, liftStartNs, liftDurationMs;
    private boolean lifting, pathActive;
    private int pathNumber;
    private double px,py,heading,lastHeading,pathT;
    private int oldLf,oldLr,oldRf,oldRr;
    private long progressNs;
    private double lastProgress;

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
        parked=false;
        if (!RobotConfig.PINPOINT_FIELD_VERIFIED) throw new IllegalStateException("Verify Pinpoint field frame first");
        recorder=new ParkRecorder(hardwareMap.get(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.class,RobotConfig.PINPOINT));
        if (!RobotConfig.CONFIG_VERIFIED || RobotConfig.TICKS_PER_INCH<=0 ||
                RobotConfig.LATERAL_MULTIPLIER<=0 || RobotConfig.LIFT_DOWN_MS<=0 ||
                RobotConfig.LIFT_UP_MS<=0 || RobotConfig.LIFT_A_DOWN==0 || RobotConfig.LIFT_B_DOWN==0) {
            throw new IllegalStateException("Robot calibration incomplete: read README and RobotConfig; do not enable until verified");
        }
        if (!RobotConfig.SMALL_SHOOTER.equals(Config.text(Config.SHOOTER_SMALL_MOTOR)) ||
                !RobotConfig.LARGE_SHOOTER_A.equals(Config.text(Config.SHOOTER_BIG_MOTOR_A)) ||
                !RobotConfig.LARGE_SHOOTER_B.equals(Config.text(Config.SHOOTER_BIG_MOTOR_B)) ||
                !RobotConfig.INTAKE.equals(Config.text(Config.INTAKE_MOTOR))) {
            throw new IllegalStateException("RobotConfig motor names must match Guangzhou1 Config.java");
        }
        if (!(Config.number(Config.SHOOTER_SMALL_TICKS_PER_REV)>0) ||
                !(Config.number(Config.SHOOTER_SMALL_TARGET_RPM)>0)) {
            throw new IllegalStateException("Small flywheel encoder and target RPM must be configured");
        }
        AutoPortCheck.verify(hardwareMap);
        lf=hardwareMap.get(DcMotor.class,RobotConfig.LEFT_FRONT);
        lr=hardwareMap.get(DcMotor.class,RobotConfig.LEFT_REAR);
        rf=hardwareMap.get(DcMotor.class,RobotConfig.RIGHT_FRONT);
        rr=hardwareMap.get(DcMotor.class,RobotConfig.RIGHT_REAR);
        intake=hardwareMap.get(DcMotorEx.class,RobotConfig.INTAKE);
        shooter=hardwareMap.get(DcMotor.class,RobotConfig.SMALL_SHOOTER);
        largeA=hardwareMap.get(DcMotor.class,RobotConfig.LARGE_SHOOTER_A);
        largeB=hardwareMap.get(DcMotor.class,RobotConfig.LARGE_SHOOTER_B);
        shovelA=hardwareMap.get(DcMotor.class,RobotConfig.SHOVEL_A);
        shovelB=hardwareMap.get(DcMotor.class,RobotConfig.SHOVEL_B);
        DcMotor[] all={lf,lr,rf,rr,intake,shooter,largeA,largeB,shovelA,shovelB};
        for (int i=0;i<all.length;i++) for (int j=i+1;j<all.length;j++)
            if (all[i]==all[j] || (all[i].getController()==all[j].getController() &&
                    all[i].getPortNumber()==all[j].getPortNumber())) throw new IllegalStateException("Every motor must have a distinct hardware port");
        configureDrive(lf,RobotConfig.REVERSE_LF); configureDrive(lr,RobotConfig.REVERSE_LR);
        configureDrive(rf,RobotConfig.REVERSE_RF); configureDrive(rr,RobotConfig.REVERSE_RR);
        for (DcMotor m:new DcMotor[]{shovelA,shovelB}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); m.setPower(0);
        }
        Config.configure(intake,Config.INTAKE_DIRECTION,Config.INTAKE_ZERO_POWER_BEHAVIOR,
                DcMotor.ZeroPowerBehavior.BRAKE);
        // The existing team subsystem owns all three shooter motors; BIG stays at zero target.
        flywheel=new ShooterSubsystem(hardwareMap);
        flywheel.setRunning(ShooterSubsystem.Channel.BIG,false);
        imu=hardwareMap.get(IMU.class,RobotConfig.IMU);
        // IMPORTANT: replace these with actual Control Hub mounting orientation.
        if (!imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)))) throw new IllegalStateException("IMU init failed");
        px=Route.START.x; py=Route.START.y; heading=Route.START_HEADING_RAD;
        oldLf=lf.getCurrentPosition(); oldLr=lr.getCurrentPosition();
        oldRf=rf.getCurrentPosition(); oldRr=rr.getCurrentPosition();
        logic=new AutoLogic(this);
        telemetry.addLine("Reference auto: verify route, encoders, directions, IMU and lift before use.");
        telemetry.update();
    }
    @Override public void init_loop() {
        ParkPose p=recorder.read();
        if (p==null) telemetry.addLine("Pinpoint NOT READY");
        else telemetry.addData("Verify field X Y in / deg", "%.2f %.2f %.1f",p.xIn,p.yIn,p.headingDeg);
        telemetry.update();
    }
    @Override public void start() {
        if (recorder.read()==null) { stopAll(); throw new IllegalStateException("Pinpoint not ready"); }
        imu.resetYaw(); lastHeading=Route.START_HEADING_RAD; heading=lastHeading;
        // Reset encoder snapshots at START, not INIT.
        oldLf=lf.getCurrentPosition(); oldLr=lr.getCurrentPosition();
        oldRf=rf.getCurrentPosition(); oldRr=rr.getCurrentPosition();
        startNs=System.nanoTime(); logic.start(0);
    }
    private void updateLocalization() {
        int a=lf.getCurrentPosition(),b=lr.getCurrentPosition(),c=rf.getCurrentPosition(),d=rr.getCurrentPosition();
        double da=(a-oldLf)/RobotConfig.TICKS_PER_INCH, db=(b-oldLr)/RobotConfig.TICKS_PER_INCH;
        double dc=(c-oldRf)/RobotConfig.TICKS_PER_INCH, dd=(d-oldRr)/RobotConfig.TICKS_PER_INCH;
        oldLf=a;oldLr=b;oldRf=c;oldRr=d;
        heading=wrap(Route.START_HEADING_RAD+imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
        if (!Double.isFinite(heading)) { stopAll(); throw new IllegalStateException("Invalid IMU yaw"); }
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
    private void follow() {
        if (!pathActive) return;
        Route.Path p=Route.PATHS[pathNumber];
        // Local nearest-point search avoids jumping across intersections of a curve.
        double best=pathT, bestD=Double.POSITIVE_INFINITY;
        for (int i=0;i<=20;i++) {
            double t=Math.min(1.0,pathT+i*0.004); Route.Point q=p.at(t);
            double dist=Math.hypot(q.x-px,q.y-py);
            if (dist<bestD) { bestD=dist; best=t; }
        }
        pathT=best;
        if (pathT>lastProgress+0.005) { lastProgress=pathT; progressNs=System.nanoTime(); }
        Route.Point end=p.at(1);
        double endHeading=p.headingRad(1);
        if (Math.hypot(end.x-px,end.y-py)<=RobotConfig.POSITION_TOLERANCE_IN &&
                Math.abs(wrap(endHeading-heading))<=RobotConfig.HEADING_TOLERANCE_RAD && pathT>=0.94) {
            pathActive=false; wheels(0,0,0); return;
        }
        double targetT=Math.min(1,pathT+0.055); Route.Point target=p.at(targetT);
        double dx=target.x-px,dy=target.y-py;
        double forward=clip((dx*Math.cos(heading)+dy*Math.sin(heading))*RobotConfig.POSITION_KP,RobotConfig.DRIVE_MAX);
        double left=clip((-dx*Math.sin(heading)+dy*Math.cos(heading))*RobotConfig.POSITION_KP,RobotConfig.DRIVE_MAX);
        double turn=clip(wrap(p.headingRad(targetT)-heading)*RobotConfig.HEADING_KP,RobotConfig.TURN_MAX);
        wheels(forward,left,turn);
    }
    @Override public void loop() {
        if (timeMs()>=AutoLogic.MATCH_MS) { logic.update(timeMs()); return; }
        if (logic.state()==AutoLogic.State.DONE) {
            if (parked) {
                recorder.poll(startNs);
                telemetry.addData("Pinpoint",recorder.status); telemetry.update();
            }
            return;
        }
        updateLocalization();
        if (lifting && (System.nanoTime()-liftStartNs)/1000000L>=liftDurationMs) {
            shovelA.setPower(0);shovelB.setPower(0);lifting=false;
        }
        follow();
        long now=timeMs();
        boolean arrived=logic.state()==AutoLogic.State.PATH6 && !pathActive && now<AutoLogic.MATCH_MS;
        logic.update(now);
        if (logic.state()==AutoLogic.State.DONE) { parked=arrived; return; }
        flywheel.update();
        telemetry.addData("small shooter RPM target / actual", "%.0f / %.0f",
                flywheel.targetRpm(ShooterSubsystem.Channel.SMALL),flywheel.rpm(ShooterSubsystem.Channel.SMALL));
        telemetry.addData("small shooter output / at speed", "%.3f / %s",
                flywheel.output(ShooterSubsystem.Channel.SMALL),flywheel.atSpeed(ShooterSubsystem.Channel.SMALL));
        telemetry.addData("state",logic.state()); telemetry.addData("remaining ms",logic.remaining(timeMs()));
        telemetry.addData("budget threshold ms",logic.threshold()); telemetry.addData("emergency",logic.emergency());
        telemetry.addData("path / t", "%d / %.3f",pathNumber,pathT);
        telemetry.addData("pose in / deg", "%.1f, %.1f, %.1f",px,py,Math.toDegrees(heading));
        if (pathActive && (System.nanoTime()-progressNs)>1500000000L)
            telemetry.addLine("Path progress stalled: still attempting current path; inspect robot.");
        telemetry.update();
    }
    @Override public void startPath(int number) {
        pathNumber=number;pathT=0;lastProgress=0;progressNs=System.nanoTime();pathActive=true;
    }
    @Override public boolean pathFinished() { return !pathActive; }
    @Override public void driveForward(double power) { pathActive=false;wheels(power,0,0); }
    @Override public void stopDrive() { pathActive=false;wheels(0,0,0); }
    @Override public void setIntake(boolean on) { intake.setPower(on ? Config.number(Config.INTAKE_POWER,0.8) : 0); }
    @Override public void setShooter(boolean on) { flywheel.setRunning(ShooterSubsystem.Channel.SMALL,on); }
    @Override public void startLift(boolean up) {
        double sign=up ? -1 : 1; shovelA.setPower(sign*RobotConfig.LIFT_A_DOWN);
        shovelB.setPower(sign*RobotConfig.LIFT_B_DOWN);
        liftDurationMs=up ? RobotConfig.LIFT_UP_MS : RobotConfig.LIFT_DOWN_MS;
        liftStartNs=System.nanoTime();lifting=true;
    }
    @Override public boolean liftFinished() { return !lifting; }
    @Override public void stopAll() {
        pathActive=false;lifting=false;
        if(lf!=null)lf.setPower(0);if(lr!=null)lr.setPower(0);
        if(rf!=null)rf.setPower(0);if(rr!=null)rr.setPower(0);
        if(intake!=null)intake.setPower(0);
        if (flywheel!=null) flywheel.stop();
        else {
            if (shooter!=null) shooter.setPower(0);
            if (largeA!=null) largeA.setPower(0); if (largeB!=null) largeB.setPower(0);
        }
        if (shovelA!=null) shovelA.setPower(0); if (shovelB!=null) shovelB.setPower(0);
    }
    @Override public void stop() { parked=false; stopAll(); }
}
