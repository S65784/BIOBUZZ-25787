package org.firstinspires.ftc.teamcode.pedro.procedures.BIOBUZZ_Pedro_Auto_Base.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShovelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SmallShooterSubsystem;

/** Six original Solo legs, using the uploaded team's Pedro and ball-path subsystems. */
@Disabled
@Autonomous(name = "Auto Solo", group = "BioBuzz")
public final class BioBuzzAuto extends PedroAutoBase implements AutoLogic.IO {
    static final double END_TOLERANCE_IN = 2.0;
    // Match the uploaded AutoPath's 1 s wait after opening. This is not servo feedback.
    private static final long SHOVEL_OPEN_SETTLE_MS = 1000;
    private final AutoLogic logic = new AutoLogic(this);
    private final Path[] paths = new Path[SoloRoute.PATHS.length];
    private IntakeSubsystem intake;
    private SmallShooterSubsystem smallShooter;
    private ShovelSubsystem shovel;
    private int activePath;
    private boolean intakeStarted, intakeOn, shooterOn, parked;
    private long openRequestedMs;

    @Override protected Pose routeStart() {
        return new Pose(SoloRoute.START.x, SoloRoute.START.y, SoloRoute.START_HEADING_RAD);
    }

    static Path buildPath(int leg) {
        SoloRoute.Path original = SoloRoute.PATHS[leg];
        Pose[] points = new Pose[original.points.length];
        for (int i = 0; i < points.length; i++) {
            points[i] = new Pose(original.points[i].x, original.points[i].y, 0.0);
        }
        Path geometry = points.length == 2 ? Paths.line(points[0], points[1]) : Paths.curve(points);
        // Preserve the original Bézier t heading, not Pedro's default arc-length fraction.
        // Solo's legacy reverse flag was not a tangent command.
        return geometry.heading(Interpolator.geometric((curve, t) -> original.headingRad(t)));
    }

    @Override protected void initMechanisms() {
        for (int i = 1; i < paths.length; i++) paths[i] = buildPath(i);
        intake = new IntakeSubsystem(hardwareMap);
        smallShooter = new SmallShooterSubsystem(hardwareMap);
        shovel = new ShovelSubsystem(hardwareMap);
        // Do not create the big shooter or either gimbal in this OpMode.
    }

    @Override protected void onAutoStart() {
        intakeStarted = true;
        intake.startPosition();
        shovel.startPosition();
        logic.start(elapsedMs());
        updateBallPath();
    }

    @Override protected void tick(long nowMs) {
        if (logic.state() == AutoLogic.State.DONE) {
            if (parked) pollPark(paths[6], END_TOLERANCE_IN);
        } else {
            if (activePath != 0 && atEndpoint(paths[activePath], END_TOLERANCE_IN)) stopDrive();
            boolean finishedLastLeg = logic.state() == AutoLogic.State.PATH6 && pathFinished();
            logic.update(nowMs);
            if (logic.state() == AutoLogic.State.DONE) {
                parked = finishedLastLeg;
                if (parked) pollPark(paths[6], END_TOLERANCE_IN);
            } else {
                updateBallPath();
            }
        }
        telemetry.addData("Auto Solo state", logic.state());
        telemetry.addData("Route budget remaining (ms)", logic.remaining(nowMs));
        telemetry.addData("Shortened sequence", logic.emergency());
        telemetry.addData("Small shooter RPM", "%.0f / %.0f",
                smallShooter.getActualRpm(), smallShooter.getTargetRpm());
    }

    private void updateBallPath() {
        if (shooterOn) smallShooter.update();
        else smallShooter.stop();
        boolean feedSmall = shooterOn && intakeOn;
        // The new intake gives collection priority. Request only one mode at a time.
        intake.update(intakeOn && !feedSmall, 0.0, false, feedSmall);
    }

    @Override public void startPath(int number) {
        follower.follow(paths[number]);
        activePath = number;
    }
    @Override public boolean pathFinished() { return activePath == 0; }
    @Override public void driveForward(double power) {
        activePath = 0;
        DrivePowers command = new DrivePowers(power, 0.0, 0.0);
        follower.manual(command);
        // Apply now so AutoLogic's 100 ms collection nudge starts in this tick.
        follower.drivetrain.drive(command, true);
    }
    @Override public void stopDrive() {
        activePath = 0;
        stopDriveNow();
    }
    @Override public void setIntake(boolean on) { intakeOn = on; }
    @Override public void setShooter(boolean on) {
        shooterOn = on;
        if (on) smallShooter.setTargetRpm(RobotConstants.SMALL_RPM_INIT);
    }
    @Override public void startLift(boolean up) {
        shovel.setOpen(!up);
        if (!up) openRequestedMs = elapsedMs();
    }
    @Override public boolean liftFinished() {
        return elapsedMs() - openRequestedMs >= SHOVEL_OPEN_SETTLE_MS;
    }
    @Override public void stopAll() {
        try { stopDrive(); }
        finally { stopMechanisms(); }
    }
    @Override protected void stopMechanisms() {
        intakeOn = shooterOn = false;
        try {
            if (smallShooter != null) smallShooter.stop();
        } finally {
            if (intakeStarted) {
                intakeStarted = false;
                intake.update(false, 0.0, false, false);
            }
        }
    }
}
