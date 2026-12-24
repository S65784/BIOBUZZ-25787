package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * 小球 Shooter："smallshooter"。
 *
 * <p>和原手动程序一致：RUN_USING_ENCODER，目标 RPM 通过 setVelocity 换算成 ticks/s。
 */
public class SmallShooterSubsystem {
    private final DcMotorEx smallShooter;

    private double targetRPM = RobotConstants.SMALL_RPM_INIT;

    public SmallShooterSubsystem(HardwareMap hw) {
        smallShooter = hw.get(DcMotorEx.class, "smallshooter");
        smallShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        smallShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        smallShooter.setDirection(DcMotor.Direction.FORWARD);
    }

    /** 每个循环调用一次。 */
    public void update() {
        double ticksPerSec = targetRPM * RobotConstants.TICKS_PER_REV / 60.0;
        smallShooter.setVelocity(ticksPerSec);
    }

    public void adjustRpm(double delta) {
        targetRPM = clamp(targetRPM + delta,
                RobotConstants.SMALL_MIN_RPM, RobotConstants.SMALL_MAX_RPM);
    }

    public void setTargetRpm(double rpm) {
        targetRPM = clamp(rpm,
                RobotConstants.SMALL_MIN_RPM, RobotConstants.SMALL_MAX_RPM);
    }

    public double getTargetRpm() {
        return targetRPM;
    }

    public double getActualRpm() {
        return smallShooter.getVelocity() * 60.0 / RobotConstants.TICKS_PER_REV;
    }

    public boolean isReady() {
        return targetRPM > 1.0
                && Math.abs(targetRPM - getActualRpm())
                <= RobotConstants.SMALL_RPM_READY_TOLERANCE;
    }

    public void stop() {
        targetRPM = 0.0;
        smallShooter.setPower(0.0);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
