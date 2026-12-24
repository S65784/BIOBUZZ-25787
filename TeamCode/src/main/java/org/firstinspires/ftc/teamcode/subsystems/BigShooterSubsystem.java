package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * 大球双电机 Shooter："bigshooter1" + "bigshooter2"。
 *
 * <p>速度环与原手动程序一致：读取 bigshooter2 的编码器速度，低通滤波后用
 * kF * 目标 + kP * 误差 计算功率。
 */
public class BigShooterSubsystem {
    private final DcMotorEx bigShooter1, bigShooter2;

    private double targetRPM = RobotConstants.BIG_RPM_INIT;
    private double filteredRPM = 0.0;

    public BigShooterSubsystem(HardwareMap hw) {
        bigShooter1 = hw.get(DcMotorEx.class, "bigshooter1");
        bigShooter2 = hw.get(DcMotorEx.class, "bigshooter2");
        bigShooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bigShooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bigShooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        bigShooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        bigShooter1.setDirection(DcMotor.Direction.FORWARD);
        bigShooter2.setDirection(DcMotor.Direction.REVERSE);
    }

    /** START：清空速度滤波。 */
    public void start() {
        filteredRPM = 0.0;
    }

    /** 速度环，每个循环调用一次。 */
    public void update() {
        double rawRPM = -RobotConstants.BIG_VELOCITY_SIGN
                * bigShooter2.getVelocity()
                * 60.0 / RobotConstants.TICKS_PER_REV;
        filteredRPM += RobotConstants.BIG_RPM_FILTER_COEFF * (rawRPM - filteredRPM);

        double error = targetRPM - filteredRPM;
        double power = clamp(
                RobotConstants.BIG_KF * targetRPM + RobotConstants.BIG_KP * error,
                RobotConstants.BIG_MIN_POWER,
                RobotConstants.BIG_MAX_POWER);
        bigShooter1.setPower(-power);
        bigShooter2.setPower(power);
    }

    /** 调速，结果限制在 BIG_MIN_RPM..BIG_MAX_RPM。 */
    public void adjustRpm(double delta) {
        targetRPM = clamp(targetRPM + delta,
                RobotConstants.BIG_MIN_RPM, RobotConstants.BIG_MAX_RPM);
    }

    public void setTargetRpm(double rpm) {
        targetRPM = clamp(rpm,
                RobotConstants.BIG_MIN_RPM, RobotConstants.BIG_MAX_RPM);
    }

    public double getTargetRpm() {
        return targetRPM;
    }

    public double getFilteredRpm() {
        return filteredRPM;
    }

    /** 滤波后的速度是否在目标附近（自动等待飞轮加速用）。 */
    public boolean isReady() {
        return targetRPM > 1.0
                && Math.abs(targetRPM - filteredRPM)
                <= RobotConstants.BIG_RPM_READY_TOLERANCE;
    }

    public void stop() {
        targetRPM = 0.0;
        bigShooter1.setPower(0.0);
        bigShooter2.setPower(0.0);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
