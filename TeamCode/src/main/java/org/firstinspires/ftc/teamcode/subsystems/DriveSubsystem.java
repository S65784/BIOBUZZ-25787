package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * 无头底盘：IMU 只用来把手柄的“场地前后左右”转成车体方向。
 * 电机方向、IMU 安装方向与新车手动程序一致。
 */
public class DriveSubsystem {
    private final DcMotorEx lf, lb, rf, rb;
    private final IMU imu;

    public DriveSubsystem(HardwareMap hw) {
        lf = hw.get(DcMotorEx.class, "lf");
        lb = hw.get(DcMotorEx.class, "lb");
        rf = hw.get(DcMotorEx.class, "rf");
        rb = hw.get(DcMotorEx.class, "rb");
        for (DcMotorEx m : new DcMotorEx[]{lf, lb, rf, rb}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        lf.setDirection(RobotConstants.LEFT_FRONT_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        lb.setDirection(RobotConstants.LEFT_BACK_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        rf.setDirection(RobotConstants.RIGHT_FRONT_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        rb.setDirection(RobotConstants.RIGHT_BACK_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        imu = hw.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        imu.resetYaw();
    }

    /** START：让当前车头方向成为场地前方。 */
    public void resetYaw() {
        imu.resetYaw();
    }

    public double getYawRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    /**
     * 场地坐标系手柄输入。参数范围 -1..1，内部做死区和四轮归一化。
     *
     * @param drive  手柄前后（-left_stick_y）
     * @param strafe 手柄左右（left_stick_x）
     * @param turn   手柄旋转（right_stick_x）
     */
    public void driveFieldCentric(double drive, double strafe, double turn) {
        drive = deadzone(drive);
        strafe = deadzone(strafe);
        turn = deadzone(turn);

        double yaw = getYawRadians();
        double cos = Math.cos(yaw);
        double sin = Math.sin(yaw);

        double strafeRobot = strafe * cos + drive * sin;
        double driveRobot = -strafe * sin + drive * cos;

        double fl = driveRobot + strafeRobot + turn;
        double fr = driveRobot - strafeRobot - turn;
        double bl = driveRobot - strafeRobot + turn;
        double br = driveRobot + strafeRobot - turn;

        double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br)));
        if (max > 1.0) {
            fl /= max;
            fr /= max;
            bl /= max;
            br /= max;
        }

        lf.setPower(fl);
        lb.setPower(bl);
        rf.setPower(fr);
        rb.setPower(br);
    }

    public void stop() {
        lf.setPower(0.0);
        lb.setPower(0.0);
        rf.setPower(0.0);
        rb.setPower(0.0);
    }

    private static double deadzone(double v) {
        return Math.abs(v) < RobotConstants.STICK_DEADZONE ? 0.0 : v;
    }
}
