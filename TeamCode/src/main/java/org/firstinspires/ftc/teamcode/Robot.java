package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.BigShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GimbalSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShovelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SmallShooterSubsystem;

/**
 * 新车的全部子系统入口。
 *
 * <pre>
 * Robot bot = new Robot(hardwareMap);   // 只获取硬件，舵机不动
 * bot.start();                          // START：IMU/舵机/滤镜复位
 * bot.updateSensorsAndShooters();       // 每个循环：Pinpoint + 两个 Shooter
 * </pre>
 */
public class Robot {
    public final DriveSubsystem drive;
    public final PinpointSubsystem pinpoint;
    public final BigShooterSubsystem bigShooter;
    public final SmallShooterSubsystem smallShooter;
    public final GimbalSubsystem gimbal;
    public final ShovelSubsystem shovel;
    public final IntakeSubsystem intake;

    public Robot(HardwareMap hw) {
        drive = new DriveSubsystem(hw);
        pinpoint = new PinpointSubsystem(hw);
        bigShooter = new BigShooterSubsystem(hw);
        smallShooter = new SmallShooterSubsystem(hw);
        gimbal = new GimbalSubsystem(hw);
        shovel = new ShovelSubsystem(hw);
        intake = new IntakeSubsystem(hw);
    }

    /** START：底盘 Yaw、云台、铲子、Blocker、大球速度滤波复位。 */
    public void start() {
        drive.resetYaw();
        gimbal.startPosition();
        shovel.startPosition();
        intake.startPosition();
        bigShooter.start();
    }

    /** Pinpoint + 大球 PID + 小球 setVelocity。 */
    public void updateSensorsAndShooters() {
        pinpoint.update();
        bigShooter.update();
        smallShooter.update();
    }

    /** 当前场地坐标是否有效。 */
    public boolean hasPose() {
        return pinpoint.isPoseValid();
    }
}
