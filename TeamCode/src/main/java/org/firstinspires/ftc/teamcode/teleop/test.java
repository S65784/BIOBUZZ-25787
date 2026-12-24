package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.common.Edge;

/**
 * 新车手动程序 "go2"。
 *
 * <pre>
 * gamepad1:
 *   RT 吸球 / LT 反转 / RB 大球发射 / LB 小球发射
 *   A  铲子开/关
 *   Y  锁头/回自瞄 切换
 *   guide 切换自瞄/手动
 *   back(Share) 重置 Pinpoint 到 (59.37, 37.48, 90°)
 *   START 重置底盘 Yaw
 *
 * gamepad2:
 *   云台微调：pinY < 72 用 ABXY，pinY >= 72 用方向键，每次 1°
 *   LB/RB：大球 RPM -50/+50
 *   LT/RT：小球 RPM -50/+50
 * </pre>
 */
@TeleOp(name = "testAndroid")
public class test extends OpMode {
    private Robot bot;

    private final Edge startEdge = new Edge();
    private final Edge backEdge = new Edge();
    private final Edge guideEdge = new Edge();
    private final Edge triangleEdge = new Edge();
    private final Edge aEdge = new Edge();

    private final Edge g2AEdge = new Edge();
    private final Edge g2BEdge = new Edge();
    private final Edge g2XEdge = new Edge();
    private final Edge g2YEdge = new Edge();
    private final Edge g2LeftEdge = new Edge();
    private final Edge g2UpEdge = new Edge();
    private final Edge g2DownEdge = new Edge();
    private final Edge g2RightEdge = new Edge();
    private final Edge g2LbEdge = new Edge();
    private final Edge g2RbEdge = new Edge();
    private final Edge g2LtEdge = new Edge();
    private final Edge g2RtEdge = new Edge();

    @Override
    public void init() {
        bot = new Robot(hardwareMap);


        telemetry.addLine("back(Share) 重置 Pinpoint");
        telemetry.addLine(bot.pinpoint.isReady() ? "Pinpoint: 已启用" : "Pinpoint: 未找到");
        telemetry.update();
    }

//    @Override
//    public void start() {
//        bot.start();
//    }

    @Override
    public void loop() {
        // 0. Pinpoint + 两个 Shooter
        //bot.updateSensorsAndShooters();

        // back(Share)：先重置 Pinpoint，下面读到的就是重置后的坐标
        if (backEdge.rose(gamepad1.back)) {
//            bot.pinpoint.resetPose();
            bot.pinpoint.setPose(72, 72, 90);
            //setPose
        }


        double pinX = bot.pinpoint.getX();
        double pinY = bot.pinpoint.getY();
        double pinHeadingDeg = bot.pinpoint.getHeadingDeg();
        boolean poseValid = bot.pinpoint.isPoseValid();
        boolean lowHalf = pinY < RobotConstants.AIM_SWITCH_Y;

        // 2. START：重置底盘无头方向
        if (startEdge.rose(gamepad1.start)) {
            bot.drive.resetYaw();
        }

        // 3. 无头底盘
        bot.drive.driveFieldCentric(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x);

        // 10. 遥测
        telemetry.addData("Pinpoint",
                bot.pinpoint.isReady() ? bot.pinpoint.getStatus() : "未配置");
        telemetry.addData("X/Y/Heading", "%.2f / %.2f / %.1f°",
                pinX, pinY, pinHeadingDeg);

        telemetry.addData("瞄点", "(%.0f, %.0f)",
                bot.gimbal.getTargetX(), bot.gimbal.getTargetY());

        telemetry.update();
    }
}
