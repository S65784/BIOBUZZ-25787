package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.ResetPoint;
import org.firstinspires.ftc.teamcode.common.Edge;
import org.firstinspires.ftc.teamcode.calibration.DistanceRpm;

/**
 * 新车手动程序 "go"。
 *
 * <pre>
 * gamepad1:
 *   RT 吸球 / LT 反转 / RB 大球发射 / LB 小球发射
 *   A  铲子开/关
 *   Y  锁头/回自瞄 切换
 *   guide 切换自瞄/手动
 *   back(Share) 将 Pinpoint 校正到最近的已测点
 *   START 底盘 Yaw 和 Pinpoint Heading 同时归零，保留 X/Y
 *
 * gamepad2:
 *   INIT 左右选格心，运行时 L3 切换自动/手动转速
 *   云台微调：低 Y 用 ABXY，高 Y 用方向键，每次 1°，按住 R3 时每次 0.1°
 *   LB/RB：大球 RPM -50/+50
 *   LT/RT：小球 RPM -50/+50
 * </pre>
 */
@TeleOp(name = "go")
public class go extends OpMode {
    private Robot bot;
    private DistanceRpm big, small;
    private boolean autoRpm;
    private int startIndex;
    private boolean setTile;
    private final Edge rpmSwitch = new Edge();
    private final Edge prevTile = new Edge(), nextTile = new Edge();
    private String lastReset = "尚未按下";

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
        big = new DistanceRpm(true, RobotConstants.TILE_RPM);
        small = new DistanceRpm(false, RobotConstants.TILE_RPM);
        autoRpm = big.ready() || small.ready();
        startIndex = 0;

        telemetry.addLine("初始化完成（舵机未动作）");
        telemetry.addLine("RT 吸球 / LT 反转 / RB 大球发射 / LB 小球发射");
        telemetry.addLine("A 铲子开/关");
        telemetry.addLine("Y 锁头/回自瞄");
        telemetry.addLine("guide 切换自瞄/手动");
        telemetry.addLine("back(Share) 校正 Pinpoint 到最近的已测点");
        telemetry.addLine("START 底盘 Yaw 和 Pinpoint Heading 归零");
        telemetry.addLine("gamepad2 云台微调和 RPM 微调");
        telemetry.addLine(bot.pinpoint.isReady() ? "Pinpoint: 已启用" : "Pinpoint: 未找到");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        int count = RobotConstants.TILE_RPM.length + 1;
        if (prevTile.rose(gamepad2.dpad_left)) startIndex = (startIndex + count - 1) % count;
        if (nextTile.rose(gamepad2.dpad_right)) startIndex = (startIndex + 1) % count;
        telemetry.addLine("G2 ←/→ 选起点，格心车头朝 +X。启动后 G2 L3 切换转速模式");
        if (startIndex == 0) {
            telemetry.addData("默认起点", "%.1f, %.1f, %.1f°", RobotConstants.START_X_IN,
                    RobotConstants.START_Y_IN, RobotConstants.START_HEADING_DEG);
        } else {
            int id = RobotConstants.TILE_RPM[startIndex - 1][0];
            telemetry.addData("格心", "%d  X %.0f Y %.0f  0°", id,
                    DistanceRpm.tileX(id), DistanceRpm.tileY(id));
        }
        telemetry.addData("大球实测范围", big.coverage());
        telemetry.addData("小球实测范围", small.coverage());
        telemetry.addData("轴偏移 mm (前,右)", "大 (%+.1f,%+.1f) 小 (%+.1f,%+.1f)",
                RobotConstants.BIG_FORWARD_MM, RobotConstants.BIG_RIGHT_MM,
                RobotConstants.SMALL_FORWARD_MM, RobotConstants.SMALL_RIGHT_MM);
        telemetry.addLine("G2 按住 R3 微调 0.1°，松开微调 1°");
        telemetry.addData("Pinpoint", bot.pinpoint.isReady() ? "已启用" : "未配置");
        telemetry.update();
    }

    @Override
    public void start() {
        setTile = startIndex > 0;
        bot.start();
    }

    @Override
    public void loop() {
        // 0. Pinpoint 定位与可选格心起点
        bot.pinpoint.update();
        if (setTile && bot.pinpoint.isPoseValid()) {
            int id = RobotConstants.TILE_RPM[startIndex - 1][0];
            bot.pinpoint.setPose(DistanceRpm.tileX(id), DistanceRpm.tileY(id), 0);
            setTile = false;
            lastReset = "格心 " + id;
        }

        // 每次按下只校正一次，本轮自瞄和遥测立即使用新坐标。
        if (backEdge.rose(gamepad1.back)) {
            ResetPoint point = bot.pinpoint.resetToNearest();
            if (point != null) {
                lastReset = point.name;
            } else {
                lastReset = bot.pinpoint.isPoseValid() ? "未校正，未填写有效点位" : "未校正，定位无效";
            }
        }

        // 1. 遥测/控制共用的输入
        double rt = gamepad1.right_trigger;
        double lt = gamepad1.left_trigger;
        boolean sucking = rt > RobotConstants.TRIGGER_DEADZONE;
        boolean reversing = lt > RobotConstants.TRIGGER_DEADZONE;
        boolean bigFire = gamepad1.right_bumper;
        boolean smallFire = gamepad1.left_bumper;
        boolean firing = bigFire || smallFire;

        // 2. START：在读取自瞄和遥测用的朝向之前，将两套方向同时归零。
        if (startEdge.rose(gamepad1.start)) {
            bot.drive.resetYaw();
            bot.pinpoint.resetHeading();
        }

        double pinX = bot.pinpoint.getX();
        double pinY = bot.pinpoint.getY();
        double pinHeadingDeg = bot.pinpoint.getHeadingDeg();
        boolean poseValid = bot.pinpoint.isPoseValid();
        boolean lowHalf = bot.gimbal.selectTarget(pinY, poseValid);

        // 3. 无头底盘
        bot.drive.driveFieldCentric(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x);

        // 4. A：铲子开/关
        if (aEdge.rose(gamepad1.a)) {
            bot.shovel.toggle();
        }

        // 5. gamepad2 调速：LB/RB 大球，LT/RT 小球
        if (rpmSwitch.rose(gamepad2.left_stick_button) && (big.ready() || small.ready())) {
            autoRpm = !autoRpm;
            big.reset();
            small.reset();
        }
        double bigStep = 0, smallStep = 0;
        if (g2LbEdge.rose(gamepad2.left_bumper)) bigStep -= RobotConstants.BIG_RPM_STEP;
        if (g2RbEdge.rose(gamepad2.right_bumper)) bigStep += RobotConstants.BIG_RPM_STEP;
        if (g2LtEdge.rose(gamepad2.left_trigger > 0.5)) smallStep -= RobotConstants.SMALL_RPM_STEP;
        if (g2RtEdge.rose(gamepad2.right_trigger > 0.5)) smallStep += RobotConstants.SMALL_RPM_STEP;
        double goalY = bot.gimbal.getTargetY();
        bot.bigShooter.setTargetRpm(big.update(autoRpm, poseValid, pinX, pinY, pinHeadingDeg,
                goalY, bot.bigShooter.getTargetRpm(), bigStep));
        bot.smallShooter.setTargetRpm(small.update(autoRpm, poseValid, pinX, pinY, pinHeadingDeg,
                goalY, bot.smallShooter.getTargetRpm(), smallStep));
        bot.bigShooter.update();
        bot.smallShooter.update();

        // 6. guide 切换自瞄/手动；Y 锁头/回自瞄
        if (guideEdge.rose(gamepad1.guide)) {
            bot.gimbal.toggleAimMode();
        }
        if (triangleEdge.rose(gamepad1.y)) {
            bot.gimbal.toggleLock();
        }

        // 7. gamepad2 云台微调
        double step = gamepad2.right_stick_button ? 0.1 : 1.0;
        double deltaSmall = 0.0, deltaBig = 0.0;
        // 两组按键每轮都更新边沿，防止跨半场时把一直按住的键当作新的微调。
        if (g2AEdge.rose(gamepad2.a) && lowHalf) deltaSmall += step;
        if (g2XEdge.rose(gamepad2.x) && lowHalf) deltaSmall -= step;
        if (g2BEdge.rose(gamepad2.b) && lowHalf) deltaBig += step;
        if (g2YEdge.rose(gamepad2.y) && lowHalf) deltaBig -= step;
        if (g2LeftEdge.rose(gamepad2.dpad_left) && !lowHalf) deltaSmall -= step;
        if (g2DownEdge.rose(gamepad2.dpad_down) && !lowHalf) deltaSmall += step;
        if (g2UpEdge.rose(gamepad2.dpad_up) && !lowHalf) deltaBig -= step;
        if (g2RightEdge.rose(gamepad2.dpad_right) && !lowHalf) deltaBig += step;
        bot.gimbal.adjustGimbal(deltaSmall, deltaBig);

        // 8. 自瞄云台（锁头时保持并限幅当前角度）
        bot.gimbal.update(pinX, pinY, pinHeadingDeg, poseValid);

        // 9. 吸球 / 反转 / 发射
        bot.intake.update(sucking, lt, bigFire, smallFire);

        // 10. 遥测
        if (setTile) telemetry.addLine("等待定位写入格心，请勿移动车辆");
        telemetry.addData("大球", "%s %.2f 格 微调 %+.0f", big.status(autoRpm), big.tiles(), big.trim());
        telemetry.addData("小球", "%s %.2f 格 微调 %+.0f", small.status(autoRpm), small.tiles(), small.trim());
        telemetry.addData("Pinpoint",
                bot.pinpoint.isReady() ? bot.pinpoint.getStatus() : "未配置");
        telemetry.addData("X/Y/Heading", "%.2f / %.2f / %.1f°",
                pinX, pinY, pinHeadingDeg);
        telemetry.addData("上次 Back/Share", lastReset);
        telemetry.addData("模式",
                bot.gimbal.isAiming()
                        ? (poseValid ? "自瞄" : "自瞄(无定位)")
                        : "锁头");
        telemetry.addData("半场", lowHalf ? "低 Y" : "高 Y");

        telemetry.addData("瞄点", "(%.0f, %.0f)",
                bot.gimbal.getTargetX(), bot.gimbal.getTargetY());
        boolean aiming = bot.gimbal.isAiming() && poseValid;
        if (aiming) {
            telemetry.addData("车心看目标(车头为零)", "%+.2f° (逆时针为正)", bot.gimbal.getTargetRelativeDeg());
            telemetry.addData("几何角(车尾为零，顺时针为正)", "大 %+.2f° 小 %+.2f°",
                    bot.gimbal.getBigAimDeg(), bot.gimbal.getSmallAimDeg());
        }
        telemetry.addData("小球云台", "目标 %+.2f° 下发 %+.2f° (%.4f) %s%s",
                bot.gimbal.getSmallGimbalDeg(), bot.gimbal.getSmallCommandDeg(), bot.gimbal.getSmallPos(),
                aiming && !bot.gimbal.isSmallReachable() ? "限位 " : "",
                bot.gimbal.isSmallRamping() ? "追赶中" : "");
        telemetry.addData("大球云台", "下发 %+.2f° (%.4f) %s",
                bot.gimbal.getBigGimbalDeg(), bot.gimbal.getBigPos(),
                aiming && !bot.gimbal.isBigReachable() ? "限位" : "");

        telemetry.addData("铲子", "%s  cz2 %.3f",
                bot.shovel.isOpen()
                        ? "开(" + RobotConstants.SHOVEL_OPEN + ")"
                        : "关(" + RobotConstants.SHOVEL_CLOSED + ")",
                bot.shovel.getServo2Pos());

        telemetry.addData("微调 小/大 低半场", "%.1f° / %.1f°",
                bot.gimbal.getSmallTrimLow(), bot.gimbal.getBigTrimLow());
        telemetry.addData("微调 小/大 高半场", "%.1f° / %.1f°",
                bot.gimbal.getSmallTrimHigh(), bot.gimbal.getBigTrimHigh());

        telemetry.addData("大球 Shooter 目标/实际", "%.0f / %.0f RPM",
                bot.bigShooter.getTargetRpm(), bot.bigShooter.getFilteredRpm());
        telemetry.addData("小球 Shooter 目标/实际", "%.0f / %.0f RPM",
                bot.smallShooter.getTargetRpm(), bot.smallShooter.getActualRpm());

        telemetry.addData("RT / LT", "%.2f / %.2f", rt, lt);
        telemetry.addData("吸球 / 反转 / 发射",
                (sucking ? "是" : "否") + " / "
                        + (reversing ? "是" : "否") + " / "
                        + (firing ? "是" : "否"));
        telemetry.addData("Intake 功率", "%.2f", bot.intake.getIntakePower());
        telemetry.addData("bigblocker / smallblocker", "%.3f / %.3f",
                bot.intake.getBigBlockerServoPos(),
                bot.intake.getSmallBlockerServoPos());

        telemetry.update();
    }
}
