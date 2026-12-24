package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotConstants.ResetPoint;

/**
 * Pinpoint 定位（名称 "odo"）。
 *
 * <p>init 里重置并开始校准，设备 READY 后写入 RobotConstants 中的起点。
 * go 中按 Share/back 可将位置和朝向校正到最近的已测点。
 */
public class PinpointSubsystem {
    private final GoBildaPinpointDriver pinpoint;   // 没找到时为 null
    private final boolean ready;

    private boolean poseValid = false;
    private boolean needSetStartPos = true;

    private double x = 0.0, y = 0.0, headingDeg = 0.0;
    private String status = "N/A";

    public PinpointSubsystem(HardwareMap hw) {
        GoBildaPinpointDriver p = null;
        try {
            p = hw.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT_NAME);
            p.setOffsets(
                    RobotConstants.PINPOINT_X_OFFSET_MM,
                    RobotConstants.PINPOINT_Y_OFFSET_MM,
                    DistanceUnit.MM);
            p.setEncoderDirections(
                    RobotConstants.PINPOINT_X_ENCODER_REVERSED
                            ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                            : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    RobotConstants.PINPOINT_Y_ENCODER_REVERSED
                            ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                            : GoBildaPinpointDriver.EncoderDirection.FORWARD);
            p.resetPosAndIMU();
        } catch (Exception e) {
            p = null;
        }
        pinpoint = p;
        ready = p != null;
    }

    /** Pinpoint 硬件是否在 init 中找到。 */
    public boolean isReady() {
        return ready;
    }

    /** 每个循环调用一次：更新设备，READY 后先写入起点，再读取位置。 */
    public void update() {
        if (!ready) {
            poseValid = false;
            return;
        }

        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus deviceStatus = pinpoint.getDeviceStatus();
        status = deviceStatus.toString();

        if (deviceStatus != GoBildaPinpointDriver.DeviceStatus.READY) {
            poseValid = false;
            return;
        }

        if (needSetStartPos) {
            setPose(RobotConstants.START_X_IN, RobotConstants.START_Y_IN,
                    RobotConstants.START_HEADING_DEG);
            // 本轮驱动缓存还是写入前的读数，下一轮 update 再读。
            return;
        }

        Pose2D pose = pinpoint.getPosition();
        x = pose.getX(DistanceUnit.INCH);
        y = pose.getY(DistanceUnit.INCH);
        headingDeg = pinpoint.getHeading(AngleUnit.DEGREES);
        poseValid = Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(headingDeg);
    }

    /** 按 X/Y 距离选最近的点，将 X、Y 和朝向一起写回 Pinpoint。无有效定位或可用点时返回 null。 */
    public ResetPoint resetToNearest() {
        if (!poseValid) return null;

        ResetPoint nearest = null;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (ResetPoint point : RobotConstants.PINPOINT_RESET_POINTS) {
            if (!Double.isFinite(point.xIn) || !Double.isFinite(point.yIn)
                    || !Double.isFinite(point.headingDeg)) continue;

            double distance = Math.hypot(point.xIn - x, point.yIn - y);
            if (distance < bestDistance) {
                nearest = point;
                bestDistance = distance;
            }
        }
        if (nearest == null) return null;

        setPose(nearest.xIn, nearest.yIn, nearest.headingDeg);
        return nearest;
    }

    /** 只将 Pinpoint 的车头朝向归零，保留当前 X/Y。 */
    public void resetHeading() {
        if (!poseValid) return;
        pinpoint.setHeading(0.0, AngleUnit.DEGREES);
        headingDeg = 0.0;
    }

    /** 直接写入当前场地坐标（自动/调试用）。 */
    public void setPose(double xIn, double yIn, double headingDeg) {
        if (!ready) return;
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH, xIn, yIn, AngleUnit.DEGREES, headingDeg));
        x = xIn;
        y = yIn;
        this.headingDeg = headingDeg;
        needSetStartPos = false;
        poseValid = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /** 定位数据是否有效（硬件 READY 且起点已写入）。 */
    public boolean isPoseValid() {
        return poseValid;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getHeadingDeg() {
        return headingDeg;
    }

    /** 设备状态文本，未 update 前或未找到时为 "N/A"。 */
    public String getStatus() {
        return status;
    }
}
