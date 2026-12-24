package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.common.GimbalGeometry;

import static org.firstinspires.ftc.teamcode.common.GimbalGeometry.wrap180;

/**
 * 大球云台（bts1/bts2）+ 小球云台（sts）和自瞄计算。
 *
 * <p>云台零位朝车尾。自瞄时用 Pinpoint 的场地坐标和车头朝向计算目标相对云台的角度，
 * 再按两个云台各自的齿轮比/行程换算成舵机位置。
 *
 * <p>操作员 2 的微调：
 * <ul>
 *   <li>自瞄模式：微调值按低/高半场分别累计到小/大球云台；</li>
 *   <li>锁头模式：直接改变云台角度，用来手工摆头。</li>
 * </ul>
 */
public class GimbalSubsystem {
    private static final double SMALL_SERVO_MAX_SPEED = 0.8; // 每秒走过的舵机行程（0..1）
    private static final double SMALL_SERVO_RAMP_SEC = 0.25; // 从静止加到最高速度的秒数

    // 同时保留云台角度和舵机行程的原有限位，手动微调也只在可达范围内累加。
    private static final double SMALL_MIN_DEG = Math.max(-RobotConstants.SMALL_RANGE_DEG,
            -RobotConstants.SMALL_RANGE_DEG - RobotConstants.SMALL_ZERO_OFFSET_DEG);
    private static final double SMALL_MAX_DEG = Math.min(RobotConstants.SMALL_RANGE_DEG,
            RobotConstants.SMALL_RANGE_DEG - RobotConstants.SMALL_ZERO_OFFSET_DEG);

    private final Servo bts1, bts2, sts;

    private boolean aimMode = true;

    private double smallGimbalDeg = 0.0;
    private double bigGimbalDeg = 0.0;
    private double smallAimDeg, bigAimDeg;

    private double smallTrimLow = 0.0;
    private double bigTrimLow = 0.0;
    private double smallTrimHigh = 0.0;
    private double bigTrimHigh = 0.0;

    private boolean smallReachable = false;
    private boolean bigReachable = false;

    private boolean hasTarget, lowHalf = true;

    // 先选半场，再处理当轮微调，保证云台和飞轮使用同一瞄点。
    public boolean selectTarget(double y, boolean valid) {
        if (valid) {
            double line = RobotConstants.AIM_SWITCH_Y;
            double margin = RobotConstants.AIM_HYSTERESIS_IN;
            if (!hasTarget || y < line - margin || y >= line + margin) lowHalf = y < line;
            hasTarget = true;
            targetY = lowHalf ? RobotConstants.AIM_TARGET_Y_LOW : RobotConstants.AIM_TARGET_Y_HIGH;
        }
        return lowHalf;
    }

    private double targetY = RobotConstants.AIM_TARGET_Y_LOW;
    private double targetRelativeDeg = 0.0;
    private double relativeToMountDeg = 0.0;

    private double smallPos = 0.5; // 上次下发的位置，smallGimbalDeg 保存目标角度
    private double smallPower = 0.0; // 带方向的速度比例，范围 -1..1
    private long lastSmallUpdateNanos;
    private double bigPos = 0.5;

    public GimbalSubsystem(HardwareMap hw) {
        bts1 = hw.get(Servo.class, "bts1");
        bts2 = hw.get(Servo.class, "bts2");
        sts = hw.get(Servo.class, "sts");
//        bts1.setDirection(Servo.Direction.REVERSE);
//        bts2.setDirection(Servo.Direction.REVERSE);
//        sts.setDirection(Servo.Direction.REVERSE);
    }

    /** START：两个云台回到零位（朝车尾）。舵机只在 start 之后才动作。 */
    public void startPosition() {
        smallGimbalDeg = 0;
        bigGimbalDeg = 0;
        smallReachable = false;
        bigReachable = false;
        applyPositions();
    }

    /**
     * 每个循环调用一次。
     *
     * @param robotX      Pinpoint X（英寸）
     * @param robotY      Pinpoint Y（英寸）
     * @param headingDeg  Pinpoint 车头朝向（度）
     * @param poseValid   定位是否有效；无效时只保持并限幅当前角度
     */
    public void update(double robotX, double robotY, double headingDeg, boolean poseValid) {
        selectTarget(robotY, poseValid);
        if (aimMode && poseValid) {
            double dx = RobotConstants.AIM_TARGET_X - robotX;
            double dy = targetY - robotY;
            double targetFieldDeg = Math.toDegrees(Math.atan2(dy, dx));

            targetRelativeDeg = wrap180(targetFieldDeg - headingDeg);
            relativeToMountDeg = wrap180(
                    targetRelativeDeg - RobotConstants.GIMBAL_MOUNT_OFFSET_DEG);

            double smallTrim = lowHalf ? smallTrimLow : smallTrimHigh;
            double bigTrim = lowHalf ? bigTrimLow : bigTrimHigh;

            smallAimDeg = new GimbalGeometry(dx, dy, headingDeg,
                    RobotConstants.SMALL_FORWARD_MM, RobotConstants.SMALL_RIGHT_MM).aimDeg();
            bigAimDeg = new GimbalGeometry(dx, dy, headingDeg,
                    RobotConstants.BIG_FORWARD_MM, RobotConstants.BIG_RIGHT_MM).aimDeg();
            double desiredSmall = smallAimDeg + smallTrim;
            double desiredBig = bigAimDeg + bigTrim;

            smallReachable = desiredSmall >= SMALL_MIN_DEG && desiredSmall <= SMALL_MAX_DEG;
            bigReachable = Math.abs(desiredBig) <= RobotConstants.BIG_RANGE_DEG;

            smallGimbalDeg = clamp(desiredSmall, SMALL_MIN_DEG, SMALL_MAX_DEG);
            bigGimbalDeg = clamp(desiredBig,
                    -RobotConstants.BIG_RANGE_DEG, RobotConstants.BIG_RANGE_DEG);
        } else {
            if (aimMode) holdSmallGimbal();
            smallReachable = false;
            bigReachable = false;
        }

        smallGimbalDeg = clamp(smallGimbalDeg, SMALL_MIN_DEG, SMALL_MAX_DEG);
        bigGimbalDeg = clamp(bigGimbalDeg,
                -RobotConstants.BIG_RANGE_DEG, RobotConstants.BIG_RANGE_DEG);

        // 循环偶尔卡顿时，最多推进 50 ms，避免一次跳过大段行程。
        long now = System.nanoTime();
        double dt = clamp((now - lastSmallUpdateNanos) * 1e-9, 0.0, 0.05);
        lastSmallUpdateNanos = now;
        applyPositions(servoSetPositionUpToSpeed(smallTargetPosition(), smallPos, dt));
    }

    /**
     * 操作员 2 的云台微调/手动摆头。
     *
     * @param deltaSmall 小球云台角度增量（度）
     * @param deltaBig   大球云台角度增量（度）
     */
    public void adjustGimbal(double deltaSmall, double deltaBig) {
        if (aimMode) {
            if (lowHalf) {
                smallTrimLow += deltaSmall;
                bigTrimLow += deltaBig;
            } else {
                smallTrimHigh += deltaSmall;
                bigTrimHigh += deltaBig;
            }
        } else {
            smallGimbalDeg = clamp(smallGimbalDeg + deltaSmall, SMALL_MIN_DEG, SMALL_MAX_DEG);
            bigGimbalDeg = clamp(bigGimbalDeg + deltaBig,
                    -RobotConstants.BIG_RANGE_DEG, RobotConstants.BIG_RANGE_DEG);
        }
    }

    /** guide：切换自瞄/手动，不改变当前云台角度。 */
    public void toggleAimMode() {
        if (aimMode) holdSmallGimbal();
        aimMode = !aimMode;
    }

    // 退出自瞄或定位丢失时停在当前指令位置，避免继续追赶旧目标。
    private void holdSmallGimbal() {
        smallGimbalDeg = getSmallCommandDeg();
        smallPower = 0.0;
    }

    /** 由最近一次舵机指令反算，非实测角度。 */
    public double getSmallCommandDeg() {
        return (smallPos - 0.5) * RobotConstants.SERVO_TRAVEL_DEG
                * RobotConstants.SMALL_GEAR_RATIO / RobotConstants.SMALL_GIMBAL_SIGN
                - RobotConstants.SMALL_ZERO_OFFSET_DEG;
    }

    public boolean isSmallRamping() {
        return smallPos != smallTargetPosition();
    }

    /** 三角：自瞄时锁头并把云台回零；锁头时回到自瞄。 */
    public void toggleLock() {
        if (aimMode) {
            aimMode = false;
            smallGimbalDeg = 0.0;
            bigGimbalDeg = 0.0;
            smallReachable = false;
            bigReachable = false;
        } else {
            aimMode = true;
        }
    }

    /**
     * 自动用：让云台指向相对车头的固定方向（0 = 车头，90 = 左侧），不需要 Pinpoint。
     * 会退出自瞄，并保持这个固定角度直到下一次命令。
     */
    public void setFixedFacingDeg(double facingDeg) {
        aimMode = false;
        double mountRelative = wrap180(
                facingDeg - RobotConstants.GIMBAL_MOUNT_OFFSET_DEG);
        double desired = GimbalGeometry.logicalDeg(facingDeg);

        targetRelativeDeg = wrap180(facingDeg);
        relativeToMountDeg = mountRelative;
        smallReachable = desired >= SMALL_MIN_DEG && desired <= SMALL_MAX_DEG;
        bigReachable = Math.abs(desired) <= RobotConstants.BIG_RANGE_DEG;

        smallGimbalDeg = clamp(desired, SMALL_MIN_DEG, SMALL_MAX_DEG);
        bigGimbalDeg = clamp(desired,
                -RobotConstants.BIG_RANGE_DEG, RobotConstants.BIG_RANGE_DEG);
        applyPositions();
    }

    /** 静态打表使用各轴独立的逻辑角，保留原行程、零偏和小云台加速限制。 */
    public void aimForCalibration(double bigDeg, double smallDeg) {
        aimMode = false;
        bigGimbalDeg = bigDeg;
        smallGimbalDeg = smallDeg;
        update(0, 0, 0, false);
        bigReachable = bigDeg == bigGimbalDeg;
        smallReachable = smallDeg == smallGimbalDeg && !isSmallRamping();
    }

    private double smallTargetPosition() {
        return clamp(
                0.5 + RobotConstants.SMALL_GIMBAL_SIGN
                        * ((smallGimbalDeg + RobotConstants.SMALL_ZERO_OFFSET_DEG) / RobotConstants.SMALL_GEAR_RATIO)
                        / RobotConstants.SERVO_TRAVEL_DEG,
                RobotConstants.SMALL_POS_MIN, RobotConstants.SMALL_POS_MAX);
    }

    // 启动回中和自动固定朝向只调用一次，沿用直接定位。
    private void applyPositions() {
        smallPower = 0.0;
        lastSmallUpdateNanos = System.nanoTime();
        applyPositions(smallTargetPosition());
    }

    private void applyPositions(double smallPosition) {
        smallPos = smallPosition;
        bigPos = clamp(
                0.5 + RobotConstants.BIG_GIMBAL_SIGN
                        * (bigGimbalDeg / RobotConstants.BIG_GEAR_RATIO)
                        / RobotConstants.SERVO_TRAVEL_DEG,
                RobotConstants.BIG_POS_MIN,
                RobotConstants.BIG_POS_MAX);

        sts.setPosition(smallPos);
        bts1.setPosition(bigPos);
        bts2.setPosition(bigPos);
    }

    public boolean isAiming() {
        return aimMode;
    }

    public double getSmallGimbalDeg() {
        return smallGimbalDeg;
    }

    public double getBigGimbalDeg() {
        return bigGimbalDeg;
    }

    public double getSmallAimDeg() {
        return smallAimDeg;
    }

    public double getBigAimDeg() {
        return bigAimDeg;
    }

    public double getSmallPos() {
        return smallPos;
    }

    public double getBigPos() {
        return bigPos;
    }

    public double getSmallServoPos() {
        return sts.getPosition();
    }

    public double getBigServo1Pos() {
        return bts1.getPosition();
    }

    public double getBigServo2Pos() {
        return bts2.getPosition();
    }

    public boolean isSmallReachable() {
        return smallReachable;
    }

    public boolean isBigReachable() {
        return bigReachable;
    }

    public double getTargetX() {
        return RobotConstants.AIM_TARGET_X;
    }

    public double getTargetY() {
        return targetY;
    }

    public double getTargetRelativeDeg() {
        return targetRelativeDeg;
    }

    public double getRelativeToMountDeg() {
        return relativeToMountDeg;
    }

    public double getSmallTrimLow() {
        return smallTrimLow;
    }

    public double getBigTrimLow() {
        return bigTrimLow;
    }

    public double getSmallTrimHigh() {
        return smallTrimHigh;
    }

    public double getBigTrimHigh() {
        return bigTrimHigh;
    }

    public double getAimSwitchY() {
        return RobotConstants.AIM_SWITCH_Y;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /** power 是最高指令速度的比例。按时间限制步长，最后一步直接落在目标上。 */
    private static double servoSetPositionByPower(double targetPosition, double currentPosition,
                                                  double power, double dt) {
        double step = clamp(Math.abs(power), 0.0, 1.0) * SMALL_SERVO_MAX_SPEED * dt;
        double error = targetPosition - currentPosition;
        if (Math.abs(error) <= step) return targetPosition;
        return currentPosition + Math.copySign(step, error);
    }

    private double servoSetPositionUpToSpeed(double targetPosition, double currentPosition, double dt) {
        if (dt <= 0.0) return currentPosition;
        double direction = Math.signum(targetPosition - currentPosition);
        // 同向跟踪时保留速度，换向时从零重新加速。
        double startPower = Math.max(0.0, direction * smallPower);
        double rampSec = SMALL_SERVO_RAMP_SEC;
        double endPower = Math.min(1.0, startPower + dt / rampSec);
        // 本轮可能中途达到最高速度，按加速段和匀速段的时长计算平均速度。
        double accelTime = Math.min(dt, (1.0 - startPower) * rampSec);
        double averagePower = ((startPower + endPower) * 0.5 * accelTime
                + (dt - accelTime)) / dt;
        double next = servoSetPositionByPower(targetPosition, currentPosition, averagePower, dt);
        smallPower = next == targetPosition ? 0.0 : direction * endPower;
        return next;
    }
}
