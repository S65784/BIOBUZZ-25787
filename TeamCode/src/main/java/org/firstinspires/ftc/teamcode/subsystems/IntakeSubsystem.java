package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * 吸球电机 "intake" + 大球 Blocker "bigblocker" + 小球 Blocker "smallblocker"。
 *
 * <p>优先级与原手动程序一致：吸球（RT）高于反转（LT），两者都高于发射。
 * 发射时 RB 打开大球 Blocker，LB 打开小球 Blocker，同时吸球电机进料。
 * 吸球/反转时两个 Blocker 都保持关闭。
 */
public class IntakeSubsystem {
    private final DcMotorEx intake;
    private final Servo bigBlocker, smallBlocker;

    private double intakePower = 0.0;
    private double bigBlockerPos = RobotConstants.BIG_BLOCKER_CLOSED;
    private double smallBlockerPos = RobotConstants.SMALL_BLOCKER_CLOSED;

    private boolean sucking = false;
    private boolean firing = false;

    public IntakeSubsystem(HardwareMap hw) {
        intake = hw.get(DcMotorEx.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setDirection(DcMotor.Direction.REVERSE);

        bigBlocker = hw.get(Servo.class, "bigblocker");
        smallBlocker = hw.get(Servo.class, "smallblocker");
    }

    /** START：两个 Blocker 关闭。 */
    public void startPosition() {
        bigBlockerPos = RobotConstants.BIG_BLOCKER_CLOSED;
        smallBlockerPos = RobotConstants.SMALL_BLOCKER_CLOSED;
        bigBlocker.setPosition(bigBlockerPos);
        smallBlocker.setPosition(smallBlockerPos);
    }

    /**
     * 每个循环调用一次。
     *
     * @param sucking        RT 按住：吸球，两个 Blocker 关闭
     * @param reverseTrigger LT 的 0..1 原始值：反转吸球电机，两个 Blocker 关闭
     * @param bigFire        RB 按住：打开大球 Blocker 并进料
     * @param smallFire      LB 按住：打开小球 Blocker 并进料
     */
    public void update(boolean sucking, double reverseTrigger, boolean bigFire, boolean smallFire) {
        boolean nextFiring = bigFire || smallFire;

        double nextIntakePower = 0.0;
        double nextBigBlocker = RobotConstants.BIG_BLOCKER_CLOSED;
        double nextSmallBlocker = RobotConstants.SMALL_BLOCKER_CLOSED;

        if (sucking) {
            nextIntakePower = RobotConstants.INTAKE_POWER;
        } else if (reverseTrigger > RobotConstants.TRIGGER_DEADZONE) {
            nextIntakePower = -reverseTrigger * RobotConstants.INTAKE_POWER;
        } else {
            nextBigBlocker = bigFire
                    ? RobotConstants.BIG_BLOCKER_OPEN
                    : RobotConstants.BIG_BLOCKER_CLOSED;
            nextSmallBlocker = nextFiring
                    ? RobotConstants.SMALL_BLOCKER_OPEN
                    : RobotConstants.SMALL_BLOCKER_CLOSED;
            nextIntakePower = nextFiring ? RobotConstants.INTAKE_POWER : 0.0;
        }

        this.sucking = sucking;
        this.firing = !sucking
                && reverseTrigger <= RobotConstants.TRIGGER_DEADZONE
                && nextFiring;

        intakePower = nextIntakePower;
        bigBlockerPos = nextBigBlocker;
        smallBlockerPos = nextSmallBlocker;

        intake.setPower(intakePower);
        bigBlocker.setPosition(bigBlockerPos);
        smallBlocker.setPosition(smallBlockerPos);
    }

    public boolean isSucking() {
        return sucking;
    }

    public boolean isFiring() {
        return firing;
    }

    public double getIntakePower() {
        return intakePower;
    }

    public double getBigBlockerPos() {
        return bigBlockerPos;
    }

    public double getSmallBlockerPos() {
        return smallBlockerPos;
    }

    public double getBigBlockerServoPos() {
        return bigBlocker.getPosition();
    }

    public double getSmallBlockerServoPos() {
        return smallBlocker.getPosition();
    }
}
