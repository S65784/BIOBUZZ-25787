package org.firstinspires.ftc.teamcode.pedro.procedures.Auto.FTC_YunTai_Auto;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.config.Config;

/** Bench test ONLY the two currently installed motors. Keep mechanism clear. */
@TeleOp(name="BioBuzz Intake and Small Shooter Test", group="BioBuzz")
public final class IntakeShooterTest extends OpMode {
    private DcMotorEx intake, shooter;
    @Override public void init() {
        intake=hardwareMap.get(DcMotorEx.class,RobotConfig.INTAKE);
        shooter=hardwareMap.get(DcMotorEx.class,RobotConfig.SMALL_SHOOTER);
        if (intake==shooter) throw new IllegalStateException("Use separate motor configurations");
        Config.configure(intake,Config.INTAKE_DIRECTION,Config.INTAKE_ZERO_POWER_BEHAVIOR,
                DcMotor.ZeroPowerBehavior.BRAKE);
        Config.configure(shooter,Config.SHOOTER_SMALL_DIRECTION,Config.SHOOTER_ZERO_POWER_BEHAVIOR,
                DcMotor.ZeroPowerBehavior.FLOAT);
        telemetry.addLine("Hold RB + A intake; hold RB + B small shooter. Low power, releases to stop.");
        telemetry.update();
    }
    @Override public void loop() {
        boolean enable=gamepad1.right_bumper;
        intake.setPower(enable && gamepad1.a ? 0.20 : 0);
        shooter.setPower(enable && gamepad1.b ? 0.20 : 0);
        telemetry.addData("intake",enable && gamepad1.a);
        telemetry.addData("small shooter",enable && gamepad1.b);
        double tpr=Config.number(Config.SHOOTER_SMALL_TICKS_PER_REV,0);
        if (tpr>0) telemetry.addData("small shooter RPM (verify ticks/rev)",Math.abs(shooter.getVelocity())*60.0/tpr);
        telemetry.update();
    }
    @Override public void stop() { if(intake!=null)intake.setPower(0);if(shooter!=null)shooter.setPower(0); }
}
