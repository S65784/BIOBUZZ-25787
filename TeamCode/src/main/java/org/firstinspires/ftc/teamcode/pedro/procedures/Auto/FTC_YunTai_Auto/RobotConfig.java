package org.firstinspires.ftc.teamcode.pedro.procedures.Auto.FTC_YunTai_Auto;


/** Robot Controller configuration names and calibration values. */
public final class RobotConfig {
    public static final String LEFT_FRONT="00"; // Control Hub motor 0
    public static final String LEFT_REAR="01"; // Control Hub motor 1
    public static final String RIGHT_FRONT="02"; // Control Hub motor 2
    public static final String RIGHT_REAR="03"; // Control Hub motor 3
    // Expansion Hub motors 0..3: small, big A, big B, intake.
    public static final String SMALL_SHOOTER="0"; // Guangzhou1 Config.SHOOTER_SMALL_MOTOR
    public static final String LARGE_SHOOTER_A="1", LARGE_SHOOTER_B="2"; // not used to shoot
    public static final String INTAKE="3"; // Guangzhou1 Config.INTAKE_MOTOR
    // Hardware locations of BOTH lift motors are unresolved. Control Hub motor 4 does not exist.
    public static final String SHOVEL_A="shovelA", SHOVEL_B="shovelB";
    // Servo ports not supplied. These names are reserved; no servo movement is commanded.
    public static final String SMALL_TURRET_SERVO="smallTurretServo";
    public static final String LARGE_TURRET_SERVO_A="largeTurretServoA";
    public static final String LARGE_TURRET_SERVO_B="largeTurretServoB";
    public static final String IMU="imu";
    public static final String PINPOINT="pinpoint";
    // Only enable after establishing a common absolute field frame on BOTH sides.
    public static final boolean PINPOINT_FIELD_VERIFIED=false;

    // Set true ONLY after every item in README has been measured and verified.
    public static final boolean CONFIG_VERIFIED=false;
    // SDK motor direction flips. Confirm each wheel's positive command drives FORWARD.
    public static final boolean REVERSE_LF=false, REVERSE_LR=false, REVERSE_RF=false, REVERSE_RR=false;
    // Motor encoders per forward inch; lateral correction accounts for mecanum slip.
    public static final double TICKS_PER_INCH=0.0, LATERAL_MULTIPLIER=0.0;
    // Intake power and shooter target/PIDF are read from the team's Config.java.
    // Lift sign and duration must be tested off the ground / with mechanical limits.
    public static final double LIFT_A_DOWN=0.0, LIFT_B_DOWN=0.0;
    public static final long LIFT_DOWN_MS=-1, LIFT_UP_MS=-1;
    public static final double DRIVE_MAX=0.65, TURN_MAX=0.40, POSITION_KP=0.10, HEADING_KP=0.9;
    public static final double POSITION_TOLERANCE_IN=2.0, HEADING_TOLERANCE_RAD=Math.toRadians(8);
    private RobotConfig() {}
}
