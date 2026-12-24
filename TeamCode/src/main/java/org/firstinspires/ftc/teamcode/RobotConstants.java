package org.firstinspires.ftc.teamcode;

/**
 * 新车的全部可调参数，集中放在这里，方便上车测试时只改这一个文件。
 *
 * <p>舵机位置、云台齿轮比/行程、Pinpoint 偏移、瞄点、大球 PID、小球速度等都在这里。
 * 子系统只负责执行，不再各自保留一份参数。
 */
public final class RobotConstants {
    private RobotConstants() {}

    /* ==================== 底盘 ==================== */
    public static final double STICK_DEADZONE = 0.05;

    // true = REVERSE, false = FORWARD. Shared by DriveSubsystem and pedro/Constants.
    public static final boolean LEFT_FRONT_REVERSED = true;
    public static final boolean LEFT_BACK_REVERSED = false;
    public static final boolean RIGHT_FRONT_REVERSED = true;
    public static final boolean RIGHT_BACK_REVERSED = false;

    /* ==================== 吸球 / Blocker ==================== */
    public static final double TRIGGER_DEADZONE = 0.01;
    public static final double INTAKE_POWER = 1.0;

    public static final double BIG_BLOCKER_CLOSED = 0.78;
    public static final double BIG_BLOCKER_OPEN = 0.59;
    public static final double SMALL_BLOCKER_OPEN = 0.45;
    public static final double SMALL_BLOCKER_CLOSED = 0.64;

    /* ==================== 铲子 ==================== */
    public static final double SHOVEL_CLOSED = 0.3;
    public static final double SHOVEL_OPEN = 0.73;

    /* ==================== 云台 ==================== */
    public static final double SERVO_TRAVEL_DEG = 322.00357782;

    // 这里的传动比 = 云台转角 / 舵机转角，两个云台分别标定。
    public static final double SMALL_GEAR_RATIO = 1.17;
    public static final double SMALL_RANGE_DEG = 100.0;//todo
    public static final double SMALL_GIMBAL_SIGN = 1.0;
    public static final double SMALL_ZERO_OFFSET_DEG = 0.0;

    public static final double BIG_GEAR_RATIO = 1.3;
    public static final double BIG_RANGE_DEG = 190.0;//todo
    public static final double BIG_GIMBAL_SIGN = 1.0;

    public static final double SMALL_POS_MIN =
            0.5 - (SMALL_RANGE_DEG / SMALL_GEAR_RATIO) / SERVO_TRAVEL_DEG;
    public static final double SMALL_POS_MAX =
            0.5 + (SMALL_RANGE_DEG / SMALL_GEAR_RATIO) / SERVO_TRAVEL_DEG;

    public static final double BIG_POS_MIN =
            0.5 - (BIG_RANGE_DEG / BIG_GEAR_RATIO) / SERVO_TRAVEL_DEG;
    public static final double BIG_POS_MAX =
            0.5 + (BIG_RANGE_DEG / BIG_GEAR_RATIO) / SERVO_TRAVEL_DEG;

    /** 云台逻辑零位朝车尾，相对车头是 180 度。 */
    public static final double GIMBAL_MOUNT_OFFSET_DEG = 180.0;
    // 场地角逆时针为正，逻辑角顺时针为正（从车尾朝车左转为正）。
    public static final double AIM_ANGLE_SIGN = -1.0;

    // 自瞄和打表共用。Pinpoint 定位中心到云台转轴，沿车头/车右为正，单位 mm。
    public static final double BIG_FORWARD_MM = 8.5, BIG_RIGHT_MM = 0;
    public static final double SMALL_FORWARD_MM = -10.0, SMALL_RIGHT_MM = 0;
    // 定位中心到各车边的正距离，毫米。填齐才允许贴格角测量。
    public static final double FRONT_MM = 10.42 * 25.4, REAR_MM = 7.46 * 25.4;
    public static final double LEFT_MM = 15.35 * 25.4 / 2, RIGHT_MM = LEFT_MM;

    /* ==================== Pinpoint ==================== */
    public static final String PINPOINT_NAME = "odo";
    public static final double PINPOINT_X_OFFSET_MM = -84.0;
    public static final double PINPOINT_Y_OFFSET_MM = -160.875;

    // true = REVERSED, false = FORWARD. Shared by PinpointSubsystem and pedro/Constants.
    public static final boolean PINPOINT_X_ENCODER_REVERSED = true;
    public static final boolean PINPOINT_Y_ENCODER_REVERSED = true;

//    public static final double START_X_IN = 72.0;
//    public static final double START_Y_IN = 24.0;
    public static final double START_X_IN = 0;
    public static final double START_Y_IN = 0;
    public static final double START_HEADING_DEG = 0.0;

    // go 手动重定位：名称、X（英寸）、Y（英寸）、车头朝向（度）。
    // 填机器人定位中心的场地坐标和车头朝向。三项都必填，任一项为 Double.NaN 则跳过该点。
    // 复制一行即可增加点位。距离相同时，优先选排在前面的点。
    public static final ResetPoint[] PINPOINT_RESET_POINTS = {
            new ResetPoint("最右角(车手方向)", 7.46, 15.35/2, 0),
            new ResetPoint("最左角", 7.46, 144-15.35/2, 0),
            new ResetPoint("靠近最右角的花", 83.95, 5.84, -90),
            new ResetPoint("靠近最左角的花", 63.17, 129.43, 90),

            new ResetPoint("发射环", 72, 72, 90),
    };

    public static final class ResetPoint {
        public final String name;
        public final double xIn, yIn, headingDeg;

        public ResetPoint(String name, double xIn, double yIn, double headingDeg) {
            this.name = name;
            this.xIn = xIn;
            this.yIn = yIn;
            this.headingDeg = headingDeg;
        }
    }

    /* ==================== 自瞄 ==================== */
    public static final double AIM_TARGET_X = 60.0;
    public static final double AIM_TARGET_Y_LOW = 58.0;
    public static final double AIM_TARGET_Y_HIGH = 96.0;
    public static final double AIM_SWITCH_Y = 72.0;

    /* ==================== 编码器 / Shooter 公共参数 ==================== */
    public static final double TICKS_PER_REV = 28.0;

    // go 距离表：按 06 的格心编号摆车，车头朝 +X (0°)。只填后两列命中时的目标 RPM。
    // 每路 0 表示没有命中数据，合并后至少两个距离才自动启用。详见 TeamCode/DistanceRpm.md。
    public static final int[][] TILE_RPM = {
            // 点号, 大球, 小球
            {260, 5000, 4600},
            {350, 0, 0},
            {360, 4800, 4400},
            {450, 0, 0},
            {460, 4850, 4400},
            {550, 0, 0},
            {560, 5550, 5200},
            {650, 0, 0},
            {660, 0, 0},
    };
    public static final double RPM_MERGE_IN = 1.0; // 同组最远与最近的距离差上限（英寸）
    public static final double RPM_DEADBAND = 20;
    public static final double AIM_HYSTERESIS_IN = 1;

    /* ==================== 大球 Shooter（PID + 前馈） ==================== */
    public static final double BIG_RPM_INIT = 4800.0;
    public static final double BIG_MIN_RPM = 0.0;
    public static final double BIG_MAX_RPM = 6000.0;

    public static final double BIG_KP = 0.0019;
    public static final double BIG_KF = 0.00017;
    public static final double BIG_MIN_POWER = -0.1;
    public static final double BIG_MAX_POWER = 1.0;

    public static final double BIG_VELOCITY_SIGN = 1.0;
    public static final double BIG_RPM_FILTER_COEFF = 0.4;
    public static final double BIG_RPM_READY_TOLERANCE = 100.0;
    public static final double BIG_RPM_STEP = 50.0;

    /* ==================== 小球 Shooter（setVelocity） ==================== */
    public static final double SMALL_RPM_INIT = 4600.0;
    public static final double SMALL_MIN_RPM = 0.0;
    public static final double SMALL_MAX_RPM = 6000.0;
    public static final double SMALL_RPM_READY_TOLERANCE = 100.0;
    public static final double SMALL_RPM_STEP = 50.0;
}
