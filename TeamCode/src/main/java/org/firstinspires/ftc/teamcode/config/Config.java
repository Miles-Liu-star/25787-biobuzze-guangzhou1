package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 广州1比赛配置入口。
 * 在这里填写硬件名、方向、功率和标定参数。自动瞄准不使用默认值。
 * 数值配置为空时使用调用处给出的安全默认值；硬件名为空时对应硬件保持不可用。
 */
public final class Config {
    // =========================
    // Hardware names
    // =========================
    public static final String DRIVE_FRONT_LEFT = "0";
    public static final String DRIVE_FRONT_RIGHT = "2";
    public static final String DRIVE_BACK_LEFT = "1";
    public static final String DRIVE_BACK_RIGHT = "3";
    // Intake 和 mid_turn 共用同一台电机，方向及正反转功率共用。
    public static final String INTAKE_MOTOR = "";
    public static final String SHOOTER_SMALL_MOTOR = "";
    public static final String SHOOTER_BIG_MOTOR_A = "";
    public static final String SHOOTER_BIG_MOTOR_B = "";

    // Pinpoint：全部填好后启用。方向填写 FORWARD 或 REVERSED。
    public static final String PINPOINT = "pinpoint";
    public static final String PINPOINT_X_OFFSET_MM = "34.8";
    public static final String PINPOINT_Y_OFFSET_MM = "-78.0";
    public static final String PINPOINT_TICKS_PER_MM = "19.894367218017578";
    public static final String PINPOINT_X_DIRECTION = "REVERSED";
    public static final String PINPOINT_Y_DIRECTION = "REVERSED";

    // =========================
    // Auto aim (open loop)
    // =========================
    // 同一场地坐标系，mm。+X 为场地参考前方，+Y 向左，逆时针为正。
    // 杭州 1 的 anchorManualCorner：己方角落，X 前、Y 左，右侧为负 Y。
    public static final double AIM_START_X_MM = 177.47468;
    public static final double AIM_START_Y_MM = -219.3;
    public static final double AIM_START_HEADING_DEG = 0;

    // 杭州 1 Aiming.FieldTargets。双方分别在己方角落建系，不再二次镜像。
    public static final double TILE_MM = 609.6;
    public static final double GOAL_FORWARD_MM = 2.5 * TILE_MM;
    public static final double LEFT_GOAL_Y_MM = -2 * TILE_MM;
    public static final double RIGHT_GOAL_Y_MM = -4 * TILE_MM;
    public static final double HALF_Y_MM = -1828.8; // 向右 3 格，正好压线归右半场。

    public enum AimTarget {
        RED_LEFT("红方左框", LEFT_GOAL_Y_MM), RED_RIGHT("红方右框", RIGHT_GOAL_Y_MM),
        BLUE_LEFT("蓝方左框", LEFT_GOAL_Y_MM), BLUE_RIGHT("蓝方右框", RIGHT_GOAL_Y_MM);

        public final String label;
        public final double xMm = GOAL_FORWARD_MM;
        public final double yMm;

        AimTarget(String label, double yMm) {
            this.label = label;
            this.yMm = yMm;
        }

        public static AimTarget select(boolean is_red, double robotYmm) {
            if (!Double.isFinite(robotYmm)) return null;
            boolean right = robotYmm <= HALF_Y_MM;
            if (is_red) return right ? RED_RIGHT : RED_LEFT;
            return right ? BLUE_RIGHT : BLUE_LEFT;
        }
    }

    public static final String HUB_IMU = "imu";
    public static final LogoFacingDirection HUB_IMU_LOGO_DIR = LogoFacingDirection.RIGHT;
    public static final UsbFacingDirection HUB_IMU_USB_DIR = UsbFacingDirection.UP;

    // 每座云台独立标定。大球 A、B 同向，共用一张角度到 Position 的表。
    public static final TurretSettings SMALL_TURRET = new TurretSettings("s0");
    public static final TurretSettings BIG_TURRET = new TurretSettings("s1", "s2");

    static {
        SMALL_TURRET.forwardMm = -103.08;
        SMALL_TURRET.leftMm = 0;
        SMALL_TURRET.zeroOffsetDeg = Double.NaN;
        SMALL_TURRET.minDeg = 0;
        SMALL_TURRET.maxDeg = 320;
        SMALL_TURRET.minPosition = 0;
        SMALL_TURRET.maxPosition = 0.5;
        SMALL_TURRET.positionIncreasesCcw = false;
        SMALL_TURRET.calibration = new double[][] {{180, 0.5}};
        SMALL_TURRET.calibrationVerified = true;

        BIG_TURRET.forwardMm = 65.23;
        BIG_TURRET.leftMm = 0;
        BIG_TURRET.zeroOffsetDeg = Double.NaN;
        BIG_TURRET.minDeg = 0;
        BIG_TURRET.maxDeg = 320;
        BIG_TURRET.minPosition = 0;
        BIG_TURRET.maxPosition = 0.5;
        BIG_TURRET.positionIncreasesCcw = null;
        BIG_TURRET.calibration = new double[][] {{180, 0.5}};
        BIG_TURRET.calibrationVerified = true;
    }

    public static final class TurretSettings {
        public final String[] servoNames;
        // 云台轴相对 Pinpoint 跟踪点的车体坐标，前、左为正。
        public double forwardMm;
        public double leftMm;
        // 机械零位时发射方向相对车头的角度。机械角限位和表内角度均以该零位为基准。
        public double zeroOffsetDeg;
        public double minDeg;
        public double maxDeg;
        public double minPosition;
        public double maxPosition;
        // true 表示逆时针转动对应更大的原始指令，false 表示更小。不要再用 SDK 反向。
        public Boolean positionIncreasesCcw;
        // 每行 {实测机械角度(°), 原始舵机指令}，角度严格递增，首尾对应机械安全限位。
        // 实测并确认各段可线性插值后，才将 calibrationVerified 设为 true。
        public double[][] calibration;
        public Boolean calibrationVerified;

        private TurretSettings(String... servoNames) {
            this.servoNames = servoNames;
        }

        // 0～0.5 是指令硬限制，标定范围只能更窄。
        public boolean validPosition(double position) {
            return Double.isFinite(position) && position >= 0.0 && position <= 0.5
                    && position >= minPosition && position <= maxPosition;
        }
    }

    public static boolean hasHubImuConfig() {
        return hasValue(HUB_IMU) && HUB_IMU_LOGO_DIR != null && HUB_IMU_USB_DIR != null;
    }

    // =========================
    // Motor directions and zero-power behavior
    // =========================
    public static final String DRIVE_FRONT_LEFT_DIRECTION = "REVERSE";
    public static final String DRIVE_FRONT_RIGHT_DIRECTION = "REVERSE";
    public static final String DRIVE_BACK_LEFT_DIRECTION = "FORWARD";
    public static final String DRIVE_BACK_RIGHT_DIRECTION = "FORWARD";
    public static final String DRIVE_ZERO_POWER_BEHAVIOR = "BRAKE";
    public static final String INTAKE_DIRECTION = "FORWARD";
    public static final String INTAKE_ZERO_POWER_BEHAVIOR = "BRAKE";
    public static final String SHOOTER_SMALL_DIRECTION = "FORWARD";
    public static final String SHOOTER_BIG_MOTOR_A_DIRECTION = "FORWARD";
    public static final String SHOOTER_BIG_MOTOR_B_DIRECTION = "FORWARD";
    public static final String SHOOTER_ZERO_POWER_BEHAVIOR = "FLOAT";

    // =========================
    // Manual control
    // =========================
    public static final String DRIVE_MAX_POWER = "1";
    public static final String DRIVE_STICK_DEADBAND = "0.05";
    public static final String DRIVE_SLOW_MODE_POWER = "0.4";
    public static final String INTAKE_POWER = "0.8";
    public static final String INTAKE_REVERSE_POWER = "0.5";

    // =========================
    // Shooter speed and PIDF
    // =========================
    public static final String SHOOTER_SMALL_TICKS_PER_REV = "28";
    public static final String SHOOTER_BIG_TICKS_PER_REV = "28";
    public static final String SHOOTER_SMALL_TARGET_RPM = "2500";
    public static final String SHOOTER_BIG_TARGET_RPM = "2500";
    public static final String SHOOTER_SMALL_KP = "0.00025441";
    public static final String SHOOTER_SMALL_KI = "0.00003869";
    public static final String SHOOTER_SMALL_KD = "0.00000002";
    public static final String SHOOTER_SMALL_KF = "0.00021010";
    public static final String SHOOTER_BIG_KP = "0.00027280";
    public static final String SHOOTER_BIG_KI = "0.00020671";
    public static final String SHOOTER_BIG_KD = "0.0000000";
    public static final String SHOOTER_BIG_KF = "0.00019053";
    public static final String SHOOTER_INTEGRAL_LIMIT = "5000";
    public static final String SHOOTER_OUTPUT_MIN = "0";
    public static final String SHOOTER_OUTPUT_MAX = "1";
    public static final String SHOOTER_SPEED_TOLERANCE_RPM = "60";

    public static boolean hasValue(String value) {
        return value != null && !value.trim().isEmpty();
    }

    public static String text(String value) {
        return value == null ? "" : value.trim();
    }

    public static double number(String value) {
        return number(value, 0.0);
    }

    public static double number(String value, double fallback) {
        if (!hasValue(value)) return fallback;
        try {
            return Double.parseDouble(value.trim());
        } catch (NumberFormatException ignored) {
            return fallback;
        }
    }

    public static DcMotorEx motor(HardwareMap map, String name) {
        return hasValue(name) ? map.get(DcMotorEx.class, text(name)) : null;
    }

    public static void configure(DcMotorEx motor, String direction, String zeroPowerBehavior,
                                 DcMotor.ZeroPowerBehavior fallbackBehavior) {
        if (motor == null) return;
        motor.setPower(0.0);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(parseDirection(direction));
        motor.setZeroPowerBehavior(parseZeroPowerBehavior(zeroPowerBehavior, fallbackBehavior));
    }

    public static DcMotorSimple.Direction parseDirection(String value) {
        return hasValue(value) && "REVERSE".equalsIgnoreCase(value.trim())
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    public static DcMotor.ZeroPowerBehavior parseZeroPowerBehavior(
            String value, DcMotor.ZeroPowerBehavior fallback) {
        if (hasValue(value) && "FLOAT".equalsIgnoreCase(value.trim())) {
            return DcMotor.ZeroPowerBehavior.FLOAT;
        }
        if (hasValue(value) && "BRAKE".equalsIgnoreCase(value.trim())) {
            return DcMotor.ZeroPowerBehavior.BRAKE;
        }
        return fallback;
    }

    private Config() {}
}
