package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 广州1比赛配置入口。
 * 只填写这里的字符串，其他程序不要直接写硬件名、方向、功率或 PIDF 参数。
 * 数值配置为空时使用调用处给出的安全默认值；硬件名为空时对应硬件保持不可用。
 */
public final class Config {
    // =========================
    // Hardware names
    // =========================
    public static final String DRIVE_FRONT_LEFT = "";
    public static final String DRIVE_FRONT_RIGHT = "";
    public static final String DRIVE_BACK_LEFT = "";
    public static final String DRIVE_BACK_RIGHT = "";
    // Intake 和 mid_turn 共用同一台电机，方向及正反转功率共用。
    public static final String INTAKE_MOTOR = "3";
    public static final String SHOOTER_SMALL_MOTOR = "0";
    public static final String SHOOTER_BIG_MOTOR_A = "1";
    public static final String SHOOTER_BIG_MOTOR_B = "2";

    // Pinpoint：全部填好后启用。方向填写 FORWARD 或 REVERSED。
    public static final String PINPOINT = "";
    public static final String PINPOINT_X_OFFSET_MM = "";
    public static final String PINPOINT_Y_OFFSET_MM = "";
    public static final String PINPOINT_TICKS_PER_MM = "";
    public static final String PINPOINT_X_DIRECTION = "";
    public static final String PINPOINT_Y_DIRECTION = "";

    // =========================
    // Motor directions and zero-power behavior
    // =========================
    public static final String DRIVE_FRONT_LEFT_DIRECTION = "";
    public static final String DRIVE_FRONT_RIGHT_DIRECTION = "";
    public static final String DRIVE_BACK_LEFT_DIRECTION = "";
    public static final String DRIVE_BACK_RIGHT_DIRECTION = "";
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
    public static final String DRIVE_MAX_POWER = "";
    public static final String DRIVE_STICK_DEADBAND = "";
    public static final String DRIVE_SLOW_MODE_POWER = "";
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
