package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 广州1机器人唯一配置入口。
 *
 * 先只填写这里的字符串，其他程序不要直接写硬件名、方向、功率或 PIDF 参数。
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
    public static final String INTAKE_MOTOR = "";
    public static final String MID_TURN_MOTOR = "";
    public static final String SHOOTER_SMALL_MOTOR = "";
    public static final String SHOOTER_BIG_MOTOR_A = "";
    public static final String SHOOTER_BIG_MOTOR_B = "";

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
    public static final String MID_TURN_DIRECTION = "FORWARD";
    public static final String MID_TURN_ZERO_POWER_BEHAVIOR = "BRAKE";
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
    public static final String INTAKE_POWER = "";
    public static final String INTAKE_REVERSE_POWER = "";
    public static final String MID_TURN_POWER = "";

    // =========================
    // Shooter speed and PIDF
    // =========================
    public static final String SHOOTER_SMALL_TICKS_PER_REV = "";
    public static final String SHOOTER_BIG_TICKS_PER_REV = "";
    public static final String SHOOTER_SMALL_TARGET_RPM = "";
    public static final String SHOOTER_BIG_TARGET_RPM = "";
    public static final String SHOOTER_SMALL_KP = "";
    public static final String SHOOTER_SMALL_KI = "";
    public static final String SHOOTER_SMALL_KD = "";
    public static final String SHOOTER_SMALL_KF = "";
    public static final String SHOOTER_BIG_KP = "";
    public static final String SHOOTER_BIG_KI = "";
    public static final String SHOOTER_BIG_KD = "";
    public static final String SHOOTER_BIG_KF = "";
    public static final String SHOOTER_INTEGRAL_LIMIT = "";
    public static final String SHOOTER_OUTPUT_MIN = "";
    public static final String SHOOTER_OUTPUT_MAX = "";
    public static final String SHOOTER_SPEED_TOLERANCE_RPM = "";

    // =========================
    // Bayesian shooter PIDF search
    // =========================
    public static final String BAYES_PIDF_P_MIN = "";
    public static final String BAYES_PIDF_P_MAX = "";
    public static final String BAYES_PIDF_I_MIN = "";
    public static final String BAYES_PIDF_I_MAX = "";
    public static final String BAYES_PIDF_D_MIN = "";
    public static final String BAYES_PIDF_D_MAX = "";
    public static final String BAYES_PIDF_F_MIN = "";
    public static final String BAYES_PIDF_F_MAX = "";
    public static final String BAYES_TRIAL_COUNT = "";
    public static final String BAYES_VERIFICATION_ROUNDS = "";
    public static final String BAYES_TARGET_RPM = "";
    public static final String BAYES_PRESPIN_RATIO = "";
    public static final String BAYES_PRESPIN_SECONDS = "";
    public static final String BAYES_TRIAL_SECONDS = "";
    public static final String BAYES_COAST_SECONDS = "";
    public static final String BAYES_SETTLE_HOLD_SECONDS = "";
    public static final String BAYES_SETTLE_TOLERANCE_RPM = "";
    public static final String BAYES_MAX_OVERSHOOT_RPM = "";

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

    public static int integer(String value, int fallback) {
        if (!hasValue(value)) return fallback;
        try {
            return Integer.parseInt(value.trim());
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
