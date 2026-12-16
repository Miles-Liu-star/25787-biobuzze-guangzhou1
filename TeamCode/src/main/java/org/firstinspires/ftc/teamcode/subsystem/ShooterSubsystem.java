package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.config.Config;

/**
 * Two-channel shooter. Small ball uses one motor; big ball uses two coaxial motors
 * whose opposite mechanical directions are configured independently in Config.
 */
public final class ShooterSubsystem {
    public enum Channel { SMALL, BIG }
    private final FlywheelRpmFilter bigRpmFilter = new FlywheelRpmFilter();
    private final DcMotorEx smallMotor;
    private final DcMotorEx bigMotorA;
    private final DcMotorEx bigMotorB;
    private final PidfController smallController;
    private final PidfController bigController;
    private final double smallTicksPerRev;
    private final double bigTicksPerRev;
    private final double outputMin;
    private final double outputMax;
    private double smallConfiguredTargetRpm;
    private double bigConfiguredTargetRpm;

    private double smallTargetRpm;
    private double bigTargetRpm;
    private double smallRpm;
    private double bigRpm;
    private double smallOutput;
    private double bigOutput;
    private long lastUpdateNanos = System.nanoTime();

    public ShooterSubsystem(HardwareMap hardwareMap) {
        smallMotor = Config.motor(hardwareMap, Config.SHOOTER_SMALL_MOTOR);
        bigMotorA = Config.motor(hardwareMap, Config.SHOOTER_BIG_MOTOR_A);
        bigMotorB = Config.motor(hardwareMap, Config.SHOOTER_BIG_MOTOR_B);
        Config.configure(smallMotor, Config.SHOOTER_SMALL_DIRECTION,
                Config.SHOOTER_ZERO_POWER_BEHAVIOR, DcMotor.ZeroPowerBehavior.FLOAT);
        Config.configure(bigMotorA, Config.SHOOTER_BIG_MOTOR_A_DIRECTION,
                Config.SHOOTER_ZERO_POWER_BEHAVIOR, DcMotor.ZeroPowerBehavior.FLOAT);
        Config.configure(bigMotorB, Config.SHOOTER_BIG_MOTOR_B_DIRECTION,
                Config.SHOOTER_ZERO_POWER_BEHAVIOR, DcMotor.ZeroPowerBehavior.FLOAT);

        smallTicksPerRev = Config.number(Config.SHOOTER_SMALL_TICKS_PER_REV, 28.0);
        bigTicksPerRev = Config.number(Config.SHOOTER_BIG_TICKS_PER_REV, 28.0);
        outputMin = Config.number(Config.SHOOTER_OUTPUT_MIN, 0.0);
        outputMax = Config.number(Config.SHOOTER_OUTPUT_MAX, 1.0);
        smallConfiguredTargetRpm = Config.number(Config.SHOOTER_SMALL_TARGET_RPM, 0.0);
        bigConfiguredTargetRpm = Config.number(Config.SHOOTER_BIG_TARGET_RPM, 0.0);
        smallController = new PidfController(
                Config.number(Config.SHOOTER_SMALL_KP), Config.number(Config.SHOOTER_SMALL_KI),
                Config.number(Config.SHOOTER_SMALL_KD), Config.number(Config.SHOOTER_SMALL_KF),
                Config.number(Config.SHOOTER_INTEGRAL_LIMIT, 1.0));
        bigController = new PidfController(
                Config.number(Config.SHOOTER_BIG_KP), Config.number(Config.SHOOTER_BIG_KI),
                Config.number(Config.SHOOTER_BIG_KD), Config.number(Config.SHOOTER_BIG_KF),
                Config.number(Config.SHOOTER_INTEGRAL_LIMIT, 1.0));
    }

    public void setRunning(Channel channel, boolean running) {
        setTargetRpm(channel, running ? configuredTargetRpm(channel) : 0.0);
    }

    public void setTargetRpm(Channel channel, double rpm) {
        if (channel == Channel.SMALL) {
            if (smallTargetRpm <= 0.0 && rpm > 0.0) smallController.reset();
            smallTargetRpm = Math.max(0.0, rpm);
            if (smallTargetRpm <= 0.0) smallController.reset();
        } else {
            if (bigTargetRpm <= 0.0 && rpm > 0.0) bigController.reset();
            bigTargetRpm = Math.max(0.0, rpm);
            if (bigTargetRpm <= 0.0) bigController.reset();
        }
    }

    public void setPidf(Channel channel, double[] pidf) {
        controller(channel).setGains(pidf);
    }

    public double[] pidf(Channel channel) {
        return controller(channel).gains();
    }

    public double configuredTargetRpm(Channel channel) {
        return channel == Channel.SMALL ? smallConfiguredTargetRpm : bigConfiguredTargetRpm;
    }

    /** Updates the Config-derived setpoint used by setRunning for this OpMode. */
    public void setConfiguredTargetRpm(Channel channel, double rpm) {
        if (!Double.isFinite(rpm)) return;
        double target = Math.max(0.0, rpm);
        if (channel == Channel.SMALL) smallConfiguredTargetRpm = target;
        else bigConfiguredTargetRpm = target;
    }

    public double rpm(Channel channel) {
        return channel == Channel.SMALL ? smallRpm : bigRpm;
    }

    public double targetRpm(Channel channel) {
        return channel == Channel.SMALL ? smallTargetRpm : bigTargetRpm;
    }

    public double output(Channel channel) {
        return channel == Channel.SMALL ? smallOutput : bigOutput;
    }

    public boolean configured(Channel channel) {
        return channel == Channel.SMALL
                ? smallMotor != null : bigMotorA != null && bigMotorB != null;
    }

    public boolean configured() {
        return configured(Channel.SMALL) && configured(Channel.BIG);
    }

    public void update() {
        long now = System.nanoTime();
        double dt = Math.max(0.001, Math.min(0.10, (now - lastUpdateNanos) * 1e-9));
        lastUpdateNanos = now;
        smallRpm = velocityRpm(smallMotor, smallTicksPerRev);
        bigRpm = bigRpmFilter.update(velocityRpm(bigMotorA, bigTicksPerRev));
        smallOutput = smallTargetRpm > 0.0
                ? smallController.update(smallTargetRpm, smallRpm, dt, outputMin, outputMax) : 0.0;
        bigOutput = bigTargetRpm > 0.0
                ? bigController.update(bigTargetRpm, bigRpm, dt, outputMin, outputMax) : 0.0;
        set(smallMotor, smallOutput);
        set(bigMotorA, bigOutput);
        set(bigMotorB, bigOutput);
    }

    public boolean atSpeed(Channel channel) {
        double target = targetRpm(channel);
        return target > 0.0 && Math.abs(rpm(channel) - target)
                <= Config.number(Config.SHOOTER_SPEED_TOLERANCE_RPM, 100.0);
    }

    public void stop(Channel channel) {
        setTargetRpm(channel, 0.0);
        if (channel == Channel.SMALL) set(smallMotor, 0.0);
        else {
            set(bigMotorA, 0.0);
            set(bigMotorB, 0.0);
        }
    }

    public void stop() {
        stop(Channel.SMALL);
        stop(Channel.BIG);
    }

    public void addTelemetry(com.qualcomm.robotcore.eventloop.opmode.OpMode opMode) {
        opMode.telemetry.addData("小球射手", "%s · %.0f / %.0f RPM · %.3f",
                configured(Channel.SMALL) ? "已配置" : "未配置", smallRpm, smallTargetRpm, smallOutput);
        opMode.telemetry.addData("大球射手", "%s · %.0f / %.0f RPM · %.3f",
                configured(Channel.BIG) ? "已配置" : "未配置", bigRpm, bigTargetRpm, bigOutput);
    }

    private PidfController controller(Channel channel) {
        return channel == Channel.SMALL ? smallController : bigController;
    }

    private static double velocityRpm(DcMotorEx motor, double ticksPerRev) {
        return motor == null || ticksPerRev <= 0.0 ? 0.0
                : Math.abs(motor.getVelocity()) * 60.0 / ticksPerRev;
    }

    private static void set(DcMotorEx motor, double power) {
        if (motor != null) motor.setPower(power);
    }

    /** First-order low-pass filter for the large flywheel encoder on port 1. */
    public static final class FlywheelRpmFilter {
        private static final double TIME_CONSTANT_SECONDS = 0.08;
        private long lastSampleNanos;
        private double rpm;

        public double update(double rawRpm) {
            long now = System.nanoTime();
            if (lastSampleNanos == 0) {
                rpm = rawRpm;
            } else {
                double dt = (now - lastSampleNanos) * 1e-9;
                double alpha = -Math.expm1(-dt / TIME_CONSTANT_SECONDS);
                rpm += alpha * (rawRpm - rpm);
            }
            lastSampleNanos = now;
            return rpm;
        }
    }

    private static final class PidfController {
        private double kp;
        private double ki;
        private double kd;
        private double kf;
        private final double integralLimit;
        private double integral;
        private double lastError;
        private boolean hasPreviousError;

        PidfController(double kp, double ki, double kd, double kf, double integralLimit) {
            this.integralLimit = Math.max(0.0, integralLimit);
            setGains(new double[]{kp, ki, kd, kf});
        }

        void setGains(double[] values) {
            if (values == null || values.length != 4) throw new IllegalArgumentException("PIDF must have 4 values");
            kp = values[0];
            ki = values[1];
            kd = values[2];
            kf = values[3];
            reset();
        }

        double[] gains() {
            return new double[]{kp, ki, kd, kf};
        }

        double update(double target, double measured, double dt, double min, double max) {
            double error = target - measured;
            integral += error * dt;
            integral = clamp(integral, -integralLimit, integralLimit);
            double derivative = hasPreviousError ? (error - lastError) / dt : 0.0;
            lastError = error;
            hasPreviousError = true;
            double command = kp * error + ki * integral + kd * derivative + kf * target;
            return clamp(command, min, max);
        }

        void reset() {
            integral = 0.0;
            lastError = 0.0;
            hasPreviousError = false;
        }

        private static double clamp(double value, double min, double max) {
            return Math.max(min, Math.min(max, value));
        }
    }
}
