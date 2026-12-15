package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.config.Config;

/** Robot-relative mecanum drive. No IMU or heading state is used. */
public final class DriveSubsystem {
    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;
    private final double maxPower;
    private final double deadband;

    public DriveSubsystem(HardwareMap hardwareMap) {
        frontLeft = Config.motor(hardwareMap, Config.DRIVE_FRONT_LEFT);
        frontRight = Config.motor(hardwareMap, Config.DRIVE_FRONT_RIGHT);
        backLeft = Config.motor(hardwareMap, Config.DRIVE_BACK_LEFT);
        backRight = Config.motor(hardwareMap, Config.DRIVE_BACK_RIGHT);
        Config.configure(frontLeft, Config.DRIVE_FRONT_LEFT_DIRECTION,
                Config.DRIVE_ZERO_POWER_BEHAVIOR, DcMotor.ZeroPowerBehavior.BRAKE);
        Config.configure(frontRight, Config.DRIVE_FRONT_RIGHT_DIRECTION,
                Config.DRIVE_ZERO_POWER_BEHAVIOR, DcMotor.ZeroPowerBehavior.BRAKE);
        Config.configure(backLeft, Config.DRIVE_BACK_LEFT_DIRECTION,
                Config.DRIVE_ZERO_POWER_BEHAVIOR, DcMotor.ZeroPowerBehavior.BRAKE);
        Config.configure(backRight, Config.DRIVE_BACK_RIGHT_DIRECTION,
                Config.DRIVE_ZERO_POWER_BEHAVIOR, DcMotor.ZeroPowerBehavior.BRAKE);
        maxPower = Config.number(Config.DRIVE_MAX_POWER, 1.0);
        deadband = Config.number(Config.DRIVE_STICK_DEADBAND, 0.05);
    }

    /**
     * Drives without heading correction: y is forward, x is right, turn is clockwise.
     */
    public void drive(double y, double x, double turn, boolean slowMode) {
        double forward = applyDeadband(y);
        double strafe = applyDeadband(x);
        double rotation = applyDeadband(turn);
        double frontLeftPower = forward + strafe + rotation;
        double frontRightPower = forward - strafe - rotation;
        double backLeftPower = forward - strafe + rotation;
        double backRightPower = forward + strafe - rotation;
        double scale = Math.max(1.0, Math.max(Math.abs(frontLeftPower),
                Math.max(Math.abs(frontRightPower), Math.max(Math.abs(backLeftPower),
                        Math.abs(backRightPower)))));
        double modeScale = slowMode ? Config.number(Config.DRIVE_SLOW_MODE_POWER, 0.35) : 1.0;
        set(frontLeft, frontLeftPower / scale * maxPower * modeScale);
        set(frontRight, frontRightPower / scale * maxPower * modeScale);
        set(backLeft, backLeftPower / scale * maxPower * modeScale);
        set(backRight, backRightPower / scale * maxPower * modeScale);
    }

    public boolean configured() {
        return frontLeft != null && frontRight != null && backLeft != null && backRight != null;
    }

    public void addTelemetry(com.qualcomm.robotcore.eventloop.opmode.OpMode opMode) {
        opMode.telemetry.addData("底盘", configured() ? "已配置 · 无头/车身坐标" : "未配置完整");
    }

    public void stop() {
        set(frontLeft, 0.0);
        set(frontRight, 0.0);
        set(backLeft, 0.0);
        set(backRight, 0.0);
    }

    private double applyDeadband(double value) {
        return Math.abs(value) < deadband ? 0.0 : value;
    }

    private static void set(DcMotorEx motor, double power) {
        if (motor != null) motor.setPower(power);
    }
}
