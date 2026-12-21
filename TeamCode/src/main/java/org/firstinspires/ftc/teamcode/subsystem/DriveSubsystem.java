package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.Config;

/** 麦克纳姆无头控制。航向零点仅在底盘内保存。 */
public final class DriveSubsystem {
    private IMU imu;
    private String imuError;
    private double yawZero = Double.NaN;
    private double heading = Double.NaN;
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
        initializeImu(hardwareMap);
    }

    private void initializeImu(HardwareMap map) {
        if (!Config.hasHubImuConfig()) {
            imuError = "请在 Config 填写 HUB_IMU、Logo 和 USB 朝向";
            return;
        }
        try {
            IMU device = map.tryGet(IMU.class, Config.text(Config.HUB_IMU));
            if (device == null) {
                imuError = "找不到 Hub IMU " + Config.HUB_IMU;
                return;
            }
            RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                    Config.HUB_IMU_LOGO_DIR, Config.HUB_IMU_USB_DIR);
            if (!device.initialize(new IMU.Parameters(orientation))) {
                imuError = "Hub IMU 初始化失败";
                return;
            }
            imu = device;
            resetHeading();
        } catch (RuntimeException error) {
            imuError = "Hub IMU 初始化失败 " + error.getMessage();
        }
    }

    private double readYaw() {
        if (imu == null) return Double.NaN;
        try {
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            imuError = Double.isFinite(yaw) ? null : "Hub IMU 航向无效";
            return yaw;
        } catch (RuntimeException error) {
            imuError = "Hub IMU 读取失败 " + error.getMessage();
            return Double.NaN;
        }
    }

    public void resetHeading() {
        yawZero = readYaw();
        heading = Double.isFinite(yawZero) ? 0.0 : Double.NaN;
    }

    /** y 向场地前方，x 向场地右侧，turn 顺时针为正。 */
    public void drive(double y, double x, double turn, boolean slowMode) {
        double yaw = readYaw();
        if (!configured() || !Double.isFinite(yaw)) {
            stop();
            return;
        }
        if (!Double.isFinite(yawZero)) yawZero = yaw;
        heading = AngleUnit.normalizeRadians(yaw - yawZero);
        double fieldForward = applyDeadband(y);
        double fieldRight = applyDeadband(x);
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double forward = fieldForward * cos - fieldRight * sin;
        double strafe = fieldRight * cos + fieldForward * sin;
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
        if (!configured()) opMode.telemetry.addLine("底盘已停用，检查四个电机名称");
        if (imuError != null) opMode.telemetry.addData("无头底盘已停用", imuError);
        else if (configured()) opMode.telemetry.addData("无头航向", "%.1f° | G1 A 归零", Math.toDegrees(heading));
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
