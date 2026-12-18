package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.config.Config;

import java.util.Locale;

/** 以初始化时的车位为原点。校准时保持静止，定位无效时读数为 NaN。 */
public final class PinpointSubsystem {
    private GoBildaPinpointDriver device;
    private Pose2D pose;
    private String status = "未配置";

    public PinpointSubsystem(HardwareMap map) {
        if (!Config.hasValue(Config.PINPOINT)) return;
        double x = Config.number(Config.PINPOINT_X_OFFSET_MM, Double.NaN);
        double y = Config.number(Config.PINPOINT_Y_OFFSET_MM, Double.NaN);
        double ticks = Config.number(Config.PINPOINT_TICKS_PER_MM, Double.NaN);
        EncoderDirection xDir = direction(Config.PINPOINT_X_DIRECTION);
        EncoderDirection yDir = direction(Config.PINPOINT_Y_DIRECTION);
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(ticks)
                || ticks <= 0 || xDir == null || yDir == null) {
            status = "配置不完整或无效";
            return;
        }
        try {
            GoBildaPinpointDriver driver = map.tryGet(GoBildaPinpointDriver.class,
                    Config.text(Config.PINPOINT));
            if (driver == null) {
                status = "未找到设备 " + Config.PINPOINT;
                return;
            }
            driver.setOffsets(x, y, DistanceUnit.MM);
            driver.setEncoderResolution(ticks, DistanceUnit.MM);
            driver.setEncoderDirections(xDir, yDir);
            driver.resetPosAndIMU();
            device = driver;
            status = "已请求归零校准，请保持静止";
        } catch (RuntimeException error) {
            status = "初始化失败 " + error.getMessage();
        }
    }

    private static EncoderDirection direction(String value) {
        String name = Config.text(value).toUpperCase(Locale.ROOT);
        if ("REVERSE".equals(name)) return EncoderDirection.REVERSED;
        for (EncoderDirection dir : EncoderDirection.values()) {
            if (dir.name().equals(name)) return dir;
        }
        return null;
    }

    public void update() {
        if (device == null) return;
        pose = null;
        try {
            device.update();
            DeviceStatus state = device.getDeviceStatus();
            status = state.name();
            if (state != DeviceStatus.READY) return;
            Pose2D sample = device.getPosition();
            if (Double.isFinite(sample.getX(DistanceUnit.MM))
                    && Double.isFinite(sample.getY(DistanceUnit.MM))
                    && Double.isFinite(sample.getHeading(AngleUnit.RADIANS))) {
                pose = sample;
            } else {
                status = "定位数据无效";
            }
        } catch (RuntimeException error) {
            status = "读取失败 " + error.getMessage();
        }
    }

    public boolean isReady() {
        return pose != null;
    }

    public double getXmm() {
        return isReady() ? pose.getX(DistanceUnit.MM) : Double.NaN;
    }

    public double getYmm() {
        return isReady() ? pose.getY(DistanceUnit.MM) : Double.NaN;
    }

    public double getHeadingRadians() {
        return isReady() ? pose.getHeading(AngleUnit.RADIANS) : Double.NaN;
    }

    public void addTelemetry(OpMode opMode) {
        opMode.telemetry.addData("Pinpoint", status);
        if (isReady()) {
            opMode.telemetry.addData("Pinpoint 位姿", "X %.1f mm | Y %.1f mm | 航向 %.1f°",
                    getXmm(), getYmm(), Math.toDegrees(getHeadingRadians()));
        }
    }
}
