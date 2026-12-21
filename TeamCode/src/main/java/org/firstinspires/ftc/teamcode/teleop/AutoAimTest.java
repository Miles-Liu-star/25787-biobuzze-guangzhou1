package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.RobotStateStorage;
import org.firstinspires.ftc.teamcode.subsystem.AimSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.TurretSubsystem;

@TeleOp(name = "AutoAimTest", group = "Test")
public final class AutoAimTest extends LinearOpMode {
    private IMU imu;
    private String imuError;
    private double initialYawDeg = Double.NaN;

    @Override
    public void runOpMode() {
        RobotStateStorage start = RobotStateStorage.takeForTeleOp();
        PinpointSubsystem pinpoint = new PinpointSubsystem(hardwareMap);
        initImu();
        TrackingChannel small = new TrackingChannel("小球", Config.SMALL_TURRET, start);
        TrackingChannel big = new TrackingChannel("大球", Config.BIG_TURRET, start);
        telemetry.setMsTransmissionInterval(100);
        try {
            while (!isStopRequested()) {
                boolean running = isStarted();
                pinpoint.update();
                double yaw = readYawDeg();
                // 保留 Hub 原有 yaw 参考。只在静止的 INIT 阶段记录一次，运行中不重新锚定。
                if (!running && Double.isNaN(initialYawDeg) && Double.isFinite(yaw)) {
                    initialYawDeg = yaw;
                }
                String blocked = imuError;
                if (blocked == null && !pinpoint.isReady()) blocked = "Pinpoint 未就绪";
                if (blocked == null && !Double.isFinite(initialYawDeg)) {
                    blocked = running ? "缺少起始航向，请重新 INIT" : "等待 Hub IMU";
                }
                if (blocked == null && !Double.isFinite(yaw)) blocked = "Hub IMU 读数无效";
                double delta = yaw - initialYawDeg;
                boolean allow = running && !gamepad1.b && !isStopRequested();
                telemetry.addData("is_red", start.is_red ? "true 红方" : "false 蓝方");
                if (!start.hasAlliance) telemetry.addLine("警告：未读到 is_red，按红方继续");
                telemetry.addData("起始位姿", start.hasPose ? "继承自动终点" : "杭州 1 己方角落");
                if (blocked != null) telemetry.addData("定位异常", blocked);
                small.update(pinpoint, delta, allow, gamepad1.a, blocked);
                big.update(pinpoint, delta, allow, gamepad1.x, blocked);
                Config.AimTarget target = small.aim.getTarget();
                if (target == null) telemetry.addData("目标", "等待定位");
                else telemetry.addData("目标 / X / Y", "%s / %.1f / %.1f mm",
                        target.label, target.xMm, target.yMm);
                telemetry.addData("机器人 X / Y / 航向", "%.1f / %.1f mm / %.2f°",
                        small.aim.getRobotXmm(), small.aim.getRobotYmm(), small.aim.getHeadingDeg());
                telemetry.addData("Hub IMU yaw", "%.2f°", yaw);
                pinpoint.addTelemetry(this);
                telemetry.addLine("INIT 保持静止 | G1 按住 A 小球 / X 大球，可同时按，松开停止，B 全停");
                telemetry.update();
                idle();
            }
        } finally {
            small.turret.stop();
            big.turret.stop();
        }
    }

    private final class TrackingChannel {
        final String label;
        final AimSubsystem aim;
        final TurretSubsystem turret;
        boolean enabled;
        boolean lastPressed = true;

        TrackingChannel(String label, Config.TurretSettings settings, RobotStateStorage start) {
            this.label = label;
            aim = new AimSubsystem(settings, start);
            turret = new TurretSubsystem(hardwareMap, aim);
        }

        void update(PinpointSubsystem pinpoint, double delta, boolean allow, boolean pressed,
                    String sharedError) {
            aim.update(pinpoint.getXmm(), pinpoint.getYmm(), delta);
            String blocked = turret.getError();
            if (blocked == null) blocked = sharedError;
            if (blocked == null) blocked = aim.getError();

            // 故障或按 B 后需要松开再按，两个云台独立恢复。
            if (!allow || !pressed || blocked != null || isStopRequested()) {
                enabled = false;
            } else if (!lastPressed) {
                enabled = true;
            }
            lastPressed = !isStarted() || pressed;
            if (enabled) enabled = turret.setPosition(aim.getServoCommand());
            if (!enabled) turret.stop();
            if (turret.getError() != null) blocked = turret.getError();

            telemetry.addData(label + "状态", blocked != null ? "禁用 " + blocked
                    : enabled ? "开环跟踪中" : "关闭");
            telemetry.addData(label + "目标方向 / 相对车头 / 机械角", "%.2f° / %.2f° / %.2f°",
                    aim.getTargetHeadingDeg(), aim.getRelativeDeg(), aim.getTurretAngleDeg());
            if (blocked == null) {
                telemetry.addData(label + (enabled ? "指令" : "指令预览"), "%.4f", aim.getServoCommand());
            }
        }
    }

    private void initImu() {
        if (!Config.hasHubImuConfig()) return; // 未配置时由 AimSubsystem 统一报告。
        try {
            RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                    Config.HUB_IMU_LOGO_DIR, Config.HUB_IMU_USB_DIR);
            IMU device = hardwareMap.tryGet(IMU.class, Config.text(Config.HUB_IMU));
            if (device == null) {
                imuError = "未找到 Hub IMU " + Config.HUB_IMU;
            } else if (!device.initialize(new IMU.Parameters(orientation))) {
                imuError = "Hub IMU 初始化失败";
            } else {
                imu = device;
            }
        } catch (RuntimeException failure) {
            imuError = "Hub IMU 初始化失败 " + failure.getMessage();
        }
    }

    private double readYawDeg() {
        if (imu == null) return Double.NaN;
        try {
            YawPitchRollAngles sample = imu.getRobotYawPitchRollAngles();
            // SDK 读取失败时可能返回时间戳为零的单位四元数，不能把它当作有效的零度。
            if (sample == null || sample.getAcquisitionTime() == 0) return Double.NaN;
            return sample.getYaw(AngleUnit.DEGREES);
        } catch (RuntimeException failure) {
            return Double.NaN;
        }
    }
}
