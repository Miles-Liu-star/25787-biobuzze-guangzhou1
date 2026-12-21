package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.PinpointSubsystem;

@TeleOp(name = "Drive Pinpoint only", group = "Test")
public final class Drive_Pinpoint_o extends LinearOpMode {
    @Override
    public void runOpMode() {
        PinpointSubsystem pinpoint = new PinpointSubsystem(hardwareMap);
        DriveSubsystem drive = null;
        String driveError = null;
        try {
            drive = new DriveSubsystem(hardwareMap);
        } catch (IllegalArgumentException error) {
            driveError = error.getMessage();
        }

        GoBildaPinpointDriver counters = null;
        boolean lastA = gamepad1.a;
        telemetry.setMsTransmissionInterval(100);
        try {
            while (!isStopRequested()) {
                boolean running = isStarted();
                boolean slow = gamepad1.left_trigger > 0.10;
                boolean a = gamepad1.a;
                if (running && drive != null && drive.configured()) {
                    if (a && !lastA) drive.resetHeading();
                    drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                            gamepad1.right_stick_x, slow);
                }
                lastA = a;

                pinpoint.update();
                telemetry.addData("阶段", running ? "运行" : "初始化 ");
                pinpoint.addTelemetry(this);
                if (pinpoint.isReady()) {
                    if (counters == null) {
                        // 复用子系统已更新的设备缓存，不重复调用 update()。
                        counters = hardwareMap.get(GoBildaPinpointDriver.class,
                                Config.text(Config.PINPOINT));
                    }
                    telemetry.addData("编码器 ticks", "X %d | Y %d",
                            counters.getEncoderX(), counters.getEncoderY());
                } else {
                    telemetry.addLine("X / Y / Heading 暂无有效数据");
                }

                if (drive == null) {
                    telemetry.addData("底盘初始化失败", driveError);
                } else {
                    drive.addTelemetry(this);
                }
                if (drive != null && drive.configured()) {
                    telemetry.addData("G1", "左摇杆平移 | 右摇杆旋转 | LT 慢速");
                }
                telemetry.update();
                idle();
            }
        } finally {
            if (drive != null) drive.stop();
        }
    }
}
