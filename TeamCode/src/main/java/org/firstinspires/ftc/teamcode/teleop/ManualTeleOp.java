package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;

/** First manual program for Guangzhou1. The main program only coordinates subsystems. */
@TeleOp(name = "广州1 手动无头", group = "广州1 TeleOp")
public final class ManualTeleOp extends LinearOpMode {
    private DcMotorEx intake;

    @Override
    public void runOpMode() throws InterruptedException {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        PinpointSubsystem pinpoint = new PinpointSubsystem(hardwareMap);
        intake = Config.motor(hardwareMap, Config.INTAKE_MOTOR);
        Config.configure(intake, Config.INTAKE_DIRECTION, Config.INTAKE_ZERO_POWER_BEHAVIOR,
                DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("广州1 手动无头程序");
        drive.addTelemetry(this);
        pinpoint.addTelemetry(this);
        telemetry.addLine("底盘：G1 左摇杆平移，G1 右摇杆旋转，G1 左扳机慢速");
        telemetry.addLine("机构：Intake + mid_turn G2 LT/↑ 正转，RT/↓ 反转");
        telemetry.addLine("射手：G2 Y 小球开关，G2 X 大球开关");
        telemetry.update();
        waitForStart();

        boolean smallBallRunning = false;
        boolean largeBallRunning = false;
        boolean lastY = gamepad2.y;
        boolean lastX = gamepad2.x;
        boolean lastA = gamepad1.a;
        try {
            while (opModeIsActive()) {
                boolean slowMode = gamepad1.left_trigger > 0.10;
                boolean a = gamepad1.a;
                if (a && !lastA) drive.resetHeading();
                lastA = a;
                drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                        gamepad1.right_stick_x, slowMode);

                boolean forward = gamepad2.left_trigger > 0.10 || gamepad2.dpad_up;
                boolean reverse = gamepad2.right_trigger > 0.10 || gamepad2.dpad_down;
                set(intake, forward == reverse ? 0.0 : forward
                        ? Config.number(Config.INTAKE_POWER, 0.8)
                        : -Config.number(Config.INTAKE_REVERSE_POWER, 0.8));

                boolean y = gamepad2.y;
                boolean x = gamepad2.x;
                if (y && !lastY) smallBallRunning = !smallBallRunning;
                if (x && !lastX) largeBallRunning = !largeBallRunning;
                lastY = y;
                lastX = x;
                shooter.setRunning(ShooterSubsystem.Channel.SMALL, smallBallRunning);
                shooter.setRunning(ShooterSubsystem.Channel.BIG, largeBallRunning);
                shooter.update();
                pinpoint.update();

                drive.addTelemetry(this);
                pinpoint.addTelemetry(this);
                shooter.addTelemetry(this);
                telemetry.addData("Intake + mid_turn", intake == null ? "未配置" : "%.2f", intake == null ? 0.0 : intake.getPower());
                telemetry.addLine("G1 左扳机慢速 | G2 LT/↑ 正转，RT/↓ 反转 | G2 Y/X 小球/大球开关");
                telemetry.update();
                idle();
            }
        } finally {
            shooter.stop();
            drive.stop();
            set(intake, 0.0);
        }
    }

    private static void set(DcMotorEx motor, double power) {
        if (motor != null) motor.setPower(power);
    }
}
