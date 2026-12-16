package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;

@TeleOp(name = "Shooter Intake only", group = "Test")
public class Shoot_Intake_o extends OpMode {
    private static final double RPM_STEP = 15.0;
    private ShooterSubsystem shooter;
    private DcMotorEx intake;
    private boolean smallBallRunning;
    private boolean largeBallRunning;
    private boolean intakeRunning;
    private boolean lastY;
    private boolean lastX;
    private boolean lastStart;
    private boolean lastUp;
    private boolean lastDown;

    @Override
    public void init() {
        shooter = new ShooterSubsystem(hardwareMap);
        intake = Config.motor(hardwareMap, Config.INTAKE_MOTOR);
        Config.configure(intake, Config.INTAKE_DIRECTION, Config.INTAKE_ZERO_POWER_BEHAVIOR,
                DcMotor.ZeroPowerBehavior.BRAKE);
        telemetry.addLine("G1 Y 小球开关 | X 大球开关 | START Intake 开关 | ↑/↓ 调目标 RPM");
        telemetry.update();
    }

    @Override
    public void start() {
        lastY = gamepad1.y;
        lastX = gamepad1.x;
        lastStart = gamepad1.start;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
    }

    @Override
    public void loop() {
        if (gamepad1.y && !lastY) smallBallRunning = !smallBallRunning;
        if (gamepad1.x && !lastX) largeBallRunning = !largeBallRunning;
        if (gamepad1.start && !lastStart) intakeRunning = !intakeRunning;
        lastY = gamepad1.y;
        lastX = gamepad1.x;
        lastStart = gamepad1.start;

        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean increase = up && !lastUp;
        boolean decrease = down && !lastDown;
        lastUp = up;
        lastDown = down;
        if (increase != decrease) {
            double step = increase ? RPM_STEP : -RPM_STEP;
            for (ShooterSubsystem.Channel channel : ShooterSubsystem.Channel.values()) {
                shooter.setConfiguredTargetRpm(channel, shooter.configuredTargetRpm(channel) + step);
            }
        }

        shooter.setRunning(ShooterSubsystem.Channel.SMALL, smallBallRunning);
        shooter.setRunning(ShooterSubsystem.Channel.BIG, largeBallRunning);
        shooter.update();

        if (intake != null) {
            intake.setPower(intakeRunning ? Config.number(Config.INTAKE_POWER, 0.8) : 0.0);
            telemetry.addData("Intake 功率", "%.2f", intake.getPower());
        } else {
            telemetry.addData("Intake", "未配置");
        }
        shooter.addTelemetry(this);
        telemetry.addData("小球 / 大球设定", "%.0f / %.0f RPM",
                shooter.configuredTargetRpm(ShooterSubsystem.Channel.SMALL),
                shooter.configuredTargetRpm(ShooterSubsystem.Channel.BIG));
        telemetry.addLine("G1 Y 小球开关 | X 大球开关 | START Intake 开关 | ↑/↓ 调目标 RPM");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (intake != null) intake.setPower(0.0);
    }
}
