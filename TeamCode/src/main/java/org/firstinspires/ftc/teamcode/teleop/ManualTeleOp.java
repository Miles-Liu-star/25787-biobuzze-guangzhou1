package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystem.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;

/** First manual program for Guangzhou1. The main program only coordinates subsystems. */
@TeleOp(name = "广州1 手动无头", group = "广州1 TeleOp")
public final class ManualTeleOp extends LinearOpMode {
    private DcMotorEx intake;
    private DcMotorEx midTurn;

    @Override
    public void runOpMode() throws InterruptedException {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
        intake = Config.motor(hardwareMap, Config.INTAKE_MOTOR);
        midTurn = Config.motor(hardwareMap, Config.MID_TURN_MOTOR);
        Config.configure(intake, Config.INTAKE_DIRECTION, Config.INTAKE_ZERO_POWER_BEHAVIOR,
                DcMotor.ZeroPowerBehavior.BRAKE);
        Config.configure(midTurn, Config.MID_TURN_DIRECTION, Config.MID_TURN_ZERO_POWER_BEHAVIOR,
                DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("广州1 手动无头程序");
        telemetry.addLine("底盘：G1 左摇杆平移，G1 右摇杆旋转，G1 左扳机慢速");
        telemetry.addLine("机构：G2 LT/RT 吸入/反转，G2 十字键控制 mid_turn");
        telemetry.addLine("射手：G2 Y 小球，G2 X 大球（两个同轴反向电机一起控制）");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                boolean slowMode = gamepad1.left_trigger > 0.10;
                drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x,
                        gamepad1.right_stick_x, slowMode);

                double intakeCommand = gamepad2.left_trigger > 0.10
                        ? Config.number(Config.INTAKE_POWER, 1.0)
                        : gamepad2.right_trigger > 0.10
                        ? -Config.number(Config.INTAKE_REVERSE_POWER, 1.0) : 0.0;
                set(intake, intakeCommand);

                double midCommand = gamepad2.dpad_up ? 1.0 : gamepad2.dpad_down ? -1.0 : 0.0;
                set(midTurn, midCommand * Config.number(Config.MID_TURN_POWER, 1.0));

                shooter.setRunning(ShooterSubsystem.Channel.SMALL, gamepad2.y);
                shooter.setRunning(ShooterSubsystem.Channel.BIG, gamepad2.x);
                shooter.update();

                drive.addTelemetry(this);
                shooter.addTelemetry(this);
                telemetry.addData("Intake", intake == null ? "未配置" : "%.2f", intake == null ? 0.0 : intake.getPower());
                telemetry.addData("mid_turn", midTurn == null ? "未配置" : "%.2f",
                        midTurn == null ? 0.0 : midTurn.getPower());
                telemetry.addLine("G1 左扳机慢速 | G2 LT/RT 吸入/反转 | G2 Y/X 小球/大球 | G2 十字键 mid_turn");
                telemetry.update();
                idle();
            }
        } finally {
            shooter.stop();
            drive.stop();
            set(intake, 0.0);
            set(midTurn, 0.0);
        }
    }

    private static void set(DcMotorEx motor, double power) {
        if (motor != null) motor.setPower(power);
    }
}
