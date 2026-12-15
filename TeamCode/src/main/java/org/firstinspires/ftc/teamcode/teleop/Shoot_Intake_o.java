package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Shooter Intake only", group = "Test")
public class Shoot_Intake_o extends OpMode {

    private DcMotorEx shooter0;
    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private DcMotorEx intake;

    // 飞轮运行状态
    private boolean smallBallRunning = false;
    private boolean largeBallRunning = false;

    // Intake 状态
    private boolean intakeRunning = false;

    // 测试功率
    private double power = 0.15;

    // 编码器分辨率
    private static final double TICKS_PER_REV = 28.0;

    // 按键状态
    private boolean lastY = false;
    private boolean lastX = false;
    private boolean lastStart = false;
    private boolean lastUp = false;
    private boolean lastDown = false;

    @Override
    public void init() {

        shooter0 = hardwareMap.get(DcMotorEx.class, "0");
        shooter1 = hardwareMap.get(DcMotorEx.class, "1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "2");
        intake = hardwareMap.get(DcMotorEx.class, "3");

        // 零功率行为
        shooter0.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // 运行模式
        shooter0.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // 所有电机方向固定为 FORWARD
        shooter0.setDirection(DcMotor.Direction.FORWARD);
        shooter1.setDirection(DcMotor.Direction.FORWARD);
        shooter2.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);

        telemetry.addLine("飞轮及 Intake 调试程序初始化完成");
        telemetry.update();
    }

    @Override
    public void loop() {

        // =========================
        // 小球飞轮开关
        // =========================

        if (gamepad1.y && !lastY) {
            smallBallRunning = !smallBallRunning;
        }

        lastY = gamepad1.y;

        // =========================
        // 大球飞轮开关
        // =========================

        if (gamepad1.x && !lastX) {
            largeBallRunning = !largeBallRunning;
        }

        lastX = gamepad1.x;

        // =========================
        // 功率调整
        // =========================

        if (gamepad1.dpad_up && !lastUp) {
            power += 0.05;
        }

        if (gamepad1.dpad_down && !lastDown) {
            power -= 0.05;
        }

        power = Math.max(0, Math.min(0.8, power));

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // =========================
        // Intake 开关控制
        // =========================

        if (gamepad1.start && !lastStart) {
            intakeRunning = !intakeRunning;
        }

        lastStart = gamepad1.start;

        intake.setPower(intakeRunning ? 0.8 : 0);

        // =========================
        // Shooter 电机控制
        // =========================

        shooter0.setPower(smallBallRunning ? power : 0);

        shooter1.setPower(largeBallRunning ? power : 0);
        shooter2.setPower(largeBallRunning ? power : 0);

        // =========================
        // 获取转速
        // =========================

        double rpm0 = Math.abs(shooter0.getVelocity()) * 60.0 / TICKS_PER_REV;
        double rpm1 = Math.abs(shooter1.getVelocity()) * 60.0 / TICKS_PER_REV;
        double rpm2 = Math.abs(shooter2.getVelocity()) * 60.0 / TICKS_PER_REV;

        // =========================
        // 遥测
        // =========================

        telemetry.addLine("========== 飞轮调试 ==========");

        telemetry.addData("统一测试功率", "%.2f", power);

        telemetry.addLine("");

        telemetry.addLine("========== 小球飞轮 0 ==========");
        telemetry.addData("启动按键", "Y");
        telemetry.addData("运行状态", smallBallRunning ? "运行中" : "已停止");
        telemetry.addData("旋转方向", "FORWARD");
        telemetry.addData("当前功率", "%.2f", shooter0.getPower());
        telemetry.addData("当前转速", "%.1f RPM", rpm0);

        telemetry.addLine("");

        telemetry.addLine("========== 大球飞轮 1 ==========");
        telemetry.addData("启动按键", "X");
        telemetry.addData("运行状态", largeBallRunning ? "运行中" : "已停止");
        telemetry.addData("旋转方向", "FORWARD");
        telemetry.addData("当前功率", "%.2f", shooter1.getPower());
        telemetry.addData("当前转速", "%.1f RPM", rpm1);

        telemetry.addLine("");

        telemetry.addLine("========== 大球飞轮 2 ==========");
        telemetry.addData("启动按键", "X");
        telemetry.addData("运行状态", largeBallRunning ? "运行中" : "已停止");
        telemetry.addData("旋转方向", "FORWARD");
        telemetry.addData("当前功率", "%.2f", shooter2.getPower());
        telemetry.addData("当前转速", "%.1f RPM", rpm2);

        telemetry.addLine("");

        telemetry.addLine("========== Intake 电机 3 ==========");
        telemetry.addData("控制按键", "START");
        telemetry.addData("运行状态", intakeRunning ? "运行中" : "已停止");
        telemetry.addData("旋转方向", "FORWARD");
        telemetry.addData("当前功率", "%.2f", intake.getPower());

        telemetry.addLine("");

        telemetry.addLine("========== 按键说明 ==========");
        telemetry.addData("Y", "小球飞轮开关");
        telemetry.addData("X", "大球双飞轮同步开关");
        telemetry.addData("START", "Intake 开关");
        telemetry.addData("↑ / ↓", "调整统一测试功率");

        telemetry.update();
    }

    @Override
    public void stop() {

        shooter0.setPower(0);
        shooter1.setPower(0);
        shooter2.setPower(0);
        intake.setPower(0);

        smallBallRunning = false;
        largeBallRunning = false;
        intakeRunning = false;
    }
}