package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "ShooterTest", group = "Test")
public class ShooterTest extends OpMode {

    private DcMotorEx shooter0;
    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private DcMotorEx intake;

    // 电机方向
    private boolean reverse0 = false;
    private boolean reverse1 = false;
    private boolean reverse2 = false;

    // Intake 状态
    private boolean intakeRunning = false;

    // 测试功率
    private double power = 0.15;

    // 编码器分辨率
    private static final double TICKS_PER_REV = 28.0;

    // 按键状态
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastStart = false;

    @Override
    public void init() {

        shooter0 = hardwareMap.get(DcMotorEx.class, "0");
        shooter1 = hardwareMap.get(DcMotorEx.class, "1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "2");
        intake = hardwareMap.get(DcMotorEx.class, "3");

        shooter0.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter0.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        updateDirections();

        intake.setDirection(DcMotor.Direction.FORWARD);

        telemetry.addLine("飞轮及 Intake 调试程序初始化完成");
        telemetry.update();
    }

    @Override
    public void loop() {

        // =========================
        // 方向切换
        // =========================

        if (gamepad1.x && !lastX) {
            reverse0 = !reverse0;
        }

        if (gamepad1.b && !lastB) {
            reverse1 = !reverse1;
        }

        if (gamepad1.a && !lastA) {
            reverse2 = !reverse2;
        }

        lastX = gamepad1.x;
        lastB = gamepad1.b;
        lastA = gamepad1.a;

        updateDirections();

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

        intake.setPower(intakeRunning ? power : 0);

        // =========================
        // Shooter 电机控制
        // =========================

        boolean run0 = gamepad1.y;
        boolean run1 = gamepad1.left_bumper;
        boolean run2 = gamepad1.right_bumper;

        shooter0.setPower(run0 ? power : 0);
        shooter1.setPower(run1 ? power : 0);
        shooter2.setPower(run2 ? power : 0);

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
        telemetry.addData("启动按键", "△ Y");
        telemetry.addData("运行状态", run0 ? "运行中" : "已停止");
        telemetry.addData("旋转方向", reverse0 ? "反转" : "正转");
        telemetry.addData("当前功率", "%.2f", shooter0.getPower());
        telemetry.addData("当前转速", "%.1f RPM", rpm0);

        telemetry.addLine("");

        telemetry.addLine("========== 大球飞轮 1 ==========");
        telemetry.addData("启动按键", "L1");
        telemetry.addData("运行状态", run1 ? "运行中" : "已停止");
        telemetry.addData("旋转方向", reverse1 ? "反转" : "正转");
        telemetry.addData("当前功率", "%.2f", shooter1.getPower());
        telemetry.addData("当前转速", "%.1f RPM", rpm1);

        telemetry.addLine("");

        telemetry.addLine("========== 大球飞轮 2 ==========");
        telemetry.addData("启动按键", "R1");
        telemetry.addData("运行状态", run2 ? "运行中" : "已停止");
        telemetry.addData("旋转方向", reverse2 ? "反转" : "正转");
        telemetry.addData("当前功率", "%.2f", shooter2.getPower());
        telemetry.addData("当前转速", "%.1f RPM", rpm2);

        telemetry.addLine("");

        telemetry.addLine("========== Intake 电机 3 ==========");
        telemetry.addData("控制按键", "START");
        telemetry.addData("运行状态", intakeRunning ? "运行中" : "已停止");
        telemetry.addData("旋转方向", "正转");
        telemetry.addData("当前功率", "%.2f", intake.getPower());

        telemetry.addLine("");

        telemetry.addLine("========== 按键说明 ==========");
        telemetry.addData("Y", "控制小球飞轮0");
        telemetry.addData("L1", "控制大球飞轮1");
        telemetry.addData("R1", "控制大球飞轮2");
        telemetry.addData("X", "切换电机0方向");
        telemetry.addData("B", "切换电机1方向");
        telemetry.addData("A", "切换电机2方向");
        telemetry.addData("START", "Intake 开关");
        telemetry.addData("↑ / ↓", "调整统一测试功率");

        telemetry.update();
    }

    private void updateDirections() {

        shooter0.setDirection(
                reverse0
                        ? DcMotor.Direction.REVERSE
                        : DcMotor.Direction.FORWARD
        );

        shooter1.setDirection(
                reverse1
                        ? DcMotor.Direction.REVERSE
                        : DcMotor.Direction.FORWARD
        );

        shooter2.setDirection(
                reverse2
                        ? DcMotor.Direction.REVERSE
                        : DcMotor.Direction.FORWARD
        );
    }

    @Override
    public void stop() {

        shooter0.setPower(0);
        shooter1.setPower(0);
        shooter2.setPower(0);
        intake.setPower(0);

        intakeRunning = false;
    }
}
