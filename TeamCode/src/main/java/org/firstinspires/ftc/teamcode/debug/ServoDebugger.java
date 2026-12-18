package org.firstinspires.ftc.teamcode.debug;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "舵机调试器", group = "广州1 debug")
public final class ServoDebugger extends LinearOpMode {
    @Override
    public void runOpMode() {
        List<String> names = new ArrayList<>();
        for (String name : hardwareMap.getAllNames(Servo.class)) {
            if (hardwareMap.get(Servo.class, name) instanceof PwmControl) {
                names.add(name);
            }
        }
        if (names.isEmpty()) {
            telemetry.addLine("请在机器人硬件配置中添加支持独立 PWM 控制的位置舵机");
            telemetry.update();
            waitForStart();
            return;
        }

        int index = 0;
        boolean lastLeft = false;
        boolean lastRight = false;
        while (opModeInInit()) {
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            if (left && !lastLeft) index = (index + names.size() - 1) % names.size();
            if (right && !lastRight) index = (index + 1) % names.size();
            lastLeft = left;
            lastRight = right;
            telemetry.addData("G1 ←/→ 选择舵机", names.get(index));
            telemetry.addLine("启动后目标 0.50，PWM 默认关闭 | Y 开关 | ↑/↓ 微调");
            telemetry.update();
            idle();
        }
        if (isStopRequested()) return;

        String name = names.get(index);
        Servo servo = hardwareMap.get(Servo.class, name);
        PwmControl pwm = (PwmControl) servo;
        // 用整数记录百分位，避免连续加减 0.01 产生浮点累积误差。
        int hundredths = 50;
        boolean enabled = false;
        boolean lastUp = gamepad1.dpad_up;
        boolean lastDown = gamepad1.dpad_down;
        boolean lastY = gamepad1.y;
        try {
            pwm.setPwmDisable();
            while (opModeIsActive()) {
                boolean up = gamepad1.dpad_up;
                boolean down = gamepad1.dpad_down;
                boolean y = gamepad1.y;
                int step = (up && !lastUp ? 1 : 0) - (down && !lastDown ? 1 : 0);
                hundredths = Math.max(0, Math.min(100, hundredths + step));
                if (y && !lastY) {
                    enabled = !enabled;
                    if (!enabled) pwm.setPwmDisable();
                }
                lastUp = up;
                lastDown = down;
                lastY = y;

                double position = hundredths / 100.0;
                if (enabled) {
                    servo.setPosition(position);
                    if (!pwm.isPwmEnabled()) pwm.setPwmEnable();
                }

                if(gamepad1.a) hundredths = 0;
                if(gamepad1.b) hundredths = 100;
                telemetry.addData("舵机", name);
                telemetry.addData("目标 Position", "%.2f", position);
                telemetry.addData("PWM", enabled ? "开启" : "关闭");
                telemetry.addLine("G1 ↑ +0.01 | ↓ -0.01 | Y 切换 PWM");
                telemetry.update();
                idle();
            }
        } finally {
            pwm.setPwmDisable();
        }
    }
}
