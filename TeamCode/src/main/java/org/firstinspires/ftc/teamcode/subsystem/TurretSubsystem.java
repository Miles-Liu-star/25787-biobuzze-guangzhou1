package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.config.Config;

/** BYNX 位置舵机开环输出。不读取角度，不在初始化或关闭时发回中指令。 */
public final class TurretSubsystem {
    private final Config.TurretSettings settings;
    private final Servo[] servos;
    private boolean active;
    private String error;

    public TurretSubsystem(HardwareMap map, AimSubsystem aim) {
        settings = aim.settings();
        servos = new Servo[settings.servoNames.length];
        error = aim.configError();
        if (error != null) return;
        try {
            for (int i = 0; i < servos.length; i++) {
                String name = Config.text(settings.servoNames[i]);
                servos[i] = map.tryGet(Servo.class, name);
                if (servos[i] == null) {
                    error = "未找到位置舵机 " + name;
                    return;
                }
            }
            for (Servo servo : servos) servo.setDirection(Servo.Direction.FORWARD);
        } catch (RuntimeException failure) {
            error = "舵机初始化失败 " + failure.getMessage();
        }
    }

    public boolean setPosition(double position) {
        if (error != null || !settings.validPosition(position)) {
            stop();
            return false;
        }
        try {
            active = true;
            for (Servo servo : servos) servo.setPosition(position);
            return true;
        } catch (RuntimeException failure) {
            error = "舵机写入失败 " + failure.getMessage();
            stop();
            return false;
        }
    }

    public void stop() {
        if (!active) return;
        active = false;
        for (Servo servo : servos) {
            try {
                if (servo instanceof PwmControl) ((PwmControl) servo).setPwmDisable();
            } catch (RuntimeException failure) {
                error = "关闭舵机 PWM 失败 " + failure.getMessage();
                active = true;
            }
        }
    }

    public String getError() {
        return error;
    }
}
