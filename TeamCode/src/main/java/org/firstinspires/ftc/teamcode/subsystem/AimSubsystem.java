package org.firstinspires.ftc.teamcode.subsystem;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.config.RobotStateStorage;

/** 无硬件访问。输入为归零后的 Pinpoint 位移和 Hub yaw 变化，输出为本帧的开环目标。 */
public final class AimSubsystem {
    private final Config.TurretSettings settings;
    private final RobotStateStorage start;
    private final double startCos;
    private final double startSin;
    private final String configError;

    public AimSubsystem() {
        this(Config.SMALL_TURRET);
    }

    public AimSubsystem(Config.TurretSettings settings) {
        this(settings, RobotStateStorage.corner());
    }

    public AimSubsystem(Config.TurretSettings settings, RobotStateStorage start) {
        this.settings = settings;
        this.start = start;
        startCos = Math.cos(Math.toRadians(start.headingDeg));
        startSin = Math.sin(Math.toRadians(start.headingDeg));
        configError = checkConfig();
    }

    public Config.TurretSettings settings() {
        return settings;
    }

    private Config.AimTarget target;
    private double relativeDeg = Double.NaN;
    private double robotXmm = Double.NaN;
    private double robotYmm = Double.NaN;
    private double headingDeg = Double.NaN;
    private double targetHeadingDeg = Double.NaN;
    private double turretAngleDeg = Double.NaN;
    private double command = Double.NaN;
    private String status = "等待数据";

    public String configError() {
        return configError;
    }

    private String checkConfig() {
        if (!Config.hasHubImuConfig()) return "请配置 Hub IMU 名称与安装方向";
        if (!Double.isFinite(start.xMm) || !Double.isFinite(start.yMm)
                || !Double.isFinite(start.headingDeg)) return "起始位姿未配置";
        double[][] table = settings.calibration;
        if (table == null || table.length < 2) return "至少需要两个实测标定点";
        if (!Double.isFinite(settings.forwardMm) || !Double.isFinite(settings.leftMm)
                || !Double.isFinite(settings.zeroOffsetDeg)) return "云台轴位置或零位未配置";
        for (String name : settings.servoNames) {
            if (!Config.hasValue(name)) return "云台舵机名未配置";
            int matches = 0;
            for (String small : Config.SMALL_TURRET.servoNames) {
                if (Config.text(name).equals(Config.text(small))) matches++;
            }
            for (String big : Config.BIG_TURRET.servoNames) {
                if (Config.text(name).equals(Config.text(big))) matches++;
            }
            if (matches > 1) return "云台舵机名称重复 " + name;
        }
        double span = settings.maxDeg - settings.minDeg;
        if (!(span > 0 && span < 360)) return "机械角范围无效，行程须小于一圈";
        if (!settings.validPosition(settings.minPosition)
                || !settings.validPosition(settings.maxPosition)
                || settings.minPosition >= settings.maxPosition) {
            return "舵机限位无效，须满足 0 ≤ min < max ≤ 0.5";
        }
        if (settings.positionIncreasesCcw == null) return "旋转方向未配置";
        for (int i = 0; i < table.length; i++) {
            double[] row = table[i];
            if (row == null || row.length != 2 || !Double.isFinite(row[0])
                    || !settings.validPosition(row[1])) return "标定点无效，行 " + (i + 1);
            if (i == 0) continue;
            double[] prev = table[i - 1];
            if (row[0] <= prev[0]) return "标定角度须严格递增";
            if (settings.positionIncreasesCcw ? row[1] <= prev[1] : row[1] >= prev[1]) {
                return "标定指令不单调或方向不符";
            }
        }
        if (table[0][0] != settings.minDeg
                || table[table.length - 1][0] != settings.maxDeg) {
            return "标定表首尾角度须对应机械安全限位";
        }
        return Boolean.TRUE.equals(settings.calibrationVerified) ? null : "分段插值尚未验证";
    }

    public void update(double localXmm, double localYmm, double yawDeltaDeg) {
        // Pinpoint XY 固定在 INIT 坐标系，只按起始航向转一次。云台轴偏移则随车头转动。
        robotXmm = start.xMm + startCos * localXmm - startSin * localYmm;
        robotYmm = start.yMm + startSin * localXmm + startCos * localYmm;
        headingDeg = wrap(start.headingDeg + yawDeltaDeg);
        target = Double.isFinite(robotXmm) ? Config.AimTarget.select(start.is_red, robotYmm) : null;
        relativeDeg = Double.NaN;
        targetHeadingDeg = Double.NaN;
        turretAngleDeg = Double.NaN;
        command = Double.NaN;
        if (target == null || !Double.isFinite(headingDeg)) {
            status = "定位或航向无效";
            return;
        }

        double cos = Math.cos(Math.toRadians(headingDeg));
        double sin = Math.sin(Math.toRadians(headingDeg));
        double pivotX = robotXmm + cos * settings.forwardMm - sin * settings.leftMm;
        double pivotY = robotYmm + sin * settings.forwardMm + cos * settings.leftMm;
        double dx = target.xMm - pivotX;
        double dy = target.yMm - pivotY;
        if (!Double.isFinite(dx) || !Double.isFinite(dy) || (dx == 0 && dy == 0)) {
            status = "目标方向未定义";
            return;
        }
        targetHeadingDeg = wrap(Math.toDegrees(Math.atan2(dy, dx)));
        relativeDeg = wrap(targetHeadingDeg - headingDeg);
        turretAngleDeg = wrap(relativeDeg - settings.zeroOffsetDeg);
        if (configError != null) {
            status = configError;
            return;
        }

        // 在机械区间内选同向等效角，允许限位跨过 ±180°。超限时不把目标截到端点。
        double angle = turretAngleDeg + 360 * Math.ceil((settings.minDeg - turretAngleDeg) / 360);
        if (!(angle >= settings.minDeg && angle <= settings.maxDeg)) {
            status = "目标超出机械范围";
            return;
        }
        turretAngleDeg = angle;
        command = interpolate(angle);
        status = settings.validPosition(command) ? null : "标定指令无效";
    }

    private double interpolate(double angle) {
        double[][] table = settings.calibration;
        for (int i = 1; i < table.length; i++) {
            double[] a = table[i - 1];
            double[] b = table[i];
            if (angle > b[0]) continue;
            if (angle == b[0]) return b[1];
            double fraction = (angle - a[0]) / (b[0] - a[0]);
            return a[1] + fraction * (b[1] - a[1]);
        }
        return Double.NaN;
    }

    private static double wrap(double degrees) {
        double angle = degrees % 360;
        if (angle >= 180) return angle - 360;
        if (angle < -180) return angle + 360;
        return angle;
    }

    public double getRobotXmm() { return robotXmm; }
    public double getRobotYmm() { return robotYmm; }
    public double getHeadingDeg() { return headingDeg; }
    public Config.AimTarget getTarget() { return target; }
    public double getRelativeDeg() { return relativeDeg; }
    public double getTargetHeadingDeg() { return targetHeadingDeg; }
    public double getTurretAngleDeg() { return turretAngleDeg; }
    public double getServoCommand() { return command; }
    public String getError() { return status; }
}
