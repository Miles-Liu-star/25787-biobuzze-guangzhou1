package org.firstinspires.ftc.teamcode.config;

/** 同一 Robot Controller 进程内，从自动阶段一次性交接到下一次 TeleOp。 */
public final class RobotStateStorage {
    private static RobotStateStorage pending;

    public final boolean is_red;
    public final boolean hasAlliance;
    public final boolean hasPose;
    public final double xMm;
    public final double yMm;
    public final double headingDeg;

    private RobotStateStorage(Boolean red, double x, double y, double heading) {
        hasAlliance = red != null;
        is_red = !hasAlliance || red;
        hasPose = Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(heading);
        xMm = hasPose ? x : Config.AIM_START_X_MM;
        yMm = hasPose ? y : Config.AIM_START_Y_MM;
        headingDeg = hasPose ? heading : Config.AIM_START_HEADING_DEG;
    }

    /** 只传阵营时，沿用角落起点。 */
    public static void recordAutoEnd(boolean is_red) {
        recordAutoEnd(is_red, Double.NaN, Double.NaN, Double.NaN);
    }

    /** 在自动结束、Pinpoint 重新归零前调用。X 前、Y 左，单位 mm 和度。 */
    public static synchronized void recordAutoEnd(boolean is_red, double xMm, double yMm,
                                                  double headingDeg) {
        pending = new RobotStateStorage(is_red, xMm, yMm, headingDeg);
    }

    public static synchronized RobotStateStorage takeForTeleOp() {
        RobotStateStorage start = pending;
        pending = null;
        return start != null ? start : corner();
    }

    public static RobotStateStorage corner() {
        return new RobotStateStorage(null, Double.NaN, Double.NaN, Double.NaN);
    }

    public static synchronized void clear() {
        pending = null;
    }
}
