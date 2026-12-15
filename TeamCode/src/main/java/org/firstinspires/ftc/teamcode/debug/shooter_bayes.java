package org.firstinspires.ftc.teamcode.debug;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;

/**
 * Shooter PIDF Bayesian search for Guangzhou1.
 *
 * The search follows the previous HangZhou1 calibration idea: baseline first,
 * exploratory observations, a Gaussian-process objective/safety model, then
 * independent verification rounds. It deliberately does not write any file or
 * robot-persistent value; the selected PIDF is printed to telemetry for manual copy.
 */
@TeleOp(name = "shooter_贝叶斯", group = "广州1 debug")
public final class shooter_bayes extends LinearOpMode {
    private ShooterSubsystem shooter;
    private ShooterSubsystem.Channel channel = ShooterSubsystem.Channel.SMALL;

    @Override
    public void runOpMode() throws InterruptedException {
        shooter = new ShooterSubsystem(hardwareMap);
        selectChannelBeforeStart();
        telemetry.addLine("按 START 开始；B 可停止搜索");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        if (!shooter.configured(channel)) {
            telemetry.clearAll();
            telemetry.addData("射手", channel == ShooterSubsystem.Channel.SMALL ? "小球" : "大球");
            telemetry.addLine("当前通道硬件未配置。请先在 config/Config.java 填写硬件名。");
            telemetry.addLine("本程序不会因为空配置而写入任何默认硬件名。");
            telemetry.update();
            while (opModeIsActive()) idle();
            return;
        }

        try {
            SearchReport report = new BayesianSearch(bounds(), trialCount(), verificationRounds())
                    .run(shooter, channel, initialPidf(), this::runTrial,
                            () -> isStopRequested() || gamepad1.b);
            showFinalReport(report);
            while (opModeIsActive() && !gamepad1.b) {
                telemetry.update();
                idle();
            }
        } finally {
            shooter.stop();
        }
    }

    private void selectChannelBeforeStart() {
        boolean lastA = false;
        boolean lastB = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.a && !lastA) channel = ShooterSubsystem.Channel.SMALL;
            if (gamepad1.b && !lastB) channel = ShooterSubsystem.Channel.BIG;
            lastA = gamepad1.a;
            lastB = gamepad1.b;
            telemetry.clearAll();
            telemetry.addLine("shooter PIDF 贝叶斯搜索");
            telemetry.addData("当前通道", channel == ShooterSubsystem.Channel.SMALL ? "小球（A）" : "大球（B）");
            telemetry.addLine("A 选择小球，B 选择大球，START 开始");
            telemetry.addLine("结果只显示在遥测，不保存到车内");
            telemetry.update();
            idle();
        }
    }

    private double[] initialPidf() {
        return shooter.pidf(channel);
    }

    private SearchBounds bounds() {
        return new SearchBounds(
                new double[]{
                        Config.number(Config.BAYES_PIDF_P_MIN, 0.0),
                        Config.number(Config.BAYES_PIDF_I_MIN, 0.0),
                        Config.number(Config.BAYES_PIDF_D_MIN, 0.0),
                        Config.number(Config.BAYES_PIDF_F_MIN, 0.0)},
                new double[]{
                        Config.number(Config.BAYES_PIDF_P_MAX, 0.005),
                        Config.number(Config.BAYES_PIDF_I_MAX, 0.002),
                        Config.number(Config.BAYES_PIDF_D_MAX, 0.0005),
                        Config.number(Config.BAYES_PIDF_F_MAX, 0.001)});
    }

    private int trialCount() {
        return Math.max(4, Config.integer(Config.BAYES_TRIAL_COUNT, 12));
    }

    private int verificationRounds() {
        return Math.max(1, Config.integer(Config.BAYES_VERIFICATION_ROUNDS, 2));
    }

    private TrialResult runTrial(double[] gains, boolean verification) throws InterruptedException {
        double target = shooter.configuredTargetRpm(channel);
        if (target <= 0.0) target = Config.number(Config.BAYES_TARGET_RPM, 2500.0);
        double base = Math.max(200.0, Config.number(Config.BAYES_PRESPIN_RATIO, 0.78) * target);
        double tolerance = Config.number(Config.BAYES_SETTLE_TOLERANCE_RPM, 100.0);
        double preSpinSeconds = Math.max(0.20, Config.number(Config.BAYES_PRESPIN_SECONDS, 0.80));
        double testSeconds = Math.max(1.2, Config.number(Config.BAYES_TRIAL_SECONDS, 2.5));
        double coastSeconds = Math.max(0.10, Config.number(Config.BAYES_COAST_SECONDS, 0.30));
        double maxOvershoot = Math.max(50.0, Config.number(Config.BAYES_MAX_OVERSHOOT_RPM, 350.0));

        shooter.stop(channel);
        shooter.setPidf(channel, gains);
        shooter.setTargetRpm(channel, base);
        runFor(preSpinSeconds, "预转", base, gains);
        if (cancelled()) return TrialResult.unavailable("已停止");

        shooter.setTargetRpm(channel, target);
        PhaseResult step = measurePhase(target, testSeconds, tolerance, gains,
                verification ? "复测阶跃" : "搜索阶跃");
        if (cancelled()) return TrialResult.unavailable("已停止");

        shooter.setTargetRpm(channel, 0.0);
        runFor(coastSeconds, "模拟掉速", 0.0, gains);
        if (cancelled()) return TrialResult.unavailable("已停止");

        shooter.setTargetRpm(channel, target);
        PhaseResult recovery = measurePhase(target, testSeconds, tolerance, gains,
                verification ? "复测回速" : "搜索回速");
        shooter.stop(channel);

        double worstOvershoot = Math.max(step.overshoot, recovery.overshoot);
        double margin = (maxOvershoot - worstOvershoot) / maxOvershoot;
        boolean settled = step.settled && recovery.settled;
        double settlePenalty = (step.settlingTime + recovery.settlingTime) / (2.0 * testSeconds);
        double steadyPenalty = Math.max(step.steadyError, recovery.steadyError)
                / Math.max(50.0, tolerance);
        double overshootPenalty = Math.max(0.0, worstOvershoot / maxOvershoot);
        double cost = Math.min(20.0, settlePenalty + 0.7 * steadyPenalty + 0.8 * overshootPenalty);
        String reason = "";
        if (worstOvershoot > maxOvershoot) {
            reason = String.format(Locale.US, "超调 %.0f RPM", worstOvershoot);
        } else if (!step.settled) {
            reason = "阶跃未停稳";
        } else if (!recovery.settled) {
            reason = "回速未停稳";
        }
        return new TrialResult(cost, margin, settled, reason,
                Math.max(step.steadyError, recovery.steadyError));
    }

    private void runFor(double seconds, String phase, double target, double[] gains)
            throws InterruptedException {
        long start = System.nanoTime();
        while (!cancelled() && elapsedSeconds(start) < seconds) {
            shooter.update();
            telemetry.addData("阶段", "%s %.1f / %.1f s", phase, elapsedSeconds(start), seconds);
            telemetry.addData("PIDF", "%.6f / %.6f / %.6f / %.6f",
                    gains[0], gains[1], gains[2], gains[3]);
            telemetry.addData("目标 / 实际", "%.0f / %.0f RPM", target, shooter.rpm(channel));
            telemetry.update();
            idle();
        }
    }

    private PhaseResult measurePhase(double target, double seconds, double tolerance,
                                     double[] gains, String phase) throws InterruptedException {
        long start = System.nanoTime();
        long last = start;
        double peak = 0.0;
        double errorSum = 0.0;
        double errorTime = 0.0;
        double inBandTime = 0.0;
        double settleHoldSeconds = Math.max(0.05,
                Config.number(Config.BAYES_SETTLE_HOLD_SECONDS, 0.18));
        double settlingTime = Double.POSITIVE_INFINITY;
        while (!cancelled() && elapsedSeconds(start) < seconds) {
            shooter.update();
            long now = System.nanoTime();
            double dt = Math.max(0.0, Math.min(0.10, (now - last) * 1e-9));
            last = now;
            double rpm = shooter.rpm(channel);
            peak = Math.max(peak, rpm);
            double error = Math.abs(target - rpm);
            if (elapsedSeconds(start) > seconds * 0.55) {
                errorSum += error * dt;
                errorTime += dt;
            }
            if (error <= tolerance) {
                inBandTime += dt;
                if (inBandTime >= settleHoldSeconds && !Double.isFinite(settlingTime)) {
                    settlingTime = elapsedSeconds(start) - inBandTime;
                }
            } else {
                inBandTime = 0.0;
            }
            telemetry.addData("阶段", "%s %.1f / %.1f s", phase, elapsedSeconds(start), seconds);
            telemetry.addData("PIDF", "%.6f / %.6f / %.6f / %.6f",
                    gains[0], gains[1], gains[2], gains[3]);
            telemetry.addData("目标 / 实际 / 峰值", "%.0f / %.0f / %.0f RPM", target, rpm, peak);
            telemetry.update();
            idle();
        }
        double steadyError = errorTime > 0.0 ? errorSum / errorTime : Math.abs(target - shooter.rpm(channel));
        return new PhaseResult(Math.max(0.0, peak - target),
                Double.isFinite(settlingTime),
                Double.isFinite(settlingTime) ? settlingTime : seconds * 1.5,
                steadyError);
    }

    private void showFinalReport(SearchReport report) {
        telemetry.clearAll();
        telemetry.addLine("shooter PIDF 贝叶斯搜索完成");
        telemetry.addData("通道", channel == ShooterSubsystem.Channel.SMALL ? "小球" : "大球");
        telemetry.addData("建议 PIDF", "P %.8f | I %.8f | D %.8f | F %.8f",
                report.gains[0], report.gains[1], report.gains[2], report.gains[3]);
        telemetry.addData("原 PIDF", "P %.8f | I %.8f | D %.8f | F %.8f",
                report.initial[0], report.initial[1], report.initial[2], report.initial[3]);
        telemetry.addData("搜索", "%d 组，验证通过 %d/%d",
                report.trialCount, report.verificationPassed, report.verificationRounds);
        telemetry.addData("最佳代价 / 安全裕量", "%.4f / %+.3f", report.cost, report.margin);
        telemetry.addData("稳态误差", "%.1f RPM", report.steadyError);
        telemetry.addLine("请手动把上面的 PIDF 填入 Config.java 对应通道；本程序未保存参数。");
        telemetry.addLine("按 B 结束 debug 程序。");
    }

    private boolean cancelled() {
        return isStopRequested() || !opModeIsActive() || gamepad1.b;
    }

    private double elapsedSeconds(long startNanos) {
        return (System.nanoTime() - startNanos) * 1e-9;
    }

    private static final class PhaseResult {
        final double overshoot;
        final boolean settled;
        final double settlingTime;
        final double steadyError;

        PhaseResult(double overshoot, boolean settled, double settlingTime, double steadyError) {
            this.overshoot = overshoot;
            this.settled = settled;
            this.settlingTime = settlingTime;
            this.steadyError = steadyError;
        }
    }

    private static final class TrialResult {
        final double cost;
        final double margin;
        final boolean settled;
        final String reason;
        final double steadyError;

        TrialResult(double cost, double margin, boolean settled, String reason, double steadyError) {
            this.cost = cost;
            this.margin = margin;
            this.settled = settled;
            this.reason = reason;
            this.steadyError = steadyError;
        }

        static TrialResult unavailable(String reason) {
            return new TrialResult(20.0, -1.0, false, reason, Double.NaN);
        }
    }

    private static final class SearchBounds {
        final double[] min;
        final double[] max;

        SearchBounds(double[] min, double[] max) {
            this.min = min;
            this.max = max;
            for (int i = 0; i < min.length; i++) {
                if (!Double.isFinite(min[i])) min[i] = 0.0;
                if (!Double.isFinite(max[i]) || max[i] <= min[i]) max[i] = min[i] + 1.0;
            }
        }
    }

    private interface Trial {
        TrialResult run(double[] gains, boolean verification) throws InterruptedException;
    }

    private static final class SearchReport {
        final double[] gains;
        final double[] initial;
        final int trialCount;
        final int verificationPassed;
        final int verificationRounds;
        final double cost;
        final double margin;
        final double steadyError;

        SearchReport(double[] gains, double[] initial, int trialCount,
                     int verificationPassed, int verificationRounds,
                     double cost, double margin, double steadyError) {
            this.gains = gains;
            this.initial = initial;
            this.trialCount = trialCount;
            this.verificationPassed = verificationPassed;
            this.verificationRounds = verificationRounds;
            this.cost = cost;
            this.margin = margin;
            this.steadyError = steadyError;
        }
    }

    /** Small Gaussian-process Bayesian optimizer with a separate safety prediction. */
    private static final class BayesianSearch {
        private static final int DIMENSIONS = 4;
        private final SearchBounds bounds;
        private final int maxTrials;
        private final int verificationRounds;
        private final Random random = new Random(27270L);
        private final List<Observation> observations = new ArrayList<>();

        BayesianSearch(SearchBounds bounds, int maxTrials, int verificationRounds) {
            this.bounds = bounds;
            this.maxTrials = maxTrials;
            this.verificationRounds = verificationRounds;
        }

        SearchReport run(ShooterSubsystem shooter, ShooterSubsystem.Channel channel,
                         double[] initial, Trial trial, Cancelled cancelled)
                throws InterruptedException {
            double[] incumbent = clamp(initial);
            TrialResult first = trial.run(incumbent, false);
            if (cancelled.get()) return report(incumbent, initial, 1, first, 0, 0.0, Double.NaN);
            observations.add(new Observation(normalize(incumbent), first));
            for (int round = 1; round < maxTrials && !cancelled.get(); round++) {
                double[] candidate = denormalize(propose(round, cancelled));
                TrialResult result = trial.run(candidate, false);
                observations.add(new Observation(normalize(candidate), result));
                telemetryProgress(channel, candidate, result, round + 1);
            }
            Observation best = bestObservation();
            double[] selected = best == null ? incumbent : denormalize(best.x);
            int passed = 0;
            double verifiedCost = 0.0;
            double verifiedMargin = Double.POSITIVE_INFINITY;
            double verifiedError = Double.NaN;
            for (int i = 0; i < verificationRounds && !cancelled.get(); i++) {
                TrialResult result = trial.run(selected, true);
                if (result.settled && result.margin >= 0.0) passed++;
                verifiedCost += result.cost;
                verifiedMargin = Math.min(verifiedMargin, result.margin);
                if (Double.isFinite(result.steadyError)) {
                    verifiedError = Double.isFinite(verifiedError)
                            ? Math.max(verifiedError, result.steadyError) : result.steadyError;
                }
                telemetryProgress(channel, selected, result, observations.size() + i + 1);
            }
            if (verificationRounds > 0) {
                verifiedCost /= verificationRounds;
            }
            return new SearchReport(selected, initial.clone(), observations.size(), passed,
                    verificationRounds, verifiedCost, verifiedMargin, verifiedError);
        }

        private void telemetryProgress(ShooterSubsystem.Channel channel, double[] gains,
                                       TrialResult result, int count) {
            // The outer opmode owns the telemetry. This method intentionally only keeps
            // the search data local; trial telemetry already shows live progress.
        }

        private SearchReport report(double[] selected, double[] initial, int count,
                                    TrialResult result, int passed, double cost, double margin) {
            return new SearchReport(selected, initial.clone(), count, passed,
                    verificationRounds, cost > 0.0 ? cost : result.cost, margin, result.steadyError);
        }

        private Observation bestObservation() {
            Observation best = null;
            for (Observation observation : observations) {
                if (best == null || rank(observation.result) < rank(best.result)) best = observation;
            }
            return best;
        }

        private double rank(TrialResult result) {
            return (result.settled && result.margin >= 0.0 ? 0.0 : 10.0)
                    + result.cost + Math.max(0.0, -result.margin) * 4.0;
        }

        private double[] propose(int round, Cancelled cancelled) {
            if (observations.size() < 5) {
                double[] x = observations.get(0).x.clone();
                int axis = (observations.size() - 1) % DIMENSIONS;
                x[axis] = clamp01(x[axis] + (observations.size() % 2 == 0 ? 0.20 : -0.20));
                if (distanceToObservations(x) > 0.04) return x;
            }
            GaussianProcess objective = GaussianProcess.fit(observations, false);
            GaussianProcess safety = GaussianProcess.fit(observations, true);
            double[] center = bestObservation() == null ? new double[DIMENSIONS] : bestObservation().x;
            double radius = Math.max(0.10, 0.42 * Math.pow(0.78, Math.max(0, round - 5)));
            double[] winner = null;
            double bestAcquisition = Double.POSITIVE_INFINITY;
            for (int i = 0; i < 1024 && !cancelled.get(); i++) {
                double[] x = new double[DIMENSIONS];
                for (int axis = 0; axis < DIMENSIONS; axis++) {
                    double lo = Math.max(0.0, center[axis] - radius);
                    double hi = Math.min(1.0, center[axis] + radius);
                    x[axis] = lo + random.nextDouble() * (hi - lo);
                }
                if (distanceToObservations(x) < 0.025) continue;
                Prediction cost = objective.predict(x);
                Prediction safe = safety.predict(x);
                double safetyLower = safe.mean - 0.80 * safe.deviation;
                double acquisition = cost.mean - (round < 8 ? 0.90 : 0.45) * cost.deviation;
                if (safetyLower < 0.0) acquisition += 5.0 * -safetyLower;
                if (acquisition < bestAcquisition) {
                    bestAcquisition = acquisition;
                    winner = x;
                }
            }
            if (winner != null) return winner;
            double[] fallback = new double[DIMENSIONS];
            for (int i = 0; i < DIMENSIONS; i++) fallback[i] = random.nextDouble();
            return fallback;
        }

        private double distanceToObservations(double[] x) {
            double nearest = Double.POSITIVE_INFINITY;
            for (Observation observation : observations) nearest = Math.min(nearest, distance(x, observation.x));
            return nearest;
        }

        private double[] normalize(double[] gains) {
            double[] result = new double[DIMENSIONS];
            for (int i = 0; i < DIMENSIONS; i++) {
                result[i] = clamp01((gains[i] - bounds.min[i]) / (bounds.max[i] - bounds.min[i]));
            }
            return result;
        }

        private double[] denormalize(double[] x) {
            double[] result = new double[DIMENSIONS];
            for (int i = 0; i < DIMENSIONS; i++) {
                result[i] = bounds.min[i] + clamp01(x[i]) * (bounds.max[i] - bounds.min[i]);
            }
            return result;
        }

        private double[] clamp(double[] gains) {
            double[] result = gains.clone();
            for (int i = 0; i < DIMENSIONS; i++) {
                if (!Double.isFinite(result[i])) result[i] = bounds.min[i];
                result[i] = Math.max(bounds.min[i], Math.min(bounds.max[i], result[i]));
            }
            return result;
        }

        private static double clamp01(double value) {
            return Math.max(0.0, Math.min(1.0, value));
        }

        private static double distance(double[] a, double[] b) {
            double sum = 0.0;
            for (int i = 0; i < DIMENSIONS; i++) {
                double delta = a[i] - b[i];
                sum += delta * delta;
            }
            return Math.sqrt(sum);
        }
    }

    private interface Cancelled {
        boolean get();
    }

    private static final class Observation {
        final double[] x;
        final TrialResult result;

        Observation(double[] x, TrialResult result) {
            this.x = x.clone();
            this.result = result;
        }
    }

    private static final class Prediction {
        final double mean;
        final double deviation;

        Prediction(double mean, double deviation) {
            this.mean = mean;
            this.deviation = deviation;
        }
    }

    private static final class GaussianProcess {
        private final List<Observation> observations;
        private final boolean safety;
        private final double[][] inverse;
        private final double[] weights;

        private GaussianProcess(List<Observation> observations, boolean safety,
                                double[][] inverse, double[] weights) {
            this.observations = observations;
            this.safety = safety;
            this.inverse = inverse;
            this.weights = weights;
        }

        static GaussianProcess fit(List<Observation> observations, boolean safety) {
            int n = observations.size();
            double[][] matrix = new double[n][n];
            for (int row = 0; row < n; row++) {
                for (int col = 0; col < n; col++) {
                    matrix[row][col] = kernel(observations.get(row).x, observations.get(col).x);
                }
                matrix[row][row] += safety ? 0.08 : 0.05;
            }
            double[][] inverse = invert(matrix);
            double[] values = new double[n];
            for (int i = 0; i < n; i++) {
                TrialResult result = observations.get(i).result;
                values[i] = safety ? result.margin : result.cost;
            }
            double[] weights = multiply(inverse, values);
            return new GaussianProcess(observations, safety, inverse, weights);
        }

        Prediction predict(double[] x) {
            int n = observations.size();
            double[] vector = new double[n];
            for (int i = 0; i < n; i++) vector[i] = kernel(x, observations.get(i).x);
            double mean = 0.0;
            for (int i = 0; i < n; i++) mean += vector[i] * weights[i];
            double[] projected = multiply(inverse, vector);
            double variance = Math.max(0.01, 1.0 - dot(vector, projected));
            return new Prediction(mean, Math.sqrt(variance));
        }

        private static double kernel(double[] a, double[] b) {
            double squaredDistance = 0.0;
            for (int i = 0; i < a.length; i++) {
                double delta = a[i] - b[i];
                squaredDistance += delta * delta;
            }
            return Math.exp(-squaredDistance / (2.0 * 0.22 * 0.22));
        }

        private static double dot(double[] a, double[] b) {
            double result = 0.0;
            for (int i = 0; i < a.length; i++) result += a[i] * b[i];
            return result;
        }

        private static double[] multiply(double[][] matrix, double[] vector) {
            double[] result = new double[vector.length];
            for (int row = 0; row < matrix.length; row++) {
                for (int col = 0; col < vector.length; col++) result[row] += matrix[row][col] * vector[col];
            }
            return result;
        }

        private static double[][] invert(double[][] source) {
            int n = source.length;
            double[][] augmented = new double[n][2 * n];
            for (int row = 0; row < n; row++) {
                System.arraycopy(source[row], 0, augmented[row], 0, n);
                augmented[row][n + row] = 1.0;
            }
            for (int col = 0; col < n; col++) {
                int pivot = col;
                for (int row = col + 1; row < n; row++) {
                    if (Math.abs(augmented[row][col]) > Math.abs(augmented[pivot][col])) pivot = row;
                }
                if (Math.abs(augmented[pivot][col]) < 1e-9) {
                    augmented[pivot][col] += 1e-3;
                }
                double[] swap = augmented[col];
                augmented[col] = augmented[pivot];
                augmented[pivot] = swap;
                double divisor = augmented[col][col];
                for (int j = 0; j < 2 * n; j++) augmented[col][j] /= divisor;
                for (int row = 0; row < n; row++) {
                    if (row == col) continue;
                    double factor = augmented[row][col];
                    for (int j = 0; j < 2 * n; j++) augmented[row][j] -= factor * augmented[col][j];
                }
            }
            double[][] result = new double[n][n];
            for (int row = 0; row < n; row++) System.arraycopy(augmented[row], n, result[row], 0, n);
            return result;
        }
    }
}
