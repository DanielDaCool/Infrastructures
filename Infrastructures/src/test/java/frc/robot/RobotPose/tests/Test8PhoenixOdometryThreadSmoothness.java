package frc.robot.RobotPose.tests;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.RobotPose.Estimation.DemaciaPoseEstimator;
import frc.robot.RobotPose.PoseLogger;
import frc.robot.RobotPose.RobotPose;
import java.util.List;
import java.util.function.Supplier;

/**
 * Test 8: Odometry sample regularity on the real robot.
 * <p>
 * Verifies odometry samples are produced at expected frequency (250 Hz from PhoenixOdometryThread).
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test8PhoenixOdometryThreadSmoothness test = new Test8PhoenixOdometryThreadSmoothness(
 *     chassis::getOdometryData, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test8PhoenixOdometryThreadSmoothness {
    private final Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private int totalSamples = 0;
    private int samplesPerLoop = 0;
    private double maxInterval = 0;
    private double minInterval = Double.POSITIVE_INFINITY;
    private double lastSampleTime = -1;

    private static final double TEST_DURATION = 5.0; // seconds
    private static final int MIN_SAMPLES_PER_LOOP = 3; // At least 3 at 250Hz in 20ms
    private static final double MAX_INTERVAL_MS = 20.0; // Max 20ms between samples

    public Test8PhoenixOdometryThreadSmoothness(
            Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier, Subsystem drive) {
        this.odometrySupplier = odometrySupplier;
        this.drive = drive;
    }

    /** Checks odometry thread sample regularity. */
    public void start() {
        RobotPose.getInstance().resetPose(Pose2d.kZero);
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        totalSamples = 0;
        maxInterval = 0;
        minInterval = Double.POSITIVE_INFINITY;
        lastSampleTime = -1;
    }

    /** Call every robot loop. Checks sample timing. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < TEST_DURATION) {
            List<DemaciaPoseEstimator.OdometryData> samples = odometrySupplier.get();
            int count = samples.size();
            totalSamples += count;
            samplesPerLoop = Math.max(samplesPerLoop, count);

            double now = Timer.getFPGATimestamp();
            if (lastSampleTime > 0 && count > 0) {
                double interval = (now - lastSampleTime) * 1000.0; // ms
                maxInterval = Math.max(maxInterval, interval);
                minInterval = Math.min(minInterval, interval);
            }
            if (count > 0) {
                lastSampleTime = now;
            }
        } else {
            finished = true;
            duration = t;
            evaluate();
            logResult();
            return;
        }
    }

    public boolean isFinished() { return finished; }
    public boolean passed() { return passed; }

    private void evaluate() {
        // Passed if we get enough samples per loop and intervals are regular
        passed = samplesPerLoop >= MIN_SAMPLES_PER_LOOP && maxInterval < MAX_INTERVAL_MS;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        double avgSamplesPerLoop = duration > 0 ? totalSamples / (duration / 0.02) : 0;
        PoseLogger.get().putData("robotpose/test8/odometryThread/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addIntegerProperty("totalSamples", () -> totalSamples, null);
                builder.addDoubleProperty("avgSamplesPerLoop", () -> avgSamplesPerLoop, null);
                builder.addIntegerProperty("maxSamplesPerLoop", () -> samplesPerLoop, null);
                builder.addDoubleProperty("maxInterval ms", () -> maxInterval, null);
                builder.addDoubleProperty("minInterval ms", () -> minInterval, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("RobotPose Test 8 Phoenix Odometry Thread Smoothness " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}