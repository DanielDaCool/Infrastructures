package frc.robot.RobotPose.tests;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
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
 * Test 1: Initialize at known position on the real robot.
 * <p>
 * Resets pose to a known location and verifies the estimator matches it.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test1InitializeAtKnownPosition test = new Test1InitializeAtKnownPosition(
 *     chassis::getOdometryData, chassis::setGyroYaw, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test1InitializeAtKnownPosition {
    private final Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier;
    private final java.util.function.Consumer<Rotation2d> gyroYawSetter;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private Pose2d expectedPose;
    private double maxPositionError = 0;
    private double maxHeadingError = 0;

    private static final double SETTLE_TIME = 0.5; // seconds
    private static final double TEST_DURATION = 2.0; // seconds
    private static final double POSITION_TOLERANCE = 0.05; // meters
    private static final double HEADING_TOLERANCE = Math.toRadians(2.0); // 2 degrees

    public Test1InitializeAtKnownPosition(
            Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier,
            java.util.function.Consumer<Rotation2d> gyroYawSetter, Subsystem drive) {
        this.odometrySupplier = odometrySupplier;
        this.gyroYawSetter = gyroYawSetter;
        this.drive = drive;
    }

    /** Resets pose and verifies estimator matches. */
    public void start() {
        expectedPose = new Pose2d(new Translation2d(1.5, 2.0), Rotation2d.fromDegrees(30));
        RobotPose.getInstance().resetPose(expectedPose);
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxPositionError = 0;
        maxHeadingError = 0;
    }

    /** Call every robot loop. Waits for settle and checks pose. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < SETTLE_TIME) {
            // Wait for estimator to settle after reset
            return;
        } else if (t < SETTLE_TIME + TEST_DURATION) {
            Pose2d estimated = RobotPose.getInstance().getEstimatedPose();
            double posError = estimated.getTranslation().getDistance(expectedPose.getTranslation());
            double headingError = Math.abs(estimated.getRotation().minus(expectedPose.getRotation()).getRadians());

            maxPositionError = Math.max(maxPositionError, posError);
            maxHeadingError = Math.max(maxHeadingError, headingError);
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
        passed = maxPositionError < POSITION_TOLERANCE && maxHeadingError < HEADING_TOLERANCE;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("robotpose/test1/initialize/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxPositionError m", () -> maxPositionError, null);
                builder.addDoubleProperty("maxHeadingError deg", () -> Math.toDegrees(maxHeadingError), null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("RobotPose Test 1 Initialize At Known Position " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}
