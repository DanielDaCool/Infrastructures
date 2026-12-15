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
 * Test 7: setYaw gyro reset on the real robot.
 * <p>
 * Calls setYaw to reset gyro heading and verifies pose heading updates.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test7SetYawGyroReset test = new Test7SetYawGyroReset(
 *     chassis::getOdometryData, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test7SetYawGyroReset {
    private final Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private Rotation2d expectedHeading;
    private double maxHeadingError = 0;

    private static final double SETTLE_TIME = 0.5; // seconds
    private static final double TEST_DURATION = 2.0; // seconds
    private static final double HEADING_TOLERANCE = Math.toRadians(2.0); // 2 degrees

    public Test7SetYawGyroReset(
            Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier, Subsystem drive) {
        this.odometrySupplier = odometrySupplier;
        this.drive = drive;
    }

    /** Resets yaw and verifies heading updates. */
    public void start() {
        RobotPose.getInstance().resetPose(Pose2d.kZero);
        // Wait a bit, then call setYaw to 90 degrees
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        expectedHeading = Rotation2d.fromDegrees(90);
        maxHeadingError = 0;
    }

    /** Call every robot loop. Calls setYaw and checks heading. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < SETTLE_TIME) {
            // Wait for initial reset to settle
            return;
        } else if (t < SETTLE_TIME + 0.5) {
            // Call setYaw to 90 degrees
            RobotPose.getInstance().setYaw(expectedHeading);
        } else if (t < SETTLE_TIME + 0.5 + TEST_DURATION) {
            // Check heading stays at 90 degrees
            Pose2d estimated = RobotPose.getInstance().getEstimatedPose();
            double headingError = Math.abs(estimated.getRotation().minus(expectedHeading).getRadians());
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
        Pose2d finalPose = RobotPose.getInstance().getEstimatedPose();
        double finalError = Math.abs(finalPose.getRotation().minus(expectedHeading).getRadians());
        passed = finalError < HEADING_TOLERANCE && maxHeadingError < HEADING_TOLERANCE;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("robotpose/test7/setYaw/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("expectedHeading deg", () -> expectedHeading.getDegrees(), null);
                builder.addDoubleProperty("actualHeading deg", () ->
                        RobotPose.getInstance().getEstimatedPose().getRotation().getDegrees(), null);
                builder.addDoubleProperty("maxHeadingError deg", () -> Math.toDegrees(maxHeadingError), null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("RobotPose Test 7 SetYaw Gyro Reset " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}