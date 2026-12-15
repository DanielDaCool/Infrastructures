package frc.robot.RobotPose.tests;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.RobotPose.Estimation.DemaciaPoseEstimator;
import frc.robot.RobotPose.PoseLogger;
import frc.robot.RobotPose.RobotPose;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * Test 4: Camera dropout on the real robot.
 * <p>
 * Drives while vision sources are available, then simulates dropout by checking
 * that pose estimation continues using odometry only.
 * <p>
 * Note: Vision sources are managed by RobotPose internally. This test verifies
 * the estimator continues tracking when vision measurements are not available
 * (e.g., no AprilTags visible).
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test4CameraDropout test = new Test4CameraDropout(
 *     chassis::getOdometryData, chassis::getFieldSpeeds, chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test4CameraDropout {
    private final Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier;
    private final Supplier<ChassisSpeeds> fieldSpeeds;
    private final Consumer<ChassisSpeeds> driveField;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private double maxErrorDuringDropout = 0;
    private Pose2d referencePoseAtDropout = Pose2d.kZero;
    private boolean referenceSet = false;

    private static final double DRIVE_SPEED = 1.0; // m/s
    private static final double PRE_DROPOUT_TIME = 2.0; // seconds
    private static final double DROPOUT_TIME = 3.0; // seconds
    private static final double POST_DROPOUT_TIME = 1.0; // seconds
    private static final double SETTLE_TIME = 0.5; // seconds
    private static final double POSITION_TOLERANCE = 0.20; // meters (20 cm - more tolerance during dropout)

    public Test4CameraDropout(
            Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Consumer<ChassisSpeeds> driveField, Subsystem drive) {
        this.odometrySupplier = odometrySupplier;
        this.fieldSpeeds = fieldSpeeds;
        this.driveField = driveField;
        this.drive = drive;
    }

    /** Drives and checks odometry-only tracking when no vision available. */
    public void start() {
        RobotPose.getInstance().resetPose(Pose2d.kZero);
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxErrorDuringDropout = 0;
        referencePoseAtDropout = Pose2d.kZero;
    }

    /** Call every robot loop. Drives and tracks pose error. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < SETTLE_TIME) {
            // Wait for reset to settle
            return;
        } else if (t < SETTLE_TIME + PRE_DROPOUT_TIME) {
            // Drive with vision potentially available
            driveField.accept(new ChassisSpeeds(DRIVE_SPEED, 0, 0));
        } else if (t < SETTLE_TIME + PRE_DROPOUT_TIME + DROPOUT_TIME) {
            // "Dropout" phase - drive and track error growth
            // In practice this happens when no tags are visible
            if (!referenceSet) {
                referencePoseAtDropout = RobotPose.getInstance().getEstimatedPose();
                referenceSet = true;
            }
            driveField.accept(new ChassisSpeeds(DRIVE_SPEED, 0, 0));

            // Track error growth during dropout
            Pose2d estimated = RobotPose.getInstance().getEstimatedPose();
            double expectedX = referencePoseAtDropout.getX() + DRIVE_SPEED * (t - SETTLE_TIME - PRE_DROPOUT_TIME);
            double error = Math.abs(estimated.getX() - expectedX);
            maxErrorDuringDropout = Math.max(maxErrorDuringDropout, error);
        } else if (t < SETTLE_TIME + PRE_DROPOUT_TIME + DROPOUT_TIME + POST_DROPOUT_TIME) {
            // Post-dropout - continue driving
            driveField.accept(new ChassisSpeeds(DRIVE_SPEED, 0, 0));
        } else {
            driveField.accept(new ChassisSpeeds(0, 0, 0));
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
        // Passed if error during dropout stayed within tolerance
        passed = maxErrorDuringDropout < POSITION_TOLERANCE;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("robotpose/test4/cameraDropout/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxErrorDuringDropout m", () -> maxErrorDuringDropout, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("RobotPose Test 4 Camera Dropout " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}