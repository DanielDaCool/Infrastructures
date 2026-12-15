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
 * Test 2: Drive forward and verify translation on the real robot.
 * <p>
 * Drives straight and checks pose translation matches expected distance.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test2DriveForwardVerifyTranslation test = new Test2DriveForwardVerifyTranslation(
 *     chassis::getOdometryData, chassis::getFieldSpeeds, chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test2DriveForwardVerifyTranslation {
    private final Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier;
    private final Supplier<ChassisSpeeds> fieldSpeeds;
    private final Consumer<ChassisSpeeds> driveField;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private Pose2d startPose;
    private double expectedDistance = 0;
    private double maxTranslationError = 0;

    private static final double DRIVE_SPEED = 1.0; // m/s
    private static final double DRIVE_DURATION = 2.0; // seconds
    private static final double SETTLE_TIME = 0.5; // seconds
    private static final double POSITION_TOLERANCE = 0.15; // meters (15 cm)

    public Test2DriveForwardVerifyTranslation(
            Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Consumer<ChassisSpeeds> driveField, Subsystem drive) {
        this.odometrySupplier = odometrySupplier;
        this.fieldSpeeds = fieldSpeeds;
        this.driveField = driveField;
        this.drive = drive;
    }

    /** Drives forward and verifies translation. */
    public void start() {
        RobotPose.getInstance().resetPose(Pose2d.kZero);
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        startPose = Pose2d.kZero;
        expectedDistance = DRIVE_SPEED * DRIVE_DURATION;
        maxTranslationError = 0;
    }

    /** Call every robot loop. Drives and checks translation. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < SETTLE_TIME) {
            // Wait for reset to settle
            return;
        } else if (t < SETTLE_TIME + DRIVE_DURATION) {
            driveField.accept(new ChassisSpeeds(DRIVE_SPEED, 0, 0));

            Pose2d estimated = RobotPose.getInstance().getEstimatedPose();
            double actualDistance = estimated.getTranslation().getDistance(startPose.getTranslation());
            double error = Math.abs(actualDistance - DRIVE_SPEED * (t - SETTLE_TIME));
            maxTranslationError = Math.max(maxTranslationError, error);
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
        Pose2d finalPose = RobotPose.getInstance().getEstimatedPose();
        double actualDistance = finalPose.getTranslation().getDistance(startPose.getTranslation());
        double finalError = Math.abs(actualDistance - expectedDistance);
        passed = finalError < POSITION_TOLERANCE && maxTranslationError < POSITION_TOLERANCE;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("robotpose/test2/driveForward/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("expectedDistance m", () -> expectedDistance, null);
                builder.addDoubleProperty("actualDistance m", () ->
                        RobotPose.getInstance().getEstimatedPose().getTranslation().getDistance(startPose.getTranslation()), null);
                builder.addDoubleProperty("maxTranslationError m", () -> maxTranslationError, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("RobotPose Test 2 Drive Forward Verify Translation " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}