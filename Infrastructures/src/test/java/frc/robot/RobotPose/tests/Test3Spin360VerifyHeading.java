package frc.robot.RobotPose.tests;

import edu.wpi.first.math.MathUtil;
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
 * Test 3: Spin 360 degrees and verify heading on the real robot.
 * <p>
 * Spins in place and checks pose heading matches expected rotation.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test3Spin360VerifyHeading test = new Test3Spin360VerifyHeading(
 *     chassis::getOdometryData, chassis::getFieldSpeeds, chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test3Spin360VerifyHeading {
    private final Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier;
    private final Supplier<ChassisSpeeds> fieldSpeeds;
    private final Consumer<ChassisSpeeds> driveField;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private Rotation2d startHeading;
    private double expectedRotation = 0;
    private double maxHeadingError = 0;

    private static final double SPIN_RATE = Math.PI; // rad/s (180 deg/s)
    private static final double SPIN_DURATION = 2.0; // seconds (360 deg at 180 deg/s)
    private static final double SETTLE_TIME = 0.5; // seconds
    private static final double HEADING_TOLERANCE = Math.toRadians(5.0); // 5 degrees

    public Test3Spin360VerifyHeading(
            Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Consumer<ChassisSpeeds> driveField, Subsystem drive) {
        this.odometrySupplier = odometrySupplier;
        this.fieldSpeeds = fieldSpeeds;
        this.driveField = driveField;
        this.drive = drive;
    }

    /** Spins and verifies heading. */
    public void start() {
        RobotPose.getInstance().resetPose(Pose2d.kZero);
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        startHeading = Rotation2d.kZero;
        expectedRotation = SPIN_RATE * SPIN_DURATION; // 2π = 360 deg
        maxHeadingError = 0;
    }

    /** Call every robot loop. Spins and checks heading. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < SETTLE_TIME) {
            // Wait for reset to settle
            return;
        } else if (t < SETTLE_TIME + SPIN_DURATION) {
            driveField.accept(new ChassisSpeeds(0, 0, SPIN_RATE));

            Pose2d estimated = RobotPose.getInstance().getEstimatedPose();
            double actualRotation = estimated.getRotation().minus(startHeading).getRadians();
            double expectedSoFar = SPIN_RATE * (t - SETTLE_TIME);
            double error = Math.abs(MathUtil.angleModulus(actualRotation - expectedSoFar));
            maxHeadingError = Math.max(maxHeadingError, error);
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
        double actualRotation = finalPose.getRotation().minus(startHeading).getRadians();
        double finalError = Math.abs(MathUtil.angleModulus(actualRotation - expectedRotation));
        passed = finalError < HEADING_TOLERANCE && maxHeadingError < HEADING_TOLERANCE;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("robotpose/test3/spin360/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("expectedRotation deg", () -> Math.toDegrees(expectedRotation), null);
                builder.addDoubleProperty("actualRotation deg", () ->
                        Math.toDegrees(RobotPose.getInstance().getEstimatedPose().getRotation().getRadians()), null);
                builder.addDoubleProperty("maxHeadingError deg", () -> Math.toDegrees(maxHeadingError), null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("RobotPose Test 3 Spin 360 Verify Heading " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}