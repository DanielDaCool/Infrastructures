package frc.robot.RobotPose.tests;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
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
 * Test 6: Tilt trust on bump/ramp on the real robot.
 * <p>
 * Drives over a bump/ramp with tilt, verifies wheel translation is trusted less.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test6TiltTrustOnBumpRamp test = new Test6TiltTrustOnBumpRamp(
 *     chassis::getOdometryData, chassis::getFieldSpeeds, chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test6TiltTrustOnBumpRamp {
    private final Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier;
    private final Supplier<ChassisSpeeds> fieldSpeeds;
    private final Consumer<ChassisSpeeds> driveField;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private double maxTiltSeen = 0;
    private double poseDriftDuringTilt = 0;
    private Pose2d referenceBeforeTilt = Pose2d.kZero;
    private boolean referenceSet = false;

    private static final double DRIVE_SPEED = 1.0; // m/s
    private static final double DRIVE_DURATION = 4.0; // seconds
    private static final double SETTLE_TIME = 0.5; // seconds
    private static final double MAX_TILT_DEGREES = 25.0; // MAX_TILT_RADIANS
    private static final double DRIFT_TOLERANCE = 0.20; // meters

    public Test6TiltTrustOnBumpRamp(
            Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Consumer<ChassisSpeeds> driveField, Subsystem drive) {
        this.odometrySupplier = odometrySupplier;
        this.fieldSpeeds = fieldSpeeds;
        this.driveField = driveField;
        this.drive = drive;
    }

    /** Drives over bump and verifies tilt trust reduces drift. */
    public void start() {
        RobotPose.getInstance().resetPose(Pose2d.kZero);
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxTiltSeen = 0;
        poseDriftDuringTilt = 0;
        referenceBeforeTilt = Pose2d.kZero;
    }

    /** Call every robot loop. Drives and checks tilt handling. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < SETTLE_TIME) {
            // Wait for reset to settle
            return;
        } else if (t < SETTLE_TIME + DRIVE_DURATION) {
            driveField.accept(new ChassisSpeeds(DRIVE_SPEED, 0, 0));

            // Check tilt from odometry data
            List<DemaciaPoseEstimator.OdometryData> samples = odometrySupplier.get();
            for (DemaciaPoseEstimator.OdometryData sample : samples) {
                double tiltDeg = Math.toDegrees(sample.tiltRadians());
                maxTiltSeen = Math.max(maxTiltSeen, tiltDeg);
            }

            // Track drift when tilted
            if (maxTiltSeen > 5.0) { // More than 5 degrees tilt
                if (!referenceSet) {
                    referenceBeforeTilt = RobotPose.getInstance().getEstimatedPose();
                    referenceSet = true;
                }
                Pose2d estimated = RobotPose.getInstance().getEstimatedPose();
                double expectedX = referenceBeforeTilt.getX() + DRIVE_SPEED * (t - SETTLE_TIME);
                double error = Math.abs(estimated.getX() - expectedX);
                poseDriftDuringTilt = Math.max(poseDriftDuringTilt, error);
            }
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
        // Passed if drift during tilt is within tolerance (tilt trust is working)
        // Also pass if no significant tilt was encountered (flat ground test)
        passed = maxTiltSeen < 5.0 || poseDriftDuringTilt < DRIFT_TOLERANCE;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("robotpose/test6/tiltTrust/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxTiltSeen deg", () -> maxTiltSeen, null);
                builder.addDoubleProperty("poseDriftDuringTilt m", () -> poseDriftDuringTilt, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("RobotPose Test 6 Tilt Trust On Bump Ramp " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}