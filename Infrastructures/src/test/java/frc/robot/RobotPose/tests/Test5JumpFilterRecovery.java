package frc.robot.RobotPose.tests;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.numbers.N1;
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
 * Test 5: Jump filter recovery on the real robot.
 * <p>
 * Drives the robot and verifies that if a large pose disturbance occurs
 * (simulated by resetting pose to a wrong location), the estimator recovers
 * using odometry and available vision.
 * <p>
 * Note: The actual jump filter escape logic is internal to DemaciaPoseEstimator.
 * This test verifies the overall system recovers from a bad pose reset.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test5JumpFilterRecovery test = new Test5JumpFilterRecovery(
 *     chassis::getOdometryData, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test5JumpFilterRecovery {
    private final Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private double maxErrorAfterJump = 0;
    private boolean jumpInjected = false;

    private static final double JUMP_DISTANCE = 2.0; // meters
    private static final double DRIVE_DURATION = 3.0; // seconds
    private static final double SETTLE_TIME = 1.0; // seconds
    private static final double RECOVERY_TOLERANCE = 0.30; // meters

    public Test5JumpFilterRecovery(
            Supplier<List<DemaciaPoseEstimator.OdometryData>> odometrySupplier, Subsystem drive) {
        this.odometrySupplier = odometrySupplier;
        this.drive = drive;
    }

    /** Drives, injects pose jump, verifies recovery. */
    public void start() {
        RobotPose.getInstance().resetPose(Pose2d.kZero);
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxErrorAfterJump = 0;
        jumpInjected = false;
    }

    /** Call every robot loop. Drives and injects jump. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < SETTLE_TIME) {
            // Wait for reset to settle
            return;
        } else if (t < SETTLE_TIME + DRIVE_DURATION) {
            // Drive forward (requires chassis to be driving, wire driveField in real usage)
            // The test relies on the chassis driving - in real usage pass driveField consumer

            if (!jumpInjected && t > SETTLE_TIME + 1.0) {
                // Inject a pose jump by resetting to a wrong position
                // This simulates a bad vision measurement or estimator escape
                Pose2d currentPose = RobotPose.getInstance().getEstimatedPose();
                Pose2d jumpPose = new Pose2d(
                        currentPose.getTranslation().plus(new Translation2d(JUMP_DISTANCE, 0)),
                        currentPose.getRotation());
                RobotPose.getInstance().resetPose(jumpPose);
                jumpInjected = true;
            }

            // Check error after jump
            if (jumpInjected) {
                Pose2d estimated = RobotPose.getInstance().getEstimatedPose();
                // Expected position if driving straight at 1 m/s from origin
                double expectedX = t - SETTLE_TIME;
                double error = Math.abs(estimated.getX() - expectedX);
                maxErrorAfterJump = Math.max(maxErrorAfterJump, error);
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
        // Passed if error after jump recovered within tolerance
        // The estimator should use odometry to correct back toward the true path
        passed = maxErrorAfterJump < RECOVERY_TOLERANCE;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("robotpose/test5/jumpFilter/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxErrorAfterJump m", () -> maxErrorAfterJump, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("RobotPose Test 5 Jump Filter Recovery " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}