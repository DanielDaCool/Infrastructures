package frc.robot.Path.tests;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.Path.FollowPathCommand;
import frc.robot.Path.Path;
import frc.robot.Path.Point;
import frc.robot.RobotPose.PoseLogger;
import frc.robot.RobotPose.RobotPose;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * Test 1: Drive straight on a single path on the real robot.
 * <p>
 * Follows a straight path from (0,0) to (3,0) and verifies the robot tracks it.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test1DriveStraight test = new Test1DriveStraight(
 *     RobotPose.getInstance()::getEstimatedPose,
 *     chassis::getFieldSpeeds,
 *     chassis::driveFieldRelative,
 *     chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test1DriveStraight {
    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisSpeeds> fieldSpeeds;
    private final Consumer<ChassisSpeeds> driveFieldRelative;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private double maxCrossTrackError = 0;
    private FollowPathCommand command;

    private static final double MAX_CROSS_TRACK_ERROR = 0.10; // meters (10 cm)
    private static final double TEST_TIMEOUT = 10.0; // seconds

    public Test1DriveStraight(
            Supplier<Pose2d> poseSupplier,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Consumer<ChassisSpeeds> driveFieldRelative,
            Subsystem drive) {
        this.poseSupplier = poseSupplier;
        this.fieldSpeeds = fieldSpeeds;
        this.driveFieldRelative = driveFieldRelative;
        this.drive = drive;
    }

    /** Starts the path following command. */
    public void start() {
        // Straight path from (0,0) to (3,0)
        Path path = new Path(new Point(0, 0), new Point(3, 0));
        command = new FollowPathCommand(path, poseSupplier, fieldSpeeds, driveFieldRelative, drive);
        command.initialize();
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxCrossTrackError = 0;
    }

    /** Call every robot loop. Runs the path follower and checks tracking. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < TEST_TIMEOUT) {
            command.execute();
            double progress = command.progress();

            // Check cross-track error while path is active
            if (!command.isFinished()) {
                Pose2d pose = poseSupplier.get();
                // Path is along X axis from (0,0) to (3,0), so cross-track is Y
                double crossTrackError = Math.abs(pose.getY());
                maxCrossTrackError = Math.max(maxCrossTrackError, crossTrackError);
            }
        } else {
            // Timeout - end the test
            command.end(true);
            finished = true;
            duration = t;
            evaluate();
            logResult();
            return;
        }

        if (command.isFinished()) {
            finished = true;
            duration = t;
            evaluate();
            logResult();
        }
    }

    public boolean isFinished() { return finished; }
    public boolean passed() { return passed; }

    private void evaluate() {
        // Passed if path completed and cross-track error stayed within tolerance
        Pose2d finalPose = poseSupplier.get();
        double distanceToEnd = finalPose.getTranslation().getDistance(new Translation2d(3, 0));
        boolean reachedEnd = distanceToEnd < 0.20; // 20 cm from end
        passed = reachedEnd && maxCrossTrackError < MAX_CROSS_TRACK_ERROR;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("path/test1/driveStraight/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxCrossTrackError m", () -> maxCrossTrackError, null);
                builder.addDoubleProperty("finalX m", () -> poseSupplier.get().getX(), null);
                builder.addDoubleProperty("finalY m", () -> poseSupplier.get().getY(), null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Path Test 1 Drive Straight " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}