package frc.robot.Path.tests;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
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
 * Test 5: Red alliance path flip on the real robot.
 * <p>
 * Follows a path on the blue side (e.g., from (0,0) to (3, 1.5)).
 * On red alliance, FollowPathCommand should auto-flip the path across the field center.
 * Verifies the robot follows the flipped path correctly.
 * <p>
 * Note: This test reads the actual DriverStation alliance. To test the flip,
 * run it on a red alliance robot or simulate alliance in DriverStation.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test5RedAllianceFlip test = new Test5RedAllianceFlip(
 *     RobotPose.getInstance()::getEstimatedPose,
 *     chassis::getFieldSpeeds,
 *     chassis::driveFieldRelative,
 *     chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test5RedAllianceFlip {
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

    // Blue side path: starts at (0,0), goes to (3, 1.5) - right side of field
    // On red, this should flip to start at (0,0), go to (3, -1.5) - left side
    private static final double TEST_TIMEOUT = 12.0; // seconds
    private static final double MAX_CROSS_TRACK_ERROR = 0.15; // meters (15 cm - more tolerance for flip)

    public Test5RedAllianceFlip(
            Supplier<Pose2d> poseSupplier,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Consumer<ChassisSpeeds> driveFieldRelative,
            Subsystem drive) {
        this.poseSupplier = poseSupplier;
        this.fieldSpeeds = fieldSpeeds;
        this.driveFieldRelative = driveFieldRelative;
        this.drive = drive;
    }

    /** Starts the path - FollowPathCommand handles alliance flip internally. */
    public void start() {
        // Blue-side path from (0,0) to (3, 1.5)
        // On red alliance, FollowPathCommand flips this to (0,0) to (3, -1.5)
        Path path = new Path(new Point(0, 0), new Point(3, 1.5));
        command = new FollowPathCommand(path, poseSupplier, fieldSpeeds, driveFieldRelative, drive);
        command.initialize();
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxCrossTrackError = 0;
    }

    /** Call every robot loop. Runs path follower and checks tracking. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < TEST_TIMEOUT) {
            command.execute();

            // Check cross-track error while path is active
            if (!command.isFinished()) {
                Pose2d pose = poseSupplier.get();
                // Path is along X axis with Y offset
                // Expected Y depends on alliance: +1.5 (blue) or -1.5 (red)
                double expectedY = getExpectedEndY();
                double expectedSlope = expectedY / 3.0; // 1.5/3 = 0.5 or -0.5
                double expectedYAtX = expectedSlope * pose.getX();
                double crossTrackError = Math.abs(pose.getY() - expectedYAtX);
                maxCrossTrackError = Math.max(maxCrossTrackError, crossTrackError);
            }
        } else {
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

    private double getExpectedEndY() {
        // FollowPathCommand flips based on DriverStation alliance
        var alliance = DriverStation.getAlliance();
        if (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red) {
            return -1.5; // Flipped
        }
        return 1.5; // Blue (default)
    }

    public boolean isFinished() { return finished; }
    public boolean passed() { return passed; }

    private void evaluate() {
        // Passed if path completed and cross-track error stayed within tolerance
        Pose2d finalPose = poseSupplier.get();
        double expectedY = getExpectedEndY();
        double distanceToEnd = finalPose.getTranslation().getDistance(new Translation2d(3, expectedY));
        boolean reachedEnd = distanceToEnd < 0.30; // 30 cm from end (more tolerance)
        passed = reachedEnd && maxCrossTrackError < MAX_CROSS_TRACK_ERROR;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        var alliance = DriverStation.getAlliance();
        String allianceStr = alliance.isPresent() ? alliance.get().toString() : "Unknown";
        double expectedY = getExpectedEndY();

        PoseLogger.get().putData("path/test5/redAllianceFlip/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addStringProperty("alliance", () -> allianceStr, null);
                builder.addDoubleProperty("maxCrossTrackError m", () -> maxCrossTrackError, null);
                builder.addDoubleProperty("expectedEndY m", () -> expectedY, null);
                builder.addDoubleProperty("finalX m", () -> poseSupplier.get().getX(), null);
                builder.addDoubleProperty("finalY m", () -> poseSupplier.get().getY(), null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Path Test 5 Red Alliance Flip " + status + " (" + allianceStr + ")",
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}