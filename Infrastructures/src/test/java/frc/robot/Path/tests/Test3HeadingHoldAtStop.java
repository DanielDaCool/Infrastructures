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
 * Test 3: Heading hold at stop point on the real robot.
 * <p>
 * Follows a path with a stop point at (1.5, 0) with 1 second dwell and heading hold to 90°.
 * Verifies the robot rotates to and holds the specified heading during the stop.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test3HeadingHoldAtStop test = new Test3HeadingHoldAtStop(
 *     RobotPose.getInstance()::getEstimatedPose,
 *     chassis::getFieldSpeeds,
 *     chassis::driveFieldRelative,
 *     chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test3HeadingHoldAtStop {
    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisSpeeds> fieldSpeeds;
    private final Consumer<ChassisSpeeds> driveFieldRelative;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private double maxHeadingError = 0;
    private boolean enteredStopZone = false;
    private boolean stopped = false;
    private FollowPathCommand command;

    private static final double STOP_POINT_X = 1.5;
    private static final double HOLD_HEADING_DEG = 90.0;
    private static final Rotation2d HOLD_HEADING = Rotation2d.fromDegrees(HOLD_HEADING_DEG);
    private static final double STOP_ZONE_RADIUS = 0.30; // meters
    private static final double HEADING_TOLERANCE_DEG = 5.0; // degrees
    private static final double MAX_SPEED_AT_STOP = 0.10; // m/s
    private static final double TEST_TIMEOUT = 15.0; // seconds

    public Test3HeadingHoldAtStop(
            Supplier<Pose2d> poseSupplier,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Consumer<ChassisSpeeds> driveFieldRelative,
            Subsystem drive) {
        this.poseSupplier = poseSupplier;
        this.fieldSpeeds = fieldSpeeds;
        this.driveFieldRelative = driveFieldRelative;
        this.drive = drive;
    }

    /** Starts the path with stop point and heading hold. */
    public void start() {
        // Path from (0,0) to (3,0) with stop at (1.5, 0) holding 90° for 1s
        Path path = new Path(new Point(0, 0), new Point(STOP_POINT_X, 0).stop(1.0).withAngle(HOLD_HEADING), new Point(3, 0));
        command = new FollowPathCommand(path, poseSupplier, fieldSpeeds, driveFieldRelative, drive);
        command.initialize();
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxHeadingError = 0;
        enteredStopZone = false;
        stopped = false;
    }

    /** Call every robot loop. Runs path follower and checks heading hold. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < TEST_TIMEOUT) {
            command.execute();

            Pose2d pose = poseSupplier.get();
            ChassisSpeeds speeds = fieldSpeeds.get();
            double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
            double distToStop = pose.getTranslation().getDistance(new Translation2d(STOP_POINT_X, 0));

            // Check if we're in the stop zone
            if (distToStop < STOP_ZONE_RADIUS) {
                enteredStopZone = true;

                // While in stop zone, check heading
                if (speed < MAX_SPEED_AT_STOP) {
                    stopped = true;
                    double headingError = Math.abs(pose.getRotation().minus(HOLD_HEADING).getDegrees());
                    maxHeadingError = Math.max(maxHeadingError, headingError);
                }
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

    public boolean isFinished() { return finished; }
    public boolean passed() { return passed; }

    private void evaluate() {
        // Passed if: entered stop zone, stopped, and heading held within tolerance
        boolean enteredStop = enteredStopZone;
        boolean actuallyStopped = stopped;
        boolean headingHeld = maxHeadingError < HEADING_TOLERANCE_DEG;

        // Also check we reached the end
        Pose2d finalPose = poseSupplier.get();
        double distanceToEnd = finalPose.getTranslation().getDistance(new Translation2d(3, 0));
        boolean reachedEnd = distanceToEnd < 0.20;

        passed = enteredStop && actuallyStopped && headingHeld && reachedEnd;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("path/test3/headingHold/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxHeadingError deg", () -> maxHeadingError, null);
                builder.addDoubleProperty("targetHeading deg", () -> HOLD_HEADING_DEG, null);
                builder.addBooleanProperty("enteredStopZone", () -> enteredStopZone, null);
                builder.addBooleanProperty("stopped", () -> stopped, null);
                builder.addDoubleProperty("finalX m", () -> poseSupplier.get().getX(), null);
                builder.addDoubleProperty("finalY m", () -> poseSupplier.get().getY(), null);
                builder.addDoubleProperty("finalHeading deg", () -> poseSupplier.get().getRotation().getDegrees(), null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Path Test 3 Heading Hold At Stop " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}