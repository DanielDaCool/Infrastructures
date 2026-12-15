package frc.robot.Path.tests;

import edu.wpi.first.math.geometry.Pose2d;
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
 * Test 2: Stop points with dwell time on the real robot.
 * <p>
 * Follows a path with a stop point at (1.5, 0) with 1 second dwell.
 * Verifies the robot stops and waits at the stop point.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test2StopPoints test = new Test2StopPoints(
 *     RobotPose.getInstance()::getEstimatedPose,
 *     chassis::getFieldSpeeds,
 *     chassis::driveFieldRelative,
 *     chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test2StopPoints {
    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisSpeeds> fieldSpeeds;
    private final Consumer<ChassisSpeeds> driveFieldRelative;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private double maxSpeedAtStop = 0;
    private double stopDurationMeasured = 0;
    private boolean enteredStopZone = false;
    private double stopEnterTime = 0;
    private FollowPathCommand command;

    private static final double STOP_POINT_X = 1.5;
    private static final double STOP_ZONE_RADIUS = 0.30; // meters
    private static final double EXPECTED_DWELL = 1.0; // seconds
    private static final double DWELL_TOLERANCE = 0.30; // seconds
    private static final double MAX_SPEED_AT_STOP = 0.10; // m/s
    private static final double TEST_TIMEOUT = 15.0; // seconds

    public Test2StopPoints(
            Supplier<Pose2d> poseSupplier,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Consumer<ChassisSpeeds> driveFieldRelative,
            Subsystem drive) {
        this.poseSupplier = poseSupplier;
        this.fieldSpeeds = fieldSpeeds;
        this.driveFieldRelative = driveFieldRelative;
        this.drive = drive;
    }

    /** Starts the path with stop point. */
    public void start() {
        // Path from (0,0) to (3,0) with stop point at (1.5, 0) with 1s dwell
        Path path = new Path(new Point(0, 0), new Point(1.5, 0).stop(1.0), new Point(3, 0));
        command = new FollowPathCommand(path, poseSupplier, fieldSpeeds, driveFieldRelative, drive);
        command.initialize();
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxSpeedAtStop = 0;
        stopDurationMeasured = 0;
        enteredStopZone = false;
        stopEnterTime = 0;
    }

    /** Call every robot loop. Runs path follower and checks stop behavior. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < TEST_TIMEOUT) {
            command.execute();
            double progress = command.progress();

            Pose2d pose = poseSupplier.get();
            ChassisSpeeds speeds = fieldSpeeds.get();
            double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
            double distToStop = pose.getTranslation().getDistance(new Translation2d(STOP_POINT_X, 0));

            // Check if we're in the stop zone
            if (distToStop < STOP_ZONE_RADIUS) {
                maxSpeedAtStop = Math.max(maxSpeedAtStop, speed);

                if (!enteredStopZone) {
                    enteredStopZone = true;
                    stopEnterTime = Timer.getFPGATimestamp();
                }
            } else if (enteredStopZone && distToStop > STOP_ZONE_RADIUS * 2) {
                // Exited stop zone
                stopDurationMeasured = Timer.getFPGATimestamp() - stopEnterTime;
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
        // Passed if: entered stop zone, speed was near zero, dwell time was ~1 second
        boolean enteredStop = enteredStopZone;
        boolean speedNearZero = maxSpeedAtStop < MAX_SPEED_AT_STOP;
        boolean dwellCorrect = Math.abs(stopDurationMeasured - EXPECTED_DWELL) < DWELL_TOLERANCE;

        // Also check we reached the end
        Pose2d finalPose = poseSupplier.get();
        double distanceToEnd = finalPose.getTranslation().getDistance(new Translation2d(3, 0));
        boolean reachedEnd = distanceToEnd < 0.20;

        passed = enteredStop && speedNearZero && dwellCorrect && reachedEnd;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("path/test2/stopPoints/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxSpeedAtStop m/s", () -> maxSpeedAtStop, null);
                builder.addDoubleProperty("stopDurationMeasured s", () -> stopDurationMeasured, null);
                builder.addDoubleProperty("expectedDwell s", () -> EXPECTED_DWELL, null);
                builder.addBooleanProperty("enteredStopZone", () -> enteredStopZone, null);
                builder.addDoubleProperty("finalX m", () -> poseSupplier.get().getX(), null);
                builder.addDoubleProperty("finalY m", () -> poseSupplier.get().getY(), null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Path Test 2 Stop Points " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}