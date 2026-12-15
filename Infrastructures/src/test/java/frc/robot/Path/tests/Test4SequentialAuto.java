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
 * Test 4: Sequential autonomous paths on the real robot.
 * <p>
 * Runs three paths in sequence:
 * 1. (0,0) to (1.5, 0) - forward
 * 2. (1.5, 0) to (1.5, 1.5) - left
 * 3. (1.5, 1.5) to (3, 1.5) - forward
 * Verifies the robot completes all three segments and ends at the final pose.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test4SequentialAuto test = new Test4SequentialAuto(
 *     RobotPose.getInstance()::getEstimatedPose,
 *     chassis::getFieldSpeeds,
 *     chassis::driveFieldRelative,
 *     chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test4SequentialAuto {
    private final Supplier<Pose2d> poseSupplier;
    private final Supplier<ChassisSpeeds> fieldSpeeds;
    private final Consumer<ChassisSpeeds> driveFieldRelative;
    private final Subsystem drive;

    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private int currentPathIndex = 0;
    private FollowPathCommand command;
    private Path[] paths;
    private boolean[] pathCompleted;

    private static final double SEGMENT_TIMEOUT = 8.0; // seconds per segment
    private static final double TOTAL_TIMEOUT = 30.0; // seconds total
    private static final double END_TOLERANCE = 0.20; // meters

    public Test4SequentialAuto(
            Supplier<Pose2d> poseSupplier,
            Supplier<ChassisSpeeds> fieldSpeeds,
            Consumer<ChassisSpeeds> driveFieldRelative,
            Subsystem drive) {
        this.poseSupplier = poseSupplier;
        this.fieldSpeeds = fieldSpeeds;
        this.driveFieldRelative = driveFieldRelative;
        this.drive = drive;
    }

    /** Starts the first path in the sequence. */
    public void start() {
        // Define the 3-segment autonomous
        paths = new Path[] {
            // Segment 1: (0,0) to (1.5, 0)
            new Path(new Point(0, 0), new Point(1.5, 0)),
            // Segment 2: (1.5, 0) to (1.5, 1.5)
            new Path(new Point(1.5, 0), new Point(1.5, 1.5)),
            // Segment 3: (1.5, 1.5) to (3, 1.5)
            new Path(new Point(1.5, 1.5), new Point(3, 1.5))
        };
        pathCompleted = new boolean[paths.length];
        startCurrentPath();
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
    }

    private void startCurrentPath() {
        if (currentPathIndex < paths.length) {
            command = new FollowPathCommand(paths[currentPathIndex], poseSupplier, fieldSpeeds, driveFieldRelative, drive);
            command.initialize();
        }
    }

    /** Call every robot loop. Runs sequential paths. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < TOTAL_TIMEOUT) {
            if (command != null) {
                command.execute();

                if (command.isFinished()) {
                    pathCompleted[currentPathIndex] = true;
                    currentPathIndex++;
                    if (currentPathIndex < paths.length) {
                        startCurrentPath();
                    }
                }
            }
        } else {
            if (command != null) command.end(true);
            finished = true;
            duration = t;
            evaluate();
            logResult();
            return;
        }

        if (currentPathIndex >= paths.length) {
            finished = true;
            duration = t;
            evaluate();
            logResult();
        }
    }

    public boolean isFinished() { return finished; }
    public boolean passed() { return passed; }

    private void evaluate() {
        // Passed if all paths completed and final pose is correct
        boolean allCompleted = true;
        for (boolean completed : pathCompleted) {
            if (!completed) allCompleted = false;
        }

        // Final position should be near (3, 1.5)
        Pose2d finalPose = poseSupplier.get();
        double distanceToFinal = finalPose.getTranslation().getDistance(new Translation2d(3, 1.5));
        boolean atFinalPosition = distanceToFinal < END_TOLERANCE;

        passed = allCompleted && atFinalPosition;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("path/test4/sequentialAuto/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addIntegerProperty("pathsCompleted", () -> {
                    int count = 0;
                    for (boolean c : pathCompleted) if (c) count++;
                    return count;
                }, null);
                builder.addIntegerProperty("totalPaths", () -> paths.length, null);
                builder.addDoubleProperty("finalX m", () -> poseSupplier.get().getX(), null);
                builder.addDoubleProperty("finalY m", () -> poseSupplier.get().getY(), null);
                builder.addDoubleProperty("distanceToTarget m", () ->
                    poseSupplier.get().getTranslation().getDistance(new Translation2d(3, 1.5)), null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Path Test 4 Sequential Auto " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}