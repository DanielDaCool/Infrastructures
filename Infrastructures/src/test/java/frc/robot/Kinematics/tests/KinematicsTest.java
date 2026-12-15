package frc.robot.Kinematics.tests;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.Kinematics.DemaciaKinematics;
import frc.robot.RobotPose.PoseLogger;
import frc.robot.RobotPose.RobotPose;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * Base class for Kinematics real-robot integration tests.
 * <p>
 * Each test holds the chassis suppliers/consumers, runs a start/periodic loop,
 * and reports PASSED or FAILED through PoseLogger.
 * <p>
 * Wire a test into robot code:
 * <pre>
 * MyKinematicsTest test = new MyKinematicsTest(
 *     chassis::getPose, chassis::getFieldSpeeds, chassis::getModuleStates,
 *     chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public abstract class KinematicsTest {
    protected final Supplier<Pose2d> pose;
    protected final Supplier<ChassisSpeeds> fieldSpeeds;
    protected final Supplier<SwerveModuleState[]> moduleStates;
    protected final Consumer<ChassisSpeeds> driveField;
    protected final Subsystem drive;

    protected DemaciaKinematics kinematics;

    protected boolean started = false;
    protected boolean finished = false;
    protected boolean passed = false;
    protected double startTime = 0;
    protected double duration = 0;

    public KinematicsTest(Supplier<Pose2d> pose, Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<SwerveModuleState[]> moduleStates, Consumer<ChassisSpeeds> driveField,
            Subsystem drive) {
        this.pose = pose;
        this.fieldSpeeds = fieldSpeeds;
        this.moduleStates = moduleStates;
        this.driveField = driveField;
        this.drive = drive;
    }

    /** Call once to start the test (for example from autonomousInit). */
    public abstract void start();

    /** Call every robot loop (for example from robotPeriodic). */
    public abstract void periodic();

    public boolean isFinished() {
        return finished;
    }

    public boolean passed() {
        return passed;
    }

    /** Seconds since {@link #start()} was called. */
    protected double elapsed() {
        return Timer.getFPGATimestamp() - startTime;
    }

    /** Publish the result to the dashboard and log an alert. */
    protected void logResult(String testName, String key, Sendable data) {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData(key, data);
        PoseLogger.get().alert("Kinematics " + testName + " " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}
