package frc.robot.Kinematics.tests;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc.robot.Kinematics.DemaciaKinematics;
import frc.robot.Kinematics.KinematicsConfig;
import frc.robot.RobotPose.PoseLogger;
import frc.robot.RobotPose.RobotPose;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * Test 5: desaturation cap at max speed on the real robot.
 * <p>
 * Commands more speed than a module can produce and checks that the
 * fastest module is capped at maxAllowedModuleVelocity.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test5Desaturation test = new Test5Desaturation(
 *     chassis::getPose, chassis::getFieldSpeeds, chassis::getModuleStates,
 *     chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test5Desaturation extends KinematicsTest {
    private static final Translation2d[] MODULE_POSITIONS = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, 0.3),
        new Translation2d(-0.3, -0.3)};

    private static final double COMMAND_SPEED = 8.0; // m/s (more than a module can do)
    private static final double DRIVE_TIME = 2.0; // seconds
    private static final double SPEED_TOLERANCE = 0.10; // m/s

    private double maxModuleSpeed = 0;

    public Test5Desaturation(Supplier<Pose2d> pose, Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<SwerveModuleState[]> moduleStates, Consumer<ChassisSpeeds> driveField,
            Subsystem drive) {
        super(pose, fieldSpeeds, moduleStates, driveField, drive);
    }

    /** Resets the pose and prepares the kinematics model. */
    @Override
    public void start() {
        RobotPose.getInstance().resetPose(new Pose2d(0, 0, Rotation2d.kZero));
        kinematics = new DemaciaKinematics(new KinematicsConfig(), MODULE_POSITIONS);
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxModuleSpeed = 0;
    }

    /** Drives fast and checks that module speeds are capped. */
    @Override
    public void periodic() {
        if (!started || finished) return;

        double t = elapsed();

        if (t < DRIVE_TIME) {
            driveField.accept(new ChassisSpeeds(COMMAND_SPEED, 0, 0));
        } else {
            driveField.accept(new ChassisSpeeds(0, 0, 0));
            finished = true;
            duration = t;
            evaluate();
            logResult();
            return;
        }

        SwerveModuleState[] actual = moduleStates.get();
        for (SwerveModuleState state : actual) {
            maxModuleSpeed = Math.max(maxModuleSpeed, Math.abs(state.speedMetersPerSecond));
        }
    }

    public boolean isFinished() {
        return finished;
    }

    public boolean passed() {
        return passed;
    }

    private void evaluate() {
        double cap = kinematics.getModuleCount() > 0
                ? new KinematicsConfig().maxAllowedModuleVelocity : 0;
        passed = maxModuleSpeed < cap + SPEED_TOLERANCE;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("kinematics/test5/desaturation/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxModuleSpeed m/s", () -> maxModuleSpeed, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Kinematics Test 5 Desaturation " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}
