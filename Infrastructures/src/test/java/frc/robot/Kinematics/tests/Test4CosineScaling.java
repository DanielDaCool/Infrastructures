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
import frc.robot.RobotPose.PoseLogger;
import frc.robot.RobotPose.RobotPose;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * Test 4: cosine scaling at module limits on the real robot.
 * <p>
 * Drives sideways (vy) so the modules sit at 90 degrees, where cosine
 * scaling should cut their speed toward zero.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test4CosineScaling test = new Test4CosineScaling(
 *     chassis::getPose, chassis::getFieldSpeeds, chassis::getModuleStates,
 *     chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test4CosineScaling extends KinematicsTest {
    private static final Translation2d[] MODULE_POSITIONS = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, 0.3),
        new Translation2d(-0.3, -0.3)};

    private static final double SIDE_SPEED = 2.0; // m/s
    private static final double DRIVE_TIME = 2.0; // seconds
    private static final double MAX_SPEED_AT_LIMIT = 0.30; // m/s

    private double maxSpeed = 0;

    public Test4CosineScaling(Supplier<Pose2d> pose, Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<SwerveModuleState[]> moduleStates, Consumer<ChassisSpeeds> driveField,
            Subsystem drive) {
        super(pose, fieldSpeeds, moduleStates, driveField, drive);
    }

    /** Resets the pose and prepares the kinematics model. */
    @Override
    public void start() {
        RobotPose.getInstance().resetPose(new Pose2d(0, 0, Rotation2d.kZero));
        kinematics = new DemaciaKinematics(MODULE_POSITIONS);
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxSpeed = 0;
    }

    /** Drives sideways and checks that module speeds are scaled down. */
    @Override
    public void periodic() {
        if (!started || finished) return;

        double t = elapsed();

        if (t < DRIVE_TIME) {
            driveField.accept(new ChassisSpeeds(0, SIDE_SPEED, 0));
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
            maxSpeed = Math.max(maxSpeed, Math.abs(state.speedMetersPerSecond));
        }
    }

    public boolean isFinished() {
        return finished;
    }

    public boolean passed() {
        return passed;
    }

    private void evaluate() {
        passed = maxSpeed < MAX_SPEED_AT_LIMIT;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("kinematics/test4/cosineScaling/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxSpeed m/s", () -> maxSpeed, null);
                builder.addDoubleProperty("expectedMaxSpeed m/s", () -> MAX_SPEED_AT_LIMIT, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Kinematics Test 4 Cosine Scaling " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}
