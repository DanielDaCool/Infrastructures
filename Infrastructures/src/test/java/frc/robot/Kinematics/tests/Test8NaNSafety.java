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
 * Test 8: NaN safety on the real robot.
 * <p>
 * Feeds NaN and infinite speeds and checks the robot does not crash
 * and returns to normal operation after bad input.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test8NaNSafety test = new Test8NaNSafety(
 *     chassis::getPose, chassis::getFieldSpeeds, chassis::getModuleStates,
 *     chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test8NaNSafety extends KinematicsTest {
    private static final Translation2d[] MODULE_POSITIONS = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, 0.3),
        new Translation2d(-0.3, -0.3)};

    private static final double DRIVE_SPEED = 1.5; // m/s
    private static final double BAD_TIME = 1.0; // seconds of bad input
    private static final double GOOD_TIME = 1.0; // seconds of good input after bad

    private boolean survivedBadInput = false;
    private boolean recovered = false;
    private double maxSpeedAfterRecovery = 0;

    public Test8NaNSafety(Supplier<Pose2d> pose, Supplier<ChassisSpeeds> fieldSpeeds,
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
        survivedBadInput = false;
        recovered = false;
        maxSpeedAfterRecovery = 0;
    }

    /** Feeds bad then good input and checks the robot keeps running. */
    @Override
    public void periodic() {
        if (!started || finished) return;

        double t = elapsed();

        if (t < BAD_TIME) {
            // NaN and infinite speeds: should not crash
            driveField.accept(new ChassisSpeeds(Double.NaN, Double.POSITIVE_INFINITY, 0));
            survivedBadInput = true;
        } else if (t < BAD_TIME + GOOD_TIME) {
            // Good input again: robot should recover and drive normally
            driveField.accept(new ChassisSpeeds(DRIVE_SPEED, 0, 0));
            recovered = true;
        } else {
            driveField.accept(new ChassisSpeeds(0, 0, 0));
            finished = true;
            duration = t;
            evaluate();
            logResult();
            return;
        }

        if (recovered) {
            SwerveModuleState[] actual = moduleStates.get();
            for (SwerveModuleState state : actual) {
                maxSpeedAfterRecovery = Math.max(maxSpeedAfterRecovery,
                        Math.abs(state.speedMetersPerSecond));
            }
        }
    }

    public boolean isFinished() {
        return finished;
    }

    public boolean passed() {
        return passed;
    }

    private void evaluate() {
        passed = survivedBadInput && recovered && maxSpeedAfterRecovery > 0.5;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("kinematics/test8/nanSafety/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxSpeedAfterRecovery m/s", () -> maxSpeedAfterRecovery, null);
                builder.addBooleanProperty("survivedBadInput", () -> survivedBadInput, null);
                builder.addBooleanProperty("recovered", () -> recovered, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Kinematics Test 8 NaN Safety " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}
