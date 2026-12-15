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
 * Test 7: steer accel feed-forward smooth angle changes on the real robot.
 * <p>
 * Drives a curved path (vx + omega) so modules must continuously steer,
 * and checks that steer velocities stay within the max steer rate.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test7SteerAccelFF test = new Test7SteerAccelFF(
 *     chassis::getPose, chassis::getFieldSpeeds, chassis::getModuleStates,
 *     chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test7SteerAccelFF extends KinematicsTest {
    private static final Translation2d[] MODULE_POSITIONS = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, 0.3),
        new Translation2d(-0.3, -0.3)};

    private static final double DRIVE_SPEED = 1.0; // m/s
    private static final double OMEGA = 1.5; // rad/s
    private static final double DRIVE_TIME = 2.0; // seconds
    private static final double MAX_STEER_RATE = 12.0; // rad/s

    private double maxSteerVelocity = 0;
    private boolean sampled = false;

    public Test7SteerAccelFF(Supplier<Pose2d> pose, Supplier<ChassisSpeeds> fieldSpeeds,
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
        maxSteerVelocity = 0;
        sampled = false;
    }

    /** Drives a curved path and checks steer velocities each loop. */
    @Override
    public void periodic() {
        if (!started || finished) return;

        double t = elapsed();

        if (t < DRIVE_TIME) {
            driveField.accept(new ChassisSpeeds(DRIVE_SPEED, 0, OMEGA));
        } else {
            driveField.accept(new ChassisSpeeds(0, 0, 0));
            finished = true;
            duration = t;
            evaluate();
            logResult();
            return;
        }

        double[] steerVelocities = kinematics.getSteerVelocities();
        for (double v : steerVelocities) {
            maxSteerVelocity = Math.max(maxSteerVelocity, Math.abs(v));
        }
        sampled = true;
    }

    public boolean isFinished() {
        return finished;
    }

    public boolean passed() {
        return passed;
    }

    private void evaluate() {
        passed = sampled && maxSteerVelocity <= MAX_STEER_RATE;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("kinematics/test7/steerAccelFF/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxSteerVelocity rad/s", () -> maxSteerVelocity, null);
                builder.addDoubleProperty("maxAllowed rad/s", () -> MAX_STEER_RATE, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Kinematics Test 7 Steer Accel FF " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}
