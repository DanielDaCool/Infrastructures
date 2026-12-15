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
 * Test 3: drive plus spin (curved path) on the real robot.
 * <p>
 * Drives combined vx+omega and checks that module states match the
 * kinematics prediction.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test3DriveAndSpin test = new Test3DriveAndSpin(
 *     chassis::getPose, chassis::getFieldSpeeds, chassis::getModuleStates,
 *     chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test3DriveAndSpin extends KinematicsTest {
    private static final Translation2d[] MODULE_POSITIONS = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, 0.3),
        new Translation2d(-0.3, -0.3)};

    private static final double DRIVE_SPEED = 1.5; // m/s
    private static final double OMEGA = 1.0; // rad/s
    private static final double DRIVE_TIME = 2.0; // seconds
    private static final double ANGLE_TOLERANCE_DEG = 5.0;
    private static final double SPEED_TOLERANCE = 0.10; // m/s

    private double maxAngleErrDeg = 0;
    private double maxSpeedErr = 0;

    public Test3DriveAndSpin(Supplier<Pose2d> pose, Supplier<ChassisSpeeds> fieldSpeeds,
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
        maxAngleErrDeg = 0;
        maxSpeedErr = 0;
    }

    /** Drives a curved path and checks module states each loop. */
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

        SwerveModuleState[] expected = kinematics.toWpilibModuleStates(
                new ChassisSpeeds(DRIVE_SPEED, 0, OMEGA));
        SwerveModuleState[] actual = moduleStates.get();

        for (int i = 0; i < actual.length; i++) {
            double angleErr = Math.toDegrees(
                    expected[i].angle.minus(actual[i].angle).getRadians());
            double speedErr = Math.abs(expected[i].speedMetersPerSecond
                    - actual[i].speedMetersPerSecond);
            maxAngleErrDeg = Math.max(maxAngleErrDeg, Math.abs(angleErr));
            maxSpeedErr = Math.max(maxSpeedErr, speedErr);
        }
    }

    public boolean isFinished() {
        return finished;
    }

    public boolean passed() {
        return passed;
    }

    private void evaluate() {
        passed = maxAngleErrDeg < ANGLE_TOLERANCE_DEG && maxSpeedErr < SPEED_TOLERANCE;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("kinematics/test3/driveAndSpin/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxAngleErr deg", () -> maxAngleErrDeg, null);
                builder.addDoubleProperty("maxSpeedErr m/s", () -> maxSpeedErr, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Kinematics Test 3 Drive And Spin " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}
