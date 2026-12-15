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
 * Test 6: drive accel feed-forward smooth ramp on the real robot.
 * <p>
 * Ramps speed up and verifies driveAccelerations follow smoothly.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test6DriveAccelFF test = new Test6DriveAccelFF(
 *     chassis::getPose, chassis::getFieldSpeeds, chassis::getModuleStates, chassis::driveFieldRelative, chassis);
 * test.start();              // call once, e.g. autonomousInit
 * test.periodic();           // call every loop, e.g. robotPeriodic
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test6DriveAccelFF {
    private final Supplier<Pose2d> pose;
    private final Supplier<ChassisSpeeds> fieldSpeeds;
    private final Supplier<SwerveModuleState[]> moduleStates;
    private final Consumer<ChassisSpeeds> driveField;
    private final Subsystem drive;

    private DemaciaKinematics kinematics;
    private boolean started = false;
    private boolean finished = false;
    private boolean passed = false;
    private double startTime = 0;
    private double duration = 0;
    private double maxAccel = 0;
    private double maxAccelChange = 0;
    private double prevAccel = 0;
    private boolean firstSample = true;

    private static final double MAX_SPEED = 3.0; // m/s
    private static final double RAMP_TIME = 3.0; // seconds
    private static final double HOLD_TIME = 1.0; // seconds
    private static final double MAX_ALLOWED_ACCEL = 15.0; // m/s^2
    private static final double MAX_ACCEL_JERK = 100.0; // m/s^3

    public Test6DriveAccelFF(Supplier<Pose2d> pose, Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<SwerveModuleState[]> moduleStates, Consumer<ChassisSpeeds> driveField, Subsystem drive) {
        this.pose = pose;
        this.fieldSpeeds = fieldSpeeds;
        this.moduleStates = moduleStates;
        this.driveField = driveField;
        this.drive = drive;
    }

    /** Ramps speed and checks drive acceleration feed-forward. */
    public void start() {
        RobotPose.getInstance().resetPose(new Pose2d(0, 0, Rotation2d.kZero));
        kinematics = new DemaciaKinematics(
                new Translation2d(0.3, 0.3),
                new Translation2d(0.3, -0.3),
                new Translation2d(-0.3, 0.3),
                new Translation2d(-0.3, -0.3));
        started = true;
        finished = false;
        passed = false;
        startTime = Timer.getFPGATimestamp();
        maxAccel = 0;
        maxAccelChange = 0;
        prevAccel = 0;
        firstSample = true;
    }

    /** Call every robot loop. Ramps and checks feed-forward. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < RAMP_TIME) {
            double speed = MAX_SPEED * (t / RAMP_TIME);
            driveField.accept(new ChassisSpeeds(speed, 0, 0));
        } else if (t < RAMP_TIME + HOLD_TIME) {
            driveField.accept(new ChassisSpeeds(MAX_SPEED, 0, 0));
        } else {
            driveField.accept(new ChassisSpeeds(0, 0, 0));
            finished = true;
            duration = t;
            evaluate();
            logResult();
            return;
        }

        double[] accels = kinematics.getDriveAccelerations();
        for (double a : accels) {
            maxAccel = Math.max(maxAccel, Math.abs(a));
            if (!firstSample) {
                maxAccelChange = Math.max(maxAccelChange, Math.abs(a - prevAccel));
            }
            prevAccel = a;
        }
        firstSample = false;
    }

    public boolean isFinished() { return finished; }
    public boolean passed() { return passed; }

    private void evaluate() {
        passed = maxAccel < MAX_ALLOWED_ACCEL && maxAccelChange < MAX_ACCEL_JERK * 0.02;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("kinematics/test6/driveAccelFF/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxAccel m/s^2", () -> maxAccel, null);
                builder.addDoubleProperty("maxAccelChange m/s^3", () -> maxAccelChange, null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Kinematics Test 6 Drive Accel FF " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}
