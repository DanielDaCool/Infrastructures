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
 * Test 9: standing still holds angles on the real robot.
 * <p>
 * Commands zero speed and verifies module angles do not drift.
 * <p>
 * Wire it into robot code:
 * <pre>
 * Test9StandingStillHoldsAngles test = new Test9StandingStillHoldsAngles(
 *     chassis::getPose, chassis::getFieldSpeeds, chassis::getModuleStates, chassis::driveFieldRelative, chassis);
 * test.start();
 * test.periodic();
 * if (test.isFinished()) { ... } // check test.passed()
 * </pre>
 */
public final class Test9StandingStillHoldsAngles {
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
    private double maxAngleDrift = 0;
    private Rotation2d[] initialAngles = new Rotation2d[4];
    private boolean captured = false;

    private static final double SETTLE_TIME = 1.0; // seconds
    private static final double TEST_DURATION = 5.0; // seconds
    private static final double MAX_ALLOWED_DRIFT = Math.toRadians(2.0); // 2 degrees

    public Test9StandingStillHoldsAngles(Supplier<Pose2d> pose, Supplier<ChassisSpeeds> fieldSpeeds,
            Supplier<SwerveModuleState[]> moduleStates, Consumer<ChassisSpeeds> driveField, Subsystem drive) {
        this.pose = pose;
        this.fieldSpeeds = fieldSpeeds;
        this.moduleStates = moduleStates;
        this.driveField = driveField;
        this.drive = drive;
    }

    /** Stops and checks angles hold. */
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
        maxAngleDrift = 0;
        captured = false;
    }

    /** Call every loop. Stops and checks angle drift. */
    public void periodic() {
        if (!started || finished) return;

        double t = Timer.getFPGATimestamp() - startTime;

        if (t < SETTLE_TIME) {
            // Wait for modules to settle
            driveField.accept(new ChassisSpeeds(0, 0, 0));
        } else if (!captured) {
            // Capture initial angles after settle
            SwerveModuleState[] states = moduleStates.get();
            if (states != null && states.length == 4) {
                for (int i = 0; i < 4; i++) {
                    initialAngles[i] = states[i].angle;
                }
                captured = true;
            }
        } else if (t < SETTLE_TIME + TEST_DURATION) {
            // Hold zero and measure drift
            driveField.accept(new ChassisSpeeds(0, 0, 0));

            SwerveModuleState[] states = moduleStates.get();
            if (states != null && states.length == 4) {
                for (int i = 0; i < 4; i++) {
                    double diff = Math.abs(states[i].angle.minus(initialAngles[i]).getRadians());
                    maxAngleDrift = Math.max(maxAngleDrift, diff);
                }
            }
        } else {
            driveField.accept(new ChassisSpeeds(0, 0, 0));
            finished = true;
            duration = t;
            evaluate();
            logResult();
            return;
        }
    }

    public boolean isFinished() { return finished; }
    public boolean passed() { return passed; }

    private void evaluate() {
        passed = maxAngleDrift < MAX_ALLOWED_DRIFT;
    }

    private void logResult() {
        String status = passed ? "PASSED" : "FAILED";
        PoseLogger.get().putData("kinematics/test9/standingStill/result", new Sendable() {
            @Override
            public void initSendable(SendableBuilder builder) {
                builder.addStringProperty("status", () -> status, null);
                builder.addDoubleProperty("maxAngleDrift rad", () -> maxAngleDrift, null);
                builder.addDoubleProperty("maxAngleDrift deg", () -> Math.toDegrees(maxAngleDrift), null);
                builder.addDoubleProperty("duration s", () -> duration, null);
            }
        });
        PoseLogger.get().alert("Kinematics Test 9 Standing Still Holds Angles " + status,
                passed ? AlertType.kWarning : AlertType.kError, !passed);
    }
}
