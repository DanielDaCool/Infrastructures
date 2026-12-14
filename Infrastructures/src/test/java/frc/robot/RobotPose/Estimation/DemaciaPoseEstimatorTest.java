package frc.robot.RobotPose.Estimation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.wpilibj.Timer;
import org.junit.jupiter.api.Test;

class DemaciaPoseEstimatorTest {

    private static final Translation2d[] MODULE_LOCATIONS = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, -0.3),
        new Translation2d(-0.3, 0.3)
    };

    private static final Matrix<N3, N1> STATE_STD = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});

    private static SwerveModulePosition[] positions(double distance, double angleDeg) {
        SwerveModulePosition[] pos = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            pos[i] = new SwerveModulePosition(distance, Rotation2d.fromDegrees(angleDeg));
        }
        return pos;
    }

    private static Matrix<N3, N1> visionStd(double xyStd) {
        return new Matrix<>(Nat.N3(), Nat.N1(), new double[] {xyStd, xyStd, Double.POSITIVE_INFINITY});
    }

    private DemaciaPoseEstimator newEstimator() {
        return new DemaciaPoseEstimator(MODULE_LOCATIONS, STATE_STD);
    }

    @Test
    void odometryOnlyMovesEstimate() {
        DemaciaPoseEstimator estimator = newEstimator();
        double t = Timer.getFPGATimestamp();

        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t, Rotation2d.kZero, positions(0, 0))));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.1, Rotation2d.kZero, positions(1, 0))));

        Pose2d pose = estimator.getEstimatedPose();
        assertEquals(1, pose.getX(), 1e-3);
        assertEquals(0, pose.getY(), 1e-9);
        assertEquals(0, pose.getRotation().getDegrees(), 1e-6);
    }

    @Test
    void visionCorrectsPosition() {
        DemaciaPoseEstimator estimator = newEstimator();
        double t = Timer.getFPGATimestamp();

        // Drive 1m forward
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t, Rotation2d.kZero, positions(0, 0))));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.1, Rotation2d.kZero, positions(1, 0))));

        // Vision says we're at (1.1, 0) - pulls toward it
        estimator.addVisionMeasurement(
            new Pose2d(1.1, 0, Rotation2d.kZero),
            t + 0.1,
            visionStd(0.05),
            DemaciaPoseEstimator.MeasurementKind.CAMERA
        );

        Pose2d pose = estimator.getEstimatedPose();
        // Should be pulled toward vision (1.1) from odometry (1.0)
        assertTrue(pose.getX() > 1.0 && pose.getX() < 1.1);
    }

    @Test
    void jumpFilterRejectsFarFrame() {
        DemaciaPoseEstimator estimator = newEstimator();
        double t = Timer.getFPGATimestamp();

        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t, Rotation2d.kZero, positions(0, 0))));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.1, Rotation2d.kZero, positions(1, 0))));

        // Vision says we're at (100, 0) - way off
        var result = estimator.addVisionMeasurement(
            new Pose2d(100, 0, Rotation2d.kZero),
            t + 0.1,
            visionStd(0.1),
            DemaciaPoseEstimator.MeasurementKind.CAMERA
        );

        Pose2d pose = estimator.getEstimatedPose();
        // Should stay near odometry (1, 0), not jump to (100, 0)
        assertEquals(1, pose.getX(), 0.5);
        assertEquals(0, pose.getY(), 0.5);
        assertEquals(DemaciaPoseEstimator.VisionResult.REJECTED, result);
    }

    @Test
    void visionWithInfiniteThetaStdDoesNotChangeHeading() {
        DemaciaPoseEstimator estimator = newEstimator();
        double t = Timer.getFPGATimestamp();

        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t, Rotation2d.kZero, positions(0, 0))));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.1, Rotation2d.fromDegrees(90), positions(1, 0))));

        // Vision with infinite theta std dev - should not affect heading
        estimator.addVisionMeasurement(
            new Pose2d(1.1, 0, Rotation2d.fromDegrees(0)),
            t + 0.1,
            visionStd(0.05),
            DemaciaPoseEstimator.MeasurementKind.CAMERA
        );

        Pose2d pose = estimator.getEstimatedPose();
        // Heading should stay at 90 deg from gyro
        assertEquals(90, pose.getRotation().getDegrees(), 1e-6);
    }

    @Test
    void resetPoseClearsHistory() {
        DemaciaPoseEstimator estimator = newEstimator();
        double t = Timer.getFPGATimestamp();

        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t, Rotation2d.kZero, positions(0, 0))));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.1, Rotation2d.kZero, positions(1, 0))));

        estimator.resetPose(new Pose2d(5, 5, Rotation2d.fromDegrees(45)), Rotation2d.fromDegrees(10));

        assertEquals(new Pose2d(5, 5, Rotation2d.fromDegrees(45)), estimator.getEstimatedPose());
    }

    @Test
    void getPoseAtReturnsPastPose() {
        DemaciaPoseEstimator estimator = newEstimator();
        double t = Timer.getFPGATimestamp();

        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t, Rotation2d.kZero, positions(0, 0))));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.1, Rotation2d.kZero, positions(1, 0))));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.2, Rotation2d.kZero, positions(2, 0))));

        Pose2d poseAtT = estimator.getPoseAt(t);
        Pose2d poseAtTPlus01 = estimator.getPoseAt(t + 0.1);

        assertEquals(0, poseAtT.getX(), 1e-3);
        assertEquals(1, poseAtTPlus01.getX(), 1e-3);
    }

    @Test
    void tiltReducesTranslationTrust() {
        DemaciaPoseEstimator estimator = newEstimator();
        double t = Timer.getFPGATimestamp();

        // Drive with tilt > MAX_TILT_RADIANS (25 deg)
        double tilt = Math.toRadians(30);
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t, Rotation2d.kZero, positions(0, 0), tilt)));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.1, Rotation2d.kZero, positions(1, 0), tilt)));

        // With tilt >= 25 deg, translation should be 0
        Pose2d pose = estimator.getEstimatedPose();
        assertEquals(0, pose.getX(), 1e-6);
    }

    @Test
    void tiltBelowMaxScalesTranslation() {
        DemaciaPoseEstimator estimator = newEstimator();
        double t = Timer.getFPGATimestamp();

        // Drive with tilt = 10 deg (below 25 deg max)
        double tilt = Math.toRadians(10);
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t, Rotation2d.kZero, positions(0, 0), tilt)));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.1, Rotation2d.kZero, positions(1, 0), tilt)));

        // Translation scaled by (1 - tilt/max) = 1 - 10/25 = 0.6
        Pose2d pose = estimator.getEstimatedPose();
        assertEquals(0.6, pose.getX(), 1e-2);
    }

    @Test
    void futurePoseExtrapolatesVelocity() {
        DemaciaPoseEstimator estimator = newEstimator();
        double t = Timer.getFPGATimestamp();

        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t, Rotation2d.kZero, positions(0, 0))));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.1, Rotation2d.kZero, positions(1, 0)))); // 10 m/s

        Pose2d future = estimator.getFuturePose(0.5); // 0.5s ahead
        assertEquals(5, future.getX(), 0.5); // 10 m/s * 0.5s = 5m
    }

    @Test
    void peakYawRateReturnsMaxInWindow() {
        DemaciaPoseEstimator estimator = newEstimator();
        double t = Timer.getFPGATimestamp();

        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t, Rotation2d.kZero, positions(0, 0))));
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.1, Rotation2d.fromDegrees(90), positions(0, 0)))); // 90 deg/s
        estimator.addOdometryData(java.util.List.of(
            new DemaciaPoseEstimator.OdometryData(
                t + 0.2, Rotation2d.fromDegrees(180), positions(0, 0)))); // 90 deg/s

        double peak = estimator.getPeakYawRate(t + 0.2, 0.5);
        assertEquals(Math.toRadians(90), peak, 1e-3);
    }
}
