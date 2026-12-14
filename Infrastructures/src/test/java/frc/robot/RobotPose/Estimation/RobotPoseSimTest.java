package frc.robot.RobotPose.Estimation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.sim.SimClock;
import frc.robot.sim.SwerveSim;
import frc.robot.sim.SwerveSimConfig;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

class RobotPoseSimTest {

    private static SwerveSimConfig makeConfig() {
        SwerveSimConfig cfg = SwerveSimConfig.defaults();
        cfg.seed = 42;
        cfg.withIdealSensors();
        cfg.withPerfectActuators(true);
        return cfg;
    }

    private static SwerveModuleState[] makeStates(SwerveSim sim, double vx, double vy, double omega) {
        int n = sim.getConfig().moduleCount();
        SwerveModuleState[] states = new SwerveModuleState[n];
        double freeSpeed = sim.getConfig().driveFreeSpeed();
        var kin = new edu.wpi.first.math.kinematics.SwerveDriveKinematics(sim.getConfig().modulePositions);
        var speeds = new edu.wpi.first.math.kinematics.ChassisSpeeds(vx, vy, omega);
        SwerveModuleState[] s = kin.toSwerveModuleStates(speeds);
        for (int i = 0; i < n; i++) {
            s[i].optimize(sim.getMeasuredModuleStates()[i].angle);
            s[i].cosineScale(sim.getMeasuredModuleStates()[i].angle);
        }
        return s;
    }

    @AfterEach
    void cleanup() {
        DriverStationSim.resetData();
    }

    @Test
    void odometryTracksSimPerfectlyWithIdealSensors() {
        try (SimClock clock = SimClock.start()) {
            SwerveSimConfig cfg = makeConfig();
            SwerveSim sim = new SwerveSim(cfg, clock);
            sim.resetPose(new Pose2d(2, 3, Rotation2d.fromDegrees(45)));

            // Odometry with same module locations, small state std dev
            DemaciaOdometry odometry = new DemaciaOdometry(cfg.modulePositions);

            // First update: stores baseline
            odometry.updateOdometry(sim.getGyroYaw(), sim.getMeasuredModulePositions());

            // Drive forward for 1 second
            for (int i = 0; i < 50; i++) {
                sim.step(makeStates(sim, 1.0, 0, 0));
                odometry.updateOdometry(sim.getGyroYaw(), sim.getMeasuredModulePositions());
            }

            Pose2d simPose = sim.getTruePose();
            Pose2d odoPose = odometry.getOdometryPose();
            assertEquals(simPose.getX(), odoPose.getX(), 0.01, "x matches");
            assertEquals(simPose.getY(), odoPose.getY(), 0.01, "y matches");
            assertEquals(simPose.getRotation().getRadians(), odoPose.getRotation().getRadians(), 0.01, "heading matches");
        }
    }

    @Test
    void poseEstimatorFusesOdometryAndVision() {
        try (SimClock clock = SimClock.start()) {
            SwerveSimConfig cfg = makeConfig();
            SwerveSim sim = new SwerveSim(cfg, clock);
            sim.resetPose(new Pose2d(0, 0, Rotation2d.kZero));

            // Pose estimator: odometry trusts state std dev 0.1m, 0.1m, 0.1rad
            Matrix<N3, N1> stateStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
            DemaciaPoseEstimator estimator = new DemaciaPoseEstimator(cfg.modulePositions, stateStd);

            // First odometry sample
            estimator.addOdometryData(java.util.List.of(
                new DemaciaPoseEstimator.OdometryData(
                    clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                )
            ));

            // Drive forward 2 meters
            for (int i = 0; i < 100; i++) {
                sim.step(makeStates(sim, 1.0, 0, 0));
                estimator.addOdometryData(java.util.List.of(
                    new DemaciaPoseEstimator.OdometryData(
                        clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                    )
                ));
            }

            // Vision measurement: robot at (2, 0) with std dev 0.05m
            Matrix<N3, N1> visionStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.05, 0.05, Double.POSITIVE_INFINITY});
            Pose2d visionPose = new Pose2d(2.0, 0.0, Rotation2d.kZero);
            estimator.addVisionMeasurement(visionPose, clock.now(), visionStd);

            // The estimator should be pulled toward the vision measurement
            Pose2d estimated = estimator.getEstimatedPose();
            assertTrue(estimated.getX() > 1.8 && estimated.getX() < 2.1, "x pulled toward vision: " + estimated.getX());
            assertEquals(0.0, estimated.getY(), 0.1, "y unchanged");
        }
    }

    @Test
    void poseEstimatorRejectsJumpFilter() {
        try (SimClock clock = SimClock.start()) {
            SwerveSimConfig cfg = makeConfig();
            SwerveSim sim = new SwerveSim(cfg, clock);
            sim.resetPose(new Pose2d(0, 0, Rotation2d.kZero));

            Matrix<N3, N1> stateStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
            DemaciaPoseEstimator estimator = new DemaciaPoseEstimator(cfg.modulePositions, stateStd);

            estimator.addOdometryData(java.util.List.of(
                new DemaciaPoseEstimator.OdometryData(
                    clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                )
            ));

            // Drive to (2, 0)
            for (int i = 0; i < 100; i++) {
                sim.step(makeStates(sim, 1.0, 0, 0));
                estimator.addOdometryData(java.util.List.of(
                    new DemaciaPoseEstimator.OdometryData(
                        clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                    )
                ));
            }

            // Bad vision measurement far away (5 meters off) - should be rejected
            Matrix<N3, N1> visionStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.05, 0.05, Double.POSITIVE_INFINITY});
            Pose2d badVision = new Pose2d(100, 100, Rotation2d.kZero);
            var result = estimator.addVisionMeasurement(badVision, clock.now(), visionStd);
            assertEquals(DemaciaPoseEstimator.VisionResult.REJECTED, result, "far frame rejected");

            // Pose should not have moved much
            Pose2d estimated = estimator.getEstimatedPose();
            assertEquals(2.0, estimated.getX(), 0.5, "x not pulled by bad vision");
        }
    }

    @Test
    void tiltReducesTranslationTrust() {
        try (SimClock clock = SimClock.start()) {
            SwerveSimConfig cfg = makeConfig();
            SwerveSim sim = new SwerveSim(cfg, clock);
            sim.resetPose(new Pose2d(0, 0, Rotation2d.kZero));

            Matrix<N3, N1> stateStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
            DemaciaPoseEstimator estimator = new DemaciaPoseEstimator(cfg.modulePositions, stateStd);

            estimator.addOdometryData(java.util.List.of(
                new DemaciaPoseEstimator.OdometryData(
                    clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions(), 0
                )
            ));

            // Drive forward with 30 deg tilt (> 25 deg MAX_TILT_RADIANS)
            double tilt30 = Math.toRadians(30);
            for (int i = 0; i < 50; i++) {
                sim.step(makeStates(sim, 1.0, 0, 0));
                estimator.addOdometryData(java.util.List.of(
                    new DemaciaPoseEstimator.OdometryData(
                        clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions(), tilt30
                    )
                ));
            }

            // At 30 deg tilt, translation trust is 0 (clamped)
            // So odometry should barely move in translation
            Pose2d odoPose = estimator.getEstimatedPose();
            assertTrue(odoPose.getX() < 0.5, "translation ignored at high tilt: " + odoPose.getX());
        }
    }

    @Test
    void tiltBelowMaxScalesTranslation() {
        try (SimClock clock = SimClock.start()) {
            SwerveSimConfig cfg = makeConfig();
            SwerveSim sim = new SwerveSim(cfg, clock);
            sim.resetPose(new Pose2d(0, 0, Rotation2d.kZero));

            Matrix<N3, N1> stateStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
            DemaciaPoseEstimator estimator = new DemaciaPoseEstimator(cfg.modulePositions, stateStd);

            estimator.addOdometryData(java.util.List.of(
                new DemaciaPoseEstimator.OdometryData(
                    clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions(), 0
                )
            ));

            // Drive forward with 12.5 deg tilt (half of 25 deg MAX)
            double tilt12_5 = Math.toRadians(12.5);
            for (int i = 0; i < 50; i++) {
                sim.step(makeStates(sim, 1.0, 0, 0));
                estimator.addOdometryData(java.util.List.of(
                    new DemaciaPoseEstimator.OdometryData(
                        clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions(), tilt12_5
                    )
                ));
            }

            // At 12.5 deg tilt, translation trust is 0.5
            // So odometry moves about half as far
            Pose2d odoPose = estimator.getEstimatedPose();
            assertTrue(odoPose.getX() > 0.3 && odoPose.getX() < 0.7, "translation scaled at mid tilt: " + odoPose.getX());
        }
    }

    @Test
    void resetPoseClearsHistory() {
        try (SimClock clock = SimClock.start()) {
            SwerveSimConfig cfg = makeConfig();
            SwerveSim sim = new SwerveSim(cfg, clock);
            sim.resetPose(new Pose2d(0, 0, Rotation2d.kZero));

            Matrix<N3, N1> stateStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
            DemaciaPoseEstimator estimator = new DemaciaPoseEstimator(cfg.modulePositions, stateStd);

            estimator.addOdometryData(java.util.List.of(
                new DemaciaPoseEstimator.OdometryData(
                    clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                )
            ));

            // Drive to (2, 0)
            for (int i = 0; i < 100; i++) {
                sim.step(makeStates(sim, 1.0, 0, 0));
                estimator.addOdometryData(java.util.List.of(
                    new DemaciaPoseEstimator.OdometryData(
                        clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                    )
                ));
            }

            // Reset to (5, 5)
            estimator.resetPose(new Pose2d(5, 5, Rotation2d.fromDegrees(90)), sim.getGyroYaw());

            // History should be cleared - getPoseAt before reset should return the reset pose
            Pose2d past = estimator.getPoseAt(clock.now() - 0.5);
            assertEquals(5, past.getX(), 0.1, "history cleared, past pose is reset pose");
            assertEquals(5, past.getY(), 0.1);
        }
    }

    @Test
    void getPoseAtReturnsPastPoses() {
        try (SimClock clock = SimClock.start()) {
            SwerveSimConfig cfg = makeConfig();
            SwerveSim sim = new SwerveSim(cfg, clock);
            sim.resetPose(new Pose2d(0, 0, Rotation2d.kZero));

            Matrix<N3, N1> stateStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
            DemaciaPoseEstimator estimator = new DemaciaPoseEstimator(cfg.modulePositions, stateStd);

            double t0 = clock.now();
            estimator.addOdometryData(java.util.List.of(
                new DemaciaPoseEstimator.OdometryData(
                    t0, sim.getGyroYaw(), sim.getMeasuredModulePositions()
                )
            ));

            // Drive to (2, 0) over 2 seconds
            for (int i = 0; i < 100; i++) {
                sim.step(makeStates(sim, 1.0, 0, 0));
                estimator.addOdometryData(java.util.List.of(
                    new DemaciaPoseEstimator.OdometryData(
                        clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                    )
                ));
            }

            double t1 = clock.now();

            // Past pose at halfway should be around (1, 0)
            Pose2d halfway = estimator.getPoseAt(t0 + (t1 - t0) / 2);
            assertEquals(1.0, halfway.getX(), 0.3, "interpolated past pose");
        }
    }

    @Test
    void infiniteThetaStdDevDoesNotChangeHeading() {
        try (SimClock clock = SimClock.start()) {
            SwerveSimConfig cfg = makeConfig();
            SwerveSim sim = new SwerveSim(cfg, clock);
            sim.resetPose(new Pose2d(0, 0, Rotation2d.kZero));

            Matrix<N3, N1> stateStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
            DemaciaPoseEstimator estimator = new DemaciaPoseEstimator(cfg.modulePositions, stateStd);

            estimator.addOdometryData(java.util.List.of(
                new DemaciaPoseEstimator.OdometryData(
                    clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                )
            ));

            // Vision with infinite theta std dev
            Matrix<N3, N1> visionStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.05, 0.05, Double.POSITIVE_INFINITY});
            Pose2d visionPose = new Pose2d(0, 0, Rotation2d.fromDegrees(90)); // different heading
            estimator.addVisionMeasurement(visionPose, clock.now(), visionStd);

            // Heading should stay at gyro heading (0)
            Pose2d estimated = estimator.getEstimatedPose();
            assertEquals(0, estimated.getRotation().getRadians(), 0.01, "heading unchanged with infinite theta std");
        }
    }

    @Test
    void futurePoseExtrapolatesVelocity() {
        try (SimClock clock = SimClock.start()) {
            SwerveSimConfig cfg = makeConfig();
            SwerveSim sim = new SwerveSim(cfg, clock);
            sim.resetPose(new Pose2d(0, 0, Rotation2d.kZero));

            Matrix<N3, N1> stateStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
            DemaciaPoseEstimator estimator = new DemaciaPoseEstimator(cfg.modulePositions, stateStd);

            estimator.addOdometryData(java.util.List.of(
                new DemaciaPoseEstimator.OdometryData(
                    clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                )
            ));

            // Drive at 1 m/s for 2 seconds
            for (int i = 0; i < 100; i++) {
                sim.step(makeStates(sim, 1.0, 0, 0));
                estimator.addOdometryData(java.util.List.of(
                    new DemaciaPoseEstimator.OdometryData(
                        clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                    )
                ));
            }

            // Future pose 0.5s ahead should be ~0.5m further
            Pose2d future = estimator.getFuturePose(0.5);
            Pose2d now = estimator.getEstimatedPose();
            assertEquals(now.getX() + 0.5, future.getX(), 0.2, "future pose extrapolates velocity");
        }
    }

    @Test
    void peakYawRateInWindow() {
        try (SimClock clock = SimClock.start()) {
            SwerveSimConfig cfg = makeConfig();
            SwerveSim sim = new SwerveSim(cfg, clock);
            sim.resetPose(new Pose2d(0, 0, Rotation2d.kZero));

            Matrix<N3, N1> stateStd = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
            DemaciaPoseEstimator estimator = new DemaciaPoseEstimator(cfg.modulePositions, stateStd);

            estimator.addOdometryData(java.util.List.of(
                new DemaciaPoseEstimator.OdometryData(
                    clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                )
            ));

            // Spin at 3 rad/s for 0.5s
            for (int i = 0; i < 25; i++) {
                sim.step(makeStates(sim, 0, 0, 3.0));
                estimator.addOdometryData(java.util.List.of(
                    new DemaciaPoseEstimator.OdometryData(
                        clock.now(), sim.getGyroYaw(), sim.getMeasuredModulePositions()
                    )
                ));
            }

            double peak = estimator.getPeakYawRate(clock.now(), 1.0);
            assertTrue(peak > 2.0 && peak < 4.0, "peak yaw rate detected: " + peak);
        }
    }

    @Test
    void simClockAdvancesTime() {
        try (SimClock clock = SimClock.start()) {
            double t0 = clock.now();
            clock.advance(0.1);
            double t1 = clock.now();
            assertEquals(0.1, t1 - t0, 1e-6);
        }
    }
}
