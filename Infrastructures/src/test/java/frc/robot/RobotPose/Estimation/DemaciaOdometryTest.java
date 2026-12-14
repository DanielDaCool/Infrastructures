package frc.robot.RobotPose.Estimation;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.Test;

class DemaciaOdometryTest {

    private static final double DT = 0.02;
    private static final Translation2d[] MODULE_LOCATIONS = {
        new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3),
        new Translation2d(-0.3, -0.3),
        new Translation2d(-0.3, 0.3)
    };

    private static SwerveModulePosition[] positions(double distance, double angleDeg) {
        SwerveModulePosition[] pos = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            pos[i] = new SwerveModulePosition(distance, Rotation2d.fromDegrees(angleDeg));
        }
        return pos;
    }

    private static SwerveModulePosition[] mixedPositions(double[] distances, double[] angles) {
        SwerveModulePosition[] pos = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            pos[i] = new SwerveModulePosition(distances[i], Rotation2d.fromDegrees(angles[i]));
        }
        return pos;
    }

    @Test
    void firstUpdateStoresBaselineAndReturnsZeroTwist() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        Twist2d twist = odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        assertEquals(0, twist.dx, 1e-9);
        assertEquals(0, twist.dy, 1e-9);
        assertEquals(0, twist.dtheta, 1e-9);
        assertEquals(Pose2d.kZero, odometry.getOdometryPose());
    }

    @Test
    void secondUpdateMovesForward() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        Twist2d twist = odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(1, 0));
        assertEquals(1, twist.dx, 1e-6);
        assertEquals(0, twist.dy, 1e-9);
        assertEquals(0, twist.dtheta, 1e-9);
        assertEquals(new Pose2d(1, 0, Rotation2d.kZero), odometry.getOdometryPose());
    }

    @Test
    void rotationFromGyroOnly() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        Twist2d twist = odometry.updateOdometry(Rotation2d.fromDegrees(90), positions(0, 0));
        assertEquals(0, twist.dx, 1e-6);
        assertEquals(0, twist.dy, 1e-6);
        assertEquals(Math.toRadians(90), twist.dtheta, 1e-9);
        assertEquals(new Pose2d(0, 0, Rotation2d.fromDegrees(90)), odometry.getOdometryPose());
    }

    @Test
    void arcDisplacementWithWheelAngleChange() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        // Wheel angle changes during the loop - module drives an arc
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        Twist2d twist = odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(1, 90));
        // Chord length = 2 * r * sin(deltaAngle/2) = 2 * (1/(pi/2)) * sin(pi/4) = 4/pi * sqrt(2)/2 ≈ 0.9
        double expectedChord = 2 * (1 / (Math.PI / 2)) * Math.sin(Math.PI / 4);
        assertEquals(expectedChord, Math.hypot(twist.dx, twist.dy), 1e-6);
    }

    @Test
    void nanGyroReturnsZeroAndDoesNotUpdatePose() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(1, 0));

        Twist2d twist = odometry.updateOdometry(new Rotation2d(Double.NaN), positions(2, 0));
        assertEquals(0, twist.dx, 1e-9);
        assertEquals(0, twist.dy, 1e-9);
        assertEquals(0, twist.dtheta, 1e-9);
        // Pose unchanged
        assertEquals(new Pose2d(1, 0, Rotation2d.kZero), odometry.getOdometryPose());
    }

    @Test
    void infiniteModuleDistanceSkipsUpdate() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        SwerveModulePosition[] pos = positions(1, 0);
        pos[0] = new SwerveModulePosition(Double.POSITIVE_INFINITY, Rotation2d.kZero);

        Twist2d twist = odometry.updateOdometry(Rotation2d.fromDegrees(0), pos);
        assertEquals(0, twist.dx, 1e-9);
        assertEquals(Pose2d.kZero, odometry.getOdometryPose());
    }

    @Test
    void moduleJumpOverMaxStepGetsZeroWeight() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        // First update: baseline at 0
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        // Second update: normal move 0.1m (under 0.5m threshold) - establishes baseline at 0.1
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0.1, 0));
        // Third update: module 0 jumps 10m (from 0.1 to 10.1), others move normally 0.1m (to 0.2)
        SwerveModulePosition[] pos = positions(0.2, 0);
        pos[0] = new SwerveModulePosition(10.1, Rotation2d.kZero); // jump of 10m from 0.1

        Twist2d twist = odometry.updateOdometry(Rotation2d.fromDegrees(0), pos);
        // Module 0 weight = 0 (jump > 0.5), modules 1,2,3 weight = 1/3 each
        // Each good module moved 0.1m chord, average = 0.1m
        assertEquals(0.1, twist.dx, 1e-6);
    }

    @Test
    void onlyOneGoodModuleFallsBackToAll() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        // First update: baseline at 0
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        // Second update: normal move 0.1m (under 0.5m threshold) - establishes baseline at 0.1
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0.1, 0));
        // Third update: modules 0,1,2 jump 10m (from 0.1 to 10.1), module 3 moves normally 0.1m (to 0.2)
        SwerveModulePosition[] pos = positions(0.2, 0);
        pos[0] = new SwerveModulePosition(10.1, Rotation2d.kZero);
        pos[1] = new SwerveModulePosition(10.1, Rotation2d.kZero);
        pos[2] = new SwerveModulePosition(10.1, Rotation2d.kZero);

        Twist2d twist = odometry.updateOdometry(Rotation2d.fromDegrees(0), pos);
        // Only 1 good module (< 2), so fallback to all 4 modules with weight 1/4 each
        // Module 0,1,2: arcLength = 10m (jump), module 3: arcLength = 0.1m
        // Average displacement = (10 + 10 + 10 + 0.1) / 4 = 7.525m
        assertEquals(7.525, twist.dx, 1e-6);
    }

    @Test
    void resetPoseSetsPoseAndGyroOffset() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(1, 0));

        Pose2d newPose = new Pose2d(5, 5, Rotation2d.fromDegrees(45));
        Rotation2d gyroAtReset = Rotation2d.fromDegrees(10);
        odometry.resetPose(newPose, gyroAtReset);

        assertEquals(newPose, odometry.getOdometryPose());
        // Next update uses gyro reading + offset = gyroAtReset + (newPose - gyroAtReset) = newPose
        Twist2d twist = odometry.updateOdometry(Rotation2d.fromDegrees(10), positions(1, 0));
        assertEquals(newPose, odometry.getOdometryPose());
    }

    @Test
    void updateModulesOnlyIgnoresGyro() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        // Move modules but gyro says 90 deg - translation should still be forward
        Translation2d disp = odometry.updateModulesOnly(positions(1, 0));
        assertEquals(1, disp.getX(), 1e-6);
        assertEquals(0, disp.getY(), 1e-9);
        assertEquals(new Pose2d(1, 0, Rotation2d.kZero), odometry.getOdometryPose());
    }

    @Test
    void setModulePositionsSetsBaselineWithoutMoving() {
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        odometry.setModulePositions(positions(5, 0));
        Twist2d twist = odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(6, 0));
        assertEquals(1, twist.dx, 1e-6);
        assertEquals(new Pose2d(1, 0, Rotation2d.kZero), odometry.getOdometryPose());
    }

    @Test
    void rotationCancelsInRobotDisplacement() {
        // With equal weights, rotation term cancels out of the weighted average
        DemaciaOdometry odometry = new DemaciaOdometry(MODULE_LOCATIONS);
        odometry.updateOdometry(Rotation2d.fromDegrees(0), positions(0, 0));
        // Pure rotation: all modules have 0 arc length but angles change
        SwerveModulePosition[] pos = mixedPositions(
            new double[]{0, 0, 0, 0},
            new double[]{90, 90, 90, 90}
        );
        Twist2d twist = odometry.updateOdometry(Rotation2d.fromDegrees(90), pos);
        assertEquals(0, twist.dx, 1e-6);
        assertEquals(0, twist.dy, 1e-6);
        assertEquals(Math.toRadians(90), twist.dtheta, 1e-9);
    }
}