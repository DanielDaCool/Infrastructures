package frc.robot.RobotPose.Vision.VisionTypes;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.RobotPose.Vision.visionConfigs.LimelightTagCamera3dConfig;
import org.junit.jupiter.api.Test;

class LimelightTagCamera3dTest {

    private static LimelightTagCamera3dConfig makeConfig() {
        Transform3d offset = new Transform3d(
            new Translation3d(0.2, 0, 0.5),
            Rotation3d.kZero
        );
        Matrix<N3, N1> std = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
        return new LimelightTagCamera3dConfig("ll-3d", offset, std);
    }

    @Test
    void configStoresValues() {
        LimelightTagCamera3dConfig config = makeConfig();
        assertEquals("ll-3d", config.name);
        assertEquals(0.5, config.offset.getTranslation().getZ(), 1e-9);
    }

    @Test
    void getSourceOffsetMirrorsY() {
        LimelightTagCamera3dConfig config = makeConfig();
        Transform3d sourceOffset = config.getSourceOffset();
        // sourceFrame is diag(1, -1, 1): mirrors Y
        assertEquals(0.2, sourceOffset.getTranslation().getX(), 1e-9);
        assertEquals(0.0, sourceOffset.getTranslation().getY(), 1e-9); // Y is 0 in offset, so stays 0
        assertEquals(0.5, sourceOffset.getTranslation().getZ(), 1e-9);
        // Rotation is identity since offset rotation is identity
        assertEquals(0, sourceOffset.getRotation().getX(), 1e-9);
        assertEquals(0, sourceOffset.getRotation().getY(), 1e-9);
        assertEquals(0, sourceOffset.getRotation().getZ(), 1e-9);
    }

    @Test
    void maxYawRateConstant() {
        assertEquals(2.0, LimelightTagCamera3d.MAX_YAW_RATE_RADIANS_PER_SECOND, 1e-9);
    }

    @Test
    void yawRateWindowConstant() {
        assertEquals(0.1, LimelightTagCamera3d.YAW_RATE_WINDOW_SECONDS, 1e-9);
    }

    @Test
    void maxHeadingErrorConstant() {
        assertEquals(Math.toRadians(3), LimelightTagCamera3d.MAX_HEADING_ERROR_RADIANS, 1e-9);
    }

    @Test
    void isUsableAcceptsLowYawRateAndSmallHeadingError() {
        Rotation2d megaTagHeading = Rotation2d.fromDegrees(90);
        Rotation2d headingAtFrame = Rotation2d.fromDegrees(91);
        double peakYawRate = 1.0; // below 2.0

        assertTrue(LimelightTagCamera3d.isUsable(megaTagHeading, headingAtFrame, peakYawRate));
    }

    @Test
    void isUsableRejectsHighYawRate() {
        Rotation2d megaTagHeading = Rotation2d.fromDegrees(90);
        Rotation2d headingAtFrame = Rotation2d.fromDegrees(90);
        double peakYawRate = 3.0; // above 2.0

        assertFalse(LimelightTagCamera3d.isUsable(megaTagHeading, headingAtFrame, peakYawRate));
    }

    @Test
    void isUsableRejectsLargeHeadingError() {
        Rotation2d megaTagHeading = Rotation2d.fromDegrees(90);
        Rotation2d headingAtFrame = Rotation2d.fromDegrees(95); // 5 deg error
        double peakYawRate = 1.0;

        assertFalse(LimelightTagCamera3d.isUsable(megaTagHeading, headingAtFrame, peakYawRate));
    }
}
