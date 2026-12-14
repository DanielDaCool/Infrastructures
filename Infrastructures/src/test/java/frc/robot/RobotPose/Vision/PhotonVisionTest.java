package frc.robot.RobotPose.Vision.VisionTypes;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.RobotPose.Vision.TimestampedVisionMeasurement;
import frc.robot.RobotPose.Vision.visionConfigs.PhotonVisionConfig;
import org.junit.jupiter.api.Test;

/** Unit tests for PhotonVision config and logic (without hardware). */
class PhotonVisionTest {

    private static final double CAMERA_HEIGHT = 0.5;
    private static final double CAMERA_PITCH = Math.toRadians(-20);

    private PhotonVisionConfig makeConfig() {
        Transform3d offset = new Transform3d(
            new Translation3d(0.2, 0, CAMERA_HEIGHT),
            new Rotation3d(CAMERA_PITCH, 0, 0)
        );
        Matrix<N3, N1> std = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
        return new PhotonVisionConfig("test-cam", offset, std);
    }

    @Test
    void configStoresValues() {
        PhotonVisionConfig config = makeConfig();
        assertEquals("test-cam", config.name);
        assertEquals(CAMERA_HEIGHT, config.offset.getTranslation().getZ(), 1e-9);
        assertEquals(CAMERA_PITCH, config.offset.getRotation().getX(), 1e-9);
    }

    @Test
    void getSourceOffsetEqualsOffsetForIdentityFrame() {
        PhotonVisionConfig config = makeConfig();
        Transform3d sourceOffset = config.getSourceOffset();
        assertEquals(config.offset.getTranslation().getX(), sourceOffset.getTranslation().getX(), 1e-9);
        assertEquals(config.offset.getTranslation().getY(), sourceOffset.getTranslation().getY(), 1e-9);
        assertEquals(config.offset.getTranslation().getZ(), sourceOffset.getTranslation().getZ(), 1e-9);
        assertEquals(config.offset.getRotation().getX(), sourceOffset.getRotation().getX(), 1e-9);
        assertEquals(config.offset.getRotation().getY(), sourceOffset.getRotation().getY(), 1e-9);
        assertEquals(config.offset.getRotation().getZ(), sourceOffset.getRotation().getZ(), 1e-9);
    }

    @Test
    void distanceStdDevGrowsWithDistance() {
        double d1 = PhotonVision.distanceStdDev(1, 1);
        double d5 = PhotonVision.distanceStdDev(5, 1);
        assertTrue(d5 > d1);
    }

    @Test
    void distanceStdDevShrinksWithTagCount() {
        double oneTag = PhotonVision.distanceStdDev(3, 1);
        double twoTags = PhotonVision.distanceStdDev(3, 2);
        assertTrue(twoTags < oneTag);
    }

    @Test
    void distanceStdDevAtLeast1mm() {
        double std = PhotonVision.distanceStdDev(0.01, 10); // very close, many tags
        assertTrue(std >= 0.001);
    }

    @Test
    void maxAmbiguityConstant() {
        assertEquals(0.2, PhotonVision.MAX_AMBIGUITY, 1e-9);
    }
}
