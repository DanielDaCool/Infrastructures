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
import frc.robot.RobotPose.Vision.visionConfigs.LimelightTagCamera2dConfig;
import org.junit.jupiter.api.Test;

class LimelightTagCamera2dTest {

    private static LimelightTagCamera2dConfig makeConfig() {
        // Transform3d takes Rotation3d, not Rotation2d
        // Limelight: pitch up = positive, WPILib: pitch down = positive
        // So -20 deg pitch in Limelight = +20 deg pitch in WPILib (Rotation3d pitch, roll, yaw)
        Transform3d offset = new Transform3d(
            new Translation3d(0.2, 0, 0.5),
            new Rotation3d(Math.toRadians(20), 0, 0) // pitch down = positive in WPILib
        );
        Matrix<N3, N1> std = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
        return new LimelightTagCamera2dConfig("ll-2d", offset, std);
    }

    @Test
    void configStoresValues() {
        LimelightTagCamera2dConfig config = makeConfig();
        assertEquals("ll-2d", config.name);
        assertEquals(0.5, config.offset.getTranslation().getZ(), 1e-9);
        // Pitch stored as positive = down (WPILib convention)
        assertEquals(Math.toRadians(20), config.offset.getRotation().getX(), 1e-9);
    }

    @Test
    void getSourceOffsetFlipsPitch() {
        LimelightTagCamera2dConfig config = makeConfig();
        // sourceFrame() maps WPILib (pitch down = positive) to Limelight (pitch up = positive).
        // Testing through getSourceOffset() covers the same logic, since sourceFrame() is protected.
        Transform3d sourceOffset = config.getSourceOffset();
        // Pitch sign flipped: WPILib +20 deg pitch -> Limelight -20 deg pitch
        assertEquals(Math.toRadians(-20), sourceOffset.getRotation().getX(), 1e-9);
    }
}
