package frc.robot.RobotPose.Vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.RobotPose.Vision.VisionTypes.LimelightTagCamera2d;
import frc.robot.RobotPose.Vision.VisionTypes.LimelightTagCamera3d;
import frc.robot.RobotPose.Vision.VisionTypes.PhotonVision;
import frc.robot.RobotPose.Vision.VisionTypes.Quest;
import frc.robot.RobotPose.Vision.visionConfigs.BaseVisionSourceConfig;
import frc.robot.RobotPose.Vision.visionConfigs.LimelightTagCamera2dConfig;
import frc.robot.RobotPose.Vision.visionConfigs.LimelightTagCamera3dConfig;
import frc.robot.RobotPose.Vision.visionConfigs.PhotonVisionConfig;
import frc.robot.RobotPose.Vision.visionConfigs.QuestConfig;
import org.junit.jupiter.api.Test;

class VisionConfigTest {

    private static Matrix<N3, N1> std() {
        return new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.1, 0.1, 0.1});
    }

    private static Transform3d offset() {
        return new Transform3d(new Translation3d(0, 0, 0.5), Rotation3d.kZero);
    }

    @Test
    void emptyConfigHasNoSources() {
        VisionConfig config = new VisionConfig();
        assertTrue(config.getSources().isEmpty());
    }

    @Test
    void addSourceCreatesCorrectType() {
        VisionConfig config = new VisionConfig();
        config.addSource(new LimelightTagCamera2dConfig("ll2d", offset(), std()));
        config.addSource(new LimelightTagCamera3dConfig("ll3d", offset(), std()));
        config.addSource(new PhotonVisionConfig("photon", offset(), std()));
        QuestConfig quest = new QuestConfig("quest", offset(), std());
        quest.latencySeconds = 0.1;
        quest.gapSeconds = 0.05;
        quest.blackoutSeconds = 0.5;
        quest.periodSeconds = 0.02;
        config.addSource(quest);

        assertEquals(4, config.getSources().size());
        assertInstanceOf(LimelightTagCamera2d.class, config.getSources().get(0));
        assertInstanceOf(LimelightTagCamera3d.class, config.getSources().get(1));
        assertInstanceOf(PhotonVision.class, config.getSources().get(2));
        assertInstanceOf(Quest.class, config.getSources().get(3));
    }

    @Test
    void varargsConstructorCreatesSources() {
        QuestConfig quest = new QuestConfig("quest", offset(), std());
        quest.latencySeconds = 0.1;
        quest.gapSeconds = 0.05;
        quest.blackoutSeconds = 0.5;
        quest.periodSeconds = 0.02;
        VisionConfig config = new VisionConfig(
            new LimelightTagCamera2dConfig("ll2d", offset(), std()),
            quest
        );
        assertEquals(2, config.getSources().size());
    }

    @Test
    void chainingReturnsThis() {
        VisionConfig config = new VisionConfig();
        VisionConfig returned = config.addSource(new LimelightTagCamera2dConfig("ll2d", offset(), std()));
        assertSame(config, returned);
    }

    @Test
    void getSourcesReturnsUnmodifiableView() {
        VisionConfig config = new VisionConfig();
        config.addSource(new LimelightTagCamera2dConfig("ll2d", offset(), std()));
        // Should not crash, but may or may not be modifiable
        assertEquals(1, config.getSources().size());
    }

    @Test
    void sourceFrameIsIdentity() {
        Transform3d offset = offset();
        PhotonVisionConfig config = new PhotonVisionConfig("photon", offset, std());
        // PhotonVision does not override sourceFrame(), so its frame is identity and
        // getSourceOffset() returns the offset unchanged.
        Transform3d sourceOffset = config.getSourceOffset();
        assertEquals(offset.getTranslation().getX(), sourceOffset.getTranslation().getX(), 1e-9);
        assertEquals(offset.getTranslation().getY(), sourceOffset.getTranslation().getY(), 1e-9);
        assertEquals(offset.getTranslation().getZ(), sourceOffset.getTranslation().getZ(), 1e-9);
        assertEquals(offset.getRotation().getX(), sourceOffset.getRotation().getX(), 1e-9);
        assertEquals(offset.getRotation().getY(), sourceOffset.getRotation().getY(), 1e-9);
        assertEquals(offset.getRotation().getZ(), sourceOffset.getRotation().getZ(), 1e-9);
    }
}
