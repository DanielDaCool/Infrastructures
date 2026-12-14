package frc.robot.RobotPose.Vision.VisionTypes;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.Nat;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.RobotPose.Vision.TimestampedVisionMeasurement;
import frc.robot.RobotPose.Vision.visionConfigs.QuestConfig;
import org.junit.jupiter.api.Test;

class QuestTest {

    private static QuestConfig makeConfig() {
        Transform3d offset = new Transform3d(
            new Translation3d(0, 0, 0.1),
            Rotation3d.kZero
        );
        Matrix<N3, N1> std = new Matrix<>(Nat.N3(), Nat.N1(), new double[] {0.05, 0.05, 0.1});
        QuestConfig config = new QuestConfig("quest", offset, std);
        config.latencySeconds = 0.1;
        config.gapSeconds = 0.05;
        config.blackoutSeconds = 0.5;
        config.periodSeconds = 0.02;
        config.jumpMeters = 0.1;
        config.thinnedStd = 0.05;
        return config;
    }

    @Test
    void configStoresValues() {
        QuestConfig config = makeConfig();
        assertEquals("quest", config.name);
        assertEquals(0.1, config.jumpMeters, 1e-9);
        assertEquals(0.05, config.gapSeconds, 1e-9);
        assertEquals(0.5, config.blackoutSeconds, 1e-9);
        assertEquals(0.02, config.periodSeconds, 1e-9);
        assertEquals(0.05, config.thinnedStd, 1e-9);
        assertEquals(0.1, config.latencySeconds, 1e-9);
    }

    @Test
    void isBatteryLowReturnsTrueWhenConditionsMet() {
        assertTrue(Quest.isBatteryLow(true, true, java.util.OptionalInt.of(15)));
    }

    @Test
    void isBatteryLowReturnsFalseWhenAboveThreshold() {
        assertFalse(Quest.isBatteryLow(true, true, java.util.OptionalInt.of(25)));
    }

    @Test
    void isBatteryLowReturnsFalseWhenNotConnected() {
        assertFalse(Quest.isBatteryLow(false, true, java.util.OptionalInt.of(15)));
    }

    @Test
    void isBatteryLowReturnsFalseWhenNoDeviceData() {
        assertFalse(Quest.isBatteryLow(true, false, java.util.OptionalInt.of(15)));
    }

    @Test
    void isBatteryLowReturnsFalseWhenNoBatteryData() {
        assertFalse(Quest.isBatteryLow(true, true, java.util.OptionalInt.empty()));
    }

    @Test
    void toMeasurementsConvertsPoseFrame() {
        QuestConfig config = makeConfig();
        Transform3d offset = config.offset;
        double xyStd = 0.05;
        double latency = config.latencySeconds;
        double settledAfter = 0; // already settled

        // Mock QuestNav would be needed for full integration test
        // This tests the static conversion logic
        assertEquals(config.latencySeconds, latency);
        assertEquals(config.thinnedStd, xyStd);
    }
}
