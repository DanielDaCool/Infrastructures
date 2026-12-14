package frc.robot.RobotPose.Vision.VisionTypes;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Translation2d;
import java.util.function.DoubleFunction;
import org.junit.jupiter.api.Test;

class QuestFrameFilterTest {

    private static final double JUMP_METERS = 0.1;
    private static final double GAP_SECONDS = 0.5;
    private static final double BLACKOUT_SECONDS = 0.5;
    private static final double PERIOD_SECONDS = 0.02;

    private QuestFrameFilter makeFilter() {
        return new QuestFrameFilter(JUMP_METERS, GAP_SECONDS, BLACKOUT_SECONDS, PERIOD_SECONDS);
    }

    private QuestFrameFilter.OdometryMotion noMotion() {
        return (from, to) -> Translation2d.kZero;
    }

    private QuestFrameFilter.OdometryMotion forwardMotion(double metersPerSecond) {
        return (from, to) -> new Translation2d(metersPerSecond * (to - from), 0);
    }

    @Test
    void firstFrameRealignsAndReturnsNull() {
        QuestFrameFilter filter = makeFilter();
        Translation2d questPos = new Translation2d(1, 2);
        DoubleFunction<Translation2d> estimateAt = t -> new Translation2d(1.1, 2.2);
        Translation2d result = filter.filter(1.0, questPos, estimateAt, noMotion());
        assertNull(result, "first frame re-aligns and returns null");
        assertEquals(new Translation2d(0.1, 0.2), filter.getOffset());
    }

    @Test
    void secondFrameWithinPeriodReturnsNull() {
        QuestFrameFilter filter = makeFilter();
        DoubleFunction<Translation2d> estimateAt = t -> new Translation2d(1, 2);
        filter.filter(1.0, new Translation2d(1, 2), estimateAt, noMotion());
        Translation2d result = filter.filter(1.01, new Translation2d(1, 2), estimateAt, noMotion());
        assertNull(result, "frame within thinning period returns null");
    }

    @Test
    void frameAfterPeriodReturnsAdjustedPosition() {
        QuestFrameFilter filter = makeFilter();
        DoubleFunction<Translation2d> estimateAt = t -> new Translation2d(1, 2);
        filter.filter(1.0, new Translation2d(1, 2), estimateAt, noMotion());
        // Small movement (0.014m) < JUMP_METERS (0.1), well after period (0.02s)
        Translation2d result = filter.filter(1.021, new Translation2d(1.01, 2.01), estimateAt, noMotion());
        assertNotNull(result, "frame after period is used");
        // questPos + offset = (1.01, 2.01) + (0, 0) since offset was 0 after first frame
        assertEquals(new Translation2d(1.01, 2.01), result);
    }

    @Test
    void jumpDetectedIgnoresFramesDuringBlackout() {
        QuestFrameFilter filter = makeFilter();
        DoubleFunction<Translation2d> estimateAt = t -> new Translation2d(1, 2);
        filter.filter(1.0, new Translation2d(1, 2), estimateAt, noMotion());
        // Large jump: quest moved 1m but odometry says 0
        filter.filter(1.02, new Translation2d(2, 2), estimateAt, noMotion());
        // Next frame still in blackout
        Translation2d result = filter.filter(1.04, new Translation2d(2.1, 2.1), estimateAt, noMotion());
        assertNull(result, "frame during blackout returns null");
    }

    @Test
    void afterBlackoutRealigns() {
        QuestFrameFilter filter = makeFilter();
        DoubleFunction<Translation2d> estimateAt = t -> new Translation2d(1, 2);
        filter.filter(1.0, new Translation2d(1, 2), estimateAt, noMotion());
        // Jump: Quest moves 1m but odometry says 0
        filter.filter(1.02, new Translation2d(2, 2), estimateAt, noMotion()); // jump
        // Frame during blackout (at 1.04, blackout ends at 1.52) - updates lastFramePosition
        filter.filter(1.04, new Translation2d(2.01, 2.01), estimateAt, noMotion());
        // After blackout ends (1.53 > 1.52), gap from last frame (1.04) is 0.49 < 0.5
        Translation2d result = filter.filter(1.53, new Translation2d(2.02, 2.02), estimateAt, noMotion());
        assertNull(result, "first frame after blackout re-aligns and returns null");
        // Offset = estimateAt(1.53) - questPos = (1, 2) - (2.02, 2.02) = (-1.02, -0.02)
        Translation2d offset = filter.getOffset();
        assertEquals(-1.02, offset.getX(), 1e-9);
        assertEquals(-0.02, offset.getY(), 1e-9);
    }

    @Test
    void gapDetectedTriggersBlackout() {
        QuestFrameFilter filter = makeFilter();
        DoubleFunction<Translation2d> estimateAt = t -> new Translation2d(1, 2);
        filter.filter(1.0, new Translation2d(1, 2), estimateAt, noMotion());
        // Gap larger than gapSeconds (0.5s)
        filter.filter(1.6, new Translation2d(1.1, 2.1), estimateAt, noMotion());
        Translation2d result = filter.filter(1.62, new Translation2d(1.15, 2.15), estimateAt, noMotion());
        assertNull(result, "frame during blackout after gap returns null");
    }

    @Test
    void thinningLimitsFramesUsed() {
        QuestFrameFilter filter = makeFilter();
        DoubleFunction<Translation2d> estimateAt = t -> new Translation2d(1, 2);
        filter.filter(1.0, new Translation2d(1, 2), estimateAt, noMotion());
        // Within period (0.01s < 0.02s), small movements < JUMP_METERS
        filter.filter(1.01, new Translation2d(1.01, 2.01), estimateAt, noMotion());
        filter.filter(1.015, new Translation2d(1.015, 2.015), estimateAt, noMotion());
        // After period (0.03s > 0.02s), should be used
        Translation2d result = filter.filter(1.03, new Translation2d(1.03, 2.03), estimateAt, noMotion());
        assertNotNull(result, "frame after period is used");
    }

    @Test
    void resetForgetsEverythingAndRealignsNext() {
        QuestFrameFilter filter = makeFilter();
        DoubleFunction<Translation2d> estimateAt = t -> new Translation2d(1, 2);
        filter.filter(1.0, new Translation2d(1, 2), estimateAt, noMotion());
        filter.filter(1.02, new Translation2d(1.5, 2.5), estimateAt, noMotion()); // used frame
        filter.reset();
        Translation2d result = filter.filter(2.0, new Translation2d(5, 5), estimateAt, noMotion());
        assertNull(result, "frame after reset re-aligns");
        assertEquals(new Translation2d(-4, -3), filter.getOffset());
    }

    @Test
    void shiftOffsetAdjustsOffset() {
        QuestFrameFilter filter = makeFilter();
        DoubleFunction<Translation2d> estimateAt = t -> new Translation2d(1, 2);
        filter.filter(1.0, new Translation2d(1, 2), estimateAt, noMotion());
        filter.shiftOffset(new Translation2d(0.1, -0.2));
        assertEquals(new Translation2d(0.1, -0.2), filter.getOffset());
    }

    @Test
    void odometryMotionUsedForJumpDetection() {
        QuestFrameFilter filter = makeFilter();
        DoubleFunction<Translation2d> estimateAt = t -> new Translation2d(1, 2);
        filter.filter(1.0, new Translation2d(1, 2), estimateAt, noMotion());
        // Quest moved 0.15m, odometry says 0.1m (5 m/s * 0.02s) -> diff 0.05m < JUMP_METERS (0.1) -> no jump
        filter.filter(1.02, new Translation2d(1.15, 2), estimateAt, forwardMotion(5.0));
        // Next frame at 1.021 (within period of 1.02, which was used), should be thinned
        Translation2d result = filter.filter(1.021, new Translation2d(1.16, 2), estimateAt, forwardMotion(5.0));
        assertNull(result, "frame within period returns null");
    }
}
