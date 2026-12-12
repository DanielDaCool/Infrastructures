package frc.robot.Path;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

class LineTest {

    @Test
    void constructorRejectsZeroLength() {
        assertThrows(IllegalArgumentException.class, () -> new Line(new Translation2d(1, 1), new Translation2d(1, 1)));
        assertDoesNotThrow(() -> new Line(new Translation2d(0, 0), new Translation2d(1e-8, 0)));
    }

    @Test
    void pointAtStartMiddleAndEnd() {
        Line line = new Line(new Translation2d(0, 0), new Translation2d(3, 4)); // length 5
        assertEquals(0, line.pointAt(0).getX(), 1e-9);
        assertEquals(0, line.pointAt(0).getY(), 1e-9);
        assertEquals(3, line.pointAt(5).getX(), 1e-9);
        assertEquals(4, line.pointAt(5).getY(), 1e-9);
        assertEquals(1.5, line.pointAt(2.5).getX(), 1e-9);
        assertEquals(2, line.pointAt(2.5).getY(), 1e-9);
    }

    @Test
    void pointAtNegativeAndBeyondLength() {
        Line line = new Line(new Translation2d(1, 2), new Translation2d(4, 6)); // length 5
        // negative: before the start, direction is (0.6, 0.8), so distance -1 moves back 1 m
        Translation2d before = line.pointAt(-1);
        assertEquals(0.4, before.getX(), 1e-9);
        assertEquals(1.2, before.getY(), 1e-9);
        // beyond the end
        Translation2d after = line.pointAt(6);
        assertEquals(4.6, after.getX(), 1e-9);
        assertEquals(6.8, after.getY(), 1e-9);
    }

    @Test
    void tangentAtAlwaysDirectionUnitVector() {
        Line line = new Line(new Translation2d(0, 0), new Translation2d(3, 4)); // length 5
        Translation2d tan = line.tangentAt(0);
        assertEquals(0.6, tan.getX(), 1e-9);
        assertEquals(0.8, tan.getY(), 1e-9);
        assertEquals(0.6, line.tangentAt(2.5).getX(), 1e-9);
        assertEquals(0.8, line.tangentAt(5).getY(), 1e-9);
    }

    @Test
    void projectPointOnLineBeforeStartAndAfterEnd() {
        Line line = new Line(new Translation2d(0, 0), new Translation2d(10, 0));
        assertEquals(5, line.project(new Translation2d(5, 0)), 1e-9);
        assertEquals(-2, line.project(new Translation2d(-2, 0)), 1e-9);
        assertEquals(12, line.project(new Translation2d(12, 0)), 1e-9);
        // perpendicular offset: projection is the foot, distance along line ignores the offset
        assertEquals(4, line.project(new Translation2d(4, 100)), 1e-9);
    }

    @Test
    void curvatureAlwaysZero() {
        Line line = new Line(new Translation2d(0, 0), new Translation2d(1, 1));
        assertEquals(0, line.curvature());
    }

    @Test
    void lengthIsCorrectDistance() {
        assertEquals(5, new Line(new Translation2d(0, 0), new Translation2d(3, 4)).length(), 1e-9);
        // zero length throws in constructor, so we test a very small positive length
        assertEquals(1e-8, new Line(new Translation2d(0, 0), new Translation2d(1e-8, 0)).length(), 1e-12);
        // this one throws since length is not > 1e-9
        assertThrows(IllegalArgumentException.class,
                () -> new Line(new Translation2d(1, 2), new Translation2d(1.0000000001, 2)));
    }
}
