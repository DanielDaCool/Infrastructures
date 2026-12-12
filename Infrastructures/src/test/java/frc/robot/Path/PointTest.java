package frc.robot.Path;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

class PointTest {

    @Test
    void constructorRejectsNaNAndInfinite() {
        assertThrows(IllegalArgumentException.class, () -> new Point(Double.NaN, 0));
        assertThrows(IllegalArgumentException.class, () -> new Point(0, Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> new Point(Double.POSITIVE_INFINITY, 0));
        assertThrows(IllegalArgumentException.class, () -> new Point(0, Double.NEGATIVE_INFINITY));
        assertDoesNotThrow(() -> new Point(1.5, 2.5));
    }

    @Test
    void withAngleNullThrowsAndValidAngleStored() {
        Point p = new Point(1, 2);
        assertThrows(IllegalArgumentException.class, () -> p.withAngle(null));
        Rotation2d angle = Rotation2d.fromDegrees(45);
        Point with = p.withAngle(angle);
        assertNotSame(p, with);
        assertEquals(angle.getRadians(), with.angle().getRadians(), 1e-9);
        // original is immutable
        assertNull(p.angle());
    }

    @Test
    void stopUsesDefaultDwellZero() {
        Point p = new Point(1, 2).stop();
        assertTrue(p.isStop());
        assertEquals(0, p.dwell());
    }

    @Test
    void stopDwellNegativeThrowsAndDwellStored() {
        Point p = new Point(1, 2);
        assertThrows(IllegalArgumentException.class, () -> p.stop(-1));
        Point stopped = p.stop(2.5);
        assertTrue(stopped.isStop());
        assertEquals(2.5, stopped.dwell());
    }

    @Test
    void withRadiusNonPositiveThrowsAndPositiveStored() {
        Point p = new Point(1, 2);
        assertThrows(IllegalArgumentException.class, () -> p.withRadius(0));
        assertThrows(IllegalArgumentException.class, () -> p.withRadius(-0.5));
        Point with = p.withRadius(0.75);
        assertEquals(0.75, with.radius());
    }

    @Test
    void flippedBothMirrorsWithFieldSize() {
        Point p = new Point(1, 2).withAngle(Rotation2d.fromDegrees(30));
        double fieldLength = Point.Field.layout().getFieldLength();
        double fieldWidth = Point.Field.layout().getFieldWidth();
        for (boolean mirror : new boolean[] {false, true}) {
            Point f = p.flipped(mirror);
            double expectX = fieldLength - 1;
            double expectY = mirror ? 2 : fieldWidth - 2;
            assertEquals(expectX, f.position().getX(), 1e-9, "x, mirror=" + mirror);
            assertEquals(expectY, f.position().getY(), 1e-9, "y, mirror=" + mirror);
            if (mirror) {
                assertEquals(Rotation2d.kPi.minus(Rotation2d.fromDegrees(30)).getRadians(),
                        f.angle().getRadians(), 1e-9, "angle, mirror");
            } else {
                assertEquals(Rotation2d.fromDegrees(30).plus(Rotation2d.kPi).getRadians(),
                        f.angle().getRadians(), 1e-9, "angle, rotate");
            }
        }
    }

    @Test
    void getters() {
        Point p = new Point(3, 4).withAngle(Rotation2d.fromDegrees(90)).stop(1.5).withRadius(0.5);
        assertEquals(new Translation2d(3, 4), p.position());
        assertEquals(Rotation2d.fromDegrees(90).getRadians(), p.angle().getRadians(), 1e-9);
        assertTrue(p.isStop());
        assertEquals(1.5, p.dwell());
        assertEquals(0.5, p.radius());

        Point plain = new Point(0, 0);
        assertEquals(new Translation2d(0, 0), plain.position());
        assertNull(plain.angle());
        assertFalse(plain.isStop());
        assertEquals(0, plain.dwell());
        assertTrue(Double.isNaN(plain.radius()));
    }
}
