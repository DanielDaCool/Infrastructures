package frc.robot.Path;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

class ArcTest {

    @Test
    void constructorRejectsBadRadiusAndSweep() {
        assertThrows(IllegalArgumentException.class,
                () -> new Arc(new Translation2d(0, 0), 0, true, 0, Math.PI / 2));
        assertThrows(IllegalArgumentException.class,
                () -> new Arc(new Translation2d(0, 0), -1, true, 0, Math.PI / 2));
        assertThrows(IllegalArgumentException.class,
                () -> new Arc(new Translation2d(0, 0), 1, true, 0, 0));
        assertThrows(IllegalArgumentException.class,
                () -> new Arc(new Translation2d(0, 0), 1, true, 0, -0.5));
        assertDoesNotThrow(() -> new Arc(new Translation2d(0, 0), 1, true, 0, Math.PI / 2));
    }

    @Test
    void isLeftTurn() {
        assertTrue(new Arc(new Translation2d(0, 0), 1, true, 0, 1).isLeftTurn());
        assertFalse(new Arc(new Translation2d(0, 0), 1, false, 0, 1).isLeftTurn());
    }

    @Test
    void pointAtStartMiddleAndEnd() {
        // quarter circle CCW around (0,0), radius 1, from angle 0 to PI/2
        Arc arc = new Arc(new Translation2d(0, 0), 1, true, 0, Math.PI / 2);
        assertEquals(1, arc.pointAt(0).getX(), 1e-9);
        assertEquals(0, arc.pointAt(0).getY(), 1e-9);
        assertEquals(0, arc.pointAt(arc.length()).getX(), 1e-9);
        assertEquals(1, arc.pointAt(arc.length()).getY(), 1e-9);
        Translation2d mid = arc.pointAt(arc.length() / 2);
        assertEquals(Math.cos(Math.PI / 4), mid.getX(), 1e-9);
        assertEquals(Math.sin(Math.PI / 4), mid.getY(), 1e-9);
    }

    @Test
    void pointAtNegativeAndBeyondLength() {
        Arc arc = new Arc(new Translation2d(0, 0), 1, true, 0, Math.PI / 2);
        // negative distance goes backwards from the start
        Translation2d before = arc.pointAt(-0.5);
        assertEquals(Math.cos(-0.5), before.getX(), 1e-9);
        assertEquals(Math.sin(-0.5), before.getY(), 1e-9);
        // beyond the end keeps turning
        Translation2d after = arc.pointAt(arc.length() + 0.5);
        assertEquals(Math.cos(Math.PI / 2 + 0.5), after.getX(), 1e-9);
        assertEquals(Math.sin(Math.PI / 2 + 0.5), after.getY(), 1e-9);
    }

    @Test
    void tangentAtIsUnitVector() {
        Arc arc = new Arc(new Translation2d(0, 0), 1, true, 0, Math.PI / 2);
        Translation2d start = arc.tangentAt(0);
        assertEquals(0, start.getX(), 1e-9);
        assertEquals(1, start.getY(), 1e-9);
        Translation2d end = arc.tangentAt(arc.length());
        assertEquals(-1, end.getX(), 1e-9);
        assertEquals(0, end.getY(), 1e-9);
        Translation2d mid = arc.tangentAt(arc.length() / 2);
        assertEquals(1, Math.hypot(mid.getX(), mid.getY()), 1e-9); // unit vector
    }

    @Test
    void project() {
        Arc arc = new Arc(new Translation2d(0, 0), 1, true, 0, Math.PI / 2);
        // a point exactly on the arc projects to its arc distance
        Translation2d on = arc.pointAt(Math.PI / 4);
        assertEquals(Math.PI / 4, arc.project(on), 1e-9);
        // same angle, inside the radius: project follows the angle
        Translation2d inside = new Translation2d(0.5 * Math.cos(Math.PI / 4), 0.5 * Math.sin(Math.PI / 4));
        assertEquals(Math.PI / 4, arc.project(inside), 1e-9);
        // same angle, outside the radius
        Translation2d outside = new Translation2d(2 * Math.cos(Math.PI / 4), 2 * Math.sin(Math.PI / 4));
        assertEquals(Math.PI / 4, arc.project(outside), 1e-9);
        // angle before the start: negative projection
        Translation2d before = new Translation2d(Math.cos(-Math.PI / 4), Math.sin(-Math.PI / 4));
        assertTrue(arc.project(before) < 0);
        // angle past the end: projection beyond the length
        Translation2d after = new Translation2d(Math.cos(Math.PI), Math.sin(Math.PI));
        assertTrue(arc.project(after) > arc.length());
    }

    @Test
    void curvature() {
        double r = 2;
        assertEquals(1 / r, new Arc(new Translation2d(0, 0), r, true, 0, 1).curvature(), 1e-9);
        assertEquals(-1 / r, new Arc(new Translation2d(0, 0), r, false, 0, 1).curvature(), 1e-9);
    }

    @Test
    void lengthIsRadiusTimesSweep() {
        double r = 3, sweep = 0.7;
        Arc arc = new Arc(new Translation2d(0, 0), r, true, 0, sweep);
        assertEquals(r * sweep, arc.length(), 1e-9);
    }
}
