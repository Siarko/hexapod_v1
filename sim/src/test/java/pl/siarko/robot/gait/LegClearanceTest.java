package pl.siarko.robot.gait;

import org.junit.jupiter.api.Test;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;
import pl.siarko.robot.RobotGeometry;

import static org.junit.jupiter.api.Assertions.*;

class LegClearanceTest {

    private final LegClearance clearance = new LegClearance(
            LegKinematics.DEFAULT, RobotGeometry.COXA_LENGTH, RobotGeometry.FEMUR_LENGTH);

    @Test
    void parallelSegments() {
        assertEquals(5, LegClearance.segmentDistance(0, 0, 10, 0, 0, 5, 10, 5), 1e-5f);
    }

    @Test
    void crossingSegmentsTouch() {
        assertEquals(0, LegClearance.segmentDistance(0, 0, 10, 10, 0, 10, 10, 0), 1e-5f);
    }

    @Test
    void endpointToSegment() {
        assertEquals(3, LegClearance.segmentDistance(0, 0, 10, 0, 5, 3, 5, 20), 1e-5f);
    }

    @Test
    void legsPointingApartAreAsFarAsTheirMounts() {
        LegMount a = new LegMount(0, 0, 0, 0, 0);
        LegMount b = new LegMount(0, 50, 0, 0, 0);
        // both pointing away from each other: closest points are the coxa axes
        assertEquals(50, clearance.distance(a, 0, -100, -40, b, 0, 150, -40), 1e-3f);
    }

    @Test
    void legsPointingAtEachOtherCollide() {
        LegMount a = new LegMount(0, 0, 0, 0, 0);
        LegMount b = new LegMount(0, 50, 0, 0, 0);
        assertEquals(0, clearance.distance(a, 0, 100, -40, b, 0, -50, -40), 1e-3f);
    }

    @Test
    void kneeCountsWhenItSticksOutFurtherThanTheFoot() {
        // Foot tucked in close to the coxa: the knee is further out than the foot
        LegMount a = new LegMount(0, 0, 0, 0, 0);
        LegMount b = new LegMount(70, 0, 0, (float) Math.PI, 0);
        float footOnly = 70 - 40 - 10;
        float distance = clearance.distance(a, 40, 0, -60, b, 60, 0, -60);
        assertTrue(distance < footOnly, "knees should reach further than the feet: " + distance);
    }
}
