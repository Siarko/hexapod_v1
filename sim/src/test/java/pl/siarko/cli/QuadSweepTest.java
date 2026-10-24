package pl.siarko.cli;

import org.junit.jupiter.api.Test;
import pl.siarko.robot.JointLimits;
import pl.siarko.robot.RobotGeometry;

import static org.junit.jupiter.api.Assertions.*;

/** The four legs harness measures what it says, the same every time */
class QuadSweepTest {

    private final JointLimits[] limits = JointLimits.simulator(RobotGeometry.LEGS);

    @Test
    void aCaseIsMeasuredAndRepeatable() {
        QuadSweep.Result a = QuadSweep.gridCase(limits, 70, 40, 0, 0, 4);
        QuadSweep.Result b = QuadSweep.gridCase(limits, 70, 40, 0, 0, 4);
        assertTrue(a.started, "up on four legs");
        assertTrue(a.distanceRatio > 0.1f, a.line());
        assertTrue(Float.isNaN(a.turnRatio));
        assertEquals(a.line(), b.line());
    }

    @Test
    void standingStillIsNoJamAndSettled() {
        QuadSweep.Run run = new QuadSweep.Run(limits, 70, "still");
        for (int k = 0; k < 200; k++) {
            run.tick(0, 0, 0, 0);
        }
        QuadSweep.Result r = run.finish();
        assertFalse(r.jammed());
        assertFalse(r.unsettled(), r.line());
    }
}
