package pl.siarko.sketch.kinematics.gait;

import org.junit.jupiter.api.Test;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import processing.data.JSONArray;
import processing.data.JSONObject;

import static org.junit.jupiter.api.Assertions.*;

class GaitDumpTest {

    @Test
    void freeGaitLegsAreWhereThePlannerHasThem() {
        FreeGait free = new FreeGait();
        free.getServos().afterTick(free.getPlanner(), 0.02f);
        JSONObject dump = GaitDump.dump(free, null);
        assertEquals("FREE", dump.getString("gait"));
        assertEquals(FreeGait.BODY_HEIGHT, dump.getJSONObject("pose").getFloat("z"), 0.1f);
        assertEquals("STANDING", dump.getJSONObject("planner").getString("posture"));
        JSONArray legs = dump.getJSONArray("legs");
        assertEquals(6, legs.size());
        for (int i = 0; i < legs.size(); i++) {
            JSONObject leg = legs.getJSONObject(i);
            assertEquals(GaitDump.LEG_NAMES[i], leg.getString("name"));
            assertEquals(6 - i, leg.getInt("robotLeg"));
            assertFalse(leg.getBoolean("inAir"));
            // standing: the feet on the floor, at the neutral points; the angles are the planner's IK
            assertEquals(0, leg.getJSONArray("foot").getFloat(2), 0.1f);
            JSONObject planner = leg.getJSONObject("planner");
            assertEquals("STANCE", planner.getString("phase"));
            assertEquals(0, planner.getJSONArray("fromNeutral").getFloat(0), 0.1f);
            assertEquals(0, planner.getJSONArray("fromNeutral").getFloat(1), 0.1f);
            float[] f = free.getPlanner().getFootInLegFrame(i);
            JointAngles a = new JointAngles();
            assertTrue(LegKinematics.DEFAULT.inverse(f[0], f[1], f[2], a));
            assertEquals(Math.toDegrees(a.femur), leg.getJSONObject("commanded").getFloat("femur"), 0.1);
            // the servo model starts where it is commanded
            assertEquals(leg.getJSONObject("commanded").getFloat("tibia"), leg.getJSONObject("model").getFloat("tibia"), 0.1);
        }
    }

    @Test
    void aGaitWithoutServosHasNoLegs() {
        JSONObject dump = GaitDump.dump(new FreeGait() {
            @Override
            public ServoMonitor getServos() {
                return new ServoMonitor(6);   // never ticked
            }
        }, null);
        assertEquals(0, dump.getJSONArray("legs").size());
    }
}
