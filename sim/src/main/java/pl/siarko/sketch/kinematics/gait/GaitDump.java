package pl.siarko.sketch.kinematics.gait;

import pl.siarko.sketch.io.ImuUp;

import pl.siarko.robot.BodyPose;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.sketch.io.RobotLink;
import processing.data.JSONArray;
import processing.data.JSONObject;

/**
 * Everything about the legs and the body of the gait shown, as JSON - for testing without reading screenshots
 * (simctl.py legs). The same for every gait with a servo model (Free, Robot, Replay): per leg the commanded joint
 * angles and foot, the servo model's; the Free gait adds its planner's view (phases, neutral points, swing targets),
 * the Robot gait the link (robotState, lag). mm, degrees. Read only - the planner is not asked anything that could
 * touch its scratch state.
 */
public final class GaitDump {

    /** Planner leg order (RobotGeometry.LEGS) */
    public static final String[] LEG_NAMES = {"LF", "LM", "LB", "RB", "RM", "RF"};

    private GaitDump() {
    }

    public static JSONObject dump(IGait gait, RobotLink link) {
        JSONObject out = new JSONObject().setString("gait", gait.getId().name());
        BodyPose pose = gait.getBodyPose();
        if (pose != null) {
            out.setJSONObject("pose", pose(pose));
        }
        BodyPose drawn = gait.getDrawnPose();
        if (drawn != null) {
            out.setJSONObject("drawnPose", pose(drawn));
        }
        float[] up = gait.getMeasuredUp();
        if (up != null) {   // the IMU (the robot's telemetry, a recording): the up vector, tilt, roll / pitch while usable
            JSONObject measured = new JSONObject().setFloat("upX", round(up[0], 10000)).setFloat("upY", round(up[1], 10000))
                    .setFloat("upZ", round(up[2], 10000)).setFloat("tilt", deg(ImuUp.tilt(up)));
            if (ImuUp.usable(up)) {
                measured.setFloat("roll", deg(ImuUp.roll(up))).setFloat("pitch", deg(ImuUp.pitch(up)));
            }
            out.setJSONObject("measured", measured);
        }
        ServoMonitor servos = gait.getServos();
        JSONArray legs = new JSONArray();
        if (servos != null && servos.isStarted()) {
            JointAngles angles = new JointAngles();
            float[] foot = new float[3];
            for (int i = 0; i < LEG_NAMES.length; i++) {
                JSONObject leg = new JSONObject().setInt("index", i).setString("name", LEG_NAMES[i])
                        // the user's numbering: 1-6 clockwise from the right front (LegConfig PLANNER_TO_FIRMWARE_LEG)
                        .setInt("robotLeg", LEG_NAMES.length - i)
                        .setBoolean("inAir", (servos.getSwinging() & (1 << i)) != 0);
                leg.setJSONObject("commanded", angles(servos.getCommanded(i, angles)));
                servos.getCommandedFoot(i, foot);
                leg.setJSONArray("foot", point(foot));
                leg.setJSONObject("model", angles(servos.getModelAngles(i, angles)));
                servos.getModelFoot(i, foot);
                leg.setJSONArray("modelFoot", point(foot));
                legs.append(leg);
            }
        }
        out.setJSONArray("legs", legs);
        if (gait instanceof FreeGait free) {
            out.setJSONObject("planner", planner(free.getPlanner(), legs));
        } else if (gait instanceof RobotGait robot && link != null) {
            JSONObject r = new JSONObject().setInt("driven", robot.getLastDriven()).setLong("linkLagMs", link.getLinkLagMs())
                    .setInt("samplesQueued", link.getSamplesQueued());
            JSONObject state = link.getState();
            if (state != null) {
                r.setJSONObject("robotState", state);
            }
            out.setJSONObject("robot", r);
        } else if (gait instanceof ReplayGait replay) {
            out.setJSONObject("replay", new JSONObject().setLong("ms", replay.getTimeMs()).setBoolean("playing", replay.isPlaying()));
        }
        return out;
    }

    /** The planner's own view; its per-leg part goes into legs[i].planner */
    private static JSONObject planner(GaitPlanner p, JSONArray legs) {
        JSONObject out = new JSONObject().setString("posture", p.getPosture().name()).setBoolean("quadruped", p.isQuadruped())
                .setInt("crawlNext", p.getCrawlNext()).setFloat("speedScale", round(p.getSpeedScale(), 1000))
                .setFloat("governor", round(p.getGovernorScale(), 1000)).setFloat("stabilityMargin", round(p.getStabilityMargin(), 10))
                .setFloat("minStabilityMargin", p.getMinStabilityMargin());
        for (int i = 0; i < p.getLegCount() && i < legs.size(); i++) {
            float[] body = p.getFootInBodyFrame(i), neutral = p.getNeutralPoint(i);
            JSONObject leg = new JSONObject().setString("phase", p.getPhase(i).name())
                    .setJSONArray("footBody", point(body)).setJSONArray("neutral", point(neutral))
                    // the foot from its neutral point, body frame: x right, y forward
                    .setJSONArray("fromNeutral", new JSONArray().append(round(body[0] - neutral[0], 10)).append(round(body[1] - neutral[1], 10)));
            if (p.getPhase(i) == GaitPlanner.Phase.SWING) {
                leg.setJSONArray("swingTarget", point(p.getSwingTarget(i)));
            }
            legs.getJSONObject(i).setJSONObject("planner", leg);
        }
        return out;
    }

    private static JSONObject pose(BodyPose p) {
        return new JSONObject().setFloat("x", round(p.x, 10)).setFloat("y", round(p.y, 10)).setFloat("z", round(p.z, 10))
                .setFloat("yaw", deg(p.yaw)).setFloat("roll", deg(p.roll)).setFloat("pitch", deg(p.pitch));
    }

    private static JSONObject angles(JointAngles a) {
        return new JSONObject().setFloat("coxa", deg(a.coxa)).setFloat("femur", deg(a.femur)).setFloat("tibia", deg(a.tibia));
    }

    private static JSONArray point(float[] p) {
        return new JSONArray().append(round(p[0], 10)).append(round(p[1], 10)).append(round(p[2], 10));
    }

    private static float deg(float radians) {
        return round((float) Math.toDegrees(radians), 10);
    }

    private static float round(float value, float scale) {
        return Math.round(value * scale) / scale;
    }
}
