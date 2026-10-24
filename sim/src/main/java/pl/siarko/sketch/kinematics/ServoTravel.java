package pl.siarko.sketch.kinematics;

import pl.siarko.robot.JointLimits;
import pl.siarko.robot.RobotGeometry;

/**
 * The servo travel the simulator plans and poses with (planner legs; JointLimits): the simulator's symmetric model,
 * or - connected - the robot's own from its calibration (servoLimits, docs/firmware.md). The Free gait's planner reads
 * these objects live; the Manual gait keeps its joints within them (the robot refuses a pose outside). Changed only
 * on the draw thread (Hex.draw).
 */
public final class ServoTravel {

    private static final ServoTravel INSTANCE = new ServoTravel();

    private final JointLimits[] limits = JointLimits.simulator(RobotGeometry.LEGS);
    private boolean fromRobot = false;
    /** Changes with every new travel - users that follow it (the joint sliders) compare */
    private int version = 0;

    public static ServoTravel get() {
        return INSTANCE;
    }

    /** The travel of every planner leg (the objects stay the same - a planner may hold them) */
    public JointLimits[] limits() {
        return limits;
    }

    public JointLimits of(int leg) {
        return limits[leg];
    }

    /** The robot's travel arrived: [leg][centre coxa, femur, tibia, half coxa, femur, tibia], rad */
    public void setFromRobot(float[][] legs) {
        for (int i = 0; i < limits.length && i < legs.length; i++) {
            float[] v = legs[i];
            limits[i].set(v[0], v[1], v[2], v[3], v[4], v[5]);
        }
        fromRobot = true;
        version++;
    }

    /** Back to the simulator's model (not connected) */
    public void useModel() {
        for (int i = 0; i < limits.length; i++) {
            limits[i].set(JointLimits.simulator(RobotGeometry.LEGS[i]));
        }
        fromRobot = false;
        version++;
    }

    public int getVersion() {
        return version;
    }

    /** The robot's travel (true) or the simulator's model */
    public boolean isFromRobot() {
        return fromRobot;
    }
}
