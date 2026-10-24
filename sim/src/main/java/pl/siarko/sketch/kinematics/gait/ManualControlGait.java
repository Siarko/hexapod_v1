package pl.siarko.sketch.kinematics.gait;

import pl.siarko.robot.gait.StickCommand;
import pl.siarko.di.AutoDependency;
import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.sketch.kinematics.ServoTravel;
import pl.siarko.sketch.models.HexLeg;
import processing.core.PVector;

import java.util.ArrayDeque;

/**
 * Every leg set by hand: geometric joint angles of all legs (planner order), changed by the joint sliders
 * of the selected leg, by the sticks (left = the foot in the body's horizontal plane, right Y = up / down)
 * or by the old mouse plane selection. No gait, no balance - the robot's manual mode is the same puppet:
 * connected and controlling, these angles go to the robot (RobotLink, manualPose). Starts from the pose the
 * legs are in. The joints stay within the servo travel in force (ServoTravel: the robot's while connected).
 */
public class ManualControlGait implements IGait {

    /** Foot speed at full stick, mm/s */
    public static final float FOOT_SPEED = 50;
    /** Joints stay this far inside their servo travel, rad (the robot refuses a pose outside; as the planner's margin) */
    private static final float MARGIN = (float) Math.toRadians(1);

    private final int legCount = RobotGeometry.LEG_COUNT;
    private final float[] joints = new float[legCount * 3];
    private final BodyPose pose = new BodyPose();
    private int activeLegId = 0;
    private HexLeg activeLeg = null;
    private long lastNanos = 0;
    private float leftX, leftY, rightY;

    private final JointAngles angles = new JointAngles();
    private final float[] foot = new float[3];
    private final float[] body = new float[3];

    @AutoDependency
    MovementController movementController;

    private final ArrayDeque<Runnable> jointsChangedHandlers = new ArrayDeque<>();

    @Override
    public GaitController.GAIT_ID getId() {
        return GaitController.GAIT_ID.MANUAL;
    }

    /** Start from the legs as they are drawn now and the given body pose (null = keep) */
    public void startFromLegs(BodyPose bodyPose) {
        for (int i = 0; i < legCount; i++) {
            movementController.getLeg(i).getAngles(angles);
            setLeg(i, angles);
        }
        if (bodyPose != null) {
            pose.set(bodyPose);
        }
        jointsChanged();
    }

    /** Start from these angles (the robot's), legs in the planner order */
    public void startFrom(float[] robotJoints, BodyPose bodyPose) {
        System.arraycopy(robotJoints, 0, joints, 0, joints.length);
        pose.set(bodyPose);
        jointsChanged();
    }

    /** Sticks -100..100 (left x / y: foot right / forward in the body frame, right y: foot up) */
    public void setSticks(float leftX, float leftY, float rightY) {
        // the robot's dead zone (StickCommand)
        this.leftX = Math.abs(leftX) < StickCommand.DEADZONE ? 0 : leftX / 100;
        this.leftY = Math.abs(leftY) < StickCommand.DEADZONE ? 0 : leftY / 100;
        this.rightY = Math.abs(rightY) < StickCommand.DEADZONE ? 0 : rightY / 100;
    }

    /** Every frame while manual control is selected: the sticks move the selected leg's foot */
    public void update() {
        long now = System.nanoTime();
        float dt = lastNanos == 0 ? 0 : Math.min(0.1f, (now - lastNanos) / 1e9f);
        lastNanos = now;
        moveFoot(dt);
    }

    /** The selected leg's foot moved by the sticks for dt seconds - if its joints can go there */
    void moveFoot(float dt) {
        if (dt == 0 || (leftX == 0 && leftY == 0 && rightY == 0)) {
            return;
        }
        // foot of the selected leg in the body frame, moved, back to the leg frame
        int i = activeLegId;
        getLeg(i, angles);
        LegKinematics.DEFAULT.forward(angles, foot);
        Frames.legToBody(RobotGeometry.LEGS[i], foot[0], foot[1], foot[2], body);
        float step = FOOT_SPEED * dt;
        Frames.bodyToLeg(RobotGeometry.LEGS[i], body[0] + leftX * step, body[1] + leftY * step, body[2] + rightY * step, foot);
        if (LegKinematics.DEFAULT.isReachable(ServoTravel.get().of(i), foot[0], foot[1], foot[2], angles, MARGIN)) {
            setLeg(i, angles);
            jointsChanged();
        }
    }

    @Override
    public void advance(MovementController movementController) {
        update();
        for (int i = 0; i < legCount; i++) {
            movementController.getLeg(i).setAngles(getLeg(i, angles));
        }
    }

    @Override
    public BodyPose getBodyPose() {
        return pose;
    }

    /** All angles, legs in the planner order, coxa / femur / tibia, rad (the array itself - don't change it) */
    public float[] getJoints() {
        return joints;
    }

    public JointAngles getLeg(int i, JointAngles out) {
        return out.set(joints[i * 3], joints[i * 3 + 1], joints[i * 3 + 2]);
    }

    private void setLeg(int i, JointAngles a) {
        joints[i * 3] = a.coxa;
        joints[i * 3 + 1] = a.femur;
        joints[i * 3 + 2] = a.tibia;
    }

    /** One joint of the selected leg (0 coxa, 1 femur, 2 tibia), rad - kept within its servo travel */
    public void setJoint(int joint, float value) {
        joints[activeLegId * 3 + joint] = ServoTravel.get().of(activeLegId).clamp(joint, value, MARGIN);
        jointsChanged();
    }

    public float getJoint(int joint) {
        return joints[activeLegId * 3 + joint];
    }

    public void useLeg(int legId) {
        this.activeLegId = legId;
        this.activeLeg = movementController.getLeg(legId);
        jointsChanged();
    }

    public int getActiveLegId() {
        return activeLegId;
    }

    public HexLeg getActiveLeg() {
        return activeLeg;
    }

    /** The old mouse plane selection: the selected leg's foot to this point (leg frame) */
    public void setTarget(PVector target) {
        if (LegKinematics.DEFAULT.isReachable(ServoTravel.get().of(activeLegId), target.x, target.y, target.z, angles, MARGIN)) {
            setLeg(activeLegId, angles);
            jointsChanged();
        }
    }

    /** The angles changed (sliders follow them) */
    public void onJointsChanged(Runnable handler) {
        jointsChangedHandlers.add(handler);
    }

    private void jointsChanged() {
        for (Runnable handler : jointsChangedHandlers) {
            handler.run();
        }
    }
}
